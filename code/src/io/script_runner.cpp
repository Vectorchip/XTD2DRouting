#include "io/script_runner.h"

#include "io/def_io.h"
#include "io/lef_parser.h"
#include "io/yaml_loader.h"

#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>

namespace d2d {
namespace io {

namespace {

std::vector<std::string> splitCommandTokens(const std::string &line) {
  std::vector<std::string> tokens;
  const size_t n = line.size();
  size_t i = 0;
  while (i < n) {
    while (i < n && std::isspace(static_cast<unsigned char>(line[i]))) {
      ++i;
    }
    if (i >= n || line[i] == '#') {
      break;
    }
    if (line[i] == '"' || line[i] == '\'') {
      const char quote = line[i++];
      std::string tok;
      while (i < n && line[i] != quote) {
        if (line[i] == '\\' && i + 1 < n) {
          tok.push_back(line[i + 1]);
          i += 2;
        } else {
          tok.push_back(line[i++]);
        }
      }
      if (i < n && line[i] == quote) {
        ++i;
      }
      tokens.push_back(std::move(tok));
      continue;
    }
    if (line[i] == '{') {
      ++i;
      int depth = 1;
      std::string tok;
      while (i < n && depth > 0) {
        if (line[i] == '{') {
          ++depth;
          tok.push_back(line[i++]);
        } else if (line[i] == '}') {
          --depth;
          if (depth > 0) {
            tok.push_back(line[i]);
          }
          ++i;
        } else {
          tok.push_back(line[i++]);
        }
      }
      tokens.push_back(std::move(tok));
      continue;
    }
    size_t start = i;
    while (i < n && !std::isspace(static_cast<unsigned char>(line[i])) &&
           line[i] != '#') {
      ++i;
    }
    tokens.push_back(line.substr(start, i - start));
  }
  return tokens;
}

bool parseIntArg(const std::vector<std::string> &args, size_t &i, int &out) {
  if (i + 1 >= args.size()) {
    std::cerr << "[ERROR] Missing integer value after " << args[i] << std::endl;
    return false;
  }
  try {
    size_t pos = 0;
    out = std::stoi(args[i + 1], &pos);
    if (pos != args[i + 1].size()) {
      std::cerr << "[ERROR] Invalid integer value for " << args[i] << ": "
                << args[i + 1] << std::endl;
      return false;
    }
  } catch (...) {
    std::cerr << "[ERROR] Invalid integer value for " << args[i] << ": "
              << args[i + 1] << std::endl;
    return false;
  }
  ++i;
  return true;
}

bool parseDoubleArg(const std::vector<std::string> &args, size_t &i,
                    double &out) {
  if (i + 1 >= args.size()) {
    std::cerr << "[ERROR] Missing numeric value after " << args[i] << std::endl;
    return false;
  }
  try {
    size_t pos = 0;
    out = std::stod(args[i + 1], &pos);
    if (pos != args[i + 1].size()) {
      std::cerr << "[ERROR] Invalid numeric value for " << args[i] << ": "
                << args[i + 1] << std::endl;
      return false;
    }
  } catch (...) {
    std::cerr << "[ERROR] Invalid numeric value for " << args[i] << ": "
              << args[i + 1] << std::endl;
    return false;
  }
  ++i;
  return true;
}

bool parseStringArg(const std::vector<std::string> &args, size_t &i,
                    std::string &out) {
  if (i + 1 >= args.size()) {
    std::cerr << "[ERROR] Missing string value after " << args[i] << std::endl;
    return false;
  }
  out = args[++i];
  return true;
}

} // namespace

void ScriptRunner::printUsage(const std::string &prog_name) {
  std::cout
      << "Usage: " << prog_name << " <script.tcl>\n"
      << "       " << prog_name << " --help\n\n"
      << "Supported script commands:\n"
      << "  read_lef <file.lef>\n"
      << "  read_def <file.def>\n"
      << "  read_chiplet_yaml -system <system.yaml> -chiplet_dir <dir>\n"
      << "  cd <dir>\n"
      << "  chiplet_gr [options]\n"
      << "  write_def <out.def>\n"
      << "  chiplet_write_port_location -rpt <out.txt> [-only_data_port]\n\n"
      << "Live chiplet_gr options:\n"
      << "  -threads <int>                 MILP/Mpair threads (default: 1; 0 = auto)\n"
      << "  -verbose <int>                 Log verbosity (default: 1)\n"
      << "  -min_layer_num <int>           Minimum routing layers (default: 1)\n"
      << "  -max_layer_num <int>           Maximum routing layers (default: 0 = all)\n"
      << "  -exact_layer_count <int>       Require exactly N routing layers\n"
      << "  -snaked_wiring                 Enable snaked routing capacity (default)\n"
      << "  -no_snaked_wiring              Disable snaked routing capacity\n"
      << "  -vertical_capacity_mode <m>    window (default) | paper | raw\n"
      << "  -coord_stage1_gap <double>     Phase 2 Stage-1 MIP gap (default: 0.1)\n"
      << "  -coord_stage2_gap <double>     Phase 2 Stage-2 MIP gap (default: 0.1)\n"
      << "  -coord_crosstalk_weight <d>    Normalized XT-sum weight (default: 0.5)\n"
      << "  -coord_jog_weight <double>     Normalized jog weight (default: 0.01)\n"
      << "  -coord_worst_xt_weight <d>     Normalized worst-XT weight (default: 0.15)\n"
      << "  -coord_spacing_exponent <d>    Spacing exponent alpha (default: 3.0)\n"
      << "  -coord_pwl_points <int>        PWL breakpoint count in [2,32] (default: 6)\n"
      << "  -coord_pwl_placement <m>       geometric (default) | curvature\n"
      << "  -coord_uniform_spacing <0|1>   Stage-2 uniform-spacing control (default: 0)\n"
      << "  -grid_solver <backend>         Phase 3 solver: mindopt (default) | lp_solve\n"
      << "  -rpt <prefix.rpt>              Report basename/prefix for run artifacts\n";
}

bool ScriptRunner::runScriptFile(const std::string &script_path) {
  std::error_code path_ec;
  const std::filesystem::path abs_script =
      std::filesystem::absolute(script_path, path_ec);
  std::ifstream ifs(abs_script);
  if (!ifs.is_open()) {
    std::cerr << "[ERROR] Cannot open routing script: " << script_path
              << std::endl;
    return false;
  }
  if (!path_ec && abs_script.has_parent_path() &&
      std::filesystem::exists(abs_script.parent_path(), path_ec)) {
    std::filesystem::current_path(abs_script.parent_path(), path_ec);
  }

  std::string logical_line;
  std::string raw_line;
  int line_num = 0;
  while (std::getline(ifs, raw_line)) {
    ++line_num;
    // Handle trailing backslash line continuation.
    if (!raw_line.empty() && raw_line.back() == '\r') {
      raw_line.pop_back();
    }
    if (!raw_line.empty() && raw_line.back() == '\\') {
      raw_line.pop_back();
      logical_line += raw_line;
      logical_line.push_back(' ');
      continue;
    }
    logical_line += raw_line;

    const std::vector<std::string> tokens = splitCommandTokens(logical_line);
    logical_line.clear();
    if (tokens.empty()) {
      continue;
    }

    if (!executeCommand(tokens)) {
      std::cerr << "[ERROR] Script failed at line " << line_num << ": "
                << script_path << std::endl;
      return false;
    }
  }
  return true;
}

bool ScriptRunner::executeCommand(const std::vector<std::string> &args) {
  if (args.empty()) {
    return true;
  }
  const std::string &cmd = args[0];
  if (cmd == "read_lef") {
    return handleReadLef(args);
  }
  if (cmd == "read_def") {
    return handleReadDef(args);
  }
  if (cmd == "read_chiplet_yaml") {
    return handleReadChipletYaml(args);
  }
  if (cmd == "cd") {
    return handleCd(args);
  }
  if (cmd == "file" && args.size() >= 3 && args[1] == "mkdir") {
    std::error_code ec;
    for (size_t i = 2; i < args.size(); ++i) {
      std::filesystem::create_directories(args[i], ec);
      if (ec) {
        std::cerr << "[ERROR] file mkdir failed for " << args[i] << ": "
                  << ec.message() << std::endl;
        return false;
      }
    }
    return true;
  }
  if (cmd == "chiplet_gr") {
    return handleChipletGr(args);
  }
  if (cmd == "write_def") {
    return handleWriteDef(args);
  }
  if (cmd == "chiplet_write_port_location") {
    return handleWritePortLocation(args);
  }
  if (cmd == "set" || cmd == "puts") {
    // Timing/logging script lines are skipped; chiplet_gr emits CHIPLET_GR_RUNTIME_SEC natively.
    return true;
  }
  std::cerr << "[ERROR] Unsupported script command: " << cmd << std::endl;
  return false;
}

bool ScriptRunner::handleReadLef(const std::vector<std::string> &args) {
  if (args.size() < 2) {
    std::cerr << "[ERROR] read_lef requires a file path" << std::endl;
    return false;
  }
  return readLef(args[1], db_);
}

bool ScriptRunner::handleReadDef(const std::vector<std::string> &args) {
  if (args.size() < 2) {
    std::cerr << "[ERROR] read_def requires a file path" << std::endl;
    return false;
  }
  return readDef(args[1], db_);
}

bool ScriptRunner::handleReadChipletYaml(const std::vector<std::string> &args) {
  std::string system_path;
  std::string chiplet_dir;
  for (size_t i = 1; i < args.size(); ++i) {
    if (args[i] == "-system") {
      if (!parseStringArg(args, i, system_path))
        return false;
    } else if (args[i] == "-chiplet_dir") {
      if (!parseStringArg(args, i, chiplet_dir))
        return false;
    } else {
      std::cerr << "[ERROR] Unknown read_chiplet_yaml option: " << args[i]
                << std::endl;
      return false;
    }
  }
  if (system_path.empty() || chiplet_dir.empty()) {
    std::cerr
        << "[ERROR] read_chiplet_yaml requires -system <file> -chiplet_dir <dir>"
        << std::endl;
    return false;
  }
  return loadChipletSystemYaml(db_, system_path, chiplet_dir);
}

bool ScriptRunner::handleCd(const std::vector<std::string> &args) {
  if (args.size() < 2) {
    std::cerr << "[ERROR] cd requires a directory path" << std::endl;
    return false;
  }
  std::error_code ec;
  const std::filesystem::path target(args[1]);
  if (!std::filesystem::exists(target, ec)) {
    std::filesystem::create_directories(target, ec);
    if (ec) {
      std::cerr << "[ERROR] Failed to create directory " << args[1] << ": "
                << ec.message() << std::endl;
      return false;
    }
  }
  std::filesystem::current_path(target, ec);
  if (ec) {
    std::cerr << "[ERROR] Failed to change directory to " << args[1] << ": "
              << ec.message() << std::endl;
    return false;
  }
  return true;
}

bool ScriptRunner::handleChipletGr(const std::vector<std::string> &args) {
  D2DRouterParam param;
  int exact_layer_count = 0;
  int coord_uniform_spacing = 0;
  std::string rpt_file_name;

  for (size_t i = 1; i < args.size(); ++i) {
    const std::string &opt = args[i];
    if (opt == "-threads") {
      if (!parseIntArg(args, i, param.threads))
        return false;
    } else if (opt == "-verbose") {
      if (!parseIntArg(args, i, param.verbose))
        return false;
    } else if (opt == "-min_layer_num") {
      if (!parseIntArg(args, i, param.min_layers))
        return false;
    } else if (opt == "-max_layer_num") {
      if (!parseIntArg(args, i, param.max_layers))
        return false;
    } else if (opt == "-exact_layer_count") {
      if (!parseIntArg(args, i, exact_layer_count))
        return false;
      if (exact_layer_count <= 0) {
        std::cerr << "[ERROR] -exact_layer_count must be > 0" << std::endl;
        return false;
      }
      param.min_layers = exact_layer_count;
      param.max_layers = exact_layer_count;
      param.require_all_routing_layers = true;
    } else if (opt == "-snaked_wiring") {
      param.snaked_wiring = true;
    } else if (opt == "-no_snaked_wiring") {
      param.snaked_wiring = false;
    } else if (opt == "-vertical_capacity_mode") {
      if (!parseStringArg(args, i, param.vertical_capacity_mode))
        return false;
      if (param.vertical_capacity_mode != "window" &&
          param.vertical_capacity_mode != "paper" &&
          param.vertical_capacity_mode != "raw") {
        std::cerr << "[ERROR] -vertical_capacity_mode must be window|paper|raw"
                  << std::endl;
        return false;
      }
    } else if (opt == "-coord_stage1_gap") {
      if (!parseDoubleArg(args, i, param.coord_stage1_gap))
        return false;
    } else if (opt == "-coord_stage2_gap") {
      if (!parseDoubleArg(args, i, param.coord_stage2_gap))
        return false;
    } else if (opt == "-coord_crosstalk_weight") {
      if (!parseDoubleArg(args, i, param.coord_crosstalk_weight))
        return false;
    } else if (opt == "-coord_jog_weight") {
      if (!parseDoubleArg(args, i, param.coord_jog_weight))
        return false;
    } else if (opt == "-coord_worst_xt_weight") {
      if (!parseDoubleArg(args, i, param.coord_worst_xt_weight))
        return false;
    } else if (opt == "-coord_spacing_exponent") {
      if (!parseDoubleArg(args, i, param.coord_spacing_exponent))
        return false;
    } else if (opt == "-coord_pwl_points") {
      if (!parseIntArg(args, i, param.coord_pwl_points))
        return false;
      if (param.coord_pwl_points < 2 || param.coord_pwl_points > 32) {
        std::cerr << "[ERROR] -coord_pwl_points must be in [2, 32]"
                  << std::endl;
        return false;
      }
    } else if (opt == "-coord_pwl_placement") {
      if (!parseStringArg(args, i, param.coord_pwl_placement))
        return false;
      if (param.coord_pwl_placement != "geometric" &&
          param.coord_pwl_placement != "curvature") {
        std::cerr << "[ERROR] -coord_pwl_placement must be geometric|curvature"
                  << std::endl;
        return false;
      }
    } else if (opt == "-coord_uniform_spacing") {
      if (!parseIntArg(args, i, coord_uniform_spacing))
        return false;
      if (coord_uniform_spacing != 0 && coord_uniform_spacing != 1) {
        std::cerr << "[ERROR] -coord_uniform_spacing must be 0 or 1"
                  << std::endl;
        return false;
      }
      param.coord_uniform_spacing = (coord_uniform_spacing != 0);
    } else if (opt == "-grid_solver") {
      if (!parseStringArg(args, i, param.grid_solver))
        return false;
      if (param.grid_solver != "mindopt" && param.grid_solver != "lp_solve") {
        std::cerr << "[ERROR] -grid_solver must be mindopt|lp_solve"
                  << std::endl;
        return false;
      }
    } else if (opt == "-rpt") {
      if (!parseStringArg(args, i, rpt_file_name))
        return false;
    } else {
      std::cerr << "[ERROR] Unknown chiplet_gr option: " << opt << std::endl;
      return false;
    }
  }

  if (rpt_file_name.empty()) {
    param.rpt_name = "chiplet_gr.rpt";
  } else if (rpt_file_name.find('.') == std::string::npos) {
    param.rpt_name = rpt_file_name + ".rpt";
  } else {
    param.rpt_name = rpt_file_name;
  }

  const auto start_tp = std::chrono::steady_clock::now();
  router_ = std::make_unique<D2DRouter>(db_, param);
  const bool loaded = router_->loadFromDesignDB();
  const bool routed = loaded && router_->route();
  const auto end_tp = std::chrono::steady_clock::now();
  const double elapsed_sec =
      std::chrono::duration<double>(end_tp - start_tp).count();

  std::cout << std::fixed << std::setprecision(3)
            << "CHIPLET_GR_RUNTIME_SEC: " << elapsed_sec << std::defaultfloat
            << std::endl;
  return routed;
}

bool ScriptRunner::handleWriteDef(const std::vector<std::string> &args) {
  std::string out_path;
  if (args.size() == 2) {
    out_path = args[1];
  } else if (args.size() == 3 && args[1] == "-file") {
    out_path = args[2];
  } else {
    std::cerr << "[ERROR] write_def requires an output file path" << std::endl;
    return false;
  }
  return writeDef(out_path, db_);
}

bool ScriptRunner::handleWritePortLocation(
    const std::vector<std::string> &args) {
  if (!router_) {
    std::cerr << "[ERROR] chiplet_write_port_location called before chiplet_gr"
              << std::endl;
    return false;
  }
  std::string rpt_path;
  bool only_data_port = false;
  for (size_t i = 1; i < args.size(); ++i) {
    if (args[i] == "-rpt") {
      if (!parseStringArg(args, i, rpt_path))
        return false;
    } else if (args[i] == "-only_data_port") {
      only_data_port = true;
    } else {
      std::cerr << "[ERROR] Unknown chiplet_write_port_location option: "
                << args[i] << std::endl;
      return false;
    }
  }
  if (rpt_path.empty()) {
    std::cerr << "[ERROR] chiplet_write_port_location requires -rpt <file>"
              << std::endl;
    return false;
  }
  return router_->writePortLocation(rpt_path, only_data_port);
}

} // namespace io
} // namespace d2d
