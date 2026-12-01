#include "io/def_io.h"

#include <algorithm>
#include <cctype>
#include <ctime>
#include <fstream>
#include <iostream>
#include <limits>
#include <vector>

namespace d2d {
namespace io {

namespace {

std::string toUpper(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) {
    return static_cast<char>(std::toupper(ch));
  });
  return s;
}

std::vector<std::string> tokenizeDef(std::istream &in) {
  std::vector<std::string> tokens;
  std::string line;
  while (std::getline(in, line)) {
    const size_t n = line.size();
    size_t i = 0;
    while (i < n) {
      while (i < n && std::isspace(static_cast<unsigned char>(line[i]))) {
        ++i;
      }
      if (i >= n || line[i] == '#') {
        break;
      }
      if (line[i] == ';' || line[i] == '(' || line[i] == ')') {
        tokens.emplace_back(1, line[i]);
        ++i;
        continue;
      }
      if (line[i] == '"') {
        ++i;
        std::string quoted;
        while (i < n && line[i] != '"') {
          quoted.push_back(line[i++]);
        }
        if (i < n && line[i] == '"') {
          ++i;
        }
        tokens.push_back(std::move(quoted));
        continue;
      }
      size_t start = i;
      while (i < n && !std::isspace(static_cast<unsigned char>(line[i])) &&
             line[i] != ';' && line[i] != '(' && line[i] != ')' &&
             line[i] != '#') {
        ++i;
      }
      tokens.push_back(line.substr(start, i - start));
    }
  }
  return tokens;
}

void skipToSemicolon(const std::vector<std::string> &tokens, size_t &idx) {
  while (idx < tokens.size() && tokens[idx] != ";") {
    ++idx;
  }
  if (idx < tokens.size() && tokens[idx] == ";") {
    ++idx;
  }
}

bool parseInt(const std::string &tok, int &out) {
  try {
    size_t pos = 0;
    out = std::stoi(tok, &pos);
    return pos == tok.size();
  } catch (...) {
    return false;
  }
}

void skipSectionUntilEnd(const std::vector<std::string> &tokens, size_t &idx,
                         const std::string &section_upper) {
  skipToSemicolon(tokens, idx);
  while (idx < tokens.size()) {
    if (toUpper(tokens[idx]) == "END" && idx + 1 < tokens.size() &&
        toUpper(tokens[idx + 1]) == section_upper) {
      idx += 2;
      break;
    }
    ++idx;
  }
}

} // namespace

bool readDef(const std::string &path, db::DesignDB &db) {
  std::ifstream ifs(path);
  if (!ifs.is_open()) {
    std::cerr << "[ERROR] Failed to open DEF file: " << path << std::endl;
    return false;
  }

  const std::vector<std::string> tokens = tokenizeDef(ifs);
  size_t idx = 0;
  while (idx < tokens.size()) {
    const std::string kw = toUpper(tokens[idx++]);
    if (kw == "DESIGN") {
      if (idx < tokens.size() && tokens[idx] != ";") {
        db.design_name = tokens[idx++];
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "UNITS") {
      // UNITS DISTANCE MICRONS <val> ;
      if (idx + 2 < tokens.size() && toUpper(tokens[idx]) == "DISTANCE" &&
          toUpper(tokens[idx + 1]) == "MICRONS") {
        int val = 0;
        if (parseInt(tokens[idx + 2], val) && val > 0) {
          db.tech.dbu_per_micron = val;
        }
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "PROPERTYDEFINITIONS") {
      while (idx < tokens.size()) {
        if (toUpper(tokens[idx]) == "END" && idx + 1 < tokens.size() &&
            toUpper(tokens[idx + 1]) == "PROPERTYDEFINITIONS") {
          idx += 2;
          break;
        }
        if (toUpper(tokens[idx]) == "NET" && idx + 1 < tokens.size() &&
            tokens[idx + 1] == "CGR_ROUTE_CLASS") {
          db.has_route_class_property_def = true;
        }
        skipToSemicolon(tokens, idx);
      }
    } else if (kw == "DIEAREA") {
      db.die_area_polygon.clear();
      int min_x = std::numeric_limits<int>::max();
      int min_y = std::numeric_limits<int>::max();
      int max_x = std::numeric_limits<int>::min();
      int max_y = std::numeric_limits<int>::min();
      while (idx < tokens.size() && tokens[idx] != ";") {
        if (tokens[idx] == "(" && idx + 3 < tokens.size() &&
            tokens[idx + 3] == ")") {
          int x = 0, y = 0;
          if (parseInt(tokens[idx + 1], x) && parseInt(tokens[idx + 2], y)) {
            db.die_area_polygon.emplace_back(x, y);
            min_x = std::min(min_x, x);
            min_y = std::min(min_y, y);
            max_x = std::max(max_x, x);
            max_y = std::max(max_y, y);
          }
          idx += 4;
        } else {
          ++idx;
        }
      }
      if (!db.die_area_polygon.empty()) {
        db.die_area = db::Box(min_x, min_y, max_x, max_y);
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "COMPONENTS") {
      skipToSemicolon(tokens, idx);
      while (idx < tokens.size()) {
        if (toUpper(tokens[idx]) == "END" && idx + 1 < tokens.size() &&
            toUpper(tokens[idx + 1]) == "COMPONENTS") {
          idx += 2;
          break;
        }
        if (tokens[idx] == "-") {
          ++idx;
          if (idx + 1 >= tokens.size()) {
            break;
          }
          const std::string inst_name = tokens[idx++];
          const std::string macro_name = tokens[idx++];
          db::Inst &inst = db.getOrCreateInst(inst_name, macro_name);
          inst.macro_name = macro_name;
          while (idx < tokens.size() && tokens[idx] != ";") {
            if (tokens[idx] == "+" && idx + 1 < tokens.size()) {
              const std::string prop = toUpper(tokens[idx + 1]);
              if ((prop == "PLACED" || prop == "FIXED" || prop == "COVER") &&
                  idx + 6 < tokens.size() && tokens[idx + 2] == "(" &&
                  tokens[idx + 5] == ")") {
                int x = 0, y = 0;
                if (parseInt(tokens[idx + 3], x) &&
                    parseInt(tokens[idx + 4], y)) {
                  inst.x = x;
                  inst.y = y;
                  inst.orient = db::parseOrient(tokens[idx + 6]);
                  inst.fixed = (prop == "FIXED" || prop == "COVER");
                }
                idx += 7;
                continue;
              }
            }
            ++idx;
          }
          skipToSemicolon(tokens, idx);
        } else {
          ++idx;
        }
      }
    } else if (kw == "NETS") {
      skipToSemicolon(tokens, idx);
      while (idx < tokens.size()) {
        if (toUpper(tokens[idx]) == "END" && idx + 1 < tokens.size() &&
            toUpper(tokens[idx + 1]) == "NETS") {
          idx += 2;
          break;
        }
        if (tokens[idx] == "-") {
          ++idx;
          if (idx >= tokens.size()) {
            break;
          }
          db::Net net;
          net.name = tokens[idx++];
          while (idx < tokens.size() && tokens[idx] != ";") {
            if (tokens[idx] == "(" && idx + 3 < tokens.size() &&
                tokens[idx + 3] == ")") {
              net.pins.push_back({tokens[idx + 1], tokens[idx + 2]});
              idx += 4;
            } else if (tokens[idx] == "+" && idx + 1 < tokens.size()) {
              const std::string clause = toUpper(tokens[idx + 1]);
              if (clause == "USE" && idx + 2 < tokens.size()) {
                net.use = toUpper(tokens[idx + 2]);
                idx += 3;
              } else if (clause == "PROPERTY") {
                idx += 2;
                while (idx + 1 < tokens.size() && tokens[idx] != "+" &&
                       tokens[idx] != ";") {
                  const std::string pname = tokens[idx];
                  const std::string pval = tokens[idx + 1];
                  if (pname == "CGR_ROUTE_CLASS") {
                    net.route_class = pval;
                  }
                  idx += 2;
                }
              } else {
                idx += 2;
              }
            } else {
              ++idx;
            }
          }
          skipToSemicolon(tokens, idx);
          db.nets.push_back(std::move(net));
        } else {
          ++idx;
        }
      }
    } else if (kw == "SPECIALNETS" || kw == "PINS" || kw == "VIAS" ||
               kw == "BLOCKAGES" || kw == "FILLS" || kw == "GROUPS" ||
               kw == "REGIONS" || kw == "SCANCHAINS" ||
               kw == "NONDEFAULTRULES") {
      skipSectionUntilEnd(tokens, idx, kw);
    } else if (kw == "END") {
      if (idx < tokens.size() && toUpper(tokens[idx]) == "DESIGN") {
        ++idx;
        break;
      }
    } else {
      skipToSemicolon(tokens, idx);
    }
  }

  std::cout << "[IO] Loaded DEF: " << path << " (design=" << db.design_name
            << ", instances=" << db.instances.size()
            << ", nets=" << db.nets.size() << ")" << std::endl;
  return true;
}

bool writeDef(const std::string &path, const db::DesignDB &db) {
  std::ofstream ofs(path);
  if (!ofs.is_open()) {
    std::cerr << "[ERROR] Failed to open DEF output file: " << path
              << std::endl;
    return false;
  }

  std::time_t now = std::time(nullptr);
  char time_buf[64] = {0};
  if (std::tm *lt = std::localtime(&now)) {
    std::strftime(time_buf, sizeof(time_buf), "%Y-%m-%d %H:%M:%S", lt);
  }

  ofs << "###############################################################################\n"
      << "# DEF file generated by d2d_router\n"
      << "# " << time_buf << "\n"
      << "###############################################################################\n"
      << "VERSION 5.8 ;\n"
      << "DIVIDERCHAR \"/\" ;\n"
      << "BUSBITCHARS \"[]\" ;\n"
      << "DESIGN " << db.design_name << " ;\n"
      << "UNITS DISTANCE MICRONS " << db.tech.dbu_per_micron << " ;\n\n";

  bool any_route_class = db.has_route_class_property_def;
  if (!any_route_class) {
    for (const auto &net : db.nets) {
      if (!net.route_class.empty()) {
        any_route_class = true;
        break;
      }
    }
  }
  if (any_route_class) {
    ofs << "PROPERTYDEFINITIONS\n"
        << "  NET CGR_ROUTE_CLASS STRING ;\n"
        << "END PROPERTYDEFINITIONS\n\n";
  }

  ofs << "DIEAREA";
  if (!db.die_area_polygon.empty()) {
    for (const auto &pt : db.die_area_polygon) {
      ofs << " ( " << pt.x << " " << pt.y << " )";
    }
  } else {
    ofs << " ( " << db.die_area.llx << " " << db.die_area.lly << " )"
        << " ( " << db.die_area.urx << " " << db.die_area.ury << " )";
  }
  ofs << " ;\n\n";

  ofs << "VIAS 0 ;\n"
      << "END VIAS\n\n";

  ofs << "COMPONENTS " << db.instances.size() << " ;\n";
  for (const auto &inst : db.instances) {
    ofs << "- " << inst.name << " " << inst.macro_name << "\n";
    ofs << "  + " << (inst.fixed ? "FIXED" : "PLACED") << " ( " << inst.x
        << " " << inst.y << " ) " << db::orientToString(inst.orient) << " ;\n";
  }
  ofs << "END COMPONENTS\n\n";

  ofs << "NETS " << db.nets.size() << " ;\n";
  for (const auto &net : db.nets) {
    ofs << "\n- " << net.name << " \n";
    for (const auto &pin : net.pins) {
      ofs << "  ( " << pin.inst_name << " " << pin.pin_name << " ) \n";
    }
    if (!net.use.empty()) {
      ofs << "  + USE " << net.use << "\n";
    }
    for (const auto &w : net.wires) {
      ofs << "  + ROUTED \n"
          << "    " << w.layer_name << " ( " << w.x1 << " " << w.y1 << " ) ( "
          << w.x2 << " " << w.y2 << " ) \n";
    }
    for (const auto &v : net.vias) {
      ofs << "    NEW " << v.upper_layer_name << " ( " << v.x << " " << v.y
          << " ) " << v.via_master_name << "\n";
    }
    if (!net.route_class.empty()) {
      ofs << "  + PROPERTY CGR_ROUTE_CLASS \"" << net.route_class << "\"\n";
    }
    ofs << "  ;\n";
  }
  ofs << "END NETS\n"
      << "END DESIGN\n";

  ofs.close();
  std::cout << "[IO] Wrote routed DEF: " << path << std::endl;
  return true;
}

} // namespace io
} // namespace d2d
