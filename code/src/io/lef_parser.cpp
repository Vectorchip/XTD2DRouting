#include "io/lef_parser.h"

#include <algorithm>
#include <cctype>
#include <cmath>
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

std::vector<std::string> tokenizeLef(std::istream &in) {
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
      if (line[i] == ';') {
        tokens.emplace_back(";");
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
             line[i] != ';' && line[i] != '#') {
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

bool parseDouble(const std::string &tok, double &out) {
  try {
    size_t pos = 0;
    out = std::stod(tok, &pos);
    return pos == tok.size();
  } catch (...) {
    return false;
  }
}

void parseLayerBlock(const std::vector<std::string> &tokens, size_t &idx,
                     db::DesignDB &db) {
  if (idx >= tokens.size()) {
    return;
  }
  const std::string layer_name = tokens[idx++];
  db::Layer *existing = db.tech.getLayerByName(layer_name);
  db::Layer local_layer;
  if (existing) {
    local_layer = *existing;
  } else {
    local_layer.name = layer_name;
    local_layer.index_in_lef = static_cast<int>(db.tech.layers.size());
  }
  bool spacing_set = (local_layer.spacing > 0);

  while (idx < tokens.size()) {
    const std::string kw = toUpper(tokens[idx]);
    if (kw == "END") {
      ++idx;
      if (idx < tokens.size() && tokens[idx] == layer_name) {
        ++idx;
      }
      break;
    }
    ++idx;
    if (kw == "TYPE") {
      if (idx < tokens.size()) {
        const std::string type_val = toUpper(tokens[idx]);
        if (type_val == "ROUTING") {
          local_layer.is_routing = true;
          local_layer.is_cut = false;
        } else if (type_val == "CUT") {
          local_layer.is_cut = true;
          local_layer.is_routing = false;
        }
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "PITCH") {
      double val = 0.0;
      if (idx < tokens.size() && parseDouble(tokens[idx], val)) {
        local_layer.pitch = static_cast<int>(db.tech.micronsToDBU(val));
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "WIDTH") {
      double val = 0.0;
      if (idx < tokens.size() && parseDouble(tokens[idx], val)) {
        local_layer.width = static_cast<int>(db.tech.micronsToDBU(val));
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "MINWIDTH") {
      double val = 0.0;
      if (idx < tokens.size() && parseDouble(tokens[idx], val)) {
        local_layer.min_width = static_cast<int>(db.tech.micronsToDBU(val));
        local_layer.has_min_width = true;
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "SPACING") {
      double val = 0.0;
      if (!spacing_set && idx < tokens.size() && parseDouble(tokens[idx], val)) {
        local_layer.spacing = static_cast<int>(db.tech.micronsToDBU(val));
        spacing_set = true;
      }
      skipToSemicolon(tokens, idx);
    } else {
      skipToSemicolon(tokens, idx);
    }
  }

  if (local_layer.is_routing && !local_layer.has_min_width) {
    local_layer.min_width = local_layer.width;
  }

  if (existing) {
    *existing = local_layer;
  } else {
    db.tech.layers.push_back(std::move(local_layer));
  }
}

void parseViaBlock(const std::vector<std::string> &tokens, size_t &idx,
                   db::DesignDB &db) {
  if (idx >= tokens.size()) {
    return;
  }
  db::ViaMaster vm;
  vm.name = tokens[idx++];
  if (idx < tokens.size() && toUpper(tokens[idx]) == "DEFAULT") {
    vm.is_default = true;
    ++idx;
  }

  db::ViaLayerRects *current_vl = nullptr;
  while (idx < tokens.size()) {
    const std::string kw = toUpper(tokens[idx]);
    if (kw == "END") {
      ++idx;
      if (idx < tokens.size() && tokens[idx] == vm.name) {
        ++idx;
      }
      break;
    }
    ++idx;
    if (kw == "LAYER") {
      if (idx < tokens.size()) {
        const std::string lname = tokens[idx++];
        db::ViaLayerRects vl;
        vl.layer_name = lname;
        const db::Layer *tech_layer = db.tech.getLayerByName(lname);
        if (tech_layer) {
          vl.layer_index_in_lef = tech_layer->index_in_lef;
          if (!tech_layer->is_cut) {
            if (vm.lower_layer_index < 0 ||
                tech_layer->index_in_lef < vm.lower_layer_index) {
              vm.lower_layer_index = tech_layer->index_in_lef;
              vm.lower_layer_name = tech_layer->name;
            }
            if (vm.upper_layer_index < 0 ||
                tech_layer->index_in_lef > vm.upper_layer_index) {
              vm.upper_layer_index = tech_layer->index_in_lef;
              vm.upper_layer_name = tech_layer->name;
            }
          } else {
            vm.cut_layer_index = tech_layer->index_in_lef;
            vm.cut_layer_name = tech_layer->name;
          }
        }
        vm.layers.push_back(std::move(vl));
        current_vl = &vm.layers.back();
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "RECT") {
      if (current_vl) {
        // Optional MASK <num>
        if (idx < tokens.size() && toUpper(tokens[idx]) == "MASK") {
          idx += 2;
        }
        double xl = 0.0, yl = 0.0, xh = 0.0, yh = 0.0;
        if (idx + 3 < tokens.size() && parseDouble(tokens[idx], xl) &&
            parseDouble(tokens[idx + 1], yl) &&
            parseDouble(tokens[idx + 2], xh) &&
            parseDouble(tokens[idx + 3], yh)) {
          current_vl->rects.emplace_back(
              static_cast<int>(db.tech.micronsToDBU(xl)),
              static_cast<int>(db.tech.micronsToDBU(yl)),
              static_cast<int>(db.tech.micronsToDBU(xh)),
              static_cast<int>(db.tech.micronsToDBU(yh)));
        }
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "POLYGON") {
      if (current_vl) {
        if (idx < tokens.size() && toUpper(tokens[idx]) == "MASK") {
          idx += 2;
        }
        std::vector<double> coords;
        while (idx < tokens.size() && tokens[idx] != ";") {
          double v = 0.0;
          if (parseDouble(tokens[idx], v)) {
            coords.push_back(v);
          }
          ++idx;
        }
        if (coords.size() >= 2 && coords.size() % 2 == 0) {
          double min_x = coords[0], max_x = coords[0];
          double min_y = coords[1], max_y = coords[1];
          for (size_t k = 2; k + 1 < coords.size(); k += 2) {
            min_x = std::min(min_x, coords[k]);
            max_x = std::max(max_x, coords[k]);
            min_y = std::min(min_y, coords[k + 1]);
            max_y = std::max(max_y, coords[k + 1]);
          }
          current_vl->rects.emplace_back(
              static_cast<int>(db.tech.micronsToDBU(min_x)),
              static_cast<int>(db.tech.micronsToDBU(min_y)),
              static_cast<int>(db.tech.micronsToDBU(max_x)),
              static_cast<int>(db.tech.micronsToDBU(max_y)));
        }
      }
      skipToSemicolon(tokens, idx);
    } else {
      skipToSemicolon(tokens, idx);
    }
  }

  db.tech.via_masters.push_back(std::move(vm));
}

void parsePortBlock(const std::vector<std::string> &tokens, size_t &idx,
                    const db::Tech &tech, db::MacroPin &pin) {
  while (idx < tokens.size()) {
    const std::string kw = toUpper(tokens[idx]);
    if (kw == "END") {
      ++idx;
      break;
    }
    ++idx;
    if (kw == "POLYGON") {
      if (idx < tokens.size() && toUpper(tokens[idx]) == "MASK") {
        idx += 2;
      }
      std::vector<db::Point> poly;
      while (idx + 1 < tokens.size() && tokens[idx] != ";") {
        double x = 0.0, y = 0.0;
        if (parseDouble(tokens[idx], x) && parseDouble(tokens[idx + 1], y)) {
          poly.emplace_back(static_cast<int>(tech.micronsToDBU(x)),
                            static_cast<int>(tech.micronsToDBU(y)));
          idx += 2;
        } else {
          break;
        }
      }
      if (!poly.empty()) {
        pin.port_polygons.push_back(std::move(poly));
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "RECT") {
      if (idx < tokens.size() && toUpper(tokens[idx]) == "MASK") {
        idx += 2;
      }
      double xl = 0.0, yl = 0.0, xh = 0.0, yh = 0.0;
      if (idx + 3 < tokens.size() && parseDouble(tokens[idx], xl) &&
          parseDouble(tokens[idx + 1], yl) &&
          parseDouble(tokens[idx + 2], xh) &&
          parseDouble(tokens[idx + 3], yh)) {
        const int ixl = static_cast<int>(tech.micronsToDBU(xl));
        const int iyl = static_cast<int>(tech.micronsToDBU(yl));
        const int ixh = static_cast<int>(tech.micronsToDBU(xh));
        const int iyh = static_cast<int>(tech.micronsToDBU(yh));
        pin.port_polygons.push_back(
            {{ixl, iyl}, {ixh, iyl}, {ixh, iyh}, {ixl, iyh}});
      }
      skipToSemicolon(tokens, idx);
    } else {
      skipToSemicolon(tokens, idx);
    }
  }
}

void parseMacroPinBlock(const std::vector<std::string> &tokens, size_t &idx,
                        const db::Tech &tech, db::Macro &macro) {
  if (idx >= tokens.size()) {
    return;
  }
  db::MacroPin pin;
  pin.name = tokens[idx++];
  while (idx < tokens.size()) {
    const std::string kw = toUpper(tokens[idx]);
    if (kw == "END") {
      ++idx;
      if (idx < tokens.size() && tokens[idx] == pin.name) {
        ++idx;
      }
      break;
    }
    ++idx;
    if (kw == "DIRECTION") {
      if (idx < tokens.size()) {
        pin.direction = db::parseDirection(tokens[idx]);
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "USE") {
      if (idx < tokens.size()) {
        pin.use = toUpper(tokens[idx]);
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "PORT") {
      parsePortBlock(tokens, idx, tech, pin);
    } else {
      skipToSemicolon(tokens, idx);
    }
  }
  macro.pins.push_back(std::move(pin));
}

void parseMacroBlock(const std::vector<std::string> &tokens, size_t &idx,
                     db::DesignDB &db) {
  if (idx >= tokens.size()) {
    return;
  }
  db::Macro macro;
  macro.name = tokens[idx++];
  while (idx < tokens.size()) {
    const std::string kw = toUpper(tokens[idx]);
    if (kw == "END") {
      ++idx;
      if (idx < tokens.size() && tokens[idx] == macro.name) {
        ++idx;
      }
      break;
    }
    ++idx;
    if (kw == "ORIGIN") {
      double ox = 0.0, oy = 0.0;
      if (idx + 1 < tokens.size() && parseDouble(tokens[idx], ox) &&
          parseDouble(tokens[idx + 1], oy)) {
        macro.origin_x = static_cast<int>(db.tech.micronsToDBU(ox));
        macro.origin_y = static_cast<int>(db.tech.micronsToDBU(oy));
        macro.has_origin = true;
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "SIZE") {
      double sx = 0.0, sy = 0.0;
      if (idx + 2 < tokens.size() && parseDouble(tokens[idx], sx) &&
          toUpper(tokens[idx + 1]) == "BY" &&
          parseDouble(tokens[idx + 2], sy)) {
        macro.size_x = static_cast<int>(db.tech.micronsToDBU(sx));
        macro.size_y = static_cast<int>(db.tech.micronsToDBU(sy));
        macro.has_size = true;
      }
      skipToSemicolon(tokens, idx);
    } else if (kw == "PIN") {
      parseMacroPinBlock(tokens, idx, db.tech, macro);
    } else if (kw == "OBS") {
      while (idx < tokens.size() && toUpper(tokens[idx]) != "END") {
        ++idx;
      }
      if (idx < tokens.size() && toUpper(tokens[idx]) == "END") {
        ++idx;
      }
    } else {
      skipToSemicolon(tokens, idx);
    }
  }

  if (db::Macro *existing = db.findMacro(macro.name)) {
    *existing = std::move(macro);
  } else {
    db.macros.push_back(std::move(macro));
  }
}

} // namespace

bool readLef(const std::string &path, db::DesignDB &db) {
  std::ifstream ifs(path);
  if (!ifs.is_open()) {
    std::cerr << "[ERROR] Failed to open LEF file: " << path << std::endl;
    return false;
  }

  const std::vector<std::string> tokens = tokenizeLef(ifs);
  size_t idx = 0;
  while (idx < tokens.size()) {
    const std::string kw = toUpper(tokens[idx++]);
    if (kw == "UNITS") {
      while (idx < tokens.size()) {
        const std::string ukw = toUpper(tokens[idx]);
        if (ukw == "END") {
          ++idx;
          if (idx < tokens.size() && toUpper(tokens[idx]) == "UNITS") {
            ++idx;
          }
          break;
        }
        ++idx;
        if (ukw == "DATABASE" && idx + 1 < tokens.size() &&
            toUpper(tokens[idx]) == "MICRONS") {
          double dbu = 0.0;
          if (parseDouble(tokens[idx + 1], dbu) && dbu > 0.0) {
            db.tech.dbu_per_micron = static_cast<int>(std::llround(dbu));
          }
          skipToSemicolon(tokens, idx);
        } else {
          skipToSemicolon(tokens, idx);
        }
      }
    } else if (kw == "PROPERTYDEFINITIONS") {
      while (idx < tokens.size()) {
        if (toUpper(tokens[idx]) == "END" && idx + 1 < tokens.size() &&
            toUpper(tokens[idx + 1]) == "PROPERTYDEFINITIONS") {
          idx += 2;
          break;
        }
        ++idx;
      }
    } else if (kw == "LAYER") {
      parseLayerBlock(tokens, idx, db);
    } else if (kw == "VIA") {
      parseViaBlock(tokens, idx, db);
    } else if (kw == "VIARULE") {
      if (idx < tokens.size()) {
        const std::string vr_name = tokens[idx++];
        while (idx < tokens.size()) {
          if (toUpper(tokens[idx]) == "END" && idx + 1 < tokens.size() &&
              tokens[idx + 1] == vr_name) {
            idx += 2;
            break;
          }
          ++idx;
        }
      }
    } else if (kw == "MACRO") {
      parseMacroBlock(tokens, idx, db);
    } else if (kw == "END") {
      if (idx < tokens.size() && toUpper(tokens[idx]) == "LIBRARY") {
        ++idx;
        break;
      }
    } else {
      skipToSemicolon(tokens, idx);
    }
  }

  std::cout << "[IO] Loaded LEF: " << path << " (dbu=" << db.tech.dbu_per_micron
            << ", layers=" << db.tech.layers.size()
            << ", vias=" << db.tech.via_masters.size()
            << ", macros=" << db.macros.size() << ")" << std::endl;
  return true;
}

} // namespace io
} // namespace d2d
