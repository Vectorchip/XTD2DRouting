#include "native_db/native_db.h"

#include <algorithm>
#include <cctype>

namespace d2d {
namespace db {

namespace {

Box calculateBBox(const std::vector<Box> &rects) {
  if (rects.empty()) {
    return Box(0, 0, 0, 0);
  }
  int llx = std::numeric_limits<int>::max();
  int lly = std::numeric_limits<int>::max();
  int urx = std::numeric_limits<int>::min();
  int ury = std::numeric_limits<int>::min();
  for (const Box &r : rects) {
    llx = std::min(llx, r.llx);
    lly = std::min(lly, r.lly);
    urx = std::max(urx, r.urx);
    ury = std::max(ury, r.ury);
  }
  return Box(llx, lly, urx, ury);
}

Point computeInstOffset(const Point &placed_pt, const Point &origin,
                        Orient orient, int size_x, int size_y) {
  switch (orient) {
  case Orient::kN:
    return Point(placed_pt.x - origin.x, placed_pt.y - origin.y);
  case Orient::kW:
    return Point(placed_pt.x + origin.y + size_y, placed_pt.y - origin.x);
  case Orient::kS:
    return Point(placed_pt.x + origin.x + size_x,
                 placed_pt.y + origin.y + size_y);
  case Orient::kE:
    return Point(placed_pt.x - origin.y, placed_pt.y + origin.x + size_x);
  case Orient::kFN:
    return Point(placed_pt.x + origin.x + size_x, placed_pt.y - origin.y);
  case Orient::kFE:
    return Point(placed_pt.x + origin.y + size_y,
                 placed_pt.y + origin.x + size_x);
  case Orient::kFS:
    return Point(placed_pt.x - origin.x, placed_pt.y + origin.y + size_y);
  case Orient::kFW:
    return Point(placed_pt.x - origin.y, placed_pt.y - origin.x);
  }
  return placed_pt;
}

void applyOrientTransform(Point &pt, Orient orient, const Point &offset) {
  Point res;
  switch (orient) {
  case Orient::kN:
    res.x = offset.x + pt.x;
    res.y = offset.y + pt.y;
    break;
  case Orient::kW:
    res.x = offset.x - pt.y;
    res.y = offset.y + pt.x;
    break;
  case Orient::kS:
    res.x = offset.x - pt.x;
    res.y = offset.y - pt.y;
    break;
  case Orient::kE:
    res.x = offset.x + pt.y;
    res.y = offset.y - pt.x;
    break;
  case Orient::kFN:
    res.x = offset.x - pt.x;
    res.y = offset.y + pt.y;
    break;
  case Orient::kFE:
    res.x = offset.x - pt.y;
    res.y = offset.y - pt.x;
    break;
  case Orient::kFS:
    res.x = offset.x + pt.x;
    res.y = offset.y - pt.y;
    break;
  case Orient::kFW:
    res.x = offset.x + pt.y;
    res.y = offset.y + pt.x;
    break;
  }
  pt = res;
}

} // namespace

std::string orientToString(Orient orient) {
  switch (orient) {
  case Orient::kN:
    return "N";
  case Orient::kE:
    return "E";
  case Orient::kS:
    return "S";
  case Orient::kW:
    return "W";
  case Orient::kFN:
    return "FN";
  case Orient::kFE:
    return "FE";
  case Orient::kFS:
    return "FS";
  case Orient::kFW:
    return "FW";
  }
  return "N";
}

Orient parseOrient(const std::string &str) {
  if (str == "N")
    return Orient::kN;
  if (str == "E")
    return Orient::kE;
  if (str == "S")
    return Orient::kS;
  if (str == "W")
    return Orient::kW;
  if (str == "FN")
    return Orient::kFN;
  if (str == "FE")
    return Orient::kFE;
  if (str == "FS")
    return Orient::kFS;
  if (str == "FW")
    return Orient::kFW;
  return Orient::kN;
}

SignalDirection parseDirection(const std::string &str) {
  std::string upper = str;
  std::transform(upper.begin(), upper.end(), upper.begin(),
                 [](unsigned char ch) { return static_cast<char>(std::toupper(ch)); });
  if (upper == "INPUT")
    return SignalDirection::kInput;
  if (upper == "OUTPUT")
    return SignalDirection::kOutput;
  if (upper == "INOUT")
    return SignalDirection::kInOut;
  return SignalDirection::kUnknown;
}

Box ViaMaster::getBotBox() const {
  for (const auto &vl : layers) {
    if ((lower_layer_index >= 0 && vl.layer_index_in_lef == lower_layer_index) ||
        (!lower_layer_name.empty() && vl.layer_name == lower_layer_name)) {
      return calculateBBox(vl.rects);
    }
  }
  return Box(0, 0, 0, 0);
}

Box ViaMaster::getCutBox() const {
  for (const auto &vl : layers) {
    if ((cut_layer_index >= 0 && vl.layer_index_in_lef == cut_layer_index) ||
        (!cut_layer_name.empty() && vl.layer_name == cut_layer_name)) {
      return calculateBBox(vl.rects);
    }
  }
  return Box(0, 0, 0, 0);
}

Box ViaMaster::getTopBox() const {
  for (const auto &vl : layers) {
    if ((upper_layer_index >= 0 && vl.layer_index_in_lef == upper_layer_index) ||
        (!upper_layer_name.empty() && vl.layer_name == upper_layer_name)) {
      return calculateBBox(vl.rects);
    }
  }
  return Box(0, 0, 0, 0);
}

Box ViaMaster::getBoundingBox() const {
  std::vector<Box> rects{getCutBox(), getBotBox(), getTopBox()};
  return calculateBBox(rects);
}

int64_t Tech::micronsToDBU(double microns) const {
  if (dbu_per_micron <= 0) {
    return -1;
  }
  const double length_factor = static_cast<double>(dbu_per_micron);
  const double bias = (1.0 / length_factor) / 2.0;
  double dbu_data = 0.0;
  if (microns >= 0.0) {
    dbu_data = (microns + bias) * length_factor;
  } else {
    dbu_data = (microns - bias) * length_factor;
  }
  return static_cast<int64_t>(dbu_data);
}

double Tech::dbuToMicrons(int64_t dbu) const {
  if (dbu_per_micron <= 0) {
    return 0.0;
  }
  return static_cast<double>(dbu) / static_cast<double>(dbu_per_micron);
}

const Layer *Tech::getLayerByName(const std::string &name) const {
  for (const auto &layer : layers) {
    if (layer.name == name) {
      return &layer;
    }
  }
  return nullptr;
}

Layer *Tech::getLayerByName(const std::string &name) {
  for (auto &layer : layers) {
    if (layer.name == name) {
      return &layer;
    }
  }
  return nullptr;
}

const Layer *Tech::getLayerByLefIndex(int index) const {
  for (const auto &layer : layers) {
    if (layer.index_in_lef == index) {
      return &layer;
    }
  }
  return nullptr;
}

std::vector<const Layer *> Tech::getRoutingLayersSorted() const {
  std::vector<const Layer *> result;
  result.reserve(layers.size());
  for (const auto &layer : layers) {
    if (layer.is_routing) {
      result.push_back(&layer);
    }
  }
  std::sort(result.begin(), result.end(),
            [](const Layer *lhs, const Layer *rhs) {
              return lhs->index_in_lef < rhs->index_in_lef;
            });
  return result;
}

const ViaMaster *Tech::findViaMaster(const std::string &lower_layer,
                                     const std::string &upper_layer) const {
  const ViaMaster *fallback = nullptr;
  for (const auto &vm : via_masters) {
    if (vm.lower_layer_name == lower_layer &&
        vm.upper_layer_name == upper_layer) {
      if (vm.is_default) {
        return &vm;
      }
      if (!fallback) {
        fallback = &vm;
      }
    }
  }
  return fallback;
}

const MacroPin *Macro::findPin(const std::string &pin_name) const {
  for (const auto &pin : pins) {
    if (pin.name == pin_name) {
      return &pin;
    }
  }
  return nullptr;
}

Box Inst::getBox(const Macro *macro) const {
  int llx = 0, lly = 0, urx = 0, ury = 0;
  int size_x = (macro && macro->has_size) ? macro->size_x : 0;
  int size_y = (macro && macro->has_size) ? macro->size_y : 0;

  if (orient == Orient::kN || orient == Orient::kS ||
      orient == Orient::kFN || orient == Orient::kFS) {
    llx = x;
    lly = y;
    urx = llx + size_x;
    ury = lly + size_y;
  } else if (orient == Orient::kW || orient == Orient::kE ||
             orient == Orient::kFW || orient == Orient::kFE) {
    llx = x;
    lly = y;
    urx = llx + size_y;
    ury = lly + size_x;
  }
  return Box(llx, lly, urx, ury);
}

void Inst::transformPoint(Point &pt, const Macro *macro) const {
  const int size_x = macro ? macro->size_x : 0;
  const int size_y = macro ? macro->size_y : 0;
  const Point origin(macro ? macro->origin_x : 0, macro ? macro->origin_y : 0);
  const Point placed(x, y);
  const Point offset = computeInstOffset(placed, origin, orient, size_x, size_y);
  applyOrientTransform(pt, orient, offset);
}

void Inst::rotatePoint(Point &pt, Orient orient, const Point &origin) {
  applyOrientTransform(pt, orient, origin);
}

void Inst::rotateBox(Box &box, Orient orient, const Point &origin) {
  Point ll(box.llx, box.lly);
  Point ur(box.urx, box.ury);
  rotatePoint(ll, orient, origin);
  rotatePoint(ur, orient, origin);
  box.llx = std::min(ll.x, ur.x);
  box.urx = std::max(ll.x, ur.x);
  box.lly = std::min(ll.y, ur.y);
  box.ury = std::max(ll.y, ur.y);
}

const Macro *DesignDB::findMacro(const std::string &name) const {
  for (const auto &m : macros) {
    if (m.name == name) {
      return &m;
    }
  }
  return nullptr;
}

Macro *DesignDB::findMacro(const std::string &name) {
  for (auto &m : macros) {
    if (m.name == name) {
      return &m;
    }
  }
  return nullptr;
}

const Inst *DesignDB::findInst(const std::string &name) const {
  for (const auto &inst : instances) {
    if (inst.name == name) {
      return &inst;
    }
  }
  return nullptr;
}

Inst *DesignDB::findInst(const std::string &name) {
  for (auto &inst : instances) {
    if (inst.name == name) {
      return &inst;
    }
  }
  return nullptr;
}

Inst &DesignDB::getOrCreateInst(const std::string &name,
                                const std::string &macro_name) {
  if (Inst *existing = findInst(name)) {
    if (existing->macro_name.empty() && !macro_name.empty()) {
      existing->macro_name = macro_name;
    }
    return *existing;
  }
  Inst inst;
  inst.name = name;
  inst.macro_name = macro_name;
  instances.push_back(std::move(inst));
  return instances.back();
}

const Net *DesignDB::findNet(const std::string &name) const {
  for (const auto &net : nets) {
    if (net.name == name) {
      return &net;
    }
  }
  return nullptr;
}

Net *DesignDB::findNet(const std::string &name) {
  for (auto &net : nets) {
    if (net.name == name) {
      return &net;
    }
  }
  return nullptr;
}

} // namespace db
} // namespace d2d
