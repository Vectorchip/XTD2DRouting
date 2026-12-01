#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

namespace d2d {
namespace db {

enum class Orient {
  kN,
  kE,
  kS,
  kW,
  kFN,
  kFE,
  kFS,
  kFW,
};

enum class SignalDirection {
  kInput,
  kOutput,
  kInOut,
  kUnknown,
};

std::string orientToString(Orient orient);
Orient parseOrient(const std::string &str);
SignalDirection parseDirection(const std::string &str);

struct Point {
  int x = 0;
  int y = 0;
  Point() = default;
  Point(int x_, int y_) : x(x_), y(y_) {}
};

struct Box {
  int llx = 0;
  int lly = 0;
  int urx = 0;
  int ury = 0;
  bool valid = true;

  Box() = default;
  Box(int llx_, int lly_, int urx_, int ury_)
      : llx(llx_), lly(lly_), urx(urx_), ury(ury_), valid(true) {}

  static Box invalid() {
    Box b;
    b.valid = false;
    return b;
  }

  bool isValid() const { return valid && llx <= urx && lly <= ury; }
  int width() const { return urx - llx; }
  int height() const { return ury - lly; }
};

struct Layer {
  std::string name;
  int index_in_lef = -1;
  bool is_routing = false;
  bool is_cut = false;
  int pitch = 0;
  int width = 0;
  int min_width = 0;
  bool has_min_width = false;
  int spacing = 0;
};

struct ViaLayerRects {
  std::string layer_name;
  int layer_index_in_lef = -1;
  std::vector<Box> rects;
};

struct ViaMaster {
  std::string name;
  bool is_default = false;
  int lower_layer_index = -1;
  int cut_layer_index = -1;
  int upper_layer_index = -1;
  std::string lower_layer_name;
  std::string cut_layer_name;
  std::string upper_layer_name;
  std::vector<ViaLayerRects> layers;

  Box getBotBox() const;
  Box getCutBox() const;
  Box getTopBox() const;
  Box getBoundingBox() const;
  int width() const { return getBoundingBox().width(); }
  int height() const { return getBoundingBox().height(); }
};

class Tech {
public:
  int dbu_per_micron = 1000;
  std::vector<Layer> layers;
  std::vector<ViaMaster> via_masters;

  int64_t micronsToDBU(double microns) const;
  double dbuToMicrons(int64_t dbu) const;

  const Layer *getLayerByName(const std::string &name) const;
  Layer *getLayerByName(const std::string &name);
  const Layer *getLayerByLefIndex(int index) const;
  std::vector<const Layer *> getRoutingLayersSorted() const;
  const ViaMaster *findViaMaster(const std::string &lower_layer,
                                 const std::string &upper_layer) const;
};

struct MacroPin {
  std::string name;
  SignalDirection direction = SignalDirection::kUnknown;
  std::string use;
  // Each port stores polygon vertices in DBU (RECTs are stored as 4-vertex polygons).
  std::vector<std::vector<Point>> port_polygons;
};

struct Macro {
  std::string name;
  int size_x = 0;
  int size_y = 0;
  int origin_x = 0;
  int origin_y = 0;
  bool has_size = false;
  bool has_origin = false;
  std::vector<MacroPin> pins;

  const MacroPin *findPin(const std::string &pin_name) const;
};

struct Inst {
  std::string name;
  std::string macro_name;
  int x = 0;
  int y = 0;
  Orient orient = Orient::kN;
  bool fixed = false;

  Box getBox(const Macro *macro) const;
  void transformPoint(Point &pt, const Macro *macro) const;

  static void rotatePoint(Point &pt, Orient orient, const Point &origin);
  static void rotateBox(Box &box, Orient orient, const Point &origin);
};

struct ModuleSpec {
  int id = -1;
  std::string name;
  Orient edge = Orient::kN;
  int offset_longitudinal = 0;
  int offset_normal = 0;
  std::string bump_map;
  int pitch_x = 0;
  int pitch_y = 0;
  int bump_radius = 0;
  bool ucie = false;
};

struct ChipletSpec {
  std::string ref_name;
  int instance_id = -1;
  std::string inst_name;
  int width = 0;
  int height = 0;
  int x = 0;
  int y = 0;
  Orient orient = Orient::kN;
  double power = 0.0;
  double max_temperature = 370.0;
  std::vector<ModuleSpec> modules;
};

struct ModuleConnectionSpec {
  int chiplet_a_inst = -1;
  int chiplet_a_module_id = -1;
  int chiplet_b_inst = -1;
  int chiplet_b_module_id = -1;
  std::string matcher;
};

struct NetPinRef {
  std::string inst_name;
  std::string pin_name;
};

struct RoutedWire {
  std::string layer_name;
  int x1 = 0;
  int y1 = 0;
  int x2 = 0;
  int y2 = 0;
  int width = 0;
};

struct RoutedVia {
  std::string upper_layer_name;
  int x = 0;
  int y = 0;
  std::string via_master_name;
};

struct Net {
  std::string name;
  std::vector<NetPinRef> pins;
  std::string use = "SIGNAL";
  std::string route_class;
  std::vector<RoutedWire> wires;
  std::vector<RoutedVia> vias;

  void clearRouting() {
    wires.clear();
    vias.clear();
  }
};

class DesignDB {
public:
  std::string design_name = "Design";
  std::vector<Point> die_area_polygon;
  Box die_area;
  bool has_route_class_property_def = false;

  Tech tech;
  std::vector<Macro> macros;
  std::vector<Inst> instances;
  std::vector<Net> nets;
  std::vector<ChipletSpec> chiplets;
  std::vector<ModuleConnectionSpec> connections;

  const Macro *findMacro(const std::string &name) const;
  Macro *findMacro(const std::string &name);
  const Inst *findInst(const std::string &name) const;
  Inst *findInst(const std::string &name);
  Inst &getOrCreateInst(const std::string &name, const std::string &macro_name);
  const Net *findNet(const std::string &name) const;
  Net *findNet(const std::string &name);
};

} // namespace db
} // namespace d2d
