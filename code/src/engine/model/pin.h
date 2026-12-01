#pragma once

#include "engine/model/enums.h"
#include "engine/model/point.h"
#include <string>

namespace cr {

class Net;
class Chiplet;
class Module;

class Pin {
public:
  Pin(const std::string &name, PinType ptype)
      : _name(name), _center(), _rotated_center(), _type(ptype) {}

  const std::string &name() const { return _name; }
  void setName(const std::string &name) { _name = name; }

  int row() const { return _row; }
  void setRow(int row) { _row = row; }

  int col() const { return _col; }
  void setCol(int col) { _col = col; }

  void setAtCloserToEdgeCol(bool v) { _at_closer_to_edge_col = v; }
  bool atCloserToEdgeCol() const { return _at_closer_to_edge_col; }

  Point &relativeCenter() { return _relative_center; }
  void setRelativeCenter(const Point &center) { _relative_center = center; }
  void setRelativeCenter(int x, int y) {
    _relative_center.x = x;
    _relative_center.y = y;
  }

  Point &center() { return _center; }
  const Point &center() const { return _center; }
  void setCenter(const Point &center) { _center = center; }
  void setCenter(int x, int y) {
    _center.x = x;
    _center.y = y;
  }
  int x() const { return _center.getX(); }
  int y() const { return _center.getY(); }

  const Point &rotatedCenter() const { return _rotated_center; }
  void setRotatedCenter(const Point &center) { _rotated_center = center; }
  void setRotatedCenter(int x, int y) {
    _rotated_center.x = x;
    _rotated_center.y = y;
  }
  int rotatedX() const { return _rotated_center.getX(); }
  int rotatedY() const { return _rotated_center.getY(); }

  const PinType &type() const { return _type; }
  void setType(const PinType &type) { _type = type; }

  Net *net() const { return _net; }
  void setNet(Net *net) { _net = net; }

  Chiplet *chiplet() const { return _chiplet; }
  void setChiplet(Chiplet *chiplet) { _chiplet = chiplet; }

  Module *module() const { return _module; }
  void setModule(Module *module) { _module = module; }

  Pin *connectedPin();

  void setEscapeFromRight(bool v) { _escape_from_right = v; }
  bool escapeFromRight() const { return _escape_from_right; }

private:
  std::string _name;
  int _row = -1;
  int _col = -1;
  Point _relative_center;
  Point _center;
  Point _rotated_center;
  PinType _type = PinType::other;
  Chiplet *_chiplet = nullptr;
  Module *_module = nullptr;
  Net *_net = nullptr;
  bool _at_closer_to_edge_col = false;
  bool _escape_from_right = false;
};

} // namespace cr
