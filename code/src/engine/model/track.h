#pragma once

#include "engine/model/pin.h"
#include "engine/model/point.h"
#include <cmath>
#include <deque>
#include <vector>

namespace cr {

class Chiplet;
class Module;
class Net;
class Layer;

class EP {
public:
  explicit EP(Pin *pin) {
    _pin = pin;
    _at_closer_to_edge_col = pin->atCloserToEdgeCol();
    _row = pin->row();
    _col = pin->col();
  }

  bool operator<(const EP &b) const {
    if (_at_track_left ^ b._at_track_left)
      return _at_track_left;
    if (_row > b._row)
      return !_at_track_left;
    if (_row < b._row)
      return _at_track_left;
    if (_at_closer_to_edge_col)
      return _at_track_left;
    return !_at_track_left;
  }

  bool operator>(const EP &b) const { return !operator<(b); }

  Pin *_pin = nullptr;
  int _row = -1;
  int _col = -1;
  bool _at_track_left = false;
  bool _at_closer_to_edge_col = false;
};

class Track {
public:
  Track(Chiplet *chiplet, Layer *layer)
      : _chiplet(chiplet), _module(nullptr), _layer(layer) {}
  Track(Module *module, Layer *layer);
  ~Track() {
    for (EP *ep : _eps)
      delete ep;
  }

  void addPin(Pin *pin);
  Box getRotatedBoundingBox() const;

  Chiplet *_chiplet = nullptr;
  Module *_module = nullptr;
  Layer *_layer = nullptr;
  int _index = -1;
  std::deque<EP *> _eps;
  std::vector<Net *> _nets;
};

class Wire {
public:
  Wire(int x_start, int y_start, int x_end, int y_end)
      : _start(x_start, y_start), _end(x_end, y_end) {}
  Wire(const Point &start, const Point &end) : _start(start), _end(end) {}
  Wire(const Wire &w) = default;

  double length() const {
    return std::sqrt(std::pow(_start.x - _end.x, 2) +
                     std::pow(_start.y - _end.y, 2));
  }

  Point _start;
  Point _end;
  Layer *_routing_layer = nullptr;
};

class Via {
public:
  Via(const Point &point, int layer_z) : _point(point), _layer_z(layer_z) {}
  Point _point;
  int _layer_z = 0;
};

} // namespace cr
