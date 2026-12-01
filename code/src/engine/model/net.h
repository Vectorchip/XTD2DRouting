#pragma once

#include "engine/model/track.h"
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace cr {

class Pin;
class Layer;
class Chiplet;

class Net {
public:
  explicit Net(const std::string &name)
      : _name(name), _pins(nullptr, nullptr), _routing_layer(nullptr),
        _route_class("default"), _xt_critical(false) {}

  ~Net() {
    deleteAllWires();
    for (Via *via : _vias)
      delete via;
  }

  std::string name() const { return _name; }
  void setName(const std::string &name) { _name = name; }

  std::pair<Pin *, Pin *> pins() const { return _pins; }
  Pin *pin0() const { return _pins.first; }
  Pin *pin1() const { return _pins.second; }

  void setRoutingLayer(Layer *l) { _routing_layer = l; }
  Layer *routingLayer() const { return _routing_layer; }

  Pin *oppositePin(Pin *pin) const {
    return pin == _pins.first ? _pins.second
                              : (pin == _pins.second ? _pins.first : nullptr);
  }
  void setPins(Pin *pin1, Pin *pin2) { _pins = std::make_pair(pin1, pin2); }

  int wireNum() const { return static_cast<int>(_wires.size()); }
  std::vector<Wire *> &wires() { return _wires; }
  void addWire(Wire *wire) { _wires.push_back(wire); }

  void deleteAllWires() {
    for (Wire *wire : _wires)
      delete wire;
    _wires.clear();
  }

  double netLength() const {
    double len = 0.0;
    for (Wire *wire : _wires)
      len += wire->length();
    return len;
  }

  void addVia(Via *via) { _vias.push_back(via); }
  std::vector<Via *> &vias() { return _vias; }

  const std::string &routeClass() const { return _route_class; }
  void setRouteClass(const std::string &route_class) {
    _route_class = route_class;
  }
  bool isXTCritical() const { return _xt_critical; }
  void setXTCritical(bool xt_critical) { _xt_critical = xt_critical; }

private:
  std::string _name;
  std::pair<Pin *, Pin *> _pins;
  std::vector<Wire *> _wires;
  std::vector<Via *> _vias;
  Layer *_routing_layer;
  std::string _route_class;
  bool _xt_critical;
};

} // namespace cr
