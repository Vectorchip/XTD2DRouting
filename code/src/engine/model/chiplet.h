#pragma once

#include "engine/model/enums.h"
#include "engine/model/layer.h"
#include "engine/model/module.h"
#include "engine/model/net.h"
#include "engine/model/pin.h"
#include "engine/model/point.h"
#include <string>
#include <vector>

namespace cr {

class Chiplet {
public:
  explicit Chiplet(const std::string &name) : _name(name) {}
  ~Chiplet() {
    for (Module *module : _modules)
      delete module;
  }

  std::string &name() { return _name; }
  const std::string &name() const { return _name; }

  std::string &cellName() { return _cell_name; }
  void setCellName(const std::string &cell_name) { _cell_name = cell_name; }

  Orient direction() const { return _direction; }
  void setDirection(Orient direction) { _direction = direction; }

  int instanceId() const { return _instance_id; }
  void setInstanceId(int id) { _instance_id = id; }

  int x() const { return _x; }
  void setX(int x) { _x = x; }
  int y() const { return _y; }
  void setY(int y) { _y = y; }

  std::vector<Module *> &modules() { return _modules; }
  const std::vector<Module *> &modules() const { return _modules; }
  void addModule(Module *module) {
    _modules.push_back(module);
    module->setChiplet(this);
  }
  Module *module(int module_id) {
    for (Module *mod : _modules) {
      if (mod->moduleId() == module_id)
        return mod;
    }
    return nullptr;
  }

  Pin *pin(int module_id, int row, int col) {
    Module *mod = module(module_id);
    return mod ? mod->pin(row, col) : nullptr;
  }

  void setConnectedChiplet(Chiplet *c) { _connected_chiplet = c; }
  Chiplet *connectedChiplet() const { return _connected_chiplet; }

  void setEdgeCoord(int c) { _edge_coord = c; }
  int edgeCoord() const { return _edge_coord; }

  Box &boundingBox() { return _bounding_box; }
  const Box &boundingBox() const { return _bounding_box; }
  Box &rotatedBoundingBox() { return _rotated_bounding_box; }
  const Box &rotatedBoundingBox() const { return _rotated_bounding_box; }
  void setBoundingBox(const Box &box) { _bounding_box = box; }
  void setRotatedBoundingBox(const Box &box) { _rotated_bounding_box = box; }

  int pinColCoord(int col_index, bool is_rotated) const;

  Track *track(int module_id, int layer, int track_index) {
    Module *mod = module(module_id);
    return mod ? mod->track(layer, track_index) : nullptr;
  }

private:
  std::string _name;
  std::string _cell_name;
  int _instance_id = -1;
  int _x = 0;
  int _y = 0;
  Orient _direction = Orient::N;
  int _edge_coord = 0;
  Chiplet *_connected_chiplet = nullptr;
  std::vector<Module *> _modules;
  Box _bounding_box;
  Box _rotated_bounding_box;
};

} // namespace cr
