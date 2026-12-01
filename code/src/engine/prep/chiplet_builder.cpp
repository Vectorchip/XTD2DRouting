#include "engine/prep/chiplet_builder.h"

#include "engine/model/chiplet.h"
#include "engine/model/design.h"
#include "engine/model/module.h"
#include "engine/model/pin.h"
#include <algorithm>
#include <cstdint>
#include <sstream>

namespace cr {

ChipletBuilder::ChipletBuilder(Design *design, d2d::Logger *logger)
    : _design(design), _logger(logger) {}

Orient ChipletBuilder::convertOrientation(d2d::db::Orient ori) {
  switch (ori) {
  case d2d::db::Orient::kN:  return Orient::N;
  case d2d::db::Orient::kE:  return Orient::E;
  case d2d::db::Orient::kS:  return Orient::S;
  case d2d::db::Orient::kW:  return Orient::W;
  case d2d::db::Orient::kFN: return Orient::FN;
  case d2d::db::Orient::kFE: return Orient::FE;
  case d2d::db::Orient::kFS: return Orient::FS;
  case d2d::db::Orient::kFW: return Orient::FW;
  }
  return Orient::N;
}

d2d::db::Orient ChipletBuilder::convertOrientationToNative(Orient ori) {
  switch (ori) {
  case Orient::N:  return d2d::db::Orient::kN;
  case Orient::E:  return d2d::db::Orient::kE;
  case Orient::S:  return d2d::db::Orient::kS;
  case Orient::W:  return d2d::db::Orient::kW;
  case Orient::FN: return d2d::db::Orient::kFN;
  case Orient::FE: return d2d::db::Orient::kFE;
  case Orient::FS: return d2d::db::Orient::kFS;
  case Orient::FW: return d2d::db::Orient::kFW;
  }
  return d2d::db::Orient::kN;
}

void ChipletBuilder::buildFromNativeDB(const d2d::db::DesignDB &native_db) {
  _logger->info("Building chiplets from YAML data...");

  if (native_db.chiplets.empty()) {
    _logger->warn("No chiplet definitions found in database. Run read_chiplet_yaml first.");
    return;
  }

  for (const auto &spec : native_db.chiplets) {
    const d2d::db::Inst *inst = native_db.findInst(spec.inst_name);
    if (!inst) {
      _logger->warn("Chiplet " + spec.ref_name + " (instance " +
                    std::to_string(spec.instance_id) + ") has no associated Inst");
      continue;
    }
    const d2d::db::Macro *macro = native_db.findMacro(inst->macro_name);
    Chiplet *chiplet = createChipletFromSpec(spec, *inst, macro);
    if (chiplet) {
      _logger->info("Created chiplet " + std::to_string(chiplet->instanceId()) +
                    " (" + chiplet->name() + ") with " +
                    std::to_string(chiplet->modules().size()) + " modules");
    }
  }

  mapPinsToModules(native_db);
  setupPinOrder();

  _logger->info("Built " + std::to_string(_chiplet_by_instance.size()) +
                " chiplets from YAML data");
}

Chiplet *ChipletBuilder::createChipletFromSpec(const d2d::db::ChipletSpec &spec,
                                               const d2d::db::Inst &inst,
                                               const d2d::db::Macro *macro) {
  Chiplet *chiplet = new Chiplet(inst.name);
  chiplet->setCellName(spec.ref_name);
  chiplet->setInstanceId(spec.instance_id);
  chiplet->setX(inst.x);
  chiplet->setY(inst.y);
  chiplet->setDirection(convertOrientation(inst.orient));

  _design->addChiplet(chiplet);
  _chiplet_by_instance[spec.instance_id] = chiplet;
  _inst_name_to_chiplet[inst.name] = chiplet;

  d2d::db::Box inst_box = inst.getBox(macro);
  Box cr_inst_box(inst_box.llx, inst_box.urx, inst_box.lly, inst_box.ury);
  chiplet->setBoundingBox(cr_inst_box);

  d2d::db::Point origin(0, 0);
  d2d::db::Inst::rotateBox(inst_box, inst.orient, origin);
  Box cr_inst_rotated_box(inst_box.llx, inst_box.urx, inst_box.lly, inst_box.ury);
  chiplet->setRotatedBoundingBox(cr_inst_rotated_box);

  int edge_coord = 0;
  switch (chiplet->direction()) {
  case Orient::N: edge_coord = inst_box.ury; break;
  case Orient::E: edge_coord = inst_box.urx; break;
  case Orient::S: edge_coord = inst_box.lly; break;
  case Orient::W: edge_coord = inst_box.llx; break;
  default:        edge_coord = inst_box.ury; break;
  }
  chiplet->setEdgeCoord(edge_coord);

  for (const auto &mod_spec : spec.modules) {
    Module *module = createModuleFromSpec(mod_spec, chiplet);
    if (module) {
      chiplet->addModule(module);
    }
  }

  return chiplet;
}

Module *ChipletBuilder::createModuleFromSpec(const d2d::db::ModuleSpec &mod_spec,
                                             Chiplet *parent_chiplet) {
  Module *module = new Module(mod_spec.id, mod_spec.name);
  module->setChiplet(parent_chiplet);
  module->setRelativeEdge(convertOrientation(mod_spec.edge));
  module->setOffsetLongitudinal(mod_spec.offset_longitudinal);
  module->setOffsetNormal(mod_spec.offset_normal);
  module->setBumpMap(mod_spec.bump_map);
  module->setUCIE(mod_spec.ucie);
  module->setHPinPitch(mod_spec.pitch_x);
  module->setVPinPitch(mod_spec.pitch_y);
  return module;
}

void ChipletBuilder::mapPinsToModules(const d2d::db::DesignDB &native_db) {
  _logger->info("Mapping DEF/LEF pins to modules...");

  for (const auto &inst : native_db.instances) {
    auto it = _inst_name_to_chiplet.find(inst.name);
    if (it == _inst_name_to_chiplet.end()) {
      continue;
    }
    Chiplet *chiplet = it->second;
    const d2d::db::Macro *macro = native_db.findMacro(inst.macro_name);
    if (!macro) {
      _logger->warn("Instance " + inst.name + " has unknown macro " +
                    inst.macro_name);
      continue;
    }

    for (const auto &mpin : macro->pins) {
      // Exclude power/ground pins (matching Inst::getPinArray() non-PG semantics).
      if (mpin.use == "POWER" || mpin.use == "GROUND") {
        continue;
      }

      const std::string &pin_name = mpin.name;
      Module *module = nullptr;
      if (pin_name.size() >= 2 && pin_name[0] == 'M') {
        const size_t underscore_pos = pin_name.find('_', 1);
        if (underscore_pos != std::string::npos) {
          try {
            const int module_id =
                std::stoi(pin_name.substr(1, underscore_pos - 1));
            for (Module *mod : chiplet->modules()) {
              if (mod->moduleId() == module_id) {
                module = mod;
                break;
              }
            }
          } catch (...) {
            module = nullptr;
          }
        }
      }
      if (!module) {
        continue;
      }

      PinType ptype = PinType::other;
      switch (mpin.direction) {
      case d2d::db::SignalDirection::kInput:  ptype = PinType::rx; break;
      case d2d::db::SignalDirection::kOutput: ptype = PinType::tx; break;
      default:                                ptype = PinType::other; break;
      }

      Pin *crpin = new Pin(pin_name, ptype);
      _pin_map[{inst.name, pin_name}] = crpin;

      module->addPin(crpin);
      crpin->setChiplet(chiplet);
      crpin->setModule(module);
      calculatePinCenter(crpin, mpin, inst, macro);
    }
  }

  _logger->info("Mapped " + std::to_string(_pin_map.size()) +
                " pins to modules");
}

void ChipletBuilder::calculatePinCenter(Pin *crpin,
                                        const d2d::db::MacroPin &mpin,
                                        const d2d::db::Inst &inst,
                                        const d2d::db::Macro *macro) {
  if (mpin.port_polygons.empty() || mpin.port_polygons[0].empty()) {
    crpin->setCenter(0, 0);
    crpin->setRelativeCenter(0, 0);
    return;
  }

  const auto &poly = mpin.port_polygons[0];
  int64_t sum_x = 0;
  int64_t sum_y = 0;
  for (const auto &pt : poly) {
    sum_x += pt.x;
    sum_y += pt.y;
  }
  const int n = static_cast<int>(poly.size());
  d2d::db::Point centerp(static_cast<int>(sum_x / n),
                         static_cast<int>(sum_y / n));
  crpin->setRelativeCenter(centerp.x, centerp.y);

  inst.transformPoint(centerp, macro);
  crpin->setCenter(centerp.x, centerp.y);
}

void ChipletBuilder::setupPinOrder() {
  _logger->info("Setting up pin order for all modules...");

  const d2d::db::Point origin(0, 0);
  for (Chiplet *chiplet : _design->chiplets()) {
    for (Module *module : chiplet->modules()) {
      const Orient ori = module->absEdgeOri();
      const d2d::db::Orient native_ori = convertOrientationToNative(ori);
      std::vector<int> x_position;
      std::vector<int> y_position;

      for (Pin *pin : module->pins()) {
        d2d::db::Point pt(pin->center().x, pin->center().y);
        d2d::db::Inst::rotatePoint(pt, native_ori, origin);
        pin->setRotatedCenter(pt.x, pt.y);
        x_position.push_back(pt.x);
        y_position.push_back(pt.y);
      }

      std::sort(x_position.begin(), x_position.end());
      std::sort(y_position.begin(), y_position.end());
      x_position.erase(std::unique(x_position.begin(), x_position.end()),
                       x_position.end());
      y_position.erase(std::unique(y_position.begin(), y_position.end()),
                       y_position.end());

      for (Pin *pin : module->pins()) {
        const int x_index = static_cast<int>(
            std::find(x_position.begin(), x_position.end(), pin->rotatedX()) -
            x_position.begin());
        const int y_index = static_cast<int>(
            std::find(y_position.begin(), y_position.end(), pin->rotatedY()) -
            y_position.begin());
        pin->setCol(x_index);
        pin->setRow(y_index);
        pin->setAtCloserToEdgeCol((y_index % 2) == 0);
      }

      module->setPinColNum(static_cast<int>(x_position.size()));
      module->setPinRowNum(static_cast<int>(y_position.size()));
      module->setTrackColNum(module->pinColNum() + 1);
      module->createPinMap();

      _logger->info("Module " + std::to_string(module->moduleId()) +
                    ": pinRowNum=" + std::to_string(module->pinRowNum()) +
                    ", pinColNum=" + std::to_string(module->pinColNum()));
    }
  }
}

} // namespace cr
