#pragma once

#include "engine/logger.h"
#include "engine/model/enums.h"
#include "native_db/native_db.h"
#include <map>
#include <string>
#include <utility>

namespace cr {

class Design;
class Chiplet;
class Module;
class Pin;

class ChipletBuilder {
public:
  using PinKey = std::pair<std::string, std::string>; // (inst_name, pin_name)

  ChipletBuilder(Design *design, d2d::Logger *logger);
  ~ChipletBuilder() = default;

  void buildFromNativeDB(const d2d::db::DesignDB &native_db);

  const std::map<PinKey, Pin *> &getPinMap() const { return _pin_map; }

  static Orient convertOrientation(d2d::db::Orient ori);
  static d2d::db::Orient convertOrientationToNative(Orient ori);

private:
  Chiplet *createChipletFromSpec(const d2d::db::ChipletSpec &spec,
                                 const d2d::db::Inst &inst,
                                 const d2d::db::Macro *macro);
  Module *createModuleFromSpec(const d2d::db::ModuleSpec &mod_spec,
                               Chiplet *parent_chiplet);
  void mapPinsToModules(const d2d::db::DesignDB &native_db);
  void calculatePinCenter(Pin *crpin, const d2d::db::MacroPin &mpin,
                          const d2d::db::Inst &inst,
                          const d2d::db::Macro *macro);
  void setupPinOrder();

  Design *_design;
  d2d::Logger *_logger;
  std::map<int, Chiplet *> _chiplet_by_instance;
  std::map<std::string, Chiplet *> _inst_name_to_chiplet;
  std::map<PinKey, Pin *> _pin_map;
};

} // namespace cr
