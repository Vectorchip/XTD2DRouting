#pragma once

#include "engine/model/module.h"
#include "engine/model/net.h"
#include "engine/model/pin.h"
#include <map>
#include <utility>
#include <vector>

namespace cr {

class Mpair {
public:
  void setMPair(Module *m0, Module *m1) { _mpair = std::make_pair(m0, m1); }
  std::pair<Module *, Module *> &mpair() { return _mpair; }
  Module *module0() const { return _mpair.first; }
  Module *module1() const { return _mpair.second; }

  void addNet(Net *net) {
    _nets.push_back(net);
    _net_to_id[net] = static_cast<int>(_nets.size()) - 1;
  }
  int netId(Net *net) const {
    auto it = _net_to_id.find(net);
    return it != _net_to_id.end() ? it->second : -1;
  }
  Net *net(int id) const { return _nets[id]; }
  std::vector<Net *> &nets() { return _nets; }
  const std::vector<Net *> &nets() const { return _nets; }
  int netNum() const { return static_cast<int>(_nets.size()); }

  Pin *m0PinOfNet(int net_id) const {
    Pin *pin = _nets[net_id]->pin0();
    return pin->module() == _mpair.first ? pin : _nets[net_id]->pin1();
  }

  Pin *m1PinOfNet(int net_id) const {
    Pin *pin = _nets[net_id]->pin1();
    return pin->module() == _mpair.second ? pin : _nets[net_id]->pin0();
  }

  void setPreferVRouting(bool v) { _pref_v_routing = v; }
  bool preferVRouting() const { return _pref_v_routing; }

private:
  std::pair<Module *, Module *> _mpair{nullptr, nullptr};
  std::vector<Net *> _nets;
  std::map<Net *, int> _net_to_id;
  bool _pref_v_routing = false;
};

} // namespace cr
