#pragma once

#include "engine/model/chiplet.h"
#include "engine/model/layer.h"
#include "engine/model/mpair.h"
#include "engine/model/net.h"
#include <map>
#include <string>
#include <vector>

namespace cr {

class Design {
public:
  ~Design() {
    for (Chiplet *cl : _chiplets)
      delete cl;
    for (Mpair *mp : _mpairs)
      delete mp;
    for (Net *net : _nets)
      delete net;
    for (Layer *layer : _layers)
      delete layer;
  }

  std::vector<Chiplet *> &chiplets() { return _chiplets; }
  const std::vector<Chiplet *> &chiplets() const { return _chiplets; }
  void addChiplet(Chiplet *chiplet) { _chiplets.push_back(chiplet); }

  std::vector<Mpair *> &mpairs() { return _mpairs; }
  const std::vector<Mpair *> &mpairs() const { return _mpairs; }
  void addMpair(Mpair *mpair) { _mpairs.push_back(mpair); }

  std::vector<Net *> &nets() { return _nets; }
  const std::vector<Net *> &nets() const { return _nets; }
  void addNet(Net *net) {
    _nets.push_back(net);
    _name_to_net[net->name()] = net;
  }
  Net *net(const std::string &name) const {
    auto it = _name_to_net.find(name);
    return it != _name_to_net.end() ? it->second : nullptr;
  }

  int layerNum() const { return _layer_num; }
  void setLayerNum(int l) { _layer_num = l; }

  std::vector<int> &signalRoutingLayerIds() { return _signal_routing_layer_ids; }
  const std::vector<int> &signalRoutingLayerIds() const {
    return _signal_routing_layer_ids;
  }
  int signalLayerNum() const {
    return static_cast<int>(_signal_routing_layer_ids.size());
  }

  std::vector<int> &stripelineRoutingLayerIds() {
    return _stripeline_routing_layer_ids;
  }

  void addLayer(Layer *layer) { _layers.push_back(layer); }
  Layer *layer(int index) const { return _layers[index]; }
  Layer *signalLayerByZ(int index) const {
    return _layers[_signal_routing_layer_ids[index]];
  }

  void layersAssort() {
    int current_id = 0;
    if (layerNum() == 1) {
      _signal_routing_layer_ids.push_back(0);
    } else {
      while (current_id < layerNum()) {
        _stripeline_routing_layer_ids.push_back(current_id++);
        _signal_routing_layer_ids.push_back(current_id++);
      }
      if (current_id > layerNum()) {
        _signal_routing_layer_ids.pop_back();
      }
    }
  }

private:
  std::vector<Chiplet *> _chiplets;
  std::vector<Mpair *> _mpairs;
  std::vector<Net *> _nets;
  std::vector<Layer *> _layers;
  std::vector<int> _signal_routing_layer_ids;
  std::vector<int> _stripeline_routing_layer_ids;
  std::map<std::string, Net *> _name_to_net;
  int _layer_num = 0;
};

} // namespace cr
