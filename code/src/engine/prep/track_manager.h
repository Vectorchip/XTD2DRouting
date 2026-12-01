#pragma once

#include "native_db/native_db.h"

namespace cr {

class Chiplet;
class Module;
class Design;

class TrackManager {
public:
  TrackManager() = default;
  ~TrackManager() = default;

  void createTracksForChiplet(Chiplet *chiplet, Design *design);
  void createTracksForModule(Module *module, Design *design);
  void calculateTrackCapacity(Chiplet *chiplet, Design *design,
                              const d2d::db::Tech &tech, bool snaked_wiring);
  void setViaSize(Design *design, const d2d::db::Tech &tech);

private:
  int calculateSnakedGreedyCapacity(int grid_width, int grid_height,
                                    int min_pitch, int min_straight_len,
                                    double foreign_via_clearance);
  int calculateStraightCapacity(Module *module, int pin_x_pitch, int min_pitch,
                                int wire_width, int wire_spacing);
  void calculatePinPitch(Chiplet *cl, Module *module, int &pin_x_pitch,
                         int &pin_y_pitch);
  const d2d::db::Layer *getFirstRoutingLayer(const d2d::db::Tech &tech);
  int calculateViaMasterSize(const d2d::db::ViaMaster &via_master);
  int resolveRoutingLayerViaSize(const d2d::db::Tech &tech,
                                 const d2d::db::Layer *routing_layer);
};

} // namespace cr
