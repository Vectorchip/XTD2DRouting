#include "engine/prep/track_manager.h"

#include "engine/model/chiplet.h"
#include "engine/model/design.h"
#include "engine/model/layer.h"
#include "engine/model/module.h"
#include <algorithm>
#include <cmath>

namespace cr {

void TrackManager::createTracksForChiplet(Chiplet *chiplet, Design *design) {
  for (Module *module : chiplet->modules()) {
    createTracksForModule(module, design);
  }
}

void TrackManager::createTracksForModule(Module *module, Design *design) {
  const int track_col = module->pinColNum() + 1;
  for (int layer = 0; layer < design->signalLayerNum(); ++layer) {
    Layer *signal_layer = design->signalLayerByZ(layer);
    for (int index = 0; index < track_col; ++index) {
      Track *track = new Track(module, signal_layer);
      track->_index = index;
      module->addTrack(track);
    }
  }
}

void TrackManager::setViaSize(Design *design, const d2d::db::Tech &tech) {
  int module_via_size = 0;
  for (const auto &via_master : tech.via_masters) {
    if (!via_master.is_default) {
      continue;
    }
    module_via_size =
        std::max(module_via_size, calculateViaMasterSize(via_master));
  }

  for (int layer_z = 0; layer_z < design->signalLayerNum(); ++layer_z) {
    Layer *signal_layer = design->signalLayerByZ(layer_z);
    if (signal_layer == nullptr) {
      continue;
    }
    const d2d::db::Layer *routing_layer =
        tech.getLayerByName(signal_layer->name());
    int routing_via_size = resolveRoutingLayerViaSize(tech, routing_layer);
    if (routing_via_size == 0) {
      routing_via_size = module_via_size;
    }
    signal_layer->setViaSize(routing_via_size);
    module_via_size = std::max(module_via_size, routing_via_size);
  }

  const int via_spacing = design->layer(0)->viaSpacing();
  for (Chiplet *cl : design->chiplets()) {
    for (Module *module : cl->modules()) {
      module->setViaSize(module_via_size);
      module->setViaSpacing(via_spacing);
    }
  }
}

void TrackManager::calculateTrackCapacity(Chiplet *cl, Design * /*design*/,
                                          const d2d::db::Tech &tech,
                                          bool snaked_wiring) {
  if (cl->modules().empty()) {
    return;
  }

  for (Module *module : cl->modules()) {
    const Orient ori = cl->direction();
    const d2d::db::Layer *first_routing_layer = getFirstRoutingLayer(tech);
    if (first_routing_layer == nullptr) {
      continue;
    }

    const int min_pitch = first_routing_layer->pitch;
    const int wire_width = first_routing_layer->min_width;
    const int wire_spacing = first_routing_layer->spacing;
    const int min_straight_len = std::max(1, min_pitch / 2);

    const int via_size = module->viaSize();
    const int via_spacing = module->viaSpacing();
    const double foreign_via_clearance =
        0.5 * static_cast<double>(via_size) + static_cast<double>(via_spacing) +
        0.5 * static_cast<double>(wire_width);

    int pin_x_pitch = 0;
    int pin_y_pitch = 0;
    calculatePinPitch(cl, module, pin_x_pitch, pin_y_pitch);

    module->setHPinPitch(pin_x_pitch);
    module->setVPinPitch(pin_y_pitch);

    const int v_snaked_capacity = calculateSnakedGreedyCapacity(
        pin_x_pitch, pin_y_pitch, min_pitch, min_straight_len,
        foreign_via_clearance);
    const int h_snaked_capacity = calculateSnakedGreedyCapacity(
        pin_y_pitch, pin_x_pitch, min_pitch, min_straight_len,
        foreign_via_clearance);
    const int v_straight_capacity = calculateStraightCapacity(
        module, pin_x_pitch, min_pitch, wire_width, wire_spacing);
    const int h_straight_capacity = calculateStraightCapacity(
        module, pin_y_pitch, min_pitch, wire_width, wire_spacing);

    if (snaked_wiring) {
      const int v_track_capacity =
          std::min(v_snaked_capacity, v_straight_capacity);
      const int h_track_capacity =
          std::min(h_snaked_capacity, h_straight_capacity);

      if (ori == Orient::N || ori == Orient::S) {
        module->setVTrackCapacity(v_track_capacity);
        module->setHTrackCapacity(h_track_capacity);
      } else {
        module->setHTrackCapacity(v_track_capacity);
        module->setVTrackCapacity(h_track_capacity);
      }
    } else {
      const int v_track_capacity = v_straight_capacity;
      const int h_track_capacity = h_straight_capacity;

      if (ori == Orient::N || ori == Orient::S) {
        module->setVTrackCapacity(v_track_capacity);
        module->setHTrackCapacity(h_track_capacity);
      } else {
        module->setHTrackCapacity(v_track_capacity);
        module->setVTrackCapacity(h_track_capacity);
      }
    }
  }
}

int TrackManager::calculateSnakedGreedyCapacity(int grid_width, int grid_height,
                                                int min_pitch,
                                                int min_straight_len,
                                                double foreign_via_clearance) {
  if (grid_width <= 0 || grid_height <= 0 || min_pitch <= 0) {
    return 0;
  }

  const double kSqrt2 = std::sqrt(2.0);
  const double q_step = kSqrt2 * static_cast<double>(min_pitch);
  const double endpoint_floor =
      static_cast<double>(std::max(1, min_straight_len));
  const double via_floor = kSqrt2 * std::max(0.0, foreign_via_clearance);
  const double q_min = std::max(endpoint_floor, via_floor);
  const double q_max = std::min(
      static_cast<double>(grid_width + grid_height) - endpoint_floor,
      static_cast<double>(grid_width + grid_height) - via_floor);
  constexpr double kEps = 1e-6;
  if (q_min > q_max + kEps) {
    return 0;
  }

  int capacity = 0;
  double q = q_min;
  while (q <= q_max + kEps) {
    ++capacity;
    q += q_step;
  }
  return capacity;
}

int TrackManager::calculateStraightCapacity(Module *module, int pin_x_pitch,
                                            int min_pitch, int wire_width,
                                            int wire_spacing) {
  const int via_size = module->viaSize();
  const int via_spacing = module->viaSpacing();
  const int usable = pin_x_pitch - via_size / 2 - via_spacing - wire_width -
                     wire_spacing;
  if (usable < 0 || min_pitch <= 0) {
    return 0;
  }
  return std::max(0, usable / min_pitch + 1);
}

void TrackManager::calculatePinPitch(Chiplet *cl, Module *module,
                                     int &pin_x_pitch, int &pin_y_pitch) {
  if (module == nullptr) {
    pin_x_pitch = 0;
    pin_y_pitch = 0;
    return;
  }
  const Orient ori = cl->direction();
  if (ori == Orient::N || ori == Orient::S) {
    pin_x_pitch = module->hPinPitch();
    pin_y_pitch = module->vPinPitch();
  } else {
    pin_x_pitch = module->vPinPitch();
    pin_y_pitch = module->hPinPitch();
  }
}

const d2d::db::Layer *
TrackManager::getFirstRoutingLayer(const d2d::db::Tech &tech) {
  for (const auto &layer : tech.layers) {
    if (layer.is_routing) {
      return &layer;
    }
  }
  return nullptr;
}

int TrackManager::calculateViaMasterSize(const d2d::db::ViaMaster &via_master) {
  const d2d::db::Box bbox = via_master.getBoundingBox();
  if (!bbox.isValid()) {
    return 0;
  }
  return std::max(bbox.width(), bbox.height());
}

int TrackManager::resolveRoutingLayerViaSize(
    const d2d::db::Tech &tech, const d2d::db::Layer *routing_layer) {
  if (routing_layer == nullptr) {
    return 0;
  }
  int via_size = 0;
  for (const auto &via_master : tech.via_masters) {
    if (!via_master.is_default) {
      continue;
    }
    if (via_master.lower_layer_name == routing_layer->name ||
        via_master.upper_layer_name == routing_layer->name) {
      via_size = std::max(via_size, calculateViaMasterSize(via_master));
    }
  }
  return via_size;
}

} // namespace cr
