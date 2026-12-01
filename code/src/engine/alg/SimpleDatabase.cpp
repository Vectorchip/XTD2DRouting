#include "SimpleDatabase.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <unordered_set>

// Internal routing model headers
#include "engine/model/chiplet.h"
#include "engine/model/design.h"
#include "engine/model/enums.h"
#include "engine/model/layer.h"
#include "engine/model/mpair.h"
#include "engine/model/net.h"
#include "engine/model/pin.h"

// Native physical design database
#include "native_db/native_db.h"

namespace {

// Set to a positive width to force the outer extension track width.
constexpr int kOuterTrackWidthOverride = 0;

int orientToDegrees(cr::Orient orient) {
  switch (orient) {
  case cr::Orient::N:
  case cr::Orient::FN:
    return 0;
  case cr::Orient::E:
  case cr::Orient::FE:
    return 90;
  case cr::Orient::S:
  case cr::Orient::FS:
    return 180;
  case cr::Orient::W:
  case cr::Orient::FW:
    return 270;
  default:
    throw std::runtime_error("Unsupported orientation encountered.");
  }
}

Box makeBoxFrom(const cr::Box &src) {
  return Box(static_cast<double>(src.llx), static_cast<double>(src.lly),
             static_cast<double>(src.urx), static_cast<double>(src.ury));
}

int ceilDiv(int numerator, int denominator) {
  if (denominator <= 0) {
    return std::numeric_limits<int>::max();
  }
  return (numerator + denominator - 1) / denominator;
}

double resolveOuterTrackWidth(double default_width) {
  if (kOuterTrackWidthOverride > 0) {
    return static_cast<double>(kOuterTrackWidthOverride);
  }
  return default_width;
}

} // namespace

SimpleDatabase::SimpleDatabase() {
  m_cgr_design = nullptr;    // Routing design model pointer
  m_target_mpair = nullptr;  // Target module-pair pointer
  m_net_index_built = false; // Net index initialization flag
}

SimpleDatabase::~SimpleDatabase() {
  // Destructor
}

void SimpleDatabase::setCGRDesign(void *design) {
  m_cgr_design = static_cast<cr::Design *>(design);
}

void SimpleDatabase::setTargetMpair(void *mpair) {
  m_target_mpair = static_cast<cr::Mpair *>(mpair);
}

void SimpleDatabase::setNativeDB(d2d::db::DesignDB *native_db) {
  m_native_db = native_db;
}

bool SimpleDatabase::loadDataFromDBBase() {
  std::cout << "[INFO] Loading data from CGR database..." << std::endl;
  m_net_index_built = false;

  // Verify that the routing design model is set.
  if (!m_cgr_design) {
    std::cerr << "[ERROR] CGR design data not set. Call setCGRDesign() first."
              << std::endl;
    return false;
  }

    // ========================
    // 1. Extract technology parameters
    // ========================
    const auto &layers = m_cgr_design->signalRoutingLayerIds();
    tech_params.num_layers = layers.size();

    if (tech_params.num_layers == 0) {
      std::cerr << "[ERROR] No signal routing layers found in CGR design."
                << std::endl;
      return false;
    }
    std::cout << "[INFO] Found " << tech_params.num_layers
              << " signal routing layers." << std::endl;

    tech_params.wire_width = m_cgr_design->signalLayerByZ(0)->wireWidth();
    tech_params.via_segment_gap =
        m_cgr_design->signalLayerByZ(0)->viaSpacing() +
        tech_params.wire_width / 2;
    tech_params.min_pitch = m_cgr_design->signalLayerByZ(0)->minPitch();
    for (int layer = 1; layer < m_cgr_design->signalLayerNum(); ++layer) {
      tech_params.min_pitch =
          std::min(tech_params.min_pitch,
                   m_cgr_design->signalLayerByZ(layer)->minPitch());
    }

    // ========================
    // 2. Extract chiplet/module metadata and capacity parameters
    // ========================
    if (m_target_mpair == nullptr) {
      std::cerr << "[ERROR] Target module pair is not set." << std::endl;
      return false;
    }

    cr::Module *module1 = m_target_mpair->module0();
    cr::Module *module2 = m_target_mpair->module1();
    if (!module1 || !module2) {
      std::cerr << "[ERROR] Invalid module pair supplied to SimpleDatabase."
                << std::endl;
      return false;
    }

    cr::Chiplet *chiplet1 = module1->chiplet();
    cr::Chiplet *chiplet2 = module2->chiplet();
    if (!chiplet1 || !chiplet2) {
      std::cerr << "[ERROR] Modules in mpair are not attached to chiplets."
                << std::endl;
      return false;
    }

    std::cout << "[INFO] Using specified Mpair: Module " << module1->name()
              << " <-> Module " << module2->name() << std::endl;
    std::cout << "[INFO] Identified Chiplet1: " << chiplet1->name()
              << ", Chiplet2: " << chiplet2->name() << std::endl;

    module_dims = ModulePairInfo{}; // reset context

    auto populate_chiplet_layout = [&](cr::Chiplet *chiplet,
                                       ChipletLayout &layout) {
      layout.chiplet_idx = chiplet->instanceId();
      layout.box = makeBoxFrom(chiplet->boundingBox());
      layout.die_edge_direction = chiplet->direction();
    };

    populate_chiplet_layout(chiplet1, module_dims.chiplet1_layout);
    populate_chiplet_layout(chiplet2, module_dims.chiplet2_layout);

    auto populate_module_context = [&](cr::Module *module, ModuleContext &ctx,
                                       int chiplet_idx) {
      ctx.name = module->name();
      ctx.chiplet_idx = chiplet_idx;
      ctx.die_edge_direction = module->absEdgeOri();
      ctx.bounding_box = makeBoxFrom(module->chiplet()->boundingBox());
      ctx.num_cols = module->pinColNum();
      ctx.num_rows = module->pinRowNum();
      ctx.v_track_capacity = module->vTrackCapacity();
      ctx.h_track_capacity = module->hTrackCapacity();
      ctx.physical_params.h_bump_pitch = module->hPinPitch();
      ctx.physical_params.v_bump_pitch = module->vPinPitch();
      ctx.physical_params.via_radius = module->viaSize() / 2;

      ctx.bump_positions_abs.clear();
      ctx.bump_positions_rel.clear();
      auto &pins = module->pins();
      ctx.bump_positions_abs.reserve(pins.size());
      ctx.bump_positions_rel.reserve(pins.size());
      for (cr::Pin *pin : pins) {
        Point2D abs_p(pin->x(), pin->y());
        ctx.bump_positions_abs.push_back(abs_p);
        ctx.bump_positions_rel.push_back(
            transformToRelative(abs_p, ctx.chiplet_idx));
      }

      ctx.tracks.clear(); // will be populated during geometry init
    };

    populate_module_context(module1, module_dims.module1, 1);
    populate_module_context(module2, module_dims.module2, 2);

    tech_params.cap_v_1_max = module_dims.module1.v_track_capacity;
    tech_params.cap_v_1 = tech_params.cap_v_1_max;
    tech_params.cap_h_1 = module_dims.module1.h_track_capacity;
    tech_params.cap_v_2_max = module_dims.module2.v_track_capacity;
    tech_params.cap_v_2 = tech_params.cap_v_2_max;
    tech_params.cap_h_2 = module_dims.module2.h_track_capacity;

    // ========================
    // 3. Extract netlist information
    // ========================
    nets.clear();
    int net_id = 0;
    std::vector<cr::Net *> db_nets = m_target_mpair->nets();

    for (cr::Net *cr_net : db_nets) {
      NetInfo net_info;
      net_info.id = net_id++;

      // Fetch both endpoint pins.
      cr::Pin *pin0 = cr_net->pin0();
      cr::Pin *pin1 = cr_net->pin1();

      // Match pins to chiplet1 and chiplet2.
      cr::Pin *chiplet1_pin = nullptr;
      cr::Pin *chiplet2_pin = nullptr;

      if (pin0->chiplet() == chiplet1) {
        chiplet1_pin = pin0;
        chiplet2_pin = pin1;
      } else {
        chiplet1_pin = pin1;
        chiplet2_pin = pin0;
      }

      // Set bump grid indices.
      net_info.c1 = chiplet1_pin->col();
      net_info.r1 = chiplet1_pin->row();
      net_info.c2 = chiplet2_pin->col();
      net_info.r2 = chiplet2_pin->row();

      // Set absolute physical coordinates of both bumps.
      net_info.bump1.absolute_pos =
          Point2D(chiplet1_pin->x(), chiplet1_pin->y());

      net_info.bump2.absolute_pos =
          Point2D(chiplet2_pin->x(), chiplet2_pin->y());
      net_info.route_class = cr_net->routeClass();
      net_info.xt_critical = cr_net->isXTCritical();

      nets.push_back(net_info);
    }

    std::cout << "[INFO] Loaded " << nets.size() << " nets from CGR design."
              << std::endl;

    // ========================
    // 4. Initialize geometry
    // ========================
    if (!initializeGeometry()) {
      std::cerr << "[ERROR] Failed to initialize geometry information."
                << std::endl;
      return false;
    }

    applySignalIntegrityAwareVerticalCapacity(
        std::max(1, getTheoreticalMinRoutingLayers()));

    std::cout << "[INFO] SI-aware vertical planning: min_layers="
              << tech_params.min_routing_layers_required
              << ", raw_cap=(" << tech_params.cap_v_1_max << ","
              << tech_params.cap_v_2_max << ")"
              << ", eff_cap@start=(" << tech_params.cap_v_1 << ","
              << tech_params.cap_v_2 << ")"
              << ", per_layer_max=("
              << tech_params.theoretical_max_nets_per_layer_1 << ","
              << tech_params.theoretical_max_nets_per_layer_2 << ")"
              << std::endl;

    std::cout << "[INFO] Successfully loaded data from CGR database."
              << std::endl;

    return true;
}

bool SimpleDatabase::writeDataToDBBase() {
  std::cout << "[INFO] Writing final routing solution back to native DB..."
            << std::endl;

  if (!m_cgr_design) {
    std::cerr << "[ERROR] Routing design model not set." << std::endl;
    return false;
  }
  if (!m_target_mpair) {
    std::cerr << "[ERROR] Target Mpair is not set." << std::endl;
    return false;
  }
  if (!m_final_solution) {
    std::cerr << "[ERROR] Final solution not provided. Call setFinalSolution() "
                 "before write-back."
              << std::endl;
    return false;
  }
  if (!m_native_db) {
    std::cerr << "[ERROR] Native DesignDB pointer not set." << std::endl;
    return false;
  }

  std::unordered_set<int> cleared_net_ids;

  auto get_db_layer = [&](int layer_z) -> const d2d::db::Layer * {
    if (layer_z < 0 || layer_z >= m_cgr_design->signalLayerNum()) {
      return nullptr;
    }
    cr::Layer *cr_layer = m_cgr_design->signalLayerByZ(layer_z);
    return m_native_db->tech.getLayerByName(cr_layer->name());
  };

  // Prebuild sorted routing-layer stack and via master lookup so vias expand
  // cleanly across adjacent routing layers (e.g., M1->M2, M2->M3->M4).
  const std::vector<const d2d::db::Layer *> routing_layers =
      m_native_db->tech.getRoutingLayersSorted();

  std::map<std::string, int> routing_layer_rank;
  for (int i = 0; i < static_cast<int>(routing_layers.size()); ++i) {
    routing_layer_rank[routing_layers[i]->name] = i;
  }

  auto append_via_stack = [&](d2d::db::Net *db_net, const std::string &net_name,
                              int solver_layer, const Point2D &pos) -> int {
    const d2d::db::Layer *target_signal_layer = get_db_layer(solver_layer);
    if (!target_signal_layer) {
      std::cerr << "[WARNING] Skip via: invalid solver layer " << solver_layer
                << " for net " << net_name << std::endl;
      return 0;
    }
    auto target_it = routing_layer_rank.find(target_signal_layer->name);
    if (target_it == routing_layer_rank.end()) {
      std::cerr << "[WARNING] Skip via: cannot locate target routing layer "
                << target_signal_layer->name << " for net " << net_name
                << std::endl;
      return 0;
    }

    int start_rank = -1;
    if (solver_layer == 0) {
      start_rank = std::max(0, target_it->second - 1);
    } else {
      const d2d::db::Layer *prev_signal_layer = get_db_layer(solver_layer - 1);
      if (!prev_signal_layer) {
        std::cerr << "[WARNING] Skip via: missing previous signal layer for net "
                  << net_name << ", solver layer " << solver_layer << std::endl;
        return 0;
      }
      auto prev_it = routing_layer_rank.find(prev_signal_layer->name);
      if (prev_it == routing_layer_rank.end()) {
        std::cerr << "[WARNING] Skip via: cannot locate previous routing layer "
                  << prev_signal_layer->name << " for net " << net_name
                  << std::endl;
        return 0;
      }
      start_rank = prev_it->second;
    }

    int created = 0;
    for (int rank = start_rank; rank < target_it->second; ++rank) {
      if (rank < 0 || rank + 1 >= static_cast<int>(routing_layers.size())) {
        break;
      }
      const d2d::db::Layer *lower = routing_layers[rank];
      const d2d::db::Layer *upper = routing_layers[rank + 1];
      const d2d::db::ViaMaster *vm =
          m_native_db->tech.findViaMaster(lower->name, upper->name);
      if (!vm) {
        std::cerr << "[WARNING] Missing ViaMaster for " << lower->name << "->"
                  << upper->name << " while writing net " << net_name
                  << std::endl;
        continue;
      }
      d2d::db::RoutedVia rv;
      rv.upper_layer_name = upper->name;
      rv.x = static_cast<int>(pos.x);
      rv.y = static_cast<int>(pos.y);
      rv.via_master_name = vm->name;
      db_net->vias.push_back(std::move(rv));
      ++created;
    }
    return created;
  };

  for (const auto &seg : m_final_solution->wire_segments) {
    const int net_id = seg.net_id;
    if (net_id < 0 || net_id >= m_target_mpair->netNum()) {
      std::cerr << "[WARNING] Skip segment with invalid net_id=" << net_id
                << std::endl;
      continue;
    }
    cr::Net *cr_net = m_target_mpair->net(net_id);
    const std::string net_name = cr_net->name();
    d2d::db::Net *db_net = m_native_db->findNet(net_name);
    if (!db_net) {
      std::cerr << "[WARNING] Skip segment: DB net not found for name "
                << net_name << std::endl;
      continue;
    }

    if (!cleared_net_ids.count(net_id)) {
      db_net->clearRouting();
      cleared_net_ids.insert(net_id);
    }

    const d2d::db::Layer *db_layer = get_db_layer(seg.layer);
    if (!db_layer) {
      std::cerr << "[WARNING] Skip segment: layer " << seg.layer
                << " not found in DB." << std::endl;
      continue;
    }

    if (cr_net->routingLayer() == nullptr) {
      cr::Layer *cr_layer = m_cgr_design->signalLayerByZ(seg.layer);
      if (cr_layer) {
        cr_net->setRoutingLayer(cr_layer);
      }
    }

    if (seg.waypoints.size() < 2) {
      continue;
    }
    for (size_t i = 0; i + 1 < seg.waypoints.size(); ++i) {
      const Point2D &p0 = seg.waypoints[i];
      const Point2D &p1 = seg.waypoints[i + 1];
      d2d::db::RoutedWire rw;
      rw.layer_name = db_layer->name;
      rw.x1 = static_cast<int>(p0.x);
      rw.y1 = static_cast<int>(p0.y);
      rw.x2 = static_cast<int>(p1.x);
      rw.y2 = static_cast<int>(p1.y);
      rw.width = db_layer->width;
      db_net->wires.push_back(std::move(rw));
    }
  }

  int db_via_count = 0;
  for (const auto &via : m_final_solution->vias) {
    const int net_id = via.net_id;
    if (net_id < 0 || net_id >= m_target_mpair->netNum()) {
      std::cerr << "[WARNING] Skip via with invalid net_id=" << net_id
                << std::endl;
      continue;
    }
    cr::Net *cr_net = m_target_mpair->net(net_id);
    const std::string net_name = cr_net->name();
    d2d::db::Net *db_net = m_native_db->findNet(net_name);
    if (!db_net) {
      std::cerr << "[WARNING] Skip via: DB net not found for name " << net_name
                << std::endl;
      continue;
    }
    db_via_count += append_via_stack(db_net, net_name, via.layer, via.position);
  }

  std::cout << "[INFO] Write-back completed: segments="
            << m_final_solution->wire_segments.size()
            << ", source_vias=" << m_final_solution->vias.size()
            << ", db_vias=" << db_via_count << std::endl;
  return true;
}

void SimpleDatabase::printSummary() {
  std::cout << "\n--- Database Summary ---" << std::endl;
  std::cout << "Tech Params: Layers=" << tech_params.num_layers
            << ", V-Cap1=" << tech_params.cap_v_1 << "/"
            << tech_params.cap_v_1_max
            << ", V-Cap2=" << tech_params.cap_v_2 << "/"
            << tech_params.cap_v_2_max
            << ", H-Cap1=" << tech_params.cap_h_1
            << ", H-Cap2=" << tech_params.cap_h_2
            << ", MinLayers=" << tech_params.min_routing_layers_required
            << std::endl;
  std::cout << "Module 1: " << module_dims.module1.name
            << " cols=" << module_dims.module1.num_cols
            << " rows=" << module_dims.module1.num_rows
            << " tracks=" << getRoutingTrackCount(1) << std::endl;
  std::cout << "Module 2: " << module_dims.module2.name
            << " cols=" << module_dims.module2.num_cols
            << " rows=" << module_dims.module2.num_rows
            << " tracks=" << getRoutingTrackCount(2) << std::endl;
  std::cout << "Total Nets: " << nets.size() << std::endl;

  for (const auto &net : nets) {
    std::cout << "  - Net " << net.id << ": C1(" << net.c1 << "," << net.r1
              << ") -> C2(" << net.c2 << "," << net.r2
              << ") route_class=" << net.route_class
              << " xt_critical=" << (net.xt_critical ? "true" : "false")
              << std::endl;
    std::cout << "    Bump1: rel(" << net.bump1.relative_pos.x << ","
              << net.bump1.relative_pos.y << ") abs("
              << net.bump1.absolute_pos.x << "," << net.bump1.absolute_pos.y
              << ")" << std::endl;
    std::cout << "    Bump2: rel(" << net.bump2.relative_pos.x << ","
              << net.bump2.relative_pos.y << ") abs("
              << net.bump2.absolute_pos.x << "," << net.bump2.absolute_pos.y
              << ")" << std::endl;
  }

  std::cout << "Module 1 Physical: pitch("
            << module_dims.module1.physical_params.h_bump_pitch << ","
            << module_dims.module1.physical_params.v_bump_pitch
            << "), via_radius="
            << module_dims.module1.physical_params.via_radius << std::endl;
  std::cout << "Module 2 Physical: pitch("
            << module_dims.module2.physical_params.h_bump_pitch << ","
            << module_dims.module2.physical_params.v_bump_pitch
            << "), via_radius="
            << module_dims.module2.physical_params.via_radius << std::endl;
  std::cout << "--- End of Summary ---\n" << std::endl;
}

// --- Geometry Processing Implementation ---

bool SimpleDatabase::initializeGeometry() {
  std::cout << "[Geometry] Initializing geometry information..." << std::endl;

    // Compute die-edge-relative bump coordinates for all nets.
    for (auto &net : nets) {
      net.bump1.relative_pos = transformToRelative(net.bump1.absolute_pos, 1);
      net.bump2.relative_pos = transformToRelative(net.bump2.absolute_pos, 2);
    }

    // Compute and cache track intervals relative to each module's escape edge.
    module_dims.module1.tracks = calculateTrackGeometry(1);
    module_dims.module2.tracks = calculateTrackGeometry(2);

    std::cout << "[Geometry] Geometry initialization completed successfully."
              << std::endl;
    std::cout << "[Geometry] Calculated " << module_dims.module1.tracks.size()
              << " tracks for Module 1, " << module_dims.module2.tracks.size()
              << " tracks for Module 2." << std::endl;

    return true;
}

std::vector<TrackInfo> SimpleDatabase::calculateTrackGeometry(int module_idx) {
  std::vector<TrackInfo> tracks;

  ModuleContext &module_ctx = module_dims.module(module_idx);
  const double bump_pitch = module_ctx.physical_params.h_bump_pitch;

  // Collect relative X coordinates of all bumps in this module.
  std::vector<double> bump_x_coords;
  bump_x_coords.reserve(module_ctx.bump_positions_rel.size());
  for (const auto &pos : module_ctx.bump_positions_rel) {
    bump_x_coords.push_back(static_cast<double>(pos.x));
  }

  if (bump_x_coords.empty()) {
    std::cerr << "[WARNING] Module " << module_ctx.name
              << " contains no bump positions for track geometry." << std::endl;
    return tracks;
  }

  // Sort and deduplicate bump X coordinates.
  std::sort(bump_x_coords.begin(), bump_x_coords.end());

  bump_x_coords.erase(std::unique(bump_x_coords.begin(), bump_x_coords.end()),
                      bump_x_coords.end());

  // Build tracks between adjacent bump columns plus outer extension tracks.
  // Track 0 and Track last extend outside the boundary bump columns with
  // default width matching the adjacent interior track (overridable via constant).
  double first_bump_x = bump_x_coords.front();
  double left_outer_width = bump_pitch;
  double right_outer_width = bump_pitch;
  if (bump_x_coords.size() > 1) {
    left_outer_width =
        resolveOuterTrackWidth(bump_x_coords[1] - bump_x_coords[0]);
    right_outer_width = resolveOuterTrackWidth(
        bump_x_coords.back() - bump_x_coords[bump_x_coords.size() - 2]);
  } else {
    left_outer_width = resolveOuterTrackWidth(bump_pitch);
    right_outer_width = resolveOuterTrackWidth(bump_pitch);
  }

  double track_0_min = first_bump_x - left_outer_width;
  double track_0_max = first_bump_x;
  tracks.emplace_back(0, track_0_min, track_0_max);

  // Interior tracks between consecutive bump columns.
  for (size_t i = 0; i < bump_x_coords.size() - 1; ++i) {
    double bump_x1 = bump_x_coords[i];
    double bump_x2 = bump_x_coords[i + 1];

    double track_min = bump_x1;
    double track_max = bump_x2;

    int track_id = static_cast<int>(i + 1);
    tracks.emplace_back(track_id, track_min, track_max);
  }

  // Right outer track extending beyond the last bump column.
  double last_bump_x = bump_x_coords.back();
  double track_last_min = last_bump_x;
  double track_last_max = last_bump_x + right_outer_width;

  int track_last_id = static_cast<int>(bump_x_coords.size());
  tracks.emplace_back(track_last_id, track_last_min, track_last_max);

  return tracks;
}

int SimpleDatabase::getRoutingTrackCount(int chiplet_idx) const {
  const auto &module_ctx = module_dims.module(chiplet_idx);
  if (!module_ctx.tracks.empty()) {
    return static_cast<int>(module_ctx.tracks.size());
  }
  return std::max(0, module_ctx.num_cols + 1);
}

int SimpleDatabase::getTheoreticalMinRoutingLayers() const {
  if (nets.empty()) {
    return 0;
  }

  const int per_layer_cap_1 =
      getRoutingTrackCount(1) * tech_params.cap_v_1_max;
  const int per_layer_cap_2 =
      getRoutingTrackCount(2) * tech_params.cap_v_2_max;

  const int layers_1 = ceilDiv(static_cast<int>(nets.size()), per_layer_cap_1);
  const int layers_2 = ceilDiv(static_cast<int>(nets.size()), per_layer_cap_2);
  return std::max(layers_1, layers_2);
}

void SimpleDatabase::applySignalIntegrityAwareVerticalCapacity(
    int routing_layers) {
  tech_params.theoretical_max_nets_per_layer_1 =
      getRoutingTrackCount(1) * tech_params.cap_v_1_max;
  tech_params.theoretical_max_nets_per_layer_2 =
      getRoutingTrackCount(2) * tech_params.cap_v_2_max;
  tech_params.min_routing_layers_required = getTheoreticalMinRoutingLayers();

  if (nets.empty()) {
    tech_params.cap_v_1 = tech_params.cap_v_1_max;
    tech_params.cap_v_2 = tech_params.cap_v_2_max;
    tech_params.cap_v_1_scale = 0.0;
    tech_params.cap_v_2_scale = 0.0;
    return;
  }

  const int normalized_layers = std::max(1, routing_layers);

  auto derate_capacity = [&](int chiplet_idx, int raw_capacity,
                             double &scale_out) -> int {
    const int track_count = getRoutingTrackCount(chiplet_idx);
    if (track_count <= 0 || raw_capacity <= 0) {
      scale_out = 1.0;
      return raw_capacity;
    }

    const double total_capacity =
        static_cast<double>(track_count) * raw_capacity * normalized_layers;
    if (total_capacity <= 0.0) {
      scale_out = 1.0;
      return raw_capacity;
    }

    scale_out =
        std::min(1.0, static_cast<double>(nets.size()) / total_capacity);
    const int effective_capacity =
        static_cast<int>(std::ceil(raw_capacity * scale_out));
    return std::clamp(effective_capacity, 1, raw_capacity);
  };

  tech_params.cap_v_1 = derate_capacity(1, tech_params.cap_v_1_max,
                                        tech_params.cap_v_1_scale);
  tech_params.cap_v_2 = derate_capacity(2, tech_params.cap_v_2_max,
                                        tech_params.cap_v_2_scale);
}

Range1D SimpleDatabase::calculateNetProjectionArea(const NetInfo &net_info,
                                                   int chiplet_idx) {
  // Project both absolute bump coordinates onto the target chiplet's
  // die-edge-relative X axis.

  const Point2D &bump1_abs = net_info.bump1.absolute_pos;
  const Point2D &bump2_abs = net_info.bump2.absolute_pos;

  // Target chiplet layout context.
  const ModuleContext &module_ctx = module_dims.module(chiplet_idx);
  const ChipletLayout &target_layout = module_dims.chiplet(chiplet_idx);

  // Transform both bump coordinates into the target chiplet's relative frame.
  Point2D bump1_rel = transformToRelative(bump1_abs, chiplet_idx);
  Point2D bump2_rel = transformToRelative(bump2_abs, chiplet_idx);

  // Span along the escape-edge axis.
  double projection_min = std::min(bump1_rel.x, bump2_rel.x);
  double projection_max = std::max(bump1_rel.x, bump2_rel.x);

  return Range1D(projection_min, projection_max);
}

ChipletLayout SimpleDatabase::normalizeChipletLayout(ChipletLayout &layout) {
  // Identity placeholder; coordinate normalization is handled per transform.
  ChipletLayout normalized = layout;
  return normalized;
}

Point2D SimpleDatabase::transformToAbsolute(const Point2D &relative_point,
                                            int chiplet_idx) {
  ModuleContext &module_ctx = module_dims.module(chiplet_idx);
  ChipletLayout &layout = module_dims.chiplet(chiplet_idx);
  // Rotate from die-edge-relative frame into global coordinates and translate.
  double absolute_x, absolute_y;

  switch (module_ctx.die_edge_direction) {
  case cr::Orient::N:
    absolute_x = relative_point.x;
    absolute_y = relative_point.y;
    absolute_x += layout.box.llx();
    absolute_y += layout.box.lly();
    break;
  case cr::Orient::W: // Die edge facing left (West)
    absolute_x = relative_point.y;
    absolute_y = -relative_point.x;
    absolute_x += layout.box.llx();
    absolute_y += layout.box.ury();
    break;
  case cr::Orient::S: // Die edge facing top (South-oriented module)
    absolute_x = -relative_point.x;
    absolute_y = -relative_point.y;
    absolute_x += layout.box.urx();
    absolute_y += layout.box.ury();
    break;
  case cr::Orient::E: // Die edge facing right (East)
    absolute_x = -relative_point.y;
    absolute_y = relative_point.x;
    absolute_x += layout.box.urx();
    absolute_y += layout.box.lly();
    break;
  default:
    throw std::runtime_error("Unsupported die edge direction");
  }

  return Point2D(absolute_x, absolute_y);
}

Point2D SimpleDatabase::transformToRelative(const Point2D &absolute_point,
                                            int chiplet_idx) {
  // Transform global coordinates into the die-edge-relative coordinate frame.
  ModuleContext &module_ctx = module_dims.module(chiplet_idx);
  ChipletLayout &layout = module_dims.chiplet(chiplet_idx);
  double translated_x, translated_y;
  double relative_x, relative_y;

  switch (module_ctx.die_edge_direction) {
  case cr::Orient::N:
    translated_x = absolute_point.x - layout.box.llx();
    translated_y = absolute_point.y - layout.box.lly();
    relative_x = translated_x;
    relative_y = translated_y;
    break;
  case cr::Orient::W: // Die edge facing left (West)
    translated_x = absolute_point.x - layout.box.llx();
    translated_y = absolute_point.y - layout.box.ury();
    relative_x = -translated_y;
    relative_y = translated_x;
    break;
  case cr::Orient::S: // Die edge facing top (South-oriented module)
    translated_x = absolute_point.x - layout.box.urx();
    translated_y = absolute_point.y - layout.box.ury();
    relative_x = -translated_x;
    relative_y = -translated_y;
    break;
  case cr::Orient::E: // Die edge facing right (East)
    translated_x = absolute_point.x - layout.box.urx();
    translated_y = absolute_point.y - layout.box.lly();
    relative_x = translated_y;
    relative_y = -translated_x;
    break;
  default:
    throw std::runtime_error("Unsupported die edge direction");
  }

  return Point2D(relative_x, relative_y);
}

const NetInfo *SimpleDatabase::findNetInfo(int net_id) const {
  // Build lookup index lazily on first access.
  if (!m_net_index_built) {
    m_net_index.clear();
    for (const auto &net : nets) {
      m_net_index[net.id] = &net;
    }
    m_net_index_built = true;
  }

  // O(log N) lookup by net_id.
  auto it = m_net_index.find(net_id);
  return (it != m_net_index.end()) ? it->second : nullptr;
}

bool SimpleDatabase::isNetXTCritical(int net_id) const {
  const NetInfo *net_info = findNetInfo(net_id);
  return net_info != nullptr && net_info->xt_critical;
}

std::string SimpleDatabase::getNetDebugLabel(int net_id) const {
  if (m_target_mpair && net_id >= 0 && net_id < m_target_mpair->netNum()) {
    cr::Net *net = m_target_mpair->net(net_id);
    if (net) {
      std::string label = net->name();
      std::string pin0_name;
      std::string pin1_name;
      if (net->pin0()) {
        pin0_name = net->pin0()->name();
      }
      if (net->pin1()) {
        pin1_name = net->pin1()->name();
      }
      if (!pin0_name.empty() || !pin1_name.empty()) {
        label += " [" + pin0_name + " -> " + pin1_name + "]";
      }
      return label;
    }
  }
  return "net" + std::to_string(net_id);
}
