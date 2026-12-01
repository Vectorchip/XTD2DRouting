#include "engine/router.h"

#include "engine/alg/RoutingEngine.h"
#include "engine/prep/chiplet_builder.h"
#include "engine/prep/track_manager.h"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <iostream>
#include <map>
#include <regex>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace d2d {

namespace {

constexpr const char *kRouteClassDefault = "default";
constexpr const char *kRouteClassXTCritical = "xt_critical";

std::string normalizeRouteClass(std::string route_class) {
  if (route_class.empty()) {
    return kRouteClassDefault;
  }
  std::transform(route_class.begin(), route_class.end(), route_class.begin(),
                 [](unsigned char ch) {
                   return static_cast<char>(std::tolower(ch));
                 });
  return route_class;
}

} // namespace

D2DRouter::D2DRouter(db::DesignDB &native_db, const D2DRouterParam &param)
    : native_db_(native_db), param_(param), logger_(param.verbose),
      design_(std::make_unique<cr::Design>()) {}

bool D2DRouter::loadFromDesignDB() {
  logger_.info("Start Chiplet D2D Routing.");
  logger_.info("Loading design data into routing model...");

  // 1. Build chiplets, modules, and pins from native DB.
  cr::ChipletBuilder chiplet_builder(design_.get(), &logger_);
  chiplet_builder.buildFromNativeDB(native_db_);
  const auto &pin_map = chiplet_builder.getPinMap();

  logger_.info("Pin map contains " + std::to_string(pin_map.size()) + " pins");
  logger_.info("Design contains " +
               std::to_string(design_->chiplets().size()) + " chiplets");

  // 2. Build module pairs from ModuleConnection specs and DEF nets.
  std::map<std::pair<cr::Module *, cr::Module *>, cr::Mpair *> mpair_map;
  std::map<std::pair<int, int>, cr::Module *> module_lookup;
  for (cr::Chiplet *chiplet : design_->chiplets()) {
    for (cr::Module *module : chiplet->modules()) {
      module_lookup[{chiplet->instanceId(), module->moduleId()}] = module;
    }
  }

  if (native_db_.connections.empty()) {
    logger_.warn("No module connections found in YAML.");
  } else {
    for (const auto &conn : native_db_.connections) {
      auto it0 =
          module_lookup.find({conn.chiplet_a_inst, conn.chiplet_a_module_id});
      auto it1 =
          module_lookup.find({conn.chiplet_b_inst, conn.chiplet_b_module_id});
      if (it0 == module_lookup.end() || it1 == module_lookup.end()) {
        continue;
      }
      cr::Module *m0 = it0->second;
      cr::Module *m1 = it1->second;
      auto k = std::make_pair(m0, m1);
      auto k_rev = std::make_pair(m1, m0);
      if (mpair_map.count(k) == 0 && mpair_map.count(k_rev) == 0) {
        cr::Mpair *mp = new cr::Mpair();
        mp->setMPair(m0, m1);
        const bool pref_v_routing =
            (m0->chiplet()->direction() == cr::Orient::N ||
             m0->chiplet()->direction() == cr::Orient::S);
        mp->setPreferVRouting(pref_v_routing);
        mpair_map[k] = mp;
        design_->addMpair(mp);
      }
    }
  }

  int total_nets = 0;
  int skipped_pin_count = 0;
  int skipped_no_module = 0;
  logger_.info("Processing " + std::to_string(native_db_.nets.size()) +
               " nets from DEF");

  for (const auto &net : native_db_.nets) {
    ++total_nets;
    if (net.pins.size() < 2) {
      continue;
    }
    const cr::ChipletBuilder::PinKey key0{net.pins[0].inst_name,
                                          net.pins[0].pin_name};
    const cr::ChipletBuilder::PinKey key1{net.pins[1].inst_name,
                                          net.pins[1].pin_name};
    auto it0 = pin_map.find(key0);
    auto it1 = pin_map.find(key1);
    if (it0 == pin_map.end() || it1 == pin_map.end()) {
      ++skipped_pin_count;
      if (skipped_pin_count <= 5) {
        logger_.warn("Net " + net.name + ": pins not in pin_map (" +
                     key0.first + "/" + key0.second + ", " + key1.first + "/" +
                     key1.second + ")");
      }
      continue;
    }

    cr::Pin *crpin0 = it0->second;
    cr::Pin *crpin1 = it1->second;
    cr::Module *module0 = crpin0->module();
    cr::Module *module1 = crpin1->module();
    if (!module0 || !module1) {
      ++skipped_no_module;
      continue;
    }

    cr::Chiplet *cl0 = module0->chiplet();
    cr::Chiplet *cl1 = module1->chiplet();
    if (cl0->connectedChiplet() == nullptr) {
      cl0->setConnectedChiplet(cl1);
      cl1->setConnectedChiplet(cl0);
    }

    cr::Net *crnet = new cr::Net(net.name);
    const std::string route_class = normalizeRouteClass(net.route_class);
    crnet->setRouteClass(route_class);
    crnet->setXTCritical(route_class == kRouteClassXTCritical);
    design_->addNet(crnet);
    crnet->setPins(crpin0, crpin1);
    crpin0->setNet(crnet);
    crpin1->setNet(crnet);

    const bool pref_v_routing = (cl0->direction() == cr::Orient::N ||
                                 cl0->direction() == cr::Orient::S);
    auto mpair_key = std::make_pair(module0, module1);
    auto mpair_key_rev = std::make_pair(module1, module0);
    cr::Mpair *mpair = nullptr;
    if (mpair_map.count(mpair_key) == 1) {
      mpair = mpair_map[mpair_key];
    } else if (mpair_map.count(mpair_key_rev) == 1) {
      mpair = mpair_map[mpair_key_rev];
    } else {
      mpair = new cr::Mpair();
      mpair->setMPair(module0, module1);
      mpair->setPreferVRouting(pref_v_routing);
      mpair_map[mpair_key] = mpair;
      design_->addMpair(mpair);
    }
    mpair->addNet(crnet);
  }

  logger_.info("Network creation summary: total=" + std::to_string(total_nets) +
               ", skipped_pins=" + std::to_string(skipped_pin_count) +
               ", skipped_no_module=" + std::to_string(skipped_no_module) +
               ", nets=" + std::to_string(design_->nets().size()) +
               ", mpairs=" + std::to_string(design_->mpairs().size()));

  // 3. Populate routing layers from Tech.
  int route_layer_num = 0;
  for (const auto &layer : native_db_.tech.layers) {
    if (!layer.is_routing) {
      continue;
    }
    cr::Layer *crlayer = new cr::Layer(route_layer_num);
    crlayer->setName(layer.name);
    crlayer->setMinPitch(layer.pitch);
    crlayer->setViaSpacing(layer.spacing);
    crlayer->setWireWidth(layer.min_width);
    design_->addLayer(crlayer);
    ++route_layer_num;
  }
  design_->setLayerNum(route_layer_num);
  design_->layersAssort();

  max_signal_layers_ = param_.max_layers > 0
                           ? param_.max_layers
                           : static_cast<int>(
                                 design_->signalRoutingLayerIds().size());

  // 4. Compute via sizes, track capacities, and tracks.
  cr::TrackManager track_manager;
  track_manager.setViaSize(design_.get(), native_db_.tech);
  for (cr::Chiplet *cl : design_->chiplets()) {
    track_manager.calculateTrackCapacity(cl, design_.get(), native_db_.tech,
                                         param_.snaked_wiring);
    track_manager.createTracksForChiplet(cl, design_.get());
  }

  logger_.info("Database loading completed successfully.");
  return !design_->mpairs().empty();
}

bool D2DRouter::route() {
  std::vector<cr::Mpair *> &mpairs = design_->mpairs();
  if (mpairs.empty()) {
    logger_.error("No module pairs to route.");
    return false;
  }

  const int num_mpairs = static_cast<int>(mpairs.size());
  logger_.info("Using multi-module routing mode with " +
               std::to_string(num_mpairs) + " Mpair(s)");

  std::vector<bool> mpair_success(num_mpairs, false);
  const int mpair_parallel_jobs = param_.threads > 0 ? param_.threads : 1;
  const std::string milp_threads_label =
      param_.threads > 0 ? std::to_string(param_.threads) : std::string("auto");
  logger_.info("Mpair scheduler jobs=" + std::to_string(mpair_parallel_jobs) +
               ", MILP threads=" + milp_threads_label);

  const size_t dot_pos = param_.rpt_name.find_last_of('.');
  const std::string rpt_stem =
      (dot_pos != std::string::npos) ? param_.rpt_name.substr(0, dot_pos)
                                     : param_.rpt_name;

#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic) num_threads(mpair_parallel_jobs)
#endif
  for (int i = 0; i < num_mpairs; ++i) {
    cr::Mpair *mpair = mpairs[i];

    SolverOptions options;
    options.used_routing_layers = param_.min_layers;
    options.max_routing_layers = max_signal_layers_;
    options.milp_threads = param_.threads;
    options.use_track_constraints = true;
    options.use_high_risk_analysis = false;
    options.coord_stage1_gap = param_.coord_stage1_gap;
    options.coord_stage2_gap = param_.coord_stage2_gap;
    options.coord_crosstalk_weight = param_.coord_crosstalk_weight;
    options.coord_jog_weight = param_.coord_jog_weight;
    options.coord_worst_xt_weight = param_.coord_worst_xt_weight;
    options.coord_spacing_exponent = param_.coord_spacing_exponent;
    options.coord_pwl_points = param_.coord_pwl_points;
    options.coord_pwl_placement = param_.coord_pwl_placement;
    options.coord_uniform_spacing = param_.coord_uniform_spacing;
    options.require_all_routing_layers = param_.require_all_routing_layers;
    options.vertical_capacity_mode = param_.vertical_capacity_mode;
    options.grid_solver = param_.grid_solver;
    options.debug_mode = (param_.verbose >= 2);
    options.log_file_prefix = rpt_stem + "_mpair" + std::to_string(i) + "_";

    auto routing_engine =
        RoutingEngine::createForRouter(design_.get(), &native_db_, options);
    routing_engine->setTargetMpair(mpair);

    const std::string mpair_name =
        mpair->module0()->name() + " <-> " + mpair->module1()->name();

#ifdef _OPENMP
#pragma omp critical
#endif
    {
      logger_.info("Starting routing for Mpair " + std::to_string(i + 1) + "/" +
                   std::to_string(num_mpairs) + ": " + mpair_name);
    }

    const bool success = routing_engine->run();
    mpair_success[i] = success;

#ifdef _OPENMP
#pragma omp critical
#endif
    {
      if (success) {
        logger_.info("Mpair " + std::to_string(i + 1) + "/" +
                     std::to_string(num_mpairs) +
                     " routing completed successfully: " + mpair_name);
      } else {
        logger_.error("Mpair " + std::to_string(i + 1) + "/" +
                      std::to_string(num_mpairs) +
                      " routing failed: " + mpair_name);
      }
    }
  }

  for (int i = 0; i < num_mpairs; ++i) {
    if (!mpair_success[i]) {
      logger_.error("Some Mpairs routing failed.");
      return false;
    }
  }
  logger_.info("All " + std::to_string(num_mpairs) +
               " Mpair(s) routing completed successfully.");
  return true;
}

bool D2DRouter::writePortLocation(const std::string &rpt_file_name,
                                  bool only_data_port) const {
  std::ofstream rpt(rpt_file_name, std::ios::out);
  if (!rpt.is_open()) {
    logger_.error("Failed to open port location report file: " + rpt_file_name);
    return false;
  }

  std::vector<cr::Net *> output_nets;
  const std::regex data_re("data\\d+");
  for (cr::Mpair *mpair : design_->mpairs()) {
    for (cr::Net *net : mpair->nets()) {
      cr::Pin *pin0 = net->pin0();
      cr::Pin *pin1 = net->pin1();
      if (only_data_port) {
        if (std::regex_search(pin0->name(), data_re) ||
            std::regex_search(pin1->name(), data_re)) {
          output_nets.push_back(net);
        }
      } else {
        output_nets.push_back(net);
      }
    }
  }

  rpt << "Nets " << output_nets.size() << "\n";
  for (cr::Net *net : output_nets) {
    cr::Pin *pin0 = net->pin0();
    cr::Pin *pin1 = net->pin1();
    cr::Layer *layer = net->routingLayer();
    const std::string layer_name = layer ? layer->name() : "unknown";

    const double pin0_x = native_db_.tech.dbuToMicrons(pin0->center().x);
    const double pin0_y = native_db_.tech.dbuToMicrons(pin0->center().y);
    const double pin1_x = native_db_.tech.dbuToMicrons(pin1->center().x);
    const double pin1_y = native_db_.tech.dbuToMicrons(pin1->center().y);

    rpt << net->name() << " " << layer_name << " " << pin0_x << " " << pin0_y
        << " " << pin1_x << " " << pin1_y << "\n";
  }
  rpt.close();
  logger_.info("Wrote port locations: " + rpt_file_name + " (" +
               std::to_string(output_nets.size()) + " nets)");
  return true;
}

} // namespace d2d
