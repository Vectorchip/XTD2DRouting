#include "ILPSolver.h"
#include "Heuristics.h"
#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <queue>
#include <set>
#include <stdexcept>
#include <string>

#include "MindoptCpp.h"
#include "MindoptDef.h"
#include "MindoptType.h"

namespace {
int ceilDivPositive(int numerator, int denominator) {
  if (numerator <= 0 || denominator <= 0) {
    return 0;
  }
  return (numerator + denominator - 1) / denominator;
}

int safeGetIntAttr(const MDOModel &model, MDO_IntAttr attr, int fallback = -1) {
  try {
    return model.get(attr);
  } catch (const MDOException &) {
    return fallback;
  }
}

bool safeGetDoubleAttr(const MDOModel &model, MDO_DoubleAttr attr,
                       double &value) {
  try {
    value = model.get(attr);
    return std::isfinite(value);
  } catch (const MDOException &) {
    return false;
  }
}

void writeJsonDouble(std::ostream &os, const char *key, double value,
                     bool valid, bool comma = true) {
  os << "  \"" << key << "\": ";
  if (valid && std::isfinite(value)) {
    os << std::setprecision(12) << value;
  } else {
    os << "null";
  }
  os << (comma ? "," : "") << "\n";
}

void silenceMindoptConsole(MDOModel &model) {
  try {
    model.set(MDO_IntParam_LogToConsole, 0);
    model.set(MDO_IntParam_OutputFlag, 0);
  } catch (const MDOException &) {
  }
}

bool shouldDumpModelStats(bool debug_mode) {
  if (debug_mode) {
    return true;
  }
  const char *env = std::getenv("D2D_DUMP_MODEL_STATS");
  return env != nullptr && env[0] != '\0' && std::string(env) != "0";
}
} // namespace

ILPSolver::ILPSolver(SimpleDatabase &db, Heuristics &heuristics,
                     SolverOptions &options)
    : m_db(db), m_heuristics(heuristics), m_options(options), m_env(),
      m_model(m_env) {
  silenceMindoptConsole(m_model);
  if (m_options.debug_mode) {
    m_debug_log.open(m_options.log_file_prefix + "ilp_info.log");
    if (!m_debug_log.is_open()) {
      throw std::runtime_error("Failed to open debug log file.");
    }
    m_debug_log << "--- ILP Solver Debug Log ---" << std::endl;
    m_debug_log << "Configuration: use_track_constraints="
                << m_options.use_track_constraints
                << ", use_high_risk_analysis="
                << m_options.use_high_risk_analysis << std::endl;

    // Open solution analysis log file in debug mode.
    m_solution_analysis_log.open(m_options.log_file_prefix +
                                 "ilp_solution_analysis.log");
    if (!m_solution_analysis_log.is_open()) {
      throw std::runtime_error("Failed to open solution analysis log file: " +
                               m_options.log_file_prefix +
                               "ilp_solution_analysis.log");
    }
    m_solution_analysis_log << "--- ILP Solution Analysis Log ---" << std::endl;
  }

  std::cout << "[ILPSolver] ILP Solver initialized."
            << (m_options.debug_mode ? " (Debug Mode ON)" : "") << std::endl;
}

ILPSolver::~ILPSolver() {
  if (m_options.debug_mode && m_debug_log.is_open()) {
    m_debug_log.close();
  }
  if (m_solution_analysis_log.is_open()) {
    m_solution_analysis_log.close();
  }
}

ILPSolver::TrackWindowDemandStats ILPSolver::analyzeTrackWindowDemand(
    const std::map<int, std::vector<int>> &feasible_tracks_map,
    int track_count, int raw_capacity, int routing_layers) const {
  TrackWindowDemandStats stats;
  if (m_db.nets.empty() || track_count <= 0 || raw_capacity <= 0 ||
      routing_layers <= 0) {
    stats.capacity_lower_bound = 0;
    stats.min_layers_lower_bound = 0;
    stats.critical_window_capacity_bound = 0;
    stats.critical_window_layer_bound = 0;
    return stats;
  }

  stats.capacity_lower_bound = 1;
  stats.min_layers_lower_bound = 1;

  for (int start = 0; start < track_count; ++start) {
    for (int end = start; end < track_count; ++end) {
      int restricted_nets = 0;
      for (const auto &net : m_db.nets) {
        auto it = feasible_tracks_map.find(net.id);
        if (it == feasible_tracks_map.end() || it->second.empty()) {
          continue;
        }

        const auto &tracks = it->second;
        if (tracks.front() >= start && tracks.back() <= end) {
          restricted_nets++;
        }
      }

      if (restricted_nets <= 0) {
        continue;
      }

      const int window_size = end - start + 1;
      const int cap_lb =
          ceilDivPositive(restricted_nets, window_size * routing_layers);
      const int layer_lb =
          ceilDivPositive(restricted_nets, window_size * raw_capacity);

      stats.min_layers_lower_bound =
          std::max(stats.min_layers_lower_bound, layer_lb);

      if (cap_lb > stats.capacity_lower_bound ||
          (cap_lb == stats.capacity_lower_bound &&
           restricted_nets > stats.critical_window_nets)) {
        stats.capacity_lower_bound = cap_lb;
        stats.critical_window_start = start;
        stats.critical_window_end = end;
        stats.critical_window_nets = restricted_nets;
        stats.critical_window_capacity_bound = cap_lb;
        stats.critical_window_layer_bound = layer_lb;
      }
    }
  }

  return stats;
}

int ILPSolver::getFeasibleTrackAwareMinRoutingLayers() const {
  const auto &heuristics = m_heuristics.getHeuristicResults();
  const auto y_stats =
      analyzeTrackWindowDemand(heuristics.feasible_tracks_Y,
                               m_db.getRoutingTrackCount(1),
                               m_db.tech_params.cap_v_1_max, 1);
  const auto z_stats =
      analyzeTrackWindowDemand(heuristics.feasible_tracks_Z,
                               m_db.getRoutingTrackCount(2),
                               m_db.tech_params.cap_v_2_max, 1);
  return std::max(y_stats.min_layers_lower_bound, z_stats.min_layers_lower_bound);
}

void ILPSolver::applyFeasibleTrackAwareVerticalCapacity(int routing_layers) {
  const auto &heuristics = m_heuristics.getHeuristicResults();
  m_cap_stats_y = analyzeTrackWindowDemand(
      heuristics.feasible_tracks_Y, m_db.getRoutingTrackCount(1),
      m_db.tech_params.cap_v_1_max, routing_layers);
  m_cap_stats_z = analyzeTrackWindowDemand(
      heuristics.feasible_tracks_Z, m_db.getRoutingTrackCount(2),
      m_db.tech_params.cap_v_2_max, routing_layers);

  const int raw_cap_y = std::max(0, m_db.tech_params.cap_v_1_max);
  const int raw_cap_z = std::max(0, m_db.tech_params.cap_v_2_max);
  auto choose_capacity = [&](int raw_capacity, int track_count,
                             const TrackWindowDemandStats &stats) {
    if (raw_capacity <= 0) {
      return 0;
    }
    if (m_options.vertical_capacity_mode == "raw") {
      return raw_capacity;
    }
    if (m_options.vertical_capacity_mode == "paper") {
      const int average_load = ceilDivPositive(
          static_cast<int>(m_db.nets.size()), track_count * routing_layers);
      return std::clamp(average_load, 1, raw_capacity);
    }

    // Window mode: reserve 80% of spare slots above window lower bound
    // C^{V,eff}_c(K) = C^{V,raw}_c - floor(0.80 * (C^{V,raw}_c - C^{V,lb}_c(K)))
    constexpr double kCoordinateReserveRatio = 0.80;
    const int lower_bound =
        std::clamp(stats.capacity_lower_bound, 1, raw_capacity);
    const int spare_slots = std::max(0, raw_capacity - lower_bound);
    const int reserved_slots =
        static_cast<int>(std::floor(spare_slots * kCoordinateReserveRatio));
    const int effective_capacity = raw_capacity - reserved_slots;
    return std::clamp(effective_capacity, lower_bound, raw_capacity);
  };
  m_db.tech_params.cap_v_1 =
      choose_capacity(raw_cap_y, m_db.getRoutingTrackCount(1), m_cap_stats_y);
  m_db.tech_params.cap_v_2 =
      choose_capacity(raw_cap_z, m_db.getRoutingTrackCount(2), m_cap_stats_z);
  m_db.tech_params.cap_v_1_scale =
      raw_cap_y > 0 ? static_cast<double>(m_db.tech_params.cap_v_1) / raw_cap_y
                    : 1.0;
  m_db.tech_params.cap_v_2_scale =
      raw_cap_z > 0 ? static_cast<double>(m_db.tech_params.cap_v_2) / raw_cap_z
                    : 1.0;
  m_feasible_track_min_layers =
      std::max(m_cap_stats_y.min_layers_lower_bound,
               m_cap_stats_z.min_layers_lower_bound);
  m_db.tech_params.min_routing_layers_required =
      std::max(m_db.tech_params.min_routing_layers_required,
               m_feasible_track_min_layers);
}

bool ILPSolver::solve() {
  std::cout << "[ILPSolver] Starting ILP model solving process..." << std::endl;

  // Initialize max_routing_layers from technology parameters if unset.
  if (m_options.max_routing_layers == 0) {
    m_options.max_routing_layers = m_db.tech_params.num_layers;
  }

  const int theoretical_min_layers =
      std::max(1, m_db.getTheoreticalMinRoutingLayers());
  m_feasible_track_min_layers =
      std::max(1, getFeasibleTrackAwareMinRoutingLayers());
  if (theoretical_min_layers > m_options.max_routing_layers) {
    std::cout << "[ILPSolver] Skip solving: theoretical minimum layer count "
              << theoretical_min_layers << " exceeds max available layers "
              << m_options.max_routing_layers << std::endl;
    return false;
  }

  if (m_feasible_track_min_layers > m_options.max_routing_layers) {
    std::cout << "[ILPSolver] Skip solving: feasible-track window lower bound "
              << m_feasible_track_min_layers
              << " exceeds max available layers "
              << m_options.max_routing_layers << std::endl;
    return false;
  }

  const int requested_start_layers = std::max(1, m_options.used_routing_layers);
  const int start_layers =
      std::max(requested_start_layers,
               std::max(theoretical_min_layers, m_feasible_track_min_layers));
  if (start_layers > requested_start_layers) {
    std::cout << "[ILPSolver] Escalating start layer from "
              << requested_start_layers << " to theoretical minimum "
              << start_layers << " before ILP construction." << std::endl;
  }
  if (m_feasible_track_min_layers > theoretical_min_layers) {
    std::cout << "[ILPSolver] Feasible-track window lower bound raises minimum "
              << "routing layers from " << theoretical_min_layers << " to "
              << m_feasible_track_min_layers << "." << std::endl;
  }

  // Layer-by-layer search from start_layers up to max_routing_layers.
  for (int current_layers = start_layers;
       current_layers <= m_options.max_routing_layers; ++current_layers) {

    // Update active routing layer budget.
    m_options.used_routing_layers = current_layers;
    m_db.applySignalIntegrityAwareVerticalCapacity(current_layers);
    applyFeasibleTrackAwareVerticalCapacity(current_layers);

    if (m_cap_stats_y.capacity_lower_bound > m_db.tech_params.cap_v_1 ||
        m_cap_stats_z.capacity_lower_bound > m_db.tech_params.cap_v_2) {
      std::cout << "[ILPSolver] Skip " << current_layers
                << " layers: feasible-track windows require caps (mode="
                << m_options.vertical_capacity_mode << ") C1="
                << m_cap_stats_y.capacity_lower_bound << "/"
                << m_db.tech_params.cap_v_1 << ", C2="
                << m_cap_stats_z.capacity_lower_bound << "/"
                << m_db.tech_params.cap_v_2 << std::endl;
      continue;
    }

    while (true) {
      std::cout << "[ILPSolver] Trying with " << current_layers
                << " layers (vertical capacity mode="
                << m_options.vertical_capacity_mode
                << ", C1=" << m_db.tech_params.cap_v_1 << "/"
                << m_db.tech_params.cap_v_1_max
                << ", C2=" << m_db.tech_params.cap_v_2 << "/"
                << m_db.tech_params.cap_v_2_max << ")" << std::endl;

      if (solveWithCurrentLayers()) {
        std::cout << "[ILPSolver] Successfully solved with " << current_layers
                  << " layers" << std::endl;
        return true;
      }

      std::cout << "[ILPSolver] Failed to solve with " << current_layers
                << " layers (C1=" << m_db.tech_params.cap_v_1 << "/"
                << m_db.tech_params.cap_v_1_max
                << ", C2=" << m_db.tech_params.cap_v_2 << "/"
                << m_db.tech_params.cap_v_2_max << ")" << std::endl;
      // Reset model state for the next attempt (capacity relaxation or adding a layer).
      m_model.~MDOModel();
      new (&m_model) MDOModel(m_env);
      silenceMindoptConsole(m_model);
      m_a_vars.clear();
      m_y_vars.clear();
      m_z_vars.clear();
      m_b_vars.clear();
      m_R_vars.clear();
      m_R_prime_vars.clear();
      m_d_vars.clear();
      m_b_linearized_layers.clear();
      m_R_defined_pairs.clear();
      m_R_prime_defined_pairs.clear();
      m_u_vars_Y.clear();
      m_u_vars_Z.clear();

      const bool can_relax_c1 =
          m_db.tech_params.cap_v_1 < m_db.tech_params.cap_v_1_max;
      const bool can_relax_c2 =
          m_db.tech_params.cap_v_2 < m_db.tech_params.cap_v_2_max;
      if (!can_relax_c1 && !can_relax_c2) {
        break;
      }
      if (can_relax_c1) {
        ++m_db.tech_params.cap_v_1;
        m_db.tech_params.cap_v_1_scale =
            m_db.tech_params.cap_v_1_max > 0
                ? static_cast<double>(m_db.tech_params.cap_v_1) /
                      m_db.tech_params.cap_v_1_max
                : 1.0;
      }
      if (can_relax_c2) {
        ++m_db.tech_params.cap_v_2;
        m_db.tech_params.cap_v_2_scale =
            m_db.tech_params.cap_v_2_max > 0
                ? static_cast<double>(m_db.tech_params.cap_v_2) /
                      m_db.tech_params.cap_v_2_max
                : 1.0;
      }
      std::cout << "[ILPSolver] Relaxing per-track vertical capacity at "
                << current_layers << " layers toward raw capacity: C1="
                << m_db.tech_params.cap_v_1 << "/"
                << m_db.tech_params.cap_v_1_max
                << ", C2=" << m_db.tech_params.cap_v_2 << "/"
                << m_db.tech_params.cap_v_2_max << std::endl;
    }
  }

  std::cout << "[ILPSolver] Failed to find solution with up to "
            << m_options.max_routing_layers << " layers" << std::endl;
  return false;
}

bool ILPSolver::solveWithCurrentLayers() {
  try {
    m_iteration = 0;

    // --- 1. Build static MILP model ---
    createVariables();
    addBaseConstraints();
    addCapacityConstraints();
    addLocalCollisionConstraints();
    addGlobalTopologyConstraints();
    setObjective();
    if (m_options.milp_threads > 0) {
      m_model.set(MDO_IntParam_NumThreads,
                  std::max(1, m_options.milp_threads));
    }

    if (m_options.debug_mode) {
      logDetailedVariableCreation();
      logDetailedConstraintConstruction();
      logDetailedModelStatistics();
    }

    // --- 2. Iterative solve and lazy cut separation loop ---
    bool constraints_satisfied = false;

    while (m_iteration < m_options.max_iterations && !constraints_satisfied) {
      m_iteration++;
      std::cout << "[ILPSolver] Iteration " << m_iteration
                << " - Starting optimization..." << std::endl;

      if (m_options.debug_mode && m_iteration == 1) {
        m_model.write(m_options.log_file_prefix + "lp_model.lp");
        std::cout << "[ILPSolver] Model written to " +
                         m_options.log_file_prefix + "lp_model.lp"
                  << std::endl;
      }

      const auto optimize_start = std::chrono::steady_clock::now();
      m_model.optimize();
      const double optimizer_elapsed_sec =
          std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                        optimize_start)
              .count();
      std::cout << "[ILPSolver] Optimization finished." << std::endl;

      // --- 3. Inspect solver termination status ---
      int status = m_model.get(MDO_IntAttr_Status);
      int has_solution = 0;
      int solution_count = 0;
      try {
        has_solution = m_model.get(MDO_IntAttr_HasSolution);
      } catch (const MDOException &) {
        has_solution = 0;
      }
      try {
        solution_count = m_model.get(MDO_IntAttr_SolCount);
      } catch (const MDOException &) {
        solution_count = 0;
      }

      const bool accept_limit_solution =
          (status == MDO_TIME_LIMIT || status == MDO_NODE_LIMIT ||
           status == MDO_ITERATION_LIMIT || status == MDO_SOLUTION_LIMIT ||
           status == MDO_STALLING_NODE_LIMIT) &&
          (has_solution > 0 || solution_count > 0);
      if (shouldDumpModelStats(m_options.debug_mode)) {
        writeModelStatsJson(
            optimizer_elapsed_sec, status,
            status == MDO_OPTIMAL || status == MDO_SUB_OPTIMAL ||
                accept_limit_solution);
      }

      if (status == MDO_OPTIMAL || status == MDO_SUB_OPTIMAL ||
          accept_limit_solution) {
        if (accept_limit_solution) {
          std::cout << "[ILPSolver] Accepting incumbent solution under limit "
                       "status "
                    << status << " (has_solution=" << has_solution
                    << ", sol_count=" << solution_count << ")"
                    << std::endl;
        }
        extractSolution();

        // --- 4. Verify lazy constraints (horizontal capacity & local collisions) ---
        constraints_satisfied = checkSolutionConstraints();
        if (m_options.debug_mode) {
          std::string solution_file =
              m_options.log_file_prefix + "solution_layer_" +
              std::to_string(m_options.used_routing_layers) + "_iter_" +
              std::to_string(m_iteration) + ".sol";
          m_model.write(solution_file);
          logSolutionAnalysis();
        }

        if (constraints_satisfied) {
          std::cout << "[ILPSolver] Optimal solution found and all constraints "
                       "satisfied."
                    << std::endl;
          return true;
        } else {
          std::cout << "[ILPSolver] Solution found but constraints violated, "
                       "adding constraints..."
                    << std::endl;
        }
      } else {
        std::cout << "[ILPSolver] No feasible solution found. Status code: "
                  << status << " (has_solution=" << has_solution
                  << ", sol_count=" << solution_count << ")" << std::endl;
        return false;
      }
    }

    if (!constraints_satisfied) {
      std::cout << "[ILPSolver] Reached maximum iterations ("
                << m_options.max_iterations
                << ") without satisfying all constraints" << std::endl;
      return false;
    }

    return true;

  } catch (const MDOException &e) {
    std::cerr << "[ERROR] MDOException in ILPSolver: " << e.getMessage()
              << " (Code: " << e.getErrorCode() << ")" << std::endl;
    return false;
  }
}

bool ILPSolver::isTopologyMirrorCompatible(TopologyType type1,
                                           TopologyType type2) const {
  return (type1 == TopologyType::CONSTANT_L &&
          type2 == TopologyType::CONSTANT_R) ||
         (type1 == TopologyType::CONSTANT_R &&
          type2 == TopologyType::CONSTANT_L);
}

double ILPSolver::topologyConstantValue(TopologyType type) const {
  return type == TopologyType::CONSTANT_R ? 1.0 : 0.0;
}

bool ILPSolver::isStaticMaybeCollisionPair(
    const std::pair<int, int> &net_pair, int chiplet_idx) const {
  const auto &collision_types =
      m_heuristics.getPreanalysisResults().local_collision_types.at(chiplet_idx);
  auto type_it = collision_types.find(net_pair);
  if (type_it == collision_types.end() ||
      type_it->second != CollisionType::MAYBE) {
    return false;
  }
  if (!m_options.use_high_risk_analysis) {
    return true;
  }
  const auto &high_risk_pairs =
      m_heuristics.getHeuristicResults().high_risk_local_pairs;
  auto high_risk_it = high_risk_pairs.find(chiplet_idx);
  if (high_risk_it == high_risk_pairs.end()) {
    return false;
  }
  return std::find(high_risk_it->second.begin(), high_risk_it->second.end(),
                   net_pair) != high_risk_it->second.end();
}

ILPSolver::PairAuxRequirement
ILPSolver::getPairAuxRequirement(const std::pair<int, int> &net_pair) const {
  PairAuxRequirement req;
  const auto local_c1 =
      m_heuristics.getPreanalysisResults().local_collision_types.at(1).at(
          net_pair);
  const auto local_c2 =
      m_heuristics.getPreanalysisResults().local_collision_types.at(2).at(
          net_pair);
  const auto topo_c1 =
      m_heuristics.getPreanalysisResults().global_topology_types.at(1).at(
          net_pair);
  const auto topo_c2 =
      m_heuristics.getPreanalysisResults().global_topology_types.at(2).at(
          net_pair);

  req.topology_variable =
      topo_c1 == TopologyType::VARIABLE || topo_c2 == TopologyType::VARIABLE;
  req.topology_conflict =
      !req.topology_variable && !isTopologyMirrorCompatible(topo_c1, topo_c2);
  req.local_static_maybe_c1 = isStaticMaybeCollisionPair(net_pair, 1);
  req.local_static_maybe_c2 = isStaticMaybeCollisionPair(net_pair, 2);
  req.direct_forbid = local_c1 == CollisionType::ALWAYS ||
                      local_c2 == CollisionType::ALWAYS ||
                      req.topology_conflict;

  if (!req.direct_forbid) {
    req.need_b = req.local_static_maybe_c1 || req.local_static_maybe_c2;
    req.need_R_c1 = topo_c1 == TopologyType::VARIABLE;
    req.need_R_c2 = topo_c2 == TopologyType::VARIABLE;
    req.need_d_c1 = req.local_static_maybe_c1;
    req.need_d_c2 = req.local_static_maybe_c2;
  }
  req.skipped = !req.direct_forbid && !req.need_b && !req.need_R_c1 &&
                !req.need_R_c2 && !req.need_d_c1 && !req.need_d_c2;
  return req;
}

void ILPSolver::createBVarsForPair(const std::pair<int, int> &net_pair,
                                   int net1_id, int net2_id) {
  if (m_b_vars.find(net_pair) != m_b_vars.end()) {
    return;
  }
  auto &vars = m_b_vars[net_pair];
  vars.reserve(m_options.used_routing_layers);
  for (int l = 0; l < m_options.used_routing_layers; ++l) {
    const std::string suffix = "_" + std::to_string(net1_id) + "_" +
                               std::to_string(net2_id) + "_" +
                               std::to_string(l);
    vars.push_back(m_model.addVar(0.0, 1.0, 0.0, MDO_BINARY, "b" + suffix));
  }
}

void ILPSolver::createRVarsForPair(const std::pair<int, int> &net_pair,
                                   int net1_id, int net2_id,
                                   int chiplet_idx) {
  auto &var_map = (chiplet_idx == 1) ? m_R_vars : m_R_prime_vars;
  if (var_map.find(net_pair) != var_map.end()) {
    return;
  }
  const std::string suffix =
      "_" + std::to_string(net1_id) + "_" + std::to_string(net2_id);
  var_map[net_pair] = m_model.addVar(
      0.0, 1.0, 0.0, MDO_BINARY,
      (chiplet_idx == 1 ? "R" : "R_prime") + suffix);
}

MDOVar ILPSolver::ensureDVar(int net1_id, int net2_id, int l,
                             int chiplet_idx) {
  const auto key = std::make_tuple(net1_id, net2_id, l, chiplet_idx);
  auto d_it = m_d_vars.find(key);
  if (d_it != m_d_vars.end()) {
    return d_it->second;
  }
  const std::string suffix = "_" + std::to_string(net1_id) + "_" +
                             std::to_string(net2_id) + "_" +
                             std::to_string(l);
  MDOVar d_var = m_model.addVar(0.0, 1.0, 0.0, MDO_BINARY,
                                "d" + suffix + "_c" +
                                    std::to_string(chiplet_idx));
  m_d_vars[key] = d_var;
  return d_var;
}

ILPSolver::PairAuxStats ILPSolver::collectPairAuxStats() const {
  PairAuxStats stats;
  const int layers = m_options.used_routing_layers;
  stats.total_pairs =
      static_cast<int>(m_db.nets.size() * (m_db.nets.size() - 1) / 2);
  for (size_t i = 0; i < m_db.nets.size(); ++i) {
    for (size_t j = i + 1; j < m_db.nets.size(); ++j) {
      const std::pair<int, int> net_pair = {m_db.nets[i].id, m_db.nets[j].id};
      const PairAuxRequirement req = getPairAuxRequirement(net_pair);
      if (req.topology_variable) {
        ++stats.topology_variable_pairs;
      }
      if (req.local_static_maybe_c1 || req.local_static_maybe_c2) {
        ++stats.local_static_maybe_pairs;
      }
      if (req.direct_forbid) {
        ++stats.direct_forbid_pairs;
      }
      if (req.skipped) {
        ++stats.skipped_pairs;
      }
    }
  }
  for (const auto &entry : m_b_vars) {
    stats.created_b_vars += static_cast<int>(entry.second.size());
  }
  for (const auto &entry : m_R_vars) {
    (void)entry;
    ++stats.created_R_vars;
  }
  for (const auto &entry : m_R_prime_vars) {
    (void)entry;
    ++stats.created_R_prime_vars;
  }
  stats.created_d_vars = static_cast<int>(m_d_vars.size());
  const int all_pair_aux_vars = stats.total_pairs * layers * 5;
  const int sparse_aux_vars = stats.created_b_vars + stats.created_R_vars +
                              stats.created_R_prime_vars +
                              stats.created_d_vars;
  stats.removed_estimated_all_pair_aux_vars =
      std::max(0, all_pair_aux_vars - sparse_aux_vars);
  return stats;
}

void ILPSolver::createVariables() {
  int num_layers = m_options.used_routing_layers;

  // --- 1. Create core decision variables ---
  for (const auto &net : m_db.nets) {
    int net_id = net.id;
    // a_{n,l}: binary indicator for routing net n on layer l
    m_a_vars[net_id].resize(num_layers);
    for (int l = 0; l < num_layers; ++l) {
      m_a_vars[net_id][l] = m_model.addVar(0.0, 1.0, 0.0, MDO_BINARY,
                                           "a_" + std::to_string(net_id) + "_" +
                                               std::to_string(l));
    }

    // y_n, z_n: integer escape track variables bounded by feasible track sets
    // (covering all legal routing tracks including outer extension tracks).
    double y_lb = 0.0, y_ub = std::max(0, m_db.getRoutingTrackCount(1) - 1);
    if (m_options.use_track_constraints) {
      const auto &y_tracks =
          m_heuristics.getHeuristicResults().feasible_tracks_Y.at(net_id);
      if (!y_tracks.empty()) {
        y_lb = y_tracks.front();
        y_ub = y_tracks.back();
      }
    }
    m_y_vars[net_id] = m_model.addVar(y_lb, y_ub, 0.0, MDO_INTEGER,
                                      "y_" + std::to_string(net_id));

    double z_lb = 0.0, z_ub = std::max(0, m_db.getRoutingTrackCount(2) - 1);
    if (m_options.use_track_constraints) {
      const auto &z_tracks =
          m_heuristics.getHeuristicResults().feasible_tracks_Z.at(net_id);
      if (!z_tracks.empty()) {
        z_lb = z_tracks.front();
        z_ub = z_tracks.back();
      }
    }
    m_z_vars[net_id] = m_model.addVar(z_lb, z_ub, 0.0, MDO_INTEGER,
                                      "z_" + std::to_string(net_id));
  }

  // M_load_Y, M_load_Z: integer peak vertical track load variables per chiplet.
  m_m_load_y_var =
      m_model.addVar(0.0, m_db.tech_params.cap_v_1, 0.0, MDO_INTEGER,
                     "M_load_Y");
  m_m_load_z_var =
      m_model.addVar(0.0, m_db.tech_params.cap_v_2, 0.0, MDO_INTEGER,
                     "M_load_Z");

  // --- 2. Create sparse pair-level auxiliary variables on demand ---
  for (size_t i = 0; i < m_db.nets.size(); ++i) {
    for (size_t j = i + 1; j < m_db.nets.size(); ++j) {
      int net1_id = m_db.nets[i].id;
      int net2_id = m_db.nets[j].id;
      std::pair<int, int> net_pair = {net1_id, net2_id};
      const PairAuxRequirement req = getPairAuxRequirement(net_pair);
      if (req.need_b) {
        createBVarsForPair(net_pair, net1_id, net2_id);
      }
      if (req.need_R_c1) {
        createRVarsForPair(net_pair, net1_id, net2_id, 1);
      }
      if (req.need_R_c2) {
        createRVarsForPair(net_pair, net1_id, net2_id, 2);
      }
      for (int l = 0; l < num_layers; ++l) {
        if (req.need_d_c1) {
          ensureDVar(net1_id, net2_id, l, 1);
        }
        if (req.need_d_c2) {
          ensureDVar(net1_id, net2_id, l, 2);
        }
      }
    }
  }

  // --- 3. Create track-layer indicator variables u_{n,l,t} for capacity ---
  for (const auto &net : m_db.nets) {
    for (int l = 0; l < num_layers; ++l) {
      // Chiplet 1 feasible Y-tracks
      const auto &y_tracks =
          m_heuristics.getHeuristicResults().feasible_tracks_Y.at(net.id);
      for (int y : y_tracks) {
        m_u_vars_Y[{net.id, l, y}] =
            m_model.addVar(0.0, 1.0, 0.0, MDO_BINARY,
                           "uY_" + std::to_string(net.id) + "_" +
                               std::to_string(l) + "_" + std::to_string(y));
      }
      // Chiplet 2 feasible Z-tracks
      const auto &z_tracks =
          m_heuristics.getHeuristicResults().feasible_tracks_Z.at(net.id);
      for (int z : z_tracks) {
        m_u_vars_Z[{net.id, l, z}] =
            m_model.addVar(0.0, 1.0, 0.0, MDO_BINARY,
                           "uZ_" + std::to_string(net.id) + "_" +
                               std::to_string(l) + "_" + std::to_string(z));
      }
    }
  }
}

void ILPSolver::addBaseConstraints() {
  // --- Base constraints ---
  // Constraint A.1: Each net is assigned to exactly one routing layer.
  for (const auto &net : m_db.nets) {
    MDOLinExpr layer_sum = 0;
    for (int l = 0; l < m_options.used_routing_layers; ++l) {
      layer_sum += m_a_vars.at(net.id)[l];
    }
    m_model.addConstr(layer_sum == 1, "uniq_layer_" + std::to_string(net.id));
  }
  if (m_options.require_all_routing_layers) {
    for (int layer = 0; layer < m_options.used_routing_layers; ++layer) {
      MDOLinExpr assigned_nets = 0;
      for (const auto &net : m_db.nets) {
        assigned_nets += m_a_vars.at(net.id)[layer];
      }
      m_model.addConstr(assigned_nets >= 1,
                        "nonempty_layer_" + std::to_string(layer));
    }
  }
  // Constraint A.2: Linearize b_{n1,n2,l} = a_{n1,l} AND a_{n2,l} for created b vars.
  for (const auto &pair_entry : m_b_vars) {
    const int net1_id = pair_entry.first.first;
    const int net2_id = pair_entry.first.second;
    for (int l = 0; l < static_cast<int>(pair_entry.second.size()); ++l) {
      addBVar(net1_id, net2_id, l);
    }
  }
  // Unique track assignment is enforced in addCapacityConstraints().
}

MDOVar ILPSolver::addBVar(int net1_id, int net2_id, int l) {
  const std::pair<int, int> net_pair = {net1_id, net2_id};
  createBVarsForPair(net_pair, net1_id, net2_id);
  const auto &b_var = m_b_vars.at(net_pair).at(l);

  const auto linearized_key = std::make_tuple(net1_id, net2_id, l);
  if (m_b_linearized_layers.find(linearized_key) !=
      m_b_linearized_layers.end()) {
    return b_var;
  }

  const auto &a1 = m_a_vars.at(net1_id)[l];
  const auto &a2 = m_a_vars.at(net2_id)[l];
  std::string suffix = "_" + std::to_string(net1_id) + "_" +
                       std::to_string(net2_id) + "_" + std::to_string(l);

  // b <= a1
  m_model.addConstr(b_var - a1 <= 0, "b_le_a1" + suffix);
  // b <= a2
  m_model.addConstr(b_var - a2 <= 0, "b_le_a2" + suffix);
  // b >= a1 + a2 - 1
  m_model.addConstr(b_var - a1 - a2 >= -1, "b_ge_a1a2" + suffix);
  m_b_linearized_layers.insert(linearized_key);

  return b_var;
}

void ILPSolver::addCapacityConstraints() {
  addVerticalCapacityConstraintsForChiplet(1); // Y-tracks
  addVerticalCapacityConstraintsForChiplet(2); // Z-tracks
}

void ILPSolver::addVerticalCapacityConstraintsForChiplet(int chiplet_idx) {
  /**
   * Vertical track capacity constraints:
   * - Binary indicator u_{n,l,t} = 1 iff net n is routed on layer l and uses track t.
   * - Linearized via Big-M:
   *     track_var - t <= M * (1 - u_{n,l,t})
   *     t - track_var <= M * (1 - u_{n,l,t})
   *     sum_{t in F_{n,c}} u_{n,l,t} = a_{n,l}
   * - For every (l, t), sum_n u_{n,l,t} <= M_load (bounded by cap_v_c).
   */

  const ModuleContext &module_ctx = m_db.module_dims.module(chiplet_idx);
  // big_m covers the full track ID span including outer extension tracks.
  double big_m = static_cast<double>(std::max(1, m_db.getRoutingTrackCount(
                                                     chiplet_idx) -
                                                     1));

  // Step 1: Link u_{n,l,t} indicators to track_var and a_{n,l}.
  for (const auto &net : m_db.nets) {
    const auto &track_var =
        (chiplet_idx == 1) ? m_y_vars.at(net.id) : m_z_vars.at(net.id);
    const auto &feasible_tracks_map =
        (chiplet_idx == 1)
            ? m_heuristics.getHeuristicResults().feasible_tracks_Y.at(net.id)
            : m_heuristics.getHeuristicResults().feasible_tracks_Z.at(net.id);
    auto &u_vars_map = (chiplet_idx == 1) ? m_u_vars_Y : m_u_vars_Z;
    const std::string u_prefix = (chiplet_idx == 1) ? "uY" : "uZ";

    for (int l = 0; l < m_options.used_routing_layers; ++l) {
      for (int t : feasible_tracks_map) {
        auto u_var_key = std::make_tuple(net.id, l, t);
        if (u_vars_map.find(u_var_key) != u_vars_map.end()) {
          MDOVar u_var = u_vars_map.at(u_var_key);
          std::string suffix = "_" + std::to_string(net.id) + "_" +
                               std::to_string(l) + "_" + std::to_string(t);

          // Big-M linking: u = 1 => track_var == t.
          m_model.addConstr(track_var - t <= big_m * (1.0 - u_var),
                            u_prefix + "_track_upper" + suffix);
          m_model.addConstr(t - track_var <= big_m * (1.0 - u_var),
                            u_prefix + "_track_lower" + suffix);
        }
      }
    }
    // Exactly one track is active on layer l iff a_{n,l} == 1.
    for (int l = 0; l < m_options.used_routing_layers; ++l) {
      MDOLinExpr u_sum_expr = 0;
      for (int t : feasible_tracks_map) {
        auto u_var_key = std::make_tuple(net.id, l, t);
        if (u_vars_map.find(u_var_key) != u_vars_map.end()) {
          u_sum_expr += u_vars_map.at(u_var_key);
        }
      }
      m_model.addConstr(u_sum_expr == m_a_vars.at(net.id)[l],
                        u_prefix + "_uniq_track_" + std::to_string(net.id) +
                            "_" + std::to_string(l));
    }
  }

  // Step 2: Enforce per-track vertical capacity bounds.
  for (int l = 0; l < m_options.used_routing_layers; ++l) {
    std::set<int> active_tracks;

    for (const auto &net : m_db.nets) {
      const auto &feasible_tracks_map =
          (chiplet_idx == 1)
              ? m_heuristics.getHeuristicResults().feasible_tracks_Y.at(net.id)
              : m_heuristics.getHeuristicResults().feasible_tracks_Z.at(net.id);
      for (int t : feasible_tracks_map) {
        active_tracks.insert(t);
      }
    }

    for (int t : active_tracks) {
      MDOLinExpr track_load_expr = 0;
      int nets_on_track = 0;
      auto &u_vars_map = (chiplet_idx == 1) ? m_u_vars_Y : m_u_vars_Z;

      for (const auto &net : m_db.nets) {
        auto u_var_key = std::make_tuple(net.id, l, t);
        if (u_vars_map.find(u_var_key) != u_vars_map.end()) {
          track_load_expr += u_vars_map.at(u_var_key);
          nets_on_track++;
        }
      }

      if (nets_on_track > 0) {
        const std::string cap_prefix = (chiplet_idx == 1) ? "cap_Y_" : "cap_Z_";
        const MDOVar &load_var =
            (chiplet_idx == 1) ? m_m_load_y_var : m_m_load_z_var;

        m_model.addConstr(track_load_expr <= load_var,
                          cap_prefix + std::to_string(l) + "_" +
                              std::to_string(t));
      }
    }
  }
}

void ILPSolver::addLocalCollisionConstraints() {
  for (size_t i = 0; i < m_db.nets.size(); ++i) {
    for (size_t j = i + 1; j < m_db.nets.size(); ++j) {
      int net1_id = m_db.nets[i].id;
      int net2_id = m_db.nets[j].id;
      std::pair<int, int> net_pair = {net1_id, net2_id};

      auto type1 =
          m_heuristics.getPreanalysisResults().local_collision_types.at(1).at(
              net_pair);
      auto type2 =
          m_heuristics.getPreanalysisResults().local_collision_types.at(2).at(
              net_pair);
      const PairAuxRequirement req = getPairAuxRequirement(net_pair);

      for (int l = 0; l < m_options.used_routing_layers; ++l) {
        // Case 1: ALWAYS collides on either chiplet => forbid same layer.
        if (type1 == CollisionType::ALWAYS || type2 == CollisionType::ALWAYS) {
          m_model.addConstr(
              m_a_vars.at(net1_id)[l] + m_a_vars.at(net2_id)[l] <= 1,
              "local_always_collide_" + std::to_string(net1_id) + "_" +
                  std::to_string(net2_id) + "_" + std::to_string(l));
          continue;
        }
        if (req.direct_forbid) {
          continue;
        }

        // Case 2: Add static forbidden-zone constraints for active MAYBE pairs.
        bool is_high_risk_c1 = false;
        if (m_options.use_high_risk_analysis == false) {
          is_high_risk_c1 = true;
        } else if (m_options.use_high_risk_analysis &&
                   m_heuristics.getHeuristicResults()
                           .high_risk_local_pairs.find(1) !=
                       m_heuristics.getHeuristicResults()
                           .high_risk_local_pairs.end()) {
          const auto &c1_pairs =
              m_heuristics.getHeuristicResults().high_risk_local_pairs.at(1);
          is_high_risk_c1 = (std::find(c1_pairs.begin(), c1_pairs.end(),
                                       net_pair) != c1_pairs.end());
        }

        bool is_high_risk_c2 = false;
        if (m_options.use_high_risk_analysis == false) {
          is_high_risk_c2 = true;
        } else if (m_options.use_high_risk_analysis &&
                   m_heuristics.getHeuristicResults()
                           .high_risk_local_pairs.find(2) !=
                       m_heuristics.getHeuristicResults()
                           .high_risk_local_pairs.end()) {
          const auto &c2_pairs =
              m_heuristics.getHeuristicResults().high_risk_local_pairs.at(2);
          is_high_risk_c2 = (std::find(c2_pairs.begin(), c2_pairs.end(),
                                       net_pair) != c2_pairs.end());
        }

        if (is_high_risk_c1 && type1 == CollisionType::MAYBE) {
          addForbiddenZoneConstraint(net1_id, net2_id, l, 1);
        }

        if (is_high_risk_c2 && type2 == CollisionType::MAYBE) {
          addForbiddenZoneConstraint(net1_id, net2_id, l, 2);
        }
        // Case 3: NEVER or deferred low-risk pairs handled lazily.
      }
    }
  }
}

void ILPSolver::addForbiddenZoneConstraint(int net1_id, int net2_id, int l,
                                           int chiplet_idx) {
  /**
   * Forbidden-zone local collision avoidance constraints:
   * - Case 1 (r_n < r_n'): IF b_{n,n',l}=1 THEN
   *     (y_n' <= c_n AND y_n' <= y_n) OR (y_n' >= c_n + 1 AND y_n' >= y_n)
   *   Linearized with binary choice d_{n,n',l,c} (0 = left, 1 = right).
   * - Case 2 (r_n > r_n'): symmetric with n and n' swapped.
   * - Case 3 (r_n == r_n'): monotonic track ordering (y_n <= y_n' if c_n < c_n').
   */

  const NetInfo *n1_info = m_db.findNetInfo(net1_id); // n
  const NetInfo *n2_info = m_db.findNetInfo(net2_id); // n'
  if (!n1_info || !n2_info) {
    return;
  }

  int r1 = (chiplet_idx == 1) ? n1_info->r1 : n1_info->r2; // r_n
  int c1 = (chiplet_idx == 1) ? n1_info->c1 : n1_info->c2; // c_n
  int r2 = (chiplet_idx == 1) ? n2_info->r1 : n2_info->r2; // r_n'
  int c2 = (chiplet_idx == 1) ? n2_info->c1 : n2_info->c2; // c_n'

  const MDOVar &y1 =
      (chiplet_idx == 1) ? m_y_vars.at(net1_id) : m_z_vars.at(net1_id); // y_n
  const MDOVar &y2 =
      (chiplet_idx == 1) ? m_y_vars.at(net2_id) : m_z_vars.at(net2_id); // y_n'
  const MDOVar b_var = addBVar(net1_id, net2_id, l); // b_{n,n',l}
  const MDOVar d_var =
      ensureDVar(net1_id, net2_id, l, chiplet_idx); // d_{n,n',l,chiplet}

  // big_m covers the full track ID span including outer extension tracks.
  double big_m = static_cast<double>(std::max(1, m_db.getRoutingTrackCount(
                                                     chiplet_idx) -
                                                     1));
  std::string suffix = "_" + std::to_string(net1_id) + "_" +
                       std::to_string(net2_id) + "_" + std::to_string(l) +
                       "_c" + std::to_string(chiplet_idx);

  // Case 3: Same-row bump pair (r_n == r_n').
  if (r1 == r2) {
    if (c1 == c2) {
      return; // Same pin; no constraint needed.
    }

    if (c1 < c2) {
      // Case 3.1: c_n < c_n' => y_n <= y_n' when b == 1.
      m_model.addConstr(y1 - y2 <= big_m * (1.0 - b_var),
                        "same_row_order1" + suffix);
    } else { // c1 > c2
      // Case 3.2: c_n > c_n' => y_n >= y_n' when b == 1.
      m_model.addConstr(y2 - y1 <= big_m * (1.0 - b_var),
                        "same_row_order2" + suffix);
    }
    return;
  }

  // Case 1: r_n < r_n' (net1 below net2).
  if (r1 < r2) {
    // y_{n'} - c_{n} <= big_m * d + (1 - b) * big_m
    m_model.addConstr(y2 - c1 <= big_m * d_var + (1.0 - b_var) * big_m,
                      "forbidden1" + suffix);

    // y_{n'} - y_n <= big_m * d + (1 - b) * big_m
    m_model.addConstr(y2 - y1 <= big_m * d_var + (1.0 - b_var) * big_m,
                      "forbidden2" + suffix);

    // c_{n} + 1 - y_{n'} <= big_m * (1 - d) + (1 - b) * big_m
    m_model.addConstr(c1 + 1 - y2 <=
                          big_m * (1.0 - d_var) + (1.0 - b_var) * big_m,
                      "forbidden3" + suffix);

    // y_n - y_{n'} <= big_m * (1 - d) + (1 - b) * big_m
    m_model.addConstr(y1 - y2 <= big_m * (1.0 - d_var) + (1.0 - b_var) * big_m,
                      "forbidden4" + suffix);

  } else { // Case 2: r_n' < r_n (net2 below net1; symmetric).
    m_model.addConstr(y1 - c2 <= big_m * d_var + (1.0 - b_var) * big_m,
                      "forbidden1" + suffix);

    m_model.addConstr(y1 - y2 <= big_m * d_var + (1.0 - b_var) * big_m,
                      "forbidden2" + suffix);

    m_model.addConstr(c2 + 1 - y1 <=
                          big_m * (1.0 - d_var) + (1.0 - b_var) * big_m,
                      "forbidden3" + suffix);

    m_model.addConstr(y2 - y1 <= big_m * (1.0 - d_var) + (1.0 - b_var) * big_m,
                      "forbidden4" + suffix);
  }
}

void ILPSolver::addGlobalTopologyConstraints() {
  /**
   * Global cross-chiplet planar ordering constraints:
   * For face-to-face chiplets, two nets sharing layer l must have mirrored
   * relative left/right order across Chiplet 1 (R) and Chiplet 2 (R'):
   *   a_{n1,l} = a_{n2,l} = 1 => R + R' = 1.
   * Constant-order incompatible pairs are directly forbidden from sharing a layer.
   */

  for (size_t i = 0; i < m_db.nets.size(); ++i) {
    for (size_t j = i + 1; j < m_db.nets.size(); ++j) {
      int net1_id = m_db.nets[i].id;
      int net2_id = m_db.nets[j].id;
      std::pair<int, int> net_pair = {net1_id, net2_id};

      auto type1 =
          m_heuristics.getPreanalysisResults().global_topology_types.at(1).at(
              net_pair);
      auto type2 =
          m_heuristics.getPreanalysisResults().global_topology_types.at(2).at(
              net_pair);
      const PairAuxRequirement req = getPairAuxRequirement(net_pair);
      if (req.direct_forbid && !req.topology_conflict) {
        continue;
      }

      if (!req.direct_forbid) {
        if (type1 == TopologyType::VARIABLE) {
          defineRelativeOrderVar(net1_id, net2_id, 1);
        }
        if (type2 == TopologyType::VARIABLE) {
          defineRelativeOrderVar(net1_id, net2_id, 2);
        }
      }

      for (int l = 0; l < m_options.used_routing_layers; ++l) {
        // Case A: At least one side has variable relative order.
        if (type1 == TopologyType::VARIABLE ||
            type2 == TopologyType::VARIABLE) {
          if (req.direct_forbid) {
            continue;
          }
          MDOLinExpr mirror_expr = 0;

          if (type1 == TopologyType::VARIABLE) {
            const auto &R_var = m_R_vars.at(net_pair);
            mirror_expr += R_var;
          } else {
            mirror_expr += topologyConstantValue(type1);
          }

          if (type2 == TopologyType::VARIABLE) {
            const auto &R_prime_var = m_R_prime_vars.at(net_pair);
            mirror_expr += R_prime_var;
          } else {
            mirror_expr += topologyConstantValue(type2);
          }

          // Conditional mirror symmetry: a_i,l = a_j,l = 1 => R + R' = 1
          // (equivalent to b-gating without allocating topology-only b vars).
          const auto &a1 = m_a_vars.at(net1_id)[l];
          const auto &a2 = m_a_vars.at(net2_id)[l];
          m_model.addConstr(mirror_expr >= a1 + a2 - 1.0,
                            "mirror_lower_" + std::to_string(net1_id) + "_" +
                                std::to_string(net2_id) + "_" +
                                std::to_string(l));

          m_model.addConstr(mirror_expr <= 3.0 - a1 - a2,
                            "mirror_upper_" + std::to_string(net1_id) + "_" +
                                std::to_string(net2_id) + "_" +
                                std::to_string(l));
        }
        // Case B: Both sides have constant relative order.
        else {
          bool mirror_ok = (type1 == TopologyType::CONSTANT_L &&
                            type2 == TopologyType::CONSTANT_R) ||
                           (type1 == TopologyType::CONSTANT_R &&
                            type2 == TopologyType::CONSTANT_L);

          if (!mirror_ok) {
            // Incompatible constant orders: forbid same layer.
            m_model.addConstr(
                m_a_vars.at(net1_id)[l] + m_a_vars.at(net2_id)[l] <= 1,
                "topo_const_conflict_" + std::to_string(net1_id) + "_" +
                    std::to_string(net2_id) + "_" + std::to_string(l));
          }
        }
      }
    }
  }
}

void ILPSolver::defineRelativeOrderVar(int net1_id, int net2_id,
                                       int chiplet_idx) {
  /**
   * Define layer-independent binary relative order variable R_{n,n'}:
   *   R_{n,n'} = 1 iff net n escapes to the right of net n'.
   *   - r_n < r_n': R = 1 <=> y_n' <= c_n
   *   - r_n > r_n': R = 1 <=> y_n > c_n'
   *   - r_n == r_n': constant (handled during preanalysis).
   */

  const NetInfo *n1_info = m_db.findNetInfo(net1_id);
  const NetInfo *n2_info = m_db.findNetInfo(net2_id);
  if (!n1_info || !n2_info) {
    return;
  }

  int r1 = (chiplet_idx == 1) ? n1_info->r1 : n1_info->r2;
  int r2 = (chiplet_idx == 1) ? n2_info->r1 : n2_info->r2;
  int c1 = (chiplet_idx == 1) ? n1_info->c1 : n1_info->c2;
  int c2 = (chiplet_idx == 1) ? n2_info->c1 : n2_info->c2;
  const MDOVar &y1 =
      (chiplet_idx == 1) ? m_y_vars.at(net1_id) : m_z_vars.at(net1_id);
  const MDOVar &y2 =
      (chiplet_idx == 1) ? m_y_vars.at(net2_id) : m_z_vars.at(net2_id);
  const std::pair<int, int> net_pair = {net1_id, net2_id};
  auto &defined_pairs =
      (chiplet_idx == 1) ? m_R_defined_pairs : m_R_prime_defined_pairs;
  if (!defined_pairs.insert(net_pair).second) {
    return;
  }

  const MDOVar &R_var =
      (chiplet_idx == 1) ? m_R_vars.at(net_pair) : m_R_prime_vars.at(net_pair);
  // big_m covers the full track ID span including outer extension tracks.
  double big_m = static_cast<double>(std::max(1, m_db.getRoutingTrackCount(
                                                     chiplet_idx) -
                                                     1));
  std::string suffix = "_" + std::to_string(net1_id) + "_" +
                       std::to_string(net2_id) + "_c" +
                       std::to_string(chiplet_idx);

  // Relative order is only variable when bump rows differ.
  if (r1 == r2)
    return;

  // R = 1 <=> ((r1 < r2) AND (y2 <= c1)) OR ((r1 > r2) AND (y1 > c2))
  if (r1 < r2) {
    // R = 1 => y2 <= c1
    m_model.addConstr(y2 - c1 <= big_m * (1.0 - R_var),
                      "R_def1" + suffix);
    // R = 0 => y2 >= c1 + 1
    m_model.addConstr(y2 - (c1 + 1) >= -big_m * R_var,
                      "R_def2" + suffix);
  } else { // r1 > r2
    // R = 1 => y1 >= c2 + 1
    m_model.addConstr(y1 - (c2 + 1) >= -big_m * (1.0 - R_var),
                      "R_def3" + suffix);
    // R = 0 => y1 <= c2
    m_model.addConstr(y1 - c2 <= big_m * R_var,
                      "R_def4" + suffix);
  }
}

void ILPSolver::setObjective() {
  // Keep feasibility-first objective for runtime stability in large-case
  // branch-and-cut; layering quality is handled by downstream detailed routing.
  const double weight_y = 0.0;
  const double weight_z = 0.0;
  MDOLinExpr objective_expr =
      weight_y * m_m_load_y_var + weight_z * m_m_load_z_var;
  m_model.setObjective(objective_expr, MDO_MINIMIZE);
}

void ILPSolver::extractSolution() {
  solution.assignments.clear();
  solution.unrouted_nets.clear();
  solution.track_net_orders.clear();

  // 1. Extract layer and escape-track assignments.
  for (const auto &net : m_db.nets) {
    bool routed = false;
    for (int l = 0; l < m_options.used_routing_layers; ++l) {
      if (std::round(m_a_vars.at(net.id)[l].get(MDO_DoubleAttr_X)) > 0.5) {
        RoutingAssignment assign;
        assign.net_id = net.id;
        assign.layer = l;
        assign.y_track = static_cast<int>(
            std::round(m_y_vars.at(net.id).get(MDO_DoubleAttr_X)));
        assign.z_track = static_cast<int>(
            std::round(m_z_vars.at(net.id).get(MDO_DoubleAttr_X)));
        solution.assignments.push_back(assign);
        solution.net_id_to_assignments[net.id] = solution.assignments.back();
        routed = true;
        break;
      }
    }
    if (!routed) {
      solution.unrouted_nets.push_back(net.id);
    }
  }

  // 2. Extract objective value.
  solution.total_cost = m_model.get(MDO_DoubleAttr_ObjVal);

  // 3. Extract per-track left-to-right net orders.
  extractTrackNetOrders();
}

void ILPSolver::extractTrackNetOrders() {
  // Collect nets sharing each (chiplet, layer, track) and topologically sort
  // them according to their relative order variables R / R'.

  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    for (int layer = 0; layer < m_options.used_routing_layers; ++layer) {
      std::map<int, std::vector<int>> track_nets; // track -> [net_ids]

      for (const auto &assignment : solution.assignments) {
        if (assignment.layer == layer) {
          int track =
              (chiplet_idx == 1) ? assignment.y_track : assignment.z_track;
          track_nets[track].push_back(assignment.net_id);
        }
      }

      for (auto &track_entry : track_nets) {
        int track = track_entry.first;
        std::vector<int> &nets = track_entry.second;

        if (nets.size() <= 1) {
          solution.track_net_orders[chiplet_idx][layer][track] = nets;
          continue;
        }

        std::vector<int> ordered_nets =
            topologicalSortNets(nets, layer, chiplet_idx);
        solution.track_net_orders[chiplet_idx][layer][track] = ordered_nets;
      }
    }
  }
}

std::vector<int> ILPSolver::topologicalSortNets(const std::vector<int> &nets,
                                                int layer, int chiplet_idx) {
  if (nets.size() <= 1) {
    return nets;
  }
  (void)layer;

  // Build directed precedence graph (left -> right).
  std::map<int, std::set<int>>
      graph; // net_id -> set of nets that should be to its right
  std::map<int, int> in_degree;

  for (int net : nets) {
    graph[net] = std::set<int>();
    in_degree[net] = 0;
  }

  // Populate pairwise edges from constant topology or solved R variables.
  for (size_t i = 0; i < nets.size(); ++i) {
    for (size_t j = i + 1; j < nets.size(); ++j) {
      int net1 = nets[i];
      int net2 = nets[j];

      // Match canonical (min, max) key ordering in m_R_vars.
      std::pair<int, int> net_pair = (net1 < net2) ? std::make_pair(net1, net2)
                                                   : std::make_pair(net2, net1);

      double r_val = 0.0;
      auto topology_type = m_heuristics.getPreanalysisResults()
                               .global_topology_types.at(chiplet_idx)
                               .at(net_pair);
      if (topology_type == TopologyType::CONSTANT_R) {
        r_val = 1.0;
      } else if (topology_type == TopologyType::CONSTANT_L) {
        r_val = 0.0;
      } else {
        auto r_it = m_R_vars.find(net_pair);
        auto r_prime_it = m_R_prime_vars.find(net_pair);
        if (chiplet_idx == 1) {
          if (r_it == m_R_vars.end()) {
            throw std::runtime_error("Missing chiplet-1 topology R variable");
          }
          r_val = r_it->second.get(MDO_DoubleAttr_X);
        } else {
          if (r_prime_it == m_R_prime_vars.end()) {
            throw std::runtime_error("Missing chiplet-2 topology R variable");
          }
          r_val = r_prime_it->second.get(MDO_DoubleAttr_X);
        }
      }

      bool n_right_of_n_prime = (r_val > 0.5);

      if (net_pair.first == net1) {
        if (n_right_of_n_prime) {
          // net1 is to the right of net2
          graph[net2].insert(net1);
          in_degree[net1]++;
        } else {
          // net1 is to the left of net2
          graph[net1].insert(net2);
          in_degree[net2]++;
        }
      } else {
        if (n_right_of_n_prime) {
          // net2 is to the right of net1
          graph[net1].insert(net2);
          in_degree[net2]++;
        } else {
          // net2 is to the left of net1
          graph[net2].insert(net1);
          in_degree[net1]++;
        }
      }
    }
  }

  // Kahn's topological sort.
  std::queue<int> zero_degree_queue;
  for (int net : nets) {
    if (in_degree[net] == 0) {
      zero_degree_queue.push(net);
    }
  }

  std::vector<int> result;
  while (!zero_degree_queue.empty()) {
    int current = zero_degree_queue.front();
    zero_degree_queue.pop();
    result.push_back(current);

    for (int neighbor : graph[current]) {
      in_degree[neighbor]--;
      if (in_degree[neighbor] == 0) {
        zero_degree_queue.push(neighbor);
      }
    }
  }

  // Fall back to original order if a cycle is detected.
  if (result.size() != nets.size()) {
    if (m_options.debug_mode) {
      m_debug_log
          << "    Error: Circular dependency detected in track net ordering, "
          << "using original order as fallback" << std::endl;
    }
    return nets;
  }

  return result;
}
bool ILPSolver::checkSolutionConstraints() {
  ConstraintChecker checker(m_db, *this, m_heuristics, m_options);

  // Verify variable domain bounds.
  std::set<int> invalid_nets;
  bool bounds_valid = checker.checkVariableBounds(invalid_nets);

  if (!bounds_valid) {
    std::cout << "[ILPSolver] Found " << invalid_nets.size()
              << " nets with invalid variable bounds" << std::endl;
    return false;
  }

  // Verify horizontal track capacity.
  std::vector<ConstraintViolation> violations;
  bool horizontal_valid = !checker.checkHorizontalCapacityViolations(
      invalid_nets, violations, false);

  if (!horizontal_valid) {
    std::cout << "[ILPSolver] Found " << violations.size()
              << " horizontal capacity violations" << std::endl;
    addViolatedConstraints(violations);
    return false;
  }

  // Verify deferred local collisions (if any).
  violations.clear();
  bool collision_valid =
      !checker.checkLocalCollisionViolations(invalid_nets, violations, false);

  if (!collision_valid) {
    std::cout << "[ILPSolver] Found " << violations.size()
              << " local collision violations" << std::endl;
    addViolatedConstraints(violations);
    return false;
  }

  return true;
}

MDOLinExpr ILPSolver::buildHorizontalCapacityExpr(int chiplet_idx, int layer,
                                                  int grid_row,
                                                  int grid_col) const {
  MDOLinExpr expr = 0;
  const auto &feasible_tracks_all =
      (chiplet_idx == 1) ? m_heuristics.getHeuristicResults().feasible_tracks_Y
                         : m_heuristics.getHeuristicResults().feasible_tracks_Z;
  const auto &u_vars_map = (chiplet_idx == 1) ? m_u_vars_Y : m_u_vars_Z;

  for (const auto &net : m_db.nets) {
    const int r_bump = (chiplet_idx == 1) ? net.r1 : net.r2;
    if (r_bump != grid_row) {
      continue;
    }
    const int c_bump = (chiplet_idx == 1) ? net.c1 : net.c2;
    auto tracks_it = feasible_tracks_all.find(net.id);
    if (tracks_it == feasible_tracks_all.end()) {
      continue;
    }
    for (int t : tracks_it->second) {
      const int c_start = (c_bump < t) ? c_bump : (t + 1);
      const int c_end = (c_bump < t) ? (t - 1) : c_bump;
      if (grid_col >= c_start && grid_col < c_end) {
        auto u_it = u_vars_map.find(std::make_tuple(net.id, layer, t));
        if (u_it != u_vars_map.end()) {
          expr += u_it->second;
        }
      }
    }
  }
  return expr;
}

void ILPSolver::addViolatedConstraints(
    const std::vector<ConstraintViolation> &violations) {
  for (const auto &violation : violations) {
    if (violation.type == ConstraintViolation::HORIZONTAL_CAPACITY) {
      // Exact track-specific horizontal capacity cut:
      // sum_{n} sum_{t in F_{n,c}} h_{n,c,r,q}(t) * u_{n,l,t,c} <= C^H_c
      MDOLinExpr constraint_expr = buildHorizontalCapacityExpr(
          violation.chiplet_idx, violation.layer, violation.grid_row,
          violation.grid_col);

      int cap_h = (violation.chiplet_idx == 1) ? m_db.tech_params.cap_h_1
                                               : m_db.tech_params.cap_h_2;
      m_model.addConstr(constraint_expr <= static_cast<double>(cap_h),
                        "horizontal_cap_" +
                            std::to_string(violation.chiplet_idx) + "_" +
                            std::to_string(violation.grid_row) + "_" +
                            std::to_string(violation.grid_col) + "_" +
                            std::to_string(violation.layer));

      std::cout
          << "[ILPSolver] Added horizontal capacity constraint for chiplet "
          << violation.chiplet_idx << " grid (" << violation.grid_row << ","
          << violation.grid_col << ") layer " << violation.layer << std::endl;

    } else if (violation.type == ConstraintViolation::LOCAL_COLLISION) {
      // Add lazy forbidden-zone constraints on both chiplets.
      if (violation.involved_nets.size() == 2) {
        int net1_id = violation.involved_nets[0];
        int net2_id = violation.involved_nets[1];

        for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
          addForbiddenZoneConstraint(net1_id, net2_id, violation.layer,
                                     chiplet_idx);
        }

        std::cout
            << "[ILPSolver] Added physical collision constraints between net "
            << net1_id << " and " << net2_id << " on layer " << violation.layer
            << " (using addForbiddenZoneConstraint logic)" << std::endl;
      }
    }
  }
}

void ILPSolver::logDetailedVariableCreation() {
  m_debug_log << "\n=== Detailed Variable Creation Analysis ===" << std::endl;

  // Core decision variable counts.
  m_debug_log << "\n[Core Decision Variables]" << std::endl;
  m_debug_log << "Number of nets: " << m_db.nets.size() << std::endl;
  m_debug_log << "Number of layers: " << m_options.used_routing_layers
              << std::endl;

  int total_a_vars = m_db.nets.size() * m_options.used_routing_layers;
  int total_y_vars = m_db.nets.size();
  int total_z_vars = m_db.nets.size();

  m_debug_log << "a_{n,l} variables (layer assignment): " << total_a_vars
              << std::endl;
  m_debug_log << "y_n variables (Y-track selection): " << total_y_vars
              << std::endl;
  m_debug_log << "z_n variables (Z-track selection): " << total_z_vars
              << std::endl;
  m_debug_log << "M_load variables: 2 (M_load_Y, M_load_Z)" << std::endl;

  // Y/Z track bound statistics.
  m_debug_log << "\n[Track Variable Bounds Analysis]" << std::endl;

  int constrained_y_vars = 0, constrained_z_vars = 0;
  double total_y_range = 0, total_z_range = 0;

  for (const auto &net : m_db.nets) {
    if (m_options.use_track_constraints) {
      const auto &y_tracks =
          m_heuristics.getHeuristicResults().feasible_tracks_Y.at(net.id);
      const auto &z_tracks =
          m_heuristics.getHeuristicResults().feasible_tracks_Z.at(net.id);

      if (!y_tracks.empty()) {
        constrained_y_vars++;
        total_y_range += (y_tracks.back() - y_tracks.front() + 1);
      }
      if (!z_tracks.empty()) {
        constrained_z_vars++;
        total_z_range += (z_tracks.back() - z_tracks.front() + 1);
      }
    }
  }

  if (m_options.use_track_constraints) {
    m_debug_log << "Y-variables with feasible track constraints: "
                << constrained_y_vars << "/" << m_db.nets.size() << std::endl;
    m_debug_log << "Z-variables with feasible track constraints: "
                << constrained_z_vars << "/" << m_db.nets.size() << std::endl;
    m_debug_log << "Average Y-track range per net: "
                << (constrained_y_vars > 0 ? total_y_range / constrained_y_vars
                                           : 0)
                << std::endl;
    m_debug_log << "Average Z-track range per net: "
                << (constrained_z_vars > 0 ? total_z_range / constrained_z_vars
                                           : 0)
                << std::endl;
  } else {
    m_debug_log << "Track constraints disabled - using full track ranges"
                << std::endl;
    m_debug_log << "Y-variables range: [0, "
                << std::max(0, m_db.getRoutingTrackCount(1) - 1) << "]"
                << std::endl;
    m_debug_log << "Z-variables range: [0, "
                << std::max(0, m_db.getRoutingTrackCount(2) - 1) << "]"
                << std::endl;
  }

  // Pair auxiliary variable statistics.
  m_debug_log << "\n[Auxiliary Variables]" << std::endl;

  int net_pairs = (m_db.nets.size() * (m_db.nets.size() - 1)) / 2;
  const PairAuxStats pair_aux_stats = collectPairAuxStats();
  int total_b_vars = pair_aux_stats.created_b_vars;
  int total_R_vars = pair_aux_stats.created_R_vars;
  int total_R_prime_vars = pair_aux_stats.created_R_prime_vars;
  int total_d_vars = pair_aux_stats.created_d_vars;

  m_debug_log << "Net pairs: " << net_pairs << std::endl;
  m_debug_log << "Pair auxiliary sparsification:" << std::endl;
  m_debug_log << "  Topology variable pairs: "
              << pair_aux_stats.topology_variable_pairs << std::endl;
  m_debug_log << "  Local static MAYBE pairs: "
              << pair_aux_stats.local_static_maybe_pairs << std::endl;
  m_debug_log << "  Direct forbid pairs: "
              << pair_aux_stats.direct_forbid_pairs << std::endl;
  m_debug_log << "  Skipped pairs: " << pair_aux_stats.skipped_pairs
              << std::endl;
  m_debug_log << "  Removed estimated all-pair aux vars: "
              << pair_aux_stats.removed_estimated_all_pair_aux_vars
              << std::endl;
  m_debug_log << "b_{n,n',l} variables (same layer indicator): " << total_b_vars
              << std::endl;
  m_debug_log << "R_{n,n'} variables (relative order C1): " << total_R_vars
              << std::endl;
  m_debug_log << "R'_{n,n'} variables (relative order C2): "
              << total_R_prime_vars << std::endl;
  m_debug_log << "d_{n,n',l,c} variables (forbidden zone): " << total_d_vars
              << std::endl;

  // Capacity u-variable statistics.
  m_debug_log << "\n[Capacity Constraint Variables]" << std::endl;

  int total_u_y_vars = 0, total_u_z_vars = 0;
  for (const auto &net : m_db.nets) {
    const auto &y_tracks =
        m_heuristics.getHeuristicResults().feasible_tracks_Y.at(net.id);
    const auto &z_tracks =
        m_heuristics.getHeuristicResults().feasible_tracks_Z.at(net.id);

    total_u_y_vars += y_tracks.size() * m_options.used_routing_layers;
    total_u_z_vars += z_tracks.size() * m_options.used_routing_layers;
  }

  m_debug_log << "u_{n,l,y} variables (Y-track usage): " << total_u_y_vars
              << std::endl;
  m_debug_log << "u_{n,l,z} variables (Z-track usage): " << total_u_z_vars
              << std::endl;

  // Total variable summary.
  int total_variables = total_a_vars + total_y_vars + total_z_vars +
                        2 + // core variables
                        total_b_vars + total_R_vars + total_R_prime_vars +
                        total_d_vars +                   // auxiliary variables
                        total_u_y_vars + total_u_z_vars; // capacity variables

  m_debug_log << "\n[Total Variable Count]" << std::endl;
  m_debug_log << "Total decision variables: " << total_variables << std::endl;
  m_debug_log << "  - Binary variables: "
              << (total_a_vars + total_b_vars + total_R_vars +
                  total_R_prime_vars + total_d_vars + total_u_y_vars +
                  total_u_z_vars)
              << std::endl;
  m_debug_log << "  - Integer variables: " << (total_y_vars + total_z_vars + 2)
              << std::endl;

  // Variable efficiency metrics.
  m_debug_log << "\n[Variable Efficiency Analysis]" << std::endl;
  double vars_per_net = static_cast<double>(total_variables) / m_db.nets.size();
  double vars_per_layer =
      static_cast<double>(total_variables) / m_options.used_routing_layers;

  m_debug_log << "Variables per net: " << vars_per_net << std::endl;
  m_debug_log << "Variables per layer: " << vars_per_layer << std::endl;

  if (m_options.use_track_constraints) {
    const int total_track_slots =
        m_db.getRoutingTrackCount(1) + m_db.getRoutingTrackCount(2);
    double reduction_ratio =
        (total_u_y_vars + total_u_z_vars) /
        static_cast<double>(m_db.nets.size() * m_options.used_routing_layers *
                            total_track_slots);
    m_debug_log << "U-variable reduction ratio (vs. full tracks): "
                << (reduction_ratio * 100.0) << "%" << std::endl;
  }
}

void ILPSolver::logDetailedConstraintConstruction() {
  m_debug_log << "\n=== Detailed Constraint Construction Analysis ==="
              << std::endl;

  // Base constraints.
  m_debug_log << "\n[Base Constraints]" << std::endl;
  int unique_layer_constraints = m_db.nets.size();
  m_debug_log << "Unique layer assignment constraints: "
              << unique_layer_constraints << std::endl;
  m_debug_log << "  Each net assigned to exactly one layer: sum_l a_{n,l} = 1"
              << std::endl;

  // Capacity constraints.
  m_debug_log << "\n[Capacity Constraints Analysis]" << std::endl;

  int u_constraint_count = 0;
  int unique_track_constraints = 0;
  int capacity_bound_constraints = 0;

  for (const auto &net : m_db.nets) {
    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      const auto &feasible_tracks =
          (chiplet_idx == 1)
              ? m_heuristics.getHeuristicResults().feasible_tracks_Y.at(net.id)
              : m_heuristics.getHeuristicResults().feasible_tracks_Z.at(net.id);

      for (int l = 0; l < m_options.used_routing_layers; ++l) {
        // Two Big-M linking constraints per feasible track.
        u_constraint_count += feasible_tracks.size() * 2;
        // One unique-track constraint per (net, layer).
        unique_track_constraints += 1;
      }
    }
  }

  // Count active tracks for capacity bounds.
  std::set<int> y_active_tracks, z_active_tracks;
  for (const auto &net : m_db.nets) {
    const auto &y_tracks =
        m_heuristics.getHeuristicResults().feasible_tracks_Y.at(net.id);
    const auto &z_tracks =
        m_heuristics.getHeuristicResults().feasible_tracks_Z.at(net.id);
    for (int t : y_tracks)
      y_active_tracks.insert(t);
    for (int t : z_tracks)
      z_active_tracks.insert(t);
  }
  capacity_bound_constraints =
      (y_active_tracks.size() + z_active_tracks.size()) *
      m_options.used_routing_layers;

  m_debug_log << "Vertical capacity constraints:" << std::endl;
  m_debug_log << "  U-variable Big-M constraints: " << u_constraint_count
              << std::endl;
  m_debug_log << "  Unique track selection: " << unique_track_constraints
              << std::endl;
  m_debug_log << "  Track capacity bounds: " << capacity_bound_constraints
              << std::endl;
  m_debug_log << "  Active Y-tracks: " << y_active_tracks.size() << std::endl;
  m_debug_log << "  Active Z-tracks: " << z_active_tracks.size() << std::endl;

  // Local collision constraints.
  m_debug_log << "\n[Local Collision Constraints Analysis]" << std::endl;

  int always_collision_constraints = 0;
  int forbidden_zone_constraints_c1 = 0;
  int forbidden_zone_constraints_c2 = 0;

  for (size_t i = 0; i < m_db.nets.size(); ++i) {
    for (size_t j = i + 1; j < m_db.nets.size(); ++j) {
      int net1_id = m_db.nets[i].id;
      int net2_id = m_db.nets[j].id;
      std::pair<int, int> net_pair = {net1_id, net2_id};

      auto type1 =
          m_heuristics.getPreanalysisResults().local_collision_types.at(1).at(
              net_pair);
      auto type2 =
          m_heuristics.getPreanalysisResults().local_collision_types.at(2).at(
              net_pair);
      const PairAuxRequirement req = getPairAuxRequirement(net_pair);

      for (int l = 0; l < m_options.used_routing_layers; ++l) {
        if (type1 == CollisionType::ALWAYS || type2 == CollisionType::ALWAYS) {
          always_collision_constraints++;
        } else if (!req.direct_forbid) {
          if (req.local_static_maybe_c1) {
            forbidden_zone_constraints_c1 += 4;
          }
          if (req.local_static_maybe_c2) {
            forbidden_zone_constraints_c2 += 4;
          }
        }
      }
    }
  }

  m_debug_log << "ALWAYS collision constraints (a + a' <= 1): "
              << always_collision_constraints << std::endl;
  m_debug_log << "Forbidden zone constraints Chiplet 1: "
              << forbidden_zone_constraints_c1 << std::endl;
  m_debug_log << "Forbidden zone constraints Chiplet 2: "
              << forbidden_zone_constraints_c2 << std::endl;

  // Global topology constraints.
  m_debug_log << "\n[Global Topology Constraints Analysis]" << std::endl;

  int b_var_constraints = 0;
  int variable_R_constraints = 0;
  int constant_R_constraints = 0;
  int mirror_symmetry_constraints = 0;
  int topology_conflict_constraints = 0;
  b_var_constraints = static_cast<int>(m_b_linearized_layers.size()) * 3;

  for (size_t i = 0; i < m_db.nets.size(); ++i) {
    for (size_t j = i + 1; j < m_db.nets.size(); ++j) {
      int net1_id = m_db.nets[i].id;
      int net2_id = m_db.nets[j].id;
      std::pair<int, int> net_pair = {net1_id, net2_id};

      auto type1 =
          m_heuristics.getPreanalysisResults().global_topology_types.at(1).at(
              net_pair);
      auto type2 =
          m_heuristics.getPreanalysisResults().global_topology_types.at(2).at(
              net_pair);
      const PairAuxRequirement req = getPairAuxRequirement(net_pair);

      if (type1 == TopologyType::VARIABLE || type2 == TopologyType::VARIABLE) {
        if (req.direct_forbid) {
          continue;
        }
        // R/R' definitions are layer-independent; mirror rows remain per layer.
        if (type1 == TopologyType::VARIABLE) {
          variable_R_constraints += 2;
        }
        if (type2 == TopologyType::VARIABLE) {
          variable_R_constraints += 2;
        }
        mirror_symmetry_constraints += 2 * m_options.used_routing_layers;
      } else {
        bool mirror_ok = (type1 == TopologyType::CONSTANT_L &&
                          type2 == TopologyType::CONSTANT_R) ||
                         (type1 == TopologyType::CONSTANT_R &&
                          type2 == TopologyType::CONSTANT_L);
        if (!mirror_ok) {
          topology_conflict_constraints += m_options.used_routing_layers;
        }
      }
    }
  }

  m_debug_log << "B-variable linearization constraints: " << b_var_constraints
              << std::endl;
  m_debug_log << "Variable R Big-M constraints: " << variable_R_constraints
              << std::endl;
  m_debug_log << "Constant R relaxation constraints: " << constant_R_constraints
              << std::endl;
  m_debug_log << "Mirror same-layer gate constraints: "
              << mirror_symmetry_constraints
              << std::endl;
  m_debug_log << "Topology conflict constraints: "
              << topology_conflict_constraints << std::endl;

  // Total constraint count.
  int total_constraints =
      unique_layer_constraints + u_constraint_count + unique_track_constraints +
      capacity_bound_constraints + always_collision_constraints +
      forbidden_zone_constraints_c1 + forbidden_zone_constraints_c2 +
      b_var_constraints + variable_R_constraints + constant_R_constraints +
      mirror_symmetry_constraints + topology_conflict_constraints;

  m_debug_log << "\n[Total Constraint Count]" << std::endl;
  m_debug_log << "Total static constraints: " << total_constraints << std::endl;

  // Constraint density metrics.
  m_debug_log << "\n[Constraint Efficiency Analysis]" << std::endl;
  double constraints_per_net =
      static_cast<double>(total_constraints) / m_db.nets.size();
  double constraints_per_layer =
      static_cast<double>(total_constraints) / m_options.used_routing_layers;

  m_debug_log << "Constraints per net: " << constraints_per_net << std::endl;
  m_debug_log << "Constraints per layer: " << constraints_per_layer
              << std::endl;

  if (m_options.use_high_risk_analysis) {
    int total_possible_collision =
        (m_db.nets.size() * (m_db.nets.size() - 1) / 2) *
        m_options.used_routing_layers * 2;
    int actual_collision_constraints =
        forbidden_zone_constraints_c1 + forbidden_zone_constraints_c2;
    double collision_reduction =
        1.0 - static_cast<double>(actual_collision_constraints) /
                  total_possible_collision;
    m_debug_log << "Collision constraint reduction (high-risk analysis): "
                << (collision_reduction * 100.0) << "%" << std::endl;
  }
}

void ILPSolver::logDetailedModelStatistics() {
  m_debug_log << "\n=== Detailed Model Statistics ===" << std::endl;

  // Problem dimensions.
  m_debug_log << "\n[Problem Scale Analysis]" << std::endl;
  m_debug_log << "Problem dimensions:" << std::endl;
  m_debug_log << "  Nets: " << m_db.nets.size() << std::endl;
  m_debug_log << "  Layers: " << m_options.used_routing_layers << std::endl;
  m_debug_log << "  Module 1 columns: " << m_db.module_dims.module1.num_cols
              << std::endl;
  m_debug_log << "  Module 2 columns: " << m_db.module_dims.module2.num_cols
              << std::endl;
  m_debug_log << "  Module 1 rows: " << m_db.module_dims.module1.num_rows
              << std::endl;
  m_debug_log << "  Module 2 rows: " << m_db.module_dims.module2.num_rows
              << std::endl;

  // Technology parameters.
  m_debug_log << "\n[Technology Parameters]" << std::endl;
  m_debug_log << "Capacity limits:" << std::endl;
  m_debug_log << "  Chiplet 1 vertical capacity: " << m_db.tech_params.cap_v_1
              << "/" << m_db.tech_params.cap_v_1_max
              << " (scale=" << m_db.tech_params.cap_v_1_scale << ")"
              << std::endl;
  m_debug_log << "  Chiplet 2 vertical capacity: " << m_db.tech_params.cap_v_2
              << "/" << m_db.tech_params.cap_v_2_max
              << " (scale=" << m_db.tech_params.cap_v_2_scale << ")"
              << std::endl;
  m_debug_log << "  Chiplet 1 horizontal capacity: " << m_db.tech_params.cap_h_1
              << std::endl;
  m_debug_log << "  Chiplet 2 horizontal capacity: " << m_db.tech_params.cap_h_2
              << std::endl;
  m_debug_log << "  Theoretical min routing layers: "
              << m_db.tech_params.min_routing_layers_required << std::endl;
  m_debug_log << "  Feasible-track min routing layers: "
              << m_feasible_track_min_layers << std::endl;
  m_debug_log << "  Chiplet 1 critical feasible window: ["
              << m_cap_stats_y.critical_window_start << ", "
              << m_cap_stats_y.critical_window_end << "]"
              << " trapped_nets=" << m_cap_stats_y.critical_window_nets
              << ", cap_lb=" << m_cap_stats_y.critical_window_capacity_bound
              << ", layer_lb=" << m_cap_stats_y.critical_window_layer_bound
              << std::endl;
  m_debug_log << "  Chiplet 2 critical feasible window: ["
              << m_cap_stats_z.critical_window_start << ", "
              << m_cap_stats_z.critical_window_end << "]"
              << " trapped_nets=" << m_cap_stats_z.critical_window_nets
              << ", cap_lb=" << m_cap_stats_z.critical_window_capacity_bound
              << ", layer_lb=" << m_cap_stats_z.critical_window_layer_bound
              << std::endl;

  // Objective summary.
  m_debug_log << "\n[Objective Function Analysis]" << std::endl;
  int eff_cap_y = std::max(1, m_db.tech_params.cap_v_1);
  int eff_cap_z = std::max(1, m_db.tech_params.cap_v_2);
  double weight_y = 1.0 / static_cast<double>(eff_cap_y);
  double weight_z = 1.0 / static_cast<double>(eff_cap_z);
  m_debug_log << "Normalized weighted objective:" << std::endl;
  m_debug_log << "  Weight for M_load_Y: " << weight_y << " (1/"
              << eff_cap_y << ")" << std::endl;
  m_debug_log << "  Weight for M_load_Z: " << weight_z << " (1/"
              << eff_cap_z << ")" << std::endl;
  m_debug_log << "  Objective: minimize(" << weight_y << " * M_load_Y + "
              << weight_z << " * M_load_Z)" << std::endl;

  double capacity_balance =
      std::min(eff_cap_y, eff_cap_z) /
      static_cast<double>(std::max(eff_cap_y, eff_cap_z));
  m_debug_log << "  Capacity balance ratio: " << (capacity_balance * 100.0)
              << "%" << std::endl;

  // Heuristic integration statistics.
  m_debug_log << "\n[Heuristic Analysis Integration]" << std::endl;

  if (m_options.use_track_constraints) {
    int total_y_options = 0, total_z_options = 0;
    int max_y_options = 0, min_y_options = INT_MAX;
    int max_z_options = 0, min_z_options = INT_MAX;

    for (const auto &net : m_db.nets) {
      const auto &y_tracks =
          m_heuristics.getHeuristicResults().feasible_tracks_Y.at(net.id);
      const auto &z_tracks =
          m_heuristics.getHeuristicResults().feasible_tracks_Z.at(net.id);

      total_y_options += y_tracks.size();
      total_z_options += z_tracks.size();
      max_y_options = std::max(max_y_options, (int)y_tracks.size());
      min_y_options = std::min(min_y_options, (int)y_tracks.size());
      max_z_options = std::max(max_z_options, (int)z_tracks.size());
      min_z_options = std::min(min_z_options, (int)z_tracks.size());
    }

    m_debug_log << "Track constraints enabled:" << std::endl;
    m_debug_log << "  Y-track options per net: avg="
                << (total_y_options / m_db.nets.size())
                << ", min=" << min_y_options << ", max=" << max_y_options
                << std::endl;
    m_debug_log << "  Z-track options per net: avg="
                << (total_z_options / m_db.nets.size())
                << ", min=" << min_z_options << ", max=" << max_z_options
                << std::endl;

    const int total_y_tracks = m_db.getRoutingTrackCount(1);
    const int total_z_tracks = m_db.getRoutingTrackCount(2);
    double y_reduction =
        1.0 - static_cast<double>(total_y_options) /
                  (m_db.nets.size() * total_y_tracks);
    double z_reduction =
        1.0 - static_cast<double>(total_z_options) /
                  (m_db.nets.size() * total_z_tracks);
    m_debug_log << "  Search space reduction: Y=" << (y_reduction * 100.0)
                << "%, Z=" << (z_reduction * 100.0) << "%" << std::endl;
  } else {
    m_debug_log << "Track constraints disabled - using full search space"
                << std::endl;
  }

  // High-risk pair filtering summary.
  if (m_options.use_high_risk_analysis) {
    int total_high_risk_c1 =
        m_heuristics.getHeuristicResults().high_risk_local_pairs.at(1).size();
    int total_high_risk_c2 =
        m_heuristics.getHeuristicResults().high_risk_local_pairs.at(2).size();
    int total_net_pairs = (m_db.nets.size() * (m_db.nets.size() - 1)) / 2;

    m_debug_log << "High-risk analysis enabled:" << std::endl;
    m_debug_log << "  High-risk pairs Chiplet 1: " << total_high_risk_c1 << "/"
                << total_net_pairs << " ("
                << (total_high_risk_c1 * 100.0 / total_net_pairs) << "%)"
                << std::endl;
    m_debug_log << "  High-risk pairs Chiplet 2: " << total_high_risk_c2 << "/"
                << total_net_pairs << " ("
                << (total_high_risk_c2 * 100.0 / total_net_pairs) << "%)"
                << std::endl;
  } else {
    m_debug_log
        << "High-risk analysis disabled - all pairs treated as high-risk"
        << std::endl;
  }

  // Complexity estimate.
  m_debug_log << "\n[Solving Complexity Estimation]" << std::endl;

  int total_variables = 0;
  int total_constraints = 0;

  // Core variables.
  total_variables +=
      m_db.nets.size() * m_options.used_routing_layers; // a variables
  total_variables += m_db.nets.size() * 2;              // y, z variables
  total_variables += 2;                                 // M_load variables

  // Pair auxiliary variables.
  const PairAuxStats pair_aux_stats = collectPairAuxStats();
  total_variables += pair_aux_stats.created_b_vars +
                     pair_aux_stats.created_R_vars +
                     pair_aux_stats.created_R_prime_vars +
                     pair_aux_stats.created_d_vars;

  // Capacity u variables.
  for (const auto &net : m_db.nets) {
    const auto &y_tracks =
        m_heuristics.getHeuristicResults().feasible_tracks_Y.at(net.id);
    const auto &z_tracks =
        m_heuristics.getHeuristicResults().feasible_tracks_Z.at(net.id);
    total_variables +=
        (y_tracks.size() + z_tracks.size()) * m_options.used_routing_layers;
  }

  // Estimated constraint count.
  total_constraints += m_db.nets.size(); // unique layer
  total_constraints += static_cast<int>(m_b_linearized_layers.size()) * 3;
  total_constraints +=
      (pair_aux_stats.created_R_vars + pair_aux_stats.created_R_prime_vars) * 2;
  total_constraints +=
      pair_aux_stats.topology_variable_pairs * m_options.used_routing_layers *
      2;
  total_constraints +=
      pair_aux_stats.local_static_maybe_pairs * m_options.used_routing_layers *
      4;
  total_constraints +=
      pair_aux_stats.direct_forbid_pairs * m_options.used_routing_layers;

  m_debug_log << "Model complexity indicators:" << std::endl;
  m_debug_log << "  Estimated total variables: " << total_variables
              << std::endl;
  m_debug_log << "  Estimated total constraints: " << total_constraints
              << std::endl;
  m_debug_log << "  Variable-to-constraint ratio: "
              << (static_cast<double>(total_variables) / total_constraints)
              << std::endl;

  // Matrix density estimate.
  double density = static_cast<double>(total_constraints) /
                   (total_variables * total_variables);
  m_debug_log << "  Constraint matrix density estimate: " << (density * 100.0)
              << "%" << std::endl;

  // Problem size classification.
  m_debug_log << "\n[Problem Classification]" << std::endl;
  if (total_variables > 10000) {
    m_debug_log << "Problem size: LARGE (>10K variables)" << std::endl;
  } else if (total_variables > 1000) {
    m_debug_log << "Problem size: MEDIUM (1K-10K variables)" << std::endl;
  } else {
    m_debug_log << "Problem size: SMALL (<1K variables)" << std::endl;
  }

  if (density > 0.01) {
    m_debug_log << "Matrix type: DENSE (>1% density)" << std::endl;
  } else {
    m_debug_log << "Matrix type: SPARSE (<1% density)" << std::endl;
  }

  // Expected solver profile.
  m_debug_log << "\n[Performance Expectations]" << std::endl;
  if (m_options.use_track_constraints && m_options.use_high_risk_analysis) {
    m_debug_log << "Optimization level: HIGH (track + risk constraints enabled)"
                << std::endl;
  } else if (m_options.use_track_constraints ||
             m_options.use_high_risk_analysis) {
    m_debug_log << "Optimization level: MEDIUM (partial constraints enabled)"
                << std::endl;
  } else {
    m_debug_log << "Optimization level: BASIC (minimal constraints)"
                << std::endl;
  }

  m_debug_log << "Expected characteristics:" << std::endl;
  m_debug_log << "  - Integer variables ratio: "
              << (static_cast<double>(m_db.nets.size() * 2 + 2) /
                  total_variables * 100.0)
              << "%" << std::endl;
  m_debug_log << "  - Binary variables ratio: "
              << (static_cast<double>(total_variables - m_db.nets.size() * 2 -
                                      2) /
                  total_variables * 100.0)
              << "%" << std::endl;
}

void ILPSolver::writeModelStatsJson(double optimizer_elapsed_sec, int status,
                                    bool accepted_solution) const {
  if (!shouldDumpModelStats(m_options.debug_mode) ||
      m_options.log_file_prefix.empty()) {
    return;
  }

  const PairAuxStats pair_aux_stats = collectPairAuxStats();
  const int a_vars =
      static_cast<int>(m_db.nets.size()) * m_options.used_routing_layers;
  const int track_vars = static_cast<int>(m_y_vars.size() + m_z_vars.size());
  const int load_vars = 2;
  const int binary_vars =
      a_vars + pair_aux_stats.created_b_vars + pair_aux_stats.created_R_vars +
      pair_aux_stats.created_R_prime_vars + pair_aux_stats.created_d_vars +
      static_cast<int>(m_u_vars_Y.size() + m_u_vars_Z.size());
  const int general_integer_vars = track_vars + load_vars;
  const int integer_vars = binary_vars + general_integer_vars;

  double objective = 0.0;
  const bool has_objective =
      accepted_solution &&
      safeGetDoubleAttr(m_model, MDO_DoubleAttr_ObjVal, objective);
  double solver_time = 0.0;
  const bool has_solver_time =
      safeGetDoubleAttr(m_model, MDO_DoubleAttr_SolverTime, solver_time);
  double gap_rel = 0.0;
  const bool has_gap_rel =
      safeGetDoubleAttr(m_model, MDO_DoubleAttr_MipGapRel, gap_rel);

  std::ofstream out(m_options.log_file_prefix + "global_ilp_model_stats.json");
  if (!out.is_open()) {
    return;
  }
  out << "{\n";
  out << "  \"schema_version\": 1,\n";
  out << "  \"producer\": \"chiplet_gr\",\n";
  out << "  \"source_policy\": \"native_solver_stats\",\n";
  out << "  \"stage\": \"global_ilp\",\n";
  out << "  \"routing_layers\": " << m_options.used_routing_layers << ",\n";
  out << "  \"iteration\": " << m_iteration << ",\n";
  out << "  \"status\": " << status << ",\n";
  out << "  \"accepted_solution\": " << (accepted_solution ? "true" : "false")
      << ",\n";
  out << "  \"variables\": "
      << safeGetIntAttr(m_model, MDO_IntAttr_NumVars) << ",\n";
  out << "  \"constraints\": "
      << safeGetIntAttr(m_model, MDO_IntAttr_NumConstrs) << ",\n";
  out << "  \"nonzeros\": " << safeGetIntAttr(m_model, MDO_IntAttr_NumNZs)
      << ",\n";
  out << "  \"integer_vars\": " << integer_vars << ",\n";
  out << "  \"binary_vars\": " << binary_vars << ",\n";
  out << "  \"general_integer_vars\": " << general_integer_vars << ",\n";
  out << "  \"x_layer_binary_vars\": " << a_vars << ",\n";
  out << "  \"track_integer_vars\": " << track_vars << ",\n";
  out << "  \"u_capacity_binary_vars\": "
      << static_cast<int>(m_u_vars_Y.size() + m_u_vars_Z.size()) << ",\n";
  out << "  \"b_vars\": " << pair_aux_stats.created_b_vars << ",\n";
  out << "  \"R_vars\": " << pair_aux_stats.created_R_vars << ",\n";
  out << "  \"R_prime_vars\": " << pair_aux_stats.created_R_prime_vars
      << ",\n";
  out << "  \"d_vars\": " << pair_aux_stats.created_d_vars << ",\n";
  writeJsonDouble(out, "solver_time_sec", optimizer_elapsed_sec, true);
  writeJsonDouble(out, "mindopt_solver_time_sec", solver_time,
                  has_solver_time);
  writeJsonDouble(out, "relative_gap", gap_rel, has_gap_rel);
  writeJsonDouble(out, "objective", objective, has_objective);
  out << "  \"pair_aux\": {\n";
  out << "    \"total_pairs\": " << pair_aux_stats.total_pairs << ",\n";
  out << "    \"topology_variable_pairs\": "
      << pair_aux_stats.topology_variable_pairs << ",\n";
  out << "    \"local_static_maybe_pairs\": "
      << pair_aux_stats.local_static_maybe_pairs << ",\n";
  out << "    \"direct_forbid_pairs\": "
      << pair_aux_stats.direct_forbid_pairs << ",\n";
  out << "    \"skipped_pairs\": " << pair_aux_stats.skipped_pairs << ",\n";
  out << "    \"removed_estimated_all_pair_aux_vars\": "
      << pair_aux_stats.removed_estimated_all_pair_aux_vars << "\n";
  out << "  }\n";
  out << "}\n";
}

void ILPSolver::logSolutionAnalysis() {
  if (!m_solution_analysis_log.is_open()) {
    return;
  }

  m_solution_analysis_log << "\n=== ILP Solution Analysis: Layer "
                          << m_options.used_routing_layers << " Iter "
                          << m_iteration << " ===" << std::endl;
  // 0. Variable bounds check.
  ConstraintChecker checker(m_db, *this, m_heuristics, m_options);
  std::set<int> invalid_nets;
  bool bounds_valid = checker.checkVariableBounds(invalid_nets);

  if (!bounds_valid) {
    m_solution_analysis_log << "[FAIL] Variable bounds check: FAILED"
                            << std::endl;
    m_solution_analysis_log << "  Invalid nets: ";
    for (int net_id : invalid_nets) {
      m_solution_analysis_log << net_id << " ";
    }
    m_solution_analysis_log << std::endl;
  } else {
    m_solution_analysis_log << "[PASS] Variable bounds check: PASSED"
                            << std::endl;
  }

  // 1. Collect per-layer net counts.
  std::map<int, int> layer_net_count;
  for (const auto &assignment : solution.assignments) {
    layer_net_count[assignment.layer]++;
  }

  // 2. Objective value and peak load analysis.
  double load_y = m_m_load_y_var.get(MDO_DoubleAttr_X);
  double load_z = m_m_load_z_var.get(MDO_DoubleAttr_X);
  const double eff_cap_y = std::max(1, m_db.tech_params.cap_v_1);
  const double eff_cap_z = std::max(1, m_db.tech_params.cap_v_2);

  m_solution_analysis_log << "\n--- Objective Function Analysis ---"
                          << std::endl;
  m_solution_analysis_log << "Final objective value: " << solution.total_cost
                          << std::endl;
  m_solution_analysis_log << "Chiplet 1 (Y-tracks) max load: " << load_y
                          << " / " << m_db.tech_params.cap_v_1 << "/"
                          << m_db.tech_params.cap_v_1_max << " ("
                          << (load_y / eff_cap_y * 100.0) << "%)"
                          << std::endl;
  m_solution_analysis_log << "Chiplet 2 (Z-tracks) max load: " << load_z
                          << " / " << m_db.tech_params.cap_v_2 << "/"
                          << m_db.tech_params.cap_v_2_max << " ("
                          << (load_z / eff_cap_z * 100.0) << "%)"
                          << std::endl;

  // 3. Detailed per-track load distribution.
  m_solution_analysis_log << "\n--- Track Load Analysis ---" << std::endl;

  // Chiplet 1 (Y-tracks).
  m_solution_analysis_log << "\n** Chiplet 1 (Y-tracks) Load Distribution **"
                          << std::endl;
  for (int l = 0; l < m_options.used_routing_layers; ++l) {
    std::map<int, int> track_loads_y;

    for (const auto &assignment : solution.assignments) {
      if (assignment.layer == l) {
        track_loads_y[assignment.y_track]++;
      }
    }

    if (!track_loads_y.empty()) {
      m_solution_analysis_log << "  Layer " << l << " Y-track loads: ";
      for (const auto &tl : track_loads_y) {
        m_solution_analysis_log << "T" << tl.first << ":" << tl.second << "/"
                                << m_db.tech_params.cap_v_1 << "/"
                                << m_db.tech_params.cap_v_1_max;
        if (tl.second > m_db.tech_params.cap_v_1) {
          m_solution_analysis_log << " [OVER]";
        }
        m_solution_analysis_log << " ";
      }
      m_solution_analysis_log << std::endl;
    }
  }

  // Chiplet 2 (Z-tracks).
  m_solution_analysis_log << "\n** Chiplet 2 (Z-tracks) Load Distribution **"
                          << std::endl;
  for (int l = 0; l < m_options.used_routing_layers; ++l) {
    std::map<int, int> track_loads_z;

    for (const auto &assignment : solution.assignments) {
      if (assignment.layer == l) {
        track_loads_z[assignment.z_track]++;
      }
    }

    if (!track_loads_z.empty()) {
      m_solution_analysis_log << "  Layer " << l << " Z-track loads: ";
      for (const auto &tl : track_loads_z) {
        m_solution_analysis_log << "T" << tl.first << ":" << tl.second << "/"
                                << m_db.tech_params.cap_v_2 << "/"
                                << m_db.tech_params.cap_v_2_max;
        if (tl.second > m_db.tech_params.cap_v_2) {
          m_solution_analysis_log << " [OVER]";
        }
        m_solution_analysis_log << " ";
      }
      m_solution_analysis_log << std::endl;
    }
  }

  // 4. Per-track net orders.
  m_solution_analysis_log << "\n--- Track Net Orders ---" << std::endl;

  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    m_solution_analysis_log << "\n** Chiplet " << chiplet_idx
                            << " Net Orders **" << std::endl;
    const int max_track = m_db.getRoutingTrackCount(chiplet_idx) - 1;
    for (int layer = 0; layer < m_options.used_routing_layers; ++layer) {
      auto layer_it = solution.track_net_orders.find(chiplet_idx);
      if (layer_it == solution.track_net_orders.end())
        continue;

      auto track_it = layer_it->second.find(layer);
      if (track_it == layer_it->second.end())
        continue;

      m_solution_analysis_log << "  Layer " << layer << ": ";
      bool first_track = true;

      for (int t = 0; t <= max_track; ++t) {
        if (!first_track)
          m_solution_analysis_log << " || ";
        first_track = false;

        if (track_it->second.find(t) != track_it->second.end()) {
          const auto &net_order = track_it->second.at(t);
          for (size_t i = 0; i < net_order.size(); ++i) {
            if (i > 0)
              m_solution_analysis_log << " ";
            m_solution_analysis_log << net_order[i];
          }
        } else {
          // empty track
          m_solution_analysis_log << "-";
        }
      }
      m_solution_analysis_log << std::endl;
    }
  }

  // 5. Horizontal capacity validation.
  m_solution_analysis_log << "\n--- Horizontal Capacity Validation ---"
                          << std::endl;

  std::vector<ConstraintViolation> h_violations;
  bool h_violation_found = checker.checkHorizontalCapacityViolations(
      invalid_nets, h_violations, false);

  if (h_violation_found) {
    for (const auto &violation : h_violations) {
      int cap_h = (violation.chiplet_idx == 1) ? m_db.tech_params.cap_h_1
                                               : m_db.tech_params.cap_h_2;
      m_solution_analysis_log
          << "  [WARNING] Chiplet " << violation.chiplet_idx << " Layer "
          << violation.layer << " Grid(" << violation.grid_row << ","
          << violation.grid_col << "): " << violation.involved_nets.size()
          << "/" << cap_h << " [OVER by " << violation.excess_count << "]"
          << std::endl;
    }
  } else {
    m_solution_analysis_log << "[PASS] Horizontal capacity check: PASSED"
                            << std::endl;
  }

  // 6. Local collision validation.
  m_solution_analysis_log << "\n--- Local Collision Validation ---"
                          << std::endl;

  std::vector<ConstraintViolation> collision_violations;
  bool collision_violation_found = checker.checkLocalCollisionViolations(
      invalid_nets, collision_violations, false);

  if (collision_violation_found) {
    for (const auto &violation : collision_violations) {
      m_solution_analysis_log << "  [WARNING] Local collision on layer "
                              << violation.layer << " between nets "
                              << violation.involved_nets[0] << " and "
                              << violation.involved_nets[1] << std::endl;
    }
  } else {
    m_solution_analysis_log << "[PASS] Local collision check: PASSED"
                            << std::endl;
  }

  // 7. Layer distribution statistics.
  m_solution_analysis_log << "\n--- Layer Distribution Statistics ---"
                          << std::endl;
  m_solution_analysis_log << "Total routed nets: "
                          << solution.assignments.size() << std::endl;
  m_solution_analysis_log << "Total unrouted nets: "
                          << solution.unrouted_nets.size() << std::endl;

  for (int l = 0; l < m_options.used_routing_layers; ++l) {
    m_solution_analysis_log << "  Layer " << l << ": " << layer_net_count[l]
                            << " nets";
    if (layer_net_count[l] > 0) {
      double usage_percent =
          (double)layer_net_count[l] / m_db.nets.size() * 100.0;
      m_solution_analysis_log << " (" << usage_percent << "%)";
    }
    m_solution_analysis_log << std::endl;
  }

  // 8. Solution quality summary.
  m_solution_analysis_log << "\n--- Solution Quality Assessment ---"
                          << std::endl;
  double routing_success_rate =
      (double)solution.assignments.size() / m_db.nets.size() * 100.0;
  m_solution_analysis_log << "Routing success rate: " << routing_success_rate
                          << "%" << std::endl;

  if (routing_success_rate == 100.0) {
    m_solution_analysis_log << "[OK] All nets successfully routed."
                            << std::endl;
  } else {
    m_solution_analysis_log << "[WARN] " << solution.unrouted_nets.size()
                            << " nets remain unrouted." << std::endl;
  }

  // Load balance metric.
  const double normalized_load_y = load_y / eff_cap_y;
  const double normalized_load_z = load_z / eff_cap_z;
  const double max_normalized_load =
      std::max(normalized_load_y, normalized_load_z);
  double load_balance_ratio =
      (max_normalized_load > 0.0)
          ? std::min(normalized_load_y, normalized_load_z) /
                max_normalized_load
          : 1.0;
  m_solution_analysis_log << "Load balance ratio: "
                          << (load_balance_ratio * 100.0) << "%" << std::endl;

  if (load_balance_ratio > 0.8) {
    m_solution_analysis_log << "[OK] Good load balance between chiplets."
                            << std::endl;
  } else {
    m_solution_analysis_log << "[WARN] Load imbalance detected between chiplets."
                            << std::endl;
  }

  m_solution_analysis_log << "=== Solution Analysis Complete ===" << std::endl;
}

bool ILPSolver::isNetRoutedOnLayer(int net_id, int layer) const {
  for (const auto &assignment : solution.assignments) {
    if (assignment.net_id == net_id && assignment.layer == layer) {
      return true;
    }
  }
  return false;
}

int ILPSolver::getNetEscapeTrack(int net_id, int chiplet_idx) const {
  for (const auto &assignment : solution.assignments) {
    if (assignment.net_id == net_id) {
      return (chiplet_idx == 1) ? assignment.y_track : assignment.z_track;
    }
  }
  return -1;
}
