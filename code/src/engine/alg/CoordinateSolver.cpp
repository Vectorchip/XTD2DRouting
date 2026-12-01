#include "CoordinateSolver.h"
#include <algorithm> // For std::find
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <set>     // For std::set
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace {

double terminalTurnAxisLen(const SimpleDatabase &db) {
  return std::max(1.0, 0.5 * static_cast<double>(db.tech_params.min_pitch));
}

double terminalTurnDiagProjMin(const SimpleDatabase &db) {
  return std::max(1.0, static_cast<double>(db.tech_params.min_pitch)) /
         std::sqrt(2.0);
}

double terminalTurnCornerMargin(const SimpleDatabase &db) {
  return terminalTurnAxisLen(db) + terminalTurnDiagProjMin(db);
}

double cornerStartDiagProjMin(const SimpleDatabase &db) {
  return std::max(1.0, 0.5 * static_cast<double>(db.tech_params.min_pitch)) /
         std::sqrt(2.0);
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

bool shouldDumpModelStats(bool debug_mode) {
  if (debug_mode) {
    return true;
  }
  const char *env = std::getenv("D2D_DUMP_MODEL_STATS");
  return env != nullptr && env[0] != '\0' && std::string(env) != "0";
}

void silenceMindoptConsole(MDOModel &model) {
  try {
    model.set(MDO_IntParam_LogToConsole, 0);
    model.set(MDO_IntParam_OutputFlag, 0);
  } catch (const MDOException &) {
  }
}

double sanitizeCrosstalkSpacingExponent(double exponent) {
  if (!std::isfinite(exponent) || exponent <= 1e-9) {
    return 3.0;
  }
  return exponent;
}

double crosstalkSpacingPenalty(double reference_gap, double spacing,
                               double exponent) {
  const double safe_reference = std::max(1e-9, reference_gap);
  const double safe_spacing = std::max(1e-9, spacing);
  return std::pow(safe_reference / safe_spacing,
                  sanitizeCrosstalkSpacingExponent(exponent));
}

void applyPwlEnvironment(CoordinateSolverParams &params) {
  if (const char *value = std::getenv("CHIPLET_GR_COORD_PWL_POINTS")) {
    const std::string_view text(value);
    int count = 0;
    const auto end = text.data() + text.size();
    const auto result = std::from_chars(text.data(), end, count);
    if (result.ec != std::errc{} || result.ptr != end || count < 2 || count > 32) {
      throw std::invalid_argument(
          "CHIPLET_GR_COORD_PWL_POINTS must be an integer in [2, 32]");
    }
    params.pwl_breakpoints = count;
  }
  if (const char *value = std::getenv("CHIPLET_GR_COORD_PWL_PLACEMENT")) {
    const std::string_view placement(value);
    if (placement != "curvature" && placement != "geometric") {
      throw std::invalid_argument(
          "CHIPLET_GR_COORD_PWL_PLACEMENT must be curvature or geometric");
    }
    params.pwl_log_spacing = placement == "geometric";
  }
  if (const char *value = std::getenv("CHIPLET_GR_COORD_XT_SATURATION_PITCHES")) {
    char *end = nullptr;
    const double pitches = std::strtod(value, &end);
    if (end == value || *end != '\0' || !std::isfinite(pitches) ||
        pitches < 3.0 || pitches > 64.0) {
      throw std::invalid_argument(
          "CHIPLET_GR_COORD_XT_SATURATION_PITCHES must be between 3 and 64");
    }
    params.spacing_saturation_factor = pitches;
  }
}

void placePwlBreakpoints(double min_p, double max_p, int num_breakpoints,
                         double exponent, bool log_spacing,
                         std::vector<double> &breakpoints) {
  breakpoints.clear();
  num_breakpoints = std::max(2, num_breakpoints);

  min_p = std::max(1e-6, min_p);
  max_p = std::max(max_p, min_p + 1.0);

  const double alpha = sanitizeCrosstalkSpacingExponent(exponent);
  const double mass_lo = std::pow(min_p, -0.5 * alpha);
  const double mass_hi = std::pow(max_p, -0.5 * alpha);
  const double mass_span = mass_lo - mass_hi;
  const double log_ratio = std::log(max_p / min_p);

  // Linear interpolation error scales with |f''(g)| * h^2.  For
  // f(g)=(ref/g)^alpha, equalizing integral sqrt(|f''|) concentrates knots near
  // min_p. Geometric placement instead gives each chord the same maximum
  // relative interpolation error for this power law.
  breakpoints.reserve(num_breakpoints);
  for (int i = 0; i < num_breakpoints; ++i) {
    const double t =
        static_cast<double>(i) / static_cast<double>(num_breakpoints - 1);
    const double mass = mass_lo - t * mass_span;
    const double point = log_spacing
                             ? min_p * std::exp(t * log_ratio)
                             : std::pow(std::max(1e-300, mass), -2.0 / alpha);
    breakpoints.push_back(point);
  }

  breakpoints.front() = min_p;
  breakpoints.back() = max_p;
  for (size_t i = 1; i + 1 < breakpoints.size(); ++i) {
    breakpoints[i] =
        std::min(max_p, std::max(breakpoints[i], breakpoints[i - 1] + 1e-6));
  }
}

} // namespace

CoordinateSolver::CoordinateSolver(SimpleDatabase &db, SegmentGenerator &sg,
                                   const SolverOptions &options,
                                   CoordinateSolverParams &params)
    : m_db(db), m_sg(sg), m_options(options), m_params(params), m_env(),
      m_model(std::make_unique<MDOModel>(m_env)) {
  applyPwlEnvironment(m_params);
  if (m_options.debug_mode) {
    m_debug_log.open(m_options.log_file_prefix + "coordinate_solver_info.log");
    if (!m_debug_log.is_open()) {
      std::cerr << "[ERROR] Failed to open coordinate solver debug log file."
                << std::endl;
    }
  }
  std::cout << "[CoordinateSolver] Initialized." << std::endl;
}

void CoordinateSolver::applyThreadLimit(MDOModel &model) const {
  silenceMindoptConsole(model);
  if (m_options.milp_threads > 0) {
    model.set(MDO_IntParam_NumThreads, std::max(1, m_options.milp_threads));
  }
}

void CoordinateSolver::resetModel() {
  m_model = std::make_unique<MDOModel>(m_env);
  applyThreadLimit(*m_model);
}

void CoordinateSolver::clearModelState() {
  m_x_vars.clear();
  m_jog_terms.clear();
  m_jog_term_binary_vars.clear();
  m_jog_term_lookup.clear();
  m_layer_worst_xt_vars.clear();
  m_crosstalk_witnesses.clear();
  m_witness_y_vars.clear();
  m_witness_coeffs.clear();
  m_net_to_witness_ids.clear();
  m_pair_witness_summaries.clear();
  m_exact_pair_chiplets.clear();
  m_dropped_pair_diagnostics.clear();
  m_witness_avg_coeff = 1.0;
  m_raw_crosstalk_witness_count = 0;
  m_pwl_breakpoints_p.clear();
  m_pwl_breakpoints_f.clear();
}

bool CoordinateSolver::scopeIncludes(int chiplet_idx, int layer) const {
  if (m_scope.chiplet_idx > 0 && chiplet_idx != m_scope.chiplet_idx) {
    return false;
  }
  if (m_scope.layer >= 0 && layer != m_scope.layer) {
    return false;
  }
  return true;
}

bool CoordinateSolver::scopeIncludesEdge(const GridEdge *edge) const {
  return edge && scopeIncludes(edge->chiplet_idx, edge->layer);
}

CoordinateSolver::JogValueStore CoordinateSolver::captureCurrentJogValues()
    const {
  JogValueStore values;
  for (const auto &term : m_jog_terms) {
    if (term.kind == JogTermKind::FIXED_TURN_CONSTANT) {
      continue;
    }
    auto var_it = m_jog_term_binary_vars.find(term.term_id);
    if (var_it == m_jog_term_binary_vars.end()) {
      continue;
    }
    const JogTermKey key = {term.net_id, term.chiplet_idx, term.layer,
                            term.grid_coord.row, term.grid_coord.col,
                            term.kind};
    values[key] = var_it->second.get(MDO_DoubleAttr_X);
  }
  return values;
}

void CoordinateSolver::seedPartialStage2Start(
    const XValueStore &stage1_x_values,
    const JogValueStore &stage1_jog_values) {
  int seeded_x = 0;
  int seeded_jog = 0;
  for (auto &chiplet_pair : m_x_vars) {
    auto chiplet_it = stage1_x_values.find(chiplet_pair.first);
    if (chiplet_it == stage1_x_values.end()) {
      continue;
    }
    for (auto &edge_pair : chiplet_pair.second) {
      auto edge_it = chiplet_it->second.find(edge_pair.first);
      if (edge_it == chiplet_it->second.end()) {
        continue;
      }
      for (auto &net_pair : edge_pair.second) {
        auto net_it = edge_it->second.find(net_pair.first);
        if (net_it == edge_it->second.end()) {
          continue;
        }
        net_pair.second.set(MDO_DoubleAttr_Start, net_it->second);
        ++seeded_x;
      }
    }
  }

  for (const auto &term : m_jog_terms) {
    if (term.kind == JogTermKind::FIXED_TURN_CONSTANT) {
      continue;
    }
    auto var_it = m_jog_term_binary_vars.find(term.term_id);
    if (var_it == m_jog_term_binary_vars.end()) {
      continue;
    }
    const JogTermKey key = {term.net_id, term.chiplet_idx, term.layer,
                            term.grid_coord.row, term.grid_coord.col,
                            term.kind};
    auto value_it = stage1_jog_values.find(key);
    if (value_it == stage1_jog_values.end()) {
      continue;
    }
    const double start_value = value_it->second >= 0.5 ? 1.0 : 0.0;
    var_it->second.set(MDO_DoubleAttr_Start, start_value);
    ++seeded_jog;
  }

  std::cout << "[CoordinateSolver] Stage 2 partial start seeded from "
               "Stage 1: x="
            << seeded_x << ", jog_binaries=" << seeded_jog << std::endl;
}

bool CoordinateSolver::solve() {
  try {
    auto apply_stage_gap = [&](const char *stage_name, double requested_gap) {
      const double gap = std::max(0.0, requested_gap);
      m_model->set(MDO_DoubleParam_MipGapRel, gap);
      m_model->set(MDO_DoubleParam_MipGapAbs, 0.0);
      std::cout << "[CoordinateSolver] " << stage_name
                << " MIP relative gap set to "
                << m_model->get(MDO_DoubleParam_MipGapRel)
                << ", absolute gap set to "
                << m_model->get(MDO_DoubleParam_MipGapAbs) << std::endl;
    };

    std::cout << "[CoordinateSolver] Starting MILP model construction..."
              << std::endl;
    resetModel();
    std::cout << "[CoordinateSolver] Effective params: " << "stage1_gap="
              << m_params.stage1_gap << ", stage2_gap=" << m_params.stage2_gap
              << ", witness_gap_lower_bound=spacing_rows"
              << ", stage2_pwl_gap_substitution=on"
              << ", spacing_saturation=" << getSpacingSaturationDistance()
              << ", crosstalk_spacing_exponent="
              << sanitizeCrosstalkSpacingExponent(
                     m_params.crosstalk_spacing_exponent)
              << std::endl;
    createVariables();
    addSpacingConstraints();
    addJogConstraints();
    addTerminalTurnExistenceConstraints();
    addGridInternalConstraints();

    // --- Stage 1: Minimize unweighted jogs without SI terms ---
    std::cout << "[CoordinateSolver] Starting Stage 1: Minimizing unweighted "
                 "jogs without SI/max-jog objective terms..."
              << std::endl;
    setObjective(1);
    if (m_options.debug_mode) {
      m_model->write(m_options.log_file_prefix + "coordinate_model_stage1.lp");
    }
    apply_stage_gap("Stage 1", m_params.stage1_gap);
    const auto stage1_start = std::chrono::steady_clock::now();
    m_model->optimize();
    const double stage1_elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      stage1_start)
            .count();

    int status = m_model->get(MDO_IntAttr_Status);
    writeModelStatsJson("coordinate_stage1", stage1_elapsed, status);
    if (status != MDO_OPTIMAL && status != MDO_SUB_OPTIMAL) {
      std::cerr
          << "[ERROR] Stage 1 failed. No feasible solution found. Status: "
          << status << std::endl;
      if (status == MDO_INFEASIBLE) {
        m_model->computeIIS();
        m_model->write(m_options.log_file_prefix + "infeasible_model.ilp");
        std::cerr
            << "[ERROR] Infeasible model IIS written to infeasible_model.ilp"
            << std::endl;
      }
      return false;
    }

    const XValueStore stage1_x_values = captureCurrentXValues();
    const JogValueStore stage1_jog_values = captureCurrentJogValues();
    const double stage1_unweighted_jog = calculateUnweightedJogValue();
    const double stage1_jog = calculateRawJogValue();
    const double stage1_max_jog = calculateMaxJogValue();
    std::string stage1_mst_path;
    const bool has_stage1_warm_start =
        tryWriteStage1WarmStart(stage1_mst_path);

    createCrosstalkVariables();
    addCrosstalkConstraints();

    m_stage2_objective_state = {};
    m_stage2_objective_state.jog_stage1 = stage1_jog;
    calculateCrosstalkBaselinesAtX(
        stage1_x_values, m_stage2_objective_state.xt_sum_stage1,
        m_stage2_objective_state.worst_xt_stage1);

    bool has_jog_active_owner = false;
    (void)buildRawJogExpr(&has_jog_active_owner);
    m_stage2_objective_state.has_jog_active_owner = has_jog_active_owner;
    bool has_xt_sum_owner = false;
    (void)buildRawXtSumExpr(&has_xt_sum_owner);
    m_stage2_objective_state.has_xt_sum_owner = has_xt_sum_owner;
    bool has_worst_xt_owner = false;
    for (const auto &net : m_db.nets) {
      if (m_db.isNetXTCritical(net.id) && netHasPositiveWitnessOwner(net.id)) {
        has_worst_xt_owner = true;
        break;
      }
    }
    m_stage2_objective_state.has_worst_xt_owner = has_worst_xt_owner;
    if (m_stage2_objective_state.has_xt_sum_owner &&
        m_stage2_objective_state.xt_sum_stage1 <= 1e-9) {
      throw std::runtime_error(
          "Stage-1 XT_sum_raw baseline is non-positive despite exact witness "
          "owners.");
    }
    if (m_stage2_objective_state.has_worst_xt_owner &&
        m_stage2_objective_state.worst_xt_stage1 <= 1e-9) {
      throw std::runtime_error(
          "Stage-1 worst_xt baseline is non-positive despite exact witness "
          "owners.");
    }

    std::cout << "[CoordinateSolver] Stage 1 complete. "
              << "unweighted_jog_stage1=" << stage1_unweighted_jog
              << ", J_stage1(weighted Stage2 baseline)="
              << m_stage2_objective_state.jog_stage1
              << ", XT_sum_stage1=" << m_stage2_objective_state.xt_sum_stage1
              << ", worst_xt_stage1="
              << m_stage2_objective_state.worst_xt_stage1
              << ", max_jog_stage1=" << stage1_max_jog
              << " (diagnostic only)" << std::endl;

    // --- Stage 2: Minimize Weighted Objective ---
    std::set<int> active_witness_layers;
    for (const auto &witness : m_crosstalk_witnesses) {
      active_witness_layers.insert(getWitnessLayer(witness));
    }
    std::cout << "[CoordinateSolver] Stage 2 objective decomposition: "
              << "witness_owners=" << m_crosstalk_witnesses.size()
              << ", active_witness_layers=" << active_witness_layers.size()
              << ", worst_xt_scope=layer_local_sum"
              << ", solve_mode=single_model_solver_components" << std::endl;

    std::cout << "[CoordinateSolver] Starting Stage 2: Minimizing weighted "
                 "objective with layer-local worst XT..."
              << std::endl;
    if (has_stage1_warm_start) {
      (void)tryLoadStage1WarmStart(stage1_mst_path);
    } else {
      seedPartialStage2Start(stage1_x_values, stage1_jog_values);
    }
    double uniform_elapsed = 0.0;
    if (m_options.coord_uniform_spacing) {
      apply_stage_gap("Uniform spacing", m_params.stage2_gap);
      const auto uniform_start = std::chrono::steady_clock::now();
      if (!fitUniformSpacingTargets()) {
        return false;
      }
      uniform_elapsed =
          std::chrono::duration<double>(
              std::chrono::steady_clock::now() - uniform_start).count();
    }
    setObjective(2);

    if (m_options.debug_mode) {
      m_model->write(m_options.log_file_prefix + "coordinate_model_stage2.lp");
    }

    apply_stage_gap("Stage 2", m_params.stage2_gap);
    const auto stage2_start = std::chrono::steady_clock::now();
    m_model->optimize();
    const double stage2_elapsed =
        uniform_elapsed +
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      stage2_start)
            .count();

    status = m_model->get(MDO_IntAttr_Status);
    writeModelStatsJson("coordinate_stage2", stage2_elapsed, status);
    if (status != MDO_OPTIMAL && status != MDO_SUB_OPTIMAL) {
      std::cerr << "[ERROR] Stage 2 failed. No feasible solution found. Status: "
                << status << std::endl;
      return false;
    }

    std::cout << "[CoordinateSolver] Stage 2 complete. Final Objective: "
              << m_model->get(MDO_DoubleAttr_ObjVal) << std::endl;

    m_target_x_values.clear();
    for (const auto &chiplet_pair : m_x_vars) {
      for (const auto &edge_pair : chiplet_pair.second) {
        for (const auto &net_pair : edge_pair.second) {
          m_target_x_values[chiplet_pair.first][edge_pair.first][net_pair.first] =
              net_pair.second.get(MDO_DoubleAttr_X);
        }
      }
    }

    if (!projectDetailedRealization()) {
      std::cerr << "[ERROR] Failed to project coordinate solution to detailed "
                   "realization constraints."
                << std::endl;
      return false;
    }

    if (!extractSolution()) {
      std::cerr << "[ERROR] Failed to extract solution." << std::endl;
      return false;
    }

    if (m_options.debug_mode) {
      logSolutionAnalysis();
    }

  } catch (const MDOException &e) {
    std::cerr << "[ERROR] MindOpt exception in CoordinateSolver: "
              << e.getMessage() << std::endl;
    return false;
  } catch (const std::exception &e) {
    std::cerr << "[ERROR] CoordinateSolver modeling exception: " << e.what()
              << std::endl;
    return false;
  }
  return true;
}

void CoordinateSolver::writeModelStatsJson(const std::string &stage,
                                           double solver_elapsed_sec,
                                           int status) const {
  if (!shouldDumpModelStats(m_options.debug_mode) ||
      m_options.log_file_prefix.empty() || !m_model) {
    return;
  }

  int x_vars = 0;
  for (const auto &chiplet_pair : m_x_vars) {
    for (const auto &edge_pair : chiplet_pair.second) {
      x_vars += static_cast<int>(edge_pair.second.size());
    }
  }
  const int jog_binary_vars = static_cast<int>(m_jog_term_binary_vars.size());
  const int witness_y_vars = static_cast<int>(m_witness_y_vars.size());
  const int worst_xt_vars = static_cast<int>(m_layer_worst_xt_vars.size());
  const int pwl_rows =
      witness_y_vars * std::max(0, static_cast<int>(m_pwl_breakpoints_p.size()) - 1);

  double objective = 0.0;
  const bool has_objective =
      (status == MDO_OPTIMAL || status == MDO_SUB_OPTIMAL) &&
      safeGetDoubleAttr(*m_model, MDO_DoubleAttr_ObjVal, objective);
  double solver_time = 0.0;
  const bool has_solver_time =
      safeGetDoubleAttr(*m_model, MDO_DoubleAttr_SolverTime, solver_time);
  double gap_rel = 0.0;
  const bool has_gap_rel =
      safeGetDoubleAttr(*m_model, MDO_DoubleAttr_MipGapRel, gap_rel);

  std::ofstream out(m_options.log_file_prefix + stage + "_model_stats.json");
  if (!out.is_open()) {
    return;
  }
  out << "{\n";
  out << "  \"schema_version\": 1,\n";
  out << "  \"producer\": \"chiplet_gr\",\n";
  out << "  \"source_policy\": \"native_solver_stats\",\n";
  out << "  \"stage\": \"" << stage << "\",\n";
  out << "  \"status\": " << status << ",\n";
  out << "  \"scope\": {\"chiplet_idx\": " << m_scope.chiplet_idx
      << ", \"layer\": " << m_scope.layer << "},\n";
  out << "  \"variables\": "
      << safeGetIntAttr(*m_model, MDO_IntAttr_NumVars) << ",\n";
  out << "  \"constraints\": "
      << safeGetIntAttr(*m_model, MDO_IntAttr_NumConstrs) << ",\n";
  out << "  \"nonzeros\": " << safeGetIntAttr(*m_model, MDO_IntAttr_NumNZs)
      << ",\n";
  out << "  \"integer_vars\": " << jog_binary_vars << ",\n";
  out << "  \"binary_vars\": " << jog_binary_vars << ",\n";
  out << "  \"x_vars\": " << x_vars << ",\n";
  out << "  \"jog_binary_vars\": " << jog_binary_vars << ",\n";
  out << "  \"witness_y_vars\": " << witness_y_vars << ",\n";
  out << "  \"layer_worst_xt_vars\": " << worst_xt_vars << ",\n";
  out << "  \"witnesses\": " << static_cast<int>(m_crosstalk_witnesses.size())
      << ",\n";
  out << "  \"pwl_rows\": " << pwl_rows << ",\n";
  out << "  \"pwl_binary_vars\": 0,\n";
  writeJsonDouble(out, "solver_time_sec", solver_elapsed_sec, true);
  writeJsonDouble(out, "mindopt_solver_time_sec", solver_time,
                  has_solver_time);
  writeJsonDouble(out, "relative_gap", gap_rel, has_gap_rel);
  writeJsonDouble(out, "objective", objective, has_objective, false);
  out << "}\n";
}

void CoordinateSolver::createVariables() {
  std::cout << "  - Creating base coordinate/jog variables..." << std::endl;
  const auto &routed_nets = m_sg.getRoutedNetsWithLayers();
  int tightened_lower_bounds = 0;
  int tightened_upper_bounds = 0;

  // Create x(n, e) variables
  for (const auto &net_layer_pair : routed_nets) {
    int net_id = net_layer_pair.first;
    int layer = net_layer_pair.second;

    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      if (!scopeIncludes(chiplet_idx, layer)) {
        continue;
      }
      const auto &edge_path =
          m_sg.determineNetEdgePath(net_id, chiplet_idx, layer);
      for (auto edge_coord : edge_path) {
        auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
        GridEdge *edge = edge_system.getEdge(edge_coord);
        if (edge && m_x_vars[chiplet_idx][edge_coord].find(net_id) ==
                        m_x_vars[chiplet_idx][edge_coord].end()) {
          double lb = 0.0;
          double ub = edge->length;
          const auto *ordered_nets = m_sg.getOrderedNetsOnEdge(edge);
          if (ordered_nets && !ordered_nets->net_ids.empty()) {
            auto pos_it = std::find(ordered_nets->net_ids.begin(),
                                    ordered_nets->net_ids.end(), net_id);
            if (pos_it != ordered_nets->net_ids.end()) {
              const int pos = static_cast<int>(
                  std::distance(ordered_nets->net_ids.begin(), pos_it));
              const int count = static_cast<int>(ordered_nets->net_ids.size());
              const double pitch =
                  static_cast<double>(m_db.tech_params.min_pitch);
              const double implied_lb = static_cast<double>(pos) * pitch;
              const double implied_ub =
                  edge->length - static_cast<double>(count - 1 - pos) * pitch;
              if (implied_lb <= implied_ub + 1e-6) {
                if (implied_lb > lb + 1e-9) {
                  lb = implied_lb;
                  ++tightened_lower_bounds;
                }
                if (implied_ub < ub - 1e-9) {
                  ub = implied_ub;
                  ++tightened_upper_bounds;
                }
              }
            }
          }
          std::string name =
              "x_" + std::to_string(net_id) + "_c" +
              std::to_string(chiplet_idx) + "_e_" +
              std::to_string(edge_coord.row) + "_" +
              std::to_string(edge_coord.col) +
              (edge_coord.type == GridEdgeType::HORIZONTAL ? "_H" : "_V") +
              "_L" + std::to_string(layer);
          m_x_vars[chiplet_idx][edge_coord][net_id] =
              m_model->addVar(lb, ub, 0.0, MDO_CONTINUOUS, name);
        }
      }
    }
  }

  collectJogTerms();

  int jog_binary_var_count = 0;
  for (const auto &term : m_jog_terms) {
    if (term.kind == JogTermKind::FIXED_TURN_CONSTANT) {
      continue;
    }
    std::ostringstream name;
    if (term.kind == JogTermKind::STRAIGHT_THROUGH_BINARY) {
      name << "jog_turn_" << pathTypeName(term.path_type);
    } else if (term.kind == JogTermKind::CORNER_START_DIAG_ACTIVE) {
      name << "diag_active_" << pathTypeName(term.path_type);
    } else {
      name << "axis1_active_" << pathTypeName(term.path_type);
    }
    name << "_n" << term.net_id << "_c" << term.chiplet_idx << "_g"
         << term.grid_coord.row << "_" << term.grid_coord.col << "_L"
         << term.layer;
    m_jog_term_binary_vars[term.term_id] =
        m_model->addVar(0.0, 1.0, 0.0, MDO_BINARY, name.str());
    ++jog_binary_var_count;
  }

  int total_x_vars = 0;
  for (const auto &chiplet_pair : m_x_vars) {
    for (const auto &edge_pair : chiplet_pair.second) {
      total_x_vars += static_cast<int>(edge_pair.second.size());
    }
  }
  std::cout << "  Created " << total_x_vars
            << " coordinate variables (implied bound tightening: lower="
            << tightened_lower_bounds << ", upper=" << tightened_upper_bounds
            << ")" << std::endl;
  std::cout << "  Collected " << m_jog_terms.size()
            << " family-aware jog terms and created " << jog_binary_var_count
            << " jog indicator variables" << std::endl;
}

void CoordinateSolver::createCrosstalkVariables() {
  std::cout << "  - Creating Stage 2 crosstalk variables..." << std::endl;

  collectExactCrosstalkWitnesses();
  populateDroppedPairDiagnostics();

  std::set<int> witness_layers;
  for (const auto &witness : m_crosstalk_witnesses) {
    witness_layers.insert(getWitnessLayer(witness));
  }

  for (int layer : witness_layers) {
    m_layer_worst_xt_vars[layer] =
        m_model->addVar(0.0, MDO_INFINITY, 0.0, MDO_CONTINUOUS,
                        "worst_xt_L" + std::to_string(layer));
  }

  int continuous_var_count =
      static_cast<int>(m_layer_worst_xt_vars.size());
  for (const auto &witness : m_crosstalk_witnesses) {
    const std::string suffix =
        "_w" + std::to_string(witness.witness_id) + "_p" +
        std::to_string(witness.pair_key.first) + "_" +
        std::to_string(witness.pair_key.second) + "_c" +
        std::to_string(witness.chiplet_idx) + "_" +
        crosstalkWitnessKindName(witness.source_kind);
    const double witness_min_gap = getWitnessMinGap(witness);
    std::vector<double> witness_breakpoints_p;
    std::vector<double> witness_breakpoints_f;
    generateBreakpointsForMinGap(witness_min_gap, m_params.pwl_breakpoints,
                                 witness_breakpoints_p, witness_breakpoints_f);
    const double saturation_y_lb =
        witness_breakpoints_f.empty() ? 0.0 : witness_breakpoints_f.back();

    m_witness_y_vars[witness.witness_id] =
        m_model->addVar(std::max(0.0, saturation_y_lb), MDO_INFINITY, 0.0,
                        MDO_CONTINUOUS, "y" + suffix);
    ++continuous_var_count;
  }

  std::cout << "  Collected " << m_crosstalk_witnesses.size()
            << " exact crosstalk witnesses across "
            << m_exact_pair_chiplets.size() << " pair-chiplet entries"
            << std::endl;
  if (m_raw_crosstalk_witness_count >
      static_cast<int>(m_crosstalk_witnesses.size())) {
    std::cout << "  Equivalent witness owner merge: physical="
              << m_raw_crosstalk_witness_count
              << ", owners=" << m_crosstalk_witnesses.size()
              << ", merged="
              << (m_raw_crosstalk_witness_count -
                  static_cast<int>(m_crosstalk_witnesses.size()))
              << std::endl;
  }
  std::cout << "  Dropped " << m_dropped_pair_diagnostics.size()
            << " pair-chiplet entries from SI due to missing exact witnesses"
            << std::endl;
  std::cout << "  Created " << continuous_var_count
            << " crosstalk continuous variables (layer worst_xt_l + y_w "
               "owners; g_w substituted) and 0"
            << " PWL binary variables" << std::endl;
  std::cout << "  Stage2 worst-XT encoding=layer_local_sum, active_layers="
            << m_layer_worst_xt_vars.size() << std::endl;
}

void CoordinateSolver::processEdgesOfType(
    int chiplet_idx, int layer, GridEdgeType edge_type,
    std::function<void(GridEdge *)> processor) {
  if (!scopeIncludes(chiplet_idx, layer)) {
    return;
  }
  auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);

  if (edge_type == GridEdgeType::HORIZONTAL) {
    for (int row = 0; row < edge_system.num_h_edge_rows; ++row) {
      for (int col = 0; col < edge_system.num_h_edge_cols; ++col) {
        GridEdge *edge = edge_system.getHorizontalEdge(layer, row, col);
        if (edge) {
          processor(edge);
        }
      }
    }
  } else { // VERTICAL
    for (int row = 0; row < edge_system.num_v_edge_rows; ++row) {
      for (int col = 0; col < edge_system.num_v_edge_cols; ++col) {
        GridEdge *edge = edge_system.getVerticalEdge(layer, row, col);
        if (edge) {
          processor(edge);
        }
      }
    }
  }
}

std::string CoordinateSolver::crosstalkWitnessKindName(
    CrosstalkWitnessSourceKind source_kind) const {
  switch (source_kind) {
  case CrosstalkWitnessSourceKind::SAME_EDGE_EXACT:
    return "same";
  case CrosstalkWitnessSourceKind::CROSS_EDGE_EXACT:
    return "cross";
  case CrosstalkWitnessSourceKind::FOREIGN_VIA_EXACT:
    return "foreign_via";
  default:
    return "unknown";
  }
}

std::string CoordinateSolver::jogTermKindName(JogTermKind kind) const {
  switch (kind) {
  case JogTermKind::STRAIGHT_THROUGH_BINARY:
    return "straight_through";
  case JogTermKind::FIXED_TURN_CONSTANT:
    return "fixed_turn";
  case JogTermKind::CORNER_START_DIAG_ACTIVE:
    return "corner_start_diag";
  case JogTermKind::CORNER_START_AXIS1_ACTIVE:
    return "corner_start_axis1";
  default:
    return "unknown";
  }
}

std::string CoordinateSolver::pathTypeName(NetPathTypeInGrid path_type) const {
  switch (path_type) {
  case NetPathTypeInGrid::UL_TO_R:
    return "UL_TO_R";
  case NetPathTypeInGrid::UR_TO_L:
    return "UR_TO_L";
  case NetPathTypeInGrid::UL_TO_D:
    return "UL_TO_D";
  case NetPathTypeInGrid::UR_TO_D:
    return "UR_TO_D";
  case NetPathTypeInGrid::L_TO_R:
    return "L_TO_R";
  case NetPathTypeInGrid::R_TO_L:
    return "R_TO_L";
  case NetPathTypeInGrid::U_TO_D:
    return "U_TO_D";
  case NetPathTypeInGrid::L_TO_D:
    return "L_TO_D";
  case NetPathTypeInGrid::R_TO_D:
    return "R_TO_D";
  default:
    return "OTHERS";
  }
}

MDOLinExpr
CoordinateSolver::buildWitnessGapExpr(const CrosstalkWitnessSpec &witness) const {
  MDOLinExpr expr;
  expr += witness.constant_term;
  for (const auto &term : witness.gap_terms) {
    if (!m_x_vars.count(witness.chiplet_idx) ||
        !m_x_vars.at(witness.chiplet_idx).count(term.edge_coord) ||
        !m_x_vars.at(witness.chiplet_idx).at(term.edge_coord).count(
            term.net_id)) {
      throw std::runtime_error("Missing x-var for crosstalk witness " +
                               witness.debug_label);
    }
    expr += term.coeff *
            m_x_vars.at(witness.chiplet_idx).at(term.edge_coord).at(term.net_id);
  }
  return expr;
}

double CoordinateSolver::calculateCurrentWitnessGapValue(
    const CrosstalkWitnessSpec &witness) const {
  double gap = witness.constant_term;
  for (const auto &term : witness.gap_terms) {
    if (!m_x_vars.count(witness.chiplet_idx) ||
        !m_x_vars.at(witness.chiplet_idx).count(term.edge_coord) ||
        !m_x_vars.at(witness.chiplet_idx).at(term.edge_coord).count(
            term.net_id)) {
      throw std::runtime_error("Missing x-var for crosstalk witness " +
                               witness.debug_label);
    }
    gap += term.coeff *
           m_x_vars.at(witness.chiplet_idx)
               .at(term.edge_coord)
               .at(term.net_id)
               .get(MDO_DoubleAttr_X);
  }
  return gap;
}

double CoordinateSolver::getWitnessSpacingUpper(
    const CrosstalkWitnessSpec &witness) const {
  return std::max(getSpacingSaturationDistance(), getWitnessMinGap(witness));
}

double CoordinateSolver::getWitnessEffectiveGapValue(
    const CrosstalkWitnessSpec &witness) const {
  const double actual_gap = calculateCurrentWitnessGapValue(witness);
  return std::min(std::max(actual_gap, getWitnessMinGap(witness)),
                  getWitnessSpacingUpper(witness));
}

int CoordinateSolver::getWitnessLayer(
    const CrosstalkWitnessSpec &witness) const {
  int layer = -1;
  for (const auto &term : witness.gap_terms) {
    if (layer < 0) {
      layer = term.edge_coord.layer;
    } else if (layer != term.edge_coord.layer) {
      throw std::runtime_error("Crosstalk witness spans multiple layers: " +
                               witness.debug_label);
    }
  }
  if (layer < 0) {
    throw std::runtime_error("Crosstalk witness has no layer owner: " +
                             witness.debug_label);
  }
  return layer;
}

double CoordinateSolver::getCornerStartTrailingAxisLen() const {
  return std::max(1.0, 0.5 * static_cast<double>(m_db.tech_params.min_pitch));
}

bool CoordinateSolver::isJogCriticalNet(int net_id) const {
  return m_db.isNetXTCritical(net_id);
}

double CoordinateSolver::getJogUnitWeight(int net_id) const {
  return isJogCriticalNet(net_id) ? m_params.critical_jog_unit_weight
                                  : m_params.noncritical_jog_unit_weight;
}

void CoordinateSolver::collectJogTerms() {
  m_jog_terms.clear();
  m_jog_term_binary_vars.clear();
  m_jog_term_lookup.clear();

  const auto &routed_nets = m_sg.getRoutedNetsWithLayers();
  std::set<std::tuple<int, int, int, int, int>> seen_grid_terms;
  int next_term_id = 0;

  auto register_term = [&](JogTermSpec term) {
    term.term_id = next_term_id++;
    m_jog_term_lookup[std::make_tuple(term.net_id, term.chiplet_idx, term.layer,
                                      term.grid_coord.row, term.grid_coord.col,
                                      term.kind)] = term.term_id;
    m_jog_terms.push_back(std::move(term));
    return next_term_id - 1;
  };

  for (const auto &net_layer_pair : routed_nets) {
    const int net_id = net_layer_pair.first;
    const int layer = net_layer_pair.second;
    const double unit_weight = getJogUnitWeight(net_id);
    const bool xt_critical = isJogCriticalNet(net_id);

    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      if (!scopeIncludes(chiplet_idx, layer)) {
        continue;
      }
      const auto *grid_path = m_sg.queryNetGridPath(net_id, chiplet_idx, layer);
      if (!grid_path) {
        continue;
      }
      auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);

      for (const auto &grid_coord : *grid_path) {
        const auto key = std::make_tuple(net_id, chiplet_idx, layer,
                                         grid_coord.row, grid_coord.col);
        if (!seen_grid_terms.insert(key).second) {
          continue;
        }

        const NetPathTypeInGrid path_type =
            m_sg.queryNetPathTypeInGrid(net_id, chiplet_idx, grid_coord);
        GridEdge *up =
            edge_system.getHorizontalEdge(layer, grid_coord.row + 1, grid_coord.col);
        GridEdge *down =
            edge_system.getHorizontalEdge(layer, grid_coord.row, grid_coord.col);
        GridEdge *left =
            edge_system.getVerticalEdge(layer, grid_coord.row, grid_coord.col);
        GridEdge *right =
            edge_system.getVerticalEdge(layer, grid_coord.row, grid_coord.col + 1);
        const double width = down ? down->length : (up ? up->length : 0.0);
        const double height = left ? left->length : (right ? right->length : 0.0);
        const double trailing_axis_len = getCornerStartTrailingAxisLen();
        const double corner_owner_big_m =
            std::max(1.0, width + height);

        JogTermSpec term;
        term.net_id = net_id;
        term.chiplet_idx = chiplet_idx;
        term.layer = layer;
        term.grid_coord = grid_coord;
        term.path_type = path_type;
        term.xt_critical = xt_critical;
        term.unit_weight = unit_weight;

        std::ostringstream label;
        label << "jog " << pathTypeName(path_type) << " net=" << net_id << "("
              << m_db.getNetDebugLabel(net_id) << ") c=" << chiplet_idx
              << " g=(" << grid_coord.row << "," << grid_coord.col << ") L"
              << layer;
        term.debug_label = label.str();

        switch (path_type) {
        case NetPathTypeInGrid::U_TO_D:
          if (!up || !down) {
            throw std::runtime_error("Missing U_TO_D boundary edges for " +
                                     term.debug_label);
          }
          term.kind = JogTermKind::STRAIGHT_THROUGH_BINARY;
          term.extra_jogs_if_active = 2.0;
          term.has_edge_coord_a = true;
          term.edge_coord_a = up->coord;
          term.has_edge_coord_b = true;
          term.edge_coord_b = down->coord;
          term.big_m = std::max(up->length, down->length);
          register_term(term);
          break;
        case NetPathTypeInGrid::L_TO_R:
        case NetPathTypeInGrid::R_TO_L:
          if (!left || !right) {
            throw std::runtime_error("Missing L/R boundary edges for " +
                                     term.debug_label);
          }
          term.kind = JogTermKind::STRAIGHT_THROUGH_BINARY;
          term.extra_jogs_if_active = 2.0;
          term.has_edge_coord_a = true;
          term.edge_coord_a = left->coord;
          term.has_edge_coord_b = true;
          term.edge_coord_b = right->coord;
          term.big_m = std::max(left->length, right->length);
          register_term(term);
          break;
        case NetPathTypeInGrid::L_TO_D:
        case NetPathTypeInGrid::R_TO_D:
          term.kind = JogTermKind::FIXED_TURN_CONSTANT;
          term.base_jogs = 2.0;
          register_term(term);
          break;
        case NetPathTypeInGrid::UL_TO_D:
          if (!down) {
            throw std::runtime_error("Missing UL_TO_D down edge for " +
                                     term.debug_label);
          }
          term.kind = JogTermKind::CORNER_START_DIAG_ACTIVE;
          term.extra_jogs_if_active = 1.0;
          term.has_deficiency_edge = true;
          term.deficiency_edge_coord = down->coord;
          term.deficiency_edge_coeff = 1.0;
          term.deficiency_constant = 0.0;
          term.big_m = std::max(1.0, width);
          {
            const int diag_term_id = register_term(term);
            JogTermSpec axis1_term = term;
            axis1_term.kind = JogTermKind::CORNER_START_AXIS1_ACTIVE;
            axis1_term.deficiency_constant = trailing_axis_len - height;
            axis1_term.big_m = corner_owner_big_m;
            axis1_term.companion_term_id = diag_term_id;
            register_term(axis1_term);
          }
          break;
        case NetPathTypeInGrid::UR_TO_D:
          if (!down) {
            throw std::runtime_error("Missing UR_TO_D down edge for " +
                                     term.debug_label);
          }
          term.kind = JogTermKind::CORNER_START_DIAG_ACTIVE;
          term.extra_jogs_if_active = 1.0;
          term.has_deficiency_edge = true;
          term.deficiency_edge_coord = down->coord;
          term.deficiency_edge_coeff = -1.0;
          term.deficiency_constant = width;
          term.big_m = std::max(1.0, width);
          {
            const int diag_term_id = register_term(term);
            JogTermSpec axis1_term = term;
            axis1_term.kind = JogTermKind::CORNER_START_AXIS1_ACTIVE;
            axis1_term.deficiency_constant =
                width + trailing_axis_len - height;
            axis1_term.big_m = corner_owner_big_m;
            axis1_term.companion_term_id = diag_term_id;
            register_term(axis1_term);
          }
          break;
        case NetPathTypeInGrid::UL_TO_R:
          if (!right) {
            throw std::runtime_error("Missing UL_TO_R right edge for " +
                                     term.debug_label);
          }
          term.kind = JogTermKind::CORNER_START_DIAG_ACTIVE;
          term.extra_jogs_if_active = 1.0;
          term.has_deficiency_edge = true;
          term.deficiency_edge_coord = right->coord;
          term.deficiency_edge_coeff = -1.0;
          term.deficiency_constant = height;
          term.big_m = std::max(1.0, height);
          {
            const int diag_term_id = register_term(term);
            JogTermSpec axis1_term = term;
            axis1_term.kind = JogTermKind::CORNER_START_AXIS1_ACTIVE;
            axis1_term.deficiency_constant = height + trailing_axis_len - width;
            axis1_term.big_m = corner_owner_big_m;
            axis1_term.companion_term_id = diag_term_id;
            register_term(axis1_term);
          }
          break;
        case NetPathTypeInGrid::UR_TO_L:
          if (!left) {
            throw std::runtime_error("Missing UR_TO_L left edge for " +
                                     term.debug_label);
          }
          term.kind = JogTermKind::CORNER_START_DIAG_ACTIVE;
          term.extra_jogs_if_active = 1.0;
          term.has_deficiency_edge = true;
          term.deficiency_edge_coord = left->coord;
          term.deficiency_edge_coeff = -1.0;
          term.deficiency_constant = height;
          term.big_m = std::max(1.0, height);
          {
            const int diag_term_id = register_term(term);
            JogTermSpec axis1_term = term;
            axis1_term.kind = JogTermKind::CORNER_START_AXIS1_ACTIVE;
            axis1_term.deficiency_constant = height + trailing_axis_len - width;
            axis1_term.big_m = corner_owner_big_m;
            axis1_term.companion_term_id = diag_term_id;
            register_term(axis1_term);
          }
          break;
        default:
          break;
        }
      }
    }
  }
}

MDOLinExpr CoordinateSolver::buildRawJogExpr(bool *has_active_owner) const {
  if (has_active_owner) {
    *has_active_owner = false;
  }
  MDOLinExpr expr;
  for (const auto &term : m_jog_terms) {
    expr += term.unit_weight * term.base_jogs;
    if (term.kind == JogTermKind::FIXED_TURN_CONSTANT) {
      continue;
    }
    auto it = m_jog_term_binary_vars.find(term.term_id);
    if (it == m_jog_term_binary_vars.end()) {
      throw std::runtime_error("Missing jog owner variable for " +
                               term.debug_label);
    }
    expr += term.unit_weight * term.extra_jogs_if_active * it->second;
    if (has_active_owner) {
      *has_active_owner = true;
    }
  }
  return expr;
}

MDOLinExpr CoordinateSolver::buildUnweightedJogExpr(
    bool *has_active_owner) const {
  if (has_active_owner) {
    *has_active_owner = false;
  }
  MDOLinExpr expr;
  for (const auto &term : m_jog_terms) {
    expr += term.base_jogs;
    if (term.kind == JogTermKind::FIXED_TURN_CONSTANT) {
      continue;
    }
    auto it = m_jog_term_binary_vars.find(term.term_id);
    if (it == m_jog_term_binary_vars.end()) {
      throw std::runtime_error("Missing jog owner variable for " +
                               term.debug_label);
    }
    expr += term.extra_jogs_if_active * it->second;
    if (has_active_owner) {
      *has_active_owner = true;
    }
  }
  return expr;
}

MDOLinExpr CoordinateSolver::buildRawXtSumExpr(bool *has_owner) const {
  if (has_owner) {
    *has_owner = false;
  }
  MDOLinExpr expr;
  for (const auto &y_entry : m_witness_y_vars) {
    auto coeff_it = m_witness_coeffs.find(y_entry.first);
    if (coeff_it == m_witness_coeffs.end() || coeff_it->second <= 1e-9) {
      continue;
    }
    const double normalized_coeff =
        coeff_it->second / std::max(1e-9, m_witness_avg_coeff);
    expr += normalized_coeff * y_entry.second;
    if (has_owner) {
      *has_owner = true;
    }
  }
  return expr;
}

CoordinateSolver::XValueStore CoordinateSolver::captureCurrentXValues() const {
  XValueStore x_values;
  for (const auto &chiplet_pair : m_x_vars) {
    for (const auto &edge_pair : chiplet_pair.second) {
      for (const auto &net_pair : edge_pair.second) {
        x_values[chiplet_pair.first][edge_pair.first][net_pair.first] =
            net_pair.second.get(MDO_DoubleAttr_X);
      }
    }
  }
  return x_values;
}

double CoordinateSolver::getCapturedXValue(
    const XValueStore &x_values, int chiplet_idx,
    const GridEdgeCoord &edge_coord, int net_id) const {
  auto chiplet_it = x_values.find(chiplet_idx);
  if (chiplet_it == x_values.end()) {
    throw std::runtime_error("Missing captured x-value chiplet for witness");
  }
  auto edge_it = chiplet_it->second.find(edge_coord);
  if (edge_it == chiplet_it->second.end()) {
    throw std::runtime_error("Missing captured x-value edge for witness");
  }
  auto net_it = edge_it->second.find(net_id);
  if (net_it == edge_it->second.end()) {
    throw std::runtime_error("Missing captured x-value net for witness");
  }
  return net_it->second;
}

double CoordinateSolver::evaluateWitnessGapValue(
    const CrosstalkWitnessSpec &witness, const XValueStore &x_values) const {
  double gap = witness.constant_term;
  for (const auto &term : witness.gap_terms) {
    gap += term.coeff * getCapturedXValue(x_values, witness.chiplet_idx,
                                          term.edge_coord, term.net_id);
  }
  return gap;
}

double CoordinateSolver::interpolatePwlValue(
    double gap, const std::vector<double> &breakpoints_p,
    const std::vector<double> &breakpoints_f) const {
  if (breakpoints_p.empty() || breakpoints_p.size() != breakpoints_f.size()) {
    throw std::runtime_error("Invalid PWL breakpoint vectors for baseline");
  }
  if (gap <= breakpoints_p.front()) {
    return breakpoints_f.front();
  }
  if (gap >= breakpoints_p.back()) {
    return breakpoints_f.back();
  }

  for (size_t i = 1; i < breakpoints_p.size(); ++i) {
    if (gap <= breakpoints_p[i]) {
      const double lo_p = breakpoints_p[i - 1];
      const double hi_p = breakpoints_p[i];
      const double span = std::max(1e-9, hi_p - lo_p);
      const double t = (gap - lo_p) / span;
      return breakpoints_f[i - 1] +
             t * (breakpoints_f[i] - breakpoints_f[i - 1]);
    }
  }
  return breakpoints_f.back();
}

double CoordinateSolver::calculateWitnessYValueAtX(
    const CrosstalkWitnessSpec &witness, const XValueStore &x_values) const {
  int num_breakpoints = m_params.pwl_breakpoints;
  if (num_breakpoints < 2) {
    num_breakpoints = 2;
  }

  std::vector<double> witness_breakpoints_p;
  std::vector<double> witness_breakpoints_f;
  generateBreakpointsForMinGap(getWitnessMinGap(witness), num_breakpoints,
                               witness_breakpoints_p,
                               witness_breakpoints_f);

  const double actual_gap = evaluateWitnessGapValue(witness, x_values);
  const double effective_gap =
      std::min(std::max(actual_gap, witness_breakpoints_p.front()),
               witness_breakpoints_p.back());
  return interpolatePwlValue(effective_gap, witness_breakpoints_p,
                             witness_breakpoints_f);
}

void CoordinateSolver::calculateCrosstalkBaselinesAtX(
    const XValueStore &x_values, double &xt_sum, double &worst_xt) const {
  xt_sum = 0.0;
  worst_xt = 0.0;
  std::map<std::pair<int, int>, double> net_layer_xt_values;

  for (const auto &witness : m_crosstalk_witnesses) {
    auto coeff_it = m_witness_coeffs.find(witness.witness_id);
    if (coeff_it == m_witness_coeffs.end() || coeff_it->second <= 1e-9) {
      continue;
    }

    const double y_value = calculateWitnessYValueAtX(witness, x_values);
    const double coeff = coeff_it->second;
    xt_sum += (coeff / std::max(1e-9, m_witness_avg_coeff)) * y_value;

    const double net_contribution = coeff * y_value;
    const int layer = getWitnessLayer(witness);
    net_layer_xt_values[{layer, witness.pair_key.first}] += net_contribution;
    net_layer_xt_values[{layer, witness.pair_key.second}] += net_contribution;
  }

  std::map<int, double> layer_worst_xt_values;
  for (const auto &net : m_db.nets) {
    if (!m_db.isNetXTCritical(net.id) || !netHasPositiveWitnessOwner(net.id)) {
      continue;
    }
    for (const auto &entry : net_layer_xt_values) {
      const int layer = entry.first.first;
      const int net_id = entry.first.second;
      if (net_id != net.id) {
        continue;
      }
      layer_worst_xt_values[layer] =
          std::max(layer_worst_xt_values[layer], entry.second);
    }
  }
  for (const auto &entry : layer_worst_xt_values) {
    worst_xt += entry.second;
  }
}

double CoordinateSolver::calculateUnweightedJogValue() const {
  double value = 0.0;
  for (const auto &term : m_jog_terms) {
    double jog_count = term.base_jogs;
    if (term.kind != JogTermKind::FIXED_TURN_CONSTANT) {
      auto it = m_jog_term_binary_vars.find(term.term_id);
      if (it == m_jog_term_binary_vars.end()) {
        throw std::runtime_error("Missing jog owner variable value for " +
                                 term.debug_label);
      }
      jog_count += term.extra_jogs_if_active * it->second.get(MDO_DoubleAttr_X);
    }
    value += jog_count;
  }
  return value;
}

double CoordinateSolver::calculateRawJogValue() const {
  double value = 0.0;
  for (const auto &term : m_jog_terms) {
    double jog_count = term.base_jogs;
    if (term.kind != JogTermKind::FIXED_TURN_CONSTANT) {
      auto it = m_jog_term_binary_vars.find(term.term_id);
      if (it == m_jog_term_binary_vars.end()) {
        throw std::runtime_error("Missing jog owner variable value for " +
                                 term.debug_label);
      }
      jog_count += term.extra_jogs_if_active * it->second.get(MDO_DoubleAttr_X);
    }
    value += term.unit_weight * jog_count;
  }
  return value;
}

double CoordinateSolver::calculateNetJogCountValue(int net_id) const {
  double value = 0.0;
  for (const auto &term : m_jog_terms) {
    if (term.net_id != net_id) {
      continue;
    }
    double jog_count = term.base_jogs;
    if (term.kind != JogTermKind::FIXED_TURN_CONSTANT) {
      auto it = m_jog_term_binary_vars.find(term.term_id);
      if (it == m_jog_term_binary_vars.end()) {
        throw std::runtime_error("Missing jog owner variable value for " +
                                 term.debug_label);
      }
      jog_count += term.extra_jogs_if_active * it->second.get(MDO_DoubleAttr_X);
    }
    value += jog_count;
  }
  return value;
}

double CoordinateSolver::calculateMaxJogValue() const {
  double max_jog = 0.0;
  for (const auto &net : m_db.nets) {
    max_jog = std::max(max_jog, calculateNetJogCountValue(net.id));
  }
  return max_jog;
}

double CoordinateSolver::calculateRawXtSumValue() const {
  double value = 0.0;
  for (const auto &y_entry : m_witness_y_vars) {
    auto coeff_it = m_witness_coeffs.find(y_entry.first);
    if (coeff_it == m_witness_coeffs.end() || coeff_it->second <= 1e-9) {
      continue;
    }
    const double normalized_coeff =
        coeff_it->second / std::max(1e-9, m_witness_avg_coeff);
    value += normalized_coeff * y_entry.second.get(MDO_DoubleAttr_X);
  }
  return value;
}

double CoordinateSolver::calculateLayerWorstXtSumValue(
    std::map<int, double> *layer_values) const {
  if (layer_values) {
    layer_values->clear();
  }
  double value = 0.0;
  for (const auto &entry : m_layer_worst_xt_vars) {
    const double layer_value = entry.second.get(MDO_DoubleAttr_X);
    value += layer_value;
    if (layer_values) {
      (*layer_values)[entry.first] = layer_value;
    }
  }
  return value;
}

bool CoordinateSolver::netHasPositiveWitnessOwner(int net_id) const {
  auto witness_ids_it = m_net_to_witness_ids.find(net_id);
  if (witness_ids_it == m_net_to_witness_ids.end()) {
    return false;
  }
  std::set<int> unique_witness_ids(witness_ids_it->second.begin(),
                                   witness_ids_it->second.end());
  for (int witness_id : unique_witness_ids) {
    auto coeff_it = m_witness_coeffs.find(witness_id);
    if (coeff_it != m_witness_coeffs.end() && coeff_it->second > 1e-9) {
      return true;
    }
  }
  return false;
}

void CoordinateSolver::collectExactCrosstalkWitnesses() {
  m_crosstalk_witnesses.clear();
  m_witness_y_vars.clear();
  m_witness_coeffs.clear();
  m_net_to_witness_ids.clear();
  m_pair_witness_summaries.clear();
  m_exact_pair_chiplets.clear();
  m_raw_crosstalk_witness_count = 0;

  int next_witness_id = 0;
  int same_edge_witness_count = 0;
  int cross_edge_witness_count = 0;
  int foreign_via_witness_count = 0;
  int cross_edge_foreign_via_skip_count = 0;
  std::map<std::string, int> witness_owner_by_key;

  auto has_x_var = [&](int chiplet_idx, const GridEdgeCoord &edge_coord,
                       int net_id) {
    return m_x_vars.count(chiplet_idx) &&
           m_x_vars.at(chiplet_idx).count(edge_coord) &&
           m_x_vars.at(chiplet_idx).at(edge_coord).count(net_id);
  };

  auto witness_owner_key =
      [&](const std::pair<int, int> &pair_key, int chiplet_idx,
          CrosstalkWitnessSourceKind source_kind, double constant_term,
          const std::vector<CrosstalkWitnessTerm> &gap_terms) {
        std::vector<CrosstalkWitnessTerm> canonical_terms = gap_terms;
        std::sort(canonical_terms.begin(), canonical_terms.end(),
                  [](const CrosstalkWitnessTerm &lhs,
                     const CrosstalkWitnessTerm &rhs) {
                    if (lhs.edge_coord < rhs.edge_coord) {
                      return true;
                    }
                    if (rhs.edge_coord < lhs.edge_coord) {
                      return false;
                    }
                    if (lhs.net_id != rhs.net_id) {
                      return lhs.net_id < rhs.net_id;
                    }
                    return lhs.coeff < rhs.coeff;
                  });

        std::ostringstream key;
        key << pair_key.first << '|' << pair_key.second << '|' << chiplet_idx
            << '|' << static_cast<int>(source_kind) << '|'
            << std::setprecision(17) << constant_term;
        for (const auto &term : canonical_terms) {
          key << '|' << term.edge_coord.row << ',' << term.edge_coord.col << ','
              << term.edge_coord.layer << ','
              << static_cast<int>(term.edge_coord.type) << ':' << term.net_id
              << ':' << std::setprecision(17) << term.coeff;
        }
        return key.str();
      };

  auto register_witness =
      [&](const std::pair<int, int> &pair_key, int chiplet_idx,
          CrosstalkWitnessSourceKind source_kind, double parallel_length,
          double constant_term, std::vector<CrosstalkWitnessTerm> gap_terms,
          const std::string &debug_label) {
        if (parallel_length <= 1e-9) {
          return;
        }

        ++m_raw_crosstalk_witness_count;
        const std::string owner_key =
            witness_owner_key(pair_key, chiplet_idx, source_kind, constant_term,
                              gap_terms);
        auto owner_it = witness_owner_by_key.find(owner_key);
        const int witness_id =
            owner_it == witness_owner_by_key.end() ? next_witness_id
                                                   : owner_it->second;

        if (owner_it == witness_owner_by_key.end()) {
          CrosstalkWitnessSpec witness;
          witness.witness_id = next_witness_id++;
          witness.pair_key = pair_key;
          witness.chiplet_idx = chiplet_idx;
          witness.source_kind = source_kind;
          witness.parallel_length = parallel_length;
          witness.constant_term = constant_term;
          witness.physical_witness_count = 1;
          witness.debug_label = debug_label;
          witness.gap_terms = std::move(gap_terms);
          m_crosstalk_witnesses.push_back(std::move(witness));
          witness_owner_by_key[owner_key] = witness_id;
        } else {
          auto &witness = m_crosstalk_witnesses.at(witness_id);
          witness.parallel_length += parallel_length;
          ++witness.physical_witness_count;
        }

        m_exact_pair_chiplets.insert(
            {pair_key.first, pair_key.second, chiplet_idx});
        auto add_net_owner = [&](int net_id) {
          auto &ids = m_net_to_witness_ids[net_id];
          if (std::find(ids.begin(), ids.end(), witness_id) == ids.end()) {
            ids.push_back(witness_id);
          }
        };
        add_net_owner(pair_key.first);
        add_net_owner(pair_key.second);

        auto &summary = m_pair_witness_summaries[pair_key][chiplet_idx];
        summary.parallel_length_sum += parallel_length;
        if (std::find(summary.witness_ids.begin(), summary.witness_ids.end(),
                      witness_id) == summary.witness_ids.end()) {
          summary.witness_ids.push_back(witness_id);
        }
        if (source_kind == CrosstalkWitnessSourceKind::SAME_EDGE_EXACT) {
          summary.same_edge_witnesses++;
          same_edge_witness_count++;
        } else if (source_kind ==
                   CrosstalkWitnessSourceKind::CROSS_EDGE_EXACT) {
          summary.cross_edge_witnesses++;
          cross_edge_witness_count++;
        } else {
          summary.foreign_via_witnesses++;
          foreign_via_witness_count++;
        }
      };

  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
    for (int layer = 0; layer < m_db.tech_params.num_layers; ++layer) {
      for (GridEdgeType edge_type :
           {GridEdgeType::HORIZONTAL, GridEdgeType::VERTICAL}) {
        processEdgesOfType(chiplet_idx, layer, edge_type, [&](GridEdge *edge) {
          const auto *ordered_nets = m_sg.getOrderedNetsOnEdge(edge);
          if (!ordered_nets || ordered_nets->net_ids.empty()) {
            return;
          }

          const auto grid_weight_entries =
              std::array<std::pair<GridCoord, double>, 2>{
                  std::make_pair(edge->left_or_up_grid,
                                 getOrthogonalGridExtent(edge,
                                                         edge->left_or_up_grid)),
                  std::make_pair(edge->right_or_down_grid,
                                 getOrthogonalGridExtent(
                                     edge, edge->right_or_down_grid)),
              };

          for (size_t i = 0; i + 1 < ordered_nets->net_ids.size(); ++i) {
            const int net1 = ordered_nets->net_ids[i];
            const int net2 = ordered_nets->net_ids[i + 1];
            if (!shouldModelCrosstalkPair(net1, net2) ||
                !has_x_var(chiplet_idx, edge->coord, net1) ||
                !has_x_var(chiplet_idx, edge->coord, net2)) {
              continue;
            }

            const std::pair<int, int> pair_key = {
                std::min(net1, net2), std::max(net1, net2)};
            for (const auto &[grid_coord, weight] : grid_weight_entries) {
              if (weight <= 1e-9) {
                continue;
              }
              std::ostringstream label;
              label << "same_edge C" << chiplet_idx << " L" << layer << " ("
                    << edge->coord.row << "," << edge->coord.col
                    << (edge->coord.type == GridEdgeType::HORIZONTAL ? "H"
                                                                     : "V")
                    << ") g=(" << grid_coord.row << "," << grid_coord.col
                    << ") pair=(" << net1 << "," << net2 << ")";
              register_witness(
                  pair_key, chiplet_idx,
                  CrosstalkWitnessSourceKind::SAME_EDGE_EXACT, weight, 0.0,
                  {{edge->coord, net1, -1.0}, {edge->coord, net2, 1.0}},
                  label.str());
            }
          }

          auto add_foreign_via_witnesses = [&](bool is_start_endpoint) {
            const int current_net = is_start_endpoint
                                        ? ordered_nets->net_ids.front()
                                        : ordered_nets->net_ids.back();
            if (!has_x_var(chiplet_idx, edge->coord, current_net)) {
              return;
            }

            const auto endpoint_vias = m_sg.getEdgeEndpointVias(edge, layer);
            const auto &via_ids =
                is_start_endpoint ? endpoint_vias.first : endpoint_vias.second;
            if (via_ids.empty()) {
              return;
            }

            const auto &segment_solution = m_sg.getSegmentSolution();
            const double via_diameter = getChipletViaDiameter(chiplet_idx);
            const double via_radius = 0.5 * via_diameter;
            for (int via_id : via_ids) {
              if (via_id < 0 ||
                  via_id >= static_cast<int>(segment_solution.vias.size())) {
                continue;
              }
              const int via_net = segment_solution.vias[via_id].net_id;
              if (via_net == current_net ||
                  !shouldModelCrosstalkPair(current_net, via_net)) {
                continue;
              }

              const std::pair<int, int> pair_key = {
                  std::min(current_net, via_net), std::max(current_net, via_net)};
              const double constant_term = is_start_endpoint
                                               ? -via_radius
                                               : edge->length - via_radius;
              std::vector<CrosstalkWitnessTerm> gap_terms = {
                  {edge->coord, current_net, is_start_endpoint ? 1.0 : -1.0}};

              std::ostringstream label;
              label << "foreign_via " << (is_start_endpoint ? "start" : "end")
                    << " via=" << via_id << " via_net=" << via_net << " C"
                    << chiplet_idx << " L" << layer << " edge=("
                    << edge->coord.row << "," << edge->coord.col
                    << (edge->coord.type == GridEdgeType::HORIZONTAL ? "H"
                                                                     : "V")
                    << ") pair=(" << current_net << "," << via_net << ")";
              register_witness(
                  pair_key, chiplet_idx,
                  CrosstalkWitnessSourceKind::FOREIGN_VIA_EXACT, via_diameter,
                  constant_term, std::move(gap_terms), label.str());
            }
          };

          auto add_cross_edge_witnesses = [&](bool is_start_endpoint) {
            const int current_net = is_start_endpoint
                                        ? ordered_nets->net_ids.front()
                                        : ordered_nets->net_ids.back();
            GridEdge *adjacent_edge =
                is_start_endpoint ? edge_system.getLeftAdjacentEdge(edge)
                                  : edge_system.getRightAdjacentEdge(edge);
            if (!adjacent_edge) {
              return;
            }

            const auto *adjacent_nets =
                m_sg.getOrderedNetsOnEdge(adjacent_edge);
            if (!adjacent_nets || adjacent_nets->net_ids.empty()) {
              return;
            }

            const int adjacent_net = is_start_endpoint
                                         ? adjacent_nets->net_ids.back()
                                         : adjacent_nets->net_ids.front();
            if (adjacent_net == current_net ||
                !shouldModelCrosstalkPair(current_net, adjacent_net)) {
              return;
            }

            if (endpointHasForeignViaForPair(edge, is_start_endpoint,
                                             current_net, adjacent_net)) {
              cross_edge_foreign_via_skip_count++;
              return;
            }
            if (!has_x_var(chiplet_idx, edge->coord, current_net) ||
                !has_x_var(chiplet_idx, adjacent_edge->coord, adjacent_net)) {
              return;
            }

            const std::pair<int, int> pair_key = {
                std::min(current_net, adjacent_net),
                std::max(current_net, adjacent_net)};
            for (const auto &[grid_coord, weight] : grid_weight_entries) {
              if (weight <= 1e-9) {
                continue;
              }
              const double constant_term =
                  is_start_endpoint ? adjacent_edge->length : edge->length;
              std::vector<CrosstalkWitnessTerm> gap_terms;
              if (is_start_endpoint) {
                gap_terms = {{edge->coord, current_net, 1.0},
                             {adjacent_edge->coord, adjacent_net, -1.0}};
              } else {
                gap_terms = {{edge->coord, current_net, -1.0},
                             {adjacent_edge->coord, adjacent_net, 1.0}};
              }

              std::ostringstream label;
              label << "cross_edge " << (is_start_endpoint ? "start" : "end")
                    << " C" << chiplet_idx << " L" << layer << " cur=("
                    << edge->coord.row << "," << edge->coord.col
                    << (edge->coord.type == GridEdgeType::HORIZONTAL ? "H"
                                                                     : "V")
                    << ") adj=(" << adjacent_edge->coord.row << ","
                    << adjacent_edge->coord.col
                    << (adjacent_edge->coord.type == GridEdgeType::HORIZONTAL
                            ? "H"
                            : "V")
                    << ") g=(" << grid_coord.row << "," << grid_coord.col
                    << ") pair=(" << current_net << "," << adjacent_net << ")";
              register_witness(
                  pair_key, chiplet_idx,
                  CrosstalkWitnessSourceKind::CROSS_EDGE_EXACT, weight,
                  constant_term, std::move(gap_terms), label.str());
            }
          };

          add_foreign_via_witnesses(true);
          add_foreign_via_witnesses(false);
          add_cross_edge_witnesses(true);
          add_cross_edge_witnesses(false);
        });
      }
    }
  }

  std::cout << "  Exact witness inventory: same-edge="
            << same_edge_witness_count
            << ", cross-edge=" << cross_edge_witness_count
            << ", foreign-via=" << foreign_via_witness_count
            << ", cross-edge foreign-via skips="
            << cross_edge_foreign_via_skip_count << std::endl;
  std::cout << "  Merged exact witness owners: physical="
            << m_raw_crosstalk_witness_count
            << ", owners=" << m_crosstalk_witnesses.size()
            << ", merged="
            << (m_raw_crosstalk_witness_count -
                static_cast<int>(m_crosstalk_witnesses.size()))
            << std::endl;
}

void CoordinateSolver::populateDroppedPairDiagnostics() {
  m_dropped_pair_diagnostics.clear();
  std::set<std::tuple<int, int, int>> processed_pairs;

  for (const auto &entry : m_sg.m_strong_coupling_pairs) {
    const int anchor_net = entry.first;
    for (const auto &scp : entry.second) {
      if (anchor_net != scp.net1_id ||
          !shouldModelCrosstalkPair(scp.net1_id, scp.net2_id)) {
        continue;
      }

      const std::pair<int, int> pair_key = {std::min(scp.net1_id, scp.net2_id),
                                            std::max(scp.net1_id, scp.net2_id)};
      const auto tuple_key =
          std::make_tuple(pair_key.first, pair_key.second, scp.chiplet_idx);
      if (!processed_pairs.insert(tuple_key).second) {
        continue;
      }
      if (m_exact_pair_chiplets.count(tuple_key)) {
        continue;
      }

      DroppedPairDiagnostic diag;
      diag.pair_key = pair_key;
      diag.chiplet_idx = scp.chiplet_idx;
      diag.reason = "strong_coupling_without_exact_witness";
      diag.strong_parallel_length_horizontal = scp.parallel_length_horizontal;
      diag.strong_parallel_length_vertical = scp.parallel_length_vertical;
      diag.strong_type_horizontal = scp.type_horizontal_path;
      diag.strong_type_vertical = scp.type_vertical_path;
      m_dropped_pair_diagnostics.push_back(std::move(diag));
    }
  }
}

void CoordinateSolver::addInternalConstraintsForEdge(GridEdge *edge,
                                                     int &constraint_count) {
  const auto *ordered_nets_info = m_sg.getOrderedNetsOnEdge(edge);
  if (!ordered_nets_info || ordered_nets_info->net_ids.empty())
    return;

  const auto &net_ids = ordered_nets_info->net_ids;
  const auto &edge_coord = edge->coord;
  int chiplet_idx = edge->chiplet_idx;
  int layer = edge->layer;

  // Add ordering and spacing constraints for adjacent nets
  for (size_t i = 0; i < net_ids.size() - 1; ++i) {
    int net1_id = net_ids[i];
    int net2_id = net_ids[i + 1];

    // Check if both nets have x variables on this edge
    if (!m_x_vars.count(chiplet_idx) ||
        !m_x_vars.at(chiplet_idx).count(edge_coord) ||
        !m_x_vars.at(chiplet_idx).at(edge_coord).count(net1_id) ||
        !m_x_vars.at(chiplet_idx).at(edge_coord).count(net2_id)) {
      continue;
    }

    MDOVar x1 = m_x_vars.at(chiplet_idx).at(edge_coord).at(net1_id);
    MDOVar x2 = m_x_vars.at(chiplet_idx).at(edge_coord).at(net2_id);

    std::string edge_type_str =
        (edge_coord.type == GridEdgeType::HORIZONTAL) ? "H" : "V";
    std::string constr_name = "pitch_" + std::to_string(net1_id) + "_" +
                              std::to_string(net2_id) + "_e" +
                              std::to_string(edge_coord.row) + "_" +
                              std::to_string(edge_coord.col) + "_" +
                              edge_type_str + "_L" + std::to_string(layer);

    m_model->addConstr(x2 - x1 >= m_db.tech_params.min_pitch, constr_name);
    constraint_count++;
  }
}

void CoordinateSolver::addEndpointConstraintsForEdge(GridEdge *edge,
                                                     int &constraint_count) {
  const auto *ordered_nets_info = m_sg.getOrderedNetsOnEdge(edge);
  if (!ordered_nets_info || ordered_nets_info->net_ids.empty())
    return;

  const auto &net_ids = ordered_nets_info->net_ids;
  int first_net = net_ids.front();
  int last_net = net_ids.back();

  const auto &edge_coord = edge->coord;
  int chiplet_idx = edge->chiplet_idx;
  int layer = edge->layer;

  auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
  std::string edge_type_str =
      (edge_coord.type == GridEdgeType::HORIZONTAL) ? "H" : "V";

  // Enforce endpoint spacing against adjacent edges using geometric distance to
  // the shared endpoint.
  auto addEndpointCrossEdgeConstraint = [&](bool is_start) {
    int current_net = is_start ? first_net : last_net;
    if (!m_x_vars.count(chiplet_idx) ||
        !m_x_vars.at(chiplet_idx).count(edge_coord) ||
        !m_x_vars.at(chiplet_idx).at(edge_coord).count(current_net)) {
      return;
    }

    MDOVar x_cur = m_x_vars.at(chiplet_idx).at(edge_coord).at(current_net);
    const auto endpoint_vias = m_sg.getEdgeEndpointVias(edge, layer);
    const auto &via_ids = is_start ? endpoint_vias.first : endpoint_vias.second;
    bool has_own_via = false;
    bool has_foreign_via = false;
    const auto &segment_solution = m_sg.getSegmentSolution();
    const double foreign_via_clearance =
        m_sg.getForeignViaClearanceOnEdge(edge, current_net);
    for (int via_id : via_ids) {
      if (via_id < 0 || via_id >= (int)segment_solution.vias.size()) {
        continue;
      }
      const int via_net_id = segment_solution.vias[via_id].net_id;
      if (via_net_id == current_net) {
        has_own_via = true;
      } else {
        has_foreign_via = true;
      }
    }

    if (has_own_via || has_foreign_via) {
      const double own_via_coord =
          getOwnViaAnchorCoord(edge, current_net, is_start);
      if (is_start) {
        if (has_own_via && !has_foreign_via) {
          m_model->addConstr(
              x_cur == own_via_coord,
              "ep_start_own_via_" + std::to_string(current_net) + "_c" +
                  std::to_string(chiplet_idx) + "_e" +
                  std::to_string(edge_coord.row) + "_" +
                  std::to_string(edge_coord.col) + "_" + edge_type_str + "_L" +
                  std::to_string(layer));
        } else {
          m_model->addConstr(
              x_cur >= foreign_via_clearance,
              "ep_start_adj_via_" + std::to_string(current_net) + "_c" +
                  std::to_string(chiplet_idx) + "_e" +
                  std::to_string(edge_coord.row) + "_" +
                  std::to_string(edge_coord.col) + "_" + edge_type_str + "_L" +
                  std::to_string(layer));
        }
      } else {
        if (has_own_via && !has_foreign_via) {
          m_model->addConstr(
              x_cur == own_via_coord,
              "ep_end_own_via_" + std::to_string(current_net) + "_c" +
                  std::to_string(chiplet_idx) + "_e" +
                  std::to_string(edge_coord.row) + "_" +
                  std::to_string(edge_coord.col) + "_" + edge_type_str + "_L" +
                  std::to_string(layer));
        } else {
          m_model->addConstr(
              x_cur <= edge->length - foreign_via_clearance,
              "ep_end_adj_via_" + std::to_string(current_net) + "_c" +
                  std::to_string(chiplet_idx) + "_e" +
                  std::to_string(edge_coord.row) + "_" +
                  std::to_string(edge_coord.col) + "_" + edge_type_str + "_L" +
                  std::to_string(layer));
        }
      }
      constraint_count++;
      if (has_foreign_via) {
        return;
      }
    }

    GridEdge *adj_edge = is_start ? edge_system.getLeftAdjacentEdge(edge)
                                  : edge_system.getRightAdjacentEdge(edge);
    if (!adj_edge) {
      return;
    }
    const auto *adj_nets_info = m_sg.getOrderedNetsOnEdge(adj_edge);
    if (!adj_nets_info || adj_nets_info->net_ids.empty()) {
      return;
    }

    // Shared endpoint pairing:
    // - start of current edge pairs with end of previous edge -> last net.
    // - end of current edge pairs with start of next edge -> first net.
    int adj_net =
        is_start ? adj_nets_info->net_ids.back() : adj_nets_info->net_ids.front();
    if (!m_x_vars.count(chiplet_idx) ||
        !m_x_vars.at(chiplet_idx).count(adj_edge->coord) ||
        !m_x_vars.at(chiplet_idx).at(adj_edge->coord).count(adj_net)) {
      return;
    }

    MDOVar x_adj = m_x_vars.at(chiplet_idx).at(adj_edge->coord).at(adj_net);
    const std::string endpoint_tag = is_start ? "start" : "end";

    std::string constr_name = "ep_" + endpoint_tag + "_adj_edge_" +
                              std::to_string(current_net) + "_" +
                              std::to_string(adj_net) + "_c" +
                              std::to_string(chiplet_idx) + "_e" +
                              std::to_string(edge_coord.row) + "_" +
                              std::to_string(edge_coord.col) + "_" +
                              edge_type_str + "_L" + std::to_string(layer);

    if (is_start) {
      m_model->addConstr(
          x_cur + (adj_edge->length - x_adj) >= m_db.tech_params.min_pitch,
          constr_name);
    } else {
      m_model->addConstr(
          x_adj + (edge->length - x_cur) >= m_db.tech_params.min_pitch,
          constr_name);
    }
    constraint_count++;
  };

  addEndpointCrossEdgeConstraint(true);
  addEndpointCrossEdgeConstraint(false);

  // x(n,e) variables are created with [0, edge length] domains, so separate
  // boundary_start/end rows would duplicate solver-native variable bounds.
}

void CoordinateSolver::addUTODCrossEdgeSeamConstraints(int &constraint_count) {
  const double min_spacing = m_db.tech_params.min_pitch;
  std::set<std::tuple<int, int, int, int, int, int>> processed_grid_pairs;

  auto hasXVar = [&](int chiplet_idx, const GridEdgeCoord &edge_coord,
                     int net_id) {
    return m_x_vars.count(chiplet_idx) &&
           m_x_vars.at(chiplet_idx).count(edge_coord) &&
           m_x_vars.at(chiplet_idx).at(edge_coord).count(net_id);
  };

  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
    const int num_grid_rows = edge_system.num_v_edge_rows;
    const int num_grid_cols = edge_system.num_h_edge_cols;

    for (int layer = 0; layer < m_db.tech_params.num_layers; ++layer) {
      if (!scopeIncludes(chiplet_idx, layer)) {
        continue;
      }
      for (int edge_row = 0; edge_row < edge_system.num_h_edge_rows;
           ++edge_row) {
        for (int left_col = 0; left_col + 1 < edge_system.num_h_edge_cols;
             ++left_col) {
          GridEdge *left_edge =
              edge_system.getHorizontalEdge(layer, edge_row, left_col);
          GridEdge *right_edge =
              edge_system.getHorizontalEdge(layer, edge_row, left_col + 1);
          if (!left_edge || !right_edge) {
            continue;
          }

          const auto *left_nets = m_sg.getOrderedNetsOnEdge(left_edge);
          const auto *right_nets = m_sg.getOrderedNetsOnEdge(right_edge);
          if (!left_nets || !right_nets || left_nets->net_ids.empty() ||
              right_nets->net_ids.empty()) {
            continue;
          }

          // Keep the active pair selection identical to endpoint-sharing
          // cross-edge spacing: end of left edge against start of right edge.
          const int left_net = left_nets->net_ids.back();
          const int right_net = right_nets->net_ids.front();

          for (int grid_row : {edge_row - 1, edge_row}) {
            if (grid_row < 0 || grid_row >= num_grid_rows ||
                left_col + 1 >= num_grid_cols) {
              continue;
            }

            const GridCoord left_grid(grid_row, left_col);
            const GridCoord right_grid(grid_row, left_col + 1);
            if (m_sg.queryNetPathTypeInGrid(left_net, chiplet_idx, left_grid) !=
                    NetPathTypeInGrid::U_TO_D ||
                m_sg.queryNetPathTypeInGrid(right_net, chiplet_idx,
                                            right_grid) !=
                    NetPathTypeInGrid::U_TO_D) {
              continue;
            }

            GridEdge *left_down =
                edge_system.getHorizontalEdge(layer, grid_row, left_col);
            GridEdge *left_up =
                edge_system.getHorizontalEdge(layer, grid_row + 1, left_col);
            GridEdge *right_down =
                edge_system.getHorizontalEdge(layer, grid_row, left_col + 1);
            GridEdge *right_up =
                edge_system.getHorizontalEdge(layer, grid_row + 1,
                                              left_col + 1);
            if (!left_down || !left_up || !right_down || !right_up) {
              continue;
            }

            if (!hasXVar(chiplet_idx, left_down->coord, left_net) ||
                !hasXVar(chiplet_idx, left_up->coord, left_net) ||
                !hasXVar(chiplet_idx, right_down->coord, right_net) ||
                !hasXVar(chiplet_idx, right_up->coord, right_net)) {
              continue;
            }

            const auto key = std::make_tuple(chiplet_idx, layer, grid_row,
                                             left_col, left_net, right_net);
            if (!processed_grid_pairs.insert(key).second) {
              continue;
            }

            MDOVar d_a = m_x_vars.at(chiplet_idx).at(left_down->coord).at(left_net);
            MDOVar u_a = m_x_vars.at(chiplet_idx).at(left_up->coord).at(left_net);
            MDOVar d_b =
                m_x_vars.at(chiplet_idx).at(right_down->coord).at(right_net);
            MDOVar u_b =
                m_x_vars.at(chiplet_idx).at(right_up->coord).at(right_net);

            const double width = left_down->length;
            const std::string suffix =
                "_c" + std::to_string(chiplet_idx) + "_g" +
                std::to_string(grid_row) + "_" + std::to_string(left_col) +
                "_n" + std::to_string(left_net) + "_" +
                std::to_string(right_net) + "_L" + std::to_string(layer);

            m_model->addConstr(width + u_b - d_a >= min_spacing,
                              "utod_seam_ud" + suffix);
            m_model->addConstr(width + d_b - u_a >= min_spacing,
                              "utod_seam_du" + suffix);
            constraint_count += 2;

            if (m_options.debug_mode) {
              m_debug_log << "[SpacingUTODSeam] c=" << chiplet_idx << " L"
                          << layer << " seam_grid=(" << grid_row << ","
                          << left_col << "|" << (left_col + 1) << ") pair=("
                          << left_net << "," << right_net << ")"
                          << " edge_row=" << edge_row << " width=" << width
                          << " rows{u=" << (grid_row + 1)
                          << ",d=" << grid_row << "} rowsrc="
                          << (edge_row == grid_row ? "down" : "up")
                          << " constraints={W+u_b-d_a>=s, W+d_b-u_a>=s}"
                          << std::endl;
            }
          }
        }
      }
    }
  }
}

void CoordinateSolver::addCornerStartCrossEdgeSeamConstraints(
    int &constraint_count) {
  const double min_spacing = m_db.tech_params.min_pitch;
  std::set<std::tuple<int, int, int, int, int>> processed_grids;

  auto get_x_var = [&](int chiplet_idx, const GridEdge *edge,
                       int net_id) -> MDOVar * {
    if (!edge || !m_x_vars.count(chiplet_idx) ||
        !m_x_vars.at(chiplet_idx).count(edge->coord) ||
        !m_x_vars.at(chiplet_idx).at(edge->coord).count(net_id)) {
      return nullptr;
    }
    return &m_x_vars.at(chiplet_idx).at(edge->coord).at(net_id);
  };

  auto get_extreme_net = [&](const GridEdge *edge,
                             bool use_back) -> std::optional<int> {
    if (!edge) {
      return std::nullopt;
    }
    const auto *ordered_nets = m_sg.getOrderedNetsOnEdge(edge);
    if (!ordered_nets || ordered_nets->net_ids.empty()) {
      return std::nullopt;
    }
    return use_back ? std::optional<int>(ordered_nets->net_ids.back())
                    : std::optional<int>(ordered_nets->net_ids.front());
  };

  auto get_axis1_active_var = [&](int net_id, int chiplet_idx, int layer,
                                  const GridCoord &gc) -> MDOVar * {
    const auto key = std::make_tuple(net_id, chiplet_idx, layer, gc.row, gc.col,
                                     JogTermKind::CORNER_START_AXIS1_ACTIVE);
    auto term_it = m_jog_term_lookup.find(key);
    if (term_it == m_jog_term_lookup.end()) {
      return nullptr;
    }
    auto var_it = m_jog_term_binary_vars.find(term_it->second);
    if (var_it == m_jog_term_binary_vars.end()) {
      return nullptr;
    }
    return &var_it->second;
  };

  auto add_ge_if_needed = [&](const MDOLinExpr &expr, double trivial_lb,
                              const std::string &name) {
    if (trivial_lb + 1e-6 >= min_spacing) {
      return;
    }
    m_model->addConstr(expr >= min_spacing, name);
    ++constraint_count;
  };

  auto add_gated_ge_if_needed = [&](const MDOLinExpr &expr, double trivial_lb,
                                    const MDOVar &gate, double big_m,
                                    const std::string &name) {
    if (trivial_lb + 1e-6 >= min_spacing) {
      return;
    }
    m_model->addConstr(expr + big_m - big_m * gate >= min_spacing, name);
    ++constraint_count;
  };

  const auto &routed_nets = m_sg.getRoutedNetsWithLayers();
  for (const auto &net_layer : routed_nets) {
    const int net_id = net_layer.first;
    const int layer = net_layer.second;
    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      if (!scopeIncludes(chiplet_idx, layer)) {
        continue;
      }
      const auto *grid_path = m_sg.queryNetGridPath(net_id, chiplet_idx, layer);
      if (!grid_path) {
        continue;
      }
      auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
      for (const auto &gc : *grid_path) {
        const NetPathTypeInGrid path_type =
            m_sg.queryNetPathTypeInGrid(net_id, chiplet_idx, gc);
        if (path_type != NetPathTypeInGrid::UL_TO_D &&
            path_type != NetPathTypeInGrid::UR_TO_D &&
            path_type != NetPathTypeInGrid::UL_TO_R &&
            path_type != NetPathTypeInGrid::UR_TO_L) {
          continue;
        }

        const auto seen_key =
            std::make_tuple(net_id, chiplet_idx, layer, gc.row, gc.col);
        if (!processed_grids.insert(seen_key).second) {
          continue;
        }

        GridEdge *down = edge_system.getHorizontalEdge(layer, gc.row, gc.col);
        GridEdge *left = edge_system.getVerticalEdge(layer, gc.row, gc.col);
        GridEdge *right =
            edge_system.getVerticalEdge(layer, gc.row, gc.col + 1);
        if (!down || (!left && path_type != NetPathTypeInGrid::UR_TO_D) ||
            (!right && path_type != NetPathTypeInGrid::UL_TO_D)) {
          continue;
        }

        const double width = down->length;
        const double height = left ? left->length : (right ? right->length : 0.0);
        const double seam_big_m = width + height;
        MDOVar *axis1_active =
            get_axis1_active_var(net_id, chiplet_idx, layer, gc);
        if (!axis1_active) {
          throw std::runtime_error("Missing corner-start axis1 owner for net=" +
                                   std::to_string(net_id) + " c=" +
                                   std::to_string(chiplet_idx) + " g=(" +
                                   std::to_string(gc.row) + "," +
                                   std::to_string(gc.col) + ") L" +
                                   std::to_string(layer));
        }

        const std::string suffix =
            "_n" + std::to_string(net_id) + "_c" +
            std::to_string(chiplet_idx) + "_g" + std::to_string(gc.row) + "_" +
            std::to_string(gc.col) + "_L" + std::to_string(layer);

        switch (path_type) {
        case NetPathTypeInGrid::UL_TO_R: {
          GridEdge *nw_down =
              edge_system.getHorizontalEdge(layer, gc.row + 1, gc.col - 1);
          if (const auto adj_net = get_extreme_net(nw_down, true);
              adj_net.has_value() && adj_net.value() != net_id) {
            if (MDOVar *x_adj = get_x_var(chiplet_idx, nw_down, adj_net.value())) {
              add_gated_ge_if_needed(width - (*x_adj), 0.0, *axis1_active,
                                     seam_big_m,
                                     "corner_seam_ulr_lead" + suffix + "_a" +
                                         std::to_string(adj_net.value()));
            }
          }
          GridEdge *se_left =
              edge_system.getVerticalEdge(layer, gc.row - 1, gc.col + 1);
          if (const auto adj_net = get_extreme_net(se_left, false);
              adj_net.has_value() && adj_net.value() != net_id) {
            MDOVar *x_adj = get_x_var(chiplet_idx, se_left, adj_net.value());
            MDOVar *x_cur = get_x_var(chiplet_idx, right, net_id);
            if (x_adj && x_cur) {
              add_ge_if_needed(height + (*x_cur) - (*x_adj), 0.0,
                               "corner_seam_ulr_tail" + suffix + "_a" +
                                   std::to_string(adj_net.value()));
            }
          }
          break;
        }
        case NetPathTypeInGrid::UR_TO_L: {
          GridEdge *ne_down =
              edge_system.getHorizontalEdge(layer, gc.row + 1, gc.col + 1);
          if (const auto adj_net = get_extreme_net(ne_down, false);
              adj_net.has_value() && adj_net.value() != net_id) {
            if (MDOVar *x_adj = get_x_var(chiplet_idx, ne_down, adj_net.value())) {
              add_gated_ge_if_needed(*x_adj, 0.0, *axis1_active, seam_big_m,
                                     "corner_seam_url_lead" + suffix + "_a" +
                                         std::to_string(adj_net.value()));
            }
          }
          GridEdge *sw_right =
              edge_system.getVerticalEdge(layer, gc.row - 1, gc.col);
          if (const auto adj_net = get_extreme_net(sw_right, false);
              adj_net.has_value() && adj_net.value() != net_id) {
            MDOVar *x_adj = get_x_var(chiplet_idx, sw_right, adj_net.value());
            MDOVar *x_cur = get_x_var(chiplet_idx, left, net_id);
            if (x_adj && x_cur) {
              add_ge_if_needed(height + (*x_cur) - (*x_adj), 0.0,
                               "corner_seam_url_tail" + suffix + "_a" +
                                   std::to_string(adj_net.value()));
            }
          }
          break;
        }
        case NetPathTypeInGrid::UR_TO_D: {
          GridEdge *ne_left =
              edge_system.getVerticalEdge(layer, gc.row + 1, gc.col + 1);
          if (const auto adj_net = get_extreme_net(ne_left, true);
              adj_net.has_value() && adj_net.value() != net_id) {
            if (MDOVar *x_adj = get_x_var(chiplet_idx, ne_left, adj_net.value())) {
              add_gated_ge_if_needed(*x_adj, 0.0, *axis1_active, seam_big_m,
                                     "corner_seam_urd_lead" + suffix + "_a" +
                                         std::to_string(adj_net.value()));
            }
          }
          GridEdge *sw_up =
              edge_system.getHorizontalEdge(layer, gc.row, gc.col - 1);
          if (const auto adj_net = get_extreme_net(sw_up, true);
              adj_net.has_value() && adj_net.value() != net_id) {
            MDOVar *x_adj = get_x_var(chiplet_idx, sw_up, adj_net.value());
            MDOVar *x_cur = get_x_var(chiplet_idx, down, net_id);
            if (x_adj && x_cur) {
              add_ge_if_needed(width + (*x_cur) - (*x_adj), 0.0,
                               "corner_seam_urd_tail" + suffix + "_a" +
                                   std::to_string(adj_net.value()));
            }
          }
          break;
        }
        case NetPathTypeInGrid::UL_TO_D: {
          GridEdge *nw_right =
              edge_system.getVerticalEdge(layer, gc.row + 1, gc.col);
          if (const auto adj_net = get_extreme_net(nw_right, true);
              adj_net.has_value() && adj_net.value() != net_id) {
            if (MDOVar *x_adj =
                    get_x_var(chiplet_idx, nw_right, adj_net.value())) {
              add_gated_ge_if_needed(*x_adj, 0.0, *axis1_active, seam_big_m,
                                     "corner_seam_uld_lead" + suffix + "_a" +
                                         std::to_string(adj_net.value()));
            }
          }
          GridEdge *se_up =
              edge_system.getHorizontalEdge(layer, gc.row, gc.col + 1);
          if (const auto adj_net = get_extreme_net(se_up, false);
              adj_net.has_value() && adj_net.value() != net_id) {
            MDOVar *x_adj = get_x_var(chiplet_idx, se_up, adj_net.value());
            MDOVar *x_cur = get_x_var(chiplet_idx, down, net_id);
            if (x_adj && x_cur) {
              add_ge_if_needed(width + (*x_adj) - (*x_cur), 0.0,
                               "corner_seam_uld_tail" + suffix + "_a" +
                                   std::to_string(adj_net.value()));
            }
          }
          break;
        }
        default:
          break;
        }
      }
    }
  }
}

void CoordinateSolver::addSpacingConstraints() {
  std::cout << "  - Adding spacing constraints (internal + endpoint)..."
            << std::endl;
  int constraint_count = 0;

  // Iterate through each chiplet, each layer, and each edge type systematically
  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    for (int layer = 0; layer < m_db.tech_params.num_layers; ++layer) {
      // Process both horizontal and vertical edges
      processEdgesOfType(
          chiplet_idx, layer, GridEdgeType::HORIZONTAL, [&](GridEdge *edge) {
            addInternalConstraintsForEdge(edge, constraint_count);
            addEndpointConstraintsForEdge(edge, constraint_count);
          });
      processEdgesOfType(
          chiplet_idx, layer, GridEdgeType::VERTICAL, [&](GridEdge *edge) {
            addInternalConstraintsForEdge(edge, constraint_count);
            addEndpointConstraintsForEdge(edge, constraint_count);
          });
    }
  }

  addUTODCrossEdgeSeamConstraints(constraint_count);
  addCornerStartCrossEdgeSeamConstraints(constraint_count);

  std::cout << "  Added " << constraint_count << " spacing constraints"
            << std::endl;
}

void CoordinateSolver::addJogConstraints() {
  std::cout << "  - Adding family-aware jog constraints..." << std::endl;
  int constraint_count = 0;
  constexpr double kOwnerEps = 1e-6;

  for (const auto &term : m_jog_terms) {
    if (term.kind == JogTermKind::FIXED_TURN_CONSTANT) {
      continue;
    }

    auto bin_it = m_jog_term_binary_vars.find(term.term_id);
    if (bin_it == m_jog_term_binary_vars.end()) {
      throw std::runtime_error("Missing jog binary variable for " +
                               term.debug_label);
    }
    MDOVar active_var = bin_it->second;

    if (term.kind == JogTermKind::STRAIGHT_THROUGH_BINARY) {
      if (!term.has_edge_coord_a || !term.has_edge_coord_b ||
          !m_x_vars.count(term.chiplet_idx) ||
          !m_x_vars.at(term.chiplet_idx).count(term.edge_coord_a) ||
          !m_x_vars.at(term.chiplet_idx).at(term.edge_coord_a).count(
              term.net_id) ||
          !m_x_vars.at(term.chiplet_idx).count(term.edge_coord_b) ||
          !m_x_vars.at(term.chiplet_idx).at(term.edge_coord_b).count(
              term.net_id)) {
        throw std::runtime_error("Missing straight-through jog coordinates for " +
                                 term.debug_label);
      }
      MDOVar xa =
          m_x_vars.at(term.chiplet_idx).at(term.edge_coord_a).at(term.net_id);
      MDOVar xb =
          m_x_vars.at(term.chiplet_idx).at(term.edge_coord_b).at(term.net_id);
      const std::string suffix =
          "_n" + std::to_string(term.net_id) + "_c" +
          std::to_string(term.chiplet_idx) + "_g" +
          std::to_string(term.grid_coord.row) + "_" +
          std::to_string(term.grid_coord.col) + "_L" +
          std::to_string(term.layer);
      m_model->addConstr(xa - xb <= term.big_m * active_var,
                        "jog_turn_pos" + suffix);
      m_model->addConstr(xb - xa <= term.big_m * active_var,
                        "jog_turn_neg" + suffix);
      constraint_count += 2;
      continue;
    }

    if (!term.has_deficiency_edge || !m_x_vars.count(term.chiplet_idx) ||
        !m_x_vars.at(term.chiplet_idx).count(term.deficiency_edge_coord) ||
        !m_x_vars.at(term.chiplet_idx)
             .at(term.deficiency_edge_coord)
             .count(term.net_id)) {
      throw std::runtime_error("Missing corner-start jog coordinates for " +
                               term.debug_label);
    }
    MDOVar x =
        m_x_vars.at(term.chiplet_idx).at(term.deficiency_edge_coord).at(
            term.net_id);
    const std::string suffix =
        "_n" + std::to_string(term.net_id) + "_c" +
        std::to_string(term.chiplet_idx) + "_g" +
        std::to_string(term.grid_coord.row) + "_" +
        std::to_string(term.grid_coord.col) + "_L" +
        std::to_string(term.layer);
    const std::string owner_kind_tag =
        term.kind == JogTermKind::CORNER_START_DIAG_ACTIVE ? "_diag"
                                                           : "_axis1";
    MDOLinExpr deficiency_expr =
        term.deficiency_edge_coeff * x + term.deficiency_constant;
    m_model->addConstr(deficiency_expr <= term.big_m * active_var,
                      "jog_corner_owner_hi" + owner_kind_tag + suffix);
    m_model->addConstr(deficiency_expr + term.big_m -
                          term.big_m * active_var >=
                          kOwnerEps,
                      "jog_corner_owner_lo" + owner_kind_tag + suffix);
    constraint_count += 2;

    if (term.kind == JogTermKind::CORNER_START_AXIS1_ACTIVE &&
        term.companion_term_id >= 0) {
      auto diag_it = m_jog_term_binary_vars.find(term.companion_term_id);
      if (diag_it == m_jog_term_binary_vars.end()) {
        throw std::runtime_error("Missing corner-start diag owner for " +
                                 term.debug_label);
      }
      m_model->addConstr(active_var <= diag_it->second,
                        "jog_corner_axis1_implies_diag" + suffix);
      ++constraint_count;
    }
  }

  std::cout << "  Added " << constraint_count << " jog owner constraints"
            << std::endl;
}

bool CoordinateSolver::shouldModelCrosstalkPair(int net1_id,
                                                int net2_id) const {
  return m_db.isNetXTCritical(net1_id) && m_db.isNetXTCritical(net2_id);
}

bool CoordinateSolver::tryWriteStage1WarmStart(std::string &mst_path) {
  mst_path = m_options.log_file_prefix + "coordinate_stage1.mst";
  try {
    m_model->write(mst_path);
    std::cout << "[CoordinateSolver] Stage 1 MIP start written to "
              << mst_path << std::endl;
    return true;
  } catch (const MDOException &e) {
    std::cout << "[CoordinateSolver] Stage 1 MIP start write skipped: "
              << e.getMessage() << std::endl;
  } catch (const std::exception &e) {
    std::cout << "[CoordinateSolver] Stage 1 MIP start write skipped: "
              << e.what() << std::endl;
  }
  mst_path.clear();
  return false;
}

bool CoordinateSolver::tryLoadStage1WarmStart(const std::string &mst_path) {
  if (mst_path.empty()) {
    std::cout << "[CoordinateSolver] Stage 2 warm start skipped: empty .mst "
                 "path."
              << std::endl;
    return false;
  }

  try {
    m_model->read(mst_path);
    std::cout << "[CoordinateSolver] Stage 2 warm start loaded from "
              << mst_path << std::endl;
    return true;
  } catch (const MDOException &e) {
    std::cout << "[CoordinateSolver] Stage 2 warm start skipped: "
              << e.getMessage() << std::endl;
  } catch (const std::exception &e) {
    std::cout << "[CoordinateSolver] Stage 2 warm start skipped: "
              << e.what() << std::endl;
  }
  return false;
}

void CoordinateSolver::addTerminalTurnExistenceConstraints() {
  std::cout << "  - Adding terminal turn existence constraints..." << std::endl;
  int constraint_count = 0;

  const double min_turn_axis_len = terminalTurnAxisLen(m_db);
  const double min_turn_diag_proj = terminalTurnDiagProjMin(m_db);
  const double turn_corner_margin = terminalTurnCornerMargin(m_db);
  const auto &routed_nets = m_sg.getRoutedNetsWithLayers();
  std::set<std::tuple<int, int, int, int, int>> processed_grids;

  for (const auto &net_layer_pair : routed_nets) {
    const int net_id = net_layer_pair.first;
    const int layer = net_layer_pair.second;
    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      if (!scopeIncludes(chiplet_idx, layer)) {
        continue;
      }
      const auto *grid_path = m_sg.queryNetGridPath(net_id, chiplet_idx, layer);
      if (!grid_path) {
        continue;
      }

      auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
      for (const auto &grid_coord : *grid_path) {
        const NetPathTypeInGrid path_type =
            m_sg.queryNetPathTypeInGrid(net_id, chiplet_idx, grid_coord);
        if (path_type != NetPathTypeInGrid::L_TO_D &&
            path_type != NetPathTypeInGrid::R_TO_D) {
          continue;
        }

        const auto key = std::make_tuple(chiplet_idx, layer, grid_coord.row,
                                         grid_coord.col, net_id);
        if (!processed_grids.insert(key).second) {
          continue;
        }

        GridEdge *down_edge =
            edge_system.getHorizontalEdge(layer, grid_coord.row, grid_coord.col);
        GridEdge *side_edge =
            (path_type == NetPathTypeInGrid::L_TO_D)
                ? edge_system.getVerticalEdge(layer, grid_coord.row,
                                              grid_coord.col)
                : edge_system.getVerticalEdge(layer, grid_coord.row,
                                              grid_coord.col + 1);
        if (!down_edge || !side_edge) {
          continue;
        }
        if (!m_x_vars.count(chiplet_idx) ||
            !m_x_vars.at(chiplet_idx).count(down_edge->coord) ||
            !m_x_vars.at(chiplet_idx).at(down_edge->coord).count(net_id) ||
            !m_x_vars.at(chiplet_idx).count(side_edge->coord) ||
            !m_x_vars.at(chiplet_idx).at(side_edge->coord).count(net_id)) {
          continue;
        }

        MDOVar xd = m_x_vars.at(chiplet_idx).at(down_edge->coord).at(net_id);
        MDOVar v_side = m_x_vars.at(chiplet_idx).at(side_edge->coord).at(net_id);
        const double width = down_edge->length;
        const std::string suffix =
            "_" + std::to_string(net_id) + "_c" + std::to_string(chiplet_idx) +
            "_g" + std::to_string(grid_coord.row) + "_" +
            std::to_string(grid_coord.col) + "_L" + std::to_string(layer);

        if (path_type == NetPathTypeInGrid::L_TO_D) {
          m_model->addConstr(xd >= turn_corner_margin,
                            "turn_l_to_d_xd_lo" + suffix);
          m_model->addConstr(v_side >= turn_corner_margin,
                            "turn_l_to_d_v_lo" + suffix);
        } else {
          m_model->addConstr(xd <= width - turn_corner_margin,
                            "turn_r_to_d_xd_hi" + suffix);
          m_model->addConstr(v_side >= turn_corner_margin,
                            "turn_r_to_d_v_lo" + suffix);
        }
        constraint_count += 2;

        if (m_options.debug_mode) {
          m_debug_log << "[TurnExistence] net=" << net_id
                      << " label=" << m_db.getNetDebugLabel(net_id)
                      << " c=" << chiplet_idx << " g=(" << grid_coord.row
                      << "," << grid_coord.col << ") L" << layer
                      << " path=" << static_cast<int>(path_type)
                      << " q=" << turn_corner_margin
                      << " axis=" << min_turn_axis_len
                      << " diag_proj=" << min_turn_diag_proj
                      << " W=" << width << std::endl;
        }
      }
    }
  }

  std::cout << "  Added " << constraint_count
            << " terminal turn existence constraints" << std::endl;
}

void CoordinateSolver::addGridInternalConstraints() {
  std::cout << "  - Adding grid internal slope constraints..." << std::endl;
  int constraint_count = 0;
  const double min_axis_len = terminalTurnAxisLen(m_db);

  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
    int num_rows = edge_system.num_v_edge_rows; // Number of grid rows
    int num_cols = edge_system.num_h_edge_cols; // Number of grid cols

    for (int layer = 0; layer < m_db.tech_params.num_layers; ++layer) {
      if (!scopeIncludes(chiplet_idx, layer)) {
        continue;
      }
      // Iterate over all grids
      // Note: Edges are defined on boundaries.
      // Grid (r, c) is bounded by:
      // South: Horizontal Edge (r, c)
      // North: Horizontal Edge (r+1, c)
      // West: Vertical Edge (r, c)
      // East: Vertical Edge (r, c+1)

      for (int r = 0; r < num_rows; ++r) {
        for (int c = 0; c < num_cols; ++c) {
          // --- N-S Constraint (Vertical Traversal) ---
          GridEdge *south = edge_system.getHorizontalEdge(layer, r, c);
          GridEdge *north = edge_system.getHorizontalEdge(layer, r + 1, c);

          // Get the vertical edge to determine the limit (Height of the grid)
          GridEdge *west_for_limit = edge_system.getVerticalEdge(layer, r, c);

          if (south && north && west_for_limit) {
            double height = west_for_limit->length; // Limit for N-S traversal
                                                    // (horizontal displacement)
            const auto *s_nets = m_sg.getOrderedNetsOnEdge(south);
            const auto *n_nets = m_sg.getOrderedNetsOnEdge(north);

            if (s_nets && n_nets && !s_nets->net_ids.empty() &&
                !n_nets->net_ids.empty()) {
              for (int net_id : s_nets->net_ids) {
                // Check if net traverses from South to North (exists on both)
                if (std::find(n_nets->net_ids.begin(), n_nets->net_ids.end(),
                              net_id) != n_nets->net_ids.end()) {
                  double slope_limit = height;
                  const NetPathTypeInGrid path_type = m_sg.queryNetPathTypeInGrid(
                      net_id, chiplet_idx, GridCoord(r, c));
                  // U_TO_D uses axis-diag-axis in segment generation.
                  // To guarantee both axis segments can each keep >= min_axis_len,
                  // require |x_n - x_s| <= height - 2*min_axis_len.
                  if (path_type == NetPathTypeInGrid::U_TO_D) {
                    slope_limit = std::max(0.0, height - 2.0 * min_axis_len);
                    if (m_options.debug_mode) {
                      m_debug_log << "[GridInternal] NS tighten net=" << net_id
                                  << " label=" << m_db.getNetDebugLabel(net_id)
                                  << " c=" << chiplet_idx << " g=(" << r << ","
                                  << c << ") L" << layer
                                  << " height=" << height
                                  << " limit=" << slope_limit << std::endl;
                    }
                  }

                  // Check if variables exist
                  if (m_x_vars.count(chiplet_idx) &&
                      m_x_vars.at(chiplet_idx).count(south->coord) &&
                      m_x_vars.at(chiplet_idx).at(south->coord).count(net_id) &&
                      m_x_vars.at(chiplet_idx).count(north->coord) &&
                      m_x_vars.at(chiplet_idx).at(north->coord).count(net_id)) {

                    MDOVar xs =
                        m_x_vars.at(chiplet_idx).at(south->coord).at(net_id);
                    MDOVar xn =
                        m_x_vars.at(chiplet_idx).at(north->coord).at(net_id);

                    std::string suffix =
                        "_" + std::to_string(net_id) + "_c" +
                        std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                        "_" + std::to_string(c) + "_L" + std::to_string(layer);

                    // |xn - xs| <= slope_limit
                    m_model->addConstr(xn - xs <= slope_limit,
                                      "slope_ns_pos" + suffix);
                    m_model->addConstr(xs - xn <= slope_limit,
                                      "slope_ns_neg" + suffix);
                    constraint_count += 2;
                  }
                }
              }
            }
          }

          // --- E-W Constraint (Horizontal Traversal) ---
          GridEdge *west = edge_system.getVerticalEdge(layer, r, c);
          GridEdge *east = edge_system.getVerticalEdge(layer, r, c + 1);

          // Get the horizontal edge to determine the limit (Width of the grid)
          GridEdge *south_for_limit =
              edge_system.getHorizontalEdge(layer, r, c);

          if (west && east && south_for_limit) {
            double width =
                south_for_limit
                    ->length; // Limit for E-W traversal (vertical displacement)
            const auto *w_nets = m_sg.getOrderedNetsOnEdge(west);
            const auto *e_nets = m_sg.getOrderedNetsOnEdge(east);

            if (w_nets && e_nets && !w_nets->net_ids.empty() &&
                !e_nets->net_ids.empty()) {
              for (int net_id : w_nets->net_ids) {
                // Check if net traverses from West to East
                if (std::find(e_nets->net_ids.begin(), e_nets->net_ids.end(),
                              net_id) != e_nets->net_ids.end()) {
                  double slope_limit = width;
                  const NetPathTypeInGrid path_type = m_sg.queryNetPathTypeInGrid(
                      net_id, chiplet_idx, GridCoord(r, c));
                  // L_TO_R / R_TO_L use axis-diag-axis in segment generation.
                  // To guarantee both axis segments can each keep >= min_axis_len,
                  // require |y_e - y_w| <= width - 2*min_axis_len.
                  if (path_type == NetPathTypeInGrid::L_TO_R ||
                      path_type == NetPathTypeInGrid::R_TO_L) {
                    slope_limit = std::max(0.0, width - 2.0 * min_axis_len);
                    if (m_options.debug_mode) {
                      m_debug_log << "[GridInternal] EW tighten net=" << net_id
                                  << " label=" << m_db.getNetDebugLabel(net_id)
                                  << " c=" << chiplet_idx << " g=(" << r << ","
                                  << c << ") L" << layer
                                  << " width=" << width
                                  << " limit=" << slope_limit << std::endl;
                    }
                  }

                  // Check if variables exist
                  if (m_x_vars.count(chiplet_idx) &&
                      m_x_vars.at(chiplet_idx).count(west->coord) &&
                      m_x_vars.at(chiplet_idx).at(west->coord).count(net_id) &&
                      m_x_vars.at(chiplet_idx).count(east->coord) &&
                      m_x_vars.at(chiplet_idx).at(east->coord).count(net_id)) {

                    MDOVar xw =
                        m_x_vars.at(chiplet_idx).at(west->coord).at(net_id);
                    MDOVar xe =
                        m_x_vars.at(chiplet_idx).at(east->coord).at(net_id);

                    std::string suffix =
                        "_" + std::to_string(net_id) + "_c" +
                        std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                        "_" + std::to_string(c) + "_L" + std::to_string(layer);

                    // |xe - xw| <= slope_limit
                    m_model->addConstr(xe - xw <= slope_limit,
                                      "slope_ew_pos" + suffix);
                    m_model->addConstr(xw - xe <= slope_limit,
                                      "slope_ew_neg" + suffix);
                    constraint_count += 2;
                  }
                }
              }
            }
          }
        }
      }
    }
  }

  std::cout << "  Added " << constraint_count
            << " grid internal slope constraints" << std::endl;
}

double CoordinateSolver::getSpacingSaturationDistance() const {
  const double min_pitch =
      std::max(1.0, static_cast<double>(m_db.tech_params.min_pitch));
  const double factor = std::max(3.0, m_params.spacing_saturation_factor);
  return min_pitch * factor;
}

double
CoordinateSolver::getOrthogonalGridExtent(const GridEdge *edge,
                                          const GridCoord &grid_coord) const {
  if (!edge) {
    return 0.0;
  }

  auto &edge_system = m_sg.getGridEdgeSystem(edge->chiplet_idx);
  if (edge->isHorizontal()) {
    GridEdge *orthogonal = edge_system.getVerticalEdge(
        edge->layer, grid_coord.row, grid_coord.col);
    if (!orthogonal) {
      orthogonal = edge_system.getVerticalEdge(edge->layer, grid_coord.row,
                                               grid_coord.col + 1);
    }
    return orthogonal ? orthogonal->length : 0.0;
  }

  GridEdge *orthogonal = edge_system.getHorizontalEdge(
      edge->layer, grid_coord.row, grid_coord.col);
  if (!orthogonal) {
    orthogonal = edge_system.getHorizontalEdge(edge->layer, grid_coord.row + 1,
                                               grid_coord.col);
  }
  return orthogonal ? orthogonal->length : 0.0;
}

bool CoordinateSolver::getCornerStartOwnViaCoord(const GridEdge *edge,
                                                 int net_id,
                                                 bool is_start_endpoint,
                                                 double &coord) const {
  if (!edge) {
    return false;
  }

  auto match_grid = [&](const GridCoord &grid_coord,
                        Direction edge_dir) -> bool {
    const NetPathTypeInGrid path_type =
        m_sg.queryNetPathTypeInGrid(net_id, edge->chiplet_idx, grid_coord);
    switch (path_type) {
    case NetPathTypeInGrid::UL_TO_R:
      if (edge_dir == Direction::UP && is_start_endpoint) {
        coord = 0.0;
        return true;
      }
      return false;
    case NetPathTypeInGrid::UR_TO_L:
      if (edge_dir == Direction::UP && !is_start_endpoint) {
        coord = edge->length;
        return true;
      }
      return false;
    case NetPathTypeInGrid::UL_TO_D:
      if (edge_dir == Direction::LEFT && !is_start_endpoint) {
        coord = edge->length;
        return true;
      }
      return false;
    case NetPathTypeInGrid::UR_TO_D:
      if (edge_dir == Direction::RIGHT && !is_start_endpoint) {
        coord = edge->length;
        return true;
      }
      return false;
    default:
      return false;
    }
  };

  if (edge->isHorizontal()) {
    return match_grid(edge->left_or_up_grid, Direction::DOWN) ||
           match_grid(edge->right_or_down_grid, Direction::UP);
  }
  return match_grid(edge->left_or_up_grid, Direction::RIGHT) ||
         match_grid(edge->right_or_down_grid, Direction::LEFT);
}

double CoordinateSolver::getOwnViaAnchorCoord(const GridEdge *edge, int net_id,
                                              bool is_start_endpoint) const {
  if (!edge) {
    return 0.0;
  }

  double coord = is_start_endpoint ? 0.0 : edge->length;
  getCornerStartOwnViaCoord(edge, net_id, is_start_endpoint, coord);
  return coord;
}

bool CoordinateSolver::endpointHasForeignViaForPair(const GridEdge *edge,
                                                    bool is_start_endpoint,
                                                    int net1_id,
                                                    int net2_id) const {
  if (!edge) {
    return false;
  }

  const auto endpoint_vias = m_sg.getEdgeEndpointVias(edge, edge->layer);
  const auto &via_ids =
      is_start_endpoint ? endpoint_vias.first : endpoint_vias.second;
  const auto &segment_solution = m_sg.getSegmentSolution();
  for (int via_id : via_ids) {
    if (via_id < 0 ||
        via_id >= static_cast<int>(segment_solution.vias.size())) {
      continue;
    }
    const int via_net_id = segment_solution.vias[via_id].net_id;
    if (via_net_id != net1_id && via_net_id != net2_id) {
      return true;
    }
  }
  return false;
}

void CoordinateSolver::addCrosstalkConstraints() {
  std::cout << "  - Adding crosstalk constraints..." << std::endl;

  generateBreakpoints(m_params.pwl_breakpoints);

  int substituted_gap_count = 0;
  int pwl_constraint_count = 0;
  int crosstalk_constraint_count = 0;
  const double l_min =
      std::min(std::min(m_db.module_dims.module1.physical_params.v_bump_pitch,
                        m_db.module_dims.module1.physical_params.h_bump_pitch),
               std::min(m_db.module_dims.module2.physical_params.v_bump_pitch,
                        m_db.module_dims.module2.physical_params.h_bump_pitch));
  m_witness_coeffs.clear();
  m_witness_avg_coeff = 1.0;
  for (auto &pair_entry : m_pair_witness_summaries) {
    for (auto &chiplet_entry : pair_entry.second) {
      chiplet_entry.second.coeff_sum = 0.0;
    }
  }

  int positive_owner_count = 0;
  int positive_physical_witness_count = 0;
  double coeff_sum = 0.0;
  for (const auto &witness : m_crosstalk_witnesses) {
    const int witness_id = witness.witness_id;
    const double coeff =
        (l_min > 1e-9) ? witness.parallel_length / l_min : 0.0;
    m_witness_coeffs[witness_id] = coeff;
    auto &summary =
        m_pair_witness_summaries[witness.pair_key][witness.chiplet_idx];
    summary.coeff_sum += coeff;
    if (coeff > 1e-9) {
      coeff_sum += coeff;
      ++positive_owner_count;
      positive_physical_witness_count +=
          std::max(1, witness.physical_witness_count);
    }

    const std::string suffix =
        "_w" + std::to_string(witness_id) + "_p" +
        std::to_string(witness.pair_key.first) + "_" +
        std::to_string(witness.pair_key.second) + "_c" +
        std::to_string(witness.chiplet_idx) + "_" +
        crosstalkWitnessKindName(witness.source_kind);

    const MDOVar &y_var = m_witness_y_vars.at(witness_id);
    const MDOLinExpr gap_expr = buildWitnessGapExpr(witness);
    std::vector<double> witness_breakpoints_p;
    std::vector<double> witness_breakpoints_f;
    int num_breakpoints = m_params.pwl_breakpoints;
    if (num_breakpoints < 2) {
      num_breakpoints = 2;
    }
    generateBreakpointsForMinGap(getWitnessMinGap(witness), num_breakpoints,
                                 witness_breakpoints_p, witness_breakpoints_f);

    for (size_t k = 1; k < witness_breakpoints_p.size(); ++k) {
      const double lo_p = witness_breakpoints_p[k - 1];
      const double hi_p = witness_breakpoints_p[k];
      const double span = hi_p - lo_p;
      if (span <= 1e-9) {
        continue;
      }
      const double lo_f = witness_breakpoints_f[k - 1];
      const double hi_f = witness_breakpoints_f[k];
      const double slope = (hi_f - lo_f) / span;
      const double intercept = lo_f - slope * lo_p;
      m_model->addConstr(y_var >= slope * gap_expr + intercept,
                        "pwl_epigraph_" + std::to_string(k - 1) + suffix);
      ++pwl_constraint_count;
    }
    ++substituted_gap_count;
  }

  if (positive_physical_witness_count > 0) {
    m_witness_avg_coeff = coeff_sum / positive_physical_witness_count;
  }

  for (const auto &net : m_db.nets) {
    const int net_id = net.id;
    auto witness_ids_it = m_net_to_witness_ids.find(net_id);
    if (witness_ids_it == m_net_to_witness_ids.end()) {
      continue;
    }

    std::map<int, MDOLinExpr> xt_expr_by_layer;
    std::set<int> layers_with_coupling;
    std::set<int> unique_witness_ids(witness_ids_it->second.begin(),
                                     witness_ids_it->second.end());
    for (int witness_id : unique_witness_ids) {
      auto coeff_it = m_witness_coeffs.find(witness_id);
      if (coeff_it == m_witness_coeffs.end() || coeff_it->second <= 1e-9) {
        continue;
      }
      const int layer = getWitnessLayer(m_crosstalk_witnesses.at(witness_id));
      xt_expr_by_layer[layer] +=
          coeff_it->second * m_witness_y_vars.at(witness_id);
      layers_with_coupling.insert(layer);
    }

    for (int layer : layers_with_coupling) {
      auto worst_it = m_layer_worst_xt_vars.find(layer);
      if (worst_it == m_layer_worst_xt_vars.end()) {
        throw std::runtime_error("Missing layer worst-XT variable for layer " +
                                 std::to_string(layer));
      }
      m_model->addConstr(xt_expr_by_layer.at(layer) <= worst_it->second,
                         "xt_max_net_" + std::to_string(net_id) + "_L" +
                             std::to_string(layer));
      ++crosstalk_constraint_count;
    }
  }

  std::cout << "  Added 0 witness gap constraints, " << pwl_constraint_count
            << " PWL constraints and " << crosstalk_constraint_count
            << " crosstalk constraints" << std::endl;
  std::cout << "  Eliminated " << substituted_gap_count
            << " witness g variables by substituting gap_expr into PWL rows"
            << std::endl;
  std::cout << "  PWL encoding=convex_epigraph_gap_substitution, binary vars=0, "
               "g vars=0, rows per witness="
            << std::max(1, std::max(2, m_params.pwl_breakpoints) - 1)
            << std::endl;
  std::cout << "  Witness coeff coverage: " << positive_owner_count
            << " positive owners / " << m_crosstalk_witnesses.size()
            << " owners, " << positive_physical_witness_count
            << " positive physical witnesses / "
            << std::max(m_raw_crosstalk_witness_count,
                        static_cast<int>(m_crosstalk_witnesses.size()))
            << ", avg coeff = " << m_witness_avg_coeff << std::endl;
  std::cout << "  PWL placement="
            << (m_params.pwl_log_spacing ? "geometric" : "curvature")
            << ", points=" << m_pwl_breakpoints_p.size() << std::endl;
  std::cout << "  PWL breakpoints: effective spacing g = [";
  for (size_t i = 0; i < m_pwl_breakpoints_p.size(); ++i) {
    std::cout << m_pwl_breakpoints_p[i];
    if (i < m_pwl_breakpoints_p.size() - 1)
      std::cout << ", ";
  }
  std::cout << "], alpha="
            << sanitizeCrosstalkSpacingExponent(
                   m_params.crosstalk_spacing_exponent)
            << std::endl;
  std::cout << "  Foreign-via min gaps: C1="
            << getForeignViaWitnessMinGap(1)
            << ", C2=" << getForeignViaWitnessMinGap(2) << std::endl;
}

void CoordinateSolver::generateBreakpoints(int num_breakpoints) {
  m_pwl_breakpoints_p.clear();
  m_pwl_breakpoints_f.clear();

  if (num_breakpoints < 2) {
    num_breakpoints = 2; // Need at least a start and end point
  }

  generateBreakpointsForMinGap(m_db.tech_params.min_pitch, num_breakpoints,
                               m_pwl_breakpoints_p, m_pwl_breakpoints_f);
}

void CoordinateSolver::generateBreakpointsForMinGap(
    double min_gap, int num_breakpoints, std::vector<double> &breakpoints_p,
    std::vector<double> &breakpoints_f) const {
  breakpoints_p.clear();
  breakpoints_f.clear();

  if (num_breakpoints < 2) {
    num_breakpoints = 2;
  }

  const double global_min_pitch =
      std::max(1.0, static_cast<double>(m_db.tech_params.min_pitch));
  const double min_p = std::max(1e-6, min_gap);
  double max_p = std::max(getSpacingSaturationDistance(), min_p);
  if (max_p <= min_p + 1e-6) {
    max_p = min_p + 1.0;
  }

  placePwlBreakpoints(min_p, max_p, num_breakpoints,
                      m_params.crosstalk_spacing_exponent,
                      m_params.pwl_log_spacing, breakpoints_p);

  const double exponent = sanitizeCrosstalkSpacingExponent(
      m_params.crosstalk_spacing_exponent);
  for (double p : breakpoints_p) {
    breakpoints_f.push_back(
        crosstalkSpacingPenalty(global_min_pitch, p, exponent));
  }
}

double CoordinateSolver::getChipletViaDiameter(int chiplet_idx) const {
  return 2.0 *
         static_cast<double>(
             m_db.module_dims.module(chiplet_idx).physical_params.via_radius);
}

double CoordinateSolver::getForeignViaWitnessMinGap(int chiplet_idx) const {
  const double min_gap = static_cast<double>(m_db.tech_params.via_segment_gap);
  if (min_gap <= 0.0) {
    std::ostringstream oss;
    oss << "Foreign-via witness contract conflict on chiplet " << chiplet_idx
        << ": via_segment_gap=" << m_db.tech_params.via_segment_gap
        << " must be positive, got g_min_via=" << min_gap;
    throw std::runtime_error(oss.str());
  }
  return min_gap;
}

double CoordinateSolver::getWitnessMinGap(
    const CrosstalkWitnessSpec &witness) const {
  switch (witness.source_kind) {
  case CrosstalkWitnessSourceKind::SAME_EDGE_EXACT:
  case CrosstalkWitnessSourceKind::CROSS_EDGE_EXACT:
    return static_cast<double>(m_db.tech_params.min_pitch);
  case CrosstalkWitnessSourceKind::FOREIGN_VIA_EXACT:
    return getForeignViaWitnessMinGap(witness.chiplet_idx);
  default:
    throw std::runtime_error("Unsupported witness source kind for min gap");
  }
}

bool CoordinateSolver::fitUniformSpacingTargets() {
  MDOLinExpr total_deviation = 0;
  int gap_count = 0;
  int modeled_edge_count = 0;
  const double pitch = m_db.tech_params.min_pitch;
  for (const auto &[chiplet, edge_vars] : m_x_vars) {
    for (const auto &[edge_coord, net_vars] : edge_vars) {
      if (net_vars.size() < 2) {
        continue;
      }
      const auto *edge = m_sg.getGridEdgeSystem(chiplet).getEdge(edge_coord);
      const auto *order = edge ? m_sg.getOrderedNetsOnEdge(edge) : nullptr;
      if (!edge || edge->length <= 0 || !order || order->net_ids.size() < 2) {
        continue;
      }
      const auto &net_ids = order->net_ids;
      const double free_length = std::max(
          0.0, edge->length - pitch * static_cast<double>(net_ids.size() - 1));
      const double target_slack = free_length / (net_ids.size() + 1);
      auto add_deviation = [&](const MDOLinExpr &gap, double target) {
        const std::string name = "uniform_deviation_" + std::to_string(gap_count++);
        const auto deviation =
            m_model->addVar(0, MDO_INFINITY, 0, MDO_CONTINUOUS, name);
        m_model->addConstr(deviation >= gap - target, name + "_upper");
        m_model->addConstr(deviation >= target - gap, name + "_lower");
        total_deviation += (1.0 / edge->length) * deviation;
      };
      const int previous_gap_count = gap_count;
      for (size_t i = 1; i < net_ids.size(); ++i) {
        const auto left = net_vars.find(net_ids[i - 1]);
        const auto right = net_vars.find(net_ids[i]);
        if (left != net_vars.end() && right != net_vars.end()) {
          add_deviation(right->second - left->second, pitch + target_slack);
        }
      }
      if (gap_count == previous_gap_count) {
        continue;
      }
      ++modeled_edge_count;
      const auto first = net_vars.find(net_ids.front());
      if (first != net_vars.end()) {
        add_deviation(first->second, target_slack);
      }
      const auto last = net_vars.find(net_ids.back());
      if (last != net_vars.end()) {
        add_deviation(edge->length - last->second, target_slack);
      }
    }
  }
  if (gap_count == 0) {
    std::cout << "[CoordinateSolver] Uniform spacing has no multi-net edges."
              << std::endl;
    return true;
  }
  m_model->setObjective(total_deviation, MDO_MINIMIZE);
  m_model->optimize();
  const int status = m_model->get(MDO_IntAttr_Status);
  if (status != MDO_OPTIMAL && status != MDO_SUB_OPTIMAL) {
    std::cerr << "[CoordinateSolver] Uniform spacing solve failed, status="
              << status << std::endl;
    return false;
  }
  const double deviation = m_model->get(MDO_DoubleAttr_ObjVal);
  m_model->addConstr(total_deviation <= std::max(0.0, deviation) + 1e-7,
                     "uniform_spacing_deviation_limit");
  std::cout << "[CoordinateSolver] Uniform spacing gaps=" << gap_count
            << ", modeled_edges=" << modeled_edge_count
            << ", normalized_deviation=" << deviation
            << ", status=" << status << std::endl;
  return true;
}

void CoordinateSolver::setObjective(int stage) {
  MDOLinExpr objective_expr;
  bool has_jog_active_owner = false;

  if (stage == 1) {
    objective_expr += buildUnweightedJogExpr(&has_jog_active_owner);
  } else {
    const MDOLinExpr jog_expr = buildRawJogExpr(&has_jog_active_owner);
    bool has_xt_sum_owner = false;
    const MDOLinExpr xt_sum_expr = buildRawXtSumExpr(&has_xt_sum_owner);

    if (has_jog_active_owner && m_stage2_objective_state.jog_stage1 > 1e-9) {
      objective_expr +=
          (m_params.jog_weight / m_stage2_objective_state.jog_stage1) * jog_expr;
    }

    if (has_xt_sum_owner && m_stage2_objective_state.xt_sum_stage1 > 1e-9) {
      objective_expr +=
          (m_params.crosstalk_weight / m_stage2_objective_state.xt_sum_stage1) *
          xt_sum_expr;
    }

    if (m_stage2_objective_state.has_worst_xt_owner &&
        m_stage2_objective_state.worst_xt_stage1 > 1e-9) {
      MDOLinExpr layer_worst_xt_sum_expr;
      for (const auto &entry : m_layer_worst_xt_vars) {
        layer_worst_xt_sum_expr += entry.second;
      }
      objective_expr +=
          (m_params.worst_xt_weight /
           m_stage2_objective_state.worst_xt_stage1) *
          layer_worst_xt_sum_expr;
    }

  }
  m_model->setObjective(objective_expr, MDO_MINIMIZE);
}

double CoordinateSolver::getRequiredEdgeGap(const GridEdge *edge, int net1_id,
                                            int net2_id) const {
  const double base_gap = static_cast<double>(m_db.tech_params.min_pitch);
  return getProjectedEdgeGap(edge, net1_id, net2_id, base_gap);
}

double CoordinateSolver::getProjectedEdgeGap(const GridEdge *edge, int net1_id,
                                             int net2_id,
                                             double base_gap) const {
  (void)edge;
  (void)net1_id;
  (void)net2_id;
  return base_gap;
}

bool CoordinateSolver::projectDetailedRealization() {
  m_realized_x_values.clear();
  if (m_target_x_values.empty()) {
    return true;
  }

  try {
    MDOModel proj_model(m_env);
    silenceMindoptConsole(proj_model);
    if (m_options.milp_threads > 0) {
      proj_model.set(MDO_IntParam_NumThreads,
                     std::max(1, m_options.milp_threads));
    }

    XVarStore proj_x_vars;
    XVarStore proj_abs_vars;
    MDOLinExpr objective_expr;
    struct DiffEdge {
      int from = -1;
      int to = -1;
      double weight = 0.0;
      std::string name;
    };
    struct SumConstraint {
      int first = -1;
      int second = -1;
      double upper = 0.0;
      std::string name;
    };
    std::map<std::tuple<int, GridEdgeCoord, int>, int> diff_var_indices;
    std::vector<std::tuple<int, GridEdgeCoord, int>> diff_var_keys;
    std::vector<DiffEdge> diff_edges;
    std::vector<SumConstraint> sum_constraints;
    int deviation_constraint_count = 0;
    int spacing_constraint_count = 0;
    int endpoint_constraint_count = 0;
    int grid_constraint_count = 0;
    int diag_certificate_constraint_count = 0;
    std::vector<MDOConstr> corner_via_diag_constrs;

    auto get_proj_var =
        [&](int chiplet_idx, const GridEdgeCoord &edge_coord,
            int net_id) -> MDOVar * {
      auto chiplet_it = proj_x_vars.find(chiplet_idx);
      if (chiplet_it == proj_x_vars.end()) {
        return nullptr;
      }
      auto edge_it = chiplet_it->second.find(edge_coord);
      if (edge_it == chiplet_it->second.end()) {
        return nullptr;
      }
      auto net_it = edge_it->second.find(net_id);
      if (net_it == edge_it->second.end()) {
        return nullptr;
      }
      return &net_it->second;
    };
    auto get_diff_index =
        [&](int chiplet_idx, const GridEdgeCoord &edge_coord,
            int net_id) -> int {
      const auto key = std::make_tuple(chiplet_idx, edge_coord, net_id);
      auto it = diff_var_indices.find(key);
      if (it != diff_var_indices.end()) {
        return it->second;
      }
      const int new_idx = static_cast<int>(diff_var_keys.size());
      diff_var_indices.emplace(key, new_idx);
      diff_var_keys.push_back(key);
      return new_idx;
    };
    auto add_diff_le = [&](int lhs_idx, int rhs_idx, double bound,
                           const std::string &name) {
      diff_edges.push_back({rhs_idx, lhs_idx, bound, name});
    };
    auto add_diff_ge = [&](int lhs_idx, int rhs_idx, double bound,
                           const std::string &name) {
      add_diff_le(rhs_idx, lhs_idx, -bound, name);
    };
    auto add_diff_upper_bound = [&](int idx, double upper,
                                    const std::string &name) {
      diff_edges.push_back({-1, idx, upper, name});
    };
    auto add_diff_lower_bound = [&](int idx, double lower,
                                    const std::string &name) {
      diff_edges.push_back({idx, -1, -lower, name});
    };
    auto commit_realized_solution = [&](const std::vector<double> &values) {
      double total_shift = 0.0;
      double max_shift = 0.0;
      for (size_t i = 0; i < diff_var_keys.size(); ++i) {
        const auto &[chiplet_idx, edge_coord, net_id] = diff_var_keys[i];
        const double value = values[i];
        const double target =
            m_target_x_values.at(chiplet_idx).at(edge_coord).at(net_id);
        const double shift = std::abs(value - target);
        total_shift += shift;
        max_shift = std::max(max_shift, shift);
        m_realized_x_values[chiplet_idx][edge_coord][net_id] = value;
      }
      std::cout << "[CoordinateSolver] Realization projection complete. "
                << "deviation constraints=" << deviation_constraint_count
                << ", spacing constraints=" << spacing_constraint_count
                << ", endpoint constraints=" << endpoint_constraint_count
                << ", grid constraints=" << grid_constraint_count
                << ", diag certificate constraints="
                << diag_certificate_constraint_count
                << ", total_shift=" << total_shift
                << ", max_shift=" << max_shift << std::endl;
      if (m_options.debug_mode) {
        m_debug_log << "[CoordinateSolver] Realization projection: total_shift="
                    << total_shift << " max_shift=" << max_shift
                    << std::endl;
      }
    };

    for (const auto &chiplet_pair : m_target_x_values) {
      const int chiplet_idx = chiplet_pair.first;
      auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
      for (const auto &edge_pair : chiplet_pair.second) {
        const auto &edge_coord = edge_pair.first;
        GridEdge *edge = edge_system.getEdge(edge_coord);
        if (!edge) {
          continue;
        }
        for (const auto &net_pair : edge_pair.second) {
          const int net_id = net_pair.first;
          const double x_target = net_pair.second;
          const std::string suffix =
              "_n" + std::to_string(net_id) + "_c" +
              std::to_string(chiplet_idx) + "_e_" +
              std::to_string(edge_coord.row) + "_" +
              std::to_string(edge_coord.col) +
              (edge_coord.type == GridEdgeType::HORIZONTAL ? "_H" : "_V") +
              "_L" + std::to_string(edge_coord.layer);

          proj_x_vars[chiplet_idx][edge_coord][net_id] = proj_model.addVar(
              0.0, edge->length, 0.0, MDO_CONTINUOUS, "x_real" + suffix);
          const int diff_idx = get_diff_index(chiplet_idx, edge_coord, net_id);
          add_diff_lower_bound(diff_idx, 0.0, "lb" + suffix);
          add_diff_upper_bound(diff_idx, edge->length, "ub" + suffix);
          proj_abs_vars[chiplet_idx][edge_coord][net_id] = proj_model.addVar(
              0.0, MDO_INFINITY, 0.0, MDO_CONTINUOUS, "x_dev" + suffix);

          MDOVar &x_var = proj_x_vars[chiplet_idx][edge_coord][net_id];
          MDOVar &dev_var = proj_abs_vars[chiplet_idx][edge_coord][net_id];
          proj_model.addConstr(x_var - x_target <= dev_var, "dev_pos" + suffix);
          proj_model.addConstr(x_target - x_var <= dev_var, "dev_neg" + suffix);
          objective_expr += dev_var;
          deviation_constraint_count += 2;
        }
      }
    }

    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      for (int layer = 0; layer < m_db.tech_params.num_layers; ++layer) {
        processEdgesOfType(
            chiplet_idx, layer, GridEdgeType::HORIZONTAL, [&](GridEdge *edge) {
              const auto *ordered_nets = m_sg.getOrderedNetsOnEdge(edge);
              if (!ordered_nets || ordered_nets->net_ids.size() < 2) {
                return;
              }
              for (size_t i = 0; i + 1 < ordered_nets->net_ids.size(); ++i) {
                const int net1 = ordered_nets->net_ids[i];
                const int net2 = ordered_nets->net_ids[i + 1];
                MDOVar *x1 = get_proj_var(chiplet_idx, edge->coord, net1);
                MDOVar *x2 = get_proj_var(chiplet_idx, edge->coord, net2);
                if (!x1 || !x2) {
                  continue;
                }
                // Straight segments keep the edge-axis min_pitch rule. Diagonal
                // clearance is certified separately inside each grid.
                const double gap = getProjectedEdgeGap(
                    edge, net1, net2,
                    static_cast<double>(m_db.tech_params.min_pitch));

                const std::string name =
                    "real_pitch_" + std::to_string(net1) + "_" +
                    std::to_string(net2) + "_c" + std::to_string(chiplet_idx) +
                    "_e" + std::to_string(edge->coord.row) + "_" +
                    std::to_string(edge->coord.col) +
                    (edge->coord.type == GridEdgeType::HORIZONTAL ? "_H" : "_V") +
                    "_L" + std::to_string(layer);
                proj_model.addConstr(*x2 - *x1 >= gap, name);
                add_diff_ge(get_diff_index(chiplet_idx, edge->coord, net2),
                            get_diff_index(chiplet_idx, edge->coord, net1), gap,
                            name);
                ++spacing_constraint_count;
              }
            });

        processEdgesOfType(
            chiplet_idx, layer, GridEdgeType::VERTICAL, [&](GridEdge *edge) {
              const auto *ordered_nets = m_sg.getOrderedNetsOnEdge(edge);
              if (!ordered_nets || ordered_nets->net_ids.size() < 2) {
                return;
              }
              for (size_t i = 0; i + 1 < ordered_nets->net_ids.size(); ++i) {
                const int net1 = ordered_nets->net_ids[i];
                const int net2 = ordered_nets->net_ids[i + 1];
                MDOVar *x1 = get_proj_var(chiplet_idx, edge->coord, net1);
                MDOVar *x2 = get_proj_var(chiplet_idx, edge->coord, net2);
                if (!x1 || !x2) {
                  continue;
                }
                const double gap = getProjectedEdgeGap(
                    edge, net1, net2,
                    static_cast<double>(m_db.tech_params.min_pitch));

                const std::string name =
                    "real_pitch_" + std::to_string(net1) + "_" +
                    std::to_string(net2) + "_c" + std::to_string(chiplet_idx) +
                    "_e" + std::to_string(edge->coord.row) + "_" +
                    std::to_string(edge->coord.col) +
                    (edge->coord.type == GridEdgeType::HORIZONTAL ? "_H" : "_V") +
                    "_L" + std::to_string(layer);
                proj_model.addConstr(*x2 - *x1 >= gap, name);
                add_diff_ge(get_diff_index(chiplet_idx, edge->coord, net2),
                            get_diff_index(chiplet_idx, edge->coord, net1), gap,
                            name);
                ++spacing_constraint_count;
              }
            });
      }
    }

    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
      for (int layer = 0; layer < m_db.tech_params.num_layers; ++layer) {
        auto add_endpoint_constraints = [&](GridEdge *edge) {
          const auto *ordered_nets_info = m_sg.getOrderedNetsOnEdge(edge);
          if (!ordered_nets_info || ordered_nets_info->net_ids.empty()) {
            return;
          }

          const int first_net = ordered_nets_info->net_ids.front();
          const int last_net = ordered_nets_info->net_ids.back();
          const std::string edge_type_str =
              (edge->coord.type == GridEdgeType::HORIZONTAL) ? "H" : "V";

          auto add_single_endpoint = [&](bool is_start) {
            const int current_net = is_start ? first_net : last_net;
            MDOVar *x_cur = get_proj_var(chiplet_idx, edge->coord, current_net);
            if (!x_cur) {
              return;
            }

            const auto endpoint_vias = m_sg.getEdgeEndpointVias(edge, layer);
            const auto &via_ids =
                is_start ? endpoint_vias.first : endpoint_vias.second;
            bool has_own_via = false;
            bool has_foreign_via = false;
            const auto &segment_solution = m_sg.getSegmentSolution();
            const double foreign_via_clearance =
                m_sg.getForeignViaClearanceOnEdge(edge, current_net);
            for (int via_id : via_ids) {
              if (via_id < 0 || via_id >= (int)segment_solution.vias.size()) {
                continue;
              }
              const int via_net_id = segment_solution.vias[via_id].net_id;
              if (via_net_id == current_net) {
                has_own_via = true;
              } else {
                has_foreign_via = true;
              }
            }

            const std::string suffix =
                "_" + std::to_string(current_net) + "_c" +
                std::to_string(chiplet_idx) + "_e" +
                std::to_string(edge->coord.row) + "_" +
                std::to_string(edge->coord.col) + "_" + edge_type_str + "_L" +
                std::to_string(layer);

            if (has_own_via || has_foreign_via) {
              const int cur_idx =
                  get_diff_index(chiplet_idx, edge->coord, current_net);
              const double own_via_coord =
                  getOwnViaAnchorCoord(edge, current_net, is_start);
              if (is_start) {
                if (has_own_via && !has_foreign_via) {
                  proj_model.addConstr(*x_cur == own_via_coord,
                                       "real_ep_start_own_via" + suffix);
                  add_diff_upper_bound(cur_idx, own_via_coord,
                                       "real_ep_start_own_via_ub" + suffix);
                  add_diff_lower_bound(cur_idx, own_via_coord,
                                       "real_ep_start_own_via_lb" + suffix);
                } else {
                  proj_model.addConstr(*x_cur >= foreign_via_clearance,
                                       "real_ep_start_adj_via" + suffix);
                  add_diff_lower_bound(cur_idx, foreign_via_clearance,
                                       "real_ep_start_adj_via" + suffix);
                }
              } else {
                if (has_own_via && !has_foreign_via) {
                  proj_model.addConstr(*x_cur == own_via_coord,
                                       "real_ep_end_own_via" + suffix);
                  add_diff_upper_bound(cur_idx, own_via_coord,
                                       "real_ep_end_own_via_ub" + suffix);
                  add_diff_lower_bound(cur_idx, own_via_coord,
                                       "real_ep_end_own_via_lb" + suffix);
                } else {
                  proj_model.addConstr(
                      *x_cur <= edge->length - foreign_via_clearance,
                      "real_ep_end_adj_via" + suffix);
                  add_diff_upper_bound(cur_idx,
                                       edge->length - foreign_via_clearance,
                                       "real_ep_end_adj_via" + suffix);
                }
              }
              ++endpoint_constraint_count;
              if (has_foreign_via) {
                return;
              }
            }

            GridEdge *adj_edge = is_start
                                     ? edge_system.getLeftAdjacentEdge(edge)
                                     : edge_system.getRightAdjacentEdge(edge);
            if (!adj_edge) {
              return;
            }
            const auto *adj_nets_info = m_sg.getOrderedNetsOnEdge(adj_edge);
            if (!adj_nets_info || adj_nets_info->net_ids.empty()) {
              return;
            }

            const int adj_net = is_start ? adj_nets_info->net_ids.back()
                                         : adj_nets_info->net_ids.front();
            MDOVar *x_adj = get_proj_var(chiplet_idx, adj_edge->coord, adj_net);
            if (!x_adj) {
              return;
            }

            double gap = static_cast<double>(m_db.tech_params.min_pitch);

            const std::string name =
                "real_ep_" + std::string(is_start ? "start" : "end") + "_" +
                std::to_string(current_net) + "_" + std::to_string(adj_net) +
                "_c" + std::to_string(chiplet_idx) + "_e" +
                std::to_string(edge->coord.row) + "_" +
                std::to_string(edge->coord.col) + "_" + edge_type_str + "_L" +
                std::to_string(layer);
            if (is_start) {
              proj_model.addConstr(*x_cur + (adj_edge->length - *x_adj) >= gap,
                                   name);
              add_diff_ge(get_diff_index(chiplet_idx, edge->coord, current_net),
                          get_diff_index(chiplet_idx, adj_edge->coord, adj_net),
                          gap - adj_edge->length, name);
            } else {
              proj_model.addConstr(*x_adj + (edge->length - *x_cur) >= gap,
                                   name);
              add_diff_ge(get_diff_index(chiplet_idx, adj_edge->coord, adj_net),
                          get_diff_index(chiplet_idx, edge->coord, current_net),
                          gap - edge->length, name);
            }
            ++endpoint_constraint_count;
          };

          add_single_endpoint(true);
          add_single_endpoint(false);
        };

        processEdgesOfType(chiplet_idx, layer, GridEdgeType::HORIZONTAL,
                           add_endpoint_constraints);
        processEdgesOfType(chiplet_idx, layer, GridEdgeType::VERTICAL,
                           add_endpoint_constraints);
      }
    }

    const double min_axis_len = terminalTurnAxisLen(m_db);
    const double min_turn_diag_proj = cornerStartDiagProjMin(m_db);
    const double terminal_turn_diag_proj = terminalTurnDiagProjMin(m_db);
    const double turn_corner_margin = min_axis_len + terminal_turn_diag_proj;
    // SegmentGenerator already lowers the live corner-start trailing-axis
    // floor into `request.min_straight_len = min_pitch / 2`. Projection
    // certificates must consume that live floor directly instead of halving it
    // again, or they keep a stale support region that detailed routing rejects.
    const double corner_start_trailing_axis_len = getCornerStartTrailingAxisLen();
    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
      const int num_rows = edge_system.num_v_edge_rows;
      const int num_cols = edge_system.num_h_edge_cols;

      for (int layer = 0; layer < m_db.tech_params.num_layers; ++layer) {
        for (int r = 0; r < num_rows; ++r) {
          for (int c = 0; c < num_cols; ++c) {
            const GridCoord gc(r, c);
            GridEdge *down = edge_system.getHorizontalEdge(layer, r, c);
            GridEdge *up = edge_system.getHorizontalEdge(layer, r + 1, c);
            GridEdge *left = edge_system.getVerticalEdge(layer, r, c);
            GridEdge *right = edge_system.getVerticalEdge(layer, r, c + 1);
            if (!down || !left) {
              continue;
            }
            // Per SegmentGenerator grid-edge wiring:
            // row r is this grid's DOWN boundary, row r+1 is its UP boundary.
            // Keep explicit physical-side aliases because the historical local
            // variable names are misleading.
            GridEdge *edge_u = up;
            GridEdge *edge_d = down;

            const double width = down->length;
            const double height = left->length;
            const auto *nets_in_grid = m_sg.queryNetsInGrid(chiplet_idx, gc, layer);
            if (!nets_in_grid) {
              continue;
            }

            for (int net_id : *nets_in_grid) {
              const NetPathTypeInGrid path_type =
                  m_sg.queryNetPathTypeInGrid(net_id, chiplet_idx, gc);

              auto add_abs_diff_limit = [&](GridEdge *edge_a, GridEdge *edge_b,
                                            double limit,
                                            const std::string &prefix) {
                if (!edge_a || !edge_b) {
                  return;
                }
                MDOVar *xa = get_proj_var(chiplet_idx, edge_a->coord, net_id);
                MDOVar *xb = get_proj_var(chiplet_idx, edge_b->coord, net_id);
                if (!xa || !xb) {
                  return;
                }
                const std::string suffix =
                    "_" + std::to_string(net_id) + "_c" +
                    std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                    "_" + std::to_string(c) + "_L" + std::to_string(layer);
                proj_model.addConstr(*xb - *xa <= limit,
                                     prefix + "_pos" + suffix);
                proj_model.addConstr(*xa - *xb <= limit,
                                     prefix + "_neg" + suffix);
                add_diff_le(get_diff_index(chiplet_idx, edge_b->coord, net_id),
                            get_diff_index(chiplet_idx, edge_a->coord, net_id),
                            limit, prefix + "_pos" + suffix);
                add_diff_le(get_diff_index(chiplet_idx, edge_a->coord, net_id),
                            get_diff_index(chiplet_idx, edge_b->coord, net_id),
                            limit, prefix + "_neg" + suffix);
                grid_constraint_count += 2;
              };

              auto add_upper_bound = [&](GridEdge *edge, double upper,
                                         const std::string &prefix) {
                if (!edge) {
                  return;
                }
                MDOVar *x = get_proj_var(chiplet_idx, edge->coord, net_id);
                if (!x) {
                  return;
                }
                const std::string suffix =
                    "_" + std::to_string(net_id) + "_c" +
                    std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                    "_" + std::to_string(c) + "_L" + std::to_string(layer);
                proj_model.addConstr(*x <= upper, prefix + suffix);
                add_diff_upper_bound(
                    get_diff_index(chiplet_idx, edge->coord, net_id), upper,
                    prefix + suffix);
                ++grid_constraint_count;
              };

              auto add_lower_bound = [&](GridEdge *edge, double lower,
                                         const std::string &prefix) {
                if (!edge) {
                  return;
                }
                MDOVar *x = get_proj_var(chiplet_idx, edge->coord, net_id);
                if (!x) {
                  return;
                }
                const std::string suffix =
                    "_" + std::to_string(net_id) + "_c" +
                    std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                    "_" + std::to_string(c) + "_L" + std::to_string(layer);
                proj_model.addConstr(*x >= lower, prefix + suffix);
                add_diff_lower_bound(
                    get_diff_index(chiplet_idx, edge->coord, net_id), lower,
                    prefix + suffix);
                ++grid_constraint_count;
              };

              auto add_sum_upper = [&](GridEdge *edge_a, GridEdge *edge_b,
                                       double upper,
                                       const std::string &prefix) {
                if (!edge_a || !edge_b) {
                  return;
                }
                MDOVar *xa = get_proj_var(chiplet_idx, edge_a->coord, net_id);
                MDOVar *xb = get_proj_var(chiplet_idx, edge_b->coord, net_id);
                if (!xa || !xb) {
                  return;
                }
                const std::string suffix =
                    "_" + std::to_string(net_id) + "_c" +
                    std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                    "_" + std::to_string(c) + "_L" + std::to_string(layer);
                proj_model.addConstr(*xa + *xb <= upper, prefix + suffix);
                sum_constraints.push_back(
                    {get_diff_index(chiplet_idx, edge_a->coord, net_id),
                     get_diff_index(chiplet_idx, edge_b->coord, net_id), upper,
                     prefix + suffix});
                ++grid_constraint_count;
              };

              auto add_affine_lower = [&](GridEdge *edge_a, double coeff_a,
                                          GridEdge *edge_b, double coeff_b,
                                          double lower,
                                          const std::string &prefix) {
                if (!edge_a || !edge_b) {
                  return;
                }
                MDOVar *xa = get_proj_var(chiplet_idx, edge_a->coord, net_id);
                MDOVar *xb = get_proj_var(chiplet_idx, edge_b->coord, net_id);
                if (!xa || !xb) {
                  return;
                }
                const std::string suffix =
                    "_" + std::to_string(net_id) + "_c" +
                    std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                    "_" + std::to_string(c) + "_L" + std::to_string(layer);
                proj_model.addConstr(coeff_a * (*xa) + coeff_b * (*xb) >= lower,
                                     prefix + suffix);
                if (std::abs(coeff_a + 1.0) <= 1e-9 &&
                    std::abs(coeff_b - 1.0) <= 1e-9) {
                  add_diff_ge(
                      get_diff_index(chiplet_idx, edge_b->coord, net_id),
                      get_diff_index(chiplet_idx, edge_a->coord, net_id),
                      lower, prefix + suffix);
                } else if (std::abs(coeff_a - 1.0) <= 1e-9 &&
                           std::abs(coeff_b + 1.0) <= 1e-9) {
                  add_diff_ge(
                      get_diff_index(chiplet_idx, edge_a->coord, net_id),
                      get_diff_index(chiplet_idx, edge_b->coord, net_id),
                      lower, prefix + suffix);
                }
                ++grid_constraint_count;
              };

              switch (path_type) {
              case NetPathTypeInGrid::U_TO_D:
                add_abs_diff_limit(
                    down, up, std::max(0.0, height - 2.0 * min_axis_len),
                    "real_ud_slope");
                break;
              case NetPathTypeInGrid::L_TO_R:
              case NetPathTypeInGrid::R_TO_L:
                add_abs_diff_limit(
                    left, right, std::max(0.0, width - 2.0 * min_axis_len),
                    "real_lr_slope");
                break;
              case NetPathTypeInGrid::L_TO_D:
                add_lower_bound(edge_d, turn_corner_margin, "real_ltd_xd_lo");
                add_lower_bound(left, turn_corner_margin, "real_ltd_v_lo");
                break;
              case NetPathTypeInGrid::R_TO_D:
                add_upper_bound(edge_d, width - turn_corner_margin,
                                "real_rtd_xd_hi");
                add_lower_bound(right, turn_corner_margin, "real_rtd_v_lo");
                break;
              default:
                break;
              }
            }

            struct DiagCertificateEntry {
              int net_id = -1;
              double order_key = 0.0;
              MDOVar c_var;
            };

            std::vector<DiagCertificateEntry> d_pos_entries;
            std::vector<DiagCertificateEntry> d_neg_entries;
            // Detailed-grid local diagonal variables are integer DBU values and
            // projection coordinates are rounded before detailed routing. Use
            // the integer line gap with a one-DBU guard so rounding cannot erase
            // a barely feasible continuous certificate.
            const double diag_line_gap =
                std::ceil(std::sqrt(2.0) *
                          static_cast<double>(m_db.tech_params.min_pitch)) +
                1.0;
            const double corner_via_clearance = static_cast<double>(
                m_db.module_dims.module(chiplet_idx).physical_params.via_radius +
                m_db.tech_params.via_segment_gap);
            const double corner_via_diag_gap =
                std::ceil(std::sqrt(2.0) * corner_via_clearance) + 1.0;
            const auto &segment_solution = m_sg.getSegmentSolution();
            auto has_foreign_via_at = [&](const std::vector<int> &via_ids,
                                          int net_id) -> bool {
              for (int via_id : via_ids) {
                if (via_id < 0 ||
                    via_id >= static_cast<int>(segment_solution.vias.size())) {
                  continue;
                }
                if (segment_solution.vias[via_id].net_id != net_id) {
                  return true;
                }
              }
              return false;
            };
            const auto up_corner_vias =
                edge_u ? m_sg.getEdgeEndpointVias(edge_u, layer)
                       : std::pair<std::vector<int>, std::vector<int>>{};
            const auto down_corner_vias =
                edge_d ? m_sg.getEdgeEndpointVias(edge_d, layer)
                       : std::pair<std::vector<int>, std::vector<int>>{};
            const double corner_start_diag_proj_guard =
                std::ceil(min_turn_diag_proj) + 1.0;
            const double terminal_turn_diag_proj_guard =
                std::ceil(terminal_turn_diag_proj) + 1.0;
            const double cert_bound =
                2.0 * (width + height +
                       static_cast<double>(m_db.tech_params.min_pitch));

            auto target_x = [&](const GridEdge *edge,
                                int net_id) -> std::optional<double> {
              if (!edge) {
                return std::nullopt;
              }
              auto chiplet_it = m_target_x_values.find(chiplet_idx);
              if (chiplet_it == m_target_x_values.end()) {
                return std::nullopt;
              }
              auto edge_it = chiplet_it->second.find(edge->coord);
              if (edge_it == chiplet_it->second.end()) {
                return std::nullopt;
              }
              auto net_it = edge_it->second.find(net_id);
              if (net_it == edge_it->second.end()) {
                return std::nullopt;
              }
              return net_it->second;
            };

            auto add_cert_lower = [&](const MDOVar &c_var,
                                      const MDOLinExpr &expr,
                                      const std::string &name) {
              proj_model.addConstr(c_var >= expr, name);
              ++diag_certificate_constraint_count;
            };
            auto add_cert_upper = [&](const MDOVar &c_var,
                                      const MDOLinExpr &expr,
                                      const std::string &name) {
              proj_model.addConstr(c_var <= expr, name);
              ++diag_certificate_constraint_count;
            };
            auto add_corner_via_cert_lower = [&](const MDOVar &c_var,
                                                 double rhs,
                                                 const std::string &name) {
              corner_via_diag_constrs.push_back(
                  proj_model.addConstr(c_var >= rhs, name));
              ++diag_certificate_constraint_count;
            };
            auto add_corner_via_cert_upper = [&](const MDOVar &c_var,
                                                 double rhs,
                                                 const std::string &name) {
              corner_via_diag_constrs.push_back(
                  proj_model.addConstr(c_var <= rhs, name));
              ++diag_certificate_constraint_count;
            };

            auto add_ud_certificate = [&](int net_id) {
              if (!edge_u || !edge_d) {
                return;
              }
              MDOVar *x_u = get_proj_var(chiplet_idx, edge_u->coord, net_id);
              MDOVar *x_d = get_proj_var(chiplet_idx, edge_d->coord, net_id);
              const auto target_u = target_x(edge_u, net_id);
              const auto target_d = target_x(edge_d, net_id);
              if (!x_u || !x_d || !target_u || !target_d) {
                return;
              }

              const double delta = *target_d - *target_u;
              if (std::abs(delta) <= 1e-6) {
                return;
              }

              const std::string suffix =
                  "_n" + std::to_string(net_id) + "_c" +
                  std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                  "_" + std::to_string(c) + "_L" + std::to_string(layer);
              if (delta > 0.0) {
                MDOVar c_var = proj_model.addVar(
                    -cert_bound, cert_bound, 0.0, MDO_CONTINUOUS,
                    "real_diag_c_ud_pos" + suffix);
                add_cert_lower(c_var, min_axis_len - (*x_u),
                               "real_diag_ud_pos_lo" + suffix);
                add_cert_upper(c_var, height - min_axis_len - (*x_d),
                               "real_diag_ud_pos_hi" + suffix);
                if (has_foreign_via_at(down_corner_vias.first, net_id) &&
                    *target_u < corner_via_clearance) {
                  add_corner_via_cert_upper(
                      c_var, height - corner_via_diag_gap,
                      "real_diag_ud_pos_via_bl" + suffix);
                }
                if (has_foreign_via_at(up_corner_vias.second, net_id) &&
                    *target_d > width - corner_via_clearance) {
                  add_corner_via_cert_lower(
                      c_var, -width + corner_via_diag_gap,
                      "real_diag_ud_pos_via_tr" + suffix);
                }
                d_pos_entries.push_back({net_id, -*target_u, c_var});
              } else {
                MDOVar c_var = proj_model.addVar(
                    -cert_bound, cert_bound, 0.0, MDO_CONTINUOUS,
                    "real_diag_c_ud_neg" + suffix);
                add_cert_lower(c_var, min_axis_len + (*x_u),
                               "real_diag_ud_neg_lo" + suffix);
                add_cert_upper(c_var, height - min_axis_len + (*x_d),
                               "real_diag_ud_neg_hi" + suffix);
                if (has_foreign_via_at(up_corner_vias.first, net_id) &&
                    *target_d < corner_via_clearance) {
                  add_corner_via_cert_lower(
                      c_var, corner_via_diag_gap,
                      "real_diag_ud_neg_via_tl" + suffix);
                }
                if (has_foreign_via_at(down_corner_vias.second, net_id) &&
                    *target_u > width - corner_via_clearance) {
                  add_corner_via_cert_upper(
                      c_var, width + height - corner_via_diag_gap,
                      "real_diag_ud_neg_via_br" + suffix);
                }
                d_neg_entries.push_back({net_id, *target_u, c_var});
              }
            };

            auto add_ul_to_d_certificate = [&](int net_id) {
              if (!edge_d) {
                return;
              }
              MDOVar *x_d = get_proj_var(chiplet_idx, edge_d->coord, net_id);
              const auto target_d = target_x(edge_d, net_id);
              if (!x_d || !target_d || *target_d <= 1e-6) {
                return;
              }
              const std::string suffix =
                  "_n" + std::to_string(net_id) + "_c" +
                  std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                  "_" + std::to_string(c) + "_L" + std::to_string(layer);
              MDOVar c_var = proj_model.addVar(
                  -cert_bound, cert_bound, 0.0, MDO_CONTINUOUS,
                  "real_diag_c_uld_pos" + suffix);
              add_cert_lower(c_var, corner_start_diag_proj_guard - (*x_d),
                             "real_diag_uld_pos_lo" + suffix);
              add_cert_upper(c_var, 0.0,
                             "real_diag_uld_pos_hi0" + suffix);
              add_cert_upper(c_var,
                             height - corner_start_trailing_axis_len - (*x_d),
                             "real_diag_uld_pos_hie" + suffix);
              if (has_foreign_via_at(up_corner_vias.second, net_id) &&
                  *target_d > width - corner_via_clearance) {
                add_corner_via_cert_lower(
                    c_var, -width + corner_via_diag_gap,
                    "real_diag_uld_pos_via_tr" + suffix);
              }
              d_pos_entries.push_back({net_id, 0.0, c_var});
            };

            auto add_ur_to_d_certificate = [&](int net_id) {
              if (!edge_d) {
                return;
              }
              MDOVar *x_d = get_proj_var(chiplet_idx, edge_d->coord, net_id);
              const auto target_d = target_x(edge_d, net_id);
              if (!x_d || !target_d || *target_d >= width - 1e-6) {
                return;
              }
              const std::string suffix =
                  "_n" + std::to_string(net_id) + "_c" +
                  std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                  "_" + std::to_string(c) + "_L" + std::to_string(layer);
              MDOVar c_var = proj_model.addVar(
                  -cert_bound, cert_bound, 0.0, MDO_CONTINUOUS,
                  "real_diag_c_urd_neg" + suffix);
              add_cert_lower(c_var, (*x_d) + corner_start_diag_proj_guard,
                             "real_diag_urd_neg_lo" + suffix);
              add_cert_upper(c_var, width,
                             "real_diag_urd_neg_hiw" + suffix);
              add_cert_upper(c_var,
                             height - corner_start_trailing_axis_len + (*x_d),
                             "real_diag_urd_neg_hie" + suffix);
              if (has_foreign_via_at(up_corner_vias.first, net_id) &&
                  *target_d < corner_via_clearance) {
                add_corner_via_cert_lower(
                    c_var, corner_via_diag_gap,
                    "real_diag_urd_neg_via_tl" + suffix);
              }
              d_neg_entries.push_back({net_id, width, c_var});
            };

            auto add_ul_to_r_certificate = [&](int net_id) {
              if (!right) {
                return;
              }
              MDOVar *x_r = get_proj_var(chiplet_idx, right->coord, net_id);
              const auto target_r = target_x(right, net_id);
              if (!x_r || !target_r || *target_r >= height - 1e-6) {
                return;
              }
              const std::string suffix =
                  "_n" + std::to_string(net_id) + "_c" +
                  std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                  "_" + std::to_string(c) + "_L" + std::to_string(layer);
              MDOVar c_var = proj_model.addVar(
                  -cert_bound, cert_bound, 0.0, MDO_CONTINUOUS,
                  "real_diag_c_ulr_pos" + suffix);
              add_cert_lower(c_var, 0.0,
                             "real_diag_ulr_pos_lo0" + suffix);
              add_cert_lower(c_var,
                             height + corner_start_trailing_axis_len - width -
                                 (*x_r),
                             "real_diag_ulr_pos_loe" + suffix);
              add_cert_upper(c_var, height - corner_start_diag_proj_guard - (*x_r),
                             "real_diag_ulr_pos_hi" + suffix);
              if (has_foreign_via_at(down_corner_vias.first, net_id)) {
                add_corner_via_cert_upper(
                    c_var, height - corner_via_diag_gap,
                    "real_diag_ulr_pos_via_bl" + suffix);
              }
              d_pos_entries.push_back({net_id, height - *target_r, c_var});
            };

            auto add_ur_to_l_certificate = [&](int net_id) {
              if (!left) {
                return;
              }
              MDOVar *x_l = get_proj_var(chiplet_idx, left->coord, net_id);
              const auto target_l = target_x(left, net_id);
              if (!x_l || !target_l || *target_l >= height - 1e-6) {
                return;
              }
              const std::string suffix =
                  "_n" + std::to_string(net_id) + "_c" +
                  std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                  "_" + std::to_string(c) + "_L" + std::to_string(layer);
              MDOVar c_var = proj_model.addVar(
                  -cert_bound, cert_bound, 0.0, MDO_CONTINUOUS,
                  "real_diag_c_url_neg" + suffix);
              add_cert_lower(c_var, width,
                             "real_diag_url_neg_low" + suffix);
              add_cert_lower(c_var,
                             height + corner_start_trailing_axis_len - (*x_l),
                             "real_diag_url_neg_loe" + suffix);
              add_cert_upper(
                  c_var,
                  width + height - corner_start_diag_proj_guard - (*x_l),
                             "real_diag_url_neg_hi" + suffix);
              if (has_foreign_via_at(down_corner_vias.second, net_id)) {
                add_corner_via_cert_upper(
                    c_var, width + height - corner_via_diag_gap,
                    "real_diag_url_neg_via_br" + suffix);
              }
              d_neg_entries.push_back({net_id, height - *target_l, c_var});
            };

            auto add_l_to_d_certificate = [&](int net_id) {
              if (!left || !edge_d) {
                return;
              }
              MDOVar *x_l = get_proj_var(chiplet_idx, left->coord, net_id);
              MDOVar *x_d = get_proj_var(chiplet_idx, edge_d->coord, net_id);
              const auto target_l = target_x(left, net_id);
              const auto target_d = target_x(edge_d, net_id);
              if (!x_l || !x_d || !target_l || !target_d) {
                return;
              }
              const std::string suffix =
                  "_n" + std::to_string(net_id) + "_c" +
                  std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                  "_" + std::to_string(c) + "_L" + std::to_string(layer);
              MDOVar c_var = proj_model.addVar(
                  -cert_bound, cert_bound, 0.0, MDO_CONTINUOUS,
                  "real_diag_c_ltd_pos" + suffix);
              add_cert_lower(c_var,
                             (*x_l) - (*x_d) + terminal_turn_diag_proj_guard,
                             "real_diag_ltd_pos_lo" + suffix);
              add_cert_upper(c_var, (*x_l) - min_axis_len,
                             "real_diag_ltd_pos_hil" + suffix);
              add_cert_upper(c_var, height - min_axis_len - (*x_d),
                             "real_diag_ltd_pos_hid" + suffix);
              d_pos_entries.push_back({net_id, -*target_d, c_var});
            };

            auto add_r_to_d_certificate = [&](int net_id) {
              if (!right || !edge_d) {
                return;
              }
              MDOVar *x_r = get_proj_var(chiplet_idx, right->coord, net_id);
              MDOVar *x_d = get_proj_var(chiplet_idx, edge_d->coord, net_id);
              const auto target_r = target_x(right, net_id);
              const auto target_d = target_x(edge_d, net_id);
              if (!x_r || !x_d || !target_r || !target_d) {
                return;
              }
              const std::string suffix =
                  "_n" + std::to_string(net_id) + "_c" +
                  std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                  "_" + std::to_string(c) + "_L" + std::to_string(layer);
              MDOVar c_var = proj_model.addVar(
                  -cert_bound, cert_bound, 0.0, MDO_CONTINUOUS,
                  "real_diag_c_rtd_neg" + suffix);
              add_cert_lower(c_var,
                             (*x_r) + (*x_d) + terminal_turn_diag_proj_guard,
                             "real_diag_rtd_neg_lo" + suffix);
              add_cert_upper(c_var, (*x_r) + width - min_axis_len,
                             "real_diag_rtd_neg_hir" + suffix);
              add_cert_upper(c_var, height - min_axis_len + (*x_d),
                             "real_diag_rtd_neg_hid" + suffix);
              d_neg_entries.push_back({net_id, *target_d, c_var});
            };

            auto add_lr_certificate = [&](int net_id) {
              if (!left || !right) {
                return;
              }
              MDOVar *x_left = get_proj_var(chiplet_idx, left->coord, net_id);
              MDOVar *x_right =
                  get_proj_var(chiplet_idx, right->coord, net_id);
              const auto target_left = target_x(left, net_id);
              const auto target_right = target_x(right, net_id);
              if (!x_left || !x_right || !target_left || !target_right) {
                return;
              }

              const double delta = *target_right - *target_left;
              if (std::abs(delta) <= 1e-6) {
                return;
              }

              const std::string suffix =
                  "_n" + std::to_string(net_id) + "_c" +
                  std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                  "_" + std::to_string(c) + "_L" + std::to_string(layer);
              if (delta > 0.0) {
                MDOVar c_var = proj_model.addVar(
                    -cert_bound, cert_bound, 0.0, MDO_CONTINUOUS,
                    "real_diag_c_lr_pos" + suffix);
                add_cert_lower(c_var, (*x_right) - width + min_axis_len,
                               "real_diag_lr_pos_lo" + suffix);
                add_cert_upper(c_var, (*x_left) - min_axis_len,
                               "real_diag_lr_pos_hi" + suffix);
                d_pos_entries.push_back({net_id, *target_left, c_var});
              } else {
                MDOVar c_var = proj_model.addVar(
                    -cert_bound, cert_bound, 0.0, MDO_CONTINUOUS,
                    "real_diag_c_lr_neg" + suffix);
                add_cert_lower(c_var, (*x_left) + min_axis_len,
                               "real_diag_lr_neg_lo" + suffix);
                add_cert_upper(c_var, width - min_axis_len + (*x_right),
                               "real_diag_lr_neg_hi" + suffix);
                d_neg_entries.push_back({net_id, *target_left, c_var});
              }
            };

            for (int net_id : *nets_in_grid) {
              const NetPathTypeInGrid path_type =
                  m_sg.queryNetPathTypeInGrid(net_id, chiplet_idx, gc);
              switch (path_type) {
              case NetPathTypeInGrid::U_TO_D:
                add_ud_certificate(net_id);
                break;
              case NetPathTypeInGrid::UL_TO_D:
                add_ul_to_d_certificate(net_id);
                break;
              case NetPathTypeInGrid::UR_TO_D:
                add_ur_to_d_certificate(net_id);
                break;
              case NetPathTypeInGrid::UL_TO_R:
                add_ul_to_r_certificate(net_id);
                break;
              case NetPathTypeInGrid::UR_TO_L:
                add_ur_to_l_certificate(net_id);
                break;
              case NetPathTypeInGrid::L_TO_D:
                add_l_to_d_certificate(net_id);
                break;
              case NetPathTypeInGrid::R_TO_D:
                add_r_to_d_certificate(net_id);
                break;
              case NetPathTypeInGrid::L_TO_R:
              case NetPathTypeInGrid::R_TO_L:
                add_lr_certificate(net_id);
                break;
              default:
                break;
              }
            }

            auto add_ordered_certificate_chain =
                [&](std::vector<DiagCertificateEntry> &entries,
                    const std::string &prefix) {
              if (entries.size() < 2) {
                return;
              }
              std::sort(entries.begin(), entries.end(),
                        [](const DiagCertificateEntry &lhs,
                           const DiagCertificateEntry &rhs) {
                          return lhs.order_key < rhs.order_key;
                        });
              for (size_t i = 0; i + 1 < entries.size(); ++i) {
                const std::string name =
                    prefix + "_" + std::to_string(entries[i].net_id) + "_" +
                    std::to_string(entries[i + 1].net_id) + "_c" +
                    std::to_string(chiplet_idx) + "_g" + std::to_string(r) +
                    "_" + std::to_string(c) + "_L" + std::to_string(layer);
                proj_model.addConstr(entries[i + 1].c_var - entries[i].c_var >=
                                         diag_line_gap,
                                     name);
                ++diag_certificate_constraint_count;
              }
            };

            add_ordered_certificate_chain(d_pos_entries,
                                          "real_diag_pos_pack");
            add_ordered_certificate_chain(d_neg_entries,
                                          "real_diag_neg_pack");
          }
        }
      }
    }

    proj_model.setObjective(objective_expr, MDO_MINIMIZE);
    if (m_options.debug_mode) {
      proj_model.write(m_options.log_file_prefix +
                       "coordinate_realization_projection.lp");
    }
    proj_model.optimize();

    int status = proj_model.get(MDO_IntAttr_Status);
    if (status == MDO_INFEASIBLE && !corner_via_diag_constrs.empty()) {
      std::cout << "[CoordinateSolver] Realization projection infeasible with "
                << corner_via_diag_constrs.size()
                << " speculative corner-via diagonal bounds; retrying without "
                   "them so local Repair handles corner clearance."
                << std::endl;
      for (const auto &constr : corner_via_diag_constrs) {
        proj_model.remove(constr);
      }
      diag_certificate_constraint_count -=
          static_cast<int>(corner_via_diag_constrs.size());
      corner_via_diag_constrs.clear();
      proj_model.optimize();
      status = proj_model.get(MDO_IntAttr_Status);
    }
    if (status != MDO_OPTIMAL && status != MDO_SUB_OPTIMAL) {
      std::cerr << "[ERROR] Coordinate realization projection failed. Status: "
                << status << std::endl;
      if (status == MDO_INFEASIBLE) {
        proj_model.computeIIS();
        proj_model.write(m_options.log_file_prefix +
                         "coordinate_realization_projection.ilp");
      }
      return false;
    }

    std::vector<double> realized_values(diff_var_keys.size(), 0.0);
    for (const auto &chiplet_pair : proj_x_vars) {
      for (const auto &edge_pair : chiplet_pair.second) {
        for (const auto &net_pair : edge_pair.second) {
          const double value = net_pair.second.get(MDO_DoubleAttr_X);
          const int idx = get_diff_index(chiplet_pair.first, edge_pair.first,
                                         net_pair.first);
          realized_values[idx] = value;
        }
      }
    }
    commit_realized_solution(realized_values);
  } catch (const MDOException &e) {
    std::cerr << "[ERROR] MindOpt exception in realization projection: "
              << e.getMessage() << std::endl;
    return false;
  } catch (const std::exception &e) {
    std::cerr << "[ERROR] Realization projection exception: " << e.what()
              << std::endl;
    return false;
  }

  return true;
}

bool CoordinateSolver::extractSolution() {
  std::cout << "[CoordinateSolver] Extracting solution..." << std::endl;
  int extracted_count = 0;

  const bool has_realized_solution = !m_realized_x_values.empty();
  const auto &source_map = has_realized_solution ? m_realized_x_values
                                                 : m_target_x_values;
  for (const auto &chiplet_map_pair : source_map) {
    const int chiplet_idx = chiplet_map_pair.first;
    const auto &edge_map = chiplet_map_pair.second;

    for (const auto &edge_map_pair : edge_map) {
      const auto &edge_coord = edge_map_pair.first;
      const auto &net_map = edge_map_pair.second;

      // Find the edge object using the chiplet_idx and edge_coord
      auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
      GridEdge *edge = edge_system.getEdge(edge_coord);
      if (!edge)
        continue;

      for (const auto &net_var_pair : net_map) {
        const int net_id = net_var_pair.first;
        edge->net_coordinates[net_id] = net_var_pair.second;
        extracted_count++;
      }
    }
  }

  std::cout << "  Extracted " << extracted_count << " net coordinate values"
            << std::endl;
  return true;
}

void CoordinateSolver::logSolutionAnalysis() {
  if (!m_debug_log.is_open())
    return;

  m_debug_log << "\n=== Coordinate Solver Solution Analysis ===" << std::endl;

  struct JogBucketSummary {
    int count = 0;
    double raw_weighted_sum = 0.0;
    double unweighted_jogs = 0.0;
  };

  JogBucketSummary straight_zero_bucket;
  JogBucketSummary straight_two_bucket;
  JogBucketSummary fixed_turn_two_bucket;
  JogBucketSummary corner_zero_bucket;
  JogBucketSummary corner_one_bucket;
  JogBucketSummary corner_two_bucket;
  double critical_jog_raw_sum = 0.0;
  double noncritical_jog_raw_sum = 0.0;

  auto accumulate_bucket = [&](JogBucketSummary &bucket,
                               const JogTermSpec &term,
                               double realized_jogs) {
    bucket.count++;
    bucket.unweighted_jogs += realized_jogs;
    bucket.raw_weighted_sum += term.unit_weight * realized_jogs;
    if (term.xt_critical) {
      critical_jog_raw_sum += term.unit_weight * realized_jogs;
    } else {
      noncritical_jog_raw_sum += term.unit_weight * realized_jogs;
    }
  };

  std::map<std::tuple<int, int, int, int, int>,
           std::pair<const JogTermSpec *, double>>
      corner_path_jogs;
  for (const auto &term : m_jog_terms) {
    if (term.kind == JogTermKind::FIXED_TURN_CONSTANT) {
      accumulate_bucket(fixed_turn_two_bucket, term, 2.0);
      continue;
    }

    auto bin_it = m_jog_term_binary_vars.find(term.term_id);
    if (bin_it == m_jog_term_binary_vars.end()) {
      continue;
    }
    const bool active = bin_it->second.get(MDO_DoubleAttr_X) >= 0.5;
    if (term.kind == JogTermKind::STRAIGHT_THROUGH_BINARY) {
      accumulate_bucket(active ? straight_two_bucket : straight_zero_bucket,
                        term, active ? 2.0 : 0.0);
    } else {
      const auto key = std::make_tuple(term.net_id, term.chiplet_idx, term.layer,
                                       term.grid_coord.row, term.grid_coord.col);
      auto &entry = corner_path_jogs[key];
      if (!entry.first) {
        entry.first = &term;
      }
      if (active) {
        entry.second += term.extra_jogs_if_active;
      }
    }
  }

  for (const auto &entry : corner_path_jogs) {
    if (!entry.second.first) {
      continue;
    }
    const JogTermSpec &term = *entry.second.first;
    const double realized_jogs = entry.second.second;
    if (realized_jogs <= 0.5) {
      accumulate_bucket(corner_zero_bucket, term, 0.0);
    } else if (realized_jogs <= 1.5) {
      accumulate_bucket(corner_one_bucket, term, 1.0);
    } else {
      accumulate_bucket(corner_two_bucket, term, 2.0);
    }
  }

  const double total_jog_raw = calculateRawJogValue();
  const double max_jog = calculateMaxJogValue();
  std::map<int, double> layer_worst_xt_values;
  const double layer_worst_xt_sum =
      calculateLayerWorstXtSumValue(&layer_worst_xt_values);
  double max_layer_worst_xt = 0.0;
  for (const auto &entry : layer_worst_xt_values) {
    max_layer_worst_xt = std::max(max_layer_worst_xt, entry.second);
  }
  const double total_xt_sum_raw = calculateRawXtSumValue();
  double total_y_sum = 0.0;
  double total_weighted_coupling_xt = 0.0;
  int positive_coeff_owners = 0;
  int positive_coeff_physical_witnesses = 0;
  for (const auto &y_entry : m_witness_y_vars) {
    const int witness_id = y_entry.first;
    const double y_val = y_entry.second.get(MDO_DoubleAttr_X);
    const double coeff = m_witness_coeffs.count(witness_id)
                             ? m_witness_coeffs.at(witness_id)
                             : 0.0;
    total_y_sum += y_val;
    total_weighted_coupling_xt += coeff * y_val;
    if (coeff > 1e-9) {
      ++positive_coeff_owners;
      positive_coeff_physical_witnesses +=
          (witness_id >= 0 &&
           witness_id < static_cast<int>(m_crosstalk_witnesses.size()))
              ? std::max(1,
                         m_crosstalk_witnesses[witness_id]
                             .physical_witness_count)
              : 1;
    }
  }
  double total_effective_spacing = 0.0;
  for (const auto &witness : m_crosstalk_witnesses) {
    total_effective_spacing += getWitnessEffectiveGapValue(witness);
  }

  m_debug_log << "\n--- Objective Function Breakdown ---" << std::endl;
  m_debug_log << "Total Jog Raw (J_raw): " << total_jog_raw << std::endl;
  m_debug_log << "Max Jog (max_jog): " << max_jog << std::endl;
  m_debug_log << "Critical jog raw sum: " << critical_jog_raw_sum
              << std::endl;
  m_debug_log << "Non-critical jog raw sum: " << noncritical_jog_raw_sum
              << std::endl;
  m_debug_log << "Max Crosstalk (worst_xt): " << max_layer_worst_xt
              << std::endl;
  m_debug_log << "Layer-wise Worst Crosstalk Sum (sum worst_xt_l): "
              << layer_worst_xt_sum << std::endl;
  for (const auto &entry : layer_worst_xt_values) {
    m_debug_log << "  worst_xt_L" << entry.first << ": " << entry.second
                << std::endl;
  }
  m_debug_log << "Total Crosstalk Raw (XT_sum_raw): " << total_xt_sum_raw
              << std::endl;
  m_debug_log << "Total Y (unweighted sum y): " << total_y_sum << std::endl;
  m_debug_log << "Total Strong Coupling XT (sum coeff*y): "
              << total_weighted_coupling_xt << std::endl;
  m_debug_log << "Total Effective Crosstalk Spacing (sum g): "
              << total_effective_spacing << std::endl;
  m_debug_log << "Witness coeff coverage: positive_owners="
              << positive_coeff_owners << ", zero_owners="
              << (static_cast<int>(m_crosstalk_witnesses.size()) -
                  positive_coeff_owners)
              << ", positive_physical="
              << positive_coeff_physical_witnesses
              << ", raw_physical="
              << std::max(m_raw_crosstalk_witness_count,
                          static_cast<int>(m_crosstalk_witnesses.size()))
              << ", avg_coeff=" << m_witness_avg_coeff << std::endl;
  m_debug_log << "Weights: jog_weight=" << m_params.jog_weight
              << ", crosstalk_weight=" << m_params.crosstalk_weight
              << ", worst_xt_weight=" << m_params.worst_xt_weight
              << ", critical_jog_unit_weight="
              << m_params.critical_jog_unit_weight
              << ", noncritical_jog_unit_weight="
              << m_params.noncritical_jog_unit_weight << std::endl;

  auto log_bucket = [&](const char *name, const JogBucketSummary &bucket) {
    m_debug_log << name << ": count=" << bucket.count
                << ", raw_weighted_sum=" << bucket.raw_weighted_sum
                << ", unweighted_jogs=" << bucket.unweighted_jogs << std::endl;
  };

  m_debug_log << "\n--- Jog Breakdown ---" << std::endl;
  log_bucket("straight-through zero-jog", straight_zero_bucket);
  log_bucket("straight-through two-jog", straight_two_bucket);
  log_bucket("fixed-turn two-jog", fixed_turn_two_bucket);
  log_bucket("corner-start zero-jog", corner_zero_bucket);
  log_bucket("corner-start one-jog", corner_one_bucket);
  log_bucket("corner-start two-jog", corner_two_bucket);

  m_debug_log << "\n--- Stage1 Baselines ---" << std::endl;
  m_debug_log << "J_stage1=" << m_stage2_objective_state.jog_stage1
              << ", XT_sum_stage1=" << m_stage2_objective_state.xt_sum_stage1
              << ", worst_xt_stage1="
              << m_stage2_objective_state.worst_xt_stage1 << std::endl;

  m_debug_log << "\n--- Stage2 Normalized Breakdown ---" << std::endl;
  if (!m_stage2_objective_state.has_jog_active_owner) {
    m_debug_log << "Jog term: omitted (no active variable owner; raw may be "
                   "constant-only)"
                << std::endl;
  } else if (m_stage2_objective_state.jog_stage1 <= 1e-9) {
    m_debug_log << "Jog term: omitted (non-positive Stage1 baseline); no "
                   "Stage2 lock constraint is added"
                << std::endl;
  } else {
    const double normalized =
        total_jog_raw / std::max(1e-9, m_stage2_objective_state.jog_stage1);
    m_debug_log << "Jog term: normalized=" << normalized
                << ", weighted="
                << (m_params.jog_weight * normalized) << std::endl;
  }
  if (!m_stage2_objective_state.has_xt_sum_owner) {
    m_debug_log << "XT_sum term: omitted (no positive exact witness owner)"
                << std::endl;
  } else {
    const double normalized = total_xt_sum_raw /
                              std::max(1e-9,
                                       m_stage2_objective_state.xt_sum_stage1);
    m_debug_log << "XT_sum term: normalized=" << normalized
                << ", weighted="
                << (m_params.crosstalk_weight * normalized) << std::endl;
  }
  if (!m_stage2_objective_state.has_worst_xt_owner) {
    m_debug_log << "worst_xt term: omitted (no critical net with exact witness "
                   "owner)"
                << std::endl;
  } else {
    const double normalized =
        layer_worst_xt_sum /
        std::max(1e-9, m_stage2_objective_state.worst_xt_stage1);
    m_debug_log << "worst_xt term: normalized=" << normalized
                << ", weighted="
                << (m_params.worst_xt_weight * normalized) << std::endl;
  }
  m_debug_log << "max_jog term: omitted (no longer a Stage1/Stage2 objective "
                 "term); current max_jog="
              << max_jog << std::endl;

  m_debug_log << "\n--- PWL Configuration ---" << std::endl;
  m_debug_log << "Breakpoints (effective spacing g): ";
  for (double p : m_pwl_breakpoints_p) {
    m_debug_log << p << " ";
  }
  m_debug_log << std::endl;
  m_debug_log << "Function values ((min_pitch/g)^alpha), alpha="
              << sanitizeCrosstalkSpacingExponent(
                     m_params.crosstalk_spacing_exponent)
              << ": ";
  for (double f : m_pwl_breakpoints_f) {
    m_debug_log << f << " ";
  }
  m_debug_log << std::endl;
  m_debug_log << "Foreign-via witness min gap: C1="
              << getForeignViaWitnessMinGap(1)
              << ", C2=" << getForeignViaWitnessMinGap(2) << std::endl;

  int same_edge_witnesses = 0;
  int cross_edge_witnesses = 0;
  int foreign_via_witnesses = 0;
  for (const auto &witness : m_crosstalk_witnesses) {
    if (witness.source_kind == CrosstalkWitnessSourceKind::SAME_EDGE_EXACT) {
      ++same_edge_witnesses;
    } else if (witness.source_kind ==
               CrosstalkWitnessSourceKind::CROSS_EDGE_EXACT) {
      ++cross_edge_witnesses;
    } else {
      ++foreign_via_witnesses;
    }
  }

  m_debug_log << "\n--- Witness Inventory ---" << std::endl;
  m_debug_log << "Total witnesses: " << m_crosstalk_witnesses.size()
              << std::endl;
  m_debug_log << "Raw physical witnesses before owner merge: "
              << std::max(m_raw_crosstalk_witness_count,
                          static_cast<int>(m_crosstalk_witnesses.size()))
              << std::endl;
  m_debug_log << "Merged equivalent witness owners: "
              << (std::max(m_raw_crosstalk_witness_count,
                           static_cast<int>(m_crosstalk_witnesses.size())) -
                  static_cast<int>(m_crosstalk_witnesses.size()))
              << std::endl;
  m_debug_log << "  same-edge: " << same_edge_witnesses << std::endl;
  m_debug_log << "  cross-edge: " << cross_edge_witnesses << std::endl;
  m_debug_log << "  foreign-via: " << foreign_via_witnesses << std::endl;
  m_debug_log << "Exact pair-chiplet entries: " << m_exact_pair_chiplets.size()
              << std::endl;
  m_debug_log << "Dropped pair-chiplet entries: "
              << m_dropped_pair_diagnostics.size() << std::endl;

  auto coupling_type_name = [](CouplingType type) {
    switch (type) {
    case CouplingType::EDGE_INTERNAL:
      return "EDGE_INTERNAL";
    case CouplingType::EDGE_ADJACENT:
      return "EDGE_ADJACENT";
    default:
      return "NONE";
    }
  };

  m_debug_log << "\n--- Dropped Pair Diagnostics ---" << std::endl;
  if (m_dropped_pair_diagnostics.empty()) {
    m_debug_log << "(none)" << std::endl;
  } else {
    std::map<std::string, int> reason_counts;
    for (const auto &diag : m_dropped_pair_diagnostics) {
      reason_counts[diag.reason]++;
    }
    for (const auto &reason_entry : reason_counts) {
      m_debug_log << "Reason " << reason_entry.first << ": "
                  << reason_entry.second << std::endl;
    }
    for (const auto &diag : m_dropped_pair_diagnostics) {
      m_debug_log << "Drop Pair(" << diag.pair_key.first << ","
                  << diag.pair_key.second << ") C" << diag.chiplet_idx
                  << " reason=" << diag.reason
                  << " strong_len_h=" << diag.strong_parallel_length_horizontal
                  << " strong_len_v=" << diag.strong_parallel_length_vertical
                  << " type_h="
                  << coupling_type_name(diag.strong_type_horizontal)
                  << " type_v="
                  << coupling_type_name(diag.strong_type_vertical)
                  << std::endl;
    }
  }

  m_debug_log << "\n--- Solution by Edge ---" << std::endl;
  for (const auto &chiplet_map_pair : m_x_vars) {
    int chiplet_idx = chiplet_map_pair.first;
    const auto &edge_map = chiplet_map_pair.second;

    for (const auto &edge_map_pair : edge_map) {
      const auto &edge_coord = edge_map_pair.first;

      auto &edge_system = m_sg.getGridEdgeSystem(chiplet_idx);
      GridEdge *edge = edge_system.getEdge(edge_coord);
      if (!edge)
        continue;

      m_debug_log << "Edge C" << chiplet_idx << " L" << edge_coord.layer << " ("
                  << edge_coord.row << "," << edge_coord.col
                  << (edge_coord.type == GridEdgeType::VERTICAL ? "V" : "H")
                  << ") Len: " << edge->length << std::endl;

      const auto *ordered_nets = m_sg.getOrderedNetsOnEdge(edge);
      if (ordered_nets) {
        for (int net_id : ordered_nets->net_ids) {
          if (edge->net_coordinates.count(net_id)) {
            m_debug_log << "  - Net " << net_id << ": "
                        << edge->net_coordinates.at(net_id) << std::endl;
          }
        }
      }
    }
  }

  struct PairContribution {
    std::pair<int, int> pair_key = {-1, -1};
    int chiplet_idx = -1;
    double contribution = 0.0;
    double y_sum = 0.0;
    double g_avg = 0.0;
    double coeff_sum = 0.0;
    double parallel_length_sum = 0.0;
    int physical_witnesses = 0;
    int same_edge_witnesses = 0;
    int cross_edge_witnesses = 0;
    int foreign_via_witnesses = 0;
    std::vector<int> witness_ids;
  };
  struct WitnessContribution {
    int witness_id = -1;
    std::pair<int, int> pair_key = {-1, -1};
    int chiplet_idx = -1;
    CrosstalkWitnessSourceKind source_kind =
        CrosstalkWitnessSourceKind::SAME_EDGE_EXACT;
    double coeff = 0.0;
    double g = 0.0;
    double y = 0.0;
    double contribution = 0.0;
    double parallel_length = 0.0;
    int physical_witness_count = 1;
    std::string debug_label;
  };

  std::map<std::tuple<int, int, int>, PairContribution> pair_contributions;
  std::vector<WitnessContribution> witness_contributions;
  for (const auto &witness : m_crosstalk_witnesses) {
    const int witness_id = witness.witness_id;
    const double coeff = m_witness_coeffs.count(witness_id)
                             ? m_witness_coeffs.at(witness_id)
                             : 0.0;
    const double g_val = getWitnessEffectiveGapValue(witness);
    const double y_val = m_witness_y_vars.at(witness_id).get(MDO_DoubleAttr_X);
    const double contribution = coeff * y_val;

    witness_contributions.push_back({witness_id,
                                     witness.pair_key,
                                     witness.chiplet_idx,
                                     witness.source_kind,
                                     coeff,
                                     g_val,
                                     y_val,
                                     contribution,
                                     witness.parallel_length,
                                     witness.physical_witness_count,
                                     witness.debug_label});

    const auto key = std::make_tuple(witness.pair_key.first,
                                     witness.pair_key.second,
                                     witness.chiplet_idx);
    auto &entry = pair_contributions[key];
    entry.pair_key = witness.pair_key;
    entry.chiplet_idx = witness.chiplet_idx;
    entry.contribution += contribution;
    entry.y_sum += y_val;
    entry.g_avg += g_val;
    entry.coeff_sum += coeff;
    entry.parallel_length_sum += witness.parallel_length;
    entry.physical_witnesses += std::max(1, witness.physical_witness_count);
    entry.witness_ids.push_back(witness_id);
    if (witness.source_kind == CrosstalkWitnessSourceKind::SAME_EDGE_EXACT) {
      ++entry.same_edge_witnesses;
    } else if (witness.source_kind ==
               CrosstalkWitnessSourceKind::CROSS_EDGE_EXACT) {
      ++entry.cross_edge_witnesses;
    } else {
      ++entry.foreign_via_witnesses;
    }
  }
  for (auto &[key, entry] : pair_contributions) {
    if (!entry.witness_ids.empty()) {
      entry.g_avg /= static_cast<double>(entry.witness_ids.size());
    }
  }

  std::vector<PairContribution> sorted_pairs;
  sorted_pairs.reserve(pair_contributions.size());
  for (const auto &[key, entry] : pair_contributions) {
    sorted_pairs.push_back(entry);
  }
  std::sort(sorted_pairs.begin(), sorted_pairs.end(),
            [](const PairContribution &lhs, const PairContribution &rhs) {
              return lhs.contribution > rhs.contribution;
            });
  std::sort(witness_contributions.begin(), witness_contributions.end(),
            [](const WitnessContribution &lhs,
               const WitnessContribution &rhs) {
              return lhs.contribution > rhs.contribution;
            });

  m_debug_log << "\n--- Pair Summary ---" << std::endl;
  if (sorted_pairs.empty()) {
    m_debug_log << "(none)" << std::endl;
  } else {
    const int limit = std::min(static_cast<int>(sorted_pairs.size()), 40);
    for (int i = 0; i < limit; ++i) {
      const auto &entry = sorted_pairs[i];
      m_debug_log << "Pair(" << entry.pair_key.first << ","
                  << entry.pair_key.second << ") C" << entry.chiplet_idx
                  << " owners=" << entry.witness_ids.size()
                  << " physical=" << entry.physical_witnesses << " [same="
                  << entry.same_edge_witnesses << ", cross="
                  << entry.cross_edge_witnesses << ", foreign-via="
                  << entry.foreign_via_witnesses << "]"
                  << " parallel_length=" << entry.parallel_length_sum
                  << " coeff_sum=" << entry.coeff_sum
                  << " g_avg=" << entry.g_avg << " y_sum=" << entry.y_sum
                  << " coeff*y=" << entry.contribution << std::endl;
    }
  }

  m_debug_log << "\n--- Top Witness Contributions (coeff*y) ---"
              << std::endl;
  if (witness_contributions.empty()) {
    m_debug_log << "(none)" << std::endl;
  } else {
    const int limit =
        std::min(static_cast<int>(witness_contributions.size()), 40);
    for (int i = 0; i < limit; ++i) {
      const auto &entry = witness_contributions[i];
      m_debug_log << "W" << entry.witness_id << " Pair(" << entry.pair_key.first
                  << "," << entry.pair_key.second << ") C"
                  << entry.chiplet_idx
                  << " kind=" << crosstalkWitnessKindName(entry.source_kind)
                  << " coeff=" << entry.coeff << " g=" << entry.g
                  << " y=" << entry.y << " L=" << entry.parallel_length
                  << " physical=" << entry.physical_witness_count
                  << " contrib=" << entry.contribution
                  << " label=" << entry.debug_label << std::endl;
    }
  }

  auto log_net_witness_breakdown = [&](int net_id, const std::string &title) {
    auto witness_ids_it = m_net_to_witness_ids.find(net_id);
    if (witness_ids_it == m_net_to_witness_ids.end()) {
      return;
    }
    std::vector<WitnessContribution> entries;
    std::set<int> unique_ids(witness_ids_it->second.begin(),
                             witness_ids_it->second.end());
    for (int witness_id : unique_ids) {
      auto it = std::find_if(
          witness_contributions.begin(), witness_contributions.end(),
          [&](const WitnessContribution &entry) {
            return entry.witness_id == witness_id;
          });
      if (it != witness_contributions.end()) {
        entries.push_back(*it);
      }
    }
    std::sort(entries.begin(), entries.end(),
              [](const WitnessContribution &lhs,
                 const WitnessContribution &rhs) {
                return lhs.contribution > rhs.contribution;
              });
    m_debug_log << "\n--- " << title << " (Net " << net_id << ") ---"
                << std::endl;
    m_debug_log << "xt(Net" << net_id
                << ")=" << calculateCrosstalkValue(net_id) << std::endl;
    const int limit = std::min(static_cast<int>(entries.size()), 30);
    for (int i = 0; i < limit; ++i) {
      const auto &entry = entries[i];
      m_debug_log << "  W" << entry.witness_id << " Pair("
                  << entry.pair_key.first << "," << entry.pair_key.second
                  << ") C" << entry.chiplet_idx
                  << " kind=" << crosstalkWitnessKindName(entry.source_kind)
                  << " coeff=" << entry.coeff << " g=" << entry.g
                  << " y=" << entry.y << " L=" << entry.parallel_length
                  << " physical=" << entry.physical_witness_count
                  << " contrib=" << entry.contribution << std::endl;
    }
  };

  if (m_net_to_witness_ids.count(21)) {
    log_net_witness_breakdown(21, "Net21 Witness Breakdown");
  }

  std::vector<std::pair<double, int>> net_xt_values;
  for (const auto &net : m_db.nets) {
    const double xt_val = calculateCrosstalkValue(net.id);
    if (xt_val > 1e-9) {
      net_xt_values.emplace_back(xt_val, net.id);
    }
  }
  std::sort(net_xt_values.begin(), net_xt_values.end(),
            [](const auto &lhs, const auto &rhs) { return lhs.first > rhs.first; });
  m_debug_log << "\n--- Top Net Crosstalk Values ---" << std::endl;
  const int top_net_limit = std::min(static_cast<int>(net_xt_values.size()), 20);
  for (int i = 0; i < top_net_limit; ++i) {
    m_debug_log << "Net " << net_xt_values[i].second
                << " xt=" << net_xt_values[i].first << std::endl;
  }

  m_debug_log << "\n--- High-Contribution Pair Witness Breakdown ---"
              << std::endl;
  const int top_pair_limit = std::min(static_cast<int>(sorted_pairs.size()), 10);
  for (int i = 0; i < top_pair_limit; ++i) {
    const auto &pair = sorted_pairs[i];
    m_debug_log << "Pair(" << pair.pair_key.first << "," << pair.pair_key.second
                << ") C" << pair.chiplet_idx << " coeff*y="
                << pair.contribution << std::endl;
    std::vector<WitnessContribution> entries;
    for (int witness_id : pair.witness_ids) {
      auto it = std::find_if(
          witness_contributions.begin(), witness_contributions.end(),
          [&](const WitnessContribution &entry) {
            return entry.witness_id == witness_id;
          });
      if (it != witness_contributions.end()) {
        entries.push_back(*it);
      }
    }
    std::sort(entries.begin(), entries.end(),
              [](const WitnessContribution &lhs,
                 const WitnessContribution &rhs) {
                return lhs.contribution > rhs.contribution;
              });
    for (const auto &entry : entries) {
      m_debug_log << "  W" << entry.witness_id
                  << " kind=" << crosstalkWitnessKindName(entry.source_kind)
                  << " coeff=" << entry.coeff << " g=" << entry.g
                  << " y=" << entry.y << " L=" << entry.parallel_length
                  << " physical=" << entry.physical_witness_count
                  << " contrib=" << entry.contribution
                  << " label=" << entry.debug_label << std::endl;
    }
  }
}

double CoordinateSolver::calculateCrosstalkValue(int net_id) const {
  double xt_val = 0.0;
  auto witness_ids_it = m_net_to_witness_ids.find(net_id);
  if (witness_ids_it == m_net_to_witness_ids.end()) {
    return 0.0;
  }
  std::set<int> unique_witness_ids(witness_ids_it->second.begin(),
                                   witness_ids_it->second.end());
  for (int witness_id : unique_witness_ids) {
    if (!m_witness_coeffs.count(witness_id) ||
        !m_witness_y_vars.count(witness_id)) {
      continue;
    }
    xt_val += m_witness_coeffs.at(witness_id) *
              m_witness_y_vars.at(witness_id).get(MDO_DoubleAttr_X);
  }
  return xt_val;
}
