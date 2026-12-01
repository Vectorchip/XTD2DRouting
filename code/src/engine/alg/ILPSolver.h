#ifndef ILP_SOLVER_H
#define ILP_SOLVER_H

#include "ConstraintChecker.h"
#include "Heuristics.h"
#include "MindoptCpp.h"
#include "SimpleDatabase.h"
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <vector>

class Heuristics;

/**
 * @class ILPSolver
 * @brief Phase 1 global layer and escape-track planning MILP solver.
 *
 * Constructs an adaptive MILP model from heuristic preanalysis results,
 * enforces vertical track capacity, local collision avoidance, and cross-chiplet
 * planarity, and iteratively adds exact lazy horizontal capacity cuts verified
 * by ConstraintChecker.
 */
class ILPSolver {
public:
  /**
   * @brief Constructor.
   * @param db Reference to SimpleDatabase.
   * @param heuristics Reference to Heuristics.
   * @param options Solver configuration options.
   */
  explicit ILPSolver(SimpleDatabase &db, Heuristics &heuristics,
                     SolverOptions &options);

  /**
   * @brief Destructor; closes any open debug log files.
   */
  ~ILPSolver();

  /**
   * @brief Top-level solve loop across layer budgets and capacity relaxations.
   * @return True if a valid global routing assignment is found.
   */
  bool solve();

  /**
   * @brief Build and solve the MILP for the current layer budget.
   * @return True if a feasible, constraint-satisfying solution is found.
   */
  bool solveWithCurrentLayers();

  // Accessors to decision variable containers (used by ConstraintChecker).
  const std::map<int, std::vector<MDOVar>> &getAVars() const {
    return m_a_vars;
  }
  const std::map<int, MDOVar> &getYVars() const { return m_y_vars; }
  const std::map<int, MDOVar> &getZVars() const { return m_z_vars; }
  const std::map<std::tuple<int, int, int>, MDOVar> &getUVarsY() const {
    return m_u_vars_Y;
  }
  const std::map<std::tuple<int, int, int>, MDOVar> &getUVarsZ() const {
    return m_u_vars_Z;
  }
  MDOLinExpr buildHorizontalCapacityExpr(int chiplet_idx, int layer,
                                         int grid_row, int grid_col) const;

  // Solution accessors.
  const RoutingSolution &getSolution() const { return solution; }
  int getSolutionStatus() const { return m_model.get(MDO_IntAttr_Status); }

  // Write MindOpt solution file.
  void writeSolutionToFile(const std::string &file_name) {
    m_model.write(file_name);
  }

private:
  // --- Model construction stages ---
  void createVariables();
  void addBaseConstraints();
  void addCapacityConstraints();
  void addLocalCollisionConstraints();
  void addGlobalTopologyConstraints();
  void setObjective();

  // --- Model construction helpers ---

  /**
   * @brief Add vertical track-capacity constraints for one chiplet.
   * @param chiplet_idx Chiplet index (1 or 2).
   */
  void addVerticalCapacityConstraintsForChiplet(int chiplet_idx);

  /**
   * @brief Add forbidden-zone local collision avoidance constraints for a net pair.
   * @param net1_id First net ID.
   * @param net2_id Second net ID.
   * @param l Routing layer index.
   * @param chiplet_idx Chiplet index (1 or 2).
   */
  void addForbiddenZoneConstraint(int net1_id, int net2_id, int l,
                                  int chiplet_idx);

  /**
   * @brief Add Big-M constraints defining relative order variable R (or R').
   * @param net1_id First net ID.
   * @param net2_id Second net ID.
   * @param chiplet_idx Chiplet index (1 or 2).
   */
  void defineRelativeOrderVar(int net1_id, int net2_id, int chiplet_idx);

  /**
   * @brief Linearize same-layer indicator b_{n1,n2,l} = a_{n1,l} AND a_{n2,l}.
   * @return The binary variable b_{n1,n2,l}.
   */
  MDOVar addBVar(int net1_id, int net2_id, int l);

  struct PairAuxRequirement {
    bool direct_forbid = false;
    bool topology_variable = false;
    bool topology_conflict = false;
    bool local_static_maybe_c1 = false;
    bool local_static_maybe_c2 = false;
    bool need_b = false;
    bool need_R_c1 = false;
    bool need_R_c2 = false;
    bool need_d_c1 = false;
    bool need_d_c2 = false;
    bool skipped = false;
  };

  struct PairAuxStats {
    int total_pairs = 0;
    int topology_variable_pairs = 0;
    int local_static_maybe_pairs = 0;
    int direct_forbid_pairs = 0;
    int skipped_pairs = 0;
    int created_b_vars = 0;
    int created_R_vars = 0;
    int created_R_prime_vars = 0;
    int created_d_vars = 0;
    int removed_estimated_all_pair_aux_vars = 0;
  };

  PairAuxRequirement
  getPairAuxRequirement(const std::pair<int, int> &net_pair) const;
  PairAuxStats collectPairAuxStats() const;
  bool isStaticMaybeCollisionPair(const std::pair<int, int> &net_pair,
                                  int chiplet_idx) const;
  bool isTopologyMirrorCompatible(TopologyType type1,
                                  TopologyType type2) const;
  double topologyConstantValue(TopologyType type) const;
  void createBVarsForPair(const std::pair<int, int> &net_pair, int net1_id,
                          int net2_id);
  void createRVarsForPair(const std::pair<int, int> &net_pair, int net1_id,
                          int net2_id, int chiplet_idx);
  MDOVar ensureDVar(int net1_id, int net2_id, int l, int chiplet_idx);

  // --- Debug logging and statistics ---
  void logDetailedVariableCreation();
  void logDetailedConstraintConstruction();
  void logDetailedModelStatistics();
  void writeModelStatsJson(double optimizer_elapsed_sec, int status,
                           bool accepted_solution) const;

  // --- Solution extraction and verification ---
  void extractSolution();
  void logSolutionAnalysis();

  /**
   * @brief Verify all constraints (bounds, horizontal capacity, local collisions).
   * @return True if all constraints are satisfied.
   */
  bool checkSolutionConstraints();

  /**
   * @brief Add lazy cuts for detected constraint violations.
   */
  void
  addViolatedConstraints(const std::vector<ConstraintViolation> &violations);

  /**
   * @brief Access internal MindOpt model reference.
   */
  MDOModel &getModel() { return m_model; }

  /**
   * @brief Extract left-to-right net ordering within each (chiplet, layer, track).
   */
  void extractTrackNetOrders();

  /**
   * @brief Topologically sort nets sharing a track using relative-order R values.
   */
  std::vector<int> topologicalSortNets(const std::vector<int> &nets, int layer,
                                       int chiplet_idx);

private:
  SimpleDatabase &m_db;
  Heuristics &m_heuristics;
  MDOEnv m_env;
  MDOModel m_model;

  // Solver configuration options.
  SolverOptions &m_options;

  // Extracted routing solution.
  RoutingSolution solution;

  // Debug state and log streams.
  int m_iteration = 0;
  std::ofstream m_debug_log;
  std::ofstream m_solution_analysis_log;

  // Core decision variables.
  std::map<int, std::vector<MDOVar>> m_a_vars;
  std::map<int, MDOVar> m_y_vars;
  std::map<int, MDOVar> m_z_vars;
  MDOVar m_m_load_y_var; // Chiplet 1 (Y-tracks) max track load
  MDOVar m_m_load_z_var; // Chiplet 2 (Z-tracks) max track load

  // Pair-level auxiliary variables.
  std::map<std::pair<int, int>, std::vector<MDOVar>>
      m_b_vars; // m_b_vars[{n1,n2}][l]
  std::map<std::pair<int, int>, MDOVar>
      m_R_vars; // Relative order on chiplet 1 (layer-independent)
  std::map<std::pair<int, int>, MDOVar>
      m_R_prime_vars; // Relative order on chiplet 2 (layer-independent)
  // d_{n,n',l,chiplet}: binary choice for forbidden-zone local collision avoidance
  std::map<std::tuple<int, int, int, int>, MDOVar> m_d_vars;
  std::set<std::tuple<int, int, int>> m_b_linearized_layers;
  std::set<std::pair<int, int>> m_R_defined_pairs;
  std::set<std::pair<int, int>> m_R_prime_defined_pairs;
  // u_{n,l,y}: binary indicator that net n uses track y on layer l (Chiplet 1)
  std::map<std::tuple<int, int, int>, MDOVar> m_u_vars_Y;
  // u'_{n,l,z}: binary indicator that net n uses track z on layer l (Chiplet 2)
  std::map<std::tuple<int, int, int>, MDOVar> m_u_vars_Z;

public:
  /**
   * @brief Check whether a net is routed on the specified layer.
   */
  bool isNetRoutedOnLayer(int net_id, int layer) const;

  /**
   * @brief Return the escape track assigned to a net on the given chiplet (-1 if not found).
   */
  int getNetEscapeTrack(int net_id, int chiplet_idx) const;

private:
  struct TrackWindowDemandStats {
    int capacity_lower_bound = 1;
    int min_layers_lower_bound = 1;
    int critical_window_start = 0;
    int critical_window_end = 0;
    int critical_window_nets = 0;
    int critical_window_capacity_bound = 1;
    int critical_window_layer_bound = 1;
  };

  TrackWindowDemandStats analyzeTrackWindowDemand(
      const std::map<int, std::vector<int>> &feasible_tracks_map,
      int track_count, int raw_capacity, int routing_layers) const;
  int getFeasibleTrackAwareMinRoutingLayers() const;
  void applyFeasibleTrackAwareVerticalCapacity(int routing_layers);

  TrackWindowDemandStats m_cap_stats_y;
  TrackWindowDemandStats m_cap_stats_z;
  int m_feasible_track_min_layers = 1;
};

#endif // ILP_SOLVER_H
