#ifndef COORDINATE_SOLVER_H
#define COORDINATE_SOLVER_H

#include "MindoptCpp.h"
#include "SegmentGenerator.h"
#include "SimpleDatabase.h"
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <tuple>
#include <vector>

struct CoordinateSolverParams {
  double crosstalk_weight =
      0.5; // Stage-2 normalized XT-sum weight
  double jog_weight = 0.01;      // Stage-2 normalized jog weight (lambda_XT=50)
  double worst_xt_weight = 0.15; // Stage-2 normalized worst-XT weight (beta_max=0.30)
  double critical_jog_unit_weight =
      1.0; // Raw jog unit weight for XT-critical nets
  double noncritical_jog_unit_weight =
      0.1;                     // Raw jog unit weight for non-critical nets
  int pwl_breakpoints = 6;     // Number of breakpoints for PWL approximation (K_w=5)
  bool pwl_log_spacing = true; // Use geometric spacing between PWL knots
  double stage1_gap = 0.1;     // MIP relative gap for Stage 1
  double stage2_gap = 0.1;     // MIP relative gap for Stage 2
  double spacing_saturation_factor =
      8.0; // Effective crosstalk distance cap in min-pitch units
  double crosstalk_spacing_exponent =
      3.0; // Alpha in witness SI penalty f(g) = (min_pitch / g)^alpha
};

/**
 * @class CoordinateSolver
 * @brief Implements the MILP model for generating precise net coordinates on
 * grid edges.
 *
 * This class builds and solves the detailed routing problem defined in the
 * project proposal, focusing on satisfying pitch, via, and boundary constraints
 * while optimizing for wire straightness and minimizing crosstalk.
 */
class CoordinateSolver {
public:
  /**
   * @brief Constructor for the CoordinateSolver.
   * @param db A reference to the main database.
   * @param sg A reference to the SegmentGenerator, which contains analysis
   * results.
   * @param options Solver configuration options.
   */
  CoordinateSolver(SimpleDatabase &db, SegmentGenerator &sg,
                   const SolverOptions &options,
                   CoordinateSolverParams &params);

  /**
   * @brief The main function to build and solve the MILP model.
   * @return True if an optimal or feasible solution is found, false otherwise.
   */
  bool solve();

  double getRequiredEdgeGap(const GridEdge *edge, int net1_id,
                            int net2_id) const;

private:
  enum class CrosstalkWitnessSourceKind {
    SAME_EDGE_EXACT,
    CROSS_EDGE_EXACT,
    FOREIGN_VIA_EXACT,
  };

  struct CrosstalkWitnessTerm {
    GridEdgeCoord edge_coord;
    int net_id = -1;
    double coeff = 0.0;
  };

  struct CrosstalkWitnessSpec {
    int witness_id = -1;
    std::pair<int, int> pair_key = {-1, -1};
    int chiplet_idx = -1;
    CrosstalkWitnessSourceKind source_kind =
        CrosstalkWitnessSourceKind::SAME_EDGE_EXACT;
    double parallel_length = 0.0;
    double constant_term = 0.0;
    int physical_witness_count = 1;
    std::string debug_label;
    std::vector<CrosstalkWitnessTerm> gap_terms;
  };

  struct PairWitnessSummary {
    double parallel_length_sum = 0.0;
    double coeff_sum = 0.0;
    int same_edge_witnesses = 0;
    int cross_edge_witnesses = 0;
    int foreign_via_witnesses = 0;
    std::vector<int> witness_ids;
  };

  struct DroppedPairDiagnostic {
    std::pair<int, int> pair_key = {-1, -1};
    int chiplet_idx = -1;
    std::string reason;
    double strong_parallel_length_horizontal = 0.0;
    double strong_parallel_length_vertical = 0.0;
    CouplingType strong_type_horizontal = CouplingType::NONE;
    CouplingType strong_type_vertical = CouplingType::NONE;
  };

  enum class JogTermKind {
    STRAIGHT_THROUGH_BINARY,
    FIXED_TURN_CONSTANT,
    CORNER_START_DIAG_ACTIVE,
    CORNER_START_AXIS1_ACTIVE,
  };

  struct JogTermSpec {
    int term_id = -1;
    int net_id = -1;
    int chiplet_idx = -1;
    int layer = -1;
    GridCoord grid_coord;
    NetPathTypeInGrid path_type = NetPathTypeInGrid::OTHERS;
    JogTermKind kind = JogTermKind::FIXED_TURN_CONSTANT;
    bool xt_critical = false;
    double unit_weight = 1.0;
    double base_jogs = 0.0;
    double extra_jogs_if_active = 0.0;
    GridEdgeCoord edge_coord_a;
    bool has_edge_coord_a = false;
    GridEdgeCoord edge_coord_b;
    bool has_edge_coord_b = false;
    double big_m = 0.0;
    GridEdgeCoord deficiency_edge_coord;
    bool has_deficiency_edge = false;
    double deficiency_edge_coeff = 0.0;
    double deficiency_constant = 0.0;
    int companion_term_id = -1;
    std::string debug_label;
  };

  struct ObjectiveNormalizationState {
    double jog_stage1 = 0.0;
    double xt_sum_stage1 = 0.0;
    double worst_xt_stage1 = 0.0;
    bool has_jog_active_owner = false;
    bool has_xt_sum_owner = false;
    bool has_worst_xt_owner = false;
  };

  using XVarStore =
      std::map<int, std::map<GridEdgeCoord, std::map<int, MDOVar>>>;
  using XValueStore =
      std::map<int, std::map<GridEdgeCoord, std::map<int, double>>>;
  using JogTermKey =
      std::tuple<int, int, int, int, int, JogTermKind>;
  using JogValueStore = std::map<JogTermKey, double>;

  struct CoordinateModelScope {
    int chiplet_idx = -1;
    int layer = -1;
  };

  // --- References to external data ---
  SimpleDatabase &m_db;
  SegmentGenerator &m_sg;
  const SolverOptions &m_options;
  CoordinateSolverParams m_params;

  // --- MindOpt Solver components ---
  MDOEnv m_env;
  std::unique_ptr<MDOModel> m_model;
  CoordinateModelScope m_scope;

  // --- MILP Decision Variables ---
  // x(n, e): map<chiplet_idx, map<GridEdgeCoord, map<net_id, MDOVar>>>
  XVarStore m_x_vars;
  std::vector<JogTermSpec> m_jog_terms;
  std::map<int, MDOVar> m_jog_term_binary_vars;
  std::map<JogTermKey, int> m_jog_term_lookup;
  std::map<int, MDOVar> m_layer_worst_xt_vars;

  // --- PWL Approximation Helper Variables ---
  std::vector<CrosstalkWitnessSpec> m_crosstalk_witnesses;
  std::map<int, MDOVar> m_witness_y_vars;
  std::map<int, double> m_witness_coeffs;
  std::map<int, std::vector<int>> m_net_to_witness_ids;
  std::map<std::pair<int, int>, std::map<int, PairWitnessSummary>>
      m_pair_witness_summaries;
  std::set<std::tuple<int, int, int>> m_exact_pair_chiplets;
  std::vector<DroppedPairDiagnostic> m_dropped_pair_diagnostics;
  double m_witness_avg_coeff = 1.0;
  int m_raw_crosstalk_witness_count = 0;

  // --- PWL Configuration ---
  std::vector<double> m_pwl_breakpoints_p; // Stores spacing values for PWL
  std::vector<double> m_pwl_breakpoints_f; // Stores SI spacing penalty values

  // --- Debugging ---
  std::ofstream m_debug_log;
  XValueStore m_target_x_values;
  XValueStore m_realized_x_values;
  ObjectiveNormalizationState m_stage2_objective_state;

  // --- Private Methods for Model Building ---
  void resetModel();
  void clearModelState();
  void applyThreadLimit(MDOModel &model) const;
  bool scopeIncludes(int chiplet_idx, int layer) const;
  bool scopeIncludesEdge(const GridEdge *edge) const;
  JogValueStore captureCurrentJogValues() const;
  void seedPartialStage2Start(const XValueStore &stage1_x_values,
                              const JogValueStore &stage1_jog_values);
  void createVariables();
  void createCrosstalkVariables();
  void
  addSpacingConstraints(); // Combined internal edge and endpoint constraints
  void addJogConstraints();
  void addTerminalTurnExistenceConstraints();
  void addGridInternalConstraints();
  void addCrosstalkConstraints();
  void collectExactCrosstalkWitnesses();
  void collectJogTerms();
  void populateDroppedPairDiagnostics();
  bool fitUniformSpacingTargets();
  void setObjective(int stage);
  void writeModelStatsJson(const std::string &stage, double solver_elapsed_sec,
                           int status) const;

  // --- Private Helper Methods for Edge Processing ---
  void processEdgesOfType(int chiplet_idx, int layer, GridEdgeType edge_type,
                          std::function<void(GridEdge *)> processor);
  void addInternalConstraintsForEdge(GridEdge *edge, int &constraint_count);
  void addEndpointConstraintsForEdge(GridEdge *edge, int &constraint_count);
  void addUTODCrossEdgeSeamConstraints(int &constraint_count);
  void addCornerStartCrossEdgeSeamConstraints(int &constraint_count);

  // --- Private Helper Methods ---
  /**
   * @brief Generates the breakpoints for the PWL approximation of the crosstalk
   * function.
   * @param num_breakpoints The total number of points to generate (e.g., 4).
   */
  void generateBreakpoints(int num_breakpoints);
  void generateBreakpointsForMinGap(double min_gap, int num_breakpoints,
                                    std::vector<double> &breakpoints_p,
                                    std::vector<double> &breakpoints_f) const;

  MDOLinExpr buildWitnessGapExpr(const CrosstalkWitnessSpec &witness) const;
  double calculateCurrentWitnessGapValue(
      const CrosstalkWitnessSpec &witness) const;
  double getWitnessSpacingUpper(const CrosstalkWitnessSpec &witness) const;
  double getWitnessEffectiveGapValue(
      const CrosstalkWitnessSpec &witness) const;
  int getWitnessLayer(const CrosstalkWitnessSpec &witness) const;
  std::string
  crosstalkWitnessKindName(CrosstalkWitnessSourceKind source_kind) const;
  std::string jogTermKindName(JogTermKind kind) const;
  std::string pathTypeName(NetPathTypeInGrid path_type) const;
  double getSpacingSaturationDistance() const;
  double getChipletViaDiameter(int chiplet_idx) const;
  double getForeignViaWitnessMinGap(int chiplet_idx) const;
  double getWitnessMinGap(const CrosstalkWitnessSpec &witness) const;
  double getCornerStartTrailingAxisLen() const;
  double getJogUnitWeight(int net_id) const;
  bool isJogCriticalNet(int net_id) const;
  double getOrthogonalGridExtent(const GridEdge *edge,
                                 const GridCoord &grid_coord) const;
  bool getCornerStartOwnViaCoord(const GridEdge *edge, int net_id,
                                 bool is_start_endpoint,
                                 double &coord) const;
  double getOwnViaAnchorCoord(const GridEdge *edge, int net_id,
                              bool is_start_endpoint) const;
  bool endpointHasForeignViaForPair(const GridEdge *edge,
                                    bool is_start_endpoint, int net1_id,
                                    int net2_id) const;
  MDOLinExpr buildUnweightedJogExpr(bool *has_active_owner = nullptr) const;
  MDOLinExpr buildRawJogExpr(bool *has_active_owner = nullptr) const;
  MDOLinExpr buildRawXtSumExpr(bool *has_owner = nullptr) const;
  XValueStore captureCurrentXValues() const;
  double getCapturedXValue(const XValueStore &x_values, int chiplet_idx,
                           const GridEdgeCoord &edge_coord, int net_id) const;
  double evaluateWitnessGapValue(const CrosstalkWitnessSpec &witness,
                                 const XValueStore &x_values) const;
  double interpolatePwlValue(double gap,
                             const std::vector<double> &breakpoints_p,
                             const std::vector<double> &breakpoints_f) const;
  double calculateWitnessYValueAtX(const CrosstalkWitnessSpec &witness,
                                   const XValueStore &x_values) const;
  void calculateCrosstalkBaselinesAtX(const XValueStore &x_values,
                                      double &xt_sum,
                                      double &worst_xt) const;
  double calculateUnweightedJogValue() const;
  double calculateRawJogValue() const;
  double calculateNetJogCountValue(int net_id) const;
  double calculateMaxJogValue() const;
  double calculateRawXtSumValue() const;
  double calculateLayerWorstXtSumValue(
      std::map<int, double> *layer_values = nullptr) const;
  bool netHasPositiveWitnessOwner(int net_id) const;
  bool shouldModelCrosstalkPair(int net1_id, int net2_id) const;
  bool tryWriteStage1WarmStart(std::string &mst_path);
  bool tryLoadStage1WarmStart(const std::string &mst_path);

  // --- Private Methods for Solution Handling ---
  bool projectDetailedRealization();
  double getProjectedEdgeGap(const GridEdge *edge, int net1_id, int net2_id,
                             double base_gap) const;
  bool extractSolution();
  void logSolutionAnalysis();
  double calculateCrosstalkValue(int net_id) const;
};

#endif // COORDINATE_SOLVER_H
