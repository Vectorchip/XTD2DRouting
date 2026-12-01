#ifndef HEURISTICS_H
#define HEURISTICS_H

#include "SimpleDatabase.h"
#include <fstream>
#include <map>

/**
 * @namespace ConstraintLogic
 * @brief Pure geometric and topological predicates independent of MILP modeling.
 */
namespace ConstraintLogic {

/**
 * @brief Relative left/right ordering of two nets on a single chiplet.
 */
enum class RelativeOrder { LEFT, RIGHT, SAME, UNDEFINED };

} // namespace ConstraintLogic

// --- Heuristic preanalysis classifications ---
enum class CollisionType { ALWAYS, NEVER, MAYBE };
enum class TopologyType { CONSTANT_R, CONSTANT_L, VARIABLE };

struct PreanalysisResult {
  // local_collision_types[chiplet_idx][{net_id1, net_id2}]
  std::map<int, std::map<std::pair<int, int>, CollisionType>>
      local_collision_types;
  // global_topology_types[chiplet_idx][{net_id1, net_id2}]
  std::map<int, std::map<std::pair<int, int>, TopologyType>>
      global_topology_types;
};

// Output of the heuristic preanalysis stage
struct HeuristicResults {
  // feasible_tracks_Y[net_id]: candidate escape tracks on Chiplet 1
  std::map<int, std::vector<int>> feasible_tracks_Y;
  // feasible_tracks_Z[net_id]: candidate escape tracks on Chiplet 2
  std::map<int, std::vector<int>> feasible_tracks_Z;

  // High-risk local collision net pairs grouped by chiplet index
  std::map<int, std::vector<std::pair<int, int>>> high_risk_local_pairs;

  // Debug info: bump projection intervals per net
  std::map<int, Range1D> net_projection_areas_chiplet1;
  std::map<int, Range1D> net_projection_areas_chiplet2;
};

/**
 * @struct HeuristicParams
 * @brief Tuning parameters for heuristic preanalysis.
 */
struct HeuristicParams {
  int track_relaxation_param = 1;        // Escape track relaxation margin
  double collision_risk_threshold = 0.2; // High-risk collision ratio threshold
};

/**
 * @class Heuristics
 * @brief Performs geometric feasible-track pruning and net-pair conflict
 * preanalysis prior to Phase 1 MILP construction.
 */
class Heuristics {
public:
  /**
   * @brief Constructor.
   * @param db Reference to SimpleDatabase.
   * @param options Solver configuration options.
   */
  explicit Heuristics(SimpleDatabase &db, const SolverOptions &options);

  /**
   * @brief Destructor.
   */
  ~Heuristics();

  /**
   * @brief Run all preanalysis steps.
   * @return True if analysis succeeds.
   */
  bool run();

  // --- Accessors ---
  const HeuristicResults &getHeuristicResults() const {
    return heuristic_results;
  }
  const PreanalysisResult &getPreanalysisResults() const {
    return preanalysis_results;
  }
  const HeuristicParams &getHeuristicParams() const {
    return heuristic_options;
  }

  /**
   * @brief Compute the relative left/right order of two nets on one chiplet.
   *
   * Handles both same-row and different-row bump configurations.
   * @param n_info First net info.
   * @param y_n Escape track selected for the first net.
   * @param n_prime_info Second net info.
   * @param y_n_prime Escape track selected for the second net.
   * @param chiplet_idx 1 for Chiplet 1, 2 for Chiplet 2.
   * @return RelativeOrder between the two nets.
   */
  static ConstraintLogic::RelativeOrder
  getRelativeOrder(const NetInfo &n_info, int y_n, const NetInfo &n_prime_info,
                   int y_n_prime, int chiplet_idx);

private:
  /**
   * @brief Determine candidate escape tracks per net via geometric projection
   * along the die edge plus directional relaxation.
   */
  void determineFeasibleTracksGeometric();

  /**
   * @brief Run integrated local collision classification, risk scoring, and
   * global topology preanalysis.
   */
  void runIntegratedConstraintAnalysis();

  /**
   * @brief Classify local collisions and identify high-risk pairs on one chiplet.
   * @param chiplet_idx Chiplet index (1 or 2).
   */
  void analyzeLocalCollisionsAndRisks(int chiplet_idx);

  /**
   * @brief Analyze global cross-module topological ordering for all net pairs.
   */
  void analyzeGlobalTopology();

  /**
   * @brief Classify whether relative order is constant or variable on one chiplet.
   * @param chiplet_idx Chiplet index (1 or 2).
   * @return Map of net pairs to TopologyType.
   */
  std::map<std::pair<int, int>, TopologyType>
  analyzeTopologyForChiplet(int chiplet_idx);

  /**
   * @brief Compute feasible escape tracks for one net on one chiplet.
   */
  std::vector<int> calculateFeasibleTracksForNet(const NetInfo &net_info,
                                                 int chiplet_idx);

  /**
   * @brief Check whether a track's coordinate range overlaps the net projection.
   */
  bool trackOverlapsProjection(const TrackInfo &track_info,
                               const Range1D &projection_area);

  /**
   * @brief Expand base tracks using the directional track relaxation parameter.
   */
  std::vector<int> applyTrackRelaxation(const std::vector<int> &base_tracks,
                                        int chiplet_idx,
                                        const NetInfo &net_info);

  /**
   * @brief Append a message to the heuristics debug log when debug mode is on.
   */
  void writeDebugLog(const std::string &message);

  void logGeometryInfo();
  void logConstraintStatistics();
  void logDetailedFeasibleTracksCalculation();
  void logDetailedLocalCollisionAnalysis();
  void logDetailedTopologyAnalysis();

private:
  SimpleDatabase &m_db;
  SolverOptions m_options;

  HeuristicResults heuristic_results;
  PreanalysisResult preanalysis_results;
  HeuristicParams heuristic_options;

  std::ofstream m_debug_log;

  /**
   * @brief Compute the collision ratio for a net pair on one chiplet.
   */
  double calculateCollisionRatio(int net1_id, int net2_id,
                                 int chiplet_idx) const;

  /**
   * @brief Count total and colliding track combinations for a net pair.
   * @return Pair {total_combinations, collision_combinations}.
   */
  std::pair<int, int> calculateCollisionStatistics(
      const NetInfo &net1_info, const NetInfo &net2_info,
      const std::vector<int> &tracks1, const std::vector<int> &tracks2,
      int chiplet_idx) const;
};

#endif // HEURISTICS_H
