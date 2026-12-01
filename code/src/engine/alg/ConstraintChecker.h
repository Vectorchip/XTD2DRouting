#ifndef CONSTRAINT_CHECKER_H
#define CONSTRAINT_CHECKER_H

#include "MindoptCpp.h"
#include "SimpleDatabase.h"
#include <functional>
#include <set>
#include <vector>

// Forward declarations
class ILPSolver;
class Heuristics;

/**
 * @struct ConstraintViolation
 * @brief Details of a detected constraint violation.
 */
struct ConstraintViolation {
  enum Type { BOUNDS, HORIZONTAL_CAPACITY, LOCAL_COLLISION };
  Type type;
  std::string description;
  std::vector<int> involved_nets; // Involved net IDs
  int chiplet_idx = 0;            // Chiplet index (when applicable)
  int layer = 0;                  // Layer index (when applicable)
  int grid_row = 0, grid_col = 0; // Grid coordinates (when applicable)
  int excess_count = 0;           // Capacity overflow count (when applicable)
};

/**
 * @class ConstraintChecker
 * @brief Reusable constraint verification utility for Phase 1 MILP solutions.
 */
class ConstraintChecker {
public:
  /**
   * @brief Constructor.
   * @param db Reference to SimpleDatabase.
   * @param solver Reference to ILPSolver.
   * @param heuristics Reference to Heuristics.
   * @param options Solver configuration options.
   * @param solution_getter Optional custom variable value extractor; defaults to MDOVar::get.
   */
  ConstraintChecker(
      SimpleDatabase &db, ILPSolver &solver, Heuristics &heuristics,
      const SolverOptions &options,
      std::function<double(const MDOVar &)> solution_getter = nullptr);

  /**
   * @brief Check that all decision variables satisfy their domain bounds.
   * @param invalid_nets Output set of net IDs violating variable bounds.
   * @return True if all variables are within bounds.
   */
  bool checkVariableBounds(std::set<int> &invalid_nets);

  /**
   * @brief Check for horizontal track capacity violations.
   * @param invalid_nets Net IDs to skip.
   * @param violations Output list of detected violations.
   * @param find_worst_only If true, report only the worst violation.
   * @return True if any violation is detected.
   */
  bool checkHorizontalCapacityViolations(
      const std::set<int> &invalid_nets,
      std::vector<ConstraintViolation> &violations,
      bool find_worst_only = false);

  /**
   * @brief Check for local escape-path collision violations.
   * @param invalid_nets Net IDs to skip.
   * @param violations Output list of detected violations.
   * @param find_worst_only If true, return violations involving the most-colliding net.
   * @return True if any violation is detected.
   */
  bool
  checkLocalCollisionViolations(const std::set<int> &invalid_nets,
                                std::vector<ConstraintViolation> &violations,
                                bool find_worst_only = false);

  /**
   * @brief Find the worst horizontal capacity violation on a given chiplet.
   * @param chiplet_idx Chiplet index (1 or 2).
   * @param invalid_nets Net IDs to skip.
   * @param violation Output worst violation (if found).
   * @return True if a violation exists.
   */
  bool checkWorstHorizontalCapacityViolation(int chiplet_idx,
                                             const std::set<int> &invalid_nets,
                                             ConstraintViolation &violation);

  /**
   * @brief Find local collisions involving the net with the highest collision count.
   * @param invalid_nets Net IDs to skip.
   * @param violations Output violations list.
   * @return True if any violation exists.
   */
  bool checkWorstLocalCollisionViolations(
      const std::set<int> &invalid_nets,
      std::vector<ConstraintViolation> &violations);

  /**
   * @brief Check whether two nets' escape paths collide locally on a single chiplet.
   * @param n_info First net info.
   * @param y_n Escape track selected for the first net.
   * @param n_prime_info Second net info.
   * @param y_n_prime Escape track selected for the second net.
   * @param chiplet_idx Chiplet index (1 or 2).
   * @return True if a local collision occurs.
   */
  static bool checkLocalCollision(const NetInfo &n_info, int y_n,
                                  const NetInfo &n_prime_info, int y_n_prime,
                                  int chiplet_idx);

  /**
   * @brief Check whether two nets collide on the specified chiplet under the current solution.
   * @param net1 First net.
   * @param net2 Second net.
   * @param chiplet_idx Chiplet index (1 or 2).
   * @return True if a collision occurs.
   */
  bool checkCollisionOnChiplet(const NetInfo &net1, const NetInfo &net2,
                               int chiplet_idx);

  /**
   * @brief Return whether a net pair is classified as high-risk on the given chiplet.
   */
  bool isHighRiskPair(const std::pair<int, int> &net_pair, int chiplet_idx);

  /**
   * @brief Return whether a net pair is classified as MAYBE-colliding on the given chiplet.
   */
  bool isMaybeCollisionPair(const std::pair<int, int> &net_pair,
                            int chiplet_idx);

private:
  /**
   * @brief Check horizontal capacity constraints on a single chiplet.
   */
  bool checkHorizontalCapacityForChiplet(
      int chiplet_idx, const std::set<int> &invalid_nets,
      std::vector<ConstraintViolation> &violations, bool find_worst_only);

  /**
   * @brief Retrieve the current numeric solution value of a MindOpt variable.
   */
  double getVariableSolution(const MDOVar &var);

private:
  SimpleDatabase &m_db;
  ILPSolver &m_solver;
  Heuristics &m_heuristics;
  SolverOptions m_options;
  std::function<double(const MDOVar &)> m_solution_getter;
};

#endif // CONSTRAINT_CHECKER_H
