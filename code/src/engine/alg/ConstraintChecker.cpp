#include "ConstraintChecker.h"
#include "Heuristics.h"
#include "ILPSolver.h"
#include <algorithm>
#include <cmath>

ConstraintChecker::ConstraintChecker(
    SimpleDatabase &db, ILPSolver &solver, Heuristics &heuristics,
    const SolverOptions &options,
    std::function<double(const MDOVar &)> solution_getter)
    : m_db(db), m_solver(solver), m_heuristics(heuristics), m_options(options),
      m_solution_getter(solution_getter) {}

double ConstraintChecker::getVariableSolution(const MDOVar &var) {
  if (m_solution_getter) {
    // Use custom solution extractor when provided.
    return m_solution_getter(var);
  } else {
    // Query MDOVar solution attribute directly.
    return var.get(MDO_DoubleAttr_X);
  }
}

bool ConstraintChecker::checkVariableBounds(std::set<int> &invalid_nets) {
  invalid_nets.clear();

  const auto &a_vars_map = m_solver.getAVars();
  const auto &y_vars_map = m_solver.getYVars();
  const auto &z_vars_map = m_solver.getZVars();

  bool all_valid = true;

  for (const auto &net : m_db.nets) {
    bool net_valid = true;

    // Verify layer assignment variables a_{n,l} are in [0, 1].
    for (int l = 0; l < m_options.used_routing_layers; ++l) {
      int a_val = static_cast<int>(
          std::round(getVariableSolution(a_vars_map.at(net.id)[l])));
      if (a_val < 0 || a_val > 1) {
        net_valid = false;
        break;
      }
    }

    // Verify y and z escape track variables belong to feasible track domains.
    if (net_valid) {
      int y_val = static_cast<int>(
          std::round(getVariableSolution(y_vars_map.at(net.id))));
      int z_val = static_cast<int>(
          std::round(getVariableSolution(z_vars_map.at(net.id))));
      auto &feasible_tracks_Y =
          m_heuristics.getHeuristicResults().feasible_tracks_Y.at(net.id);
      auto &feasible_tracks_Z =
          m_heuristics.getHeuristicResults().feasible_tracks_Z.at(net.id);

      // Check track feasibility bounds.
      if (std::find(feasible_tracks_Y.begin(), feasible_tracks_Y.end(),
                    y_val) == feasible_tracks_Y.end() ||
          std::find(feasible_tracks_Z.begin(), feasible_tracks_Z.end(),
                    z_val) == feasible_tracks_Z.end()) {
        net_valid = false;
      }
    }

    if (!net_valid) {
      invalid_nets.insert(net.id);
      all_valid = false;
    }
  }

  return all_valid;
}

bool ConstraintChecker::checkHorizontalCapacityViolations(
    const std::set<int> &invalid_nets,
    std::vector<ConstraintViolation> &violations, bool find_worst_only) {

  violations.clear();
  bool has_violation = false;

  // Check both chiplets.
  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    if (checkHorizontalCapacityForChiplet(chiplet_idx, invalid_nets, violations,
                                          find_worst_only)) {
      has_violation = true;
      if (find_worst_only && !violations.empty()) {
        break; // Stop after finding the worst violation.
      }
    }
  }

  return has_violation;
}

bool ConstraintChecker::checkLocalCollisionViolations(
    const std::set<int> &invalid_nets,
    std::vector<ConstraintViolation> &violations, bool find_worst_only) {

  violations.clear();

  // When high-risk filtering is disabled, all colliding pairs are handled statically.
  if (!m_options.use_high_risk_analysis) {
    return false;
  }

  const auto &nets = m_db.nets;
  const auto &a_vars_map = m_solver.getAVars();

  std::map<int, int> net_collision_count; // net_id -> collision_count
  std::vector<ConstraintViolation> all_violations;

  // Inspect all net pairs.
  for (size_t i = 0; i < nets.size(); ++i) {
    for (size_t j = i + 1; j < nets.size(); ++j) {
      const auto &net1_info = nets[i];
      const auto &net2_info = nets[j];

      // Skip nets with invalid bounds.
      if (invalid_nets.find(net1_info.id) != invalid_nets.end() ||
          invalid_nets.find(net2_info.id) != invalid_nets.end()) {
        continue;
      }

      std::pair<int, int> net_pair = {net1_info.id, net2_info.id};

      // Check whether this pair is low-risk on both chiplets.
      bool is_low_risk_pair = true;
      if (isHighRiskPair(net_pair, 1) || isHighRiskPair(net_pair, 2)) {
        is_low_risk_pair = false;
      }

      // Skip high-risk pairs (already constrained in the static model).
      if (!is_low_risk_pair) {
        continue;
      }

      // Check whether this pair is marked MAYBE-colliding on either chiplet.
      bool maybe_collide_c1 = isMaybeCollisionPair(net_pair, 1);
      bool maybe_collide_c2 = isMaybeCollisionPair(net_pair, 2);

      if (!maybe_collide_c1 && !maybe_collide_c2) {
        continue;
      }

      // Check each layer for active collisions.
      for (int l = 0; l < m_options.used_routing_layers; ++l) {
        double a1_val = getVariableSolution(a_vars_map.at(net1_info.id)[l]);
        double a2_val = getVariableSolution(a_vars_map.at(net2_info.id)[l]);

        if (a1_val < 0.5 || a2_val < 0.5) {
          continue; // No collision if either net is not assigned to layer l.
        }

        // Both nets share layer l; check for geometric escape collision.
        bool collision_found = false;

        if (maybe_collide_c1) {
          collision_found = checkCollisionOnChiplet(net1_info, net2_info, 1);
        }

        if (!collision_found && maybe_collide_c2) {
          collision_found = checkCollisionOnChiplet(net1_info, net2_info, 2);
        }

        if (collision_found) {
          // Record collision.
          net_collision_count[net1_info.id]++;
          net_collision_count[net2_info.id]++;

          ConstraintViolation violation;
          violation.type = ConstraintViolation::LOCAL_COLLISION;
          violation.layer = l;
          violation.involved_nets = {net1_info.id, net2_info.id};
          violation.description = "Local collision between net " +
                                  std::to_string(net1_info.id) + " and net " +
                                  std::to_string(net2_info.id) + " on layer " +
                                  std::to_string(l);
          all_violations.push_back(violation);
        }
      }
    }
  }

  if (all_violations.empty()) {
    return false;
  }

  if (find_worst_only) {
    // Find the net participating in the most collisions.
    int max_collisions = 0;
    int worst_net = -1;
    for (const auto &entry : net_collision_count) {
      if (entry.second > max_collisions) {
        max_collisions = entry.second;
        worst_net = entry.first;
      }
    }

    // Collect all collisions involving the worst net.
    for (const auto &violation : all_violations) {
      if (std::find(violation.involved_nets.begin(),
                    violation.involved_nets.end(),
                    worst_net) != violation.involved_nets.end()) {
        violations.push_back(violation);
      }
    }
  } else {
    violations = all_violations;
  }

  return true;
}

bool ConstraintChecker::checkWorstHorizontalCapacityViolation(
    int chiplet_idx, const std::set<int> &invalid_nets,
    ConstraintViolation &violation) {
  std::vector<ConstraintViolation> violations;
  bool has_violations = checkHorizontalCapacityForChiplet(
      chiplet_idx, invalid_nets, violations, true);

  if (has_violations && !violations.empty()) {
    violation = violations[0]; // Worst violation.
    return true;
  }
  return false;
}

bool ConstraintChecker::checkWorstLocalCollisionViolations(
    const std::set<int> &invalid_nets,
    std::vector<ConstraintViolation> &violations) {
  std::vector<ConstraintViolation> all_violations;
  bool has_violations =
      checkLocalCollisionViolations(invalid_nets, all_violations, true);

  if (has_violations && !all_violations.empty()) {
    // Return only the collisions involving the most-colliding net.
    violations = all_violations;
    return true;
  }
  return false;
}

bool ConstraintChecker::isHighRiskPair(const std::pair<int, int> &net_pair,
                                       int chiplet_idx) {
  const auto &high_risk_pairs =
      m_heuristics.getHeuristicResults().high_risk_local_pairs;

  auto it = high_risk_pairs.find(chiplet_idx);
  if (it == high_risk_pairs.end()) {
    return false;
  }

  return std::find(it->second.begin(), it->second.end(), net_pair) !=
         it->second.end();
}

bool ConstraintChecker::isMaybeCollisionPair(
    const std::pair<int, int> &net_pair, int chiplet_idx) {
  const auto &collision_types =
      m_heuristics.getPreanalysisResults().local_collision_types;

  auto chiplet_it = collision_types.find(chiplet_idx);
  if (chiplet_it == collision_types.end()) {
    return false;
  }

  auto pair_it = chiplet_it->second.find(net_pair);
  if (pair_it == chiplet_it->second.end()) {
    return false;
  }

  return pair_it->second == CollisionType::MAYBE;
}

bool ConstraintChecker::checkLocalCollision(const NetInfo &n_info, int y_n,
                                            const NetInfo &n_prime_info,
                                            int y_n_prime, int chiplet_idx) {
  // Validate chiplet index.
  if (chiplet_idx < 1 || chiplet_idx > 2) {
    return false;
  }

  int r_n = (chiplet_idx == 1) ? n_info.r1 : n_info.r2;
  int c_n = (chiplet_idx == 1) ? n_info.c1 : n_info.c2;
  int r_n_prime = (chiplet_idx == 1) ? n_prime_info.r1 : n_prime_info.r2;
  int c_n_prime = (chiplet_idx == 1) ? n_prime_info.c1 : n_prime_info.c2;

  // Case 1: n is below n' (r_n < r_n_prime).
  if (r_n < r_n_prime) {
    // Check whether y_n_prime violates the forbidden region induced by n.
    // Left-side escape condition: (y_n_prime <= c_n AND y_n_prime <= y_n).
    bool left_escape_ok = (y_n_prime <= c_n) && (y_n_prime <= y_n);

    // Right-side escape condition: (y_n_prime >= c_n + 1 AND y_n_prime >= y_n).
    bool right_escape_ok = (y_n_prime >= c_n + 1) && (y_n_prime >= y_n);

    // Collision occurs if neither escape condition holds.
    if (!left_escape_ok && !right_escape_ok) {
      return true; // Vertical path of n' crosses horizontal segment of n.
    }
  }
  // Case 2: n' is below n (r_n_prime < r_n) -- symmetric case.
  else if (r_n_prime < r_n) {
    // Left-side escape condition: (y_n <= c_n_prime AND y_n <= y_n_prime).
    bool left_escape_ok = (y_n <= c_n_prime) && (y_n <= y_n_prime);

    // Right-side escape condition: (y_n >= c_n_prime + 1 AND y_n >= y_n_prime).
    bool right_escape_ok = (y_n >= c_n_prime + 1) && (y_n >= y_n_prime);

    if (!left_escape_ok && !right_escape_ok) {
      return true; // Vertical path of n crosses horizontal segment of n'.
    }
  }
  // Case 3: Same row (r_n == r_n_prime).
  else {
    if (c_n == c_n_prime)
      return false; // Same pin; no collision.

    if (c_n < c_n_prime) {
      // Case 3.1: c_n < c_n', collision when y_n > y_n'.
      if (y_n > y_n_prime) {
        return true; // Violates y_n <= y_n'.
      }
    } else { // c_n > c_n_prime
      // Case 3.2: c_n > c_n', collision when y_n < y_n'.
      if (y_n < y_n_prime) {
        return true; // Violates y_n >= y_n'.
      }
    }
  }
  return false;
}

bool ConstraintChecker::checkHorizontalCapacityForChiplet(
    int chiplet_idx, const std::set<int> &invalid_nets,
    std::vector<ConstraintViolation> &violations, bool find_worst_only) {

  int cap_h =
      (chiplet_idx == 1) ? m_db.tech_params.cap_h_1 : m_db.tech_params.cap_h_2;
  const auto &a_vars_map = m_solver.getAVars();
  const auto &track_vars_map =
      (chiplet_idx == 1) ? m_solver.getYVars() : m_solver.getZVars();

  std::map<std::tuple<int, int, int>, std::vector<int>>
      grid_nets; // {layer, row, col} -> [net_ids]
  ConstraintViolation worst_violation;
  int max_excess = 0;

  // Collect horizontal grid-edge occupancy for all valid nets.
  for (int l = 0; l < m_options.used_routing_layers; ++l) {
    for (const auto &net : m_db.nets) {
      // Skip invalid nets.
      if (invalid_nets.find(net.id) != invalid_nets.end()) {
        continue;
      }

      // Check whether this net is assigned to layer l.
      double a_val = getVariableSolution(a_vars_map.at(net.id)[l]);
      if (a_val < 0.5)
        continue;

      int track_sol = static_cast<int>(
          std::round(getVariableSolution(track_vars_map.at(net.id))));
      int c_bump = (chiplet_idx == 1) ? net.c1 : net.c2;
      int r_bump = (chiplet_idx == 1) ? net.r1 : net.r2;

      int c_start = c_bump < track_sol ? c_bump : track_sol + 1;
      int c_end = c_bump < track_sol ? track_sol - 1 : c_bump;

      // Traverse all horizontal grid segments crossed by this net.
      for (int c = c_start; c < c_end; ++c) {
        std::tuple<int, int, int> grid_key = {l, r_bump, c};
        grid_nets[grid_key].push_back(net.id);
      }
    }
  }

  // Check for horizontal capacity violations.
  bool has_violation = false;
  for (const auto &entry : grid_nets) {
    const auto &grid_key = entry.first;
    const auto &net_list = entry.second;

    if ((int)net_list.size() > cap_h) {
      has_violation = true;
      int excess = (int)net_list.size() - cap_h;

      if (find_worst_only) {
        if (excess > max_excess) {
          max_excess = excess;
          worst_violation.type = ConstraintViolation::HORIZONTAL_CAPACITY;
          worst_violation.chiplet_idx = chiplet_idx;
          worst_violation.layer = std::get<0>(grid_key);
          worst_violation.grid_row = std::get<1>(grid_key);
          worst_violation.grid_col = std::get<2>(grid_key);
          worst_violation.excess_count = excess;
          worst_violation.involved_nets = net_list;
          worst_violation.description =
              "Horizontal capacity exceeded at chiplet " +
              std::to_string(chiplet_idx) + " grid (" +
              std::to_string(worst_violation.grid_row) + "," +
              std::to_string(worst_violation.grid_col) + ") layer " +
              std::to_string(worst_violation.layer);
        }
      } else {
        ConstraintViolation violation;
        violation.type = ConstraintViolation::HORIZONTAL_CAPACITY;
        violation.chiplet_idx = chiplet_idx;
        violation.layer = std::get<0>(grid_key);
        violation.grid_row = std::get<1>(grid_key);
        violation.grid_col = std::get<2>(grid_key);
        violation.excess_count = excess;
        violation.involved_nets = net_list;
        violation.description = "Horizontal capacity exceeded at chiplet " +
                                std::to_string(chiplet_idx) + " grid (" +
                                std::to_string(violation.grid_row) + "," +
                                std::to_string(violation.grid_col) +
                                ") layer " + std::to_string(violation.layer);
        violations.push_back(violation);
      }
    }
  }

  if (find_worst_only && max_excess > 0) {
    violations.clear();
    violations.push_back(worst_violation);
  }

  return has_violation;
}

bool ConstraintChecker::checkCollisionOnChiplet(const NetInfo &net1,
                                                const NetInfo &net2,
                                                int chiplet_idx) {
  const auto &track_vars_map =
      (chiplet_idx == 1) ? m_solver.getYVars() : m_solver.getZVars();

  int track1_sol = static_cast<int>(
      std::round(getVariableSolution(track_vars_map.at(net1.id))));
  int track2_sol = static_cast<int>(
      std::round(getVariableSolution(track_vars_map.at(net2.id))));

  return checkLocalCollision(net1, track1_sol, net2, track2_sol, chiplet_idx);
}
