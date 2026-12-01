#include "Heuristics.h"
#include "ConstraintChecker.h"
#include <algorithm>
#include <climits>
#include <cmath>
#include <iostream>
#include <limits>

Heuristics::Heuristics(SimpleDatabase &db, const SolverOptions &options)
    : m_db(db), m_options(options) {

  if (m_options.debug_mode) {
    m_debug_log.open(m_options.log_file_prefix + "heuristics_info.log");
    if (!m_debug_log.is_open()) {
      std::cerr << "[ERROR] Failed to open heuristics debug log file: "
                << m_options.log_file_prefix + "heuristics_debug.log"
                << std::endl;
    } else {
      writeDebugLog("=== Heuristics Debug Log ===");
      writeDebugLog("Configuration:");
      writeDebugLog("  Track relaxation param: " +
                    std::to_string(heuristic_options.track_relaxation_param));
      writeDebugLog("  Collision risk threshold: " +
                    std::to_string(heuristic_options.collision_risk_threshold));
    }
  }

  std::cout << "[Heuristics] Heuristics module initialized."
            << (m_options.debug_mode ? " (Debug Mode ON)" : "") << std::endl;
}

Heuristics::~Heuristics() {
  if (m_options.debug_mode) {
    m_debug_log.close();
  }
}

bool Heuristics::run() {
  std::cout << "[Heuristics] Running all heuristic analyses..." << std::endl;
  writeDebugLog("\n=== Starting Heuristic Analysis ===");

  try {
    // Ensure track and bump geometry is initialized.
    if (!m_db.initializeGeometry()) {
      throw std::runtime_error("Geometry initialization failed");
    }

    // Step 1: Compute feasible escape tracks from geometric projections.
    determineFeasibleTracksGeometric();

    // Step 2: Run integrated local collision and global topology preanalysis.
    runIntegratedConstraintAnalysis();

    // Emit detailed debug logs when enabled.
    if (m_options.debug_mode) {
      logGeometryInfo();
      logDetailedFeasibleTracksCalculation();
      logDetailedLocalCollisionAnalysis();
      logDetailedTopologyAnalysis();
      logConstraintStatistics();
    }
  } catch (const std::exception &e) {
    std::cerr << "[ERROR] Exception in Heuristics::run(): " << e.what()
              << std::endl;
    writeDebugLog("FATAL ERROR: " + std::string(e.what()));
    return false;
  }

  std::cout << "[Heuristics] Analyses completed successfully." << std::endl;
  writeDebugLog("=== Heuristic Analysis Completed Successfully ===");
  return true;
}

void Heuristics::determineFeasibleTracksGeometric() {
  std::cout << "[Heuristics] Determining feasible tracks using geometric "
               "projection..."
            << std::endl;

  heuristic_results.feasible_tracks_Y.clear();
  heuristic_results.feasible_tracks_Z.clear();
  heuristic_results.net_projection_areas_chiplet1.clear();
  heuristic_results.net_projection_areas_chiplet2.clear();

  for (const auto &net : m_db.nets) {
    // Compute feasible tracks on Chiplet 1.
    auto y_tracks = calculateFeasibleTracksForNet(net, 1);
    heuristic_results.feasible_tracks_Y[net.id] = y_tracks;

    // Compute feasible tracks on Chiplet 2.
    auto z_tracks = calculateFeasibleTracksForNet(net, 2);
    heuristic_results.feasible_tracks_Z[net.id] = z_tracks;
  }

  std::cout << "[Heuristics] Feasible tracks determined for "
            << m_db.nets.size() << " nets." << std::endl;
}

void Heuristics::runIntegratedConstraintAnalysis() {
  std::cout << "[Heuristics] Running integrated constraint analysis and risk "
               "identification..."
            << std::endl;

  preanalysis_results.local_collision_types.clear();
  preanalysis_results.global_topology_types.clear();
  heuristic_results.high_risk_local_pairs.clear();

  // Analyze local collisions and risk levels on both chiplets.
  analyzeLocalCollisionsAndRisks(1);
  analyzeLocalCollisionsAndRisks(2);

  // Analyze cross-chiplet global topology relationships.
  analyzeGlobalTopology();

  std::cout << "[Heuristics] Integrated analysis finished." << std::endl;
}

void Heuristics::analyzeLocalCollisionsAndRisks(int chiplet_idx) {
  std::cout
      << "[Heuristics]  - Analyzing local collisions and risks for Chiplet "
      << chiplet_idx << "..." << std::endl;

  std::vector<std::pair<int, int>> high_risk_pairs;
  int always_count = 0, never_count = 0, maybe_count = 0;

  for (size_t i = 0; i < m_db.nets.size(); ++i) {
    for (size_t j = i + 1; j < m_db.nets.size(); ++j) {
      const auto &net1_info = m_db.nets[i];
      const auto &net2_info = m_db.nets[j];
      std::pair<int, int> net_pair = {net1_info.id, net2_info.id};

      const auto &tracks1 =
          (chiplet_idx == 1)
              ? heuristic_results.feasible_tracks_Y.at(net1_info.id)
              : heuristic_results.feasible_tracks_Z.at(net1_info.id);
      const auto &tracks2 =
          (chiplet_idx == 1)
              ? heuristic_results.feasible_tracks_Y.at(net2_info.id)
              : heuristic_results.feasible_tracks_Z.at(net2_info.id);

      // Compute collision statistics across feasible track pairs.
      auto [total_combinations, collision_combinations] =
          calculateCollisionStatistics(net1_info, net2_info, tracks1, tracks2,
                                       chiplet_idx);

      // Classify local collision type.
      CollisionType type;
      if (total_combinations == 0) {
        continue;
      } else if (collision_combinations == total_combinations) {
        type = CollisionType::ALWAYS;
        always_count++;
      } else if (collision_combinations == 0) {
        type = CollisionType::NEVER;
        never_count++;
      } else {
        type = CollisionType::MAYBE;
        maybe_count++;

        // Compute collision risk ratio.
        double collision_ratio =
            static_cast<double>(collision_combinations) / total_combinations;

        // Flag high-risk MAYBE pairs (excluding ALWAYS).
        if (collision_ratio >= heuristic_options.collision_risk_threshold) {
          high_risk_pairs.push_back(net_pair);
        }
      }

      preanalysis_results.local_collision_types[chiplet_idx][net_pair] = type;
    }
  }

  // Record high-risk pairs for this chiplet.
  heuristic_results.high_risk_local_pairs[chiplet_idx] = high_risk_pairs;

  std::cout << "[Heuristics]    - Found " << high_risk_pairs.size()
            << " high-risk pairs on Chiplet " << chiplet_idx << std::endl;
}

void Heuristics::analyzeGlobalTopology() {
  std::cout << "[Heuristics]  - Analyzing global topology types for each "
               "chiplet independently..."
            << std::endl;

  // Analyze per-chiplet relative ordering independently.
  preanalysis_results.global_topology_types[1] = analyzeTopologyForChiplet(1);
  preanalysis_results.global_topology_types[2] = analyzeTopologyForChiplet(2);
}

std::map<std::pair<int, int>, TopologyType>
Heuristics::analyzeTopologyForChiplet(int chiplet_idx) {
  std::map<std::pair<int, int>, TopologyType> results;
  int constant_l_count = 0, constant_r_count = 0, variable_count = 0;

  for (size_t i = 0; i < m_db.nets.size(); ++i) {
    for (size_t j = i + 1; j < m_db.nets.size(); ++j) {
      const auto &net1_info = m_db.nets[i];
      const auto &net2_info = m_db.nets[j];
      std::pair<int, int> net_pair = {net1_info.id, net2_info.id};

      const auto &tracks1 =
          (chiplet_idx == 1)
              ? heuristic_results.feasible_tracks_Y.at(net1_info.id)
              : heuristic_results.feasible_tracks_Z.at(net1_info.id);
      const auto &tracks2 =
          (chiplet_idx == 1)
              ? heuristic_results.feasible_tracks_Y.at(net2_info.id)
              : heuristic_results.feasible_tracks_Z.at(net2_info.id);

      bool seen_left = false;
      bool seen_right = false;

      for (int t1 : tracks1) {
        for (int t2 : tracks2) {
          auto order =
              getRelativeOrder(net1_info, t1, net2_info, t2, chiplet_idx);
          if (order == ConstraintLogic::RelativeOrder::LEFT) {
            seen_left = true;
          } else if (order == ConstraintLogic::RelativeOrder::RIGHT) {
            seen_right = true;
          }
          if (seen_left && seen_right)
            break;
        }
        if (seen_left && seen_right)
          break;
      }

      TopologyType topo_type;
      if (seen_left && !seen_right) {
        topo_type = TopologyType::CONSTANT_L;
        constant_l_count++;
      } else if (!seen_left && seen_right) {
        topo_type = TopologyType::CONSTANT_R;
        constant_r_count++;
      } else {
        topo_type = TopologyType::VARIABLE;
        variable_count++;
      }

      results[net_pair] = topo_type;
    }
  }

  return results;
}

std::vector<int>
Heuristics::calculateFeasibleTracksForNet(const NetInfo &net_info,
                                          int chiplet_idx) {
  std::vector<int> feasible_tracks;

  // Compute bump projection interval onto the die edge.
  Range1D projection_area =
      m_db.calculateNetProjectionArea(net_info, chiplet_idx);
  if (m_options.debug_mode) {
    if (chiplet_idx == 1) {
      heuristic_results.net_projection_areas_chiplet1[net_info.id] =
          projection_area;
    } else {
      heuristic_results.net_projection_areas_chiplet2[net_info.id] =
          projection_area;
    }
  }

  // Retrieve tracks on this chiplet.
  const auto &tracks = m_db.module_dims.module(chiplet_idx).tracks;

  // Collect all tracks overlapping the projection interval.
  std::vector<int> base_tracks;
  for (const auto &track : tracks) {
    if (trackOverlapsProjection(track, projection_area)) {
      base_tracks.push_back(track.track_id);
    }
  }

  // If no track overlaps, pick the nearest track.
  if (base_tracks.empty()) {
    int closest_track = 0;
    double min_distance = std::numeric_limits<double>::max();

    for (const auto &track : tracks) {
      double distance =
          std::min(std::abs(projection_area.min - track.coord_range.max),
                   std::abs(projection_area.max - track.coord_range.min));
      if (distance < min_distance) {
        min_distance = distance;
        closest_track = track.track_id;
      }
    }
    base_tracks.push_back(closest_track);
  }

  // Expand candidate set via directional track relaxation.
  feasible_tracks = applyTrackRelaxation(base_tracks, chiplet_idx, net_info);

  return feasible_tracks;
}

bool Heuristics::trackOverlapsProjection(const TrackInfo &track_info,
                                         const Range1D &projection_area) {
  // Check whether the track interval overlaps the net projection interval.
  return track_info.coord_range.overlaps(projection_area);
}

std::vector<int>
Heuristics::applyTrackRelaxation(const std::vector<int> &base_tracks,
                                 int chiplet_idx, const NetInfo &net_info) {
  if (base_tracks.empty()) {
    return base_tracks;
  }

  std::vector<int> relaxed_tracks = base_tracks;
  int relaxation_param = heuristic_options.track_relaxation_param;
  // Outer extension tracks are legal resources; valid range is [0, track_count - 1].
  int max_track = std::max(0, m_db.getRoutingTrackCount(chiplet_idx) - 1);

  int min_base = *std::min_element(base_tracks.begin(), base_tracks.end());
  int max_base = *std::max_element(base_tracks.begin(), base_tracks.end());

  // Reference bump column c_n on this chiplet.
  double c_n;
  if (chiplet_idx == 1) {
    c_n = net_info.c1;
  } else {
    c_n = net_info.c2;
  }

  // One-sided relaxation away from the bump column.
  if (min_base <= c_n) {
    // Expand toward higher track indices.
    for (int t = max_base + 1;
         t <= std::min(max_track, max_base + relaxation_param); ++t) {
      relaxed_tracks.push_back(t);
    }
  } else if (max_base > c_n) {
    // Expand toward lower track indices.
    for (int t = min_base - 1; t >= std::max(0, min_base - relaxation_param);
         --t) {
      relaxed_tracks.push_back(t);
    }
  }

  // Sort and deduplicate.
  std::sort(relaxed_tracks.begin(), relaxed_tracks.end());
  relaxed_tracks.erase(
      std::unique(relaxed_tracks.begin(), relaxed_tracks.end()),
      relaxed_tracks.end());

  return relaxed_tracks;
}

// --- Constraint logic helpers ---

// Count total and colliding escape track combinations.
std::pair<int, int> Heuristics::calculateCollisionStatistics(
    const NetInfo &net1_info, const NetInfo &net2_info,
    const std::vector<int> &tracks1, const std::vector<int> &tracks2,
    int chiplet_idx) const {
  int total_combinations = 0;
  int collision_combinations = 0;

  for (int t1 : tracks1) {
    for (int t2 : tracks2) {
      total_combinations++;
      if (ConstraintChecker::checkLocalCollision(net1_info, t1, net2_info, t2,
                                                 chiplet_idx)) {
        collision_combinations++;
      }
    }
  }

  return {total_combinations, collision_combinations};
}

ConstraintLogic::RelativeOrder
Heuristics::getRelativeOrder(const NetInfo &n_info, int y_n,
                             const NetInfo &n_prime_info, int y_n_prime,
                             int chiplet_idx) {
  // Validate chiplet index.
  if (chiplet_idx < 1 || chiplet_idx > 2) {
    return ConstraintLogic::RelativeOrder::UNDEFINED;
  }

  int r_n = (chiplet_idx == 1) ? n_info.r1 : n_info.r2;
  int c_n = (chiplet_idx == 1) ? n_info.c1 : n_info.c2;
  int r_n_prime = (chiplet_idx == 1) ? n_prime_info.r1 : n_prime_info.r2;
  int c_n_prime = (chiplet_idx == 1) ? n_prime_info.c1 : n_prime_info.c2;

  // Same-row case: relative order is fixed by bump columns.
  if (r_n == r_n_prime) {
    if (c_n > c_n_prime) {
      return ConstraintLogic::RelativeOrder::RIGHT;
    } else if (c_n < c_n_prime) {
      return ConstraintLogic::RelativeOrder::LEFT;
    } else {
      return ConstraintLogic::RelativeOrder::SAME;
    }
  }

  // Different-row case: determine relative order from escape track positions.
  bool n_is_right_of_n_prime = false;

  if (r_n < r_n_prime) {
    // n is below n': n is to the right of n' iff y_n_prime <= c_n.
    n_is_right_of_n_prime = (y_n_prime <= c_n);
  } else { // r_n > r_n_prime
    // n is above n': n is to the right of n' iff y_n > c_n_prime.
    n_is_right_of_n_prime = (y_n > c_n_prime);
  }

  // Verify symmetric relation for consistency.
  bool n_prime_is_right_of_n = false;

  if (r_n_prime < r_n) {
    // n' is below n: n' is to the right of n iff y_n <= c_n_prime.
    n_prime_is_right_of_n = (y_n <= c_n_prime);
  } else { // r_n_prime > r_n
    // n' is above n: n' is to the right of n iff y_n_prime > c_n.
    n_prime_is_right_of_n = (y_n_prime > c_n);
  }

  if (n_is_right_of_n_prime && !n_prime_is_right_of_n) {
    return ConstraintLogic::RelativeOrder::RIGHT;
  } else if (!n_is_right_of_n_prime && n_prime_is_right_of_n) {
    return ConstraintLogic::RelativeOrder::LEFT;
  } else {
    // Inconsistent or undefined ordering (e.g., colliding track pair).
    return ConstraintLogic::RelativeOrder::UNDEFINED;
  }
}

void Heuristics::writeDebugLog(const std::string &message) {
  if (m_options.debug_mode && m_debug_log.is_open()) {
    m_debug_log << message << std::endl;
    m_debug_log.flush();
  }
}

void Heuristics::logGeometryInfo() {
  writeDebugLog("\n--- Geometry Information ---");
  writeDebugLog(
      "Module 1: " + std::to_string(m_db.module_dims.module1.tracks.size()) +
      " tracks");
  writeDebugLog(
      "Module 2: " + std::to_string(m_db.module_dims.module2.tracks.size()) +
      " tracks");

  writeDebugLog("Physical parameters:");
  writeDebugLog(
      "  Module 1 Bump pitch X: " +
      std::to_string(m_db.module_dims.module1.physical_params.h_bump_pitch));
  writeDebugLog(
      "  Module 1 Bump pitch Y: " +
      std::to_string(m_db.module_dims.module1.physical_params.v_bump_pitch));
  writeDebugLog(
      "  Module 2 Bump pitch X: " +
      std::to_string(m_db.module_dims.module2.physical_params.h_bump_pitch));
  writeDebugLog(
      "  Module 2 Bump pitch Y: " +
      std::to_string(m_db.module_dims.module2.physical_params.v_bump_pitch));

  writeDebugLog("Module layouts:");
  writeDebugLog(
      "  Module 1: die edge direction=" +
      std::to_string((int)m_db.module_dims.module1.die_edge_direction));
  writeDebugLog(
      "  Module 2: die edge direction=" +
      std::to_string((int)m_db.module_dims.module2.die_edge_direction));

  // Log track geometry intervals.
  writeDebugLog("Track geometry details:");
  writeDebugLog("  Module 1 tracks:");
  for (const auto &track : m_db.module_dims.module1.tracks) {
    writeDebugLog("    Track " + std::to_string(track.track_id) + ": [" +
                  std::to_string(track.coord_range.min) + ", " +
                  std::to_string(track.coord_range.max) + "]");
  }
  writeDebugLog("  Module 2 tracks:");
  for (const auto &track : m_db.module_dims.module2.tracks) {
    writeDebugLog("    Track " + std::to_string(track.track_id) + ": [" +
                  std::to_string(track.coord_range.min) + ", " +
                  std::to_string(track.coord_range.max) + "]");
  }
}

void Heuristics::logConstraintStatistics() {
  writeDebugLog("\n--- Constraint Generation Statistics ---");

  // Count high-risk local collision pairs.
  int total_high_risk_pairs = 0;
  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    const auto &pairs = heuristic_results.high_risk_local_pairs.at(chiplet_idx);
    total_high_risk_pairs += pairs.size();
  }

  // Count variable topology pairs.
  int topology_constraints = 0;
  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    const auto &topo_map =
        preanalysis_results.global_topology_types.at(chiplet_idx);
    for (const auto &entry : topo_map) {
      if (entry.second == TopologyType::VARIABLE) {
        topology_constraints++;
      }
    }
  }

  writeDebugLog("Expected constraint counts:");
  writeDebugLog(
      "  High-risk local collision constraints: " +
      std::to_string(total_high_risk_pairs * m_options.used_routing_layers));
  writeDebugLog(
      "  Variable topology constraints: " +
      std::to_string(topology_constraints * m_options.used_routing_layers));
  writeDebugLog("  Total net pairs: " +
                std::to_string(m_db.nets.size() * (m_db.nets.size() - 1) / 2));
}

void Heuristics::logDetailedFeasibleTracksCalculation() {
  writeDebugLog("\n=== Detailed Feasible Tracks Calculation ===");

  // Summary counters.
  int total_y_tracks = 0, total_z_tracks = 0;
  int min_y_tracks = INT_MAX, max_y_tracks = 0;
  int min_z_tracks = INT_MAX, max_z_tracks = 0;

  writeDebugLog("\n[Net-by-Net Feasible Tracks Analysis]");
  for (const auto &net : m_db.nets) {
    const auto &y_tracks = heuristic_results.feasible_tracks_Y.at(net.id);
    const auto &z_tracks = heuristic_results.feasible_tracks_Z.at(net.id);

    total_y_tracks += y_tracks.size();
    total_z_tracks += z_tracks.size();
    min_y_tracks = std::min(min_y_tracks, (int)y_tracks.size());
    max_y_tracks = std::max(max_y_tracks, (int)y_tracks.size());
    min_z_tracks = std::min(min_z_tracks, (int)z_tracks.size());
    max_z_tracks = std::max(max_z_tracks, (int)z_tracks.size());

    writeDebugLog("Net " + std::to_string(net.id) + " [Grid C1(" +
                  std::to_string(net.c1) + "," + std::to_string(net.r1) +
                  "), C2(" + std::to_string(net.c2) + "," +
                  std::to_string(net.r2) + ")]:");

    // Projection intervals.
    if (heuristic_results.net_projection_areas_chiplet1.find(net.id) !=
        heuristic_results.net_projection_areas_chiplet1.end()) {
      const auto &proj1 =
          heuristic_results.net_projection_areas_chiplet1.at(net.id);
      const auto &proj2 =
          heuristic_results.net_projection_areas_chiplet2.at(net.id);
      writeDebugLog("  Projection C1: [" + std::to_string(proj1.min) + ", " +
                    std::to_string(proj1.max) +
                    "] (length=" + std::to_string(proj1.length()) + ")");
      writeDebugLog("  Projection C2: [" + std::to_string(proj2.min) + ", " +
                    std::to_string(proj2.max) +
                    "] (length=" + std::to_string(proj2.length()) + ")");
    }

    // Y-track details.
    std::string y_detail =
        "  Y-tracks (" + std::to_string(y_tracks.size()) + "): {";
    for (size_t i = 0; i < y_tracks.size(); ++i) {
      if (i > 0)
        y_detail += ", ";
      y_detail += std::to_string(y_tracks[i]);
      if (i >= 10) { // Truncate long lists
        y_detail +=
            ", ...(" + std::to_string(y_tracks.size() - i - 1) + " more)";
        break;
      }
    }
    y_detail += "}";
    if (!y_tracks.empty()) {
      y_detail += " [" + std::to_string(y_tracks.front()) + "-" +
                  std::to_string(y_tracks.back()) + "]";
    }
    writeDebugLog(y_detail);

    // Z-track details.
    std::string z_detail =
        "  Z-tracks (" + std::to_string(z_tracks.size()) + "): {";
    for (size_t i = 0; i < z_tracks.size(); ++i) {
      if (i > 0)
        z_detail += ", ";
      z_detail += std::to_string(z_tracks[i]);
      if (i >= 10) { // Truncate long lists
        z_detail +=
            ", ...(" + std::to_string(z_tracks.size() - i - 1) + " more)";
        break;
      }
    }
    z_detail += "}";
    if (!z_tracks.empty()) {
      z_detail += " [" + std::to_string(z_tracks.front()) + "-" +
                  std::to_string(z_tracks.back()) + "]";
    }
    writeDebugLog(z_detail);
    writeDebugLog("");
  }

  // Summary statistics.
  writeDebugLog("\n[Feasible Tracks Statistics Summary]");
  writeDebugLog("Y-tracks (Chiplet 1):");
  writeDebugLog("  Total tracks: " + std::to_string(total_y_tracks));
  writeDebugLog("  Average per net: " +
                std::to_string((double)total_y_tracks / m_db.nets.size()));
  writeDebugLog("  Range per net: [" + std::to_string(min_y_tracks) + ", " +
                std::to_string(max_y_tracks) + "]");

  writeDebugLog("Z-tracks (Chiplet 2):");
  writeDebugLog("  Total tracks: " + std::to_string(total_z_tracks));
  writeDebugLog("  Average per net: " +
                std::to_string((double)total_z_tracks / m_db.nets.size()));
  writeDebugLog("  Range per net: [" + std::to_string(min_z_tracks) + ", " +
                std::to_string(max_z_tracks) + "]");

  // Track usage histogram.
  std::map<int, int> y_track_usage, z_track_usage;
  for (const auto &entry : heuristic_results.feasible_tracks_Y) {
    for (int track : entry.second) {
      y_track_usage[track]++;
    }
  }
  for (const auto &entry : heuristic_results.feasible_tracks_Z) {
    for (int track : entry.second) {
      z_track_usage[track]++;
    }
  }

  writeDebugLog("\n[Track Usage Distribution]");
  writeDebugLog("Y-track usage frequency (track_id: net_count):");
  std::string y_usage_str = "  ";
  int count = 0;
  for (const auto &entry : y_track_usage) {
    if (count > 0)
      y_usage_str += ", ";
    y_usage_str +=
        "T" + std::to_string(entry.first) + ":" + std::to_string(entry.second);
    if (++count >= 15) {
      y_usage_str += ", ...";
      break;
    }
  }
  writeDebugLog(y_usage_str);

  writeDebugLog("Z-track usage frequency (track_id: net_count):");
  std::string z_usage_str = "  ";
  count = 0;
  for (const auto &entry : z_track_usage) {
    if (count > 0)
      z_usage_str += ", ";
    z_usage_str +=
        "T" + std::to_string(entry.first) + ":" + std::to_string(entry.second);
    if (++count >= 15) {
      z_usage_str += ", ...";
      break;
    }
  }
  writeDebugLog(z_usage_str);
}

void Heuristics::logDetailedLocalCollisionAnalysis() {
  writeDebugLog("\n=== Detailed Local Collision Analysis ===");

  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    writeDebugLog("\n[Chiplet " + std::to_string(chiplet_idx) +
                  " Local Collision Analysis]");

    // Summary counters.
    int always_count = 0, never_count = 0, maybe_count = 0;
    int high_risk_count = 0;
    std::vector<std::pair<std::pair<int, int>, double>> high_risk_details;

    // Gather counts and high-risk pair details.
    for (const auto &entry :
         preanalysis_results.local_collision_types.at(chiplet_idx)) {
      const auto &net_pair = entry.first;
      const auto &collision_type = entry.second;

      switch (collision_type) {
      case CollisionType::ALWAYS:
        always_count++;
        break;
      case CollisionType::NEVER:
        never_count++;
        break;
      case CollisionType::MAYBE:
        maybe_count++;
        // Check whether this pair is flagged as high-risk.
        const auto &high_risk_pairs =
            heuristic_results.high_risk_local_pairs.at(chiplet_idx);
        if (std::find(high_risk_pairs.begin(), high_risk_pairs.end(),
                      net_pair) != high_risk_pairs.end()) {
          high_risk_count++;
          // Compute exact collision ratio.
          double collision_ratio = calculateCollisionRatio(
              net_pair.first, net_pair.second, chiplet_idx);
          high_risk_details.push_back({net_pair, collision_ratio});
        }
        break;
      }
    }

    // Log distribution summary.
    writeDebugLog("Collision Type Distribution:");
    writeDebugLog("  ALWAYS: " + std::to_string(always_count) +
                  " pairs (will be statically constrained)");
    writeDebugLog("  NEVER:  " + std::to_string(never_count) +
                  " pairs (no constraints needed)");
    writeDebugLog("  MAYBE:  " + std::to_string(maybe_count) + " pairs (" +
                  std::to_string(high_risk_count) + " high-risk, " +
                  std::to_string(maybe_count - high_risk_count) + " low-risk)");

    // Log high-risk pair details.
    if (!high_risk_details.empty()) {
      writeDebugLog(
          "\nHigh-Risk MAYBE Pairs (threshold=" +
          std::to_string(heuristic_options.collision_risk_threshold * 100.0) +
          "%):");

      // Sort by descending collision ratio.
      std::sort(
          high_risk_details.begin(), high_risk_details.end(),
          [](const auto &a, const auto &b) { return a.second > b.second; });

      for (const auto &detail : high_risk_details) {
        const auto &net_pair = detail.first;
        double ratio = detail.second;
        writeDebugLog("  Net pair (" + std::to_string(net_pair.first) + ", " +
                      std::to_string(net_pair.second) + "): " +
                      std::to_string(ratio * 100.0) + "% collision risk");
      }
    }

    // Log ALWAYS collision pairs.
    if (always_count > 0) {
      writeDebugLog("\nALWAYS Collision Pairs (static constraints):");
      int count = 0;
      for (const auto &entry :
           preanalysis_results.local_collision_types.at(chiplet_idx)) {
        if (entry.second == CollisionType::ALWAYS) {
          const auto &net_pair = entry.first;
          writeDebugLog("  Net pair (" + std::to_string(net_pair.first) + ", " +
                        std::to_string(net_pair.second) + ")");
          if (++count >= 20) {
            writeDebugLog("  ... and " + std::to_string(always_count - count) +
                          " more pairs");
            break;
          }
        }
      }
    }
  }
}

// Helper: compute collision ratio for a net pair.
double Heuristics::calculateCollisionRatio(int net1_id, int net2_id,
                                           int chiplet_idx) const {
  const NetInfo *net1_info = nullptr, *net2_info = nullptr;
  for (const auto &net : m_db.nets) {
    if (net.id == net1_id)
      net1_info = &net;
    if (net.id == net2_id)
      net2_info = &net;
  }
  if (!net1_info || !net2_info)
    return 0.0;

  const auto &tracks1 = (chiplet_idx == 1)
                            ? heuristic_results.feasible_tracks_Y.at(net1_id)
                            : heuristic_results.feasible_tracks_Z.at(net1_id);
  const auto &tracks2 = (chiplet_idx == 1)
                            ? heuristic_results.feasible_tracks_Y.at(net2_id)
                            : heuristic_results.feasible_tracks_Z.at(net2_id);

  auto [total_combinations, collision_combinations] =
      calculateCollisionStatistics(*net1_info, *net2_info, tracks1, tracks2,
                                   chiplet_idx);

  return total_combinations > 0
             ? static_cast<double>(collision_combinations) / total_combinations
             : 0.0;
}

void Heuristics::logDetailedTopologyAnalysis() {
  writeDebugLog("\n=== Detailed Global Topology Analysis ===");

  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    writeDebugLog("\n[Chiplet " + std::to_string(chiplet_idx) +
                  " Global Topology Analysis]");

    // Summary counters.
    int constant_l_count = 0, constant_r_count = 0, variable_count = 0;
    std::vector<std::pair<int, int>> constant_l_pairs, constant_r_pairs,
        variable_pairs;

    // Partition net pairs by topology type.
    for (const auto &entry :
         preanalysis_results.global_topology_types.at(chiplet_idx)) {
      const auto &net_pair = entry.first;
      const auto &topo_type = entry.second;

      switch (topo_type) {
      case TopologyType::CONSTANT_L:
        constant_l_count++;
        constant_l_pairs.push_back(net_pair);
        break;
      case TopologyType::CONSTANT_R:
        constant_r_count++;
        constant_r_pairs.push_back(net_pair);
        break;
      case TopologyType::VARIABLE:
        variable_count++;
        variable_pairs.push_back(net_pair);
        break;
      }
    }

    // Log distribution summary.
    writeDebugLog("Topology Type Distribution:");
    writeDebugLog("  CONSTANT_L: " + std::to_string(constant_l_count) +
                  " pairs (n always left of n')");
    writeDebugLog("  CONSTANT_R: " + std::to_string(constant_r_count) +
                  " pairs (n always right of n')");
    writeDebugLog("  VARIABLE:   " + std::to_string(variable_count) +
                  " pairs (requires Big-M constraints)");

    // Log CONSTANT_L pairs.
    if (!constant_l_pairs.empty()) {
      writeDebugLog("\nCONSTANT_L Pairs (net1 always left of net2):");
      int count = 0;
      for (const auto &pair : constant_l_pairs) {
        writeDebugLog("  (" + std::to_string(pair.first) + " <L " +
                      std::to_string(pair.second) + ")");
        if (++count >= 15) {
          writeDebugLog("  ... and " +
                        std::to_string(constant_l_pairs.size() - count) +
                        " more pairs");
          break;
        }
      }
    }

    // Log CONSTANT_R pairs.
    if (!constant_r_pairs.empty()) {
      writeDebugLog("\nCONSTANT_R Pairs (net1 always right of net2):");
      int count = 0;
      for (const auto &pair : constant_r_pairs) {
        writeDebugLog("  (" + std::to_string(pair.first) + " R> " +
                      std::to_string(pair.second) + ")");
        if (++count >= 15) {
          writeDebugLog("  ... and " +
                        std::to_string(constant_r_pairs.size() - count) +
                        " more pairs");
          break;
        }
      }
    }

    // Log VARIABLE pairs.
    if (!variable_pairs.empty()) {
      writeDebugLog("\nVARIABLE Pairs (require R-variable constraints):");
      int count = 0;
      for (const auto &pair : variable_pairs) {
        writeDebugLog("  (" + std::to_string(pair.first) + " ?<> " +
                      std::to_string(pair.second) + ")");
        if (++count >= 15) {
          writeDebugLog("  ... and " +
                        std::to_string(variable_pairs.size() - count) +
                        " more pairs");
          break;
        }
      }
    }
  }

  // Mirror symmetry analysis across the two chiplets.
  writeDebugLog("\n[Mirror Symmetry Analysis]");
  int symmetric_pairs = 0, asymmetric_pairs = 0, forbidden_pairs = 0;

  for (const auto &entry1 : preanalysis_results.global_topology_types.at(1)) {
    const auto &net_pair = entry1.first;
    const auto &type1 = entry1.second;
    const auto &type2 =
        preanalysis_results.global_topology_types.at(2).at(net_pair);

    // Evaluate cross-chiplet planar mirror symmetry.
    bool is_symmetric = (type1 == TopologyType::CONSTANT_L &&
                         type2 == TopologyType::CONSTANT_R) ||
                        (type1 == TopologyType::CONSTANT_R &&
                         type2 == TopologyType::CONSTANT_L);
    bool requires_variable =
        (type1 == TopologyType::VARIABLE || type2 == TopologyType::VARIABLE);
    bool is_forbidden = !is_symmetric && !requires_variable;

    if (is_symmetric) {
      symmetric_pairs++;
    } else if (requires_variable) {
      asymmetric_pairs++;
    } else {
      forbidden_pairs++;
    }
  }

  writeDebugLog("Mirror symmetry compatibility:");
  writeDebugLog("  Symmetric pairs: " + std::to_string(symmetric_pairs) +
                " (no constraints needed)");
  writeDebugLog("  Variable pairs:  " + std::to_string(asymmetric_pairs) +
                " (R + R' = b constraints)");
  writeDebugLog("  Forbidden pairs: " + std::to_string(forbidden_pairs) +
                " (a + a' <= 1 constraints)");
}
