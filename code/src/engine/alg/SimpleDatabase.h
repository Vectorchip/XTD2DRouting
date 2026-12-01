#ifndef SIMPLE_DATABASE_H
#define SIMPLE_DATABASE_H

#include "engine/model/enums.h"
#include <map>
#include <string>
#include <vector>

namespace d2d {
namespace db {
class DesignDB;
} // namespace db
} // namespace d2d

// Forward declarations for internal routing model integration
namespace cr {
class Design;
class Mpair;
}

// --- Core Geometric Data Structures ---

/**
 * @brief 2D coordinate point representation
 */
struct Point2D {
  int x, y;
  Point2D(int x = 0, int y = 0) : x(x), y(y) {}

  bool operator==(const Point2D &other) const {
    return x == other.x && y == other.y;
  }
};

/**
 * @brief Rectangular bounding box representation
 */
struct Box {
  Box() : ll(0, 0), ur(0, 0) {}
  Point2D ll; // Lower-left corner
  Point2D ur; // Upper-right corner

  Box(double llx, double lly, double urx, double ury)
      : ll(llx, lly), ur(urx, ury) {}

  double width() const { return ur.x - ll.x; }
  double height() const { return ur.y - ll.y; }
  double llx() const { return ll.x; }
  double lly() const { return ll.y; }
  double urx() const { return ur.x; }
  double ury() const { return ur.y; }
};

/**
 * @brief 1D range for projection and track ranges
 */
struct Range1D {
  double min, max;

  Range1D(double min_val = 0.0, double max_val = 0.0)
      : min(min_val), max(max_val) {}

  double length() const { return max - min; }
  Point2D center() const { return Point2D((min + max) / 2.0, 0); }
  bool overlaps(const Range1D &other) const {
    return !(max <= other.min || min >= other.max);
  }
};

// --- Physical Layout Data Structures ---

/**
 * @brief Chiplet layout information with die edge orientation
 */
struct ChipletLayout {
  int chiplet_idx;               // Chiplet index
  Box box;                       // Bounding box in global coordinates
  cr::Orient die_edge_direction; // Absolute die-edge orientation in degrees

  ChipletLayout() : chiplet_idx(-1), box(), die_edge_direction(cr::Orient::N) {}
};
/**
 * @brief Bump information with absolute and relative coordinates
 */
struct BumpInfo {
  Point2D absolute_pos; // Absolute physical coordinates in global system
  Point2D relative_pos; // Relative coordinates to die edge coordinate system

  BumpInfo() : absolute_pos(0, 0), relative_pos(0, 0) {}
  BumpInfo(double x, double y) : absolute_pos(x, y), relative_pos(0, 0) {}
};

/**
 * @brief Track geometric information in die edge coordinate system
 */
struct TrackInfo {
  int track_id;        // Track index
  Range1D coord_range; // Track coordinate range along die edge direction

  TrackInfo() : track_id(-1), coord_range(0, 0) {}
  TrackInfo(int id, double min_coord, double max_coord)
      : track_id(id), coord_range(min_coord, max_coord) {}
};

/**
 * @brief Physical design parameters
 */
struct PhysicalParams {
  int h_bump_pitch; // Horizontal bump pitch (X direction)
  int v_bump_pitch; // Vertical bump pitch (Y direction)
  int via_radius;   // Via radius

  PhysicalParams() : h_bump_pitch(0), v_bump_pitch(0) {}
};

// --- Input Data Structures ---

/**
 * @brief Individual net information with bump grid coordinates and physical
 * positions
 */
struct NetInfo {
  int id;                // Unique net identifier
  int c1, r1;            // Bump grid coordinates on Chiplet 1 (col, row)
  int c2, r2;            // Bump grid coordinates on Chiplet 2 (col, row)
  BumpInfo bump1, bump2; // Physical information for both bumps
  std::string route_class = "default";
  bool xt_critical = false;
};

/**
 * @brief Technology and design parameters
 */
struct TechInfo {
  int num_layers = 0; // Number of available routing layers
  int cap_v_1 = 0;    // Effective Chiplet 1 vertical capacity used by ILP
  int cap_v_2 = 0;    // Effective Chiplet 2 vertical capacity used by ILP
  int cap_v_1_max = 0; // Raw Chiplet 1 vertical capacity from TrackManager
  int cap_v_2_max = 0; // Raw Chiplet 2 vertical capacity from TrackManager
  int cap_h_1 = 0;     // Chiplet 1 horizontal channel capacity
  int cap_h_2 = 0;     // Chiplet 2 horizontal channel capacity
  int theoretical_max_nets_per_layer_1 = 0;
  int theoretical_max_nets_per_layer_2 = 0;
  int min_routing_layers_required = 1;
  double cap_v_1_scale = 1.0;
  double cap_v_2_scale = 1.0;

  // [MODIFIED] Added new parameters for detailed routing MILP
  int via_segment_gap = 0; // distance between via and segment center
  int wire_width = 0;      // Wire width
  int min_pitch = 0;       // Minimum wire pitch
};

/**
 * @brief Chiplet dimension and layout information
 */
struct ModuleContext {
  std::string name;               // Module name (for logging/debug)
  int chiplet_idx;                // Chiplet index
  int num_cols = 0;               // Number of bump columns
  int num_rows = 0;               // Number of bump rows
  int v_track_capacity = 0;       // Vertical track capacity
  int h_track_capacity = 0;       // Horizontal track capacity
  PhysicalParams physical_params; // Physical design parameters
  cr::Orient die_edge_direction;  // Die edge direction
  Box bounding_box;               // Cached bounding box (global coordinates)

  std::vector<Point2D> bump_positions_abs; // Module bumps (absolute coords)
  std::vector<Point2D> bump_positions_rel; // Module bumps (relative coords)
  std::vector<TrackInfo> tracks;           // Cached track geometry
};

struct ModulePairInfo {
  ModuleContext module1;
  ModuleContext module2;
  ChipletLayout chiplet1_layout;
  ChipletLayout chiplet2_layout;

  ModuleContext &module(int chiplet_idx) {
    if (module1.chiplet_idx == chiplet_idx) {
      return module1;
    } else {
      return module2;
    }
  }
  const ModuleContext &module(int chiplet_idx) const {
    if (module1.chiplet_idx == chiplet_idx) {
      return module1;
    } else {
      return module2;
    }
  }
  ChipletLayout &chiplet(int chiplet_idx) {
    if (chiplet1_layout.chiplet_idx == chiplet_idx) {
      return chiplet1_layout;
    } else {
      return chiplet2_layout;
    }
  }
  const ChipletLayout &chiplet(int chiplet_idx) const {
    if (chiplet1_layout.chiplet_idx == chiplet_idx) {
      return chiplet1_layout;
    } else {
      return chiplet2_layout;
    }
  }
};

// --- ILP Solution Data Structures ---

/**
 * @brief Individual net routing assignment from ILP solution
 */
struct RoutingAssignment {
  int net_id;  // Net ID
  int layer;   // Assigned routing layer
  int y_track; // Selected escape column on Chiplet 1
  int z_track; // Selected escape column on Chiplet 2
};

// --- Final Routing Solution Data Structures ---

/**
 * @brief Simplified wire segment representation for final output
 */
struct WireSegment {
  int net_id; // Net this segment belongs to
  int layer;  // Routing layer
  std::vector<Point2D>
      waypoints;     // Ordered waypoint coordinates in global system
  double wire_width; // Wire width

  WireSegment() : net_id(-1), layer(-1), wire_width(1.0) {}
};

/**
 * @brief Via information for final output
 */
struct ViaPoint {
  int net_id;       // Net this via belongs to
  int layer;        // Via layer
  Point2D position; // Via position in global coordinates

  ViaPoint() : net_id(-1), layer(-1) {}
};

/**
 * @brief Complete routing solution with ILP assignments and physical
 * implementation
 */
struct RoutingSolution {
  // ILP solution assignments
  std::vector<RoutingAssignment> assignments; // All successfully routed nets
  std::map<int, RoutingAssignment>
      net_id_to_assignments;      // Net ID to assignment mapping
  std::vector<int> unrouted_nets; // All unroutable nets
  double total_cost;              // Objective function value

  // Track net ordering from ILP solution
  // track_net_orders[chiplet_idx][layer][track] = [ordered_net_ids]
  std::map<int, std::map<int, std::map<int, std::vector<int>>>>
      track_net_orders;

  // Physical routing implementation (final output)
  std::vector<WireSegment> wire_segments; // Complete wire segments for each net
  std::vector<ViaPoint> vias;             // All via points
  std::map<int, std::vector<int>>
      net_to_segments; // Net ID to segment indices mapping
  std::map<int, std::vector<int>> net_to_vias; // Net ID to via indices mapping
};

// --- Configuration Structures ---

/**
 * @brief Solver configuration options
 */
struct SolverOptions {
  int used_routing_layers = 0; // Number of routing layers to use
  int max_routing_layers =
      0; // Maximum available routing layers (default: tech_params.num_layers)
  int milp_threads = 1;  // MindOpt thread count (0 = solver automatic)
  int max_iterations = 10; // Maximum iterative solving attempts
  // Coordinate solver Stage-1 MIP relative gap.
  double coord_stage1_gap = 0.1;
  // Coordinate solver Stage-2 MIP relative gap.
  double coord_stage2_gap = 0.1;
  double coord_crosstalk_weight = 0.5;
  double coord_jog_weight = 0.01;
  double coord_worst_xt_weight = 0.15;
  double coord_spacing_exponent = 3.0;
  int coord_pwl_points = 6;
  std::string coord_pwl_placement = "geometric";
  bool coord_uniform_spacing = false;
  bool require_all_routing_layers = false;
  std::string vertical_capacity_mode = "window";
  std::string grid_solver = "mindopt";
  bool use_track_constraints =
      true; // Enable heuristic feasible track restrictions
  bool use_high_risk_analysis =
      false; // Only add static local collision constraints for high-risk pairs
  bool debug_mode = false;          // Enable debug mode
  std::string log_file_prefix = ""; // Log file prefix
};

// --- Main Database Class ---

/**
 * @class SimpleDatabase
 * @brief Centralized data management for 2.5D Chiplet escape routing
 *
 * This class serves as the primary data interface, handling:
 * 1. Input data loading from CGR database
 * 2. Geometric processing and coordinate transformations
 * 3. Solution storage and management
 * 4. Interface to external database systems
 */
class SimpleDatabase {
public:
  // Input data members (public for direct access by algorithms)
  std::vector<NetInfo> nets;
  TechInfo tech_params;
  ModulePairInfo module_dims;

public:
  SimpleDatabase();
  ~SimpleDatabase();

  // --- Core Interface Methods ---

  /**
   * @brief Load data from external CGR database system
   * @return bool True if loading succeeds
   */
  bool loadDataFromDBBase();

  /**
   * @brief Set CGR design data reference for database loading
   * @param design Pointer to CGR design data
   */
  void setCGRDesign(void *design);
  void setTargetMpair(void *mpair);
  void setNativeDB(d2d::db::DesignDB *native_db);

  /**
   * @brief Write routing solution back to external database system
   * @return bool True if write-back succeeds
   */
  bool writeDataToDBBase();

  /**
   * @brief Set pointer to final routing solution for write-back
   * @param solution Pointer to RoutingSolution owned by solver/engine
   */
  void setFinalSolution(const RoutingSolution *solution) {
    m_final_solution = solution;
  }

  /**
   * @brief Print current database contents for debugging
   */
  void printSummary();

  // --- Geometric Processing Interface ---

  /**
   * @brief Initialize geometric information and compute track coordinates
   * @return bool True if initialization succeeds
   */
  bool initializeGeometry();

  /**
   * @brief Calculate track geometry information for specified chiplet
   * @param chiplet_idx Chiplet index (1 or 2)
   * @return std::vector<TrackInfo> List of track information
   */
  std::vector<TrackInfo> calculateTrackGeometry(int chiplet_idx);

  /**
   * @brief Return the number of routing tracks available on one module edge.
   * Includes the two outer extension tracks when geometry is initialized.
   */
  int getRoutingTrackCount(int chiplet_idx) const;

  /**
   * @brief Compute the minimum routing layer count allowed by raw vertical
   * capacity.
   */
  int getTheoreticalMinRoutingLayers() const;

  /**
   * @brief Apply SI-aware vertical capacity derating for the current layer
   * budget.
   */
  void applySignalIntegrityAwareVerticalCapacity(int routing_layers);

  /**
   * @brief Calculate net projection area onto specified chiplet's escape edge
   * @param net_info Net information
   * @param chiplet_idx Chiplet index (1 or 2)
   * @return Range1D Projection area range
   */
  Range1D calculateNetProjectionArea(const NetInfo &net_info, int chiplet_idx);

  /**
   * @brief Normalize chiplet layout (unify escape edge to bottom direction)
   * @param layout Layout to be normalized
   * @return ChipletLayout Normalized layout
   */
  ChipletLayout normalizeChipletLayout(ChipletLayout &layout);

  /**
   * @brief Transform relative die edge coordinates to absolute physical
   * coordinates
   * @param relative_point Relative coordinate point to die edge
   * @param chiplet_idx Chiplet index (1 or 2)
   * @return Point2D Absolute physical coordinate point
   */
  Point2D transformToAbsolute(const Point2D &relative_point, int chiplet_idx);

  /**
   * @brief Transform absolute physical coordinates to relative die edge
   * coordinates
   * @param absolute_point Absolute physical coordinate point
   * @param chiplet_idx Chiplet index (1 or 2)
   * @return Point2D Relative coordinate point to die edge
   */
  Point2D transformToRelative(const Point2D &absolute_point, int chiplet_idx);

  // --- Utility Methods ---

  /**
   * @brief Efficiently find net information to avoid repeated traversal
   * @param net_id Net ID to search for
   * @return const NetInfo* Pointer to found net information, nullptr if not
   * found
   */
  const NetInfo *findNetInfo(int net_id) const;
  bool isNetXTCritical(int net_id) const;

  /**
   * @brief Return net name with endpoint pins for debug logs.
   * @param net_id Net ID.
   * @return Formatted net label.
   */
  std::string getNetDebugLabel(int net_id) const;

private:
  // Routing model and native physical DB references
  cr::Design *m_cgr_design;
  cr::Mpair *m_target_mpair;
  d2d::db::DesignDB *m_native_db = nullptr;

  // Efficient net indexing for fast lookup
  mutable std::map<int, const NetInfo *> m_net_index; // net_id -> NetInfo*
  mutable bool m_net_index_built; // Whether index has been built

  // Final solution pointer provided by solver/engine for write-back
  const RoutingSolution *m_final_solution = nullptr;
};

#endif // SIMPLE_DATABASE_H
