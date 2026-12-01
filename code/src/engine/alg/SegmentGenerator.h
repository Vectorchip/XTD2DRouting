#ifndef SEGMENT_GENERATOR_H
#define SEGMENT_GENERATOR_H

#include "SimpleDatabase.h"
#include <fstream>
#include <map>
#include <vector>

// Forward declarations
class ILPSolver;
class Heuristics;
class CoordinateSolver; // [NEW] Forward declaration for the new solver
struct GridEdge;

// --- Grid and Segment Data Structures ---
// These structures are used exclusively by SegmentGenerator and moved from
// SimpleDatabase

/**
 * @brief Grid coordinate structure
 */
struct GridCoord {
  int row, col; // Grid row and column coordinates (0-based)

  GridCoord(int r = 0, int c = 0) : row(r), col(c) {}

  bool operator<(const GridCoord &other) const {
    return row < other.row || (row == other.row && col < other.col);
  }

  bool operator==(const GridCoord &other) const {
    return row == other.row && col == other.col;
  }
};

/**
 * @brief Direction enumeration for grid edges
 */
enum class Direction { UP, DOWN, LEFT, RIGHT };

/**
 * @brief Grid edge type enumeration
 */
enum class GridEdgeType { HORIZONTAL, VERTICAL, UNKNOWN };

/**
 * @brief Corner enumeration for grid corners
 */
enum class Corner {
  UL, // Upper-left corner
  UR, // Upper-right corner
  DL, // Lower-left corner
  DR  // Lower-right corner
};

/**
 * @brief Net path type within a grid cell
 */
enum class NetPathTypeInGrid {
  UL_TO_R, // From upper-left via to right (from UL corner via outward right)
  UR_TO_L, // From upper-right via to left (from UR corner via outward left)
  UL_TO_D, // From upper-left via downward (from UL corner via outward down)
  UR_TO_D, // From upper-right via downward (from UR corner via outward down)
  L_TO_R,  // From left to right
  R_TO_L,  // From right to left
  U_TO_D,  // From up to down
  L_TO_D,  // From left to down (bending at lower-left corner)
  R_TO_D,  // From right to down (bending at lower-right corner)
  OTHERS
};

/**
 * @brief Segment endpoint type
 */
enum class SegmentEndType {
  VIA,           // Connected to via
  GRID_BOUNDARY, // Connected to grid boundary
  TRACK_ESCAPE   // Connected to escape track
};

/**
 * @brief Segment type enumeration for hierarchical segment structure
 */
enum class SegmentType {
  GRID_LEVEL,     // Grid-internal segment
  CHIPLET1_LEVEL, // Chiplet1-internal segment (connecting all grids in
                  // chiplet1)
  CHIPLET2_LEVEL, // Chiplet2-internal segment (connecting all grids in
                  // chiplet2)
  AREA_LEVEL,     // Area region segment (connecting between two chiplets)
  COMPLETE_LEVEL  // Complete segment (chiplet1 + area + chiplet2)
};

/**
 * @brief Via information for segment generation
 */
struct ViaInfo {
  int net_id;         // Net this via belongs to
  int layer;          // Via layer
  int chiplet_idx;    // Via chiplet (1 or 2)
  int via_row;        // Via row coordinate (corresponding to bump row)
  int via_col;        // Via column coordinate (corresponding to bump column)
  Point2D pos;        // Via position in die_edge coordinate system
  Point2D local_pos;  // Via local position within grid (relative to grid
                      // lower-left corner)
  bool is_escape_via; // Whether this is an escape via (connected to track)

  ViaInfo()
      : net_id(-1), layer(-1), chiplet_idx(-1), via_row(-1), via_col(-1),
        is_escape_via(false) {}
};

/**
 * @brief Segment endpoint information
 */
struct SegmentEndpoint {
  SegmentEndType type;
  Point2D position; // Endpoint position in current grid local coordinates
  int via_id;       // Via ID if type is VIA

  SegmentEndpoint() : type(SegmentEndType::GRID_BOUNDARY), via_id(-1) {}
};

/**
 * @brief Wire segment information for hierarchical segment generation
 */
struct SegmentInfo {
  int net_id;               // Net this segment belongs to
  int layer;                // Layer this segment is on
  SegmentType segment_type; // Segment type
  int chiplet_idx; // Chiplet this segment belongs to (valid for GRID_LEVEL and
                   // CHIPLET_LEVEL)
  GridCoord grid_pos;          // Grid position (valid for GRID_LEVEL)
  SegmentEndpoint start_point; // Start endpoint
  SegmentEndpoint end_point;   // End endpoint
  std::vector<Point2D>
      waypoints;     // Path points (coordinate system depends on segment_type)
  double wire_width; // Wire width

  // [NEW] Iterative optimization fields
  bool is_movable = false;      // Whether this segment is movable in repulsion
  double offset_primary = 0.0;  // Primary DOF (x for U_TO_D, y for L_TO_R)
  double offset_secondary = 0.0; // Reserved for advanced shapes

  SegmentInfo()
      : net_id(-1), layer(-1), segment_type(SegmentType::GRID_LEVEL),
        chiplet_idx(-1), wire_width(0.0) {}
};

// [NEW] Local polyline segment for distance computation in iterative solver
struct LocalLineSegment {
  Point2D a; // local coordinates within grid
  Point2D b; // local coordinates within grid
  LocalLineSegment() : a(0, 0), b(0, 0) {}
  LocalLineSegment(const Point2D &p0, const Point2D &p1) : a(p0), b(p1) {}
};

/**
 * @brief Complete segment routing solution (intermediate result)
 */
struct SegmentSolution {
  std::vector<ViaInfo> vias; // All via information
  std::vector<SegmentInfo>
      segments; // All segment information (including all types)

  SegmentSolution() = default;
};

/**
 * @brief Net information on grid edges
 */
struct GridEdgeNets {
  std::vector<int> net_ids;                      // Ordered list of net IDs
  std::vector<NetPathTypeInGrid> net_path_types; // Corresponding path types

  void addNet(int net_id, NetPathTypeInGrid path_type) {
    net_ids.push_back(net_id);
    net_path_types.push_back(path_type);
  }

  void clear() {
    net_ids.clear();
    net_path_types.clear();
  }

  int size() const { return net_ids.size(); }
  bool empty() const { return net_ids.empty(); }
};

/**
 * @brief Grid information structure
 */
struct GridInfo {
  GridCoord coord;     // Grid coordinates
  int layer;           // Grid layer
  Box physical_bounds; // Grid physical bounds (in die_edge coordinate system)
  std::vector<int> via_ids;     // List of all via IDs in this grid
  std::vector<int> segment_ids; // List of all segment IDs in this grid
  bool is_track_boundary;       // Whether this is a track boundary grid
  int associated_track; // Associated track ID (if is_track_boundary is true)

  // Net information on edges inside this grid
  std::map<Direction, GridEdgeNets> edge_nets;

  // References to actual GridEdge entities (replaced individual edge_nets)
  std::map<Direction, GridEdge *>
      adjacent_edges; // Pointers to GridEdge entities

  // Via markers at four corners
  std::map<Corner, bool> corner_vias; // Via markers indexed by Corner

  GridInfo()
      : layer(-1), physical_bounds(0, 0, 0, 0), is_track_boundary(false),
        associated_track(-1) {
    // Initialize edge references to null
    adjacent_edges[Direction::UP] = nullptr;
    adjacent_edges[Direction::DOWN] = nullptr;
    adjacent_edges[Direction::LEFT] = nullptr;
    adjacent_edges[Direction::RIGHT] = nullptr;

    // Initialize corner via markers
    corner_vias[Corner::UL] = false;
    corner_vias[Corner::UR] = false;
    corner_vias[Corner::DL] = false;
    corner_vias[Corner::DR] = false;
  }

  // Get edge net information for specified direction
  GridEdgeNets &getEdgeNets(Direction direction) {
    return edge_nets[direction];
  }
  // Get pointer to adjacent edge (will be implemented with full GridEdge
  // definition)
  GridEdge *getAdjacentEdge(Direction direction) {
    auto it = adjacent_edges.find(direction);
    return (it != adjacent_edges.end()) ? it->second : nullptr;
  }

  const GridEdge *getAdjacentEdge(Direction direction) const {
    auto it = adjacent_edges.find(direction);
    return (it != adjacent_edges.end()) ? it->second : nullptr;
  }

  // Set corner via marker
  void setViaAtCorner(Corner corner, bool has_via) {
    corner_vias[corner] = has_via;
  }

  bool hasViaAtCorner(Corner corner) const {
    auto it = corner_vias.find(corner);
    return it != corner_vias.end() ? it->second : false;
  }
};

/**
 * @brief Grid edge coordinate representation
 */
struct GridEdgeCoord {
  int row, col;      // Grid edge coordinates
  int layer;         // Layer information
  GridEdgeType type; // Edge direction (HORIZONTAL or VERTICAL)

  GridEdgeCoord(int r = 0, int c = 0, GridEdgeType type = GridEdgeType::UNKNOWN,
                int l = 0)
      : row(r), col(c), layer(l), type(type) {}

  bool operator<(const GridEdgeCoord &other) const {
    if (row != other.row)
      return row < other.row;
    if (col != other.col)
      return col < other.col;
    if (layer != other.layer)
      return layer < other.layer;
    return type < other.type;
  }

  bool operator==(const GridEdgeCoord &other) const {
    return row == other.row && col == other.col && layer == other.layer &&
           type == other.type;
  }
};

// [NEW] Added structures for strong coupling analysis, as per Task 2
/**
 * @brief Defines the type of coupling between two adjacent nets.
 */
enum class CouplingType {
  NONE,          // No coupling
  EDGE_INTERNAL, // Nets are adjacent within the same edge
  EDGE_ADJACENT  // Nets are on adjacent edges (cross-edge coupling)
};

/**
 * @brief Stores pre-calculated information about a pair of strongly coupled
 * nets on a single chiplet.
 */
struct StrongCouplingPair {
  int net1_id, net2_id;
  int chiplet_idx;

  // Estimated parallel lengths
  double parallel_length_horizontal = 0.0;
  double parallel_length_vertical = 0.0;

  // Coupling types for horizontal and vertical path segments
  CouplingType type_horizontal_path = CouplingType::NONE;
  CouplingType type_vertical_path = CouplingType::NONE;

  // For debugging and length calculation: the edges where coupling occurs
  std::vector<GridEdgeCoord> coupled_horizontal_edges;
  std::vector<GridEdgeCoord> coupled_vertical_edges;
};

/**
 * @brief Stores pre-calculated information about coupling in the area between
 * chiplets.
 */
struct AreaCouplingInfo {
  int net1_id, net2_id;
  double parallel_length_area = 0.0;
};

/**
 * @brief Grid point coordinate for Via mapping
 */
struct GridPoint {
  int row, col;

  GridPoint(int r = 0, int c = 0) : row(r), col(c) {}

  bool operator<(const GridPoint &other) const {
    return row < other.row || (row == other.row && col < other.col);
  }

  bool operator==(const GridPoint &other) const {
    return row == other.row && col == other.col;
  }
};

/**
 * @brief Grid edge information structure
 */
struct GridEdge {
  GridEdgeCoord coord;      // Edge coordinate and direction
  int chiplet_idx;          // Chiplet this edge belongs to
  int layer;                // Layer this edge is on
  std::vector<int> net_ids; // Nets passing through this edge

  // [MODIFIED] Added length and a map to store MILP results, as per Task 1
  double length;            // Physical length of the edge
  std::map<int, double>
      net_coordinates; // Stores x(n,e) result from MILP solver

  // Adjacent grids that share this edge
  GridCoord
      left_or_up_grid; // Grid on left (for vertical) or up (for horizontal)
  GridCoord right_or_down_grid; // Grid on right (for vertical) or down (for
                                // horizontal)

  // Net positions on the edge (1D coordinate along edge, 0-based index)
  std::map<int, int> net_positions; // net_id -> position_index

  GridEdge() : chiplet_idx(-1), layer(-1), length(0.0) {}

  // Helper methods
  bool isHorizontal() const { return coord.type == GridEdgeType::HORIZONTAL; }
  bool isVertical() const { return coord.type == GridEdgeType::VERTICAL; }

  // Get the two endpoint grid points of this edge
  std::pair<GridPoint, GridPoint> getEndpoints() const {
    if (isHorizontal()) {
      // Horizontal edge: connects (row, col) to (row, col+1)
      return {GridPoint(coord.row, coord.col),
              GridPoint(coord.row, coord.col + 1)};
    } else {
      // Vertical edge: connects (row, col) to (row+1, col)
      return {GridPoint(coord.row, coord.col),
              GridPoint(coord.row + 1, coord.col)};
    }
  }
};

/**
 * @brief Chiplet grid edge system for efficient edge management
 */
struct ChipletGridEdgeSystem {
  int chiplet_idx;
  int num_layers;

  // Edge storage: [layer][direction][row][col] = GridEdge
  // HORIZONTAL edges: direction=0, connects grids horizontally
  // VERTICAL edges: direction=1, connects grids vertically
  std::vector<std::vector<std::vector<std::vector<GridEdge>>>> edges;

  // Dimensions for edge arrays
  int num_h_edge_rows; // Number of rows for horizontal edges
  int num_h_edge_cols; // Number of cols for horizontal edges
  int num_v_edge_rows; // Number of rows for vertical edges
  int num_v_edge_cols; // Number of cols for vertical edges

  ChipletGridEdgeSystem()
      : chiplet_idx(0), num_layers(0), num_h_edge_rows(0), num_h_edge_cols(0),
        num_v_edge_rows(0), num_v_edge_cols(0) {}

  // Initialize edge system
  void initialize(int chiplet_id, int grid_rows, int grid_cols, int layers);

  // Get horizontal edge
  GridEdge *getHorizontalEdge(int layer, int row, int col) {
    if (layer >= 0 && layer < num_layers && row >= 0 && row < num_h_edge_rows &&
        col >= 0 && col < num_h_edge_cols) {
      return &edges[layer][0][row][col];
    }
    return nullptr;
  }

  // Get vertical edge
  GridEdge *getVerticalEdge(int layer, int row, int col) {
    if (layer >= 0 && layer < num_layers && row >= 0 && row < num_v_edge_rows &&
        col >= 0 && col < num_v_edge_cols) {
      return &edges[layer][1][row][col];
    }
    return nullptr;
  }

  // Get edge by coordinate (using layer from edge_coord)
  GridEdge *getEdge(const GridEdgeCoord &edge_coord) {
    if (edge_coord.type == GridEdgeType::HORIZONTAL) {
      return getHorizontalEdge(edge_coord.layer, edge_coord.row,
                               edge_coord.col);
    } else if (edge_coord.type == GridEdgeType::VERTICAL) {
      return getVerticalEdge(edge_coord.layer, edge_coord.row, edge_coord.col);
    }
    return nullptr;
  }

  // Backward compatibility: Get edge by coordinate with explicit layer
  GridEdge *getEdge(int layer, const GridEdgeCoord &edge_coord) {
    if (edge_coord.type == GridEdgeType::HORIZONTAL) {
      return getHorizontalEdge(layer, edge_coord.row, edge_coord.col);
    } else if (edge_coord.type == GridEdgeType::VERTICAL) {
      return getVerticalEdge(layer, edge_coord.row, edge_coord.col);
    }
    return nullptr;
  }

  // [NEW] Added functions to get adjacent edges, as per Task 3
  GridEdge *getLeftAdjacentEdge(const GridEdge *edge);
  GridEdge *getRightAdjacentEdge(const GridEdge *edge);
};

/**
 * @brief Chiplet grid system
 */
struct ChipletGridSystem {
  int chiplet_idx;   // Chiplet index (1 or 2)
  int num_grid_rows; // Number of grid rows (num_rows + 1)
  int num_grid_cols; // Number of grid columns (num_cols + 1)
  int num_layers;    // Number of layers
  std::vector<std::vector<std::vector<GridInfo>>>
      grids; // Grid matrix [layer][row][col]

  // Grid query and access methods
  GridInfo &getGrid(int layer, int row, int col) {
    return grids[layer][row][col];
  }

  const GridInfo &getGrid(int layer, int row, int col) const {
    return grids[layer][row][col];
  }

  bool isValidGrid(int layer, int row, int col) const {
    return layer >= 0 && layer < num_layers && row >= 0 &&
           row < num_grid_rows && col >= 0 && col < num_grid_cols;
  }

  ChipletGridSystem()
      : chiplet_idx(0), num_grid_rows(0), num_grid_cols(0), num_layers(0) {}
};

struct ChipletGridPointSystem {
  int chiplet_idx;
  int num_grid_rows;
  int num_grid_cols;
  int num_layers;
  std::vector<std::vector<std::vector<Point2D>>> grid_points;
};

/**
 * @class SegmentGenerator
 * @brief Responsible for generating detailed wire segments based on ILP
 * solution results
 *
 * Main functions:
 * 1. Create Grid system for each chiplet on each layer based on bump
 * coordinates
 * 2. Analyze nets passing through each Grid
 * 3. Generate concrete wire segments for each Grid
 * 4. Ensure continuity between adjacent Grids
 * 5. Handle Via and escape track connections
 */
class SegmentGenerator {
public:
  /**
   * @brief Constructor
   * @param db Database reference
   * @param solver ILP solver reference (for accessing solution results)
   * @param heuristics Heuristics algorithm reference
   * @param options Solver options
   */
  SegmentGenerator(SimpleDatabase &db, const ILPSolver &solver,
                   const Heuristics &heuristics, const SolverOptions &options);

  /**
   * @brief Destructor
   */
  ~SegmentGenerator();

  /**
   * @brief Run segment generation algorithm
   * @return bool True if generation succeeds
   */
  bool generateSegments();

  /**
   * @brief Get generated segment solution
   * @return const SegmentSolution& Constant reference to segment solution
   */
  const SegmentSolution &getSegmentSolution() const {
    return m_segment_solution;
  }

  /**
   * @brief Convert intermediate segment solution to final wire segments for
   * database
   * @param final_solution Output parameter for final routing solution
   * @return bool True if conversion succeeds
   */
  bool convertToFinalSolution(RoutingSolution &final_solution);

  // [NEW] Added high-level interfaces for MILP constraint building, as per Task
  // 3
  /**
   * @brief Checks if a via exists at a specified endpoint of an edge.
   * @param edge The edge to check.
   * @param is_start_endpoint True to check the start point, false for the end
   * point (based on positive direction).
   * @param via_net_id Output parameter, filled with the net ID of the via if
   * found.
   * @return True if a via exists, false otherwise.
   */
  bool isViaAtEdgeEndpoint(const GridEdge *edge, bool is_start_endpoint,
                           int &via_net_id) const;

  /**
   * @brief Retrieves the pre-computed ordered list of nets on a given edge.
   * @param edge The edge to query.
   * @return A pointer to the GridEdgeNets structure, or nullptr if not found or
   * empty.
   */
  const GridEdgeNets *getOrderedNetsOnEdge(const GridEdge *edge) const;

  /**
   * @brief Get Via information at both endpoints of a GridEdge.
   * @param edge Pointer to GridEdge.
   * @param layer Layer number.
   * @return Via IDs at start and end points.
   */
  std::pair<std::vector<int>, std::vector<int>>
  getEdgeEndpointVias(const GridEdge *edge, int layer) const;

  /**
   * @brief Whether a routed net may touch this edge with a 45-degree segment.
   * @param edge Pointer to GridEdge.
   * @param net_id Net on the edge.
   * @return True when projected spacing must be considered.
   */
  bool netMayUseDiagonalAtEdge(const GridEdge *edge, int net_id) const;

  /**
   * @brief Get required foreign-via clearance on an edge for a specific net.
   * @param edge Pointer to GridEdge.
   * @param net_id Net on the edge.
   * @return Clearance measured along the edge coordinate axis.
   */
  double getForeignViaClearanceOnEdge(const GridEdge *edge, int net_id) const;

  // [NEW] Added global analysis methods for Phase 2
  /**
   * @brief Run global coupling analysis to identify strongly coupled nets and
   * calculate parallel lengths.
   * @return bool True if successful.
   */
  bool runGlobalAnalysis();

  // --- Public Access Methods for CoordinateSolver ---
  /**
   * @brief Get the grid edge system for a specific chiplet.
   * @param chiplet_idx Chiplet index (1 or 2).
   * @return Reference to the ChipletGridEdgeSystem.
   */
  ChipletGridEdgeSystem &getGridEdgeSystem(int chiplet_idx);

  /**
   * @brief Determine the sequence of edges a net traverses.
   * @param net_id The net ID.
   * @param chiplet_idx The chiplet index.
   * @param layer The layer.
   * @return std::vector<GridEdgeCoord> The ordered list of edge coordinates.
   */
  std::vector<GridEdgeCoord> determineNetEdgePath(int net_id, int chiplet_idx,
                                                  int layer);

  // --- Public Access to Analysis Results ---
  std::map<int, std::vector<StrongCouplingPair>> m_strong_coupling_pairs;
  std::vector<AreaCouplingInfo> m_area_coupling_info;

  // --- Public Access to Routing Data ---
  /**
   * @brief Get all nets with their assigned layers for MILP processing.
   * @return std::vector<std::pair<int, int>> Vector of {net_id, layer} pairs.
   */
  std::vector<std::pair<int, int>> getRoutedNetsWithLayers() const;

  /**
   * @brief Public read-only accessor for cached grid path type.
   * This wrapper is used by CoordinateSolver when building MILP constraints.
   */
  NetPathTypeInGrid queryNetPathTypeInGrid(int net_id, int chiplet_idx,
                                           const GridCoord &grid_coord) const {
    return getNetPathTypeInGrid(net_id, chiplet_idx, grid_coord);
  }

  /**
   * @brief Public read-only accessor for net IDs in a grid.
   * This wrapper is used by CoordinateSolver when building MILP constraints.
   */
  const std::vector<int> *queryNetsInGrid(int chiplet_idx,
                                          const GridCoord &grid_coord,
                                          int layer) const {
    return getNetsInGrid(chiplet_idx, grid_coord, layer);
  }

  /**
   * @brief Public read-only accessor for cached net grid path.
   * This wrapper is used by CoordinateSolver when building MILP constraints.
   */
  const std::vector<GridCoord> *queryNetGridPath(int net_id, int chiplet_idx,
                                                 int layer) const {
    return getNetGridPath(net_id, chiplet_idx, layer);
  }

private:
  // --- Core Data Members ---
  SimpleDatabase &m_db;
  const ILPSolver &m_solver;
  const Heuristics &m_heuristics;
  const SolverOptions &m_options;
  SegmentSolution m_segment_solution; // Final generated solution

  // --- Grid System Data ---
  ChipletGridSystem grid_system_1; // Grid system for Chiplet 1
  ChipletGridSystem grid_system_2; // Grid system for Chiplet 2

  // --- Grid Edge System Data ---
  ChipletGridEdgeSystem edge_system_1; // Edge system for Chiplet 1
  ChipletGridEdgeSystem edge_system_2; // Edge system for Chiplet 2
  std::map<int, std::map<GridEdgeCoord, std::map<int, double>>>
      realized_edge_coordinates;

  // --- Grid Point System Data ---
  ChipletGridPointSystem grid_point_system_1; // Grid point system for Chiplet 1
  ChipletGridPointSystem grid_point_system_2; // Grid point system for Chiplet 2

  // --- Via-GridPoint Mapping ---
  // grid_point_vias[chiplet_idx][layer][GridPoint] = vector<via_ids>
  std::map<int, std::map<int, std::map<GridPoint, std::vector<int>>>>
      grid_point_vias;

  // --- [MOVED] Analysis Results Storage moved to public section ---

  // --- Indexing Structures for Efficient Access ---

  // Classification by segment type
  std::map<SegmentType, std::vector<int>>
      segments_by_type; // segment_type -> segment_ids

  // Layer-based indexing
  std::map<int, std::vector<int>> layer_vias;     // layer -> via_ids
  std::map<int, std::vector<int>> layer_segments; // layer -> all_segment_ids

  // Net-based indexing
  std::map<int, std::vector<int>> net_vias;     // net_id -> via_ids
  std::map<int, std::vector<int>> net_segments; // net_id -> all_segment_ids

  // Hierarchical segment indexing for O(1) lookup
  // grid_level_index[chiplet_idx][layer][net_id][grid_coord] = segment_id
  std::map<int, std::map<int, std::map<int, std::map<GridCoord, int>>>>
      grid_level_index;
  // chiplet_level_index[chiplet_idx][net_id][layer] = segment_id
  std::map<int, std::map<int, std::map<int, int>>> chiplet_level_index;
  // area_level_index[net_id][layer] = segment_id
  std::map<int, std::map<int, int>> area_level_index;
  // complete_level_index[net_id][layer] = segment_id
  std::map<int, std::map<int, int>> complete_level_index;

  // Path analysis caching
  // net_grid_paths[chiplet_idx][layer][net_id] = vector<GridCoord>
  std::map<int, std::map<int, std::map<int, std::vector<GridCoord>>>>
      net_grid_paths;
  // [NEW] Caching for edge paths, which is essential for coupling analysis
  // net_edge_paths[chiplet_idx][layer][net_id] = vector<GridEdgeCoord>
  std::map<int, std::map<int, std::map<int, std::vector<GridEdgeCoord>>>>
      net_edge_paths;
  // net_grid_path_types[chiplet_idx][net_id][grid_coord] = NetPathTypeInGrid
  std::map<int, std::map<int, std::map<GridCoord, NetPathTypeInGrid>>>
      net_grid_path_types;

  // Grid-layer to nets mapping for efficient access
  // grid_layer_segments[chiplet_idx][{grid_coord, layer}] = vector<net_ids>
  std::map<int, std::map<std::pair<GridCoord, int>, std::vector<int>>>
      grid_layer_segments;

  // --- Debug Support ---
  std::ofstream m_debug_log;

  // === PHASE 1: INITIALIZATION ===

  /**
   * @brief Phase 1: Initialize Grid system and Via positions
   * @return bool True if successful
   */
  bool initializeGridAndVias();

  /**
   * @brief Initialize grid systems for both chiplets
   * @return bool True if successful
   */
  bool initializeGridSystems();

  /**
   * @brief Initialize GridEdges and connect them to Grids
   * @return bool True if successful
   */
  bool initializeGridEdgesAndConnections();

  /**
   * @brief Calculate and create Via information
   * @return bool True if successful
   */
  bool generateViaInformation();

  /**
   * @brief Create Via for specified Net at specified position
   * @param net_id Net ID
   * @param layer Layer number
   * @param chiplet_idx Chiplet index
   * @param bump_row Bump row coordinate
   * @param bump_col Bump column coordinate
   * @return int Created Via ID, -1 for failure
   */
  int createViaForNet(int net_id, int layer, int chiplet_idx, int bump_row,
                      int bump_col);

  // === PHASE 2: PATH ANALYSIS ===

  /**
   * @brief Phase 2: Analyze nets passing through each Grid
   * @return bool True if successful
   */
  bool analyzeNetPathsInGrids();

  /**
   * @brief Determine Net path through grids on specified chiplet and layer
   * @param net_id Net ID
   * @param chiplet_idx Chiplet index
   * @param layer Layer number
   * @return std::vector<GridCoord> List of grid coordinates passed through
   */
  std::vector<GridCoord> determineNetPathInGrids(int net_id, int chiplet_idx,
                                                 int layer);

  /**
   * @brief Analyze and set net ordering on all grid edges
   * @return bool True if successful
   */
  bool analyzeGridEdgeNetOrders();

  /**
   * @brief Calculate net path type in single grid
   * @param net_id Net ID
   * @param chiplet_idx Chiplet index
   * @param grid_coord Grid coordinates
   * @param layer Layer number
   * @return NetPathTypeInGrid Path type
   */
  NetPathTypeInGrid calculateNetPathTypeInGrid(int net_id, int chiplet_idx,
                                               const GridCoord &grid_coord,
                                               int layer) const;

  // === [NEW] PHASE 2.5: GLOBAL ANALYSIS ===
  /**
   * @brief Identifies all strongly coupled net pairs based on path adjacency.
   * @return bool True if successful.
   */
  bool identifyStronglyCoupledNets();

  /**
   * @brief Calculates the estimated parallel routing length for all
   * identified strong coupling pairs.
   * @return bool True if successful.
   */
  bool calculateParallelLengths();

  // [MOVED] determineNetEdgePath moved to public section

  /**
   * @brief [Helper] Finds the nets immediately adjacent to a given net on an
   * edge.
   * @param edge The edge to analyze.
   * @param net_id The ID of the reference net.
   * @param adjacent_nets Output pair of {left_neighbor_id,
   * right_neighbor_id}. -1 if no neighbor.
   */
  void findAdjacentNetsOnEdge(const GridEdge *edge, int net_id,
                              std::pair<int, int> &adjacent_nets) const;

  /**
   * @brief [Helper] Calculates the parallel length for a single strongly
   * coupled pair on one chiplet.
   * @param scp The strong coupling pair information (will be updated with
   * lengths).
   */
  void calculateChipletParallelLength(StrongCouplingPair &scp);

  /**
   * @brief [Helper] Calculates the parallel length for a single pair in the
   * area between chiplets.
   * @param aci The area coupling information (will be updated with length).
   */
  void calculateAreaParallelLength(AreaCouplingInfo &aci);

  // === PHASE 3: SEGMENT GENERATION ===

  /**
   * @brief Phase 3: Generate wire segments for all grids
   * @return bool True if successful
   */
  bool generateSegmentsForAllGrids();

  /**
   * @brief Generate segments for specified Grid
   * @param chiplet_idx Chiplet index
   * @param grid_coord Grid coordinates
   * @param layer Layer number
   * @return bool True if successful
   */
  bool generateSegmentsForGrid(int chiplet_idx, const GridCoord &grid_coord,
                               int layer);

  // === PHASE 4: HIERARCHICAL SEGMENT CONNECTION ===

  /**
   * @brief Phase 4: Connect Grid segments and validate continuity
   * @return bool True if successful
   */
  bool generateChipletLevelSegments();

  /**
   * @brief Connect grid segments into chiplet-level segments
   * @param chiplet_idx Chiplet index
   * @param layer Layer number
   * @return bool True if successful
   */
  bool connectGridSegmentsIntoChipletLevel(int chiplet_idx, int layer);

  /**
   * @brief Connect net segments into chiplet-level segment for single net
   * @param net_id Net ID
   * @param chiplet_idx Chiplet index
   * @param layer Layer number
   * @return bool True if continuity is satisfied
   */
  bool connectNetSegmentsIntoChipletLevel(int net_id, int chiplet_idx,
                                          int layer);

  /**
   * @brief Generate Area region segments
   * @return bool True if successful
   */
  bool generateAreaLevelSegments();

  /**
   * @brief Generate Area region segment for single net
   * @param net_id Net ID
   * @param layer Layer number
   * @return bool True if successful
   */
  bool generateNetAreaLevelSegment(int net_id, int layer);

  /**
   * @brief Connect chiplet1 + area + chiplet2 into complete segments
   * @return bool True if successful
   */
  bool connectAllSegmentsIntoComplete();

  /**
   * @brief Connect net segments into complete segment for single net
   * @param net_id Net ID
   * @param layer Layer number
   * @return bool True if successful
   */
  bool connectNetSegmentsIntoComplete(int net_id, int layer);

  // === SEGMENT MANAGEMENT UTILITIES ===

  /**
   * @brief Add segment and maintain all indexing structures
   * @param segment SegmentInfo object
   * @return int New segment ID
   */
  int addSegmentWithIndex(const SegmentInfo &segment);

  /**
   * @brief Efficiently find net segment at specified grid and layer
   * (GRID_LEVEL)
   * @param net_id Net ID
   * @param chiplet_idx Chiplet index
   * @param grid_coord Grid coordinates
   * @param layer Layer number
   * @return SegmentInfo* Segment pointer, nullptr if not found
   */
  SegmentInfo *findGridLevelSegment(int net_id, int chiplet_idx,
                                    const GridCoord &grid_coord, int layer);

  /**
   * @brief Efficiently find net segment at specified chiplet and layer
   * (CHIPLET_LEVEL)
   * @param net_id Net ID
   * @param chiplet_idx Chiplet index
   * @param layer Layer number
   * @return SegmentInfo* Chiplet level segment pointer, nullptr if not found
   */
  SegmentInfo *findChipletLevelSegment(int net_id, int chiplet_idx, int layer);

  /**
   * @brief Efficiently find net segment at specified layer (AREA_LEVEL)
   * @param net_id Net ID
   * @param layer Layer number
   * @return SegmentInfo* Area level segment pointer, nullptr if not found
   */
  SegmentInfo *findAreaLevelSegment(int net_id, int layer);

  /**
   * @brief Efficiently find net segment at specified layer (COMPLETE_LEVEL)
   * @param net_id Net ID
   * @param layer Layer number
   * @return SegmentInfo* Complete segment pointer, nullptr if not found
   */
  SegmentInfo *findCompleteLevelSegment(int net_id, int layer);

  // === COORDINATE TRANSFORMATION AND GEOMETRIC CALCULATIONS ===

  /**
   * @brief Convert Grid local coordinates to absolute physical coordinates
   * @param chiplet_idx Chiplet index
   * @param grid_coord Grid coordinates
   * @param local_point Local coordinates within grid
   * @return Point2D Absolute physical coordinates
   */
  Point2D gridLocalToGlobal(int chiplet_idx, const GridCoord &grid_coord,
                            const Point2D &local_point);

  /**
   * @brief Convert absolute physical coordinates to Grid local coordinates
   * @param chiplet_idx Chiplet index
   * @param grid_coord Grid coordinates
   * @param global_point Absolute physical coordinates
   * @return Point2D Local coordinates within grid
   */
  Point2D globalToGridLocal(int chiplet_idx, const GridCoord &grid_coord,
                            const Point2D &global_point);

  /**
   * @brief Calculate grid physical bounds
   * @param chiplet_idx Chiplet index
   * @param grid_coord Grid coordinates
   * @return Box Grid physical bounds
   */
  Box calculateGridPhysicalBounds(int chiplet_idx, const GridCoord &grid_coord);

  /**
   * @brief Calculate the physical length of a grid edge.
   * @param edge The edge for which to calculate the length.
   * @return The physical length of the edge.
   */
  double calculateEdgeLength(const GridEdge &edge);

  /**
   * @brief Check if grid is track boundary grid
   * @param chiplet_idx Chiplet index
   * @param grid_coord Grid coordinates
   * @param track_id Output track ID
   * @return bool True if is track boundary grid
   */
  bool isTrackBoundaryGrid(int chiplet_idx, const GridCoord &grid_coord,
                           int &track_id);

  /**
   * @brief Calculate connection points between adjacent grids
   * @param net_id Net ID
   * @param chiplet_idx Chiplet index
   * @param from_grid Source grid coordinates
   * @param to_grid Target grid coordinates
   * @param layer Layer number
   * @return std::pair<Point2D, Point2D> from_segment last point (global) and
   * to_segment first point (global)
   */
  std::pair<Point2D, Point2D>
  calculateGridConnectionPoints(int net_id, int chiplet_idx,
                                const GridCoord &from_grid,
                                const GridCoord &to_grid, int layer);

  /**
   * @brief Simplify segment path by removing redundant and collinear points
   * @param waypoints Original path point list
   * @return std::vector<Point2D> Simplified path point list
   */
  std::vector<Point2D>
  simplifySegmentPath(const std::vector<Point2D> &waypoints);

  // High-level driver that builds initial grid-level segments and verifies the
  // final geometry and spacing constraints.
  bool buildAndOptimizeGridSegments(const CoordinateSolver &coordinate_solver);

private:
  // Build initial segments for all grids from MILP edge coordinates
  bool buildInitialGridSegments(const CoordinateSolver &coordinate_solver);
  // Final geometry/spacing check across generated grid-level segments
  bool runFinalGeometryCheck();
  void logChipletLevelSpacingAudit();
  bool repairChipletStitchGeometry();
  bool repairCompleteRouteGeometry();
  bool runCompleteRouteGeometryCheck();

  // Helpers: edge coordinate and mapping utilities
  bool getRealizedNetCoordOnEdge(const GridEdge *edge, int net_id,
                                 double &coord) const;
  void setRealizedNetCoordOnEdge(const GridEdge *edge, int net_id,
                                 double coord);
  bool getNetCoordOnEdge(const GridEdge *edge, int net_id, double &coord) const;
  bool getGridEdgePositions(int chiplet_idx, int layer,
                            const GridCoord &grid_coord, int net_id,
                            std::map<Direction, double> &edge_pos,
                            NetPathTypeInGrid path_type);

  // === DATA ACCESS APIS ===

  /**
   * @brief Get grid system for specified chiplet
   * @param chiplet_idx Chiplet index (1 or 2)
   * @return ChipletGridSystem& Grid system reference
   */
  ChipletGridSystem &getGridSystem(int chiplet_idx);
  const ChipletGridSystem &getGridSystem(int chiplet_idx) const;

  // [MOVED] getGridEdgeSystem moved to public section

  // === GRID EDGE APIS ===

  /**
   * @brief Get GridEdge for specified Grid and direction
   * @param chiplet_idx Chiplet index
   * @param grid_coord Grid coordinates
   * @param direction Edge direction
   * @param layer Layer number
   * @return GridEdge* Pointer to edge, nullptr if not found
   */
  GridEdge *getGridEdge(int chiplet_idx, const GridCoord &grid_coord,
                        Direction direction, int layer);

  /**
   * @brief Get adjacent edges of a specific edge in the same direction
   * @param chiplet_idx Chiplet index
   * @param edge_coord Edge coordinates
   * @param layer Layer number
   * @return std::pair<GridEdge*, GridEdge*> Left/Up and Right/Down adjacent
   * edges
   */
  std::pair<GridEdge *, GridEdge *>
  getAdjacentSameDirectionEdges(int chiplet_idx,
                                const GridEdgeCoord &edge_coord, int layer);

  // === VIA-GRIDPOINT MAPPING APIS ===

  /**
   * @brief Get Via IDs at specified grid point
   * @param chiplet_idx Chiplet index
   * @param grid_point Grid point coordinates
   * @param layer Layer number
   * @return const std::vector<int>* Pointer to via ID list, nullptr if not
   * found
   */
  const std::vector<int> *getViasAtGridPoint(int chiplet_idx,
                                             const GridPoint &grid_point,
                                             int layer) const;

  /**
   * @brief Get all net IDs at specified grid and layer
   * @param chiplet_idx Chiplet index
   * @param grid_coord Grid coordinates
   * @param layer Layer number
   * @return const std::vector<int>* Pointer to net ID list, nullptr if not
   * found
   */
  const std::vector<int> *
  getNetsInGrid(int chiplet_idx, const GridCoord &grid_coord, int layer) const;

  /**
   * @brief Get net grid path at specified chiplet and layer
   * @param net_id Net ID
   * @param chiplet_idx Chiplet index
   * @param layer Layer number
   * @return const std::vector<GridCoord>* Pointer to grid path, nullptr if
   * not found
   */
  const std::vector<GridCoord> *getNetGridPath(int net_id, int chiplet_idx,
                                               int layer) const;

  /**
   * @brief Get cached net path type in grid
   * @param net_id Net ID
   * @param chiplet_idx Chiplet index
   * @param grid_coord Grid coordinates
   * @return NetPathTypeInGrid Path type
   */
  NetPathTypeInGrid getNetPathTypeInGrid(int net_id, int chiplet_idx,
                                         const GridCoord &grid_coord) const;

  /**
   * @brief Get all via IDs for net
   * @param net_id Net ID
   * @return const std::vector<int>* Pointer to via ID list, nullptr if not
   * found
   */
  const std::vector<int> *getViasForNet(int net_id) const;

  // === DEBUG AND VALIDATION ===

  /**
   * @brief Print detailed statistics of segment generation
   */
  void printSegmentStatistics() const;

  /**
   * @brief Print net information in grids (for debugging)
   * @param chiplet_idx Chiplet index
   * @param layer Layer number
   */
  void logGridNetInformation(int chiplet_idx, int layer);
};

#endif // SEGMENT_GENERATOR_H
