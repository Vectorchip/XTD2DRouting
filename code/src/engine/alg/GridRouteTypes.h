#ifndef GRID_ROUTE_TYPES_H
#define GRID_ROUTE_TYPES_H

#include "SegmentGenerator.h"
#include <map>
#include <string>
#include <vector>

struct GridRouteObstacleSegment {
  int net_id = -1;
  Point2D a;
  Point2D b;
  double clearance = 0.0;
};

struct GridRouteObstacleVia {
  int net_id = -1;
  Point2D pos;
  double clearance = 0.0;
};

struct GridRouteRequest {
  int net_id = -1;
  NetPathTypeInGrid path_type = NetPathTypeInGrid::OTHERS;
  int grid_width = 0;
  int grid_height = 0;
  Point2D start;
  Point2D end;
  Direction start_edge = Direction::LEFT;
  Direction end_edge = Direction::RIGHT;
  int min_pitch = 0;
  int min_straight_len = 0;
  int start_inset = 0;
  int end_inset = 0;
  std::vector<GridRouteObstacleSegment> segment_obstacles;
  std::vector<GridRouteObstacleVia> via_obstacles;
};

struct GridRouteResult {
  bool success = false;
  std::vector<Point2D> waypoints;
  double path_length = 0.0;
  int bend_count = 0;
  double min_clearance = 0.0;
  std::string reason;
};

struct GridRoutePairSpacing {
  int net1_id = -1;
  int net2_id = -1;
  double clearance = 0.0;
};

struct GridRouteMutableEndpoint {
  int net_id = -1;
  Direction side = Direction::LEFT;
  int chiplet_idx = 0;
  GridEdgeCoord edge_coord;
  double edge_length = 0.0;
  double local_current = 0.0;
  double local_lower_bound = 0.0;
  double local_upper_bound = 0.0;
  double edge_current = 0.0;
  double edge_lower_bound = 0.0;
  double edge_upper_bound = 0.0;
};

struct GridRouteSharedEdgeEntry {
  int net_id = -1;
  double current_coord = 0.0;
  double lower_bound = 0.0;
  double upper_bound = 0.0;
  bool movable = false;
};

struct GridRouteSharedEdgeSnapshot {
  int chiplet_idx = 0;
  GridEdgeCoord edge_coord;
  double edge_length = 0.0;
  std::vector<GridRouteSharedEdgeEntry> ordered_entries;
  std::vector<double> consecutive_gap_lbs;
};

struct GridRouteRepairContext {
  bool enabled = false;
  std::vector<GridRouteMutableEndpoint> mutable_endpoints;
  std::vector<GridRouteSharedEdgeSnapshot> touched_edges;
};

struct GridRouteCoordUpdate {
  int chiplet_idx = 0;
  GridEdgeCoord edge_coord;
  int net_id = -1;
  double coord = 0.0;
};

struct GridRouteBatchRequest {
  int grid_width = 0;
  int grid_height = 0;
  int min_pitch = 0;
  int min_straight_len = 0;
  std::vector<GridRouteRequest> requests;
  std::vector<GridRoutePairSpacing> pair_spacings;
  GridRouteRepairContext repair_context;
};

struct GridRouteBatchResult {
  bool success = false;
  std::map<int, GridRouteResult> routes;
  bool used_repair = false;
  bool coord_changed = false;
  int repair_change_count = 0;
  double repair_total_shift = 0.0;
  int repair_mode_flip_count = 0;
  double repair_sum_z = 0.0;
  double repair_sum_a = 0.0;
  std::vector<GridRouteCoordUpdate> coord_updates;
  std::string reason;
  int solver_status = 0;
  int variable_count = 0;
  int constraint_count = 0;
};

#endif // GRID_ROUTE_TYPES_H
