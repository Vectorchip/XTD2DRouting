#include "SegmentGenerator.h"
#include "CoordinateSolver.h" // [NEW] Include the new solver header
#include "GridMilpDetailedRouter.h"
#include "Heuristics.h"
#include "ILPSolver.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <set>
#include <thread>
#include <tuple>
#include <unordered_set>

namespace {

constexpr int kGridLocalObstacleRadius = 2;

bool isDiag45Segment(const Point2D &a, const Point2D &b);

void pushUniqueWaypoint(std::vector<Point2D> &waypoints, const Point2D &pt) {
  if (waypoints.empty() || !(waypoints.back() == pt)) {
    waypoints.push_back(pt);
  }
}

const char *gridPathTypeName(NetPathTypeInGrid path_type) {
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

std::string formatWaypoints(const std::vector<Point2D> &waypoints) {
  std::ostringstream oss;
  for (size_t i = 0; i < waypoints.size(); ++i) {
    if (i != 0) {
      oss << " -> ";
    }
    oss << "(" << waypoints[i].x << "," << waypoints[i].y << ")";
  }
  return oss.str();
}

struct DetailedGridTopSlowStats {
  int chiplet_idx = 0;
  int layer = 0;
  int row = 0;
  int col = 0;
  double solve_time_sec = 0.0;
  int request_count = 0;
  int variable_count = 0;
  int constraint_count = 0;
  bool repair = false;
};

std::string jsonEscape(const std::string &text) {
  std::ostringstream oss;
  for (char ch : text) {
    switch (ch) {
    case '\\':
      oss << "\\\\";
      break;
    case '"':
      oss << "\\\"";
      break;
    case '\n':
      oss << "\\n";
      break;
    case '\r':
      oss << "\\r";
      break;
    case '\t':
      oss << "\\t";
      break;
    default:
      oss << ch;
      break;
    }
  }
  return oss.str();
}

void writeStringIntMapJson(std::ofstream &out, const std::string &name,
                           const std::map<std::string, int> &values,
                           const std::string &indent = "  ") {
  out << indent << "\"" << name << "\": {";
  if (!values.empty()) {
    out << "\n";
    size_t idx = 0;
    for (const auto &[key, value] : values) {
      out << indent << "  \"" << jsonEscape(key) << "\": " << value;
      if (++idx != values.size()) {
        out << ",";
      }
      out << "\n";
    }
    out << indent;
  }
  out << "}";
}

void writeTopSlowGridsJson(std::ofstream &out,
                           const std::vector<DetailedGridTopSlowStats> &rows,
                           const std::string &indent = "  ") {
  out << indent << "\"top_slow_grids\": [";
  if (!rows.empty()) {
    out << "\n";
    for (size_t idx = 0; idx < rows.size(); ++idx) {
      const auto &row = rows[idx];
      out << indent << "  {"
          << "\"chiplet_idx\": " << row.chiplet_idx << ", "
          << "\"layer\": " << row.layer << ", "
          << "\"row\": " << row.row << ", "
          << "\"col\": " << row.col << ", "
          << "\"solve_time_sec\": " << std::setprecision(12)
          << row.solve_time_sec << ", "
          << "\"request_count\": " << row.request_count << ", "
          << "\"variable_count\": " << row.variable_count << ", "
          << "\"constraint_count\": " << row.constraint_count << ", "
          << "\"repair\": " << (row.repair ? "true" : "false") << "}";
      if (idx + 1 != rows.size()) {
        out << ",";
      }
      out << "\n";
    }
    out << indent;
  }
  out << "]";
}

bool shouldDumpModelStats(bool debug_mode) {
  if (debug_mode) {
    return true;
  }
  const char *env = std::getenv("D2D_DUMP_MODEL_STATS");
  return env != nullptr && env[0] != '\0' && std::string(env) != "0";
}

void writeDetailedGridMilpStatsJson(const std::string &log_file_prefix,
                                    double elapsed_sec, int declared_jobs,
                                    int route_batch_calls, int committed_jobs,
                                    int final_committed_jobs,
                                    int stale_requeues,
                                    int repair_requeues,
                                    int infeasible_jobs,
                                    const std::string &backend,
                                    int requested_parallelism,
                                    int effective_parallelism,
                                    int router_threads,
                                    double avg_variables,
                                    int max_variables,
                                    double avg_constraints,
                                    int max_constraints,
                                    const std::map<std::string, int>
                                        &job_count_by_chiplet_layer_grid,
                                    const std::map<std::string, int>
                                        &path_pattern_counts,
                                    const std::vector<DetailedGridTopSlowStats>
                                        &top_slow_grids) {
  if (log_file_prefix.empty()) {
    return;
  }
  std::ofstream out(log_file_prefix + "detailed_grid_milp_stats.json");
  if (!out.is_open()) {
    return;
  }
  out << "{\n";
  out << "  \"schema_version\": 1,\n";
  out << "  \"producer\": \"chiplet_gr\",\n";
  out << "  \"source_policy\": \"native_solver_stats\",\n";
  out << "  \"stage\": \"detailed_grid_milp\",\n";
  out << "  \"solver_time_sec\": " << std::setprecision(12) << elapsed_sec
      << ",\n";
  out << "  \"declared_jobs\": " << declared_jobs << ",\n";
  out << "  \"route_batch_calls\": " << route_batch_calls << ",\n";
  out << "  \"committed_jobs\": " << committed_jobs << ",\n";
  out << "  \"final_committed_jobs\": " << final_committed_jobs << ",\n";
  out << "  \"stale_requeues\": " << stale_requeues << ",\n";
  out << "  \"repair_requeues\": " << repair_requeues << ",\n";
  out << "  \"infeasible_jobs\": " << infeasible_jobs << ",\n";
  out << "  \"backend\": \"" << jsonEscape(backend) << "\",\n";
  out << "  \"parallelism\": {\n";
  out << "    \"requested_jobs\": " << requested_parallelism << ",\n";
  out << "    \"effective_jobs\": " << effective_parallelism << ",\n";
  out << "    \"router_threads\": " << router_threads << "\n";
  out << "  },\n";
  out << "  \"avg_variables_per_grid\": " << std::setprecision(12)
      << avg_variables << ",\n";
  out << "  \"max_variables_per_grid\": " << max_variables << ",\n";
  out << "  \"avg_constraints_per_grid\": " << std::setprecision(12)
      << avg_constraints << ",\n";
  out << "  \"max_constraints_per_grid\": " << max_constraints << ",\n";
  writeStringIntMapJson(out, "job_count_by_chiplet_layer_grid",
                        job_count_by_chiplet_layer_grid);
  out << ",\n";
  writeStringIntMapJson(out, "path_pattern_counts", path_pattern_counts);
  out << ",\n";
  writeTopSlowGridsJson(out, top_slow_grids);
  out << "\n";
  out << "}\n";
}

bool pointInsideBoxInclusive(const Point2D &pt, const Box &box) {
  return pt.x >= box.ll.x && pt.x <= box.ur.x && pt.y >= box.ll.y &&
         pt.y <= box.ur.y;
}

int diagSlopeSign(const Point2D &a, const Point2D &b) {
  if (!isDiag45Segment(a, b)) {
    return 0;
  }
  const long long dx = static_cast<long long>(b.x) - a.x;
  const long long dy = static_cast<long long>(b.y) - a.y;
  return ((dx > 0) == (dy > 0)) ? 1 : -1;
}

struct PathSegmentView {
  size_t index = 0;
  Point2D a;
  Point2D b;
};

struct NormalizedSegmentKey {
  int ax = 0;
  int ay = 0;
  int bx = 0;
  int by = 0;

  bool operator<(const NormalizedSegmentKey &other) const {
    return std::tie(ax, ay, bx, by) <
           std::tie(other.ax, other.ay, other.bx, other.by);
  }
};

NormalizedSegmentKey makeNormalizedSegmentKey(const Point2D &a,
                                              const Point2D &b) {
  if (a.x < b.x || (a.x == b.x && a.y <= b.y)) {
    return {a.x, a.y, b.x, b.y};
  }
  return {b.x, b.y, a.x, a.y};
}

std::vector<PathSegmentView>
collectPathSegments(const std::vector<Point2D> &waypoints) {
  std::vector<PathSegmentView> segments;
  if (waypoints.size() < 2) {
    return segments;
  }
  segments.reserve(waypoints.size() - 1);
  for (size_t i = 1; i < waypoints.size(); ++i) {
    if (waypoints[i - 1] == waypoints[i]) {
      continue;
    }
    segments.push_back({i - 1, waypoints[i - 1], waypoints[i]});
  }
  return segments;
}

bool pointOnRay(const Point2D &origin, long long dir_x, long long dir_y,
                const Point2D &pt) {
  const long long wx = static_cast<long long>(pt.x) - origin.x;
  const long long wy = static_cast<long long>(pt.y) - origin.y;
  const long long cross = dir_x * wy - dir_y * wx;
  const long long dot = dir_x * wx + dir_y * wy;
  return cross == 0 && dot > 0;
}

enum class InfiniteLineKind {
  HORIZONTAL,
  VERTICAL,
  DIAG_POS,
  DIAG_NEG,
  OTHER,
};

struct InfiniteLineDescriptor {
  InfiniteLineKind kind = InfiniteLineKind::OTHER;
  long long value = 0;
};

InfiniteLineDescriptor describeInfiniteLine(const Point2D &a,
                                            const Point2D &b) {
  if (a.y == b.y) {
    return {InfiniteLineKind::HORIZONTAL, a.y};
  }
  if (a.x == b.x) {
    return {InfiniteLineKind::VERTICAL, a.x};
  }
  if (!isDiag45Segment(a, b)) {
    return {};
  }
  return (diagSlopeSign(a, b) > 0)
             ? InfiniteLineDescriptor{InfiniteLineKind::DIAG_POS,
                                      static_cast<long long>(a.x) - a.y}
             : InfiniteLineDescriptor{InfiniteLineKind::DIAG_NEG,
                                      static_cast<long long>(a.x) + a.y};
}

bool computeInfiniteLineIntersection(const Point2D &a1, const Point2D &a2,
                                     const Point2D &b1, const Point2D &b2,
                                     Point2D &cross) {
  const InfiniteLineDescriptor lhs = describeInfiniteLine(a1, a2);
  const InfiniteLineDescriptor rhs = describeInfiniteLine(b1, b2);
  if (lhs.kind == InfiniteLineKind::OTHER ||
      rhs.kind == InfiniteLineKind::OTHER || lhs.kind == rhs.kind) {
    return false;
  }

  if (lhs.kind == InfiniteLineKind::HORIZONTAL) {
    if (rhs.kind == InfiniteLineKind::VERTICAL) {
      cross = Point2D(static_cast<int>(rhs.value), static_cast<int>(lhs.value));
      return true;
    }
    if (rhs.kind == InfiniteLineKind::DIAG_POS) {
      cross = Point2D(static_cast<int>(lhs.value + rhs.value),
                      static_cast<int>(lhs.value));
      return true;
    }
    cross = Point2D(static_cast<int>(rhs.value - lhs.value),
                    static_cast<int>(lhs.value));
    return true;
  }

  if (lhs.kind == InfiniteLineKind::VERTICAL) {
    if (rhs.kind == InfiniteLineKind::HORIZONTAL) {
      cross = Point2D(static_cast<int>(lhs.value), static_cast<int>(rhs.value));
      return true;
    }
    if (rhs.kind == InfiniteLineKind::DIAG_POS) {
      cross = Point2D(static_cast<int>(lhs.value),
                      static_cast<int>(lhs.value - rhs.value));
      return true;
    }
    cross = Point2D(static_cast<int>(lhs.value),
                    static_cast<int>(rhs.value - lhs.value));
    return true;
  }

  if (lhs.kind == InfiniteLineKind::DIAG_POS) {
    if (rhs.kind == InfiniteLineKind::HORIZONTAL) {
      cross = Point2D(static_cast<int>(rhs.value + lhs.value),
                      static_cast<int>(rhs.value));
      return true;
    }
    if (rhs.kind == InfiniteLineKind::VERTICAL) {
      cross = Point2D(static_cast<int>(rhs.value),
                      static_cast<int>(rhs.value - lhs.value));
      return true;
    }
    const long long x_num = lhs.value + rhs.value;
    const long long y_num = rhs.value - lhs.value;
    if ((x_num & 1LL) != 0 || (y_num & 1LL) != 0) {
      return false;
    }
    cross = Point2D(static_cast<int>(x_num / 2), static_cast<int>(y_num / 2));
    return true;
  }

  if (rhs.kind == InfiniteLineKind::HORIZONTAL) {
    cross = Point2D(static_cast<int>(lhs.value - rhs.value),
                    static_cast<int>(rhs.value));
    return true;
  }
  if (rhs.kind == InfiniteLineKind::VERTICAL) {
    cross = Point2D(static_cast<int>(rhs.value),
                    static_cast<int>(lhs.value - rhs.value));
    return true;
  }
  const long long x_num = rhs.value + lhs.value;
  const long long y_num = lhs.value - rhs.value;
  if ((x_num & 1LL) != 0 || (y_num & 1LL) != 0) {
    return false;
  }
  cross = Point2D(static_cast<int>(x_num / 2), static_cast<int>(y_num / 2));
  return true;
}

int clampInt(int value, int lo, int hi) {
  return std::max(lo, std::min(value, hi));
}

int clampInteriorInt(int value, int lo, int hi, int margin = 1) {
  const int m = std::max(0, margin);
  if (m > 0 && hi - lo >= 2 * m) {
    return clampInt(value, lo + m, hi - m);
  }
  if (hi - lo >= 2) {
    return clampInt(value, lo + 1, hi - 1);
  }
  return clampInt(value, lo, hi);
}

// Build a path using only axis-aligned and 45-degree segments.
// The path form is: axis -> 45deg -> axis (zero-length parts are removed).
std::vector<Point2D> buildAxisDiagPath(const Point2D &start, const Point2D &end,
                                       bool prefer_horizontal,
                                       double offset_primary = 0.0) {
  std::vector<Point2D> waypoints;
  pushUniqueWaypoint(waypoints, start);
  if (start == end) {
    return waypoints;
  }

  int dx = end.x - start.x;
  int dy = end.y - start.y;
  if (dx == 0 || dy == 0) {
    pushUniqueWaypoint(waypoints, end);
    return waypoints;
  }

  int sx = (dx > 0) ? 1 : -1;
  int sy = (dy > 0) ? 1 : -1;
  int adx = std::abs(dx);
  int ady = std::abs(dy);
  int diag = std::min(adx, ady);
  int offset = static_cast<int>(std::llround(offset_primary));

  if (prefer_horizontal) {
    int h_rem = std::max(0, adx - diag);
    int h_pre = clampInt(h_rem / 2 + offset, 0, h_rem);
    Point2D p1(start.x + sx * h_pre, start.y);
    Point2D p2(p1.x + sx * diag, p1.y + sy * diag);
    pushUniqueWaypoint(waypoints, p1);
    pushUniqueWaypoint(waypoints, p2);
  } else {
    int v_rem = std::max(0, ady - diag);
    int v_pre = clampInt(v_rem / 2 + offset, 0, v_rem);
    Point2D p1(start.x, start.y + sy * v_pre);
    Point2D p2(p1.x + sx * diag, p1.y + sy * diag);
    pushUniqueWaypoint(waypoints, p1);
    pushUniqueWaypoint(waypoints, p2);
  }

  pushUniqueWaypoint(waypoints, end);
  return waypoints;
}

// Area channel variant:
// - Always keeps <=3 segments in form axis -> diag -> axis.
// - axis_id == 1 : horizontal -> diag -> horizontal (dominant-X).
// - axis_id == 0 : vertical   -> diag -> vertical   (dominant-Y).
// - bend_coord is the first bend coordinate on the dominant axis.
std::vector<Point2D> buildAreaAxisDiagAxisPath(const Point2D &start,
                                               const Point2D &end, int axis_id,
                                               double bend_coord,
                                               double min_axis_len = 0.0) {
  std::vector<Point2D> waypoints;
  pushUniqueWaypoint(waypoints, start);
  if (start == end) {
    return waypoints;
  }

  int dx = end.x - start.x;
  int dy = end.y - start.y;
  if (dx == 0 || dy == 0) {
    pushUniqueWaypoint(waypoints, end);
    return waypoints;
  }

  int sx = (dx > 0) ? 1 : -1;
  int sy = (dy > 0) ? 1 : -1;
  int adx = std::abs(dx);
  int ady = std::abs(dy);
  const int axis_margin =
      std::max(0, static_cast<int>(std::ceil(min_axis_len)));

  if (axis_id == 1) {
    // horizontal -> diag -> horizontal
    int diag = ady;
    int bound_a = start.x;
    int bound_b = end.x - sx * diag;
    int lo = std::min(bound_a, bound_b);
    int hi = std::max(bound_a, bound_b);
    int bend = clampInteriorInt(static_cast<int>(std::llround(bend_coord)), lo,
                                hi, axis_margin);
    Point2D p1(bend, start.y);
    Point2D p2(bend + sx * diag, end.y);
    pushUniqueWaypoint(waypoints, p1);
    pushUniqueWaypoint(waypoints, p2);
    pushUniqueWaypoint(waypoints, end);
    return waypoints;
  }

  // vertical -> diag -> vertical
  int diag = adx;
  int bound_a = start.y;
  int bound_b = end.y - sy * diag;
  int lo = std::min(bound_a, bound_b);
  int hi = std::max(bound_a, bound_b);
  int bend = clampInteriorInt(static_cast<int>(std::llround(bend_coord)), lo,
                              hi, axis_margin);
  Point2D p1(start.x, bend);
  Point2D p2(end.x, bend + sy * diag);
  pushUniqueWaypoint(waypoints, p1);
  pushUniqueWaypoint(waypoints, p2);
  pushUniqueWaypoint(waypoints, end);
  return waypoints;
}

struct GridPathLayout {
  Point2D start;
  Point2D end;
  Direction start_edge = Direction::LEFT;
  Direction end_edge = Direction::RIGHT;
  int forced_axis = -1;
};

struct OrderedEdgeProjectionInput {
  int edge_length = 0;
  int base_gap = 0;
  std::vector<int> targets;
  std::vector<int> lower_bounds;
  std::vector<int> upper_bounds;
  std::map<std::pair<int, int>, int> pair_lower_bounds;
};

struct PreparedOrderedEdgeProjection {
  int edge_length = 0;
  std::vector<int> targets;
  std::vector<int> lower_bounds;
  std::vector<int> upper_bounds;
  std::vector<std::vector<int>> pair_lower_bounds;
};

constexpr int kProjectionNegInf = std::numeric_limits<int>::min() / 4;

static bool
prepareOrderedEdgeProjection(const OrderedEdgeProjectionInput &input,
                             PreparedOrderedEdgeProjection &prepared) {
  const int n = static_cast<int>(input.targets.size());
  prepared = PreparedOrderedEdgeProjection{};
  prepared.edge_length = input.edge_length;
  prepared.targets = input.targets;
  if (n == 0) {
    return true;
  }
  if ((int)input.lower_bounds.size() != n || (int)input.upper_bounds.size() != n) {
    return false;
  }

  prepared.pair_lower_bounds.assign(n, std::vector<int>(n, kProjectionNegInf));
  for (int i = 0; i < n; ++i) {
    prepared.pair_lower_bounds[i][i] = 0;
  }
  for (int i = 0; i + 1 < n; ++i) {
    prepared.pair_lower_bounds[i][i + 1] = std::max(
        prepared.pair_lower_bounds[i][i + 1], input.base_gap);
  }
  for (const auto &[key, bound] : input.pair_lower_bounds) {
    const int i = key.first;
    const int j = key.second;
    if (i < 0 || j < 0 || i >= n || j >= n || i >= j) {
      return false;
    }
    prepared.pair_lower_bounds[i][j] =
        std::max(prepared.pair_lower_bounds[i][j], bound);
  }

  for (int span = 2; span < n; ++span) {
    for (int i = 0; i + span < n; ++i) {
      const int j = i + span;
      for (int k = i + 1; k < j; ++k) {
        if (prepared.pair_lower_bounds[i][k] == kProjectionNegInf ||
            prepared.pair_lower_bounds[k][j] == kProjectionNegInf) {
          continue;
        }
        prepared.pair_lower_bounds[i][j] =
            std::max(prepared.pair_lower_bounds[i][j],
                     prepared.pair_lower_bounds[i][k] +
                         prepared.pair_lower_bounds[k][j]);
      }
    }
  }

  prepared.lower_bounds = input.lower_bounds;
  prepared.upper_bounds = input.upper_bounds;
  for (int i = 0; i < n; ++i) {
    prepared.lower_bounds[i] = std::max(prepared.lower_bounds[i], 0);
    prepared.upper_bounds[i] =
        std::min(prepared.upper_bounds[i], input.edge_length);
  }

  for (int i = 0; i < n; ++i) {
    for (int k = 0; k < i; ++k) {
      if (prepared.pair_lower_bounds[k][i] == kProjectionNegInf) {
        continue;
      }
      prepared.lower_bounds[i] = std::max(
          prepared.lower_bounds[i],
          prepared.lower_bounds[k] + prepared.pair_lower_bounds[k][i]);
    }
  }
  for (int i = n - 1; i >= 0; --i) {
    for (int j = i + 1; j < n; ++j) {
      if (prepared.pair_lower_bounds[i][j] == kProjectionNegInf) {
        continue;
      }
      prepared.upper_bounds[i] = std::min(
          prepared.upper_bounds[i],
          prepared.upper_bounds[j] - prepared.pair_lower_bounds[i][j]);
    }
  }
  for (int i = 0; i < n; ++i) {
    if (prepared.lower_bounds[i] > prepared.upper_bounds[i]) {
      return false;
    }
  }
  return true;
}

static bool
projectPreparedOrderedEdgeCoordinates(const PreparedOrderedEdgeProjection &input,
                                      std::vector<int> &projected) {
  const int n = static_cast<int>(input.targets.size());
  projected.clear();
  if (n == 0) {
    return true;
  }

  projected.resize(n, 0);
  for (int i = 0; i < n; ++i) {
    projected[i] =
        clampInt(input.targets[i], input.lower_bounds[i], input.upper_bounds[i]);
  }

  for (int pass = 0; pass < 2 * n + 8; ++pass) {
    bool changed = false;
    for (int i = 0; i < n; ++i) {
      int req_lo = input.lower_bounds[i];
      for (int k = 0; k < i; ++k) {
        if (input.pair_lower_bounds[k][i] == kProjectionNegInf) {
          continue;
        }
        req_lo =
            std::max(req_lo, projected[k] + input.pair_lower_bounds[k][i]);
      }
      const int clamped = clampInt(projected[i], req_lo, input.upper_bounds[i]);
      if (clamped != projected[i]) {
        projected[i] = clamped;
        changed = true;
      }
    }
    for (int i = n - 1; i >= 0; --i) {
      int req_hi = input.upper_bounds[i];
      for (int j = i + 1; j < n; ++j) {
        if (input.pair_lower_bounds[i][j] == kProjectionNegInf) {
          continue;
        }
        req_hi =
            std::min(req_hi, projected[j] - input.pair_lower_bounds[i][j]);
      }
      const int clamped = clampInt(projected[i], input.lower_bounds[i], req_hi);
      if (clamped != projected[i]) {
        projected[i] = clamped;
        changed = true;
      }
    }
    if (!changed) {
      break;
    }
  }

  for (int i = 0; i < n; ++i) {
    if (projected[i] < input.lower_bounds[i] ||
        projected[i] > input.upper_bounds[i]) {
      return false;
    }
  }
  for (int i = 0; i < n; ++i) {
    for (int j = i + 1; j < n; ++j) {
      if (input.pair_lower_bounds[i][j] == kProjectionNegInf) {
        continue;
      }
      if (projected[j] < projected[i] + input.pair_lower_bounds[i][j]) {
        return false;
      }
    }
  }
  return true;
}

static bool
projectOrderedEdgeCoordinates(const OrderedEdgeProjectionInput &input,
                              std::vector<int> &projected) {
  PreparedOrderedEdgeProjection prepared;
  return prepareOrderedEdgeProjection(input, prepared) &&
         projectPreparedOrderedEdgeCoordinates(prepared, projected);
}

int ceilToGridLattice(double value) {
  constexpr double kTol = 1e-6;
  if (value <= 0.0) {
    return 0;
  }
  return static_cast<int>(std::ceil(value - kTol));
}

int floorToGridLattice(double value) {
  constexpr double kTol = 1e-6;
  return static_cast<int>(std::floor(value + kTol));
}

int certifiedEdgeGapLowerBound(double required_gap) {
  return ceilToGridLattice(required_gap);
}

double edgeCoordToGridLocalScalar(const GridEdge *edge, double edge_coord) {
  if (!edge || !edge->isVertical()) {
    return edge_coord;
  }
  return edge->length - edge_coord;
}

double gridLocalScalarToEdgeCoord(const GridEdge *edge, double local_coord) {
  if (!edge || !edge->isVertical()) {
    return local_coord;
  }
  return edge->length - local_coord;
}

static GridPathLayout
resolveGridPathLayout(const GridInfo &grid, NetPathTypeInGrid path_type,
                      const std::map<Direction, double> &edge_pos,
                      double corner_start_offset) {
  const Box &b = grid.physical_bounds;
  const double W = b.width();
  const double H = b.height();
  (void)corner_start_offset;

  auto clamp01 = [](double v, double lo, double hi) {
    return std::min(std::max(v, lo), hi);
  };
  auto mapLeft = [&](double y) {
    y = clamp01(y, 0.0, H);
    return Point2D(0, static_cast<int>(std::llround(y)));
  };
  auto mapRight = [&](double y) {
    y = clamp01(y, 0.0, H);
    return Point2D(static_cast<int>(std::llround(W)),
                   static_cast<int>(std::llround(y)));
  };
  auto mapUp = [&](double x) {
    x = clamp01(x, 0.0, W);
    return Point2D(static_cast<int>(std::llround(x)), 0);
  };
  auto mapDown = [&](double x) {
    x = clamp01(x, 0.0, W);
    return Point2D(static_cast<int>(std::llround(x)),
                   static_cast<int>(std::llround(H)));
  };
  auto get = [&](Direction d, double fallback) {
    auto it = edge_pos.find(d);
    return it == edge_pos.end() ? fallback : it->second;
  };

  GridPathLayout layout;
  switch (path_type) {
  case NetPathTypeInGrid::L_TO_R:
    layout.start = mapLeft(get(Direction::LEFT, H / 2));
    layout.end = mapRight(get(Direction::RIGHT, H / 2));
    layout.start_edge = Direction::LEFT;
    layout.end_edge = Direction::RIGHT;
    layout.forced_axis = 1;
    break;
  case NetPathTypeInGrid::R_TO_L:
    layout.start = mapRight(get(Direction::RIGHT, H / 2));
    layout.end = mapLeft(get(Direction::LEFT, H / 2));
    layout.start_edge = Direction::RIGHT;
    layout.end_edge = Direction::LEFT;
    layout.forced_axis = 1;
    break;
  case NetPathTypeInGrid::U_TO_D:
    layout.start = mapUp(get(Direction::UP, W / 2));
    layout.end = mapDown(get(Direction::DOWN, W / 2));
    layout.start_edge = Direction::UP;
    layout.end_edge = Direction::DOWN;
    layout.forced_axis = 0;
    break;
  case NetPathTypeInGrid::L_TO_D:
    layout.start = mapLeft(get(Direction::LEFT, H / 2));
    layout.end = mapDown(get(Direction::DOWN, W / 2));
    layout.start_edge = Direction::LEFT;
    layout.end_edge = Direction::DOWN;
    layout.forced_axis = 0;
    break;
  case NetPathTypeInGrid::R_TO_D:
    layout.start = mapRight(get(Direction::RIGHT, H / 2));
    layout.end = mapDown(get(Direction::DOWN, W / 2));
    layout.start_edge = Direction::RIGHT;
    layout.end_edge = Direction::DOWN;
    layout.forced_axis = 0;
    break;
  case NetPathTypeInGrid::UL_TO_R:
    layout.start = mapUp(0.0);
    layout.end = mapRight(get(Direction::RIGHT, H / 2));
    layout.start_edge = Direction::UP;
    layout.end_edge = Direction::RIGHT;
    layout.forced_axis = 1;
    break;
  case NetPathTypeInGrid::UR_TO_L:
    layout.start = mapUp(W);
    layout.end = mapLeft(get(Direction::LEFT, H / 2));
    layout.start_edge = Direction::UP;
    layout.end_edge = Direction::LEFT;
    layout.forced_axis = 1;
    break;
  case NetPathTypeInGrid::UL_TO_D:
    layout.start = mapLeft(0.0);
    layout.end = mapDown(get(Direction::DOWN, W / 2));
    layout.start_edge = Direction::LEFT;
    layout.end_edge = Direction::DOWN;
    layout.forced_axis = 0;
    break;
  case NetPathTypeInGrid::UR_TO_D:
    layout.start = mapRight(0.0);
    layout.end = mapDown(get(Direction::DOWN, W / 2));
    layout.start_edge = Direction::RIGHT;
    layout.end_edge = Direction::DOWN;
    layout.forced_axis = 0;
    break;
  default:
    layout.start = mapLeft(get(Direction::LEFT, H / 2));
    layout.end = mapRight(get(Direction::RIGHT, H / 2));
    layout.start_edge = Direction::LEFT;
    layout.end_edge = Direction::RIGHT;
    layout.forced_axis = 1;
    break;
  }
  return layout;
}

static bool viaOnGridEdge(const Point2D &via_local, Direction edge, double W,
                          double H, double &orth_coord) {
  constexpr double eps = 1.0;
  switch (edge) {
  case Direction::LEFT:
    if (std::abs(via_local.x) <= eps) {
      orth_coord = static_cast<double>(via_local.y);
      return true;
    }
    return false;
  case Direction::RIGHT:
    if (std::abs(via_local.x - W) <= eps) {
      orth_coord = static_cast<double>(via_local.y);
      return true;
    }
    return false;
  case Direction::UP:
    if (std::abs(via_local.y) <= eps) {
      orth_coord = static_cast<double>(via_local.x);
      return true;
    }
    return false;
  case Direction::DOWN:
    if (std::abs(via_local.y - H) <= eps) {
      orth_coord = static_cast<double>(via_local.x);
      return true;
    }
    return false;
  }
  return false;
}

static double pointScalarOnSide(const Point2D &pt, Direction edge) {
  switch (edge) {
  case Direction::LEFT:
  case Direction::RIGHT:
    return static_cast<double>(pt.y);
  case Direction::UP:
  case Direction::DOWN:
    return static_cast<double>(pt.x);
  }
  return 0.0;
}

static bool pathUsesDiagonalAtEdge(NetPathTypeInGrid path_type,
                                   Direction edge_dir) {
  switch (path_type) {
  case NetPathTypeInGrid::L_TO_R:
    return edge_dir == Direction::LEFT || edge_dir == Direction::RIGHT;
  case NetPathTypeInGrid::R_TO_L:
    return edge_dir == Direction::LEFT || edge_dir == Direction::RIGHT;
  case NetPathTypeInGrid::U_TO_D:
    return edge_dir == Direction::UP || edge_dir == Direction::DOWN;
  case NetPathTypeInGrid::L_TO_D:
    return edge_dir == Direction::LEFT;
  case NetPathTypeInGrid::R_TO_D:
    return edge_dir == Direction::RIGHT;
  case NetPathTypeInGrid::UL_TO_R:
  case NetPathTypeInGrid::UR_TO_L:
  case NetPathTypeInGrid::UL_TO_D:
  case NetPathTypeInGrid::UR_TO_D:
    return false;
  default:
    return false;
  }
}

static bool pathTouchesBoundaryEdge(NetPathTypeInGrid path_type,
                                    Direction edge_dir) {
  switch (path_type) {
  case NetPathTypeInGrid::L_TO_R:
  case NetPathTypeInGrid::R_TO_L:
    return edge_dir == Direction::LEFT || edge_dir == Direction::RIGHT;
  case NetPathTypeInGrid::U_TO_D:
    return edge_dir == Direction::UP || edge_dir == Direction::DOWN;
  case NetPathTypeInGrid::UL_TO_R:
    return edge_dir == Direction::UP || edge_dir == Direction::RIGHT;
  case NetPathTypeInGrid::UR_TO_L:
    return edge_dir == Direction::UP || edge_dir == Direction::LEFT;
  case NetPathTypeInGrid::UL_TO_D:
    return edge_dir == Direction::LEFT || edge_dir == Direction::DOWN;
  case NetPathTypeInGrid::UR_TO_D:
    return edge_dir == Direction::RIGHT || edge_dir == Direction::DOWN;
  case NetPathTypeInGrid::L_TO_D:
    return edge_dir == Direction::LEFT || edge_dir == Direction::DOWN;
  case NetPathTypeInGrid::R_TO_D:
    return edge_dir == Direction::RIGHT || edge_dir == Direction::DOWN;
  default:
    return false;
  }
}

bool isAxisSegment(const Point2D &a, const Point2D &b) {
  return a.x == b.x || a.y == b.y;
}

bool isDiag45Segment(const Point2D &a, const Point2D &b) {
  int dx = b.x - a.x;
  int dy = b.y - a.y;
  return dx != 0 && std::abs(dx) == std::abs(dy);
}

constexpr double kRouteTurnTargetDeg = 135.0;
constexpr double kRouteStraightDeg = 180.0;
constexpr double kRouteTurnTolDeg = 1e-3;

double computeTurnAngleDeg(const Point2D &prev, const Point2D &curr,
                           const Point2D &next) {
  const double v1x = static_cast<double>(prev.x - curr.x);
  const double v1y = static_cast<double>(prev.y - curr.y);
  const double v2x = static_cast<double>(next.x - curr.x);
  const double v2y = static_cast<double>(next.y - curr.y);
  const double len1 = std::hypot(v1x, v1y);
  const double len2 = std::hypot(v2x, v2y);
  if (len1 <= 1e-9 || len2 <= 1e-9) {
    return 180.0;
  }
  double cosine = (v1x * v2x + v1y * v2y) / (len1 * len2);
  cosine = std::max(-1.0, std::min(1.0, cosine));
  return std::acos(cosine) * 180.0 / std::acos(-1.0);
}

struct TurnStyleViolation {
  size_t waypoint_idx = 0;
  double angle_deg = 0.0;
  bool illegal_direction = false;
};

std::vector<TurnStyleViolation>
collectTurnStyleViolations(const SegmentInfo &seg) {
  std::vector<TurnStyleViolation> violations;
  if (seg.waypoints.size() < 3) {
    return violations;
  }

  for (size_t i = 1; i + 1 < seg.waypoints.size(); ++i) {
    const Point2D &prev = seg.waypoints[i - 1];
    const Point2D &curr = seg.waypoints[i];
    const Point2D &next = seg.waypoints[i + 1];
    const bool prev_legal =
        isAxisSegment(prev, curr) || isDiag45Segment(prev, curr);
    const bool next_legal =
        isAxisSegment(curr, next) || isDiag45Segment(curr, next);
    if (!prev_legal || !next_legal) {
      violations.push_back({i, 0.0, true});
      continue;
    }

    const double angle_deg = computeTurnAngleDeg(prev, curr, next);
    if (std::abs(angle_deg - kRouteStraightDeg) <= kRouteTurnTolDeg ||
        std::abs(angle_deg - kRouteTurnTargetDeg) <= kRouteTurnTolDeg) {
      continue;
    }
    violations.push_back({i, angle_deg, false});
  }
  return violations;
}

struct ShortAxisStubViolation {
  size_t waypoint_idx = 0;
  int length = 0;
  int required = 0;
};

static bool isRelaxedCornerEndpointShortAxis(const SegmentInfo &seg,
                                             size_t waypoint_idx,
                                             int min_straight_len) {
  if (seg.waypoints.size() < 4 || waypoint_idx == 0 ||
      waypoint_idx + 2 >= seg.waypoints.size()) {
    return false;
  }

  const Point2D &a = seg.waypoints[waypoint_idx - 1];
  const Point2D &b = seg.waypoints[waypoint_idx];
  const Point2D &c = seg.waypoints[waypoint_idx + 1];
  const Point2D &d = seg.waypoints[waypoint_idx + 2];
  if (!isDiag45Segment(a, b) || !isAxisSegment(b, c) ||
      !isDiag45Segment(c, d)) {
    return false;
  }

  const int dx1 = b.x - a.x;
  const int dy1 = b.y - a.y;
  const int dx2 = d.x - c.x;
  const int dy2 = d.y - c.y;
  const bool same_diag_direction =
      (dx1 > 0) == (dx2 > 0) && (dy1 > 0) == (dy2 > 0);
  if (!same_diag_direction) {
    return false;
  }

  const int mandatory_corner_diag_proj = 2 * min_straight_len;
  if (waypoint_idx == 1 &&
      std::abs(dx1) >= mandatory_corner_diag_proj) {
    return true;
  }
  if (waypoint_idx + 2 == seg.waypoints.size() - 1 &&
      std::abs(dx2) >= mandatory_corner_diag_proj) {
    return true;
  }
  return false;
}

std::vector<ShortAxisStubViolation>
collectShortAxisStubViolations(const SegmentInfo &seg, int min_straight_len) {
  std::vector<ShortAxisStubViolation> violations;
  if (min_straight_len <= 0 || seg.waypoints.size() < 4) {
    return violations;
  }

  for (size_t i = 1; i + 2 < seg.waypoints.size(); ++i) {
    const Point2D &a = seg.waypoints[i - 1];
    const Point2D &b = seg.waypoints[i];
    const Point2D &c = seg.waypoints[i + 1];
    const Point2D &d = seg.waypoints[i + 2];
    if (!isDiag45Segment(a, b) || !isAxisSegment(b, c) ||
        !isDiag45Segment(c, d)) {
      continue;
    }
    if (isRelaxedCornerEndpointShortAxis(seg, i, min_straight_len)) {
      continue;
    }
    const int len = std::abs(c.x - b.x) + std::abs(c.y - b.y);
    if (len < min_straight_len) {
      violations.push_back({i, len, min_straight_len});
    }
  }
  return violations;
}

enum class RoutePrimitiveKind {
  H_POS,
  H_NEG,
  V_POS,
  V_NEG,
  D_POS,
  D_NEG,
  OTHER,
};

struct GridRouteContractViolation {
  std::string reason;
  size_t segment_idx = 0;
  int length = 0;
  double required = 0.0;
};

static RoutePrimitiveKind classifyRoutePrimitive(const Point2D &a,
                                                 const Point2D &b) {
  const int dx = b.x - a.x;
  const int dy = b.y - a.y;
  if (dy == 0 && dx > 0) {
    return RoutePrimitiveKind::H_POS;
  }
  if (dy == 0 && dx < 0) {
    return RoutePrimitiveKind::H_NEG;
  }
  if (dx == 0 && dy > 0) {
    return RoutePrimitiveKind::V_POS;
  }
  if (dx == 0 && dy < 0) {
    return RoutePrimitiveKind::V_NEG;
  }
  if (dx > 0 && dy > 0 && dx == dy) {
    return RoutePrimitiveKind::D_POS;
  }
  if (dx < 0 && dy > 0 && -dx == dy) {
    return RoutePrimitiveKind::D_NEG;
  }
  return RoutePrimitiveKind::OTHER;
}

static int primitiveLength(const Point2D &a, const Point2D &b) {
  return std::abs(b.x - a.x) + std::abs(b.y - a.y);
}

static int diagProjectionLength(const Point2D &a, const Point2D &b) {
  return std::abs(b.x - a.x);
}

static bool approxSamePoint(const Point2D &lhs, const Point2D &rhs,
                            int tol = 1) {
  return std::abs(lhs.x - rhs.x) <= tol && std::abs(lhs.y - rhs.y) <= tol;
}

static std::vector<Point2D>
simplifyContractPolyline(const std::vector<Point2D> &waypoints) {
  std::vector<Point2D> deduped;
  deduped.reserve(waypoints.size());
  for (const auto &pt : waypoints) {
    if (deduped.empty() || !(deduped.back() == pt)) {
      deduped.push_back(pt);
    }
  }
  if (deduped.size() < 3) {
    return deduped;
  }

  std::vector<Point2D> simplified;
  simplified.reserve(deduped.size());
  simplified.push_back(deduped.front());
  for (size_t i = 1; i + 1 < deduped.size(); ++i) {
    const Point2D &prev = simplified.back();
    const Point2D &curr = deduped[i];
    const Point2D &next = deduped[i + 1];
    const long long v1x = static_cast<long long>(curr.x) - prev.x;
    const long long v1y = static_cast<long long>(curr.y) - prev.y;
    const long long v2x = static_cast<long long>(next.x) - curr.x;
    const long long v2y = static_cast<long long>(next.y) - curr.y;
    if (v1x * v2y - v1y * v2x != 0) {
      simplified.push_back(curr);
    }
  }
  simplified.push_back(deduped.back());
  return simplified;
}

static std::vector<GridRouteContractViolation>
collectCornerStartPatternViolations(const SegmentInfo &seg,
                                    NetPathTypeInGrid path_type,
                                    double min_axis_len,
                                    double min_diag_proj,
                                    const Point2D &expected_start) {
  switch (path_type) {
  case NetPathTypeInGrid::UL_TO_D:
  case NetPathTypeInGrid::UR_TO_D:
  case NetPathTypeInGrid::UL_TO_R:
  case NetPathTypeInGrid::UR_TO_L:
    break;
  default:
    return {};
  }

  std::vector<GridRouteContractViolation> violations;
  if (seg.waypoints.size() < 2) {
    violations.push_back(
        {"unexpected_segment_count", 0,
         static_cast<int>(seg.waypoints.size() > 0 ? seg.waypoints.size() - 1
                                                   : 0),
         2.0});
    return violations;
  }

  if (!approxSamePoint(seg.waypoints.front(), expected_start)) {
    violations.push_back({"corner_start_mismatch", 0, 0, 0.0});
    return violations;
  }
  std::vector<Point2D> normalized_waypoints = simplifyContractPolyline(seg.waypoints);
  if (normalized_waypoints.size() < 2) {
    violations.push_back(
        {"unexpected_segment_count", 0,
         static_cast<int>(normalized_waypoints.size() > 0
                              ? normalized_waypoints.size() - 1
                              : 0),
         1.0});
    return violations;
  }

  std::vector<RoutePrimitiveKind> kinds;
  kinds.reserve(normalized_waypoints.size() - 1);
  for (size_t i = 1; i < normalized_waypoints.size(); ++i) {
    kinds.push_back(
        classifyRoutePrimitive(normalized_waypoints[i - 1],
                               normalized_waypoints[i]));
  }

  bool has_diag = false;
  size_t diag_idx = 0;
  size_t tail_idx = 0;
  auto push_pattern_violation = [&](size_t idx) {
    violations.push_back({"pattern_mismatch", idx, 0, 0.0});
  };

  switch (path_type) {
  case NetPathTypeInGrid::UL_TO_D:
    if (kinds.size() == 1) {
      if (kinds[0] != RoutePrimitiveKind::V_POS) {
        push_pattern_violation(0);
        return violations;
      }
      tail_idx = 0;
    } else if (kinds.size() == 2) {
      if (kinds[0] != RoutePrimitiveKind::D_POS ||
          kinds[1] != RoutePrimitiveKind::V_POS) {
        push_pattern_violation(kinds[0] != RoutePrimitiveKind::D_POS ? 0 : 1);
        return violations;
      }
      has_diag = true;
      diag_idx = 0;
      tail_idx = 1;
    } else if (kinds.size() == 3) {
      if (kinds[0] != RoutePrimitiveKind::H_POS ||
          kinds[1] != RoutePrimitiveKind::D_POS ||
          kinds[2] != RoutePrimitiveKind::V_POS) {
        push_pattern_violation(kinds[0] != RoutePrimitiveKind::H_POS
                                   ? 0
                                   : (kinds[1] != RoutePrimitiveKind::D_POS ? 1
                                                                             : 2));
        return violations;
      }
      has_diag = true;
      diag_idx = 1;
      tail_idx = 2;
    } else {
      violations.push_back({"unexpected_segment_count", 0,
                            static_cast<int>(kinds.size()), 3.0});
      return violations;
    }
    break;
  case NetPathTypeInGrid::UR_TO_D:
    if (kinds.size() == 1) {
      if (kinds[0] != RoutePrimitiveKind::V_POS) {
        push_pattern_violation(0);
        return violations;
      }
      tail_idx = 0;
    } else if (kinds.size() == 2) {
      if (kinds[0] != RoutePrimitiveKind::D_NEG ||
          kinds[1] != RoutePrimitiveKind::V_POS) {
        push_pattern_violation(kinds[0] != RoutePrimitiveKind::D_NEG ? 0 : 1);
        return violations;
      }
      has_diag = true;
      diag_idx = 0;
      tail_idx = 1;
    } else if (kinds.size() == 3) {
      if (kinds[0] != RoutePrimitiveKind::H_NEG ||
          kinds[1] != RoutePrimitiveKind::D_NEG ||
          kinds[2] != RoutePrimitiveKind::V_POS) {
        push_pattern_violation(kinds[0] != RoutePrimitiveKind::H_NEG
                                   ? 0
                                   : (kinds[1] != RoutePrimitiveKind::D_NEG ? 1
                                                                             : 2));
        return violations;
      }
      has_diag = true;
      diag_idx = 1;
      tail_idx = 2;
    } else {
      violations.push_back({"unexpected_segment_count", 0,
                            static_cast<int>(kinds.size()), 3.0});
      return violations;
    }
    break;
  case NetPathTypeInGrid::UL_TO_R:
    if (kinds.size() == 1) {
      if (kinds[0] != RoutePrimitiveKind::H_POS) {
        push_pattern_violation(0);
        return violations;
      }
      tail_idx = 0;
    } else if (kinds.size() == 2) {
      if (kinds[0] != RoutePrimitiveKind::D_POS ||
          kinds[1] != RoutePrimitiveKind::H_POS) {
        push_pattern_violation(kinds[0] != RoutePrimitiveKind::D_POS ? 0 : 1);
        return violations;
      }
      has_diag = true;
      diag_idx = 0;
      tail_idx = 1;
    } else if (kinds.size() == 3) {
      if (kinds[0] != RoutePrimitiveKind::V_POS ||
          kinds[1] != RoutePrimitiveKind::D_POS ||
          kinds[2] != RoutePrimitiveKind::H_POS) {
        push_pattern_violation(kinds[0] != RoutePrimitiveKind::V_POS
                                   ? 0
                                   : (kinds[1] != RoutePrimitiveKind::D_POS ? 1
                                                                             : 2));
        return violations;
      }
      has_diag = true;
      diag_idx = 1;
      tail_idx = 2;
    } else {
      violations.push_back({"unexpected_segment_count", 0,
                            static_cast<int>(kinds.size()), 3.0});
      return violations;
    }
    break;
  case NetPathTypeInGrid::UR_TO_L:
    if (kinds.size() == 1) {
      if (kinds[0] != RoutePrimitiveKind::H_NEG) {
        push_pattern_violation(0);
        return violations;
      }
      tail_idx = 0;
    } else if (kinds.size() == 2) {
      if (kinds[0] != RoutePrimitiveKind::D_NEG ||
          kinds[1] != RoutePrimitiveKind::H_NEG) {
        push_pattern_violation(kinds[0] != RoutePrimitiveKind::D_NEG ? 0 : 1);
        return violations;
      }
      has_diag = true;
      diag_idx = 0;
      tail_idx = 1;
    } else if (kinds.size() == 3) {
      if (kinds[0] != RoutePrimitiveKind::V_POS ||
          kinds[1] != RoutePrimitiveKind::D_NEG ||
          kinds[2] != RoutePrimitiveKind::H_NEG) {
        push_pattern_violation(kinds[0] != RoutePrimitiveKind::V_POS
                                   ? 0
                                   : (kinds[1] != RoutePrimitiveKind::D_NEG ? 1
                                                                             : 2));
        return violations;
      }
      has_diag = true;
      diag_idx = 1;
      tail_idx = 2;
    } else {
      violations.push_back({"unexpected_segment_count", 0,
                            static_cast<int>(kinds.size()), 3.0});
      return violations;
    }
    break;
  default:
    break;
  }

  if (has_diag) {
    const int diag_len =
        diagProjectionLength(normalized_waypoints[diag_idx],
                             normalized_waypoints[diag_idx + 1]);
    if (static_cast<double>(diag_len) + 1e-6 < min_diag_proj) {
      violations.push_back(
          {"diag_too_short", diag_idx, diag_len, min_diag_proj});
    }
  }

  const int tail_len = primitiveLength(normalized_waypoints[tail_idx],
                                       normalized_waypoints[tail_idx + 1]);
  if (static_cast<double>(tail_len) + 1e-6 < min_axis_len) {
    violations.push_back(
        {"trailing_axis_too_short", tail_idx, tail_len, min_axis_len});
  }

  return violations;
}



} // namespace

static double pointSegmentDistance(const Point2D &p, const Point2D &a,
                                   const Point2D &b);
static double segmentSegmentDistance(const Point2D &p1, const Point2D &q1,
                                     const Point2D &p2, const Point2D &q2);

SegmentGenerator::SegmentGenerator(SimpleDatabase &db, const ILPSolver &solver,
                                   const Heuristics &heuristics,
                                   const SolverOptions &options)
    : m_db(db), m_solver(solver), m_heuristics(heuristics), m_options(options) {
  if (m_options.debug_mode) {
    m_debug_log.open(m_options.log_file_prefix + "segment_generator_info.log");
    if (!m_debug_log.is_open()) {
      std::cerr << "[ERROR] Failed to open segment generator debug log file: "
                << m_options.log_file_prefix + "segment_generator_debug.log"
                << std::endl;
    }
  }
  std::cout << "[SegmentGenerator] SegmentGenerator initialized." << std::endl;
}

SegmentGenerator::~SegmentGenerator() {
  if (m_options.debug_mode) {
    m_debug_log.close();
  }
}

bool SegmentGenerator::generateSegments() {
  std::cout << "\n=== Segment Generation Process Started ===" << std::endl;

  // Phase 1: Initialize Grid systems and Via positions
  if (!initializeGridAndVias()) {
    std::cerr << "[ERROR] Failed to initialize grid systems and vias."
              << std::endl;
    return false;
  }

  // Phase 2: Analyze nets passing through each Grid
  if (!analyzeNetPathsInGrids()) {
    std::cerr << "[ERROR] Failed to analyze net paths in grids." << std::endl;
    return false;
  }

  // Output debug information for path analysis
  if (m_options.debug_mode) {
    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      for (int layer = 0; layer < m_options.used_routing_layers; ++layer) {
        logGridNetInformation(chiplet_idx, layer);
      }
    }
  }

  // Phase 3: Generate wire segments for all grids
  if (!generateSegmentsForAllGrids()) {
    std::cerr << "[ERROR] Failed to generate segments for grids." << std::endl;
    return false;
  }

  // Phase 4: Connect and validate hierarchical segments
  if (!generateChipletLevelSegments()) {
    std::cerr << "[ERROR] Segment continuity validation failed." << std::endl;
    return false;
  }
  if (!repairChipletStitchGeometry()) {
    std::cerr << "[ERROR] Chiplet stitch repair failed." << std::endl;
    return false;
  }
  if (m_options.debug_mode) {
    logChipletLevelSpacingAudit();
  }

  // Phase 5: Generate Area region segments
  if (!generateAreaLevelSegments()) {
    std::cerr << "[ERROR] Failed to generate area level segments." << std::endl;
    return false;
  }

  // Phase 6: Connect all segments into complete segments
  if (!connectAllSegmentsIntoComplete()) {
    std::cerr << "[ERROR] Failed to connect all segments." << std::endl;
    return false;
  }

  // Complete-route post-repair fixes residual same-layer shorts that can
  // remain after grid/area synthesis.
  if (!runCompleteRouteGeometryCheck()) {
    std::cerr << "[WARNING] Final complete-route geometry check reports violations."
              << std::endl;
  }

  printSegmentStatistics();
  std::cout << "=== Segment Generation Process Completed Successfully ==="
            << std::endl;
  return true;
}

bool SegmentGenerator::convertToFinalSolution(RoutingSolution &final_solution) {
  std::cout << "[SegmentGenerator] Converting to final routing solution..."
            << std::endl;

  // Clear existing physical routing data (preserve ILP solution data)
  final_solution.wire_segments.clear();
  final_solution.vias.clear();
  final_solution.net_to_segments.clear();
  final_solution.net_to_vias.clear();

  // Convert complete-level segments to final wire segments
  if (segments_by_type.find(SegmentType::COMPLETE_LEVEL) !=
      segments_by_type.end()) {
    const auto &complete_segment_ids =
        segments_by_type.at(SegmentType::COMPLETE_LEVEL);

    for (int segment_id : complete_segment_ids) {
      const auto &segment = m_segment_solution.segments[segment_id];

      // Create simplified wire segment
      WireSegment wire_segment;
      wire_segment.net_id = segment.net_id;
      wire_segment.layer = segment.layer;
      wire_segment.waypoints =
          segment.waypoints; // Already in absolute coordinates
      wire_segment.wire_width = segment.wire_width;

      int wire_id = final_solution.wire_segments.size();
      final_solution.wire_segments.push_back(wire_segment);
      final_solution.net_to_segments[wire_segment.net_id].push_back(wire_id);
    }
  }

  // Convert vias to final via points (only escape vias)
  for (const auto &via : m_segment_solution.vias) {
    ViaPoint via_point;
    via_point.net_id = via.net_id;
    via_point.layer = via.layer;
    via_point.position = via.pos; // Already in global coordinates

    int via_id = final_solution.vias.size();
    final_solution.vias.push_back(via_point);
    final_solution.net_to_vias[via_point.net_id].push_back(via_id);
  }

  std::cout << "[SegmentGenerator] Converted "
            << final_solution.wire_segments.size() << " wire segments and "
            << final_solution.vias.size() << " vias." << std::endl;
  return true;
}

// ========== PHASE 1: INITIALIZATION ==========

bool SegmentGenerator::initializeGridAndVias() {
  std::cout << "\n--- Phase 1: Initializing Grid Systems and Vias ---"
            << std::endl;

  // Initialize grid systems for both chiplets
  if (!initializeGridSystems()) {
    std::cerr << "[ERROR] Failed to initialize database grid systems."
              << std::endl;
    return false;
  }

  // Generate Via information based on ILP solution
  if (!generateViaInformation()) {
    std::cerr << "[ERROR] Failed to generate via information." << std::endl;
    return false;
  }

  std::cout
      << "[SegmentGenerator] Grid systems and vias initialized successfully."
      << std::endl;
  return true;
}

bool SegmentGenerator::initializeGridSystems() {
  std::cout
      << "[SegmentGenerator] Initializing grid/edge/point systems (one-pass)"
      << std::endl;

  int num_layers = m_options.used_routing_layers;

  auto build_for_chiplet = [&](int chiplet_idx) {
    // 1) Collect complete bump positions (relative to die edge)
    const ModuleContext &module_ctx = m_db.module_dims.module(chiplet_idx);
    const auto &rel_positions = module_ctx.bump_positions_rel;
    const PhysicalParams &phys = module_ctx.physical_params;

    std::vector<double> xs, ys;
    xs.reserve(rel_positions.size());
    ys.reserve(rel_positions.size());
    for (const auto &p : rel_positions) {
      xs.push_back(p.x);
      ys.push_back(p.y);
    }
    std::sort(xs.begin(), xs.end());
    xs.erase(std::unique(xs.begin(), xs.end()), xs.end());
    std::sort(ys.begin(), ys.end());
    ys.erase(std::unique(ys.begin(), ys.end()), ys.end());

    if (xs.empty() || ys.empty()) {
      std::cerr << "[ERROR] No bump positions found for module " << chiplet_idx
                << std::endl;
      return false;
    }

    // 2) Build boundary coordinates (extend by one pitch at both extremes)
    std::vector<double> x_bounds;
    std::vector<double> y_bounds;
    x_bounds.reserve(xs.size() + 2);
    y_bounds.reserve(ys.size() + 2);
    x_bounds.push_back(xs.front() - phys.h_bump_pitch);
    for (double x : xs)
      x_bounds.push_back(x);
    x_bounds.push_back(xs.back() + phys.h_bump_pitch);
    y_bounds.push_back(ys.front() - phys.v_bump_pitch);
    for (double y : ys)
      y_bounds.push_back(y);
    y_bounds.push_back(ys.back() + phys.v_bump_pitch);

    int grid_rows = static_cast<int>(y_bounds.size()) - 1; // cells in Y
    int grid_cols = static_cast<int>(x_bounds.size()) - 1; // cells in X

    // 3) Initialize grid system
    auto &gs = (chiplet_idx == 1) ? grid_system_1 : grid_system_2;
    gs.chiplet_idx = chiplet_idx;
    gs.num_grid_rows = grid_rows;
    gs.num_grid_cols = grid_cols;
    gs.num_layers = num_layers;
    gs.grids.clear();
    gs.grids.resize(num_layers);
    for (int layer = 0; layer < num_layers; ++layer) {
      gs.grids[layer].resize(grid_rows);
      for (int r = 0; r < grid_rows; ++r) {
        gs.grids[layer][r].resize(grid_cols);
        for (int c = 0; c < grid_cols; ++c) {
          GridInfo &g = gs.grids[layer][r][c];
          g.coord = GridCoord(r, c);
          g.layer = layer;
          double llx = std::min(x_bounds[c], x_bounds[c + 1]);
          double urx = std::max(x_bounds[c], x_bounds[c + 1]);
          double lly = std::min(y_bounds[r], y_bounds[r + 1]);
          double ury = std::max(y_bounds[r], y_bounds[r + 1]);
          g.physical_bounds = Box(llx, lly, urx, ury);

          int track_id;
          if (isTrackBoundaryGrid(chiplet_idx, GridCoord(r, c), track_id)) {
            g.is_track_boundary = true;
            g.associated_track = track_id;
          }
        }
      }
    }

    // 4) Initialize point system (grid intersections) shared across layers
    auto &ps = (chiplet_idx == 1) ? grid_point_system_1 : grid_point_system_2;
    ps.chiplet_idx = chiplet_idx;
    ps.num_grid_rows = grid_rows;
    ps.num_grid_cols = grid_cols;
    ps.num_layers = num_layers;
    ps.grid_points.clear();
    ps.grid_points.resize(num_layers);
    for (int layer = 0; layer < num_layers; ++layer) {
      ps.grid_points[layer].resize(grid_rows + 1);
      for (int r = 0; r <= grid_rows; ++r) {
        ps.grid_points[layer][r].resize(grid_cols + 1);
        for (int c = 0; c <= grid_cols; ++c) {
          ps.grid_points[layer][r][c] = Point2D(x_bounds[c], y_bounds[r]);
        }
      }
    }

    // 5) Initialize edge system and connect edges to grids
    auto &es = (chiplet_idx == 1) ? edge_system_1 : edge_system_2;
    es.initialize(chiplet_idx, grid_rows, grid_cols, num_layers);
    for (int layer = 0; layer < num_layers; ++layer) {
      // Horizontal edges
      for (int row = 0; row < es.num_h_edge_rows; ++row) {
        for (int col = 0; col < es.num_h_edge_cols; ++col) {
          GridEdge *h = es.getHorizontalEdge(layer, row, col);
          if (!h)
            continue;
          h->coord = GridEdgeCoord(row, col, GridEdgeType::HORIZONTAL, layer);
          h->chiplet_idx = chiplet_idx;
          h->layer = layer;
          h->left_or_up_grid = GridCoord(row, col);
          h->right_or_down_grid = GridCoord(row - 1, col);
          h->length = calculateEdgeLength(*h);

          if (gs.isValidGrid(layer, row, col)) {
            gs.getGrid(layer, row, col).adjacent_edges[Direction::DOWN] = h;
          }
          if (gs.isValidGrid(layer, row - 1, col)) {
            gs.getGrid(layer, row - 1, col).adjacent_edges[Direction::UP] = h;
          }
        }
      }
      // Vertical edges
      for (int row = 0; row < es.num_v_edge_rows; ++row) {
        for (int col = 0; col < es.num_v_edge_cols; ++col) {
          GridEdge *v = es.getVerticalEdge(layer, row, col);
          if (!v)
            continue;
          v->coord = GridEdgeCoord(row, col, GridEdgeType::VERTICAL, layer);
          v->chiplet_idx = chiplet_idx;
          v->layer = layer;
          v->left_or_up_grid = GridCoord(row, col - 1);
          v->right_or_down_grid = GridCoord(row, col);
          v->length = calculateEdgeLength(*v);

          if (gs.isValidGrid(layer, row, col)) {
            gs.getGrid(layer, row, col).adjacent_edges[Direction::LEFT] = v;
          }
          if (gs.isValidGrid(layer, row, col - 1)) {
            gs.getGrid(layer, row, col - 1).adjacent_edges[Direction::RIGHT] =
                v;
          }
        }
      }
    }

    return true;
  };

  bool ok1 = build_for_chiplet(1);
  bool ok2 = build_for_chiplet(2);
  if (!ok1 || !ok2)
    return false;

  std::cout << "[SegmentGenerator] Grid/Edge/Point systems initialized. "
            << "Chiplet 1: " << grid_system_1.num_grid_rows << "x"
            << grid_system_1.num_grid_cols << "x" << grid_system_1.num_layers
            << ", Chiplet 2: " << grid_system_2.num_grid_rows << "x"
            << grid_system_2.num_grid_cols << "x" << grid_system_2.num_layers
            << std::endl;
  return true;
}

bool SegmentGenerator::generateViaInformation() {
  std::cout << "[SegmentGenerator] Generating via information..." << std::endl;

  const auto &solution = m_solver.getSolution();

  // Create vias for each routed net at its bump positions
  // Via creation logic: if net is assigned to layer n, create vias at layers
  // 0~n (through-hole model)
  for (const auto &assignment : solution.assignments) {
    int net_id = assignment.net_id;
    int target_layer = assignment.layer;

    const NetInfo *net_info = m_db.findNetInfo(net_id);
    if (!net_info) {
      std::cerr << "[WARNING] Net " << net_id << " information not found."
                << std::endl;
      continue;
    }

    // Create through-hole vias from layer 0 to target_layer
    for (int layer = 0; layer <= target_layer; ++layer) {
      // Create via for Chiplet 1
      int via_id_1 =
          createViaForNet(net_id, layer, 1, net_info->r1, net_info->c1);
      if (via_id_1 >= 0) {
        net_vias[net_id].push_back(via_id_1);
        layer_vias[layer].push_back(via_id_1);
      }

      // Create via for Chiplet 2
      int via_id_2 =
          createViaForNet(net_id, layer, 2, net_info->r2, net_info->c2);
      if (via_id_2 >= 0) {
        net_vias[net_id].push_back(via_id_2);
        layer_vias[layer].push_back(via_id_2);
      }
    }
  }

  std::cout << "[SegmentGenerator] Generated " << m_segment_solution.vias.size()
            << " vias for " << solution.assignments.size() << " routed nets."
            << std::endl;
  return true;
}

bool SegmentGenerator::initializeGridEdgesAndConnections() {
  std::cout << "[SegmentGenerator] Initializing grid edges and connections..."
            << std::endl;

  // Initialize edge systems for both chiplets
  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    auto &grid_system = getGridSystem(chiplet_idx);
    auto &edge_system = getGridEdgeSystem(chiplet_idx);

    // Initialize all edges and connect them to grids
    for (int layer = 0; layer < grid_system.num_layers; ++layer) {

      // Initialize horizontal edges
      for (int row = 0; row < edge_system.num_h_edge_rows; ++row) {
        for (int col = 0; col < edge_system.num_h_edge_cols; ++col) {
          GridEdge *h_edge = edge_system.getHorizontalEdge(layer, row, col);
          if (h_edge) {
            h_edge->coord =
                GridEdgeCoord(row, col, GridEdgeType::HORIZONTAL, layer);
            h_edge->chiplet_idx = chiplet_idx;
            h_edge->layer = layer;
            h_edge->left_or_up_grid = GridCoord(row, col);
            h_edge->right_or_down_grid = GridCoord(row - 1, col);
            h_edge->length = calculateEdgeLength(
                *h_edge); // [NEW] Calculate and store length

            // Connect grids to this edge
            if (grid_system.isValidGrid(layer, row, col)) {
              grid_system.getGrid(layer, row, col)
                  .adjacent_edges[Direction::DOWN] = h_edge;
            }
            if (grid_system.isValidGrid(layer, row - 1, col)) {
              grid_system.getGrid(layer, row - 1, col)
                  .adjacent_edges[Direction::UP] = h_edge;
            }
          }
        }
      }

      // Initialize vertical edges
      for (int row = 0; row < edge_system.num_v_edge_rows; ++row) {
        for (int col = 0; col < edge_system.num_v_edge_cols; ++col) {
          GridEdge *v_edge = edge_system.getVerticalEdge(layer, row, col);
          if (v_edge) {
            v_edge->coord =
                GridEdgeCoord(row, col, GridEdgeType::VERTICAL, layer);
            v_edge->chiplet_idx = chiplet_idx;
            v_edge->layer = layer;
            v_edge->left_or_up_grid = GridCoord(row, col - 1);
            v_edge->right_or_down_grid = GridCoord(row, col);
            v_edge->length = calculateEdgeLength(
                *v_edge); // [NEW] Calculate and store length

            // Connect grids to this edge
            if (grid_system.isValidGrid(layer, row, col)) {
              grid_system.getGrid(layer, row, col)
                  .adjacent_edges[Direction::LEFT] = v_edge;
            }
            if (grid_system.isValidGrid(layer, row, col - 1)) {
              grid_system.getGrid(layer, row, col - 1)
                  .adjacent_edges[Direction::RIGHT] = v_edge;
            }
          }
        }
      }
    }
  }

  std::cout << "[SegmentGenerator] Grid edges and connections initialized."
            << std::endl;
  return true;
}

int SegmentGenerator::createViaForNet(int net_id, int layer, int chiplet_idx,
                                      int bump_row, int bump_col) {
  // Create via information structure
  ViaInfo via;
  via.net_id = net_id;
  via.layer = layer;
  via.chiplet_idx = chiplet_idx;
  via.via_row = bump_row;
  via.via_col = bump_col;

  // Set via position using bump's die_edge coordinate system coordinates
  const NetInfo *net_info = m_db.findNetInfo(net_id);
  if (!net_info) {
    return -1;
  }

  // src/engines/chiplet_gr/alg/SegmentGenerator.cpp
  // Convert die-edge relative coordinates to absolute coordinates to align
  // via positions with final routing geometry.
  Point2D via_rel = (chiplet_idx == 1) ? net_info->bump1.relative_pos
                                       : net_info->bump2.relative_pos;
  via.pos = m_db.transformToAbsolute(via_rel, chiplet_idx);

  // Determine if this is an escape via (via at the target routing layer)
  via.is_escape_via =
      (layer == m_solver.getSolution().net_id_to_assignments.at(net_id).layer);

  // Add to solution
  int via_id = m_segment_solution.vias.size();
  m_segment_solution.vias.push_back(via);

  // Add to grid point mapping (via_row/col + 1 = grid_point row/col)
  GridPoint grid_point(bump_row + 1, bump_col + 1);
  grid_point_vias[chiplet_idx][layer][grid_point].push_back(via_id);

  // Add via to the 4 grids it touches at their respective corners
  auto &grid_system = (chiplet_idx == 1) ? grid_system_1 : grid_system_2;

  // Via is located at the intersection of 4 grids, need to add to each grid's
  // corresponding corner
  std::vector<std::pair<GridCoord, Corner>> grid_corners = {
      {GridCoord(bump_row, bump_col + 1),
       Corner::UL}, // Bottom-right grid's upper-left corner
      {GridCoord(bump_row, bump_col),
       Corner::UR}, // Bottom-left grid's upper-right corner
      {GridCoord(bump_row + 1, bump_col + 1),
       Corner::DL}, // Top-right grid's lower-left corner
      {GridCoord(bump_row + 1, bump_col),
       Corner::DR} // Top-left grid's lower-right corner
  };

  for (const auto &grid_corner : grid_corners) {
    const GridCoord &grid_coord = grid_corner.first;
    Corner corner = grid_corner.second;

    if (grid_system.isValidGrid(layer, grid_coord.row, grid_coord.col)) {
      auto &grid = grid_system.getGrid(layer, grid_coord.row, grid_coord.col);
      grid.via_ids.push_back(via_id);
      grid.setViaAtCorner(corner, true);
    }
  }

  return via_id;
}

// ========== PHASE 2: PATH ANALYSIS ==========

bool SegmentGenerator::analyzeNetPathsInGrids() {
  std::cout << "\n--- Phase 2: Analyzing Net Paths in Grids ---" << std::endl;

  const auto &solution = m_solver.getSolution();

  // Analyze path for each routed net on both chiplets
  for (const auto &assignment : solution.assignments) {
    int net_id = assignment.net_id;
    int layer = assignment.layer;

    // Analyze path on Chiplet 1
    auto path_1 = determineNetPathInGrids(net_id, 1, layer);
    net_grid_paths[1][layer][net_id] = path_1;

    // Cache path type for each grid and build grid-layer-nets mapping
    for (const auto &grid_coord : path_1) {
      auto key = std::make_pair(grid_coord, layer);
      // Add this net to the list of nets passing through this grid-layer
      // combination grid_layer_segments maps (chiplet, {grid_coord, layer}) ->
      // list of net_ids
      auto &net_list = grid_layer_segments[1][key];
      if (std::find(net_list.begin(), net_list.end(), net_id) ==
          net_list.end()) {
        net_list.push_back(net_id);
      }

      // Cache the path type for efficient lookup
      net_grid_path_types[1][net_id][grid_coord] =
          calculateNetPathTypeInGrid(net_id, 1, grid_coord, layer);
    }

    // Analyze path on Chiplet 2 (similar process)
    auto path_2 = determineNetPathInGrids(net_id, 2, layer);
    net_grid_paths[2][layer][net_id] = path_2;

    for (const auto &grid_coord : path_2) {
      auto key = std::make_pair(grid_coord, layer);
      auto &net_list = grid_layer_segments[2][key];
      if (std::find(net_list.begin(), net_list.end(), net_id) ==
          net_list.end()) {
        net_list.push_back(net_id);
      }

      net_grid_path_types[2][net_id][grid_coord] =
          calculateNetPathTypeInGrid(net_id, 2, grid_coord, layer);
    }
  }

  // Analyze net ordering on grid edges based on track ordering from ILP
  // solution
  analyzeGridEdgeNetOrders();

  std::cout << "[SegmentGenerator] Net path analysis completed." << std::endl;
  return true;
}

std::vector<GridCoord>
SegmentGenerator::determineNetPathInGrids(int net_id, int chiplet_idx,
                                          int layer) {
  std::vector<GridCoord> path;

  const NetInfo *net_info = m_db.findNetInfo(net_id);
  if (!net_info) {
    return path;
  }

  // Get bump position and escape track from ILP solution
  int bump_row = (chiplet_idx == 1) ? net_info->r1 : net_info->r2;
  int bump_col = (chiplet_idx == 1) ? net_info->c1 : net_info->c2;
  int escape_track = m_solver.getNetEscapeTrack(net_id, chiplet_idx);

  // Path generation: first horizontal movement to escape track, then vertical
  // escape

  if (escape_track <= bump_col) {
    // Escape to the left: horizontal grids have col range [escape_track,
    // bump_col]
    for (int col = bump_col; col >= escape_track; --col) {
      path.emplace_back(bump_row, col);
    }
  } else {
    // Escape to the right: horizontal grids have col range [bump_col+1,
    // escape_track]
    for (int col = bump_col + 1; col <= escape_track; ++col) {
      path.emplace_back(bump_row, col);
    }
  }

  // Vertical escape: from bump_row-1 downward to 0, col = escape_track
  for (int row = bump_row - 1; row >= 0; --row) {
    path.emplace_back(row, escape_track);
  }

  return path;
}

NetPathTypeInGrid SegmentGenerator::calculateNetPathTypeInGrid(
    int net_id, int chiplet_idx, const GridCoord &grid_coord, int layer) const {

  const NetInfo *net_info = m_db.findNetInfo(net_id);
  if (!net_info) {
    return NetPathTypeInGrid::OTHERS;
  }

  int bump_row = (chiplet_idx == 1) ? net_info->r1 : net_info->r2;
  int bump_col = (chiplet_idx == 1) ? net_info->c1 : net_info->c2;
  int escape_track = m_solver.getNetEscapeTrack(net_id, chiplet_idx);

  // Determine current grid's position and role in the path
  bool is_via_grid =
      (grid_coord.row == bump_row &&
       (grid_coord.col == bump_col || grid_coord.col == bump_col + 1));
  bool is_horizontal_path = (grid_coord.row == bump_row);
  bool is_vertical_path = (grid_coord.col == escape_track);

  if (escape_track == bump_col || escape_track == bump_col + 1) {
    // Special case: direct vertical escape
    if (is_via_grid) {
      return (escape_track == bump_col + 1) ? NetPathTypeInGrid::UL_TO_D
                                            : NetPathTypeInGrid::UR_TO_D;
    } else if (is_vertical_path) {
      return NetPathTypeInGrid::U_TO_D;
    }
  } else {
    // General case: horizontal then vertical
    if (escape_track < bump_col) {
      // Escape to the left
      if (is_via_grid) {
        return NetPathTypeInGrid::UR_TO_L; // Via at grid upper-right corner
      } else if (is_horizontal_path) {
        return (grid_coord.col == escape_track) ? NetPathTypeInGrid::R_TO_D
                                                : NetPathTypeInGrid::R_TO_L;
      } else if (is_vertical_path) {
        return NetPathTypeInGrid::U_TO_D; // Vertical path
      }
    } else {
      // Escape to the right
      if (is_via_grid) {
        return NetPathTypeInGrid::UL_TO_R; // Via at grid upper-left corner
      } else if (is_horizontal_path) {
        return (grid_coord.col == escape_track) ? NetPathTypeInGrid::L_TO_D
                                                : NetPathTypeInGrid::L_TO_R;
      } else if (is_vertical_path) {
        return NetPathTypeInGrid::U_TO_D; // Vertical path
      }
    }
  }

  return NetPathTypeInGrid::OTHERS;
}

bool SegmentGenerator::analyzeGridEdgeNetOrders() {
  const auto &solution = m_solver.getSolution();
  const auto &track_net_orders = solution.track_net_orders;
  std::map<int, std::map<GridEdgeCoord, bool>>
      processed_edges; // chiplet_idx -> edge_coord -> bool

  // Process each chiplet and layer
  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    auto &grid_system = (chiplet_idx == 1) ? grid_system_1 : grid_system_2;
    auto &edge_system = (chiplet_idx == 1) ? edge_system_1 : edge_system_2;

    for (int layer = 0; layer < grid_system.num_layers; ++layer) {
      // Extract net ordering for this chiplet and layer from ILP solution
      std::vector<int> layer_net_order;
      auto chiplet_it = track_net_orders.find(chiplet_idx);
      if (chiplet_it != track_net_orders.end()) {
        auto layer_it = chiplet_it->second.find(layer);
        if (layer_it != chiplet_it->second.end()) {
          // Merge nets from all tracks to get global ordering
          for (const auto &track_pair : layer_it->second) {
            const auto &nets_in_track = track_pair.second;
            layer_net_order.insert(layer_net_order.end(), nets_in_track.begin(),
                                   nets_in_track.end());
          }
        }
      }

      // Apply ordering to each grid's edges
      for (int row = 0; row < grid_system.num_grid_rows; ++row) {
        for (int col = 0; col < grid_system.num_grid_cols; ++col) {
          auto &grid = grid_system.getGrid(layer, row, col);

          // Collect nets passing through this grid and their path types
          std::map<int, NetPathTypeInGrid> grid_nets;
          const auto *nets_in_grid =
              getNetsInGrid(chiplet_idx, GridCoord(row, col), layer);
          if (nets_in_grid) {
            for (int net_id : *nets_in_grid) {
              grid_nets[net_id] = getNetPathTypeInGrid(net_id, chiplet_idx,
                                                       GridCoord(row, col));
            }
          }

          // Process each direction and assign nets to edges
          std::vector<Direction> directions = {Direction::UP, Direction::DOWN,
                                               Direction::LEFT,
                                               Direction::RIGHT};

          for (Direction direction : directions) {
            std::vector<std::pair<int, NetPathTypeInGrid>> edge_nets;

            // Collect nets that traverse this edge based on their path types
            for (const auto &net_pair : grid_nets) {
              int net_id = net_pair.first;
              NetPathTypeInGrid path_type = net_pair.second;

              const bool net_on_edge =
                  pathTouchesBoundaryEdge(path_type, direction);

              if (net_on_edge) {
                edge_nets.emplace_back(net_id, path_type);
              }
            }

            // Sort nets according to global layer ordering
            std::sort(edge_nets.begin(), edge_nets.end(),
                      [&layer_net_order](const auto &a, const auto &b) {
                        auto pos_a = std::find(layer_net_order.begin(),
                                               layer_net_order.end(), a.first);
                        auto pos_b = std::find(layer_net_order.begin(),
                                               layer_net_order.end(), b.first);
                        return pos_a < pos_b;
                      });

            // Apply direction-specific ordering rules
            if (direction == Direction::LEFT) {
              // LEFT edge: reverse order (bottom-to-top is positive, but actual
              // order is top-to-bottom)
              std::reverse(edge_nets.begin(), edge_nets.end());
            }
            // UP, DOWN, RIGHT edges: maintain global order

            // Set edge net information
            auto &edge_info = grid.getEdgeNets(direction);
            GridEdge *edge = nullptr;
            switch (direction) {
            case Direction::UP:
              edge = edge_system.getEdge(
                  GridEdgeCoord(row + 1, col, GridEdgeType::HORIZONTAL, layer));
              break;
            case Direction::DOWN:
              edge = edge_system.getEdge(
                  GridEdgeCoord(row, col, GridEdgeType::HORIZONTAL, layer));
              break;
            case Direction::LEFT:
              edge = edge_system.getEdge(
                  GridEdgeCoord(row, col, GridEdgeType::VERTICAL, layer));
              break;
            case Direction::RIGHT:
              edge = edge_system.getEdge(
                  GridEdgeCoord(row, col + 1, GridEdgeType::VERTICAL, layer));
              break;
            default:
              break;
            }
            for (const auto &net_pair : edge_nets) {
              edge_info.addNet(net_pair.first, net_pair.second);
              if (!processed_edges[chiplet_idx].count(edge->coord)) {
                edge->net_ids.push_back(net_pair.first);
              }
            }
            processed_edges[chiplet_idx][edge->coord] = true;
          }
        }
      }
    }
  }

  std::cout << "[SegmentGenerator] Grid edge net order analysis completed."
            << std::endl;
  return true;
}

// ========== PHASE 3: SEGMENT GENERATION ==========

bool SegmentGenerator::generateSegmentsForAllGrids() {
  std::cout << "\n--- Phase 3: Generating Segments for All Grids via MILP ---"
            << std::endl;

  // [MODIFIED] This function now orchestrates the coordinate generation MILP.

  // 1. Run the global analysis to get coupling info required by the solver.
  if (!runGlobalAnalysis()) {
    std::cerr << "[ERROR] Global analysis failed, cannot proceed to coordinate "
                 "solving."
              << std::endl;
    return false;
  }

  // 2. Instantiate and run the coordinate solver.
  CoordinateSolverParams params;
  params.stage1_gap = m_options.coord_stage1_gap;
  params.stage2_gap = m_options.coord_stage2_gap;
  params.crosstalk_weight =
      m_options.coord_uniform_spacing ? 0.0 : m_options.coord_crosstalk_weight;
  params.jog_weight = m_options.coord_jog_weight;
  params.worst_xt_weight =
      m_options.coord_uniform_spacing ? 0.0 : m_options.coord_worst_xt_weight;
  params.crosstalk_spacing_exponent = m_options.coord_spacing_exponent;
  params.pwl_breakpoints = m_options.coord_pwl_points;
  params.pwl_log_spacing = (m_options.coord_pwl_placement == "geometric");
  CoordinateSolver solver(m_db, *this, m_options, params);
  if (!solver.solve()) {
    std::cerr << "[ERROR] Coordinate MILP solver failed to find a solution."
              << std::endl;
    return false;
  }

  // 3. The solver, upon success, has already populated the results
  //    (x(n,e) coordinates) back into this SegmentGenerator's GridEdge objects.
  //    Build initial grid-level segments and run repulsion-based optimization.
  if (!buildAndOptimizeGridSegments(solver)) {
    std::cerr << "[ERROR] Failed to build and optimize grid-level segments."
              << std::endl;
    return false;
  }

  std::cout << "[SegmentGenerator] MILP coordinate generation complete."
            << std::endl;

  return true;
}

bool SegmentGenerator::generateSegmentsForGrid(int chiplet_idx,
                                               const GridCoord &grid_coord,
                                               int layer) {
  // Find nets passing through this grid at this layer
  const auto *nets_in_grid = getNetsInGrid(chiplet_idx, grid_coord, layer);
  if (!nets_in_grid || nets_in_grid->empty()) {
    return false; // No nets in this grid
  }

  // Legacy stub kept for interface compatibility. The live grid-level routing
  // path is `buildAndOptimizeGridSegments()`, which already performs the
  // coupled batch realization for all requests in a grid.

  return true;
}

// ========== PHASE 4: HIERARCHICAL SEGMENT CONNECTION ==========

bool SegmentGenerator::generateChipletLevelSegments() {
  std::cout
      << "\n--- Phase 4: Connecting Grid Segments and Validating Continuity ---"
      << std::endl;

  bool all_valid = true;

  // Connect grid segments into chiplet-level segments for each chiplet and
  // layer
  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    for (int layer = 0; layer < m_options.used_routing_layers; ++layer) {
      if (!connectGridSegmentsIntoChipletLevel(chiplet_idx, layer)) {
        std::cerr << "[WARNING] Failed to connect grid segments for chiplet "
                  << chiplet_idx << ", layer " << layer << std::endl;
        all_valid = false;
      }
    }
  }

  if (all_valid) {
    std::cout << "[SegmentGenerator] All segments connected and validated "
                 "successfully."
              << std::endl;
  } else {
    std::cout << "[SegmentGenerator] Some segments have continuity issues."
              << std::endl;
  }

  return all_valid;
}

bool SegmentGenerator::connectGridSegmentsIntoChipletLevel(int chiplet_idx,
                                                           int layer) {
  std::cout << "[SegmentGenerator] Connecting grid segments to chiplet level "
               "for chiplet "
            << chiplet_idx << ", layer " << layer << std::endl;

  const auto &solution = m_solver.getSolution();
  bool all_connected = true;

  // Process each routed net on this layer
  for (const auto &assignment : solution.assignments) {
    if (assignment.layer == layer) {
      int net_id = assignment.net_id;

      // Connect this net's segments across all grids into chiplet-level segment
      if (!connectNetSegmentsIntoChipletLevel(net_id, chiplet_idx, layer)) {
        std::cerr << "[WARNING] Failed to connect segments for net " << net_id
                  << " on chiplet " << chiplet_idx << ", layer " << layer
                  << std::endl;
        all_connected = false;
      }
    }
  }

  return all_connected;
}

bool SegmentGenerator::connectNetSegmentsIntoChipletLevel(int net_id,
                                                          int chiplet_idx,
                                                          int layer) {
  // Get this net's grid path on specified chiplet and layer
  const auto *grid_path_ptr = getNetGridPath(net_id, chiplet_idx, layer);
  if (!grid_path_ptr || grid_path_ptr->empty()) {
    return true; // No or empty path, consider successful
  }
  const auto &grid_path = *grid_path_ptr;

  // Build chiplet-level segment waypoints (absolute coordinates)
  std::vector<Point2D> chiplet_waypoints;
  bool continuity_valid = true;

  for (size_t i = 0; i < grid_path.size(); ++i) {
    const GridCoord &current_grid = grid_path[i];

    // Efficiently find this net's segment in current grid
    SegmentInfo *grid_segment =
        findGridLevelSegment(net_id, chiplet_idx, current_grid, layer);

    if (!grid_segment) {
      std::cerr << "[WARNING] Net " << net_id << " segment not found in grid ("
                << current_grid.row << "," << current_grid.col << ") layer "
                << layer << std::endl;
      continue;
    }

    // Convert grid-internal segment waypoints (local coordinates) to global
    // coordinates
    for (const Point2D &local_point : grid_segment->waypoints) {
      Point2D global_point =
          gridLocalToGlobal(chiplet_idx, current_grid, local_point);
      ModuleContext &module_context = m_db.module_dims.module(chiplet_idx);
      Point2D absolute_point =
          m_db.transformToAbsolute(global_point, chiplet_idx);
      chiplet_waypoints.push_back(absolute_point);
    }

    // Check continuity with next grid (if not the last grid)
    if (i < grid_path.size() - 1) {
      const GridCoord &next_grid = grid_path[i + 1];

      auto connection_points = calculateGridConnectionPoints(
          net_id, chiplet_idx, current_grid, next_grid, layer);
      Point2D current_exit = connection_points.first; // global coordinates
      Point2D next_entry = connection_points.second;  // global coordinates

      // Check continuity: exit and entry points should be at same physical
      // location
      int tolerance = 10; // tolerance
      if (std::abs(current_exit.x - next_entry.x) > tolerance ||
          std::abs(current_exit.y - next_entry.y) > tolerance) {
        std::cerr << "[WARNING] Continuity violation for net " << net_id
                  << " between grid (" << current_grid.row << ","
                  << current_grid.col << ") and (" << next_grid.row << ","
                  << next_grid.col << ")" << " on chiplet " << chiplet_idx
                  << ", layer " << layer << std::endl;
        std::cerr << "  Exit point: (" << current_exit.x << ","
                  << current_exit.y << "), Entry point: (" << next_entry.x
                  << "," << next_entry.y << ")" << std::endl;
        continuity_valid = false;
      }
    }
  }

  // Stitching is limited to topology-preserving cleanup. Geometry-changing
  // rewrites are intentionally excluded after grid-level certification.
  std::vector<Point2D> deduped_waypoints;
  deduped_waypoints.reserve(chiplet_waypoints.size());
  for (const auto &pt : chiplet_waypoints) {
    pushUniqueWaypoint(deduped_waypoints, pt);
  }

  std::vector<Point2D> simplified_waypoints =
      simplifySegmentPath(deduped_waypoints);

  if (m_options.debug_mode) {
    auto logStage = [&](const char *stage,
                        const std::vector<Point2D> &waypoints) {
      m_debug_log << "[CHIPLET_STITCH] C" << chiplet_idx << " L" << layer
                  << " net=" << net_id << " stage=" << stage
                  << " waypoints=" << formatWaypoints(waypoints) << std::endl;
    };
    logStage("raw_concat", chiplet_waypoints);
    if (!(deduped_waypoints == chiplet_waypoints)) {
      logStage("dedup", deduped_waypoints);
    }
    if (!(simplified_waypoints == deduped_waypoints)) {
      logStage("simplify", simplified_waypoints);
    }
    logStage("final", simplified_waypoints);
  }

  // Create chiplet-level segment (global coordinates)
  SegmentInfo chiplet_segment;
  chiplet_segment.net_id = net_id;
  chiplet_segment.layer = layer;
  chiplet_segment.segment_type = (chiplet_idx == 1)
                                     ? SegmentType::CHIPLET1_LEVEL
                                     : SegmentType::CHIPLET2_LEVEL;
  chiplet_segment.chiplet_idx = chiplet_idx;
  chiplet_segment.grid_pos = grid_path[0]; // Use first grid as representative
  chiplet_segment.waypoints = simplified_waypoints; // global coordinates
  chiplet_segment.wire_width = 1.0;                 // default width

  // Set start and end endpoints
  if (!simplified_waypoints.empty()) {
    chiplet_segment.start_point.type = SegmentEndType::VIA;
    chiplet_segment.start_point.position = simplified_waypoints.front();

    chiplet_segment.end_point.type = SegmentEndType::TRACK_ESCAPE;
    chiplet_segment.end_point.position = simplified_waypoints.back();
  }

  // Add to solution and maintain indexing
  addSegmentWithIndex(chiplet_segment);

  return continuity_valid;
}

bool SegmentGenerator::generateAreaLevelSegments() {
  std::cout << "[SegmentGenerator] Generating area level segments" << std::endl;
  const double min_pitch = static_cast<double>(m_db.tech_params.min_pitch);
  const double min_axis_len = 0.5 * min_pitch;
  const double diag_clearance = std::sqrt(2.0) * min_pitch;
  const int min_straight_len = std::max(1, m_db.tech_params.min_pitch / 4);

  struct AreaRouteCandidate {
    int net_id = -1;
    int layer = -1;
    Point2D start;
    Point2D end;
    int sx = 0;
    int sy = 0;
    int adx = 0;
    int ady = 0;
    // axis_id == 1: dominant-X, use horizontal -> diag -> horizontal.
    // axis_id == 0: dominant-Y, use vertical   -> diag -> vertical.
    int axis_id = 1;
    // primary_sign: sign of dominant axis direction (sx for axis_id=1,
    // sy for axis_id=0). Used by monotone DP assignment.
    int primary_sign = 1;
    // diag_sign: sign of the 45-degree segment in transformed dominant-axis
    // coordinates. It decides whether increasing bend spread helps or hurts
    // spacing for adjacent nets.
    int diag_sign = 1;
    double start_orth = 0.0;
    double end_orth = 0.0;
    double t_lo = 0.0;
    double t_hi = 0.0;
    double t_pref = 0.0;
    // Feasible interval for the first bend coordinate on dominant axis.
    double lo_coord = 0.0;
    double hi_coord = 0.0;
    double pref_coord = 0.0;
    double target_coord = 0.0;
    double bend_coord = 0.0;
    std::vector<Point2D> chiplet1_waypoints;
    std::vector<Point2D> chiplet2_waypoints;
    std::vector<Point2D> waypoints;
    std::vector<Point2D> complete_waypoints;
  };

  bool all_generated = true;
  const auto &solution = m_solver.getSolution();

  for (int layer = 0; layer < m_options.used_routing_layers; ++layer) {
    std::vector<AreaRouteCandidate> cands;

    for (const auto &assignment : solution.assignments) {
      if (assignment.layer != layer) {
        continue;
      }

      int net_id = assignment.net_id;
      SegmentInfo *chiplet1_segment = findChipletLevelSegment(net_id, 1, layer);
      SegmentInfo *chiplet2_segment = findChipletLevelSegment(net_id, 2, layer);
      if (!chiplet1_segment || chiplet1_segment->waypoints.empty() ||
          !chiplet2_segment || chiplet2_segment->waypoints.empty()) {
        std::cerr << "[WARNING] Failed to collect area endpoints for net "
                  << net_id << " on layer " << layer << std::endl;
        all_generated = false;
        continue;
      }

      AreaRouteCandidate c;
      c.net_id = net_id;
      c.layer = layer;
      c.start = chiplet1_segment->waypoints.back();
      c.end = chiplet2_segment->waypoints.back();
      c.chiplet1_waypoints = chiplet1_segment->waypoints;
      c.chiplet2_waypoints = chiplet2_segment->waypoints;

      int dx = c.end.x - c.start.x;
      int dy = c.end.y - c.start.y;
      c.sx = (dx > 0) ? 1 : ((dx < 0) ? -1 : 0);
      c.sy = (dy > 0) ? 1 : ((dy < 0) ? -1 : 0);
      c.adx = std::abs(dx);
      c.ady = std::abs(dy);
      c.axis_id = (c.adx >= c.ady) ? 1 : 0;

      if (c.axis_id == 1) {
        // x-bend range for horizontal -> diag -> horizontal:
        // bend_x in [x1, x2 - sx*|dy|] (order normalized by min/max).
        const int diag = c.ady;
        const int bound_a = c.start.x;
        const int bound_b = c.end.x - c.sx * diag;
        c.lo_coord = static_cast<double>(std::min(bound_a, bound_b));
        c.hi_coord = static_cast<double>(std::max(bound_a, bound_b));
        c.pref_coord = 0.5 * (static_cast<double>(bound_a) +
                              static_cast<double>(bound_b));
        c.primary_sign = (c.sx >= 0) ? 1 : -1;
        c.diag_sign = (c.sy >= 0) ? 1 : -1;
        c.start_orth = static_cast<double>(c.start.y);
        c.end_orth = static_cast<double>(c.end.y);
      } else {
        // y-bend range for vertical -> diag -> vertical:
        // bend_y in [y1, y2 - sy*|dx|] (order normalized by min/max).
        const int diag = c.adx;
        const int bound_a = c.start.y;
        const int bound_b = c.end.y - c.sy * diag;
        c.lo_coord = static_cast<double>(std::min(bound_a, bound_b));
        c.hi_coord = static_cast<double>(std::max(bound_a, bound_b));
        c.pref_coord = 0.5 * (static_cast<double>(bound_a) +
                              static_cast<double>(bound_b));
        c.primary_sign = (c.sy >= 0) ? 1 : -1;
        c.diag_sign = (c.sx >= 0) ? 1 : -1;
        c.start_orth = static_cast<double>(c.start.x);
        c.end_orth = static_cast<double>(c.end.x);
      }
      if (c.hi_coord - c.lo_coord >= 2.0 * min_axis_len) {
        c.lo_coord += min_axis_len;
        c.hi_coord -= min_axis_len;
      }
      c.t_lo = static_cast<double>(c.primary_sign) * c.lo_coord;
      c.t_hi = static_cast<double>(c.primary_sign) * c.hi_coord;
      if (c.t_lo > c.t_hi) {
        std::swap(c.t_lo, c.t_hi);
      }
      c.t_pref =
          std::min(c.t_hi, std::max(c.t_lo,
                                    static_cast<double>(c.primary_sign) *
                                        c.pref_coord));
      c.target_coord = c.pref_coord;
      c.bend_coord = std::min(c.hi_coord, std::max(c.lo_coord, c.pref_coord));
      cands.push_back(c);
    }

    if (cands.empty()) {
      continue;
    }

    auto clampToRange = [](double v, double lo, double hi) {
      return std::min(hi, std::max(lo, v));
    };

    auto buildCompleteRouteWaypoints =
        [&](const AreaRouteCandidate &c,
            const std::vector<Point2D> &area_waypoints) -> std::vector<Point2D> {
      std::vector<Point2D> complete_waypoints;
      complete_waypoints.insert(complete_waypoints.end(),
                                c.chiplet1_waypoints.begin(),
                                c.chiplet1_waypoints.end());
      complete_waypoints.insert(complete_waypoints.end(), area_waypoints.begin(),
                                area_waypoints.end());
      for (auto it = c.chiplet2_waypoints.rbegin();
           it != c.chiplet2_waypoints.rend(); ++it) {
        complete_waypoints.push_back(*it);
      }
      return simplifySegmentPath(complete_waypoints);
    };

    auto minRouteDistance = [&](const std::vector<Point2D> &lhs,
                                const std::vector<Point2D> &rhs) {
      if (lhs.size() < 2 || rhs.size() < 2) {
        return std::numeric_limits<double>::infinity();
      }
      double md = std::numeric_limits<double>::infinity();
      for (size_t a = 1; a < lhs.size(); ++a) {
        for (size_t b = 1; b < rhs.size(); ++b) {
          md = std::min(md, segmentSegmentDistance(lhs[a - 1], lhs[a], rhs[b - 1],
                                                   rhs[b]));
        }
      }
      return md;
    };

    struct LocalRouteScore {
      int violations = 0;
      double violation_penalty = 0.0;
      double min_distance = std::numeric_limits<double>::infinity();
      double pref_delta = 0.0;
      double bend_coord = 0.0;
      std::vector<Point2D> area_waypoints;
      std::vector<Point2D> complete_waypoints;
    };

    auto buildRouteOption = [&](size_t idx,
                                double bend_coord) -> LocalRouteScore {
      const auto &c = cands[idx];
      LocalRouteScore score;
      score.bend_coord = clampToRange(bend_coord, c.lo_coord, c.hi_coord);
      score.pref_delta = std::abs(score.bend_coord - c.target_coord);
      score.area_waypoints = buildAreaAxisDiagAxisPath(
          c.start, c.end, c.axis_id, score.bend_coord, min_axis_len);
      score.area_waypoints = simplifySegmentPath(score.area_waypoints);
      score.complete_waypoints =
          buildCompleteRouteWaypoints(c, score.area_waypoints);
      return score;
    };

    auto isScoreBetter = [](const LocalRouteScore &lhs,
                            const LocalRouteScore &rhs) {
      if (lhs.violations != rhs.violations) {
        return lhs.violations < rhs.violations;
      }
      if (lhs.violation_penalty + 1e-6 < rhs.violation_penalty) {
        return true;
      }
      if (rhs.violation_penalty + 1e-6 < lhs.violation_penalty) {
        return false;
      }
      if (lhs.min_distance > rhs.min_distance + 1e-6) {
        return true;
      }
      if (rhs.min_distance > lhs.min_distance + 1e-6) {
        return false;
      }
      return lhs.pref_delta + 1e-6 < rhs.pref_delta;
    };

    auto evaluateBendCoord = [&](size_t idx,
                                 double bend_coord) -> LocalRouteScore {
      LocalRouteScore score = buildRouteOption(idx, bend_coord);
      SegmentInfo probe;
      probe.net_id = cands[idx].net_id;
      probe.layer = cands[idx].layer;
      probe.segment_type = SegmentType::COMPLETE_LEVEL;
      probe.waypoints = score.complete_waypoints;

      const auto turn_violations = collectTurnStyleViolations(probe);
      score.violations += static_cast<int>(turn_violations.size());
      score.violation_penalty +=
          static_cast<double>(turn_violations.size()) * min_pitch;

      const auto short_violations =
          collectShortAxisStubViolations(probe, min_straight_len);
      score.violations += static_cast<int>(short_violations.size());
      for (const auto &v : short_violations) {
        score.violation_penalty += static_cast<double>(v.required - v.length);
      }

      auto via_it = layer_vias.find(cands[idx].layer);
      if (via_it != layer_vias.end() && score.complete_waypoints.size() >= 2) {
        for (int via_id : via_it->second) {
          if (via_id < 0 || via_id >= (int)m_segment_solution.vias.size()) {
            continue;
          }
          const auto &via = m_segment_solution.vias[via_id];
          if (via.net_id == cands[idx].net_id) {
            continue;
          }
          const double via_req = static_cast<double>(
              m_db.module_dims.module(via.chiplet_idx).physical_params.via_radius +
              m_db.tech_params.via_segment_gap);
          for (size_t a = 1; a < score.complete_waypoints.size(); ++a) {
            const double md = pointSegmentDistance(via.pos,
                                                   score.complete_waypoints[a - 1],
                                                   score.complete_waypoints[a]);
            score.min_distance = std::min(score.min_distance, md);
            if (md + 1e-6 < via_req) {
              ++score.violations;
              score.violation_penalty += (via_req - md);
            }
          }
        }
      }

      for (size_t other = 0; other < cands.size(); ++other) {
        if (other == idx) {
          continue;
        }
        const double md = minRouteDistance(score.complete_waypoints,
                                           cands[other].complete_waypoints);
        score.min_distance = std::min(score.min_distance, md);
        if (md + 1e-6 < min_pitch) {
          ++score.violations;
          score.violation_penalty += (min_pitch - md);
        }
      }

      if (!std::isfinite(score.min_distance)) {
        score.min_distance = min_pitch;
      }
      return score;
    };

    auto seedWeightedTargets = [&](int axis_id, int primary_sign,
                                   int diag_sign) {
      std::vector<size_t> ids;
      ids.reserve(cands.size());
      for (size_t i = 0; i < cands.size(); ++i) {
        if (cands[i].axis_id == axis_id &&
            cands[i].primary_sign == primary_sign &&
            cands[i].diag_sign == diag_sign) {
          ids.push_back(i);
        }
      }
      if (ids.empty()) {
        return;
      }

      auto orderValue = [&](const AreaRouteCandidate &c)
          -> std::tuple<double, double, double, int> {
        return {c.start_orth, c.end_orth, c.t_pref, -c.net_id};
      };

      std::sort(ids.begin(), ids.end(), [&](size_t a, size_t b) {
        return orderValue(cands[a]) > orderValue(cands[b]);
      });

      std::vector<double> pair_weight(ids.size(), 1.0);
      double weight_sum = 0.0;
      for (size_t k = 1; k < ids.size(); ++k) {
        const auto &prev = cands[ids[k - 1]];
        const auto &cur = cands[ids[k]];
        const double src_gap = std::abs(prev.start_orth - cur.start_orth);
        const double dst_gap = std::abs(prev.end_orth - cur.end_orth);
        const double gap_sum = std::max(1.0, src_gap + dst_gap);
        pair_weight[k] = 1.0 / gap_sum;
        weight_sum += pair_weight[k];
      }

      if (ids.size() == 1 || weight_sum <= 1e-9) {
        auto &cand = cands[ids.front()];
        cand.target_coord = cand.pref_coord;
        return;
      }

      double span_lo = std::numeric_limits<double>::infinity();
      double span_hi = -std::numeric_limits<double>::infinity();
      for (size_t idx : ids) {
        span_lo = std::min(span_lo, cands[idx].t_lo);
        span_hi = std::max(span_hi, cands[idx].t_hi);
      }
      if (!std::isfinite(span_lo) || !std::isfinite(span_hi) ||
          span_hi <= span_lo + 1e-9) {
        for (size_t idx : ids) {
          cands[idx].target_coord = cands[idx].pref_coord;
        }
        return;
      }

      std::vector<double> target_t(ids.size(), span_lo);
      double acc = 0.0;
      for (size_t k = 0; k < ids.size(); ++k) {
        double frac = 0.0;
        if (k > 0) {
          acc += pair_weight[k];
          frac = acc / weight_sum;
        }
        target_t[k] = span_lo + (span_hi - span_lo) * frac;
      }

      for (size_t k = 0; k < ids.size(); ++k) {
        const auto &cand = cands[ids[k]];
        target_t[k] = clampToRange(target_t[k], cand.t_lo, cand.t_hi);
      }

      for (int iter = 0; iter < 8; ++iter) {
        bool changed = false;
        for (size_t k = 1; k < ids.size(); ++k) {
          if (target_t[k] + 1e-9 < target_t[k - 1]) {
            target_t[k] = clampToRange(target_t[k - 1], cands[ids[k]].t_lo,
                                       cands[ids[k]].t_hi);
            changed = true;
          }
        }
        for (size_t k = ids.size() - 1; k > 0; --k) {
          if (target_t[k - 1] - 1e-9 > target_t[k]) {
            target_t[k - 1] =
                clampToRange(target_t[k], cands[ids[k - 1]].t_lo,
                             cands[ids[k - 1]].t_hi);
            changed = true;
          }
        }
        if (!changed) {
          break;
        }
      }

      for (size_t k = 0; k < ids.size(); ++k) {
        cands[ids[k]].target_coord =
            static_cast<double>(primary_sign) * target_t[k];
      }
    };

    auto assignBendCoords = [&](int axis_id, int primary_sign, int diag_sign) {
      std::vector<size_t> ids;
      ids.reserve(cands.size());
      for (size_t i = 0; i < cands.size(); ++i) {
        if (cands[i].axis_id == axis_id &&
            cands[i].primary_sign == primary_sign &&
            cands[i].diag_sign == diag_sign) {
          ids.push_back(i);
        }
      }
      if (ids.empty()) {
        return;
      }
      if (ids.size() == 1) {
        size_t idx = ids.front();
        cands[idx].bend_coord = clampToRange(
            cands[idx].pref_coord, cands[idx].lo_coord, cands[idx].hi_coord);
        return;
      }

      auto orderValue = [&](const AreaRouteCandidate &c)
          -> std::tuple<double, double, double, int> {
        // Only adjacent nets in transformed orthogonal order can become the
        // worst-case coupled pair, so keep a deterministic source/destination
        // order within each same-slope monotone chain.
        return {c.start_orth, c.end_orth, c.t_pref, -c.net_id};
      };

      std::sort(ids.begin(), ids.end(), [&](size_t a, size_t b) {
        return orderValue(cands[a]) > orderValue(cands[b]);
      });

      const size_t n = ids.size();
      std::vector<double> pair_orth_gap(n, 0.0);
      std::vector<double> t_lo(n), t_hi(n), t_pref(n);
      for (size_t k = 0; k < n; ++k) {
        const auto &c = cands[ids[k]];
        t_lo[k] = c.t_lo;
        t_hi[k] = c.t_hi;
        t_pref[k] = clampToRange(static_cast<double>(primary_sign) *
                                     c.target_coord,
                                 t_lo[k], t_hi[k]);
      }

      double hi_target = std::numeric_limits<double>::infinity();
      for (size_t k = 1; k < n; ++k) {
        const auto &prev = cands[ids[k - 1]];
        const auto &cur = cands[ids[k]];
        const double src_gap = prev.start_orth - cur.start_orth;
        const double dst_gap = prev.end_orth - cur.end_orth;
        pair_orth_gap[k] = std::min(src_gap, dst_gap);
        if ((src_gap < -1e-6 || dst_gap < -1e-6) && m_options.debug_mode) {
          m_debug_log << "[AREA] Non-monotone same-slope pair on layer " << layer
                      << " axis=" << axis_id << " dir=" << primary_sign
                      << " diag=" << diag_sign << " nets " << prev.net_id
                      << " -> " << cur.net_id << " src_gap=" << src_gap
                      << " dst_gap=" << dst_gap << std::endl;
        }

        double pair_hi = 0.0;
        if (diag_sign > 0) {
          const double gap_min = t_lo[k - 1] - t_hi[k];
          pair_hi = pair_orth_gap[k] - gap_min;
        } else {
          const double gap_max = t_hi[k - 1] - t_lo[k];
          pair_hi = pair_orth_gap[k] + gap_max;
        }
        hi_target = std::min(hi_target, pair_hi);
      }
      if (!std::isfinite(hi_target)) {
        hi_target = diag_clearance;
      }
      hi_target = std::max(0.0, hi_target);

      auto propagateTarget =
          [&](double target_num, std::vector<double> *out_lo,
              std::vector<double> *out_hi) -> bool {
        std::vector<double> lo = t_lo;
        std::vector<double> hi = t_hi;

        for (size_t iter = 0; iter < 2 * n + 4; ++iter) {
          bool changed = false;
          for (size_t k = 1; k < n; ++k) {
            if (diag_sign > 0) {
              const double max_gap = pair_orth_gap[k] - target_num;
              const double new_lo = lo[k - 1] - max_gap;
              if (new_lo > lo[k] + 1e-9) {
                lo[k] = new_lo;
                changed = true;
              }
            } else {
              const double min_gap = target_num - pair_orth_gap[k];
              const double new_hi = hi[k - 1] - min_gap;
              if (new_hi < hi[k] - 1e-9) {
                hi[k] = new_hi;
                changed = true;
              }
            }
            if (lo[k] > hi[k] + 1e-6) {
              return false;
            }
          }
          for (size_t k = n - 1; k > 0; --k) {
            if (diag_sign > 0) {
              const double max_gap = pair_orth_gap[k] - target_num;
              const double new_hi = hi[k] + max_gap;
              if (new_hi < hi[k - 1] - 1e-9) {
                hi[k - 1] = new_hi;
                changed = true;
              }
            } else {
              const double min_gap = target_num - pair_orth_gap[k];
              const double new_lo = lo[k] + min_gap;
              if (new_lo > lo[k - 1] + 1e-9) {
                lo[k - 1] = new_lo;
                changed = true;
              }
            }
            if (lo[k - 1] > hi[k - 1] + 1e-6) {
              return false;
            }
          }
          if (!changed) {
            break;
          }
        }

        if (out_lo) {
          *out_lo = std::move(lo);
        }
        if (out_hi) {
          *out_hi = std::move(hi);
        }
        return true;
      };

      double lo_target = 0.0;
      double best_target = 0.0;
      for (int iter = 0; iter < 60; ++iter) {
        const double mid = 0.5 * (lo_target + hi_target);
        if (propagateTarget(mid, nullptr, nullptr)) {
          best_target = mid;
          lo_target = mid;
        } else {
          hi_target = mid;
        }
      }

      std::vector<double> final_lo;
      std::vector<double> final_hi;
      bool propagated = propagateTarget(best_target, &final_lo, &final_hi);
      if (!propagated || final_lo.size() != n || final_hi.size() != n) {
        // Numeric or feasibility corner case: fall back to per-net feasible
        // bounds to avoid invalid vector access and keep routing alive.
        final_lo = t_lo;
        final_hi = t_hi;
        double fallback_target = lo_target;
        propagated = propagateTarget(fallback_target, &final_lo, &final_hi);
        if (!propagated || final_lo.size() != n || final_hi.size() != n) {
          fallback_target = 0.0;
          propagated = propagateTarget(fallback_target, &final_lo, &final_hi);
        }
        if (!propagated || final_lo.size() != n || final_hi.size() != n) {
          final_lo = t_lo;
          final_hi = t_hi;
        }
      }

      if (best_target + 1e-6 < diag_clearance && m_options.debug_mode) {
        m_debug_log << "[AREA] Layer " << layer << " axis=" << axis_id
                    << " dir=" << primary_sign << " diag=" << diag_sign
                    << " best spacing=" << best_target / std::sqrt(2.0)
                    << " below min_pitch=" << min_pitch << std::endl;
      }

      std::vector<double> t(n, 0.0);
      for (size_t k = 0; k < n; ++k) {
        t[k] = clampToRange(t_pref[k], final_lo[k], final_hi[k]);
      }

      for (size_t iter = 0; iter < 2 * n + 4; ++iter) {
        bool changed = false;
        for (size_t k = 1; k < n; ++k) {
          if (diag_sign > 0) {
            const double max_gap = pair_orth_gap[k] - best_target;
            const double min_cur = t[k - 1] - max_gap;
            if (t[k] + 1e-9 < min_cur) {
              const double clamped =
                  clampToRange(min_cur, final_lo[k], final_hi[k]);
              if (std::abs(clamped - t[k]) > 1e-9) {
                t[k] = clamped;
                changed = true;
              }
            }
          } else {
            const double min_gap = best_target - pair_orth_gap[k];
            const double max_cur = t[k - 1] - min_gap;
            if (t[k] - 1e-9 > max_cur) {
              const double clamped =
                  clampToRange(max_cur, final_lo[k], final_hi[k]);
              if (std::abs(clamped - t[k]) > 1e-9) {
                t[k] = clamped;
                changed = true;
              }
            }
          }
        }
        for (size_t k = n - 1; k > 0; --k) {
          if (diag_sign > 0) {
            const double max_gap = pair_orth_gap[k] - best_target;
            const double max_prev = t[k] + max_gap;
            if (t[k - 1] - 1e-9 > max_prev) {
              const double clamped =
                  clampToRange(max_prev, final_lo[k - 1], final_hi[k - 1]);
              if (std::abs(clamped - t[k - 1]) > 1e-9) {
                t[k - 1] = clamped;
                changed = true;
              }
            }
          } else {
            const double min_gap = best_target - pair_orth_gap[k];
            const double min_prev = t[k] + min_gap;
            if (t[k - 1] + 1e-9 < min_prev) {
              const double clamped =
                  clampToRange(min_prev, final_lo[k - 1], final_hi[k - 1]);
              if (std::abs(clamped - t[k - 1]) > 1e-9) {
                t[k - 1] = clamped;
                changed = true;
              }
            }
          }
        }
        if (!changed) {
          break;
        }
      }

      for (size_t k = 0; k < n; ++k) {
        cands[ids[k]].bend_coord =
            static_cast<double>(primary_sign) * t[k];
      }
    };

    seedWeightedTargets(1, 1, 1);
    seedWeightedTargets(1, 1, -1);
    seedWeightedTargets(1, -1, 1);
    seedWeightedTargets(1, -1, -1);
    seedWeightedTargets(0, 1, 1);
    seedWeightedTargets(0, 1, -1);
    seedWeightedTargets(0, -1, 1);
    seedWeightedTargets(0, -1, -1);
    assignBendCoords(1, 1, 1);
    assignBendCoords(1, 1, -1);
    assignBendCoords(1, -1, 1);
    assignBendCoords(1, -1, -1);
    assignBendCoords(0, 1, 1);
    assignBendCoords(0, 1, -1);
    assignBendCoords(0, -1, 1);
    assignBendCoords(0, -1, -1);

    for (auto &c : cands) {
      c.bend_coord = clampToRange(c.bend_coord, c.lo_coord, c.hi_coord);
      c.waypoints = buildAreaAxisDiagAxisPath(c.start, c.end, c.axis_id,
                                              c.bend_coord, min_axis_len);
      c.waypoints = simplifySegmentPath(c.waypoints);
      c.complete_waypoints = buildCompleteRouteWaypoints(c, c.waypoints);
    }

    // Local area refinement: the analytical bend assignment above enforces
    // monotone spacing constraints, then we still need a direct complete-route
    // geometry-aware sweep to avoid residual same-layer overlaps.
    for (int pass = 0; pass < 3; ++pass) {
      bool pass_changed = false;
      for (size_t idx = 0; idx < cands.size(); ++idx) {
        const auto &cand = cands[idx];
        const LocalRouteScore current_score =
            evaluateBendCoord(idx, cand.bend_coord);
        LocalRouteScore best_score = current_score;

        std::vector<double> probes;
        probes.reserve(32);
        auto pushProbe = [&](double probe) {
          probes.push_back(clampToRange(probe, cand.lo_coord, cand.hi_coord));
        };
        pushProbe(cand.bend_coord);
        pushProbe(cand.target_coord);
        pushProbe(cand.pref_coord);
        pushProbe(cand.lo_coord);
        pushProbe(cand.hi_coord);

        const double span = std::max(0.0, cand.hi_coord - cand.lo_coord);
        for (double frac : {0.25, 0.5, 0.75}) {
          pushProbe(cand.lo_coord + span * frac);
        }

        const double search_step = std::max(1.0, 0.5 * min_pitch);
        for (int k = 1; k <= 8; ++k) {
          const double delta = search_step * static_cast<double>(k);
          pushProbe(cand.bend_coord - delta);
          pushProbe(cand.bend_coord + delta);
        }

        std::set<int> seen_probe_keys;
        for (double probe : probes) {
          const int key = static_cast<int>(std::llround(probe));
          if (!seen_probe_keys.insert(key).second) {
            continue;
          }
          const LocalRouteScore probe_score = evaluateBendCoord(idx, probe);
          if (isScoreBetter(probe_score, best_score)) {
            best_score = probe_score;
          }
        }

        auto &target = cands[idx];
        if (isScoreBetter(best_score, current_score) &&
            std::abs(best_score.bend_coord - target.bend_coord) > 1e-6) {
          target.bend_coord = best_score.bend_coord;
          target.waypoints = best_score.area_waypoints;
          target.complete_waypoints = best_score.complete_waypoints;
          pass_changed = true;
        } else {
          target.waypoints = current_score.area_waypoints;
          target.complete_waypoints = current_score.complete_waypoints;
        }
      }
      if (!pass_changed) {
        break;
      }
    }

    for (const auto &c : cands) {
      if (c.waypoints.empty()) {
        std::cerr << "[WARNING] Empty area path for net " << c.net_id
                  << " on layer " << layer << std::endl;
        all_generated = false;
        continue;
      }

      SegmentInfo area_segment;
      area_segment.net_id = c.net_id;
      area_segment.layer = layer;
      area_segment.segment_type = SegmentType::AREA_LEVEL;
      area_segment.chiplet_idx = -1;
      area_segment.waypoints = c.waypoints;
      area_segment.wire_width = m_db.tech_params.wire_width;
      area_segment.start_point.type = SegmentEndType::TRACK_ESCAPE;
      area_segment.start_point.position = c.waypoints.front();
      area_segment.end_point.type = SegmentEndType::TRACK_ESCAPE;
      area_segment.end_point.position = c.waypoints.back();
      addSegmentWithIndex(area_segment);
    }
  }

  return all_generated;
}

bool SegmentGenerator::generateNetAreaLevelSegment(int net_id, int layer) {
  const double min_axis_len =
      0.5 * static_cast<double>(m_db.tech_params.min_pitch);
  // Get escape points from chiplet1 and chiplet2
  SegmentInfo *chiplet1_segment = findChipletLevelSegment(net_id, 1, layer);
  SegmentInfo *chiplet2_segment = findChipletLevelSegment(net_id, 2, layer);

  std::vector<Point2D> area_waypoints;
  if (!chiplet1_segment || chiplet1_segment->waypoints.empty() ||
      !chiplet2_segment || chiplet2_segment->waypoints.empty()) {
    return false;
  }

  Point2D p1 = chiplet1_segment->waypoints.back();
  Point2D p2 = chiplet2_segment->waypoints.back();
  int dx = p2.x - p1.x;
  int dy = p2.y - p1.y;
  int sx = (dx > 0) ? 1 : ((dx < 0) ? -1 : 0);
  int sy = (dy > 0) ? 1 : ((dy < 0) ? -1 : 0);
  int adx = std::abs(dx);
  int ady = std::abs(dy);
  int axis_id = (adx >= ady) ? 1 : 0;
  double bend_coord = 0.0;
  if (axis_id == 1) {
    int bound_a = p1.x;
    int bound_b = p2.x - sx * ady;
    bend_coord = 0.5 * (static_cast<double>(bound_a) +
                        static_cast<double>(bound_b));
  } else {
    int bound_a = p1.y;
    int bound_b = p2.y - sy * adx;
    bend_coord = 0.5 * (static_cast<double>(bound_a) +
                        static_cast<double>(bound_b));
  }

  area_waypoints =
      buildAreaAxisDiagAxisPath(p1, p2, axis_id, bend_coord, min_axis_len);
  area_waypoints = simplifySegmentPath(area_waypoints);

  // Create Area-level segment
  SegmentInfo area_segment;
  area_segment.net_id = net_id;
  area_segment.layer = layer;
  area_segment.segment_type = SegmentType::AREA_LEVEL;
  area_segment.chiplet_idx = -1; // Area doesn't belong to specific chiplet
  area_segment.waypoints = area_waypoints;
  area_segment.wire_width = m_db.tech_params.wire_width;

  // Set endpoints
  if (!area_waypoints.empty()) {
    area_segment.start_point.type = SegmentEndType::TRACK_ESCAPE;
    area_segment.start_point.position = area_waypoints.front();

    area_segment.end_point.type = SegmentEndType::TRACK_ESCAPE;
    area_segment.end_point.position = area_waypoints.back();
  }

  // Add to solution and maintain indexing
  addSegmentWithIndex(area_segment);

  return true;
}

bool SegmentGenerator::connectAllSegmentsIntoComplete() {
  std::cout << "[SegmentGenerator] Connecting all segments into complete"
            << std::endl;

  bool all_connected = true;
  for (int layer = 0; layer < m_options.used_routing_layers; ++layer) {
    const auto &solution = m_solver.getSolution();

    // Process each routed net on this layer
    for (const auto &assignment : solution.assignments) {
      if (assignment.layer == layer) {
        int net_id = assignment.net_id;

        if (!connectNetSegmentsIntoComplete(net_id, layer)) {
          std::cerr << "[WARNING] Failed to connect complete segments for net "
                    << net_id << " on layer " << layer << std::endl;
          all_connected = false;
        }
      }
    }
  }

  return all_connected;
}

bool SegmentGenerator::connectNetSegmentsIntoComplete(int net_id, int layer) {
  // Get chiplet1, area, chiplet2 segments
  SegmentInfo *chiplet1_segment = findChipletLevelSegment(net_id, 1, layer);
  SegmentInfo *area_segment = findAreaLevelSegment(net_id, layer);
  SegmentInfo *chiplet2_segment = findChipletLevelSegment(net_id, 2, layer);

  std::vector<Point2D> complete_waypoints;

  // Merge waypoints in order: chiplet1 + area + chiplet2
  if (chiplet1_segment) {
    complete_waypoints.insert(complete_waypoints.end(),
                              chiplet1_segment->waypoints.begin(),
                              chiplet1_segment->waypoints.end());
  }

  if (area_segment) {
    complete_waypoints.insert(complete_waypoints.end(),
                              area_segment->waypoints.begin(),
                              area_segment->waypoints.end());
  }

  // chiplet2 waypoints need to be reversed since chiplet2 waypoints are in
  // reverse direction
  if (chiplet2_segment) {
    std::reverse(chiplet2_segment->waypoints.begin(),
                 chiplet2_segment->waypoints.end());
    complete_waypoints.insert(complete_waypoints.end(),
                              chiplet2_segment->waypoints.begin(),
                              chiplet2_segment->waypoints.end());
    std::reverse(chiplet2_segment->waypoints.begin(),
                 chiplet2_segment->waypoints.end());
  }

  // Complete-route assembly preserves prior geometry and only removes
  // redundant collinear waypoints.
  std::vector<Point2D> simplified_waypoints =
      simplifySegmentPath(complete_waypoints);

  // Create complete segment
  SegmentInfo complete_segment;
  complete_segment.net_id = net_id;
  complete_segment.layer = layer;
  complete_segment.segment_type = SegmentType::COMPLETE_LEVEL;
  complete_segment.chiplet_idx = -1; // Complete segment spans chiplets
  complete_segment.waypoints = simplified_waypoints;
  complete_segment.wire_width = 1.0;

  // Set start and end endpoints
  if (!simplified_waypoints.empty()) {
    complete_segment.start_point.type = SegmentEndType::VIA;
    complete_segment.start_point.position = simplified_waypoints.front();

    complete_segment.end_point.type = SegmentEndType::VIA;
    complete_segment.end_point.position = simplified_waypoints.back();
  }

  // Add to solution and maintain indexing
  addSegmentWithIndex(complete_segment);

  return true;
}

// ========== SEGMENT MANAGEMENT UTILITIES ==========

int SegmentGenerator::addSegmentWithIndex(const SegmentInfo &segment) {
  int segment_id = m_segment_solution.segments.size();
  m_segment_solution.segments.push_back(segment);

  if (m_options.debug_mode && segment.segment_type != SegmentType::GRID_LEVEL) {
    const char *type_name = "UNKNOWN";
    switch (segment.segment_type) {
    case SegmentType::CHIPLET1_LEVEL:
      type_name = "CHIPLET1_LEVEL";
      break;
    case SegmentType::CHIPLET2_LEVEL:
      type_name = "CHIPLET2_LEVEL";
      break;
    case SegmentType::AREA_LEVEL:
      type_name = "AREA_LEVEL";
      break;
    case SegmentType::COMPLETE_LEVEL:
      type_name = "COMPLETE_LEVEL";
      break;
    default:
      break;
    }
    m_debug_log << "[SEGMENT] id=" << segment_id << " type=" << type_name
                << " net=" << segment.net_id << " layer=" << segment.layer
                << " chiplet=" << segment.chiplet_idx << " waypoints=";
    for (size_t i = 0; i < segment.waypoints.size(); ++i) {
      const auto &pt = segment.waypoints[i];
      if (i != 0) {
        m_debug_log << " -> ";
      }
      m_debug_log << "(" << pt.x << "," << pt.y << ")";
    }
    m_debug_log << std::endl;
  }

  // Maintain classification by type indexing
  segments_by_type[segment.segment_type].push_back(segment_id);

  // Maintain hierarchical fast lookup indexing
  switch (segment.segment_type) {
  case SegmentType::GRID_LEVEL:
    if (segment.chiplet_idx > 0) {
      grid_level_index[segment.chiplet_idx][segment.layer][segment.net_id]
                      [segment.grid_pos] = segment_id;
      auto &grid_system = getGridSystem(segment.chiplet_idx);
      if (grid_system.isValidGrid(segment.layer, segment.grid_pos.row,
                                  segment.grid_pos.col)) {
        grid_system.getGrid(segment.layer, segment.grid_pos.row,
                            segment.grid_pos.col)
            .segment_ids.push_back(segment_id);
      }
    }
    break;

  case SegmentType::CHIPLET1_LEVEL:
    chiplet_level_index[1][segment.net_id][segment.layer] = segment_id;
    break;

  case SegmentType::CHIPLET2_LEVEL:
    chiplet_level_index[2][segment.net_id][segment.layer] = segment_id;
    break;

  case SegmentType::AREA_LEVEL:
    area_level_index[segment.net_id][segment.layer] = segment_id;
    break;

  case SegmentType::COMPLETE_LEVEL:
    complete_level_index[segment.net_id][segment.layer] = segment_id;
    break;
  }

  // Maintain general indexing
  net_segments[segment.net_id].push_back(segment_id);
  layer_segments[segment.layer].push_back(segment_id);

  return segment_id;
}

// ========== HIERARCHICAL SEGMENT LOOKUP FUNCTIONS ==========

SegmentInfo *SegmentGenerator::findGridLevelSegment(int net_id, int chiplet_idx,
                                                    const GridCoord &grid_coord,
                                                    int layer) {
  auto chiplet_it = grid_level_index.find(chiplet_idx);
  if (chiplet_it == grid_level_index.end())
    return nullptr;

  auto layer_it = chiplet_it->second.find(layer);
  if (layer_it == chiplet_it->second.end())
    return nullptr;

  auto net_it = layer_it->second.find(net_id);
  if (net_it == layer_it->second.end())
    return nullptr;

  auto grid_it = net_it->second.find(grid_coord);
  if (grid_it == net_it->second.end())
    return nullptr;

  int segment_id = grid_it->second;
  if (segment_id >= 0 && segment_id < m_segment_solution.segments.size()) {
    return &m_segment_solution.segments[segment_id];
  }

  return nullptr;
}

SegmentInfo *SegmentGenerator::findChipletLevelSegment(int net_id,
                                                       int chiplet_idx,
                                                       int layer) {
  auto chiplet_it = chiplet_level_index.find(chiplet_idx);
  if (chiplet_it == chiplet_level_index.end())
    return nullptr;

  auto net_it = chiplet_it->second.find(net_id);
  if (net_it == chiplet_it->second.end())
    return nullptr;

  auto layer_it = net_it->second.find(layer);
  if (layer_it == net_it->second.end())
    return nullptr;

  int segment_id = layer_it->second;
  if (segment_id >= 0 && segment_id < m_segment_solution.segments.size()) {
    return &m_segment_solution.segments[segment_id];
  }

  return nullptr;
}

SegmentInfo *SegmentGenerator::findAreaLevelSegment(int net_id, int layer) {
  auto net_it = area_level_index.find(net_id);
  if (net_it == area_level_index.end())
    return nullptr;

  auto layer_it = net_it->second.find(layer);
  if (layer_it == net_it->second.end())
    return nullptr;

  int segment_id = layer_it->second;
  if (segment_id >= 0 && segment_id < m_segment_solution.segments.size()) {
    return &m_segment_solution.segments[segment_id];
  }

  return nullptr;
}

SegmentInfo *SegmentGenerator::findCompleteLevelSegment(int net_id, int layer) {
  auto net_it = complete_level_index.find(net_id);
  if (net_it == complete_level_index.end())
    return nullptr;

  auto layer_it = net_it->second.find(layer);
  if (layer_it == net_it->second.end())
    return nullptr;

  int segment_id = layer_it->second;
  if (segment_id >= 0 && segment_id < m_segment_solution.segments.size()) {
    return &m_segment_solution.segments[segment_id];
  }

  return nullptr;
}

// ========== COORDINATE TRANSFORMATION AND GEOMETRIC CALCULATIONS ==========

Point2D SegmentGenerator::gridLocalToGlobal(int chiplet_idx,
                                            const GridCoord &grid_coord,
                                            const Point2D &local_point) {
  // Get grid physical bounds
  Box grid_bounds = getGridSystem(chiplet_idx)
                        .getGrid(0, grid_coord.row, grid_coord.col)
                        .physical_bounds;

  // Local grid coordinate system (NEW):
  // - Origin at the upper-left corner of the grid.
  // - X increases to the right, Y increases downward.
  // Global (die_edge) coordinate system:
  // - Origin at the lower-left of die; X increases to the right, Y increases
  // upward.
  //
  // Therefore, the mapping is:
  //   global.x = llx + local.x
  //   global.y = ury - local.y
  Point2D global_point;
  global_point.x = grid_bounds.llx() + local_point.x;
  global_point.y = grid_bounds.ury() - local_point.y;

  return global_point;
}

Point2D SegmentGenerator::globalToGridLocal(int chiplet_idx,
                                            const GridCoord &grid_coord,
                                            const Point2D &global_point) {
  // Get grid physical bounds
  Box grid_bounds = getGridSystem(chiplet_idx)
                        .getGrid(0, grid_coord.row, grid_coord.col)
                        .physical_bounds;

  // Inverse of gridLocalToGlobal based on the new local convention
  // (local origin at upper-left, Y downwards).
  Point2D local_point;
  local_point.x = global_point.x - grid_bounds.llx();
  local_point.y = grid_bounds.ury() - global_point.y;

  return local_point;
}

Box SegmentGenerator::calculateGridPhysicalBounds(int chiplet_idx,
                                                  const GridCoord &grid_coord) {
  const ModuleContext &module_ctx = m_db.module_dims.module(chiplet_idx);
  PhysicalParams params = module_ctx.physical_params;

  // Use complete bump sets from database (already in relative die-edge coords)
  std::vector<int> bump_x_coords;
  std::vector<int> bump_y_coords;
  const auto &rel_coords = module_ctx.bump_positions_rel;
  bump_x_coords.reserve(rel_coords.size());
  bump_y_coords.reserve(rel_coords.size());
  for (const auto &p : rel_coords) {
    bump_x_coords.push_back(p.x);
    bump_y_coords.push_back(p.y);
  }
  std::sort(bump_x_coords.begin(), bump_x_coords.end());
  bump_x_coords.erase(std::unique(bump_x_coords.begin(), bump_x_coords.end()),
                      bump_x_coords.end());
  std::sort(bump_y_coords.begin(), bump_y_coords.end());
  bump_y_coords.erase(std::unique(bump_y_coords.begin(), bump_y_coords.end()),
                      bump_y_coords.end());

  // Calculate relative die edge bounds based on grid coordinates
  double rel_llx, rel_lly, rel_urx, rel_ury;

  // X direction bounds calculation
  if (grid_coord.col == 0) {
    // Leftmost grid: extend one pitch
    rel_llx = bump_x_coords.front() - params.h_bump_pitch;
    rel_urx = bump_x_coords.front();
  } else if (grid_coord.col == static_cast<int>(bump_x_coords.size())) {
    // Rightmost grid: extend one pitch
    rel_llx = bump_x_coords.back();
    rel_urx = bump_x_coords.back() + params.h_bump_pitch;
  } else {
    // Middle grids: between adjacent bump columns
    rel_llx = bump_x_coords[grid_coord.col - 1];
    rel_urx = bump_x_coords[grid_coord.col];
  }

  // Y direction bounds calculation
  if (grid_coord.row == 0) {
    // Bottom grid: extend one pitch
    rel_lly = bump_y_coords.front() - params.v_bump_pitch;
    rel_ury = bump_y_coords.front();
  } else if (grid_coord.row == static_cast<int>(bump_y_coords.size())) {
    // Top grid: extend one pitch
    rel_lly = bump_y_coords.back();
    rel_ury = bump_y_coords.back() + params.v_bump_pitch;
  } else {
    // Middle grids: between adjacent bump rows
    rel_lly = bump_y_coords[grid_coord.row - 1];
    rel_ury = bump_y_coords[grid_coord.row];
  }

  // Relative coordinates are normalized coordinates, no need to convert to
  // absolute physical coordinates yet
  return Box(std::min(rel_llx, rel_urx), std::min(rel_lly, rel_ury),
             std::max(rel_llx, rel_urx), std::max(rel_lly, rel_ury));
}

bool SegmentGenerator::isTrackBoundaryGrid(int chiplet_idx,
                                           const GridCoord &grid_coord,
                                           int &track_id) {
  // Track boundary grids are usually row=0 grids (closest to die edge grids)
  if (grid_coord.row == 0) {
    track_id = grid_coord.col;
    return true;
  }
  return false;
}

std::pair<Point2D, Point2D> SegmentGenerator::calculateGridConnectionPoints(
    int net_id, int chiplet_idx, const GridCoord &from_grid,
    const GridCoord &to_grid, int layer) {

  // Efficiently get from_grid and to_grid segments for this net
  SegmentInfo *from_segment =
      findGridLevelSegment(net_id, chiplet_idx, from_grid, layer);
  SegmentInfo *to_segment =
      findGridLevelSegment(net_id, chiplet_idx, to_grid, layer);

  Point2D exit_point, entry_point;

  if (!from_segment || !to_segment) {
    std::cerr << "[ERROR] Missing segment for net " << net_id
              << " in calculateGridConnectionPoints" << std::endl;
    return std::make_pair(Point2D(0, 0), Point2D(0, 0));
  }

  if (from_segment->waypoints.empty() || to_segment->waypoints.empty()) {
    std::cerr << "[ERROR] Empty waypoints for net " << net_id
              << " in calculateGridConnectionPoints" << std::endl;
    return std::make_pair(Point2D(0, 0), Point2D(0, 0));
  }

  // Verify grid adjacency
  int row_diff = to_grid.row - from_grid.row;
  int col_diff = to_grid.col - from_grid.col;

  if (std::abs(row_diff) + std::abs(col_diff) != 1) {
    std::cerr << "[ERROR] Grids are not adjacent: (" << from_grid.row << ","
              << from_grid.col << ") to (" << to_grid.row << "," << to_grid.col
              << ")" << std::endl;
    return std::make_pair(Point2D(0, 0), Point2D(0, 0));
  }

  // Simplified logic: for adjacent grids, connection point is from_segment's
  // last point and to_segment's first point
  Point2D from_local_exit = from_segment->waypoints.back(); // last point
  Point2D to_local_entry = to_segment->waypoints.front();   // first point

  // Convert to global coordinates for comparison
  exit_point = gridLocalToGlobal(chiplet_idx, from_grid, from_local_exit);
  entry_point = gridLocalToGlobal(chiplet_idx, to_grid, to_local_entry);

  return std::make_pair(exit_point, entry_point);
}

std::vector<Point2D>
SegmentGenerator::simplifySegmentPath(const std::vector<Point2D> &waypoints) {
  if (waypoints.empty()) {
    return {};
  }

  std::vector<Point2D> deduped;
  deduped.reserve(waypoints.size());
  for (const auto &pt : waypoints) {
    if (deduped.empty() || !(deduped.back() == pt)) {
      deduped.push_back(pt);
    }
  }
  if (deduped.size() <= 2) {
    return deduped;
  }

  std::vector<Point2D> simplified;
  simplified.reserve(deduped.size());
  simplified.push_back(deduped.front());

  for (size_t i = 1; i + 1 < deduped.size(); ++i) {
    const Point2D &prev = simplified.back();
    const Point2D &curr = deduped[i];
    const Point2D &next = deduped[i + 1];

    long long v1x = static_cast<long long>(curr.x) - prev.x;
    long long v1y = static_cast<long long>(curr.y) - prev.y;
    long long v2x = static_cast<long long>(next.x) - curr.x;
    long long v2y = static_cast<long long>(next.y) - curr.y;
    long long cross = v1x * v2y - v1y * v2x;
    if (cross != 0) {
      simplified.push_back(curr);
    }
  }

  simplified.push_back(deduped.back());
  return simplified;
}

// ========== GRID-LEVEL DETAILED ROUTING (NEW) ==========

// Helper: precise min distance between two segments in local grid coordinates
static double dot2D(double x1, double y1, double x2, double y2) {
  return x1 * x2 + y1 * y2;
}

static double pointSegmentDistance(const Point2D &p, const Point2D &a,
                                   const Point2D &b) {
  double vx = static_cast<double>(b.x) - a.x;
  double vy = static_cast<double>(b.y) - a.y;
  double wx = static_cast<double>(p.x) - a.x;
  double wy = static_cast<double>(p.y) - a.y;
  double len2 = vx * vx + vy * vy;
  if (len2 <= 1e-9) {
    return std::hypot(wx, wy);
  }
  double t = (wx * vx + wy * vy) / len2;
  t = std::max(0.0, std::min(1.0, t));
  double px = static_cast<double>(a.x) + t * vx;
  double py = static_cast<double>(a.y) + t * vy;
  return std::hypot(static_cast<double>(p.x) - px,
                    static_cast<double>(p.y) - py);
}

static double segmentSegmentDistance(const Point2D &p1, const Point2D &q1,
                                     const Point2D &p2, const Point2D &q2) {
  auto clamp01 = [](double t) { return t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t); };

  double ux = q1.x - p1.x, uy = q1.y - p1.y;
  double vx = q2.x - p2.x, vy = q2.y - p2.y;
  double wx = p1.x - p2.x, wy = p1.y - p2.y;

  double a = dot2D(ux, uy, ux, uy);
  double b = dot2D(ux, uy, vx, vy);
  double c = dot2D(vx, vy, vx, vy);
  double d = dot2D(ux, uy, wx, wy);
  double e = dot2D(vx, vy, wx, wy);
  double D = a * c - b * b;
  double sc, sN, sD = D;
  double tc, tN, tD = D;

  const double EPS = 1e-9;
  if (D < EPS) {
    sN = 0.0;
    sD = 1.0;
    tN = e;
    tD = c;
  } else {
    sN = (b * e - c * d);
    tN = (a * e - b * d);
    if (sN < 0) {
      sN = 0;
      tN = e;
      tD = c;
    } else if (sN > sD) {
      sN = sD;
      tN = e + b;
      tD = c;
    }
  }
  if (tN < 0) {
    tN = 0;
    if (-d < 0)
      sN = 0;
    else if (-d > a)
      sN = sD;
    else {
      sN = -d;
      sD = a;
    }
  } else if (tN > tD) {
    tN = tD;
    if (-d + b < 0)
      sN = 0;
    else if (-d + b > a)
      sN = sD;
    else {
      sN = (-d + b);
      sD = a;
    }
  }
  sc = (std::abs(sN) < EPS ? 0.0 : sN / sD);
  tc = (std::abs(tN) < EPS ? 0.0 : tN / tD);

  double dx = (wx + sc * ux) - tc * vx;
  double dy = (wy + sc * uy) - tc * vy;
  return std::sqrt(dx * dx + dy * dy);
}

enum class SegmentIntersectionKind {
  NONE = 0,
  TOUCH = 1,
  OVERLAP = 2,
  CROSS = 3,
};

static int orientSign(const Point2D &a, const Point2D &b, const Point2D &c) {
  const long long cross =
      static_cast<long long>(b.x - a.x) * static_cast<long long>(c.y - a.y) -
      static_cast<long long>(b.y - a.y) * static_cast<long long>(c.x - a.x);
  if (cross > 0) {
    return 1;
  }
  if (cross < 0) {
    return -1;
  }
  return 0;
}

static bool pointOnSegmentCollinear(const Point2D &a, const Point2D &b,
                                    const Point2D &p) {
  if (orientSign(a, b, p) != 0) {
    return false;
  }
  return std::min(a.x, b.x) <= p.x && p.x <= std::max(a.x, b.x) &&
         std::min(a.y, b.y) <= p.y && p.y <= std::max(a.y, b.y);
}

static SegmentIntersectionKind classifySegmentIntersection(const Point2D &a1,
                                                          const Point2D &a2,
                                                          const Point2D &b1,
                                                          const Point2D &b2) {
  const int o1 = orientSign(a1, a2, b1);
  const int o2 = orientSign(a1, a2, b2);
  const int o3 = orientSign(b1, b2, a1);
  const int o4 = orientSign(b1, b2, a2);

  if (o1 * o2 < 0 && o3 * o4 < 0) {
    return SegmentIntersectionKind::CROSS;
  }

  const bool touch =
      (o1 == 0 && pointOnSegmentCollinear(a1, a2, b1)) ||
      (o2 == 0 && pointOnSegmentCollinear(a1, a2, b2)) ||
      (o3 == 0 && pointOnSegmentCollinear(b1, b2, a1)) ||
      (o4 == 0 && pointOnSegmentCollinear(b1, b2, a2));
  if (!touch) {
    return SegmentIntersectionKind::NONE;
  }
  if (o1 == 0 && o2 == 0 && o3 == 0 && o4 == 0) {
    return SegmentIntersectionKind::OVERLAP;
  }
  return SegmentIntersectionKind::TOUCH;
}

bool SegmentGenerator::getRealizedNetCoordOnEdge(const GridEdge *edge,
                                                 int net_id,
                                                 double &coord) const {
  if (!edge) {
    return false;
  }
  auto chiplet_it = realized_edge_coordinates.find(edge->chiplet_idx);
  if (chiplet_it == realized_edge_coordinates.end()) {
    return false;
  }
  auto edge_it = chiplet_it->second.find(edge->coord);
  if (edge_it == chiplet_it->second.end()) {
    return false;
  }
  auto net_it = edge_it->second.find(net_id);
  if (net_it == edge_it->second.end()) {
    return false;
  }
  coord = net_it->second;
  return true;
}

void SegmentGenerator::setRealizedNetCoordOnEdge(const GridEdge *edge,
                                                 int net_id, double coord) {
  if (!edge) {
    return;
  }
  realized_edge_coordinates[edge->chiplet_idx][edge->coord][net_id] = coord;
}

bool SegmentGenerator::getNetCoordOnEdge(const GridEdge *edge, int net_id,
                                         double &coord) const {
  if (!edge)
    return false;
  if (getRealizedNetCoordOnEdge(edge, net_id, coord)) {
    return true;
  }
  auto it = edge->net_coordinates.find(net_id);
  if (it == edge->net_coordinates.end())
    return false;
  coord = it->second;
  return true;
}

bool SegmentGenerator::getGridEdgePositions(
    int chiplet_idx, int layer, const GridCoord &grid_coord, int net_id,
    std::map<Direction, double> &edge_pos, NetPathTypeInGrid path_type) {
  edge_pos.clear();
  auto &gs = getGridSystem(chiplet_idx);
  if (!gs.isValidGrid(layer, grid_coord.row, grid_coord.col))
    return false;
  const GridInfo &grid = gs.getGrid(layer, grid_coord.row, grid_coord.col);

  auto try_edge = [&](Direction dir) -> bool {
    const GridEdge *edge = grid.getAdjacentEdge(dir);
    double coord = 0.0;
    if (getNetCoordOnEdge(edge, net_id, coord)) {
      edge_pos[dir] = edgeCoordToGridLocalScalar(edge, coord);
      return true;
    }
    return false;
  };

  bool ok = false;
  for (Direction dir :
       {Direction::LEFT, Direction::RIGHT, Direction::UP, Direction::DOWN}) {
    if (pathTouchesBoundaryEdge(path_type, dir)) {
      ok |= try_edge(dir);
    }
  }
  if (!ok && path_type == NetPathTypeInGrid::OTHERS) {
    ok |= try_edge(Direction::LEFT);
    ok |= try_edge(Direction::RIGHT);
    ok |= try_edge(Direction::UP);
    ok |= try_edge(Direction::DOWN);
  }
  return ok;
}

bool SegmentGenerator::buildInitialGridSegments(
    const CoordinateSolver &coordinate_solver) {
  const auto detailed_start_time = std::chrono::steady_clock::now();
  auto detailed_elapsed_sec = [&]() {
    const auto elapsed = std::chrono::steady_clock::now() - detailed_start_time;
    return std::chrono::duration<double>(elapsed).count();
  };
  GridMilpDetailedRouter::Params detailed_router_params;
  detailed_router_params.threads = 1;
  detailed_router_params.solver_backend = m_options.grid_solver;
  const std::string detailed_backend =
      GridMilpDetailedRouter::resolveBackendName(detailed_router_params);
  const int auto_detailed_jobs =
      static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
  int detailed_parallel_jobs =
      GridMilpDetailedRouter::backendSupportsConcurrentSolves(detailed_backend)
          ? (m_options.milp_threads > 0 ? m_options.milp_threads
                                        : auto_detailed_jobs)
          : 1;
  if (const char *env = std::getenv("CHIPLET_GR_GRID_MILP_PARALLELISM")) {
    const int requested_parallel_jobs = std::atoi(env);
    if (requested_parallel_jobs > 0) {
      detailed_parallel_jobs = requested_parallel_jobs;
    }
  }
  std::cout << "[SegmentGenerator] Grid detailed MILP backend="
            << detailed_backend << " parallel_jobs=" << detailed_parallel_jobs
            << std::endl;
  const int min_straight_len = std::max(1, m_db.tech_params.min_pitch / 2);
  const int via_neighbor_radius = 2;

  auto clearGridSegmentIds = [](ChipletGridSystem &grid_system) {
    for (int layer = 0; layer < grid_system.num_layers; ++layer) {
      for (int row = 0; row < grid_system.num_grid_rows; ++row) {
        for (int col = 0; col < grid_system.num_grid_cols; ++col) {
          grid_system.getGrid(layer, row, col).segment_ids.clear();
        }
      }
    }
  };
  clearGridSegmentIds(grid_system_1);
  clearGridSegmentIds(grid_system_2);

  auto quantizeEdgeCoordinatesForDetailedRouting = [&]() -> bool {
    realized_edge_coordinates.clear();
    int snapped_edges = 0;
    int snapped_coords = 0;
    double max_shift = 0.0;

    auto applyEndpointBounds = [&](const GridEdge *edge,
                                   const std::vector<int> &ordered_net_ids,
                                   OrderedEdgeProjectionInput &input,
                                   bool is_start) {
      if (!edge || ordered_net_ids.empty()) {
        return;
      }

      const int current_net = is_start ? ordered_net_ids.front()
                                       : ordered_net_ids.back();
      const int current_idx = is_start ? 0
                                       : static_cast<int>(ordered_net_ids.size()) -
                                             1;

      const auto endpoint_vias = getEdgeEndpointVias(edge, edge->layer);
      const auto &via_ids = is_start ? endpoint_vias.first : endpoint_vias.second;
      bool has_own_via = false;
      bool has_foreign_via = false;
      for (int via_id : via_ids) {
        if (via_id < 0 ||
            via_id >= static_cast<int>(m_segment_solution.vias.size())) {
          continue;
        }
        const int via_net_id = m_segment_solution.vias[via_id].net_id;
        if (via_net_id == current_net) {
          has_own_via = true;
        } else {
          has_foreign_via = true;
        }
      }

      if (!(has_own_via || has_foreign_via)) {
        return;
      }

      if (is_start) {
        if (has_own_via && !has_foreign_via) {
          input.lower_bounds[current_idx] =
              std::max(input.lower_bounds[current_idx], 0);
          input.upper_bounds[current_idx] =
              std::min(input.upper_bounds[current_idx], 0);
        } else {
          const int lb = ceilToGridLattice(
              getForeignViaClearanceOnEdge(edge, current_net));
          input.lower_bounds[current_idx] =
              std::max(input.lower_bounds[current_idx], lb);
        }
      } else {
        if (has_own_via && !has_foreign_via) {
          input.lower_bounds[current_idx] = std::max(
              input.lower_bounds[current_idx], input.edge_length);
          input.upper_bounds[current_idx] = std::min(
              input.upper_bounds[current_idx], input.edge_length);
        } else {
          const int ub = floorToGridLattice(
              edge->length - getForeignViaClearanceOnEdge(edge, current_net));
          input.upper_bounds[current_idx] =
              std::min(input.upper_bounds[current_idx], ub);
        }
      }
    };

    struct EdgeProjectionProblem {
      GridEdge *edge = nullptr;
      std::vector<int> active_net_ids;
      std::map<int, int> net_to_index;
      OrderedEdgeProjectionInput input;
      PreparedOrderedEdgeProjection prepared;
    };

    auto buildEdgeProjectionProblem =
        [&](GridEdge *edge, EdgeProjectionProblem &problem) -> bool {
      problem = EdgeProjectionProblem{};
      problem.edge = edge;
      if (!edge) {
        return true;
      }
      const auto *ordered_nets = getOrderedNetsOnEdge(edge);
      if (!ordered_nets || ordered_nets->net_ids.empty()) {
        return true;
      }

      problem.active_net_ids.reserve(ordered_nets->net_ids.size());
      for (int net_id : ordered_nets->net_ids) {
        if (edge->net_coordinates.count(net_id) > 0) {
          problem.active_net_ids.push_back(net_id);
        }
      }
      if (problem.active_net_ids.empty()) {
        return true;
      }

      auto &input = problem.input;
      input.edge_length = std::max(0, static_cast<int>(std::llround(edge->length)));
      input.base_gap = 0;
      const int n = static_cast<int>(problem.active_net_ids.size());
      input.targets.resize(n, 0);
      input.lower_bounds.assign(n, 0);
      input.upper_bounds.assign(n, input.edge_length);

      for (int idx = 0; idx < n; ++idx) {
        const int net_id = problem.active_net_ids[idx];
        auto coord_it = edge->net_coordinates.find(net_id);
        input.targets[idx] = clampInt(
            static_cast<int>(std::llround(coord_it->second)), 0, input.edge_length);
        problem.net_to_index[net_id] = idx;
      }

      applyEndpointBounds(edge, problem.active_net_ids, input, true);
      applyEndpointBounds(edge, problem.active_net_ids, input, false);

      for (int idx = 0; idx + 1 < n; ++idx) {
        const int net1 = problem.active_net_ids[idx];
        const int net2 = problem.active_net_ids[idx + 1];
        const double required_gap =
            coordinate_solver.getRequiredEdgeGap(edge, net1, net2);
        const int gap_lb = certifiedEdgeGapLowerBound(required_gap);
        input.pair_lower_bounds[{idx, idx + 1}] = gap_lb;
      }

      if (!prepareOrderedEdgeProjection(input, problem.prepared)) {
        std::cerr << "[ERROR] Edge quantization infeasible on edge C"
                  << edge->chiplet_idx << " L" << edge->layer << " ("
                  << edge->coord.row << "," << edge->coord.col
                  << (edge->coord.type == GridEdgeType::HORIZONTAL ? "H" : "V")
                  << ") nets=" << n << std::endl;
        for (int idx = 0; idx < n; ++idx) {
          const int net_id = problem.active_net_ids[idx];
          const double coord = edge->net_coordinates.at(net_id);
          std::cerr << "  net " << net_id << " target=" << coord
                    << " round=" << input.targets[idx]
                    << " lb=" << input.lower_bounds[idx]
                    << " ub=" << input.upper_bounds[idx] << std::endl;
        }
        for (int idx = 0; idx + 1 < n; ++idx) {
          const int net1 = problem.active_net_ids[idx];
          const int net2 = problem.active_net_ids[idx + 1];
          std::cerr << "  gap (" << net1 << "," << net2
                    << ")=" << input.pair_lower_bounds.at({idx, idx + 1})
                    << std::endl;
        }
        return false;
      }
      return true;
    };

    auto commitProjectedEdge = [&](const EdgeProjectionProblem &problem,
                                   const std::vector<int> &projected) {
      if (!problem.edge) {
        return;
      }
      ++snapped_edges;
      for (int idx = 0; idx < static_cast<int>(problem.active_net_ids.size());
           ++idx) {
        const int net_id = problem.active_net_ids[idx];
        const double coord = problem.edge->net_coordinates.at(net_id);
        const double snapped = static_cast<double>(projected[idx]);
        const double shift = std::abs(coord - snapped);
        if (shift > 1e-9) {
          ++snapped_coords;
          max_shift = std::max(max_shift, shift);
        }
        setRealizedNetCoordOnEdge(problem.edge, net_id, snapped);
      }
    };

    auto solveEdgeProjection =
        [&](const EdgeProjectionProblem &problem,
            const std::map<int, int> *fixed_coords,
            std::vector<int> &projected) -> bool {
      if (!problem.edge || problem.active_net_ids.empty()) {
        projected.clear();
        return true;
      }
      OrderedEdgeProjectionInput input = problem.input;
      if (fixed_coords) {
        for (const auto &[net_id, coord] : *fixed_coords) {
          auto index_it = problem.net_to_index.find(net_id);
          if (index_it == problem.net_to_index.end()) {
            continue;
          }
          const int idx = index_it->second;
          input.targets[idx] = coord;
          input.lower_bounds[idx] = std::max(input.lower_bounds[idx], coord);
          input.upper_bounds[idx] = std::min(input.upper_bounds[idx], coord);
        }
      }
      return projectOrderedEdgeCoordinates(input, projected);
    };

    auto snapSingleEdge = [&](GridEdge *edge) -> bool {
      EdgeProjectionProblem problem;
      if (!buildEdgeProjectionProblem(edge, problem)) {
        return false;
      }
      if (!problem.edge || problem.active_net_ids.empty()) {
        return true;
      }
      std::vector<int> projected;
      if (!projectPreparedOrderedEdgeCoordinates(problem.prepared, projected)) {
        std::cerr << "[ERROR] Edge quantization infeasible on edge C"
                  << edge->chiplet_idx << " L" << edge->layer << " ("
                  << edge->coord.row << "," << edge->coord.col
                  << (edge->coord.type == GridEdgeType::HORIZONTAL ? "H" : "V")
                  << ") nets=" << problem.active_net_ids.size() << std::endl;
        for (int idx = 0;
             idx < static_cast<int>(problem.active_net_ids.size()); ++idx) {
          const int net_id = problem.active_net_ids[idx];
          const double coord = edge->net_coordinates.at(net_id);
          std::cerr << "  net " << net_id << " target=" << coord
                    << " round=" << problem.input.targets[idx]
                    << " lb=" << problem.prepared.lower_bounds[idx]
                    << " ub=" << problem.prepared.upper_bounds[idx]
                    << std::endl;
        }
        for (int idx = 0;
             idx + 1 < static_cast<int>(problem.active_net_ids.size()); ++idx) {
          const int net1 = problem.active_net_ids[idx];
          const int net2 = problem.active_net_ids[idx + 1];
          std::cerr << "  gap (" << net1 << "," << net2
                    << ")="
                    << problem.input.pair_lower_bounds.at({idx, idx + 1})
                    << std::endl;
        }
        return false;
      }
      commitProjectedEdge(problem, projected);
      return true;
    };

    const double kSubLatticeStraightTol = 1.0 - 1e-6;
    constexpr bool kEnableSubLatticeStraightThroughSharedWitness = true;

    auto reconcileStraightThroughGrid =
        [&](int chiplet_idx, int layer, const GridCoord &grid_coord,
            Direction first_dir, Direction second_dir,
            const std::function<bool(NetPathTypeInGrid)> &is_straight_family,
            const char *family_tag) -> bool {
      auto &grid_system = getGridSystem(chiplet_idx);
      if (!grid_system.isValidGrid(layer, grid_coord.row, grid_coord.col)) {
        return true;
      }
      auto &grid = grid_system.getGrid(layer, grid_coord.row, grid_coord.col);
      GridEdge *edge_a = grid.getAdjacentEdge(first_dir);
      GridEdge *edge_b = grid.getAdjacentEdge(second_dir);
      if (!edge_a || !edge_b) {
        return true;
      }

      EdgeProjectionProblem problem_a;
      EdgeProjectionProblem problem_b;
      if (!buildEdgeProjectionProblem(edge_a, problem_a) ||
          !buildEdgeProjectionProblem(edge_b, problem_b)) {
        return false;
      }
      if (problem_a.active_net_ids.empty() || problem_b.active_net_ids.empty()) {
        return true;
      }

      const auto *nets_in_grid = getNetsInGrid(chiplet_idx, grid_coord, layer);
      if (!nets_in_grid || nets_in_grid->empty()) {
        return true;
      }

      std::set<int> candidate_nets;
      for (int net_id : *nets_in_grid) {
        const NetPathTypeInGrid path_type =
            getNetPathTypeInGrid(net_id, chiplet_idx, grid_coord);
        if (!is_straight_family(path_type)) {
          continue;
        }
        if (problem_a.net_to_index.count(net_id) == 0 ||
            problem_b.net_to_index.count(net_id) == 0) {
          continue;
        }
        auto coord_a_it = edge_a->net_coordinates.find(net_id);
        auto coord_b_it = edge_b->net_coordinates.find(net_id);
        if (coord_a_it == edge_a->net_coordinates.end() ||
            coord_b_it == edge_b->net_coordinates.end()) {
          continue;
        }
        if (std::abs(coord_a_it->second - coord_b_it->second) <
            kSubLatticeStraightTol) {
          candidate_nets.insert(net_id);
        }
      }
      if (candidate_nets.empty()) {
        return true;
      }

      std::vector<int> shared_order_a;
      std::vector<int> shared_order_b;
      for (int net_id : problem_a.active_net_ids) {
        if (candidate_nets.count(net_id) > 0) {
          shared_order_a.push_back(net_id);
        }
      }
      for (int net_id : problem_b.active_net_ids) {
        if (candidate_nets.count(net_id) > 0) {
          shared_order_b.push_back(net_id);
        }
      }
      if (shared_order_a.empty() || shared_order_b.empty()) {
        return true;
      }
      if (shared_order_a != shared_order_b) {
        std::cerr << "[ERROR] Straight-through quantization order mismatch in C"
                  << chiplet_idx << " L" << layer << " (" << grid_coord.row
                  << "," << grid_coord.col << ") family=" << family_tag
                  << std::endl;
        return false;
      }

      auto buildInducedInput =
          [&](const EdgeProjectionProblem &problem,
              const std::vector<int> &shared_order,
              OrderedEdgeProjectionInput &induced) {
            induced = OrderedEdgeProjectionInput{};
            induced.edge_length = problem.input.edge_length;
            induced.base_gap = 0;
            const int shared_n = static_cast<int>(shared_order.size());
            induced.targets.resize(shared_n, 0);
            induced.lower_bounds.assign(shared_n, 0);
            induced.upper_bounds.assign(shared_n, induced.edge_length);

            for (int i = 0; i < shared_n; ++i) {
              const int net_id = shared_order[i];
              const int edge_idx = problem.net_to_index.at(net_id);
              induced.targets[i] = problem.input.targets[edge_idx];
              induced.lower_bounds[i] = problem.prepared.lower_bounds[edge_idx];
              induced.upper_bounds[i] = problem.prepared.upper_bounds[edge_idx];
            }
            for (int i = 0; i < shared_n; ++i) {
              const int edge_i = problem.net_to_index.at(shared_order[i]);
              for (int j = i + 1; j < shared_n; ++j) {
                const int edge_j = problem.net_to_index.at(shared_order[j]);
                const int bound =
                    problem.prepared.pair_lower_bounds[edge_i][edge_j];
                if (bound != kProjectionNegInf) {
                  induced.pair_lower_bounds[{i, j}] = bound;
                }
              }
            }
          };

      OrderedEdgeProjectionInput induced_a;
      OrderedEdgeProjectionInput induced_b;
      buildInducedInput(problem_a, shared_order_a, induced_a);
      buildInducedInput(problem_b, shared_order_a, induced_b);

      OrderedEdgeProjectionInput shared_input;
      shared_input.edge_length =
          std::min(induced_a.edge_length, induced_b.edge_length);
      shared_input.base_gap = 0;
      const int shared_n = static_cast<int>(shared_order_a.size());
      shared_input.targets.resize(shared_n, 0);
      shared_input.lower_bounds.assign(shared_n, 0);
      shared_input.upper_bounds.assign(shared_n, shared_input.edge_length);

      for (int i = 0; i < shared_n; ++i) {
        const int net_id = shared_order_a[i];
        const double raw_a = edge_a->net_coordinates.at(net_id);
        const double raw_b = edge_b->net_coordinates.at(net_id);
        shared_input.targets[i] = clampInt(
            static_cast<int>(std::llround(0.5 * (raw_a + raw_b))), 0,
            shared_input.edge_length);
        shared_input.lower_bounds[i] =
            std::max(induced_a.lower_bounds[i], induced_b.lower_bounds[i]);
        shared_input.upper_bounds[i] =
            std::min(induced_a.upper_bounds[i], induced_b.upper_bounds[i]);
      }
      for (int i = 0; i < shared_n; ++i) {
        for (int j = i + 1; j < shared_n; ++j) {
          const int bound_a =
              induced_a.pair_lower_bounds.count({i, j}) > 0
                  ? induced_a.pair_lower_bounds.at({i, j})
                  : kProjectionNegInf;
          const int bound_b =
              induced_b.pair_lower_bounds.count({i, j}) > 0
                  ? induced_b.pair_lower_bounds.at({i, j})
                  : kProjectionNegInf;
          const int bound = std::max(bound_a, bound_b);
          if (bound != kProjectionNegInf) {
            shared_input.pair_lower_bounds[{i, j}] = bound;
          }
        }
      }

      auto boundToString = [](int bound) {
        return bound == kProjectionNegInf ? std::string("NA")
                                          : std::to_string(bound);
      };
      auto getInputBound = [](const OrderedEdgeProjectionInput &input, int i,
                              int j) {
        auto it = input.pair_lower_bounds.find({i, j});
        return it == input.pair_lower_bounds.end() ? kProjectionNegInf
                                                   : it->second;
      };
      auto dumpSharedProjectionEvidence =
          [&](const char *status, bool prepare_ok,
              bool projection_ok,
              const PreparedOrderedEdgeProjection &prepared) {
            const auto old_flags = std::cerr.flags();
            const auto old_precision = std::cerr.precision();
            std::cerr << std::fixed << std::setprecision(6);
            std::cerr << "[StraightThroughQuantizationEvidence] status="
                      << status << " C" << chiplet_idx << " L" << layer
                      << " (" << grid_coord.row << "," << grid_coord.col
                      << ") family=" << family_tag << " nets=" << shared_n
                      << " enforce="
                      << (kEnableSubLatticeStraightThroughSharedWitness ? 1 : 0)
                      << " prepare_ok=" << (prepare_ok ? 1 : 0)
                      << " projection_ok=" << (projection_ok ? 1 : 0)
                      << " edge_a_len=" << induced_a.edge_length
                      << " edge_b_len=" << induced_b.edge_length
                      << " shared_len=" << shared_input.edge_length
                      << std::endl;
            for (int i = 0; i < shared_n; ++i) {
              const int net_id = shared_order_a[i];
              const double raw_a = edge_a->net_coordinates.at(net_id);
              const double raw_b = edge_b->net_coordinates.at(net_id);
              std::cerr << "  net=" << net_id << " raw_a=" << raw_a
                        << " raw_b=" << raw_b
                        << " delta=" << (raw_a - raw_b)
                        << " round_a=" << induced_a.targets[i]
                        << " round_b=" << induced_b.targets[i]
                        << " shared_target=" << shared_input.targets[i]
                        << " a_lb=" << induced_a.lower_bounds[i]
                        << " a_ub=" << induced_a.upper_bounds[i]
                        << " b_lb=" << induced_b.lower_bounds[i]
                        << " b_ub=" << induced_b.upper_bounds[i]
                        << " shared_lb=" << shared_input.lower_bounds[i]
                        << " shared_ub=" << shared_input.upper_bounds[i];
              if (i < static_cast<int>(prepared.lower_bounds.size()) &&
                  i < static_cast<int>(prepared.upper_bounds.size())) {
                std::cerr << " prepared_lb=" << prepared.lower_bounds[i]
                          << " prepared_ub=" << prepared.upper_bounds[i];
              }
              std::cerr << std::endl;
            }
            for (int i = 0; i < shared_n; ++i) {
              for (int j = i + 1; j < shared_n; ++j) {
                const int a_bound = getInputBound(induced_a, i, j);
                const int b_bound = getInputBound(induced_b, i, j);
                const int shared_bound = getInputBound(shared_input, i, j);
                int prepared_bound = kProjectionNegInf;
                if (i < static_cast<int>(prepared.pair_lower_bounds.size()) &&
                    j < static_cast<int>(prepared.pair_lower_bounds[i].size())) {
                  prepared_bound = prepared.pair_lower_bounds[i][j];
                }
                std::cerr << "  pair=(" << shared_order_a[i] << ","
                          << shared_order_a[j]
                          << ") a_gap=" << boundToString(a_bound)
                          << " b_gap=" << boundToString(b_bound)
                          << " shared_gap=" << boundToString(shared_bound)
                          << " prepared_gap="
                          << boundToString(prepared_bound) << std::endl;
              }
            }
            std::cerr.flags(old_flags);
            std::cerr.precision(old_precision);
          };

      PreparedOrderedEdgeProjection shared_prepared;
      std::vector<int> shared_projected;
      const bool shared_prepare_ok =
          prepareOrderedEdgeProjection(shared_input, shared_prepared);
      const bool shared_projection_ok =
          shared_prepare_ok &&
          projectPreparedOrderedEdgeCoordinates(shared_prepared, shared_projected);

      if (!kEnableSubLatticeStraightThroughSharedWitness) {
        if (!shared_projection_ok) {
          dumpSharedProjectionEvidence("disabled_would_be_infeasible",
                                       shared_prepare_ok, shared_projection_ok,
                                       shared_prepared);
          std::cerr << "[WARN] Straight-through shared integer witness disabled; "
                       "continuing with independently snapped edge coordinates in C"
                    << chiplet_idx << " L" << layer << " (" << grid_coord.row
                    << "," << grid_coord.col << ") family=" << family_tag
                    << " nets=" << shared_n << std::endl;
        } else if (m_options.debug_mode) {
          std::cerr << "[StraightThroughQuantizationEvidence] status="
                    << "disabled_would_be_feasible C" << chiplet_idx << " L"
                    << layer << " (" << grid_coord.row << ","
                    << grid_coord.col << ") family=" << family_tag
                    << " nets=" << shared_n << std::endl;
        }
        return true;
      }

      if (!shared_projection_ok) {
        dumpSharedProjectionEvidence("enforced_infeasible", shared_prepare_ok,
                                     shared_projection_ok, shared_prepared);
        std::cerr << "[ERROR] Straight-through quantization infeasible in C"
                  << chiplet_idx << " L" << layer << " (" << grid_coord.row
                  << "," << grid_coord.col << ") family=" << family_tag
                  << " nets=" << shared_n << std::endl;
        return false;
      }

      std::map<int, int> fixed_coords;
      for (int i = 0; i < shared_n; ++i) {
        fixed_coords[shared_order_a[i]] = shared_projected[i];
      }

      std::vector<int> projected_a;
      std::vector<int> projected_b;
      if (!solveEdgeProjection(problem_a, &fixed_coords, projected_a) ||
          !solveEdgeProjection(problem_b, &fixed_coords, projected_b)) {
        std::cerr << "[ERROR] Straight-through edge reconciliation infeasible in C"
                  << chiplet_idx << " L" << layer << " (" << grid_coord.row
                  << "," << grid_coord.col << ") family=" << family_tag
                  << std::endl;
        return false;
      }

      bool changed = false;
      for (int net_id : shared_order_a) {
        const int idx_a = problem_a.net_to_index.at(net_id);
        const int idx_b = problem_b.net_to_index.at(net_id);
        if (projected_a[idx_a] != problem_a.input.targets[idx_a] ||
            projected_b[idx_b] != problem_b.input.targets[idx_b]) {
          changed = true;
          break;
        }
      }
      commitProjectedEdge(problem_a, projected_a);
      commitProjectedEdge(problem_b, projected_b);
      if (changed && m_options.debug_mode) {
        std::cout << "[SegmentGenerator] Straight-through quantization aligned "
                  << family_tag << " in C" << chiplet_idx << " L" << layer
                  << " (" << grid_coord.row << "," << grid_coord.col
                  << ") nets=" << shared_n << std::endl;
      }
      return true;
    };

    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      auto &grid_system = getGridSystem(chiplet_idx);
      auto &edge_system = getGridEdgeSystem(chiplet_idx);
      for (int layer = 0; layer < std::min(m_options.used_routing_layers,
                                           grid_system.num_layers);
           ++layer) {
        for (int row = 0; row < edge_system.num_h_edge_rows; ++row) {
          for (int col = 0; col < edge_system.num_h_edge_cols; ++col) {
            if (!snapSingleEdge(edge_system.getHorizontalEdge(layer, row, col))) {
              return false;
            }
          }
        }
        for (int row = 0; row < edge_system.num_v_edge_rows; ++row) {
          for (int col = 0; col < edge_system.num_v_edge_cols; ++col) {
            if (!snapSingleEdge(edge_system.getVerticalEdge(layer, row, col))) {
              return false;
            }
          }
        }
        for (int row = 0; row < grid_system.num_grid_rows; ++row) {
          for (int col = 0; col < grid_system.num_grid_cols; ++col) {
            const GridCoord grid_coord(row, col);
            if (!reconcileStraightThroughGrid(
                    chiplet_idx, layer, grid_coord, Direction::UP,
                    Direction::DOWN,
                    [](NetPathTypeInGrid path_type) {
                      return path_type == NetPathTypeInGrid::U_TO_D;
                    },
                    "U_TO_D")) {
              return false;
            }
            if (!reconcileStraightThroughGrid(
                    chiplet_idx, layer, grid_coord, Direction::LEFT,
                    Direction::RIGHT,
                    [](NetPathTypeInGrid path_type) {
                      return path_type == NetPathTypeInGrid::L_TO_R ||
                             path_type == NetPathTypeInGrid::R_TO_L;
                    },
                    "L_TO_R")) {
              return false;
            }
          }
        }
      }
    }

    if (m_options.debug_mode || snapped_coords > 0) {
      std::cout << "[SegmentGenerator] Integer edge quantization complete. "
                << "edges=" << snapped_edges << ", moved_coords="
                << snapped_coords << ", max_shift=" << max_shift << std::endl;
    }
    return true;
  };

  if (!quantizeEdgeCoordinatesForDetailedRouting()) {
    std::cerr << "[ERROR] Failed to quantize edge coordinates for detailed "
                 "routing."
              << std::endl;
    return false;
  }

  auto startsFromVia = [](NetPathTypeInGrid path_type) {
    switch (path_type) {
    case NetPathTypeInGrid::UL_TO_R:
    case NetPathTypeInGrid::UR_TO_L:
    case NetPathTypeInGrid::UL_TO_D:
    case NetPathTypeInGrid::UR_TO_D:
      return true;
    default:
      return false;
    }
  };

  auto pathPriority = [](NetPathTypeInGrid path_type) {
    switch (path_type) {
    case NetPathTypeInGrid::UL_TO_R:
    case NetPathTypeInGrid::UR_TO_L:
    case NetPathTypeInGrid::UL_TO_D:
    case NetPathTypeInGrid::UR_TO_D:
      return 0;
    case NetPathTypeInGrid::L_TO_D:
    case NetPathTypeInGrid::R_TO_D:
      return 1;
    case NetPathTypeInGrid::L_TO_R:
    case NetPathTypeInGrid::R_TO_L:
    case NetPathTypeInGrid::U_TO_D:
      return 2;
    default:
      return 3;
    }
  };

  auto computeEdgeInset = [&](const GridEdge *edge, int net_id,
                              NetPathTypeInGrid path_type, Direction edge_dir,
                              const std::unordered_set<int> *coupled_net_ids)
      -> int {
    if (!edge || !pathUsesDiagonalAtEdge(path_type, edge_dir)) {
      return 0;
    }
    const auto *ordered_nets = getOrderedNetsOnEdge(edge);
    if (!ordered_nets) {
      return 0;
    }

    int inset = 0;
    for (int idx = 0; idx < static_cast<int>(ordered_nets->net_ids.size());
         ++idx) {
      if (ordered_nets->net_ids[idx] != net_id) {
        continue;
      }
      for (int delta : {-1, 1}) {
        const int nbr_idx = idx + delta;
        if (nbr_idx < 0 ||
            nbr_idx >= static_cast<int>(ordered_nets->net_ids.size())) {
          continue;
        }
        const int other_net_id = ordered_nets->net_ids[nbr_idx];
        if (coupled_net_ids && coupled_net_ids->count(other_net_id) > 0) {
          continue;
        }
        const double gap =
            coordinate_solver.getRequiredEdgeGap(edge, net_id, other_net_id);
        inset = std::max(
            inset, static_cast<int>(std::ceil(std::max(0.0, 0.5 * gap))));
      }
      break;
    }
    return inset;
  };

  struct PendingGridRouteSpec {
    int net_id = -1;
    NetPathTypeInGrid path_type = NetPathTypeInGrid::OTHERS;
    int start_inset = 0;
    int end_inset = 0;
  };

  struct PendingGridRouteResolved {
    int net_id = -1;
    NetPathTypeInGrid path_type = NetPathTypeInGrid::OTHERS;
    std::map<Direction, double> edge_pos;
    GridPathLayout layout;
    int start_inset = 0;
    int end_inset = 0;
  };

  struct GridJobKey {
    int chiplet_idx = 0;
    int layer = 0;
    int row = 0;
    int col = 0;

    bool operator<(const GridJobKey &other) const {
      if (chiplet_idx != other.chiplet_idx) {
        return chiplet_idx < other.chiplet_idx;
      }
      if (layer != other.layer) {
        return layer < other.layer;
      }
      if (row != other.row) {
        return row < other.row;
      }
      return col < other.col;
    }
  };

  struct EdgeVersionKey {
    int chiplet_idx = 0;
    GridEdgeCoord edge_coord;

    bool operator<(const EdgeVersionKey &other) const {
      if (chiplet_idx != other.chiplet_idx) {
        return chiplet_idx < other.chiplet_idx;
      }
      return edge_coord < other.edge_coord;
    }
  };

  struct GridDetailedRouteTemplate {
    GridJobKey key;
    GridCoord grid_coord;
    int grid_width = 0;
    int grid_height = 0;
    int edge_distance = 0;
    std::vector<GridRouteObstacleVia> base_via_obstacles;
    std::vector<PendingGridRouteSpec> route_specs;
    std::set<EdgeVersionKey> dependency_edges;
  };

  struct GridSolveWorkItem {
    GridJobKey key;
    int generation = 0;
    bool use_repair = false;
    bool dirty = false;
  };

  struct GridJobState {
    int generation = 1;
    int repair_count = 0;
    bool solved = false;
    bool cached = false;
    bool wants_repair = false;
  };

  struct PreparedGridSolve {
    const GridDetailedRouteTemplate *job = nullptr;
    GridSolveWorkItem work;
    GridRouteBatchRequest batch_request;
    std::vector<PendingGridRouteResolved> pending_routes;
    std::map<EdgeVersionKey, int> version_snapshot;
  };

  struct CommittedGridResult {
    const GridDetailedRouteTemplate *job = nullptr;
    std::vector<PendingGridRouteResolved> pending_routes;
    GridRouteBatchResult batch_result;
  };

  auto routeOrderKey = [](const PendingGridRouteResolved &pending) {
    const Point2D &start = pending.layout.start;
    const Point2D &end = pending.layout.end;
    switch (pending.path_type) {
    case NetPathTypeInGrid::U_TO_D:
    case NetPathTypeInGrid::UL_TO_D:
    case NetPathTypeInGrid::UR_TO_D: {
      const double mid_x = 0.5 * (static_cast<double>(start.x) +
                                  static_cast<double>(end.x));
      return (end.x >= start.x) ? -mid_x : mid_x;
    }
    case NetPathTypeInGrid::L_TO_R:
    case NetPathTypeInGrid::R_TO_L:
    case NetPathTypeInGrid::UL_TO_R:
    case NetPathTypeInGrid::UR_TO_L: {
      const double mid_y = 0.5 * (static_cast<double>(start.y) +
                                  static_cast<double>(end.y));
      return (end.y >= start.y) ? -mid_y : mid_y;
    }
    default:
      return 0.0;
    }
  };

  auto makeEdgeVersionKey = [](const GridEdge *edge) {
    return EdgeVersionKey{edge->chiplet_idx, edge->coord};
  };

  auto getEdgeByVersionKey = [&](const EdgeVersionKey &key) -> GridEdge * {
    auto &edge_system = getGridEdgeSystem(key.chiplet_idx);
    return edge_system.getEdge(key.edge_coord);
  };

  auto convertEdgeBoundsToLocal = [](const GridEdge *edge, double edge_lb,
                                     double edge_ub, double &local_lb,
                                     double &local_ub) {
    if (edge && edge->isVertical()) {
      local_lb = edge->length - edge_ub;
      local_ub = edge->length - edge_lb;
    } else {
      local_lb = edge_lb;
      local_ub = edge_ub;
    }
  };

  auto applyEndpointBoundsToEntries =
      [&](const GridEdge *edge, const std::vector<int> &ordered_net_ids,
          std::vector<GridRouteSharedEdgeEntry> &entries, bool is_start) {
        if (!edge || ordered_net_ids.empty() || ordered_net_ids.size() != entries.size()) {
          return;
        }
        const int current_idx = is_start ? 0 : static_cast<int>(ordered_net_ids.size()) - 1;
        const int current_net = ordered_net_ids[current_idx];
        const auto endpoint_vias = getEdgeEndpointVias(edge, edge->layer);
        const auto &via_ids = is_start ? endpoint_vias.first : endpoint_vias.second;
        bool has_own_via = false;
        bool has_foreign_via = false;
        for (int via_id : via_ids) {
          if (via_id < 0 || via_id >= static_cast<int>(m_segment_solution.vias.size())) {
            continue;
          }
          const int via_net_id = m_segment_solution.vias[via_id].net_id;
          if (via_net_id == current_net) {
            has_own_via = true;
          } else {
            has_foreign_via = true;
          }
        }
        if (!(has_own_via || has_foreign_via)) {
          return;
        }
        auto &entry = entries[current_idx];
        if (is_start) {
          if (has_own_via && !has_foreign_via) {
            entry.lower_bound = std::max(entry.lower_bound, 0.0);
            entry.upper_bound = std::min(entry.upper_bound, 0.0);
          } else {
            entry.lower_bound =
                std::max(entry.lower_bound, static_cast<double>(ceilToGridLattice(
                                                  getForeignViaClearanceOnEdge(edge, current_net))));
          }
        } else {
          if (has_own_via && !has_foreign_via) {
            entry.lower_bound = std::max(entry.lower_bound, edge->length);
            entry.upper_bound = std::min(entry.upper_bound, edge->length);
          } else {
            entry.upper_bound =
                std::min(entry.upper_bound,
                         static_cast<double>(floorToGridLattice(
                             edge->length -
                             getForeignViaClearanceOnEdge(edge, current_net))));
          }
        }
      };

  std::map<GridJobKey, GridDetailedRouteTemplate> job_templates;
  std::map<EdgeVersionKey, std::set<GridJobKey>> dependent_jobs_by_edge;
  std::map<EdgeVersionKey, int> edge_versions;

  for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
    auto &grid_system = getGridSystem(chiplet_idx);
    for (int layer = 0; layer < m_options.used_routing_layers; ++layer) {
      for (int row = 0; row < grid_system.num_grid_rows; ++row) {
        for (int col = 0; col < grid_system.num_grid_cols; ++col) {
          if (!grid_system.isValidGrid(layer, row, col)) {
            continue;
          }

          const GridCoord grid_coord(row, col);
          auto &grid = grid_system.getGrid(layer, row, col);
          const auto *nets_in_grid = getNetsInGrid(chiplet_idx, grid_coord, layer);
          if (!nets_in_grid || nets_in_grid->empty()) {
            continue;
          }

          const int grid_width =
              static_cast<int>(std::llround(grid.physical_bounds.width()));
          const int grid_height =
              static_cast<int>(std::llround(grid.physical_bounds.height()));
          if (grid_width <= 0 || grid_height <= 0) {
            std::cerr << "[ERROR] Invalid grid bounds for chiplet "
                      << chiplet_idx << " layer " << layer << " grid (" << row
                      << "," << col << ")" << std::endl;
            return false;
          }

          const double via_clearance = static_cast<double>(
              m_db.module_dims.module(chiplet_idx).physical_params.via_radius +
              m_db.tech_params.via_segment_gap);
          std::vector<GridRouteObstacleVia> base_via_obstacles;
          std::set<int> seen_vias;
          for (int dr = -via_neighbor_radius; dr <= via_neighbor_radius; ++dr) {
            for (int dc = -via_neighbor_radius; dc <= via_neighbor_radius; ++dc) {
              const int nr = row + dr;
              const int nc = col + dc;
              if (!grid_system.isValidGrid(layer, nr, nc)) {
                continue;
              }
              const auto &neighbor_grid = grid_system.getGrid(layer, nr, nc);
              for (int via_id : neighbor_grid.via_ids) {
                if (via_id < 0 ||
                    via_id >= static_cast<int>(m_segment_solution.vias.size()) ||
                    !seen_vias.insert(via_id).second) {
                  continue;
                }
                const auto &via = m_segment_solution.vias[via_id];
                const Point2D via_rel =
                    m_db.transformToRelative(via.pos, chiplet_idx);
                base_via_obstacles.push_back(
                    {via.net_id, globalToGridLocal(chiplet_idx, grid_coord, via_rel),
                     via_clearance});
              }
            }
          }

          std::vector<PendingGridRouteResolved> pending_routes;
          pending_routes.reserve(nets_in_grid->size());
          std::unordered_set<int> coupled_net_ids(nets_in_grid->begin(),
                                                  nets_in_grid->end());
          for (int net_id : *nets_in_grid) {
            const NetPathTypeInGrid path_type =
                getNetPathTypeInGrid(net_id, chiplet_idx, grid_coord);
            if (path_type == NetPathTypeInGrid::OTHERS) {
              std::cerr << "[ERROR] Unsupported grid path type for net " << net_id
                        << " in grid C" << chiplet_idx << " L" << layer << " ("
                        << row << "," << col << ")" << std::endl;
              return false;
            }

            std::map<Direction, double> edge_pos;
            if (!getGridEdgePositions(chiplet_idx, layer, grid_coord, net_id,
                                      edge_pos, path_type)) {
              std::cerr << "[ERROR] Missing fixed edge coordinates for net "
                        << net_id << " in grid C" << chiplet_idx << " L"
                        << layer << " (" << row << "," << col << ")"
                        << std::endl;
              return false;
            }

            const GridPathLayout layout =
                resolveGridPathLayout(
                    grid, path_type, edge_pos,
                    static_cast<double>(std::max(0, m_db.tech_params.min_pitch)));
            const GridEdge *start_edge = grid.getAdjacentEdge(layout.start_edge);
            const GridEdge *end_edge = grid.getAdjacentEdge(layout.end_edge);

            PendingGridRouteResolved pending;
            pending.net_id = net_id;
            pending.path_type = path_type;
            pending.edge_pos = std::move(edge_pos);
            pending.layout = layout;
            pending.start_inset = computeEdgeInset(start_edge, net_id, path_type,
                                                   layout.start_edge,
                                                   &coupled_net_ids);
            pending.end_inset = computeEdgeInset(end_edge, net_id, path_type,
                                                 layout.end_edge,
                                                 &coupled_net_ids);
            pending_routes.push_back(std::move(pending));
          }

          std::sort(pending_routes.begin(), pending_routes.end(),
                    [&](const PendingGridRouteResolved &lhs,
                        const PendingGridRouteResolved &rhs) {
                      const int lhs_priority = pathPriority(lhs.path_type);
                      const int rhs_priority = pathPriority(rhs.path_type);
                      if (lhs_priority != rhs_priority) {
                        return lhs_priority < rhs_priority;
                      }
                      const double lhs_route_key = routeOrderKey(lhs);
                      const double rhs_route_key = routeOrderKey(rhs);
                      if (std::abs(lhs_route_key - rhs_route_key) > 1e-6) {
                        return lhs_route_key < rhs_route_key;
                      }
                      const int lhs_inset = std::max(lhs.start_inset, lhs.end_inset);
                      const int rhs_inset = std::max(rhs.start_inset, rhs.end_inset);
                      if (lhs_inset != rhs_inset) {
                        return lhs_inset > rhs_inset;
                      }
                      return lhs.net_id < rhs.net_id;
                    });

          GridDetailedRouteTemplate job;
          job.key = GridJobKey{chiplet_idx, layer, row, col};
          job.grid_coord = grid_coord;
          job.grid_width = grid_width;
          job.grid_height = grid_height;
          job.edge_distance =
              std::min(std::min(row, grid_system.num_grid_rows - 1 - row),
                       std::min(col, grid_system.num_grid_cols - 1 - col));
          job.base_via_obstacles = std::move(base_via_obstacles);
          for (const auto &pending : pending_routes) {
            job.route_specs.push_back(
                {pending.net_id, pending.path_type, pending.start_inset,
                 pending.end_inset});
            for (const auto &kv : pending.edge_pos) {
              const GridEdge *edge = grid.getAdjacentEdge(kv.first);
              if (!edge) {
                continue;
              }
              const EdgeVersionKey edge_key = makeEdgeVersionKey(edge);
              job.dependency_edges.insert(edge_key);
              dependent_jobs_by_edge[edge_key].insert(job.key);
              edge_versions.emplace(edge_key, 0);
            }
          }
          job_templates.emplace(job.key, std::move(job));
        }
      }
    }
  }

  auto formatEdgePos = [&](const std::map<Direction, double> &edge_pos) {
    std::ostringstream oss;
    const std::pair<Direction, const char *> keys[] = {
        {Direction::UP, "U"},
        {Direction::DOWN, "D"},
        {Direction::LEFT, "L"},
        {Direction::RIGHT, "R"},
    };
    bool first = true;
    for (const auto &key : keys) {
      const auto it = edge_pos.find(key.first);
      if (it == edge_pos.end()) {
        continue;
      }
      if (!first) {
        oss << ", ";
      }
      first = false;
      oss << key.second << "=" << it->second;
    }
    return oss.str();
  };

  auto buildBatchRequestForJob =
      [&](const GridDetailedRouteTemplate &job, bool enable_repair,
          GridRouteBatchRequest &batch_request,
          std::vector<PendingGridRouteResolved> &pending_routes,
          std::map<EdgeVersionKey, int> &version_snapshot) -> bool {
        batch_request = GridRouteBatchRequest{};
        batch_request.grid_width = job.grid_width;
        batch_request.grid_height = job.grid_height;
        batch_request.min_pitch = m_db.tech_params.min_pitch;
        batch_request.min_straight_len = min_straight_len;
        pending_routes.clear();
        version_snapshot.clear();
        auto &grid_system = getGridSystem(job.key.chiplet_idx);
        if (!grid_system.isValidGrid(job.key.layer, job.key.row, job.key.col)) {
          return false;
        }
        const auto &grid =
            grid_system.getGrid(job.key.layer, job.key.row, job.key.col);
        std::unordered_set<int> coupled_net_ids;
        for (const auto &spec : job.route_specs) {
          coupled_net_ids.insert(spec.net_id);
        }
        for (const auto &edge_key : job.dependency_edges) {
          version_snapshot[edge_key] = edge_versions[edge_key];
        }
        pending_routes.reserve(job.route_specs.size());
        for (const auto &spec : job.route_specs) {
          std::map<Direction, double> edge_pos;
          if (!getGridEdgePositions(job.key.chiplet_idx, job.key.layer,
                                    job.grid_coord, spec.net_id, edge_pos,
                                    spec.path_type)) {
            std::cerr << "[ERROR] Missing fixed edge coordinates for net "
                      << spec.net_id << " in grid C" << job.key.chiplet_idx
                      << " L" << job.key.layer << " (" << job.key.row << ","
                      << job.key.col << ")" << std::endl;
            return false;
          }
          PendingGridRouteResolved pending;
          pending.net_id = spec.net_id;
          pending.path_type = spec.path_type;
          pending.edge_pos = edge_pos;
          pending.layout =
              resolveGridPathLayout(grid, spec.path_type, edge_pos,
                                    static_cast<double>(std::max(
                                        0, m_db.tech_params.min_pitch)));
          pending.start_inset = spec.start_inset;
          pending.end_inset = spec.end_inset;
          pending_routes.push_back(std::move(pending));
        }

        std::sort(pending_routes.begin(), pending_routes.end(),
                  [&](const PendingGridRouteResolved &lhs,
                      const PendingGridRouteResolved &rhs) {
                    const int lhs_priority = pathPriority(lhs.path_type);
                    const int rhs_priority = pathPriority(rhs.path_type);
                    if (lhs_priority != rhs_priority) {
                      return lhs_priority < rhs_priority;
                    }
                    const double lhs_route_key = routeOrderKey(lhs);
                    const double rhs_route_key = routeOrderKey(rhs);
                    if (std::abs(lhs_route_key - rhs_route_key) > 1e-6) {
                      return lhs_route_key < rhs_route_key;
                    }
                    const int lhs_inset =
                        std::max(lhs.start_inset, lhs.end_inset);
                    const int rhs_inset =
                        std::max(rhs.start_inset, rhs.end_inset);
                    if (lhs_inset != rhs_inset) {
                      return lhs_inset > rhs_inset;
                    }
                    return lhs.net_id < rhs.net_id;
                  });

        batch_request.requests.reserve(pending_routes.size());
        for (const auto &pending : pending_routes) {
          GridRouteRequest request;
          request.net_id = pending.net_id;
          request.path_type = pending.path_type;
          request.grid_width = job.grid_width;
          request.grid_height = job.grid_height;
          request.start = pending.layout.start;
          request.end = pending.layout.end;
          request.start_edge = pending.layout.start_edge;
          request.end_edge = pending.layout.end_edge;
          request.min_pitch = m_db.tech_params.min_pitch;
          request.min_straight_len = min_straight_len;
          request.start_inset = pending.start_inset;
          request.end_inset = pending.end_inset;
          request.via_obstacles.reserve(job.base_via_obstacles.size());
          for (const auto &via_obstacle : job.base_via_obstacles) {
            if (via_obstacle.net_id == pending.net_id) {
              continue;
            }
            request.via_obstacles.push_back(via_obstacle);
          }
          batch_request.requests.push_back(std::move(request));
        }
        for (size_t i = 0; i < pending_routes.size(); ++i) {
          for (size_t j = i + 1; j < pending_routes.size(); ++j) {
            batch_request.pair_spacings.push_back(
                {pending_routes[i].net_id, pending_routes[j].net_id,
                 static_cast<double>(m_db.tech_params.min_pitch)});
          }
        }

        if (!enable_repair) {
          return true;
        }

        batch_request.repair_context.enabled = true;
        std::map<EdgeVersionKey, std::set<int>> movable_nets_by_edge;
        std::map<std::pair<int, Direction>, const GridEdge *> mutable_endpoint_edges;
        for (const auto &pending : pending_routes) {
          for (const auto &kv : pending.edge_pos) {
            const GridEdge *edge = grid.getAdjacentEdge(kv.first);
            if (!edge) {
              continue;
            }
            const EdgeVersionKey edge_key = makeEdgeVersionKey(edge);
            movable_nets_by_edge[edge_key].insert(pending.net_id);
            mutable_endpoint_edges[{pending.net_id, kv.first}] = edge;
          }
        }

        for (const auto &[edge_key, movable_nets] : movable_nets_by_edge) {
          GridEdge *edge = getEdgeByVersionKey(edge_key);
          if (!edge) {
            continue;
          }
          const auto *ordered_nets = getOrderedNetsOnEdge(edge);
          if (!ordered_nets || ordered_nets->net_ids.empty()) {
            continue;
          }
          GridRouteSharedEdgeSnapshot snapshot;
          snapshot.chiplet_idx = edge->chiplet_idx;
          snapshot.edge_coord = edge->coord;
          snapshot.edge_length = edge->length;
          std::vector<int> ordered_net_ids;
          for (int net_id : ordered_nets->net_ids) {
            double coord = 0.0;
            if (!getNetCoordOnEdge(edge, net_id, coord)) {
              continue;
            }
            ordered_net_ids.push_back(net_id);
            snapshot.ordered_entries.push_back(
                {net_id, coord, 0.0, edge->length,
                 movable_nets.count(net_id) > 0});
          }
          if (ordered_net_ids.empty()) {
            continue;
          }
          applyEndpointBoundsToEntries(edge, ordered_net_ids,
                                       snapshot.ordered_entries, true);
          applyEndpointBoundsToEntries(edge, ordered_net_ids,
                                       snapshot.ordered_entries, false);
          for (size_t idx = 0; idx + 1 < ordered_net_ids.size(); ++idx) {
            const double required_gap = coordinate_solver.getRequiredEdgeGap(
                edge, ordered_net_ids[idx], ordered_net_ids[idx + 1]);
            snapshot.consecutive_gap_lbs.push_back(
                static_cast<double>(certifiedEdgeGapLowerBound(required_gap)));
          }
          // Propagate exact implied bounds along the ordered shared edge so
          // Repair MILP box bounds and big-M coefficients stay tight.
          std::vector<double> prop_lb(snapshot.ordered_entries.size(), 0.0);
          std::vector<double> prop_ub(snapshot.ordered_entries.size(),
                                      edge->length);
          for (size_t idx = 0; idx < snapshot.ordered_entries.size(); ++idx) {
            const auto &entry = snapshot.ordered_entries[idx];
            if (!entry.movable) {
              prop_lb[idx] = entry.current_coord;
              prop_ub[idx] = entry.current_coord;
            } else {
              prop_lb[idx] = entry.lower_bound;
              prop_ub[idx] = entry.upper_bound;
            }
          }
          for (size_t idx = 0; idx + 1 < snapshot.ordered_entries.size();
               ++idx) {
            const double gap = snapshot.consecutive_gap_lbs[idx];
            prop_lb[idx + 1] = std::max(prop_lb[idx + 1], prop_lb[idx] + gap);
          }
          for (size_t idx = snapshot.ordered_entries.size(); idx-- > 1;) {
            const double gap = snapshot.consecutive_gap_lbs[idx - 1];
            prop_ub[idx - 1] = std::min(prop_ub[idx - 1], prop_ub[idx] - gap);
          }
          bool propagated_valid = true;
          for (size_t idx = 0; idx < snapshot.ordered_entries.size(); ++idx) {
            if (prop_lb[idx] > prop_ub[idx] + 1e-6) {
              propagated_valid = false;
              break;
            }
          }
          if (propagated_valid) {
            for (size_t idx = 0; idx < snapshot.ordered_entries.size(); ++idx) {
              const double lb = std::min(prop_lb[idx], prop_ub[idx]);
              const double ub = std::max(prop_lb[idx], prop_ub[idx]);
              snapshot.ordered_entries[idx].lower_bound = lb;
              snapshot.ordered_entries[idx].upper_bound = ub;
            }
          }
          batch_request.repair_context.touched_edges.push_back(snapshot);
        }

        for (const auto &[endpoint_key, edge] : mutable_endpoint_edges) {
          const int net_id = endpoint_key.first;
          const Direction side = endpoint_key.second;
          const EdgeVersionKey edge_key = makeEdgeVersionKey(edge);
          auto snapshot_it = std::find_if(
              batch_request.repair_context.touched_edges.begin(),
              batch_request.repair_context.touched_edges.end(),
              [&](const GridRouteSharedEdgeSnapshot &snapshot) {
                return snapshot.chiplet_idx == edge_key.chiplet_idx &&
                       snapshot.edge_coord == edge_key.edge_coord;
              });
          if (snapshot_it == batch_request.repair_context.touched_edges.end()) {
            continue;
          }
          auto entry_it = std::find_if(
              snapshot_it->ordered_entries.begin(),
              snapshot_it->ordered_entries.end(),
              [&](const GridRouteSharedEdgeEntry &entry) {
                return entry.net_id == net_id;
              });
          if (entry_it == snapshot_it->ordered_entries.end()) {
            continue;
          }
          double local_lower = 0.0;
          double local_upper = 0.0;
          convertEdgeBoundsToLocal(edge, entry_it->lower_bound,
                                   entry_it->upper_bound, local_lower,
                                   local_upper);
          batch_request.repair_context.mutable_endpoints.push_back(
              {net_id,
               side,
               edge->chiplet_idx,
               edge->coord,
               edge->length,
               edgeCoordToGridLocalScalar(edge, entry_it->current_coord),
               local_lower,
               local_upper,
               entry_it->current_coord,
               entry_it->lower_bound,
               entry_it->upper_bound});
        }
        return true;
      };

  std::map<GridJobKey, GridJobState> job_states;
  std::map<GridJobKey, CommittedGridResult> committed_results;
  std::vector<GridSolveWorkItem> pending_work;

  auto queueWork = [&](const GridJobKey &key, int generation, bool use_repair,
                       bool dirty) {
    pending_work.push_back({key, generation, use_repair, dirty});
  };

  for (const auto &[key, job] : job_templates) {
    (void)job;
    job_states[key] = GridJobState{};
    queueWork(key, 1, false, false);
  }

  auto workLess = [&](const GridSolveWorkItem &lhs,
                      const GridSolveWorkItem &rhs) {
    const auto &lhs_job = job_templates.at(lhs.key);
    const auto &rhs_job = job_templates.at(rhs.key);
    if (lhs.dirty != rhs.dirty) {
      return lhs.dirty > rhs.dirty;
    }
    if (lhs.use_repair != rhs.use_repair) {
      return lhs.use_repair > rhs.use_repair;
    }
    if (lhs_job.edge_distance != rhs_job.edge_distance) {
      return lhs_job.edge_distance < rhs_job.edge_distance;
    }
    if (lhs_job.route_specs.size() != rhs_job.route_specs.size()) {
      return lhs_job.route_specs.size() < rhs_job.route_specs.size();
    }
    return lhs.key < rhs.key;
  };

  const int effective_parallel_jobs =
      job_templates.empty()
          ? 1
          : std::min(detailed_parallel_jobs,
                     static_cast<int>(job_templates.size()));
  std::map<std::string, int> job_count_by_chiplet_layer_grid;
  std::map<std::string, int> path_pattern_counts;
  for (const auto &[key, job] : job_templates) {
    std::ostringstream grid_key;
    grid_key << "C" << key.chiplet_idx << "/L" << key.layer << "/(" << key.row
             << "," << key.col << ")";
    ++job_count_by_chiplet_layer_grid[grid_key.str()];
    for (const auto &route_spec : job.route_specs) {
      ++path_pattern_counts[gridPathTypeName(route_spec.path_type)];
    }
  }
  if (!job_templates.empty()) {
    std::cout << "[SegmentGenerator] Solving " << job_templates.size()
              << " grid detailed MILP jobs with queue_parallelism="
              << effective_parallel_jobs << std::endl;
  }
  size_t route_batch_calls = 0;
  size_t committed_jobs = 0;
  size_t stale_requeues = 0;
  size_t repair_requeues = 0;
  size_t infeasible_jobs = 0;
  size_t observed_solve_results = 0;
  long long total_variables = 0;
  long long total_constraints = 0;
  int max_variables = 0;
  int max_constraints = 0;
  std::vector<DetailedGridTopSlowStats> top_slow_grids;

  auto topSlowSnapshot = [&]() {
    auto rows = top_slow_grids;
    std::sort(rows.begin(), rows.end(),
              [](const DetailedGridTopSlowStats &lhs,
                 const DetailedGridTopSlowStats &rhs) {
                return lhs.solve_time_sec > rhs.solve_time_sec;
              });
    if (rows.size() > 10) {
      rows.resize(10);
    }
    return rows;
  };

  auto writeCurrentDetailedStats = [&](double elapsed_sec) {
    if (!shouldDumpModelStats(m_options.debug_mode)) {
      return;
    }
    const double denom =
        observed_solve_results == 0 ? 1.0 : static_cast<double>(observed_solve_results);
    writeDetailedGridMilpStatsJson(
        m_options.log_file_prefix, elapsed_sec,
        static_cast<int>(job_templates.size()),
        static_cast<int>(route_batch_calls), static_cast<int>(committed_jobs),
        static_cast<int>(committed_results.size()),
        static_cast<int>(stale_requeues), static_cast<int>(repair_requeues),
        static_cast<int>(infeasible_jobs), detailed_backend,
        detailed_parallel_jobs, effective_parallel_jobs,
        detailed_router_params.threads,
        static_cast<double>(total_variables) / denom, max_variables,
        static_cast<double>(total_constraints) / denom, max_constraints,
        job_count_by_chiplet_layer_grid, path_pattern_counts,
        topSlowSnapshot());
  };

  while (!pending_work.empty()) {
    std::stable_sort(pending_work.begin(), pending_work.end(), workLess);
    std::vector<GridSolveWorkItem> round_items;
    round_items.reserve(effective_parallel_jobs);
    while (!pending_work.empty() &&
           round_items.size() < static_cast<size_t>(effective_parallel_jobs)) {
      GridSolveWorkItem item = pending_work.front();
      pending_work.erase(pending_work.begin());
      auto state_it = job_states.find(item.key);
      if (state_it == job_states.end()) {
        continue;
      }
      if (state_it->second.generation != item.generation ||
          state_it->second.wants_repair != item.use_repair) {
        continue;
      }
      round_items.push_back(item);
    }
    if (round_items.empty()) {
      continue;
    }

    std::vector<PreparedGridSolve> prepared(round_items.size());
    for (size_t idx = 0; idx < round_items.size(); ++idx) {
      const auto &item = round_items[idx];
      PreparedGridSolve &prep = prepared[idx];
      prep.work = item;
      prep.job = &job_templates.at(item.key);
      if (!buildBatchRequestForJob(*prep.job, item.use_repair,
                                   prep.batch_request, prep.pending_routes,
                                   prep.version_snapshot)) {
        return false;
      }
    }

    std::vector<GridRouteBatchResult> round_results(prepared.size());
    std::vector<double> round_elapsed_sec(prepared.size(), 0.0);
    route_batch_calls += prepared.size();
#pragma omp parallel for schedule(dynamic) num_threads(effective_parallel_jobs)
    for (int idx = 0; idx < static_cast<int>(prepared.size()); ++idx) {
      const auto solve_start = std::chrono::steady_clock::now();
      GridMilpDetailedRouter router(detailed_router_params);
      round_results[idx] = router.routeBatch(prepared[idx].batch_request);
      const auto solve_end = std::chrono::steady_clock::now();
      round_elapsed_sec[idx] =
          std::chrono::duration<double>(solve_end - solve_start).count();
    }

    for (size_t idx = 0; idx < prepared.size(); ++idx) {
      const PreparedGridSolve &prep = prepared[idx];
      const auto &job = *prep.job;
      auto &state = job_states[job.key];
      if (state.generation != prep.work.generation ||
          state.wants_repair != prep.work.use_repair) {
        continue;
      }

      bool stale = false;
      for (const auto &[edge_key, version] : prep.version_snapshot) {
        if (edge_versions[edge_key] != version) {
          stale = true;
          break;
        }
      }
      if (stale) {
        ++stale_requeues;
        ++state.generation;
        state.wants_repair = false;
        state.cached = false;
        committed_results.erase(job.key);
        queueWork(job.key, state.generation, false, true);
        continue;
      }

      const GridRouteBatchResult &batch_result = round_results[idx];
      ++observed_solve_results;
      total_variables += batch_result.variable_count;
      total_constraints += batch_result.constraint_count;
      max_variables = std::max(max_variables, batch_result.variable_count);
      max_constraints = std::max(max_constraints, batch_result.constraint_count);
      top_slow_grids.push_back(
          {job.key.chiplet_idx,
           job.key.layer,
           job.key.row,
           job.key.col,
           round_elapsed_sec[idx],
           static_cast<int>(prep.batch_request.requests.size()),
           batch_result.variable_count,
           batch_result.constraint_count,
           prep.work.use_repair});
      if (!batch_result.success) {
        constexpr int kMaxGridRepairs = 10;
        if (!prep.work.use_repair) {
          if (state.repair_count >= kMaxGridRepairs) {
            std::cerr << "[ERROR] Per-grid repair budget (R_max="
                      << kMaxGridRepairs << ") exceeded in grid C"
                      << job.key.chiplet_idx << " L" << job.key.layer << " ("
                      << job.key.row << "," << job.key.col << ")" << std::endl;
            ++infeasible_jobs;
            writeCurrentDetailedStats(detailed_elapsed_sec());
            return false;
          }
          ++state.repair_count;
          ++repair_requeues;
          state.wants_repair = true;
          queueWork(job.key, state.generation, true, true);
          continue;
        }
        std::cerr << "[ERROR] Repair MILP detailed router failed in grid C"
                  << job.key.chiplet_idx << " L" << job.key.layer << " ("
                  << job.key.row << "," << job.key.col
                  << ") reason=" << batch_result.reason << " requests="
                  << prep.batch_request.requests.size()
                  << " pair_spacings=" << prep.batch_request.pair_spacings.size()
                  << " solver_status=" << batch_result.solver_status
                  << " vars=" << batch_result.variable_count
                  << " constrs=" << batch_result.constraint_count << std::endl;
        for (const auto &request : prep.batch_request.requests) {
          std::cerr << "  net " << request.net_id
                    << " path_type=" << static_cast<int>(request.path_type)
                    << " start=(" << request.start.x << "," << request.start.y
                    << ") end=(" << request.end.x << "," << request.end.y
                    << ") start_inset=" << request.start_inset
                    << " end_inset=" << request.end_inset
                    << " seg_obs=" << request.segment_obstacles.size()
                    << " via_obs=" << request.via_obstacles.size() << std::endl;
        }
        ++infeasible_jobs;
        writeCurrentDetailedStats(detailed_elapsed_sec());
        return false;
      }

      if (prep.work.use_repair) {
        std::cout << "[GRID_REPAIR] C" << job.key.chiplet_idx << " L"
                  << job.key.layer << " (" << job.key.row << "," << job.key.col
                  << ") sum_z=" << batch_result.repair_sum_z
                  << " sum_a=" << batch_result.repair_sum_a
                  << " mode_flips=" << batch_result.repair_mode_flip_count
                  << " moved=" << batch_result.repair_change_count
                  << " shift=" << batch_result.repair_total_shift
                  << " coord_changed=" << (batch_result.coord_changed ? 1 : 0)
                  << std::endl;
      }

      committed_results[job.key] = {&job, prep.pending_routes, batch_result};
      ++committed_jobs;
      state.solved = true;
      state.cached = true;
      state.wants_repair = false;

      if (!batch_result.coord_changed) {
        continue;
      }

      std::set<EdgeVersionKey> touched_edges;
      for (const auto &update : batch_result.coord_updates) {
        EdgeVersionKey edge_key{update.chiplet_idx, update.edge_coord};
        GridEdge *edge = getEdgeByVersionKey(edge_key);
        if (!edge) {
          continue;
        }
        setRealizedNetCoordOnEdge(edge, update.net_id, update.coord);
        touched_edges.insert(edge_key);
      }
      for (const auto &edge_key : touched_edges) {
        ++edge_versions[edge_key];
        auto dep_it = dependent_jobs_by_edge.find(edge_key);
        if (dep_it == dependent_jobs_by_edge.end()) {
          continue;
        }
        for (const auto &dependent_key : dep_it->second) {
          if (dependent_key < job.key || job.key < dependent_key) {
            auto &dep_state = job_states[dependent_key];
            ++dep_state.generation;
            dep_state.cached = false;
            dep_state.wants_repair = false;
            committed_results.erase(dependent_key);
            queueWork(dependent_key, dep_state.generation, false, true);
          }
        }
      }
    }
  }

  for (const auto &[key, committed] : committed_results) {
    const auto &job = *committed.job;
    const auto &batch_result = committed.batch_result;
    for (const auto &pending : committed.pending_routes) {
      const auto route_it = batch_result.routes.find(pending.net_id);
      if (route_it == batch_result.routes.end() || !route_it->second.success ||
          route_it->second.waypoints.size() < 2) {
        std::cerr << "[ERROR] Missing MILP route for net " << pending.net_id
                  << " in grid C" << job.key.chiplet_idx << " L"
                  << job.key.layer << " (" << job.key.row << ","
                  << job.key.col << ")" << std::endl;
        return false;
      }
      const GridRouteResult &route = route_it->second;

      if (m_options.debug_mode) {
        std::vector<Point2D> absolute_waypoints;
        absolute_waypoints.reserve(route.waypoints.size());
        for (const Point2D &local_point : route.waypoints) {
          const Point2D chiplet_relative =
              gridLocalToGlobal(job.key.chiplet_idx, job.grid_coord,
                                local_point);
          absolute_waypoints.push_back(
              m_db.transformToAbsolute(chiplet_relative, job.key.chiplet_idx));
        }
        m_debug_log << "[GRID_ROUTE] C" << job.key.chiplet_idx << " L"
                    << job.key.layer << " (" << job.key.row << ","
                    << job.key.col << ") net=" << pending.net_id
                    << " path=" << gridPathTypeName(pending.path_type)
                    << " start_inset=" << pending.start_inset
                    << " end_inset=" << pending.end_inset
                    << " edge_pos={" << formatEdgePos(pending.edge_pos) << "}"
                    << " local=" << formatWaypoints(route.waypoints)
                    << " absolute=" << formatWaypoints(absolute_waypoints)
                    << std::endl;
      }

      SegmentInfo seg;
      seg.net_id = pending.net_id;
      seg.layer = job.key.layer;
      seg.segment_type = SegmentType::GRID_LEVEL;
      seg.chiplet_idx = job.key.chiplet_idx;
      seg.grid_pos = job.grid_coord;
      seg.wire_width = m_db.tech_params.wire_width;
      seg.is_movable = false;
      seg.offset_primary = 0.0;
      seg.offset_secondary = 0.0;
      seg.waypoints = route.waypoints;
      seg.start_point.position = seg.waypoints.front();
      seg.start_point.type = startsFromVia(pending.path_type)
                                 ? SegmentEndType::VIA
                                 : SegmentEndType::GRID_BOUNDARY;
      seg.end_point.position = seg.waypoints.back();
      seg.end_point.type = SegmentEndType::GRID_BOUNDARY;
      addSegmentWithIndex(seg);
    }
  }

  const double final_detailed_elapsed_sec = detailed_elapsed_sec();
  writeCurrentDetailedStats(final_detailed_elapsed_sec);

  std::cout << std::fixed << std::setprecision(3)
            << "[SegmentGenerator] Grid detailed MILP complete. elapsed_sec="
            << final_detailed_elapsed_sec << " declared_jobs="
            << job_templates.size() << " route_batch_calls="
            << route_batch_calls << " committed_jobs=" << committed_jobs
            << " final_committed_jobs=" << committed_results.size()
            << " stale_requeues=" << stale_requeues
            << " repair_requeues=" << repair_requeues << std::defaultfloat
            << std::endl;

  return true;
}

bool SegmentGenerator::runFinalGeometryCheck() {
  const double req = static_cast<double>(m_db.tech_params.min_pitch);
  const int min_straight_len = std::max(1, m_db.tech_params.min_pitch / 2);
  // `min_straight_len` is already the live corner-start trailing-axis floor.
  const double corner_axis_len = static_cast<double>(min_straight_len);
  const double corner_diag_proj =
      static_cast<double>(min_straight_len) / std::sqrt(2.0);
  const double critical_overlap_eps = 1.0;
  bool ok = true;
  int printed_turns = 0;
  constexpr int kPrintLimit = 16;
  auto netTag = [&](int net_id) {
    std::ostringstream oss;
    oss << net_id << "(" << m_db.getNetDebugLabel(net_id) << ")";
    return oss.str();
  };
  // Check within each grid bucket
  std::map<std::tuple<int, int, int, int>, std::vector<int>> grid_to_seg_ids;
  for (int seg_id = 0; seg_id < (int)m_segment_solution.segments.size();
       ++seg_id) {
    const auto &seg = m_segment_solution.segments[seg_id];
    if (seg.segment_type != SegmentType::GRID_LEVEL)
      continue;
    grid_to_seg_ids[{seg.chiplet_idx, seg.layer, seg.grid_pos.row,
                     seg.grid_pos.col}]
        .push_back(seg_id);
  }
  for (const auto &kv : grid_to_seg_ids) {
    const int chiplet_idx = std::get<0>(kv.first);
    const int layer = std::get<1>(kv.first);
    const GridCoord grid_coord(std::get<2>(kv.first), std::get<3>(kv.first));
    const auto &ids = kv.second;
    for (int seg_id : ids) {
      const auto &seg = m_segment_solution.segments[seg_id];
      const NetPathTypeInGrid path_type =
          getNetPathTypeInGrid(seg.net_id, seg.chiplet_idx, seg.grid_pos);
      const auto violations = collectTurnStyleViolations(seg);
      for (const auto &violation : violations) {
        ok = false;
        const Point2D &pt = seg.waypoints[violation.waypoint_idx];
        if (printed_turns < kPrintLimit) {
          if (violation.illegal_direction) {
            std::cerr << "[GEOM_CHECK] Grid bend-style violation in grid C"
                      << chiplet_idx << " L" << layer << " ("
                      << grid_coord.row << "," << grid_coord.col << ") net "
                      << netTag(seg.net_id) << " waypoint=(" << pt.x << ","
                      << pt.y
                      << ") illegal_segment_direction" << std::endl;
          } else {
            std::cerr << "[GEOM_CHECK] Grid bend-style violation in grid C"
                      << chiplet_idx << " L" << layer << " ("
                      << grid_coord.row << "," << grid_coord.col << ") net "
                      << netTag(seg.net_id) << " waypoint=(" << pt.x << ","
                      << pt.y
                      << ") angle=" << violation.angle_deg
                      << " target=" << kRouteTurnTargetDeg << std::endl;
          }
          ++printed_turns;
        }
        if (m_options.debug_mode) {
          m_debug_log << "[GEOM_CHECK] Grid bend-style violation in grid C"
                      << chiplet_idx << " L" << layer << " ("
                      << grid_coord.row << "," << grid_coord.col << ") net "
                      << netTag(seg.net_id) << " waypoint=(" << pt.x << ","
                      << pt.y
                      << ")";
          if (violation.illegal_direction) {
            m_debug_log << " illegal_segment_direction";
          } else {
            m_debug_log << " angle=" << violation.angle_deg
                        << " target=" << kRouteTurnTargetDeg;
          }
          m_debug_log << std::endl;
        }
      }
      const int grid_width = static_cast<int>(std::llround(
          getGridSystem(chiplet_idx)
              .getGrid(layer, grid_coord.row, grid_coord.col)
              .physical_bounds.width()));
      const Point2D expected_corner_start =
          (path_type == NetPathTypeInGrid::UL_TO_D ||
           path_type == NetPathTypeInGrid::UL_TO_R)
              ? Point2D(0, 0)
              : Point2D(grid_width, 0);
      const auto pattern_violations = collectCornerStartPatternViolations(
          seg, path_type, corner_axis_len, corner_diag_proj,
          expected_corner_start);
      for (const auto &violation : pattern_violations) {
        ok = false;
        const Point2D fallback_point;
        const size_t p0_idx =
            seg.waypoints.empty()
                ? 0
                : std::min(violation.segment_idx, seg.waypoints.size() - 1);
        const size_t p1_idx =
            seg.waypoints.empty()
                ? 0
                : std::min(violation.segment_idx + 1, seg.waypoints.size() - 1);
        const Point2D &p0 =
            seg.waypoints.empty() ? fallback_point : seg.waypoints[p0_idx];
        const Point2D &p1 =
            seg.waypoints.empty() ? fallback_point : seg.waypoints[p1_idx];
        if (printed_turns < kPrintLimit) {
          std::cerr << "[GEOM_CHECK] Grid route-contract violation in grid C"
                    << chiplet_idx << " L" << layer << " ("
                    << grid_coord.row << "," << grid_coord.col << ") net "
                    << netTag(seg.net_id) << " path="
                    << gridPathTypeName(path_type) << " reason="
                    << violation.reason << " segment=(" << p0.x << ","
                    << p0.y << ")->(" << p1.x << "," << p1.y << ")";
          if (violation.length > 0 || violation.required > 0.0) {
            std::cerr << " len=" << violation.length
                      << " req=" << violation.required;
          }
          std::cerr << std::endl;
          ++printed_turns;
        }
        if (m_options.debug_mode) {
          m_debug_log << "[GEOM_CHECK] Grid route-contract violation in grid C"
                      << chiplet_idx << " L" << layer << " ("
                      << grid_coord.row << "," << grid_coord.col << ") net "
                      << netTag(seg.net_id) << " path="
                      << gridPathTypeName(path_type) << " reason="
                      << violation.reason << " segment=(" << p0.x << ","
                      << p0.y << ")->(" << p1.x << "," << p1.y << ")";
          if (violation.length > 0 || violation.required > 0.0) {
            m_debug_log << " len=" << violation.length
                        << " req=" << violation.required;
          }
          m_debug_log << std::endl;
        }
      }
      const auto short_violations =
          collectShortAxisStubViolations(seg, min_straight_len);
      for (const auto &violation : short_violations) {
        ok = false;
        const Point2D &p0 = seg.waypoints[violation.waypoint_idx];
        const Point2D &p1 = seg.waypoints[violation.waypoint_idx + 1];
        if (printed_turns < kPrintLimit) {
          std::cerr << "[GEOM_CHECK] Grid short-axis-stub violation in grid C"
                    << chiplet_idx << " L" << layer << " ("
                    << grid_coord.row << "," << grid_coord.col << ") net "
                    << netTag(seg.net_id) << " segment=(" << p0.x << ","
                    << p0.y
                    << ")->(" << p1.x << "," << p1.y << ") len="
                    << violation.length << " req=" << violation.required
                    << std::endl;
          ++printed_turns;
        }
        if (m_options.debug_mode) {
          m_debug_log << "[GEOM_CHECK] Grid short-axis-stub violation in grid C"
                      << chiplet_idx << " L" << layer << " ("
                      << grid_coord.row << "," << grid_coord.col << ") net "
                      << netTag(seg.net_id) << " segment=(" << p0.x << ","
                      << p0.y
                      << ")->(" << p1.x << "," << p1.y << ") len="
                      << violation.length << " req=" << violation.required
                      << std::endl;
        }
      }
    }
    for (size_t i = 0; i < ids.size(); ++i) {
      for (size_t j = i + 1; j < ids.size(); ++j) {
        const auto &s1 = m_segment_solution.segments[ids[i]];
        const auto &s2 = m_segment_solution.segments[ids[j]];
        double md = 1e18;
        for (size_t a = 1; a < s1.waypoints.size(); ++a) {
          for (size_t b = 1; b < s2.waypoints.size(); ++b) {
            md = std::min(md, segmentSegmentDistance(
                                  s1.waypoints[a - 1], s1.waypoints[a],
                                  s2.waypoints[b - 1], s2.waypoints[b]));
          }
        }
        if (md < req) {
          if (md <= critical_overlap_eps) {
            ok = false;
            if (m_options.debug_mode) {
              m_debug_log << "[GEOM_CHECK] Spacing violation in grid C"
                          << std::get<0>(kv.first)
                          << " L" << std::get<1>(kv.first) << " ("
                          << std::get<2>(kv.first) << "," << std::get<3>(kv.first)
                          << ") between net " << netTag(s1.net_id) << " and "
                          << netTag(s2.net_id)
                          << " min_d=" << md << " req=" << req << std::endl;
            }
          } else if (m_options.debug_mode) {
            m_debug_log << "[SpacingTight] Grid C" << std::get<0>(kv.first)
                        << " L" << std::get<1>(kv.first) << " ("
                        << std::get<2>(kv.first) << "," << std::get<3>(kv.first)
                        << ") between net " << netTag(s1.net_id) << " and "
                        << netTag(s2.net_id)
                        << " min_d=" << md << " req=" << req << std::endl;
          }
        }
      }
    }

    auto &gsys = getGridSystem(chiplet_idx);
    const double via_req = static_cast<double>(
        m_db.module_dims.module(chiplet_idx).physical_params.via_radius +
        m_db.tech_params.via_segment_gap);
    std::set<int> seen_vias;
    std::vector<int> local_vias;
    for (int dr = -kGridLocalObstacleRadius; dr <= kGridLocalObstacleRadius;
         ++dr) {
      for (int dc = -kGridLocalObstacleRadius; dc <= kGridLocalObstacleRadius;
           ++dc) {
        const int nr = grid_coord.row + dr;
        const int nc = grid_coord.col + dc;
        if (!gsys.isValidGrid(layer, nr, nc)) {
          continue;
        }
        const auto &nbr_grid = gsys.getGrid(layer, nr, nc);
        for (int via_id : nbr_grid.via_ids) {
          if (seen_vias.insert(via_id).second) {
            local_vias.push_back(via_id);
          }
        }
      }
    }
    for (int seg_id : ids) {
      const auto &seg = m_segment_solution.segments[seg_id];
      if (seg.waypoints.size() < 2) {
        continue;
      }
      for (int via_id : local_vias) {
        if (via_id < 0 || via_id >= (int)m_segment_solution.vias.size()) {
          continue;
        }
        const auto &via = m_segment_solution.vias[via_id];
        if (via.net_id == seg.net_id) {
          continue;
        }
        const Point2D via_local =
            globalToGridLocal(chiplet_idx, grid_coord, via.pos);
        double md = std::numeric_limits<double>::infinity();
        for (size_t a = 1; a < seg.waypoints.size(); ++a) {
          md = std::min(md, pointSegmentDistance(via_local, seg.waypoints[a - 1],
                                                 seg.waypoints[a]));
        }
        if (md + 1e-6 >= via_req) {
          continue;
        }
        ok = false;
        if (m_options.debug_mode) {
          m_debug_log << "[GEOM_CHECK] Via clearance violation in grid C"
                      << chiplet_idx << " L"
                      << layer << " (" << grid_coord.row << ","
                      << grid_coord.col << ") net " << netTag(seg.net_id)
                      << " vs via-net " << netTag(via.net_id) << " min_d="
                      << md << " req=" << via_req << std::endl;
        }
      }
    }
  }
  if (!ok && printed_turns >= kPrintLimit) {
    std::cerr << "[GEOM_CHECK] Additional grid bend-style violations omitted."
              << std::endl;
  }
  return ok;
}

void SegmentGenerator::logChipletLevelSpacingAudit() {
  if (!m_options.debug_mode) {
    return;
  }

  struct ChipletSpacingViolation {
    int chiplet_idx = 0;
    int layer = 0;
    int net1_id = -1;
    int net2_id = -1;
    double min_distance = std::numeric_limits<double>::infinity();
    Point2D s1_p0;
    Point2D s1_p1;
    Point2D s2_p0;
    Point2D s2_p1;
  };

  const double req = static_cast<double>(m_db.tech_params.min_pitch);
  std::vector<ChipletSpacingViolation> violations;
  std::map<std::pair<int, int>, std::vector<int>> bucketed_seg_ids;

  auto addTypeToBucket = [&](SegmentType type, int chiplet_idx) {
    auto it = segments_by_type.find(type);
    if (it == segments_by_type.end()) {
      return;
    }
    for (int seg_id : it->second) {
      if (seg_id < 0 || seg_id >= (int)m_segment_solution.segments.size()) {
        continue;
      }
      const auto &seg = m_segment_solution.segments[seg_id];
      bucketed_seg_ids[{chiplet_idx, seg.layer}].push_back(seg_id);
    }
  };
  addTypeToBucket(SegmentType::CHIPLET1_LEVEL, 1);
  addTypeToBucket(SegmentType::CHIPLET2_LEVEL, 2);

  for (const auto &kv : bucketed_seg_ids) {
    const int chiplet_idx = kv.first.first;
    const int layer = kv.first.second;
    const auto &seg_ids = kv.second;
    for (size_t i = 0; i < seg_ids.size(); ++i) {
      const auto &s1 = m_segment_solution.segments[seg_ids[i]];
      if (s1.waypoints.size() < 2) {
        continue;
      }
      for (size_t j = i + 1; j < seg_ids.size(); ++j) {
        const auto &s2 = m_segment_solution.segments[seg_ids[j]];
        if (s2.net_id == s1.net_id || s2.waypoints.size() < 2) {
          continue;
        }

        double md = std::numeric_limits<double>::infinity();
        size_t best_a = 0;
        size_t best_b = 0;
        for (size_t a = 1; a < s1.waypoints.size(); ++a) {
          for (size_t b = 1; b < s2.waypoints.size(); ++b) {
            const double cur_d =
                segmentSegmentDistance(s1.waypoints[a - 1], s1.waypoints[a],
                                       s2.waypoints[b - 1], s2.waypoints[b]);
            if (cur_d < md) {
              md = cur_d;
              best_a = a;
              best_b = b;
            }
          }
        }
        if (md + 1e-6 >= req) {
          continue;
        }

        ChipletSpacingViolation violation;
        violation.chiplet_idx = chiplet_idx;
        violation.layer = layer;
        violation.net1_id = s1.net_id;
        violation.net2_id = s2.net_id;
        violation.min_distance = md;
        violation.s1_p0 = s1.waypoints[best_a - 1];
        violation.s1_p1 = s1.waypoints[best_a];
        violation.s2_p0 = s2.waypoints[best_b - 1];
        violation.s2_p1 = s2.waypoints[best_b];
        violations.push_back(violation);
      }
    }
  }

  if (violations.empty()) {
    m_debug_log << "[CHIPLET_GEOM] No chiplet-level spacing violations."
                << std::endl;
    return;
  }

  std::sort(violations.begin(), violations.end(),
            [&](const ChipletSpacingViolation &lhs,
                const ChipletSpacingViolation &rhs) {
              const double lhs_shortage = req - lhs.min_distance;
              const double rhs_shortage = req - rhs.min_distance;
              if (std::abs(lhs_shortage - rhs_shortage) > 1e-6) {
                return lhs_shortage > rhs_shortage;
              }
              if (lhs.chiplet_idx != rhs.chiplet_idx) {
                return lhs.chiplet_idx < rhs.chiplet_idx;
              }
              if (lhs.layer != rhs.layer) {
                return lhs.layer < rhs.layer;
              }
              if (lhs.net1_id != rhs.net1_id) {
                return lhs.net1_id < rhs.net1_id;
              }
              return lhs.net2_id < rhs.net2_id;
            });

  constexpr size_t kPrintLimit = 16;
  m_debug_log << "[CHIPLET_GEOM] Found " << violations.size()
              << " chiplet-level spacing violations." << std::endl;
  for (size_t i = 0; i < std::min(kPrintLimit, violations.size()); ++i) {
    const auto &violation = violations[i];
    m_debug_log << "[CHIPLET_GEOM] C" << violation.chiplet_idx << " L"
                << violation.layer << " nets " << violation.net1_id << "("
                << m_db.getNetDebugLabel(violation.net1_id) << ") vs "
                << violation.net2_id << "("
                << m_db.getNetDebugLabel(violation.net2_id) << ") min_d="
                << violation.min_distance << " req=" << req << " seg1=("
                << violation.s1_p0.x << "," << violation.s1_p0.y << ")->("
                << violation.s1_p1.x << "," << violation.s1_p1.y
                << ") seg2=(" << violation.s2_p0.x << ","
                << violation.s2_p0.y << ")->(" << violation.s2_p1.x << ","
                << violation.s2_p1.y << ")" << std::endl;
  }
  if (violations.size() > kPrintLimit) {
    m_debug_log << "[CHIPLET_GEOM] Additional chiplet-level spacing violations "
                   "omitted."
                << std::endl;
  }
}

bool SegmentGenerator::repairChipletStitchGeometry() {
  const int min_straight_len = std::max(1, m_db.tech_params.min_pitch / 2);
  const int stitch_repair_axis_len = std::max(1, m_db.tech_params.min_pitch);
  const double min_pitch = static_cast<double>(m_db.tech_params.min_pitch);

  auto buildCandidateWaypoints = [&](const std::vector<Point2D> &base,
                                     size_t pattern_idx,
                                     const Point2D &cross) {
    std::vector<Point2D> candidate;
    candidate.reserve(base.size());
    candidate.insert(candidate.end(), base.begin(), base.begin() + pattern_idx);
    pushUniqueWaypoint(candidate, base[pattern_idx]);
    pushUniqueWaypoint(candidate, cross);
    pushUniqueWaypoint(candidate, base[pattern_idx + 3]);
    candidate.insert(candidate.end(), base.begin() + pattern_idx + 4,
                     base.end());
    return simplifySegmentPath(candidate);
  };

  auto shareEndpoint = [](const PathSegmentView &lhs, const PathSegmentView &rhs) {
    return lhs.a == rhs.a || lhs.a == rhs.b || lhs.b == rhs.a ||
           lhs.b == rhs.b;
  };

  auto collectAddedSegments =
      [&](const std::vector<Point2D> &before,
          const std::vector<Point2D> &after) -> std::vector<PathSegmentView> {
    std::map<NormalizedSegmentKey, int> before_counts;
    for (const auto &seg : collectPathSegments(before)) {
      ++before_counts[makeNormalizedSegmentKey(seg.a, seg.b)];
    }

    std::vector<PathSegmentView> added;
    for (const auto &seg : collectPathSegments(after)) {
      auto &count = before_counts[makeNormalizedSegmentKey(seg.a, seg.b)];
      if (count > 0) {
        --count;
        continue;
      }
      added.push_back(seg);
    }
    return added;
  };

  auto validateCandidate =
      [&](const SegmentInfo &current, const std::vector<Point2D> &candidate,
          const std::vector<PathSegmentView> &added_segments, int chiplet_idx,
          int layer, const std::vector<int> &bucket_ids, int current_seg_id) {
        if (candidate.size() < 2 || added_segments.empty()) {
          return false;
        }

        const ModuleContext &module_ctx = m_db.module_dims.module(chiplet_idx);
        for (const Point2D &pt : candidate) {
          if (!pointInsideBoxInclusive(pt, module_ctx.bounding_box)) {
            return false;
          }
        }

        const std::vector<PathSegmentView> candidate_segments =
            collectPathSegments(candidate);
        if (candidate_segments.empty()) {
          return false;
        }
        for (const auto &seg : candidate_segments) {
          if (!isAxisSegment(seg.a, seg.b) && !isDiag45Segment(seg.a, seg.b)) {
            return false;
          }
        }

        SegmentInfo candidate_probe = current;
        candidate_probe.waypoints = candidate;
        if (collectTurnStyleViolations(candidate_probe).size() >
            collectTurnStyleViolations(current).size()) {
          return false;
        }
        if (collectShortAxisStubViolations(candidate_probe, min_straight_len)
                .size() >
            collectShortAxisStubViolations(current, min_straight_len).size()) {
          return false;
        }

        for (const auto &added : added_segments) {
          for (const auto &cand_seg : candidate_segments) {
            if (added.index == cand_seg.index && added.a == cand_seg.a &&
                added.b == cand_seg.b) {
              continue;
            }
            const SegmentIntersectionKind inter = classifySegmentIntersection(
                added.a, added.b, cand_seg.a, cand_seg.b);
            if (inter == SegmentIntersectionKind::NONE) {
              continue;
            }
            const bool adjacent =
                std::llabs(static_cast<long long>(added.index) -
                           static_cast<long long>(cand_seg.index)) == 1;
            if (adjacent && shareEndpoint(added, cand_seg) &&
                inter == SegmentIntersectionKind::TOUCH) {
              continue;
            }
            return false;
          }
        }

        for (int seg_id : bucket_ids) {
          if (seg_id == current_seg_id || seg_id < 0 ||
              seg_id >= (int)m_segment_solution.segments.size()) {
            continue;
          }
          const auto &other = m_segment_solution.segments[seg_id];
          if (other.net_id == current.net_id || other.waypoints.size() < 2) {
            continue;
          }
          const std::vector<PathSegmentView> other_segments =
              collectPathSegments(other.waypoints);
          for (const auto &added : added_segments) {
            for (const auto &other_seg : other_segments) {
              if (classifySegmentIntersection(added.a, added.b, other_seg.a,
                                              other_seg.b) !=
                  SegmentIntersectionKind::NONE) {
                return false;
              }
              const double md = segmentSegmentDistance(added.a, added.b,
                                                       other_seg.a, other_seg.b);
              if (md + 1e-6 < min_pitch) {
                return false;
              }
            }
          }
        }

        const auto via_it = layer_vias.find(layer);
        if (via_it == layer_vias.end()) {
          return true;
        }
        for (const auto &added : added_segments) {
          for (int via_id : via_it->second) {
            if (via_id < 0 || via_id >= (int)m_segment_solution.vias.size()) {
              continue;
            }
            const auto &via = m_segment_solution.vias[via_id];
            if (via.net_id == current.net_id || via.chiplet_idx != chiplet_idx) {
              continue;
            }
            const double via_req = static_cast<double>(
                m_db.module_dims.module(via.chiplet_idx).physical_params
                    .via_radius +
                m_db.tech_params.via_segment_gap);
            const double md =
                pointSegmentDistance(via.pos, added.a, added.b);
            if (md + 1e-6 < via_req) {
              return false;
            }
          }
        }
        return true;
      };

  auto repairBucket = [&](SegmentType type, int chiplet_idx) {
    auto type_it = segments_by_type.find(type);
    if (type_it == segments_by_type.end()) {
      return;
    }

    std::map<int, std::vector<int>> layer_to_seg_ids;
    for (int seg_id : type_it->second) {
      if (seg_id < 0 || seg_id >= (int)m_segment_solution.segments.size()) {
        continue;
      }
      const auto &seg = m_segment_solution.segments[seg_id];
      layer_to_seg_ids[seg.layer].push_back(seg_id);
    }

    for (const auto &kv : layer_to_seg_ids) {
      const int layer = kv.first;
      const auto &bucket_ids = kv.second;
      int layer_rewrites = 0;
      for (int seg_id : bucket_ids) {
        if (seg_id < 0 || seg_id >= (int)m_segment_solution.segments.size()) {
          continue;
        }
        auto &seg = m_segment_solution.segments[seg_id];
        if (seg.waypoints.size() < 5) {
          continue;
        }

        size_t pattern_idx = 0;
        while (pattern_idx + 3 < seg.waypoints.size()) {
          const std::vector<Point2D> current_waypoints = seg.waypoints;
          if (pattern_idx + 3 >= current_waypoints.size()) {
            break;
          }

          const Point2D &p0 = current_waypoints[pattern_idx];
          const Point2D &p1 = current_waypoints[pattern_idx + 1];
          const Point2D &p2 = current_waypoints[pattern_idx + 2];
          const Point2D &p3 = current_waypoints[pattern_idx + 3];
          if (!isDiag45Segment(p0, p1) || !isAxisSegment(p1, p2) ||
              !isDiag45Segment(p2, p3) ||
              diagSlopeSign(p0, p1) != diagSlopeSign(p2, p3)) {
            ++pattern_idx;
            continue;
          }

          const int axis_len = primitiveLength(p1, p2);
          // This pass runs after chiplet-level dedup/simplify. At this stage
          // the redundant seam witness is the top-level `min_pitch` axis,
          // not the already-halved grid-local `min_straight_len`.
          if (axis_len != stitch_repair_axis_len) {
            ++pattern_idx;
            continue;
          }

          const int diag1_len = diagProjectionLength(p0, p1);
          const int diag2_len = diagProjectionLength(p2, p3);
          std::vector<bool> attempts;
          if (diag1_len <= diag2_len) {
            attempts.push_back(true);
          }
          if (diag2_len <= diag1_len || attempts.empty()) {
            attempts.push_back(false);
          }
          if (attempts.size() == 1) {
            attempts.push_back(!attempts.front());
          }

          bool accepted = false;
          std::vector<Point2D> accepted_waypoints;
          const char *accepted_side = "";

          for (bool use_left_short : attempts) {
            if ((use_left_short && pattern_idx == 0) ||
                (!use_left_short &&
                 pattern_idx + 4 >= current_waypoints.size())) {
              continue;
            }

            Point2D cross;
            if (use_left_short) {
              const Point2D &prev = current_waypoints[pattern_idx - 1];
              if (!computeInfiniteLineIntersection(prev, p0, p2, p3, cross)) {
                continue;
              }
              if (!pointOnRay(p0, static_cast<long long>(p0.x) - prev.x,
                              static_cast<long long>(p0.y) - prev.y, cross) ||
                  !pointOnRay(p3, static_cast<long long>(p2.x) - p3.x,
                              static_cast<long long>(p2.y) - p3.y, cross)) {
                continue;
              }
            } else {
              const Point2D &next = current_waypoints[pattern_idx + 4];
              if (!computeInfiniteLineIntersection(p0, p1, p3, next, cross)) {
                continue;
              }
              if (!pointOnRay(p0, static_cast<long long>(p1.x) - p0.x,
                              static_cast<long long>(p1.y) - p0.y, cross) ||
                  !pointOnRay(p3, static_cast<long long>(p3.x) - next.x,
                              static_cast<long long>(p3.y) - next.y, cross)) {
                continue;
              }
            }

            const std::vector<Point2D> candidate_waypoints =
                buildCandidateWaypoints(current_waypoints, pattern_idx, cross);
            if (candidate_waypoints == current_waypoints) {
              continue;
            }

            const std::vector<PathSegmentView> added_segments =
                collectAddedSegments(current_waypoints, candidate_waypoints);
            if (!validateCandidate(seg, candidate_waypoints, added_segments,
                                   chiplet_idx, layer, bucket_ids, seg_id)) {
              continue;
            }

            accepted = true;
            accepted_waypoints = candidate_waypoints;
            accepted_side = use_left_short ? "left_short" : "right_short";
            break;
          }

          if (!accepted) {
            ++pattern_idx;
            continue;
          }

          if (m_options.debug_mode) {
            m_debug_log << "[CHIPLET_REPAIR] C" << chiplet_idx << " L" << layer
                        << " net=" << seg.net_id << " idx=" << pattern_idx
                        << " side=" << accepted_side
                        << " before=" << formatWaypoints(current_waypoints)
                        << " after=" << formatWaypoints(accepted_waypoints)
                        << std::endl;
          }

          seg.waypoints = accepted_waypoints;
          if (!seg.waypoints.empty()) {
            seg.start_point.position = seg.waypoints.front();
            seg.end_point.position = seg.waypoints.back();
          }
          ++layer_rewrites;
          pattern_idx = (pattern_idx >= 2) ? (pattern_idx - 2) : 0;
        }
      }

      if (m_options.debug_mode && layer_rewrites > 0) {
        m_debug_log << "[CHIPLET_REPAIR] C" << chiplet_idx << " L" << layer
                    << " rewrites=" << layer_rewrites << std::endl;
      }
    }
  };

  repairBucket(SegmentType::CHIPLET1_LEVEL, 1);
  repairBucket(SegmentType::CHIPLET2_LEVEL, 2);
  return true;
}

bool SegmentGenerator::repairCompleteRouteGeometry() {
  return true;
}
bool SegmentGenerator::runCompleteRouteGeometryCheck() {
  const double req = static_cast<double>(m_db.tech_params.min_pitch);
  const int min_straight_len = std::max(1, m_db.tech_params.min_pitch / 2);
  bool ok = true;

  auto netTag = [&](int net_id) {
    std::ostringstream oss;
    oss << net_id << "(" << m_db.getNetDebugLabel(net_id) << ")";
    return oss.str();
  };

  auto segmentTag = [&](const SegmentInfo &seg) {
    std::ostringstream oss;
    oss << "seg_type=" << static_cast<int>(seg.segment_type) << " c"
        << seg.chiplet_idx << " g(" << seg.grid_pos.row << ","
        << seg.grid_pos.col << ")";
    if (seg.segment_type == SegmentType::GRID_LEVEL) {
      const NetPathTypeInGrid path_type =
          getNetPathTypeInGrid(seg.net_id, seg.chiplet_idx, seg.grid_pos);
      oss << " path=" << static_cast<int>(path_type);
    }
    return oss.str();
  };

  auto seg_it = segments_by_type.find(SegmentType::COMPLETE_LEVEL);
  if (seg_it == segments_by_type.end()) {
    return true;
  }

  std::map<int, std::vector<int>> layer_to_seg_ids;
  for (int seg_id : seg_it->second) {
    const auto &seg = m_segment_solution.segments[seg_id];
    layer_to_seg_ids[seg.layer].push_back(seg_id);
  }

  int printed = 0;
  constexpr int kPrintLimit = 16;
  for (const auto &kv : layer_to_seg_ids) {
    const int layer = kv.first;
    const auto &ids = kv.second;
    for (int seg_id : ids) {
      const auto &seg = m_segment_solution.segments[seg_id];
      const auto violations = collectTurnStyleViolations(seg);
      for (const auto &violation : violations) {
        ok = false;
        const Point2D &pt = seg.waypoints[violation.waypoint_idx];
        if (printed < kPrintLimit) {
          std::cerr << "[GEOM_CHECK] Complete-route bend-style violation on layer "
                    << layer << " net " << netTag(seg.net_id) << " waypoint=("
                    << pt.x << "," << pt.y << ")";
          if (violation.illegal_direction) {
            std::cerr << " illegal_segment_direction";
          } else {
            std::cerr << " angle=" << violation.angle_deg
                      << " target=" << kRouteTurnTargetDeg;
          }
          std::cerr << " " << segmentTag(seg) << std::endl;
          ++printed;
        }
        if (m_options.debug_mode) {
          m_debug_log << "[GEOM_CHECK] Complete-route bend-style violation on layer "
                      << layer << " net " << netTag(seg.net_id) << " waypoint=("
                      << pt.x << "," << pt.y << ")";
          if (violation.illegal_direction) {
            m_debug_log << " illegal_segment_direction";
          } else {
            m_debug_log << " angle=" << violation.angle_deg
                        << " target=" << kRouteTurnTargetDeg;
          }
          m_debug_log << " " << segmentTag(seg) << std::endl;
        }
      }
      const auto short_violations =
          collectShortAxisStubViolations(seg, min_straight_len);
      for (const auto &violation : short_violations) {
        ok = false;
        const Point2D &p0 = seg.waypoints[violation.waypoint_idx];
        const Point2D &p1 = seg.waypoints[violation.waypoint_idx + 1];
        if (printed < kPrintLimit) {
          std::cerr << "[GEOM_CHECK] Complete-route short-axis-stub violation on layer "
                    << layer << " net " << netTag(seg.net_id) << " segment=("
                    << p0.x << "," << p0.y << ")->(" << p1.x << "," << p1.y
                    << ") len=" << violation.length
                    << " req=" << violation.required << " " << segmentTag(seg)
                    << std::endl;
          ++printed;
        }
        if (m_options.debug_mode) {
          m_debug_log
              << "[GEOM_CHECK] Complete-route short-axis-stub violation on layer "
              << layer << " net " << netTag(seg.net_id) << " segment=(" << p0.x
              << "," << p0.y << ")->(" << p1.x << "," << p1.y << ") len="
              << violation.length << " req=" << violation.required << " "
              << segmentTag(seg) << std::endl;
        }
      }
    }
    for (size_t i = 0; i < ids.size(); ++i) {
      for (size_t j = i + 1; j < ids.size(); ++j) {
        const auto &s1 = m_segment_solution.segments[ids[i]];
        const auto &s2 = m_segment_solution.segments[ids[j]];
        if (s1.net_id == s2.net_id || s1.waypoints.size() < 2 ||
            s2.waypoints.size() < 2) {
          continue;
        }

        double md = std::numeric_limits<double>::infinity();
        size_t best_a = 0;
        size_t best_b = 0;
        for (size_t a = 1; a < s1.waypoints.size(); ++a) {
          for (size_t b = 1; b < s2.waypoints.size(); ++b) {
            const double cur_d =
                segmentSegmentDistance(s1.waypoints[a - 1], s1.waypoints[a],
                                       s2.waypoints[b - 1], s2.waypoints[b]);
            if (cur_d < md) {
              md = cur_d;
              best_a = a;
              best_b = b;
            }
          }
        }

        if (md + 1e-6 >= req) {
          continue;
        }

        ok = false;
        if (printed < kPrintLimit) {
          std::cerr << "[GEOM_CHECK] Complete-route spacing violation on layer "
                    << layer << " between net " << netTag(s1.net_id)
                    << " and net " << netTag(s2.net_id) << " min_d=" << md
                    << " req=" << req;
          if (best_a > 0 && best_b > 0 && best_a < s1.waypoints.size() &&
              best_b < s2.waypoints.size()) {
            std::cerr << " seg1=(" << s1.waypoints[best_a - 1].x << ","
                      << s1.waypoints[best_a - 1].y << ")->("
                      << s1.waypoints[best_a].x << ","
                      << s1.waypoints[best_a].y << ")"
                      << " seg2=(" << s2.waypoints[best_b - 1].x << ","
                      << s2.waypoints[best_b - 1].y << ")->("
                      << s2.waypoints[best_b].x << ","
                      << s2.waypoints[best_b].y << ")";
          }
          std::cerr << std::endl;
          ++printed;
        }
        if (m_options.debug_mode) {
          m_debug_log << "[GEOM_CHECK] Complete-route spacing violation on layer "
                      << layer << " between net " << netTag(s1.net_id)
                      << " and net " << netTag(s2.net_id) << " min_d=" << md
                      << " req=" << req
                      << std::endl;
        }
      }
    }

    auto via_it = layer_vias.find(layer);
    if (via_it == layer_vias.end()) {
      continue;
    }
    for (int seg_id : ids) {
      const auto &seg = m_segment_solution.segments[seg_id];
      if (seg.waypoints.size() < 2) {
        continue;
      }
      for (int via_id : via_it->second) {
        if (via_id < 0 || via_id >= (int)m_segment_solution.vias.size()) {
          continue;
        }
        const auto &via = m_segment_solution.vias[via_id];
        if (via.net_id == seg.net_id) {
          continue;
        }
        const double via_req = static_cast<double>(
            m_db.module_dims.module(via.chiplet_idx).physical_params.via_radius +
            m_db.tech_params.via_segment_gap);
        double md = std::numeric_limits<double>::infinity();
        size_t best_seg_idx = 0;
        for (size_t a = 1; a < seg.waypoints.size(); ++a) {
          const double cur_d = pointSegmentDistance(via.pos, seg.waypoints[a - 1],
                                                    seg.waypoints[a]);
          if (cur_d < md) {
            md = cur_d;
            best_seg_idx = a;
          }
        }
        if (md + 1e-6 >= via_req) {
          continue;
        }

        ok = false;
        if (printed < kPrintLimit) {
          std::cerr << "[GEOM_CHECK] Complete-route via clearance violation on layer "
                    << layer << " between net " << netTag(seg.net_id)
                    << " and via-net " << netTag(via.net_id) << " min_d=" << md
                    << " req=" << via_req;
          if (best_seg_idx > 0 && best_seg_idx < seg.waypoints.size()) {
            std::cerr << " seg=(" << seg.waypoints[best_seg_idx - 1].x << ","
                      << seg.waypoints[best_seg_idx - 1].y << ")->("
                      << seg.waypoints[best_seg_idx].x << ","
                      << seg.waypoints[best_seg_idx].y << ")"
                      << " via=(" << via.pos.x << "," << via.pos.y << ") "
                      << segmentTag(seg);
          }
          std::cerr << std::endl;
          ++printed;
        }
        if (m_options.debug_mode) {
          m_debug_log << "[GEOM_CHECK] Complete-route via clearance violation on layer "
                      << layer << " between net " << netTag(seg.net_id)
                      << " and via-net " << netTag(via.net_id) << " min_d=" << md
                      << " req=" << via_req << std::endl;
        }
      }
    }
  }

  if (!ok && printed >= kPrintLimit) {
    std::cerr << "[GEOM_CHECK] Additional complete-route spacing violations omitted."
              << std::endl;
  }
  return ok;
}


bool SegmentGenerator::buildAndOptimizeGridSegments(
    const CoordinateSolver &coordinate_solver) {
  if (!buildInitialGridSegments(coordinate_solver)) {
    return false;
  }

  const bool geom_ok = runFinalGeometryCheck();
  if (!geom_ok) {
    std::cerr << "[WARNING] Final grid-level geometry check after MILP detailed "
                 "routing reports violations."
              << std::endl;
  }
  return true;
}

// ========== DATA ACCESS APIS ==========

ChipletGridSystem &SegmentGenerator::getGridSystem(int chiplet_idx) {
  return (chiplet_idx == 1) ? grid_system_1 : grid_system_2;
}

const ChipletGridSystem &
SegmentGenerator::getGridSystem(int chiplet_idx) const {
  return (chiplet_idx == 1) ? grid_system_1 : grid_system_2;
}

std::vector<std::pair<int, int>>
SegmentGenerator::getRoutedNetsWithLayers() const {
  std::vector<std::pair<int, int>> routed_nets;

  // Get the actual solution from the ILP solver
  const auto &solution = m_solver.getSolution();

  if (!solution.assignments.empty()) {
    // Use the actual ILP solution
    for (const auto &assignment : solution.assignments) {
      routed_nets.emplace_back(assignment.net_id, assignment.layer);
    }
  } else {
    // Fallback: assume all nets are routed on layer 0
    // This handles the case where ILP solver hasn't run yet
    for (const auto &net : m_db.nets) {
      routed_nets.emplace_back(net.id, 0);
    }
  }

  return routed_nets;
}

// === [NEW] PHASE 2.5: GLOBAL ANALYSIS IMPLEMENTATION ===

// [NEW] Implementation of the public driver for global analysis
bool SegmentGenerator::runGlobalAnalysis() {
  std::cout << "\n--- Phase 2.5: Running Global Coupling Analysis ---"
            << std::endl;

  // First, ensure all net edge paths are determined and cached.
  const auto &assignments = m_solver.getSolution().assignments;
  for (const auto &assignment : assignments) {
    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      // This will compute and cache the edge path if not already present
      determineNetEdgePath(assignment.net_id, chiplet_idx, assignment.layer);
    }
  }

  if (!identifyStronglyCoupledNets()) {
    std::cerr << "[ERROR] Failed to identify strongly coupled nets."
              << std::endl;
    return false;
  }

  if (!calculateParallelLengths()) {
    std::cerr << "[ERROR] Failed to calculate parallel lengths." << std::endl;
    return false;
  }

  std::cout
      << "[SegmentGenerator] Global coupling analysis completed successfully."
      << std::endl;
  return true;
}

// [NEW] Implementation of the helper function to determine a net's edge path
std::vector<GridEdgeCoord>
SegmentGenerator::determineNetEdgePath(int net_id, int chiplet_idx, int layer) {
  // Check cache first
  if (net_edge_paths[chiplet_idx][layer].count(net_id)) {
    return net_edge_paths[chiplet_idx][layer][net_id];
  }

  std::vector<GridEdgeCoord> edge_path;
  const auto *grid_path = getNetGridPath(net_id, chiplet_idx, layer);

  if (!grid_path || grid_path->empty()) {
    // No usable grid path, so no edges are traversed.
    // Keep cache semantics stable to avoid repeated lookups.
    net_edge_paths[chiplet_idx][layer][net_id] = edge_path;
    return edge_path;
  }

  // add the edge where net via is located to edge_path
  const GridCoord &first_grid = (*grid_path)[0];
  NetPathTypeInGrid path_type =
      getNetPathTypeInGrid(net_id, chiplet_idx, first_grid);
  auto append_edge = [&](const GridEdgeCoord &coord) {
    if (edge_path.empty() || !(edge_path.back() == coord)) {
      edge_path.push_back(coord);
    }
  };
  auto append_terminal_edge = [&](const GridCoord &grid_coord,
                                  NetPathTypeInGrid terminal_path_type) {
    switch (terminal_path_type) {
    case NetPathTypeInGrid::U_TO_D:
    case NetPathTypeInGrid::UL_TO_D:
    case NetPathTypeInGrid::UR_TO_D:
    case NetPathTypeInGrid::L_TO_D:
    case NetPathTypeInGrid::R_TO_D:
      append_edge(GridEdgeCoord(grid_coord.row, grid_coord.col,
                                GridEdgeType::HORIZONTAL, layer));
      break;
    case NetPathTypeInGrid::L_TO_R:
    case NetPathTypeInGrid::UL_TO_R:
      append_edge(GridEdgeCoord(grid_coord.row, grid_coord.col + 1,
                                GridEdgeType::VERTICAL, layer));
      break;
    case NetPathTypeInGrid::R_TO_L:
    case NetPathTypeInGrid::UR_TO_L:
      append_edge(GridEdgeCoord(grid_coord.row, grid_coord.col,
                                GridEdgeType::VERTICAL, layer));
      break;
    default:
      break;
    }
  };
  switch (path_type) {
  case NetPathTypeInGrid::UL_TO_D:
  case NetPathTypeInGrid::UR_TO_D:
    append_edge(GridEdgeCoord(first_grid.row + 1, first_grid.col,
                              GridEdgeType::HORIZONTAL, layer));
    if (grid_path->size() == 1) {
      append_terminal_edge(first_grid, path_type);
      return edge_path;
    }
    break;
  default:
    // not considered yet
    break;
  }

  for (size_t i = 0; i < grid_path->size() - 1; ++i) {
    const GridCoord &from = (*grid_path)[i];
    const GridCoord &to = (*grid_path)[i + 1];
    const bool is_last_step = (i == grid_path->size() - 2);

    if (to.col > from.col) { // Moved right
      append_edge(GridEdgeCoord(from.row, from.col + 1, GridEdgeType::VERTICAL,
                                layer));
      if (is_last_step) {
        append_terminal_edge(to, getNetPathTypeInGrid(net_id, chiplet_idx, to));
      }
    } else if (to.col < from.col) { // Moved left
      append_edge(
          GridEdgeCoord(from.row, from.col, GridEdgeType::VERTICAL, layer));
      if (is_last_step) {
        append_terminal_edge(to, getNetPathTypeInGrid(net_id, chiplet_idx, to));
      }
    } else if (to.row < from.row) { // Moved down
      append_edge(
          GridEdgeCoord(from.row, from.col, GridEdgeType::HORIZONTAL, layer));
      if (is_last_step) {
        append_terminal_edge(to, getNetPathTypeInGrid(net_id, chiplet_idx, to));
      }
    } else if (to.row > from.row) { // Moved up
      append_edge(GridEdgeCoord(from.row + 1, from.col,
                                GridEdgeType::HORIZONTAL, layer));
      if (is_last_step) {
        append_terminal_edge(to, getNetPathTypeInGrid(net_id, chiplet_idx, to));
      }
    }
  }

  // Cache the result
  net_edge_paths[chiplet_idx][layer][net_id] = edge_path;
  return edge_path;
}

// [NEW] Implementation of the helper to find adjacent nets on an edge
void SegmentGenerator::findAdjacentNetsOnEdge(
    const GridEdge *edge, int net_id,
    std::pair<int, int> &adjacent_nets) const {
  adjacent_nets = {-1, -1}; // {left/up neighbor, right/down neighbor}
  if (!edge)
    return;

  const auto *ordered_nets = getOrderedNetsOnEdge(edge);
  if (!ordered_nets || ordered_nets->net_ids.size() < 2) {
    return;
  }

  const auto &nets = ordered_nets->net_ids;
  for (size_t i = 0; i < nets.size(); ++i) {
    if (nets[i] == net_id) {
      if (i > 0) {
        adjacent_nets.first = nets[i - 1]; // Left/Up neighbor
      }
      if (i < nets.size() - 1) {
        adjacent_nets.second = nets[i + 1]; // Right/Down neighbor
      }
      return;
    }
  }
}

// [NEW] Implementation of strong coupling identification
bool SegmentGenerator::identifyStronglyCoupledNets() {
  std::cout << "[SegmentGenerator] Identifying strongly coupled nets..."
            << std::endl;
  m_strong_coupling_pairs.clear();
  m_area_coupling_info.clear();

  const auto &assignments = m_solver.getSolution().assignments;

  for (const auto &assignment : assignments) {
    int net_id = assignment.net_id;
    int layer = assignment.layer;

    for (int chiplet_idx = 1; chiplet_idx <= 2; ++chiplet_idx) {
      // This map will store counts of adjacencies for net_id with other nets
      // Key: other_net_id, Value: {internal_adj_count, cross_adj_count}
      std::map<int, std::pair<int, int>> adjacency_counts;
      // [NEW] Also store the edges where adjacency occurs
      std::map<int, std::pair<std::vector<GridEdgeCoord>,
                              std::vector<GridEdgeCoord>>>
          adjacency_edges;

      const auto &edge_path = determineNetEdgePath(net_id, chiplet_idx, layer);
      auto &edge_system = getGridEdgeSystem(chiplet_idx);

      for (size_t i = 0; i < edge_path.size(); ++i) {
        const auto &edge_coord = edge_path[i];
        GridEdge *current_edge = edge_system.getEdge(edge_coord);
        if (!current_edge)
          continue;

        // 1. Check for "edge-internal" adjacency
        std::pair<int, int> internal_neighbors;
        findAdjacentNetsOnEdge(current_edge, net_id, internal_neighbors);
        if (internal_neighbors.first != -1) {
          adjacency_counts[internal_neighbors.first].first++;
          adjacency_edges[internal_neighbors.first].first.push_back(edge_coord);
        }
        if (internal_neighbors.second != -1) {
          adjacency_counts[internal_neighbors.second].first++;
          adjacency_edges[internal_neighbors.second].first.push_back(
              edge_coord);
        }

        // 2. Check for "cross-edge" adjacency at shared endpoints.
        // Keep the same producer/consumer pairing semantics as coordinate
        // endpoint constraints:
        //   - current.start (front) <-> prev.end (adj.back)
        //   - current.end   (back)  <-> next.start (adj.front)
        const auto *ordered_nets = getOrderedNetsOnEdge(current_edge);
        if (!ordered_nets || ordered_nets->net_ids.empty()) {
          continue;
        }

        auto add_cross_edge_neighbor = [&](bool is_start_endpoint) {
          int endpoint_net = is_start_endpoint ? ordered_nets->net_ids.front()
                                               : ordered_nets->net_ids.back();
          if (endpoint_net != net_id) {
            return;
          }

          GridEdge *adjacent_edge = is_start_endpoint
                                        ? edge_system.getLeftAdjacentEdge(
                                              current_edge)
                                        : edge_system.getRightAdjacentEdge(
                                              current_edge);
          if (!adjacent_edge) {
            return;
          }
          const auto *adjacent_nets = getOrderedNetsOnEdge(adjacent_edge);
          if (!adjacent_nets || adjacent_nets->net_ids.empty()) {
            return;
          }

          int neighbor_id = is_start_endpoint ? adjacent_nets->net_ids.back()
                                              : adjacent_nets->net_ids.front();
          if (neighbor_id == net_id) {
            return;
          }

          adjacency_counts[neighbor_id].second++;
          adjacency_edges[neighbor_id].second.push_back(edge_coord);
        };

        add_cross_edge_neighbor(true);
        add_cross_edge_neighbor(false);
      }

      // Now, check the counts to determine strong coupling
      for (const auto &pair : adjacency_counts) {
        int other_net_id = pair.first;
        int internal_count = pair.second.first;
        int cross_count = pair.second.second;

        if (internal_count <= 0 && cross_count <= 0) {
          continue;
        }
        // To avoid duplicates, only add if net_id < other_net_id
        if (net_id >= other_net_id) {
          continue;
        }

        StrongCouplingPair scp;
        scp.net1_id = net_id;
        scp.net2_id = other_net_id;
        scp.chiplet_idx = chiplet_idx;

        // Store the edges where coupling was detected
        const auto &edges = adjacency_edges[other_net_id];
        auto promote_coupling_type = [](CouplingType &current,
                                        CouplingType candidate) {
          // EDGE_ADJACENT carries stronger boundary/via implications.
          if (candidate == CouplingType::EDGE_ADJACENT ||
              current == CouplingType::NONE) {
            current = candidate;
          }
        };

        auto append_coupled_edges = [&](const std::vector<GridEdgeCoord> &src,
                                        CouplingType coupling_type) {
          std::set<GridEdgeCoord> unique_edges(src.begin(), src.end());
          for (const auto &edge_coord : unique_edges) {
            GridEdge *edge = edge_system.getEdge(edge_coord);
            if (!edge) {
              continue;
            }
            if (edge->isHorizontal()) {
              scp.coupled_horizontal_edges.push_back(edge_coord);
              promote_coupling_type(scp.type_vertical_path, coupling_type);
            } else if (edge->isVertical()) {
              scp.coupled_vertical_edges.push_back(edge_coord);
              promote_coupling_type(scp.type_horizontal_path, coupling_type);
            }
          }
        };

        if (internal_count > 0) {
          append_coupled_edges(edges.first, CouplingType::EDGE_INTERNAL);
        }
        if (cross_count > 0) {
          append_coupled_edges(edges.second, CouplingType::EDGE_ADJACENT);
        }

        if (!scp.coupled_horizontal_edges.empty() ||
            !scp.coupled_vertical_edges.empty()) {
          m_strong_coupling_pairs[net_id].push_back(scp);
          m_strong_coupling_pairs[other_net_id].push_back(scp);
        }
      }
    }
  }

  if (m_options.debug_mode) {
    int total_pairs = 0;
    for (const auto &entry : m_strong_coupling_pairs)
      total_pairs += entry.second.size();
    m_debug_log << "[Debug] Identified " << total_pairs / 2
                << " unique strong coupling pairs." << std::endl;
  }
  return true;
}

// [NEW] Implementation of parallel length calculation
bool SegmentGenerator::calculateParallelLengths() {
  std::cout << "[SegmentGenerator] Calculating parallel lengths for strongly "
               "coupled nets..."
            << std::endl;
  m_area_coupling_info.clear();

  // 1. Calculate all chiplet-level parallel lengths
  for (auto &net_pair_list : m_strong_coupling_pairs) {
    for (auto &scp : net_pair_list.second) {
      // Ensure we only calculate once per unique pair
      if (scp.net1_id == net_pair_list.first) {
        calculateChipletParallelLength(scp);
      } else if (scp.net2_id == net_pair_list.first) {
        // directly use the result of symmetric scp
        // get the symmetric scp if it exists
        StrongCouplingPair *symmetric_scp = nullptr;
        if (m_strong_coupling_pairs.count(scp.net1_id) &&
            m_strong_coupling_pairs.at(scp.net1_id).size() > 0) {
          // find the element with net1_id == scp.net1_id
          for (auto &pair : m_strong_coupling_pairs.at(scp.net1_id)) {
            if (pair.net2_id == scp.net2_id && pair.net1_id == scp.net1_id &&
                pair.chiplet_idx == scp.chiplet_idx) {
              symmetric_scp = &pair;
              break;
            }
          }
        }
        if (symmetric_scp) {
          scp.parallel_length_horizontal =
              symmetric_scp->parallel_length_horizontal;
          scp.parallel_length_vertical =
              symmetric_scp->parallel_length_vertical;
        }
      }
    }
  }

  // 2. Calculate area coupling for all unique strong-coupling pairs.
  // Previous logic required "coupled on both chiplets + same track on both
  // sides", which misses "same-track on one side + adjacent-track on the other"
  // scenarios and underweights long practical couplings.
  std::set<std::pair<int, int>> unique_pairs;
  for (const auto &net_pair_list : m_strong_coupling_pairs) {
    for (const auto &scp : net_pair_list.second) {
      unique_pairs.insert({scp.net1_id, scp.net2_id});
    }
  }

  for (const auto &pair : unique_pairs) {
    AreaCouplingInfo aci;
    aci.net1_id = pair.first;
    aci.net2_id = pair.second;
    calculateAreaParallelLength(aci);
    if (aci.parallel_length_area > 0) {
      m_area_coupling_info.push_back(aci);
    }
  }

  if (m_options.debug_mode) {
    m_debug_log << "[Debug] Parallel length calculation complete. Found "
                << m_area_coupling_info.size() << " pairs with area coupling."
                << std::endl;
  }

  return true;
}

ChipletGridEdgeSystem &SegmentGenerator::getGridEdgeSystem(int chiplet_idx) {
  return (chiplet_idx == 1) ? edge_system_1 : edge_system_2;
}
void ChipletGridEdgeSystem::initialize(int chiplet_id, int grid_rows,
                                       int grid_cols, int layers) {
  chiplet_idx = chiplet_id;
  num_layers = layers;

  // Horizontal edges
  num_h_edge_rows = grid_rows + 1;
  num_h_edge_cols = grid_cols;

  // Vertical edges
  num_v_edge_rows = grid_rows;
  num_v_edge_cols = grid_cols + 1;

  edges.resize(layers);
  for (int layer = 0; layer < layers; ++layer) {
    edges[layer].resize(2); // 0=horizontal, 1=vertical

    // Initialize horizontal edges
    edges[layer][0].resize(num_h_edge_rows);
    for (int row = 0; row < num_h_edge_rows; ++row) {
      edges[layer][0][row].resize(num_h_edge_cols);
    }

    // Initialize vertical edges
    edges[layer][1].resize(num_v_edge_rows);
    for (int row = 0; row < num_v_edge_rows; ++row) {
      edges[layer][1][row].resize(num_v_edge_cols);
    }
  }
}
GridEdge *SegmentGenerator::getGridEdge(int chiplet_idx,
                                        const GridCoord &grid_coord,
                                        Direction direction, int layer) {
  GridInfo *grid = nullptr;
  auto &grid_system = getGridSystem(chiplet_idx);

  if (grid_system.isValidGrid(layer, grid_coord.row, grid_coord.col)) {
    grid = &grid_system.getGrid(layer, grid_coord.row, grid_coord.col);
    return grid->getAdjacentEdge(direction);
  }
  return nullptr;
}

std::pair<GridEdge *, GridEdge *>
SegmentGenerator::getAdjacentSameDirectionEdges(int chiplet_idx,
                                                const GridEdgeCoord &edge_coord,
                                                int layer) {

  auto &edge_system = getGridEdgeSystem(chiplet_idx);
  GridEdge *left_or_up = nullptr;
  GridEdge *right_or_down = nullptr;

  if (edge_coord.type == GridEdgeType::HORIZONTAL) {
    // Horizontal edge: find left and right adjacent horizontal edges
    left_or_up =
        edge_system.getHorizontalEdge(layer, edge_coord.row, edge_coord.col);
    right_or_down = edge_system.getHorizontalEdge(layer, edge_coord.row,
                                                  edge_coord.col + 1);
  } else if (edge_coord.type == GridEdgeType::VERTICAL) {
    // Vertical edge: find up and down adjacent vertical edges
    left_or_up =
        edge_system.getVerticalEdge(layer, edge_coord.row + 1, edge_coord.col);
    right_or_down =
        edge_system.getVerticalEdge(layer, edge_coord.row, edge_coord.col);
  }

  return {left_or_up, right_or_down};
}

const std::vector<int> *SegmentGenerator::getViasAtGridPoint(
    int chiplet_idx, const GridPoint &grid_point, int layer) const {
  auto chiplet_it = grid_point_vias.find(chiplet_idx);
  if (chiplet_it == grid_point_vias.end()) {
    return nullptr;
  }

  auto layer_it = chiplet_it->second.find(layer);
  if (layer_it == chiplet_it->second.end()) {
    return nullptr;
  }

  auto point_it = layer_it->second.find(grid_point);
  if (point_it != layer_it->second.end()) {
    return &point_it->second;
  }

  return nullptr;
}

std::pair<std::vector<int>, std::vector<int>>
SegmentGenerator::getEdgeEndpointVias(const GridEdge *edge, int layer) const {
  std::vector<int> start_vias, end_vias;

  if (!edge) {
    return {start_vias, end_vias};
  }

  auto endpoints = edge->getEndpoints();
  GridPoint start_point = endpoints.first;
  GridPoint end_point = endpoints.second;

  // Get vias at start point
  const auto *start_via_list =
      getViasAtGridPoint(edge->chiplet_idx, start_point, layer);
  if (start_via_list) {
    start_vias = *start_via_list;
  }

  // Get vias at end point
  const auto *end_via_list =
      getViasAtGridPoint(edge->chiplet_idx, end_point, layer);
  if (end_via_list) {
    end_vias = *end_via_list;
  }

  return {start_vias, end_vias};
}

bool SegmentGenerator::netMayUseDiagonalAtEdge(const GridEdge *edge,
                                               int net_id) const {
  if (!edge) {
    return false;
  }

  const auto &grid_system = getGridSystem(edge->chiplet_idx);
  auto considerGrid = [&](const GridCoord &grid_coord, Direction edge_dir) {
    if (!grid_system.isValidGrid(edge->layer, grid_coord.row, grid_coord.col)) {
      return false;
    }
    const NetPathTypeInGrid path_type =
        getNetPathTypeInGrid(net_id, edge->chiplet_idx, grid_coord);
    if (path_type == NetPathTypeInGrid::OTHERS) {
      return false;
    }
    return pathUsesDiagonalAtEdge(path_type, edge_dir);
  };

  if (edge->isHorizontal()) {
    if (considerGrid(edge->left_or_up_grid, Direction::DOWN) ||
        considerGrid(edge->right_or_down_grid, Direction::UP)) {
      return true;
    }
  } else {
    if (considerGrid(edge->left_or_up_grid, Direction::RIGHT) ||
        considerGrid(edge->right_or_down_grid, Direction::LEFT)) {
      return true;
    }
  }

  return false;
}

double SegmentGenerator::getForeignViaClearanceOnEdge(const GridEdge *edge,
                                                      int net_id) const {
  if (!edge) {
    return 0.0;
  }

  (void)net_id;
  const double base_clearance =
      static_cast<double>(m_db.module_dims.module(edge->chiplet_idx)
                              .physical_params.via_radius +
                          m_db.tech_params.via_segment_gap);
  return base_clearance;
}

const std::vector<int> *
SegmentGenerator::getNetsInGrid(int chiplet_idx, const GridCoord &grid_coord,
                                int layer) const {
  auto chiplet_it = grid_layer_segments.find(chiplet_idx);
  if (chiplet_it == grid_layer_segments.end()) {
    return nullptr;
  }

  auto key = std::make_pair(grid_coord, layer);
  auto it = chiplet_it->second.find(key);
  if (it != chiplet_it->second.end()) {
    return &it->second;
  }
  return nullptr;
}

const std::vector<GridCoord> *
SegmentGenerator::getNetGridPath(int net_id, int chiplet_idx, int layer) const {
  auto it_chiplet = net_grid_paths.find(chiplet_idx);
  if (it_chiplet != net_grid_paths.end()) {
    auto it_layer = it_chiplet->second.find(layer);
    if (it_layer != it_chiplet->second.end()) {
      auto it_net = it_layer->second.find(net_id);
      if (it_net != it_layer->second.end()) {
        return &it_net->second;
      }
    }
  }
  return nullptr;
}

NetPathTypeInGrid
SegmentGenerator::getNetPathTypeInGrid(int net_id, int chiplet_idx,
                                       const GridCoord &grid_coord) const {
  auto it_chiplet = net_grid_path_types.find(chiplet_idx);
  if (it_chiplet != net_grid_path_types.end()) {
    auto it_net = it_chiplet->second.find(net_id);
    if (it_net != it_chiplet->second.end()) {
      auto it_grid = it_net->second.find(grid_coord);
      if (it_grid != it_net->second.end()) {
        return it_grid->second;
      }
    }
  }
  return NetPathTypeInGrid::OTHERS; // Return default if not found
}

const std::vector<int> *SegmentGenerator::getViasForNet(int net_id) const {
  auto it = net_vias.find(net_id);
  if (it != net_vias.end()) {
    return &it->second;
  }
  return nullptr;
}

// ========== DEBUG AND VALIDATION ==========

void SegmentGenerator::printSegmentStatistics() const {
  std::cout << "\n=== Segment Generation Statistics ===" << std::endl;
  std::cout << "Total vias generated: " << m_segment_solution.vias.size()
            << std::endl;
  std::cout << "Total segments generated: "
            << m_segment_solution.segments.size() << std::endl;

  // Statistics by layer
  std::cout << "\nSegments by layer:" << std::endl;
  for (const auto &layer_entry : layer_segments) {
    std::cout << "  Layer " << layer_entry.first << ": "
              << layer_entry.second.size() << " segments" << std::endl;
  }

  // Statistics by type
  std::cout << "\nSegments by type:" << std::endl;
  for (const auto &type_entry : segments_by_type) {
    std::string type_name;
    switch (type_entry.first) {
    case SegmentType::GRID_LEVEL:
      type_name = "GRID_LEVEL";
      break;
    case SegmentType::CHIPLET1_LEVEL:
      type_name = "CHIPLET1_LEVEL";
      break;
    case SegmentType::CHIPLET2_LEVEL:
      type_name = "CHIPLET2_LEVEL";
      break;
    case SegmentType::AREA_LEVEL:
      type_name = "AREA_LEVEL";
      break;
    case SegmentType::COMPLETE_LEVEL:
      type_name = "COMPLETE_LEVEL";
      break;
    }
    std::cout << "  " << type_name << ": " << type_entry.second.size()
              << " segments" << std::endl;
  }

  // Statistics by net
  std::cout << "\nNets with segments: " << net_segments.size() << std::endl;
}

void SegmentGenerator::logGridNetInformation(int chiplet_idx, int layer) {
  if (!m_options.debug_mode) {
    return;
  }

  m_debug_log << "\n=== Grid Net Information Analysis: Chiplet " << chiplet_idx
              << " Layer " << layer << " ===" << std::endl;

  auto &grid_system = (chiplet_idx == 1) ? grid_system_1 : grid_system_2;

  for (int row = 0; row < grid_system.num_grid_rows; ++row) {
    for (int col = 0; col < grid_system.num_grid_cols; ++col) {
      if (!grid_system.isValidGrid(layer, row, col)) {
        continue;
      }

      auto &grid = grid_system.getGrid(layer, row, col);

      // Check if there are nets passing through this grid
      const auto *nets_in_grid =
          getNetsInGrid(chiplet_idx, GridCoord(row, col), layer);
      bool has_nets = (nets_in_grid && !nets_in_grid->empty());

      // Check if there are vias in this grid
      bool has_vias = !grid.via_ids.empty();

      if (!has_nets && !has_vias) {
        continue; // Skip empty grids
      }

      m_debug_log << "\n--- Grid(" << row << "," << col << ") ---" << std::endl;

      // Output Via information
      if (has_vias) {
        m_debug_log << "Vias in corners: ";
        if (grid.hasViaAtCorner(Corner::UL))
          m_debug_log << "UL ";
        if (grid.hasViaAtCorner(Corner::UR))
          m_debug_log << "UR ";
        if (grid.hasViaAtCorner(Corner::DL))
          m_debug_log << "DL ";
        if (grid.hasViaAtCorner(Corner::DR))
          m_debug_log << "DR ";
        m_debug_log << std::endl;

        m_debug_log << "Via IDs: ";
        for (int via_id : grid.via_ids) {
          if (via_id < m_segment_solution.vias.size()) {
            const auto &via = m_segment_solution.vias[via_id];
            m_debug_log << via_id << "(net" << via.net_id << ") ";
          }
        }
        m_debug_log << std::endl;
      }

      // Output passing nets and their types
      if (has_nets) {
        m_debug_log << "Nets in grid: ";
        for (int net_id : *nets_in_grid) {
          NetPathTypeInGrid path_type =
              getNetPathTypeInGrid(net_id, chiplet_idx, GridCoord(row, col));

          m_debug_log << "net" << net_id << "(";
          switch (path_type) {
          case NetPathTypeInGrid::UL_TO_R:
            m_debug_log << "UL→R";
            break;
          case NetPathTypeInGrid::UR_TO_L:
            m_debug_log << "UR→L";
            break;
          case NetPathTypeInGrid::UL_TO_D:
            m_debug_log << "UL→D";
            break;
          case NetPathTypeInGrid::UR_TO_D:
            m_debug_log << "UR→D";
            break;
          case NetPathTypeInGrid::L_TO_R:
            m_debug_log << "L→R";
            break;
          case NetPathTypeInGrid::R_TO_L:
            m_debug_log << "R→L";
            break;
          case NetPathTypeInGrid::U_TO_D:
            m_debug_log << "U→D";
            break;
          case NetPathTypeInGrid::L_TO_D:
            m_debug_log << "L→D";
            break;
          case NetPathTypeInGrid::R_TO_D:
            m_debug_log << "R→D";
            break;
          default:
            m_debug_log << "OTHER";
            break;
          }
          m_debug_log << ") ";
        }
        m_debug_log << std::endl;
      }

      // Output ordered nets on each edge
      std::vector<Direction> directions = {Direction::UP, Direction::DOWN,
                                           Direction::LEFT, Direction::RIGHT};
      std::vector<std::string> dir_names = {"UP", "DOWN", "LEFT", "RIGHT"};

      for (size_t i = 0; i < directions.size(); ++i) {
        auto &edge_nets = grid.getEdgeNets(directions[i]);
        if (!edge_nets.empty()) {
          m_debug_log << "Edge " << dir_names[i] << " nets (ordered): ";
          for (size_t j = 0; j < edge_nets.net_ids.size(); ++j) {
            m_debug_log << "net" << edge_nets.net_ids[j] << "(";

            switch (edge_nets.net_path_types[j]) {
            case NetPathTypeInGrid::UL_TO_R:
              m_debug_log << "UL→R";
              break;
            case NetPathTypeInGrid::UR_TO_L:
              m_debug_log << "UR→L";
              break;
            case NetPathTypeInGrid::UL_TO_D:
              m_debug_log << "UL→D";
              break;
            case NetPathTypeInGrid::UR_TO_D:
              m_debug_log << "UR→D";
              break;
            case NetPathTypeInGrid::L_TO_R:
              m_debug_log << "L→R";
              break;
            case NetPathTypeInGrid::R_TO_L:
              m_debug_log << "R→L";
              break;
            case NetPathTypeInGrid::U_TO_D:
              m_debug_log << "U→D";
              break;
            case NetPathTypeInGrid::L_TO_D:
              m_debug_log << "L→D";
              break;
            case NetPathTypeInGrid::R_TO_D:
              m_debug_log << "R→D";
              break;
            default:
              m_debug_log << "OTHER";
              break;
            }

            m_debug_log << ")";
            if (j < edge_nets.net_ids.size() - 1)
              m_debug_log << " → ";
          }
          m_debug_log << std::endl;
        }
      }
    }
  }

  // Net-centric information
  m_debug_log << "\n\n--- Net-centric Information ---" << std::endl;

  const auto &solution = m_solver.getSolution();
  for (const auto &assignment : solution.assignments) {
    if (assignment.layer != layer)
      continue;

    int net_id = assignment.net_id;
    const auto *path = getNetGridPath(net_id, chiplet_idx, layer);
    if (!path || path->empty()) {
      continue;
    }

    m_debug_log << "\nNet " << net_id << ":" << std::endl;

    // Vias
    m_debug_log << "  Vias on this chiplet: ";
    bool via_found = false;
    const auto *vias_for_net = getViasForNet(net_id);
    if (vias_for_net) {
      for (int via_id : *vias_for_net) {
        const auto &via = m_segment_solution.vias.at(via_id);
        if (via.chiplet_idx == chiplet_idx) {
          via_found = true;
          m_debug_log << "id=" << via_id << " @ L" << via.layer << " ("
                      << via.via_row << "," << via.via_col << ") pos("
                      << via.pos.x << "," << via.pos.y << "); ";
        }
      }
    }
    if (!via_found) {
      m_debug_log << "None";
    }
    m_debug_log << std::endl;

    // Grid path
    m_debug_log << "  Grid Path on Chiplet " << chiplet_idx << " Layer "
                << layer << ":" << std::endl;
    for (const auto &grid_coord : *path) {
      NetPathTypeInGrid path_type =
          getNetPathTypeInGrid(net_id, chiplet_idx, grid_coord);
      m_debug_log << "    Grid(" << grid_coord.row << "," << grid_coord.col
                  << ") - Type: ";
      switch (path_type) {
      case NetPathTypeInGrid::UL_TO_R:
        m_debug_log << "UL→R";
        break;
      case NetPathTypeInGrid::UR_TO_L:
        m_debug_log << "UR→L";
        break;
      case NetPathTypeInGrid::UL_TO_D:
        m_debug_log << "UL→D";
        break;
      case NetPathTypeInGrid::UR_TO_D:
        m_debug_log << "UR→D";
        break;
      case NetPathTypeInGrid::L_TO_R:
        m_debug_log << "L→R";
        break;
      case NetPathTypeInGrid::R_TO_L:
        m_debug_log << "R→L";
        break;
      case NetPathTypeInGrid::U_TO_D:
        m_debug_log << "U→D";
        break;
      case NetPathTypeInGrid::L_TO_D:
        m_debug_log << "L→D";
        break;
      case NetPathTypeInGrid::R_TO_D:
        m_debug_log << "R→D";
        break;
      default:
        m_debug_log << "OTHER";
        break;
      }
      m_debug_log << std::endl;
    }
  }

  m_debug_log << "=== Grid Net Information Analysis Complete ===" << std::endl;
}

// [NEW] Implementation for calculating edge length, as per Task 3
double SegmentGenerator::calculateEdgeLength(const GridEdge &edge) {
  const auto &ps =
      (edge.chiplet_idx == 1) ? grid_point_system_1 : grid_point_system_2;
  auto endpoints = edge.getEndpoints();
  const Point2D &p0 =
      ps.grid_points[edge.layer][endpoints.first.row][endpoints.first.col];
  const Point2D &p1 =
      ps.grid_points[edge.layer][endpoints.second.row][endpoints.second.col];
  double dx = static_cast<double>(p1.x) - static_cast<double>(p0.x);
  double dy = static_cast<double>(p1.y) - static_cast<double>(p0.y);
  return std::sqrt(dx * dx + dy * dy);
}

// [NEW] Implementation for getting adjacent edges, as per Task 3
GridEdge *ChipletGridEdgeSystem::getLeftAdjacentEdge(const GridEdge *edge) {
  if (!edge)
    return nullptr;

  const auto &coord = edge->coord;
  if (edge->isHorizontal()) {
    // For a horizontal edge, the "left" adjacent edge is in the same row,
    // previous column.
    if (coord.col > 0) {
      return getHorizontalEdge(edge->layer, coord.row, coord.col - 1);
    }
  } else { // Vertical
    // For a vertical edge, "left" means the previous edge along its
    // start->end direction, i.e., row-1 (shares current start endpoint).
    if (coord.row > 0) {
      return getVerticalEdge(edge->layer, coord.row - 1, coord.col);
    }
  }
  return nullptr; // Boundary case
}

// [NEW] Implementation for getting adjacent edges, as per Task 3
GridEdge *ChipletGridEdgeSystem::getRightAdjacentEdge(const GridEdge *edge) {
  if (!edge)
    return nullptr;

  const auto &coord = edge->coord;
  if (edge->isHorizontal()) {
    // For a horizontal edge, the "right" adjacent edge is in the same row, next
    // column.
    if (coord.col < num_h_edge_cols - 1) {
      return getHorizontalEdge(edge->layer, coord.row, coord.col + 1);
    }
  } else { // Vertical
    // For a vertical edge, "right" means the next edge along its
    // start->end direction, i.e., row+1 (shares current end endpoint).
    if (coord.row < num_v_edge_rows - 1) {
      return getVerticalEdge(edge->layer, coord.row + 1, coord.col);
    }
  }
  return nullptr; // Boundary case
}

// [NEW] Implementation for isViaAtEdgeEndpoint, as per Task 3
bool SegmentGenerator::isViaAtEdgeEndpoint(const GridEdge *edge,
                                           bool is_start_endpoint,
                                           int &via_net_id) const {
  if (!edge) {
    return false;
  }

  // 1. Determine the grid point coordinate of the target endpoint.
  auto endpoints = edge->getEndpoints();
  const GridPoint &target_point =
      is_start_endpoint ? endpoints.first : endpoints.second;

  // 2. Get all vias at that grid point on the correct layer.
  const std::vector<int> *via_ids =
      getViasAtGridPoint(edge->chiplet_idx, target_point, edge->layer);

  if (via_ids && !via_ids->empty()) {
    // 3. If vias exist, retrieve the info for the first one found.
    //    (Assuming one via per net at a given point/layer).
    int first_via_id = (*via_ids)[0];
    if (first_via_id < m_segment_solution.vias.size()) {
      via_net_id = m_segment_solution.vias[first_via_id].net_id;
      return true;
    }
  }

  return false;
}

// [NEW] Implementation for getOrderedNetsOnEdge, as per Task 3
const GridEdgeNets *
SegmentGenerator::getOrderedNetsOnEdge(const GridEdge *edge) const {
  if (!edge) {
    return nullptr;
  }

  // This function retrieves the net order information that was pre-calculated
  // during the analyzeGridEdgeNetOrders() step. The data is stored within the
  // GridInfo struct of the grids adjacent to the edge.

  const auto &grid_system = getGridSystem(edge->chiplet_idx);
  const auto &grid_coord =
      edge->left_or_up_grid; // Use one of the adjacent grids as reference

  if (grid_system.isValidGrid(edge->layer, grid_coord.row, grid_coord.col)) {
    const auto &grid =
        grid_system.getGrid(edge->layer, grid_coord.row, grid_coord.col);

    // Determine which direction this edge is relative to the reference grid.
    Direction dir;
    if (edge->isHorizontal()) {
      // If the edge's "up" grid is our reference grid, the edge is in the DOWN
      // direction.
      dir = Direction::DOWN;
    } else { // Vertical
      // If the edge's "left" grid is our reference grid, the edge is in the
      // RIGHT direction.
      dir = Direction::RIGHT;
    }

    auto it = grid.edge_nets.find(dir);
    if (it != grid.edge_nets.end() && !it->second.empty()) {
      return &(it->second);
    }
  }

  return nullptr;
}

// [NEW] Helper for chiplet-level parallel length
void SegmentGenerator::calculateChipletParallelLength(StrongCouplingPair &scp) {
  auto &edge_system = getGridEdgeSystem(scp.chiplet_idx);
  const auto &grid_system = getGridSystem(scp.chiplet_idx);
  const auto &module_ctx = m_db.module_dims.module(scp.chiplet_idx);
  const auto &physical_params = module_ctx.physical_params;
  const auto &assignments = m_solver.getSolution().net_id_to_assignments;
  int layer = assignments.at(scp.net1_id).layer;

  // Reset the parallel lengths
  scp.parallel_length_horizontal = 0.0;
  scp.parallel_length_vertical = 0.0;

  // Calculate vertical parallel length
  if (!scp.coupled_horizontal_edges.empty() &&
      scp.type_vertical_path != CouplingType::NONE) {
    double vertical_path_length = 0.0;

    for (size_t i = 0; i < scp.coupled_horizontal_edges.size() - 1; ++i) {
      const auto &edge1_coord = scp.coupled_horizontal_edges[i];
      const auto &edge2_coord = scp.coupled_horizontal_edges[i + 1];

      // Get the physical edges
      GridEdge *edge1 = edge_system.getEdge(layer, edge1_coord);
      GridEdge *edge2 = edge_system.getEdge(layer, edge2_coord);

      if (!edge1 || !edge2)
        continue;

      // For horizontal edges (vertical path segments), calculate distance
      // between consecutive edges The distance is determined by the grid cell
      // height between the edges
      if (edge1_coord.type == GridEdgeType::HORIZONTAL &&
          edge2_coord.type == GridEdgeType::HORIZONTAL) {
        // For horizontal edges, use the grid height between them
        int grid_col = edge1_coord.col; // Same col for horizontal edges
        int start_row = std::min(edge1_coord.row, edge2_coord.row);
        int end_row = std::max(edge1_coord.row, edge2_coord.row);

        for (int row = start_row; row < end_row; ++row) {
          if (grid_system.isValidGrid(layer, row, grid_col)) {
            const auto &grid = grid_system.getGrid(layer, row, grid_col);
            vertical_path_length += grid.physical_bounds.height();
          }
        }
      }
    }

    // Apply via reduction for vertical path coupling
    if (scp.type_vertical_path == CouplingType::EDGE_ADJACENT) {
      double via_reduction = sqrt(2.0) * physical_params.via_radius;

      // Iterate through each coupled horizontal edge
      for (const auto &edge_coord : scp.coupled_horizontal_edges) {
        GridEdge *edge = edge_system.getEdge(layer, edge_coord);
        if (!edge)
          continue;

        const auto *ordered_nets = getOrderedNetsOnEdge(edge);
        if (!ordered_nets || ordered_nets->net_ids.empty())
          continue;

        // Check if our net is the leftmost net on this edge
        if (ordered_nets->net_ids.front() == scp.net1_id) {
          int dummy_net_id;
          if (isViaAtEdgeEndpoint(edge, true, dummy_net_id)) { // Left endpoint
            vertical_path_length -= via_reduction;
          }
        }

        // Check if our net is the rightmost net on this edge
        if (ordered_nets->net_ids.back() == scp.net1_id) {
          int dummy_net_id;
          if (isViaAtEdgeEndpoint(edge, false,
                                  dummy_net_id)) { // Right endpoint
            vertical_path_length -= via_reduction;
          }
        }
      }
    }

    scp.parallel_length_vertical = std::max(0.0, vertical_path_length);
  }

  // Calculate horizontal parallel length
  if (!scp.coupled_vertical_edges.empty() &&
      scp.type_horizontal_path != CouplingType::NONE) {
    double horizontal_path_length = 0.0;

    for (size_t i = 0; i < scp.coupled_vertical_edges.size() - 1; ++i) {
      const auto &edge1_coord = scp.coupled_vertical_edges[i];
      const auto &edge2_coord = scp.coupled_vertical_edges[i + 1];

      // Get the physical edges
      GridEdge *edge1 = edge_system.getEdge(layer, edge1_coord);
      GridEdge *edge2 = edge_system.getEdge(layer, edge2_coord);

      if (!edge1 || !edge2)
        continue;

      // For vertical edges (horizontal path segments), calculate distance
      // between consecutive edges The distance is determined by the grid cell
      // width between the edges
      if (edge1_coord.type == GridEdgeType::VERTICAL &&
          edge2_coord.type == GridEdgeType::VERTICAL) {
        // For vertical edges, use the grid width between them
        int grid_row = edge1_coord.row; // Same row for vertical edges
        int start_col = std::min(edge1_coord.col, edge2_coord.col);
        int end_col = std::max(edge1_coord.col, edge2_coord.col);

        for (int col = start_col; col < end_col; ++col) {
          if (grid_system.isValidGrid(layer, grid_row, col)) {
            const auto &grid = grid_system.getGrid(layer, grid_row, col);
            horizontal_path_length += grid.physical_bounds.width();
          }
        }
      }
    }

    // Apply via reduction for horizontal path coupling
    if (scp.type_horizontal_path == CouplingType::EDGE_ADJACENT) {
      double via_reduction = sqrt(2.0) * physical_params.via_radius;

      // Iterate through each coupled vertical edge
      for (const auto &edge_coord : scp.coupled_vertical_edges) {
        GridEdge *edge = edge_system.getEdge(layer, edge_coord);
        if (!edge)
          continue;

        const auto *ordered_nets = getOrderedNetsOnEdge(edge);
        if (!ordered_nets || ordered_nets->net_ids.empty())
          continue;

        // Check if our net is the leftmost (up) net on this edge
        if (ordered_nets->net_ids.front() == scp.net1_id) {
          int dummy_net_id;
          if (isViaAtEdgeEndpoint(edge, true, dummy_net_id)) { // Up endpoint
            horizontal_path_length -= via_reduction;
          }
        }

        // Check if our net is the rightmost (down) net on this edge
        if (ordered_nets->net_ids.back() == scp.net1_id) {
          int dummy_net_id;
          if (isViaAtEdgeEndpoint(edge, false, dummy_net_id)) { // Down endpoint
            horizontal_path_length -= via_reduction;
          }
        }
      }
    }

    scp.parallel_length_horizontal = std::max(0.0, horizontal_path_length);
  }

  if (m_options.debug_mode) {
    m_debug_log << "[Debug] Chiplet " << scp.chiplet_idx << " pair ("
                << scp.net1_id << "," << scp.net2_id
                << "): H=" << scp.parallel_length_horizontal
                << ", V=" << scp.parallel_length_vertical << std::endl;
  }
}

// [NEW] Helper for area-level parallel length
void SegmentGenerator::calculateAreaParallelLength(AreaCouplingInfo &aci) {
  aci.parallel_length_area = 0.0;

  const auto &solution = m_solver.getSolution();
  const auto &assignments = solution.net_id_to_assignments;
  auto it1 = assignments.find(aci.net1_id);
  auto it2 = assignments.find(aci.net2_id);
  if (it1 == assignments.end() || it2 == assignments.end()) {
    return;
  }

  int track1_c1 = it1->second.y_track;
  int track2_c1 = it2->second.y_track;
  int track1_c2 = it1->second.z_track;
  int track2_c2 = it2->second.z_track;

  int delta_c1 = std::abs(track1_c1 - track2_c1);
  int delta_c2 = std::abs(track1_c2 - track2_c2);

  // Keep original same-track case and extend to:
  // - same track on one chiplet + adjacent track on the other chiplet.
  bool eligible = (track1_c1 == track2_c1 && delta_c2 <= 1) ||
                  (track1_c2 == track2_c2 && delta_c1 <= 1);
  if (!eligible) {
    return;
  }

  // If ordering flips between chiplets, area segments tend to diverge/cross
  // instead of running in parallel.
  int sign_c1 = (track1_c1 < track2_c1) ? -1 : ((track1_c1 > track2_c1) ? 1 : 0);
  int sign_c2 = (track1_c2 < track2_c2) ? -1 : ((track1_c2 > track2_c2) ? 1 : 0);
  if (sign_c1 != 0 && sign_c2 != 0 && sign_c1 != sign_c2) {
    return;
  }

  auto getTrackCenterAbs = [&](int chiplet_idx, int track_id,
                               Point2D &pos_abs) -> bool {
    const auto &tracks = m_db.module_dims.module(chiplet_idx).tracks;
    for (const auto &track : tracks) {
      if (track.track_id != track_id) {
        continue;
      }
      Point2D rel_pos(track.coord_range.center().x, 0);
      pos_abs = m_db.transformToAbsolute(rel_pos, chiplet_idx);
      return true;
    }
    return false;
  };

  Point2D n1_c1_abs, n1_c2_abs, n2_c1_abs, n2_c2_abs;
  bool ok_n1_c1 = getTrackCenterAbs(1, track1_c1, n1_c1_abs);
  bool ok_n1_c2 = getTrackCenterAbs(2, track1_c2, n1_c2_abs);
  bool ok_n2_c1 = getTrackCenterAbs(1, track2_c1, n2_c1_abs);
  bool ok_n2_c2 = getTrackCenterAbs(2, track2_c2, n2_c2_abs);
  if (!(ok_n1_c1 && ok_n1_c2 && ok_n2_c1 && ok_n2_c2)) {
    return;
  }

  auto dist = [](const Point2D &a, const Point2D &b) {
    double dx = static_cast<double>(a.x) - static_cast<double>(b.x);
    double dy = static_cast<double>(a.y) - static_cast<double>(b.y);
    return std::sqrt(dx * dx + dy * dy);
  };

  // Conservative overlap estimate for two area routes.
  double len_n1 = dist(n1_c1_abs, n1_c2_abs);
  double len_n2 = dist(n2_c1_abs, n2_c2_abs);
  aci.parallel_length_area = std::min(len_n1, len_n2);

  if (m_options.debug_mode) {
    m_debug_log << "[Debug][AreaCoupling] pair (" << aci.net1_id << ","
                << aci.net2_id << ")"
                << " tracks c1=(" << track1_c1 << "," << track2_c1 << ")"
                << " c2=(" << track1_c2 << "," << track2_c2 << ")"
                << " deltas=(" << delta_c1 << "," << delta_c2 << ")"
                << " len1=" << len_n1 << " len2=" << len_n2
                << " area=" << aci.parallel_length_area << std::endl;
  }
}
