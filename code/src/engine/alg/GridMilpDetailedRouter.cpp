#include "GridMilpDetailedRouter.h"

#include "MindoptCpp.h"
#include "MindoptDef.h"
#include "MindoptType.h"
#ifdef CGR_ENABLE_LPSOLVE
#include "lp_lib.h"
#endif

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kSqrt2 = 1.4142135623730951;
std::atomic<unsigned long long> g_grid_milp_dump_counter{0};

int unitStep(int value) { return (value > 0) - (value < 0); }

double segmentLength(const Point2D &a, const Point2D &b) {
  return std::hypot(static_cast<double>(b.x - a.x),
                    static_cast<double>(b.y - a.y));
}

bool pointInsideGrid(const Point2D &pt, int width, int height) {
  return pt.x >= 0 && pt.x <= width && pt.y >= 0 && pt.y <= height;
}

bool isAxisSegment(const Point2D &a, const Point2D &b) {
  return a.x == b.x || a.y == b.y;
}

bool isDiag45Segment(const Point2D &a, const Point2D &b) {
  const int dx = b.x - a.x;
  const int dy = b.y - a.y;
  return dx != 0 && std::abs(dx) == std::abs(dy);
}

bool isOctilinearSegment(const Point2D &a, const Point2D &b) {
  return isAxisSegment(a, b) || isDiag45Segment(a, b);
}

double pointSegmentDistance(const Point2D &p, const Point2D &a,
                            const Point2D &b) {
  const double vx = static_cast<double>(b.x - a.x);
  const double vy = static_cast<double>(b.y - a.y);
  const double wx = static_cast<double>(p.x - a.x);
  const double wy = static_cast<double>(p.y - a.y);
  const double vv = vx * vx + vy * vy;
  if (vv <= 1e-9) {
    return std::hypot(static_cast<double>(p.x - a.x),
                      static_cast<double>(p.y - a.y));
  }
  const double t = std::max(0.0, std::min(1.0, (wx * vx + wy * vy) / vv));
  const double proj_x = static_cast<double>(a.x) + t * vx;
  const double proj_y = static_cast<double>(a.y) + t * vy;
  return std::hypot(static_cast<double>(p.x) - proj_x,
                    static_cast<double>(p.y) - proj_y);
}

int orient(const Point2D &a, const Point2D &b, const Point2D &c) {
  const long long cross =
      static_cast<long long>(b.x - a.x) * static_cast<long long>(c.y - a.y) -
      static_cast<long long>(b.y - a.y) * static_cast<long long>(c.x - a.x);
  return (cross > 0) - (cross < 0);
}

bool onSegment(const Point2D &a, const Point2D &b, const Point2D &p) {
  if (orient(a, b, p) != 0) {
    return false;
  }
  return std::min(a.x, b.x) <= p.x && p.x <= std::max(a.x, b.x) &&
         std::min(a.y, b.y) <= p.y && p.y <= std::max(a.y, b.y);
}

double segmentSegmentDistance(const Point2D &a0, const Point2D &a1,
                              const Point2D &b0, const Point2D &b1) {
  const int o1 = orient(a0, a1, b0);
  const int o2 = orient(a0, a1, b1);
  const int o3 = orient(b0, b1, a0);
  const int o4 = orient(b0, b1, a1);
  const bool proper_intersection = (o1 * o2 < 0) && (o3 * o4 < 0);
  const bool touching =
      (o1 == 0 && onSegment(a0, a1, b0)) ||
      (o2 == 0 && onSegment(a0, a1, b1)) ||
      (o3 == 0 && onSegment(b0, b1, a0)) ||
      (o4 == 0 && onSegment(b0, b1, a1));
  if (proper_intersection || touching) {
    return 0.0;
  }

  double md = kInf;
  md = std::min(md, pointSegmentDistance(a0, b0, b1));
  md = std::min(md, pointSegmentDistance(a1, b0, b1));
  md = std::min(md, pointSegmentDistance(b0, a0, a1));
  md = std::min(md, pointSegmentDistance(b1, a0, a1));
  return md;
}

std::vector<Point2D> simplifyPath(const std::vector<Point2D> &waypoints) {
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

int directionIndex(const Point2D &a, const Point2D &b) {
  const int dx = unitStep(b.x - a.x);
  const int dy = unitStep(b.y - a.y);
  if (dx == 1 && dy == 0) {
    return 0;
  }
  if (dx == 1 && dy == 1) {
    return 1;
  }
  if (dx == 0 && dy == 1) {
    return 2;
  }
  if (dx == -1 && dy == 1) {
    return 3;
  }
  if (dx == -1 && dy == 0) {
    return 4;
  }
  if (dx == -1 && dy == -1) {
    return 5;
  }
  if (dx == 0 && dy == -1) {
    return 6;
  }
  if (dx == 1 && dy == -1) {
    return 7;
  }
  return -1;
}

bool isLegalTurn(int prev_dir, int next_dir) {
  if (prev_dir < 0 || next_dir < 0) {
    return false;
  }
  if (prev_dir == next_dir) {
    return true;
  }
  const int diff = (next_dir - prev_dir + 8) % 8;
  return diff == 1 || diff == 7;
}

bool isCornerStartPath(NetPathTypeInGrid path_type) {
  switch (path_type) {
  case NetPathTypeInGrid::UL_TO_R:
  case NetPathTypeInGrid::UR_TO_L:
  case NetPathTypeInGrid::UL_TO_D:
  case NetPathTypeInGrid::UR_TO_D:
    return true;
  default:
    return false;
  }
}

enum class ThroughMode { Pos, Zero, Neg };

std::pair<int, int> orderedPair(int a, int b) {
  return {std::min(a, b), std::max(a, b)};
}

double coordOnPointForSide(const Point2D &pt, Direction side) {
  switch (side) {
  case Direction::LEFT:
  case Direction::RIGHT:
    return static_cast<double>(pt.y);
  case Direction::UP:
  case Direction::DOWN:
    return static_cast<double>(pt.x);
  }
  return 0.0;
}

bool pointOnSide(const Point2D &pt, Direction side, int width, int height,
                 int tol = 2) {
  switch (side) {
  case Direction::LEFT:
    return std::abs(pt.x) <= tol;
  case Direction::RIGHT:
    return std::abs(pt.x - width) <= tol;
  case Direction::UP:
    return std::abs(pt.y) <= tol;
  case Direction::DOWN:
    return std::abs(pt.y - height) <= tol;
  }
  return false;
}

double coordForSide(const GridRouteRequest &request, Direction side) {
  if (request.start_edge == side) {
    return coordOnPointForSide(request.start, side);
  }
  if (request.end_edge == side) {
    return coordOnPointForSide(request.end, side);
  }
  if (pointOnSide(request.start, side, request.grid_width,
                  request.grid_height)) {
    return coordOnPointForSide(request.start, side);
  }
  if (pointOnSide(request.end, side, request.grid_width, request.grid_height)) {
    return coordOnPointForSide(request.end, side);
  }
  std::ostringstream oss;
  oss << "missing_side_coord(side=" << static_cast<int>(side)
      << ",net=" << request.net_id << ")";
  throw std::runtime_error(oss.str());
}

bool requestSideCoordIfPresent(const GridRouteRequest &request, Direction side,
                               double &scalar) {
  if (request.start_edge == side) {
    scalar = coordOnPointForSide(request.start, side);
    return true;
  }
  if (request.end_edge == side) {
    scalar = coordOnPointForSide(request.end, side);
    return true;
  }
  return false;
}

ThroughMode inferVerticalThroughMode(const GridRouteRequest &request) {
  const double u = coordForSide(request, Direction::UP);
  const double d = coordForSide(request, Direction::DOWN);
  const double delta = d - u;
  if (std::abs(delta) <= 1e-6) {
    return ThroughMode::Zero;
  }
  return (delta > 0.0) ? ThroughMode::Pos : ThroughMode::Neg;
}

ThroughMode inferHorizontalThroughMode(const GridRouteRequest &request) {
  const double l = coordForSide(request, Direction::LEFT);
  const double r = coordForSide(request, Direction::RIGHT);
  const double delta = r - l;
  if (std::abs(delta) <= 1e-6) {
    return ThroughMode::Zero;
  }
  return (delta > 0.0) ? ThroughMode::Pos : ThroughMode::Neg;
}

int sameSlopeOrderFromSide(bool is_d_pos, Direction side, double scalar_delta) {
  if (std::abs(scalar_delta) <= 1e-9) {
    return 0;
  }
  const int scalar_sign = (scalar_delta > 0.0) ? 1 : -1;
  if (!is_d_pos) {
    return scalar_sign;
  }
  switch (side) {
  case Direction::UP:
  case Direction::DOWN:
    return -scalar_sign;
  case Direction::LEFT:
  case Direction::RIGHT:
    return scalar_sign;
  }
  return 0;
}

bool skipViaForRequest(const GridRouteRequest &request,
                       const GridRouteObstacleVia &via) {
  if (via.net_id == request.net_id) {
    return true;
  }
  return false;
}

enum class MilpVarType { Continuous, Integer, Binary };
enum class MilpConstraintSense { LessEqual, GreaterEqual, Equal };

struct MilpTerm {
  int var_index = -1;
  double coeff = 0.0;
};

struct MilpSolveInfo {
  int status = 0;
  int has_solution = 0;
  int solution_count = 0;
  bool accepted = false;
  bool mip_gap_applied = false;
  double requested_mip_gap = 0.0;
  std::string backend;
};

class MilpBackend {
public:
  virtual ~MilpBackend() = default;
  virtual int addVar(double lb, double ub, MilpVarType type,
                     const std::string &name) = 0;
  virtual void addConstraint(const std::vector<MilpTerm> &terms,
                             MilpConstraintSense sense, double rhs,
                             const std::string &name) = 0;
  virtual void setObjective(const std::vector<MilpTerm> &terms,
                            double constant) = 0;
  virtual void writeModel(const std::string &path) = 0;
  virtual MilpSolveInfo solve() = 0;
  virtual double value(int var_index) const = 0;
  virtual std::string backendName() const = 0;
};

struct LinearExpr {
  std::map<std::string, double> coeffs;
  double constant = 0.0;

  static LinearExpr constantExpr(double value) {
    LinearExpr expr;
    expr.constant = value;
    return expr;
  }

  static LinearExpr variable(const std::string &name) {
    LinearExpr expr;
    expr.coeffs[name] = 1.0;
    return expr;
  }

  LinearExpr operator+(const LinearExpr &rhs) const {
    LinearExpr out = *this;
    out.constant += rhs.constant;
    for (const auto &kv : rhs.coeffs) {
      out.coeffs[kv.first] += kv.second;
      if (std::abs(out.coeffs[kv.first]) <= 1e-12) {
        out.coeffs.erase(kv.first);
      }
    }
    return out;
  }

  LinearExpr operator+(double rhs) const {
    LinearExpr out = *this;
    out.constant += rhs;
    return out;
  }

  LinearExpr operator-(const LinearExpr &rhs) const {
    LinearExpr out = *this;
    out.constant -= rhs.constant;
    for (const auto &kv : rhs.coeffs) {
      out.coeffs[kv.first] -= kv.second;
      if (std::abs(out.coeffs[kv.first]) <= 1e-12) {
        out.coeffs.erase(kv.first);
      }
    }
    return out;
  }

  LinearExpr operator-(double rhs) const {
    LinearExpr out = *this;
    out.constant -= rhs;
    return out;
  }

  LinearExpr operator-() const {
    LinearExpr out;
    out.constant = -constant;
    for (const auto &kv : coeffs) {
      out.coeffs[kv.first] = -kv.second;
    }
    return out;
  }

  LinearExpr operator*(double scale) const {
    LinearExpr out;
    out.constant = constant * scale;
    for (const auto &kv : coeffs) {
      out.coeffs[kv.first] = kv.second * scale;
    }
    return out;
  }

  std::pair<double, double>
  bound(const std::map<std::string, std::pair<double, double>> &bounds) const {
    double lo = constant;
    double hi = constant;
    for (const auto &kv : coeffs) {
      const auto it = bounds.find(kv.first);
      if (it == bounds.end()) {
        throw std::runtime_error("missing bound for " + kv.first);
      }
      const double coeff = kv.second;
      const double lb = it->second.first;
      const double ub = it->second.second;
      if (coeff >= 0.0) {
        lo += coeff * lb;
        hi += coeff * ub;
      } else {
        lo += coeff * ub;
        hi += coeff * lb;
      }
    }
    return {lo, hi};
  }

  std::vector<MilpTerm> toTerms(const std::map<std::string, int> &vars) const {
    std::vector<MilpTerm> terms;
    terms.reserve(coeffs.size());
    for (const auto &kv : coeffs) {
      const auto it = vars.find(kv.first);
      if (it == vars.end()) {
        throw std::runtime_error("missing variable " + kv.first);
      }
      if (std::abs(kv.second) > 1e-12) {
        terms.push_back({it->second, kv.second});
      }
    }
    return terms;
  }

  double evaluate(const std::map<std::string, double> &values) const {
    double total = constant;
    for (const auto &kv : coeffs) {
      const auto it = values.find(kv.first);
      if (it == values.end()) {
        throw std::runtime_error("missing value for " + kv.first);
      }
      total += kv.second * it->second;
    }
    return total;
  }
};

LinearExpr operator+(double lhs, const LinearExpr &rhs) {
  return rhs + lhs;
}

LinearExpr operator-(double lhs, const LinearExpr &rhs) {
  return LinearExpr::constantExpr(lhs) - rhs;
}

LinearExpr operator*(double lhs, const LinearExpr &rhs) { return rhs * lhs; }

bool sameExpr(const LinearExpr &lhs, const LinearExpr &rhs) {
  if (std::abs(lhs.constant - rhs.constant) > 1e-9) {
    return false;
  }
  return lhs.coeffs == rhs.coeffs;
}

int mindoptVarType(MilpVarType type) {
  switch (type) {
  case MilpVarType::Continuous:
    return MDO_CONTINUOUS;
  case MilpVarType::Integer:
    return MDO_INTEGER;
  case MilpVarType::Binary:
    return MDO_BINARY;
  }
  return MDO_CONTINUOUS;
}

void silenceMindoptConsole(MDOModel &model) {
  try {
    model.set(MDO_IntParam_LogToConsole, 0);
    model.set(MDO_IntParam_OutputFlag, 0);
  } catch (const MDOException &) {
  }
}

class MindoptMilpBackend final : public MilpBackend {
public:
  explicit MindoptMilpBackend(const GridMilpDetailedRouter::Params &params)
      : m_env(), m_model(m_env),
        m_requested_mip_gap(std::max(0.0, params.mip_gap)) {
    silenceMindoptConsole(m_model);
    if (params.threads > 0) {
      m_model.set(MDO_IntParam_NumThreads, std::max(1, params.threads));
    }
    if (params.time_limit_sec > 0.0) {
      m_model.set(MDO_DoubleParam_MaxTime, params.time_limit_sec);
    }
    if (m_requested_mip_gap > 0.0) {
      m_model.set(MDO_DoubleParam_MipGapRel, m_requested_mip_gap);
      m_model.set(MDO_DoubleParam_MipGapAbs, 0.0);
      m_mip_gap_applied = true;
    }
  }

  int addVar(double lb, double ub, MilpVarType type,
             const std::string &name) override {
    const int index = static_cast<int>(m_vars.size());
    m_vars.push_back(m_model.addVar(lb, ub, 0.0, mindoptVarType(type), name));
    return index;
  }

  void addConstraint(const std::vector<MilpTerm> &terms,
                     MilpConstraintSense sense, double rhs,
                     const std::string &name) override {
    MDOLinExpr expr = 0.0;
    for (const auto &term : terms) {
      expr += term.coeff * m_vars.at(term.var_index);
    }
    switch (sense) {
    case MilpConstraintSense::LessEqual:
      m_model.addConstr(expr <= rhs, name);
      break;
    case MilpConstraintSense::GreaterEqual:
      m_model.addConstr(expr >= rhs, name);
      break;
    case MilpConstraintSense::Equal:
      m_model.addConstr(expr == rhs, name);
      break;
    }
  }

  void setObjective(const std::vector<MilpTerm> &terms,
                    double constant) override {
    MDOLinExpr objective = constant;
    for (const auto &term : terms) {
      objective += term.coeff * m_vars.at(term.var_index);
    }
    m_model.setObjective(objective, MDO_MINIMIZE);
  }

  void writeModel(const std::string &path) override { m_model.write(path); }

  MilpSolveInfo solve() override {
    MilpSolveInfo info;
    info.backend = backendName();
    info.mip_gap_applied = m_mip_gap_applied;
    info.requested_mip_gap = m_requested_mip_gap;
    m_model.optimize();
    info.status = m_model.get(MDO_IntAttr_Status);
    try {
      info.has_solution = m_model.get(MDO_IntAttr_HasSolution);
    } catch (const MDOException &) {
      info.has_solution = 0;
    }
    try {
      info.solution_count = m_model.get(MDO_IntAttr_SolCount);
    } catch (const MDOException &) {
      info.solution_count = 0;
    }
    const bool accepted_limit =
        (info.status == MDO_TIME_LIMIT || info.status == MDO_NODE_LIMIT ||
         info.status == MDO_ITERATION_LIMIT ||
         info.status == MDO_SOLUTION_LIMIT ||
         info.status == MDO_STALLING_NODE_LIMIT) &&
        (info.has_solution > 0 || info.solution_count > 0);
    info.accepted =
        info.status == MDO_OPTIMAL || info.status == MDO_SUB_OPTIMAL ||
        accepted_limit;
    return info;
  }

  double value(int var_index) const override {
    return m_vars.at(var_index).get(MDO_DoubleAttr_X);
  }

  std::string backendName() const override { return "mindopt"; }

private:
  MDOEnv m_env;
  MDOModel m_model;
  std::vector<MDOVar> m_vars;
  bool m_mip_gap_applied = false;
  double m_requested_mip_gap = 0.0;
};

#ifdef CGR_ENABLE_LPSOLVE
int lpSolveVarType(MilpVarType type) {
  switch (type) {
  case MilpVarType::Continuous:
    return 0;
  case MilpVarType::Integer:
    return 1;
  case MilpVarType::Binary:
    return 2;
  }
  return 0;
}

int lpSolveSense(MilpConstraintSense sense) {
  switch (sense) {
  case MilpConstraintSense::LessEqual:
    return LE;
  case MilpConstraintSense::GreaterEqual:
    return GE;
  case MilpConstraintSense::Equal:
    return EQ;
  }
  return EQ;
}

class LpSolveMilpBackend final : public MilpBackend {
public:
  explicit LpSolveMilpBackend(const GridMilpDetailedRouter::Params &params)
      : m_lp(make_lp(0, 0)),
        m_requested_mip_gap(std::max(0.0, params.mip_gap)) {
    if (!m_lp) {
      throw std::runtime_error("lp_solve_make_lp_failed");
    }
    set_verbose(m_lp, CRITICAL);
    if (params.time_limit_sec > 0.0) {
      set_timeout(m_lp, static_cast<long>(std::ceil(params.time_limit_sec)));
    }
    set_presolve(m_lp, PRESOLVE_NONE, 0);
    set_minim(m_lp);
  }

  ~LpSolveMilpBackend() override {
    if (m_lp) {
      delete_lp(m_lp);
      m_lp = nullptr;
    }
  }

  int addVar(double lb, double ub, MilpVarType type,
             const std::string &name) override {
    if (!add_columnex(m_lp, 0, nullptr, nullptr)) {
      throw std::runtime_error("lp_solve_add_column_failed:" + name);
    }
    const int col = get_Ncolumns(m_lp);
    if (!set_col_name(m_lp, col, const_cast<char *>(name.c_str()))) {
      throw std::runtime_error("lp_solve_set_col_name_failed:" + name);
    }
    if (!set_bounds(m_lp, col, lb, ub)) {
      throw std::runtime_error("lp_solve_set_bounds_failed:" + name);
    }
    const int var_type = lpSolveVarType(type);
    if (var_type == 1 && !set_int(m_lp, col, TRUE)) {
      throw std::runtime_error("lp_solve_set_int_failed:" + name);
    }
    if (var_type == 2 && !set_binary(m_lp, col, TRUE)) {
      throw std::runtime_error("lp_solve_set_binary_failed:" + name);
    }
    return col - 1;
  }

  void addConstraint(const std::vector<MilpTerm> &terms,
                     MilpConstraintSense sense, double rhs,
                     const std::string &name) override {
    if (!is_add_rowmode(m_lp)) {
      set_add_rowmode(m_lp, TRUE);
    }
    std::vector<REAL> row;
    std::vector<int> colno;
    row.reserve(terms.size());
    colno.reserve(terms.size());
    for (const auto &term : terms) {
      if (std::abs(term.coeff) <= 1e-12) {
        continue;
      }
      row.push_back(term.coeff);
      colno.push_back(term.var_index + 1);
    }
    if (row.empty()) {
      const bool feasible =
          (sense == MilpConstraintSense::LessEqual && 0.0 <= rhs + 1e-9) ||
          (sense == MilpConstraintSense::GreaterEqual && 0.0 + 1e-9 >= rhs) ||
          (sense == MilpConstraintSense::Equal && std::abs(rhs) <= 1e-9);
      if (!feasible) {
        throw std::runtime_error("constant_constraint_infeasible:" + name);
      }
      return;
    }
    if (!add_constraintex(m_lp, static_cast<int>(row.size()), row.data(),
                          colno.data(), lpSolveSense(sense), rhs)) {
      throw std::runtime_error("lp_solve_add_constraint_failed:" + name);
    }
    set_row_name(m_lp, get_Nrows(m_lp), const_cast<char *>(name.c_str()));
  }

  void setObjective(const std::vector<MilpTerm> &terms,
                    double /*constant*/) override {
    set_add_rowmode(m_lp, FALSE);
    std::vector<REAL> row;
    std::vector<int> colno;
    row.reserve(terms.size());
    colno.reserve(terms.size());
    for (const auto &term : terms) {
      if (std::abs(term.coeff) <= 1e-12) {
        continue;
      }
      row.push_back(term.coeff);
      colno.push_back(term.var_index + 1);
    }
    if (!set_obj_fnex(m_lp, static_cast<int>(row.size()),
                      row.empty() ? nullptr : row.data(),
                      colno.empty() ? nullptr : colno.data())) {
      throw std::runtime_error("lp_solve_set_objective_failed");
    }
    set_minim(m_lp);
  }

  void writeModel(const std::string &path) override {
    set_add_rowmode(m_lp, FALSE);
    write_lp(m_lp, const_cast<char *>(path.c_str()));
  }

  MilpSolveInfo solve() override {
    set_add_rowmode(m_lp, FALSE);
    MilpSolveInfo info;
    info.backend = backendName();
    info.mip_gap_applied = false;
    info.requested_mip_gap = m_requested_mip_gap;
    info.status = ::solve(m_lp);
    info.solution_count = get_solutioncount(m_lp);
    m_solution.assign(get_Ncolumns(m_lp), 0.0);
    const bool got_values = get_variables(m_lp, m_solution.data()) == TRUE;
    info.has_solution = got_values ? 1 : 0;
    info.accepted =
        got_values &&
        (info.status == OPTIMAL || info.status == SUBOPTIMAL ||
         (info.status == TIMEOUT && info.solution_count > 0));
    return info;
  }

  double value(int var_index) const override { return m_solution.at(var_index); }

  std::string backendName() const override { return "lp_solve"; }

private:
  lprec *m_lp = nullptr;
  std::vector<double> m_solution;
  double m_requested_mip_gap = 0.0;
};
#endif // CGR_ENABLE_LPSOLVE

std::string normalizeDetailedBackendName(const std::string &raw) {
  std::string normalized;
  normalized.reserve(raw.size());
  for (char ch : raw) {
    if (ch == '-') {
      normalized.push_back('_');
    } else {
      normalized.push_back(
          static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
  }
  if (normalized == "lpsolve") {
    normalized = "lp_solve";
  }
  return normalized;
}

std::unique_ptr<MilpBackend>
makeMilpBackend(const std::string &backend,
                const GridMilpDetailedRouter::Params &params) {
  if (backend == "lp_solve") {
#ifdef CGR_ENABLE_LPSOLVE
    return std::make_unique<LpSolveMilpBackend>(params);
#else
    throw std::runtime_error("lp_solve_backend_not_enabled_at_build_time");
#endif
  }
  if (backend == "mindopt") {
    return std::make_unique<MindoptMilpBackend>(params);
  }
  throw std::runtime_error("unsupported_grid_milp_backend:" + backend);
}

enum class PrimitiveKind { V, H, D_POS, D_NEG };

int primitiveOrder(PrimitiveKind kind) {
  switch (kind) {
  case PrimitiveKind::V:
    return 0;
  case PrimitiveKind::H:
    return 1;
  case PrimitiveKind::D_POS:
    return 2;
  case PrimitiveKind::D_NEG:
    return 3;
  }
  return 0;
}

struct PrimitiveExpr {
  std::string primitive_id;
  std::string request_id;
  int net_id = -1;
  PrimitiveKind kind = PrimitiveKind::V;
  LinearExpr lo;
  LinearExpr hi;
  LinearExpr x0;
  LinearExpr y0;
  LinearExpr k;
  LinearExpr q;
  std::string active_var;
  bool objective_diag = false;
};

struct MutableEndpointVar {
  GridRouteMutableEndpoint spec;
  std::string coord_var;
  std::string delta_var;
  std::string abs_var;
  std::string change_var;
  LinearExpr local_expr;
  LinearExpr edge_expr;
};

struct RequestContext {
  std::string request_id;
  GridRouteRequest request;
  std::vector<std::string> vars;
  std::vector<PrimitiveExpr> primitives;
  std::map<Direction, LinearExpr> side_exprs;
  std::set<Direction> present_sides;
  std::string mode_pos_var;
  std::string mode_zero_var;
  std::string mode_neg_var;
  std::string diag_active_var;
  LinearExpr path_length_expr;
  std::map<Direction, double> original_side_coords;
};

struct GeometryConsts {
  int width = 0;
  int height = 0;
  int spacing = 0;
  int via_clearance = 0;
  int min_axis_stub = 0;
  double m_axis = 0.0;
  double m_diag_proj = 0.0;
  double mode_big_m = 0.0;
};

class GridMilpModelBuilder {
public:
  GridMilpModelBuilder(const GridRouteBatchRequest &batch,
                       const GridMilpDetailedRouter::Params &params)
      : m_batch(batch), m_params(params),
        m_backend_name(GridMilpDetailedRouter::resolveBackendName(params)),
        m_backend(makeMilpBackend(m_backend_name, m_params)) {
    m_consts.width = batch.grid_width;
    m_consts.height = batch.grid_height;
    m_consts.spacing = std::max(1, batch.min_pitch);
    m_consts.min_axis_stub = std::max(1, batch.min_straight_len);
    int via_clearance = 0;
    for (const auto &req : batch.requests) {
      for (const auto &via : req.via_obstacles) {
        via_clearance = std::max(via_clearance,
                                 static_cast<int>(std::ceil(via.clearance)));
      }
    }
    m_consts.via_clearance = via_clearance;
    m_consts.m_axis = static_cast<double>(std::max(1, m_consts.min_axis_stub));
    m_consts.m_diag_proj =
        static_cast<double>(m_consts.min_axis_stub) / kSqrt2;
    const int max_rule =
        std::max({m_consts.spacing, m_consts.via_clearance,
                  m_consts.min_axis_stub});
    m_consts.mode_big_m =
        static_cast<double>(m_consts.width + m_consts.height + 4 * max_rule);
    m_repair_enabled = m_batch.repair_context.enabled;
  }

  GridRouteBatchResult solve() {
    GridRouteBatchResult result;
    if (m_batch.grid_width <= 0 || m_batch.grid_height <= 0) {
      result.reason = "invalid_grid_dimensions";
      return result;
    }
    if (m_batch.requests.empty()) {
      result.success = true;
      return result;
    }

    try {
      m_last_solve_info.reset();
      m_cached_repair_values.reset();
      initializeRepairContext();
      for (size_t idx = 0; idx < m_batch.requests.size(); ++idx) {
        m_contexts.push_back(buildRequestContext(static_cast<int>(idx),
                                                 m_batch.requests[idx]));
      }
      if (m_repair_enabled) {
        emitRepairSharedEdgeConstraints();
      }
      emitWireWireConstraints();
      emitFixedObstacleConstraints();
      emitWireViaConstraints();
      if (m_vars.empty()) {
        result.variable_count = 0;
        result.constraint_count = m_constraint_count;
        const std::map<std::string, double> values;
        for (const auto &ctx : m_contexts) {
          result.routes[ctx.request.net_id] = decodeRoute(ctx, values);
        }
        if (!validateBatch(result)) {
          return result;
        }
        result.success = true;
        result.used_repair = m_repair_enabled;
        return result;
      }
      if (m_repair_enabled) {
        result.used_repair = true;
        if (!solveRepairStages(result)) {
          result.variable_count = static_cast<int>(m_vars.size());
          result.constraint_count = m_constraint_count;
          return result;
        }
      } else {
        setObjective();
      }
      if (const char *dump_env = std::getenv("CHIPLET_GR_DUMP_GRID_MILP")) {
        const std::string dump_target = dump_env;
        if (!dump_target.empty() && dump_target != "0") {
          const unsigned long long dump_idx =
              g_grid_milp_dump_counter.fetch_add(1, std::memory_order_relaxed) +
              1;
          std::ostringstream name;
          name << "grid_milp_batch_" << dump_idx;
          if (!m_batch.requests.empty()) {
            name << "_net" << m_batch.requests.front().net_id << "_n"
                 << m_batch.requests.size();
          }
          name << "_w" << m_batch.grid_width << "_h" << m_batch.grid_height
               << ".lp";

          std::string output_path = name.str();
          if (dump_target != "1") {
            std::error_code ec;
            std::filesystem::create_directories(dump_target, ec);
            std::filesystem::path path =
                std::filesystem::path(dump_target) / output_path;
            output_path = path.string();
          }
          m_backend->writeModel(output_path);
        }
      }

      const MilpSolveInfo solve_info =
          m_repair_enabled ? m_last_solve_info.value() : m_backend->solve();
      if (const char *verbose_env = std::getenv("CHIPLET_GR_VERBOSE_GRID_MILP")) {
        if (std::string(verbose_env) == "1") {
          std::cout << "[GridMilpDetailedRouter] backend=" << solve_info.backend
                    << " mip_gap=" << solve_info.requested_mip_gap
                    << (solve_info.mip_gap_applied ? " applied" : " ignored")
                    << std::endl;
        }
      }
      result.solver_status = solve_info.status;
      result.variable_count = static_cast<int>(m_vars.size());
      result.constraint_count = m_constraint_count;

      if (!solve_info.accepted) {
        std::ostringstream oss;
        oss << m_backend_name << "_milp_no_solution(status="
            << result.solver_status
            << ",has_solution=" << solve_info.has_solution
            << ",sol_count=" << solve_info.solution_count << ")";
        result.reason = oss.str();
        return result;
      }

      const auto values =
          (m_repair_enabled && m_cached_repair_values.has_value())
              ? m_cached_repair_values.value()
              : collectValues();
      for (const auto &ctx : m_contexts) {
        result.routes[ctx.request.net_id] = decodeRoute(ctx, values);
      }
      if (!validateBatch(result)) {
        return result;
      }

      if (m_repair_enabled) {
        finalizeRepairResult(values, result);
      }

      result.success = true;
      return result;
    } catch (const MDOException &e) {
      result.reason = std::string("mindopt_exception:") + e.getMessage();
      return result;
    } catch (const std::exception &e) {
      result.reason = std::string("milp_exception:") + e.what();
      return result;
    }
  }

private:
  std::string addVar(const std::string &name, double lb, double ub,
                     MilpVarType type) {
    std::string actual = name;
    int suffix = 0;
    while (m_vars.find(actual) != m_vars.end()) {
      actual = name + "_" + std::to_string(++suffix);
    }
    m_vars[actual] = m_backend->addVar(lb, ub, type, actual);
    m_bounds[actual] = {lb, ub};
    return actual;
  }

  std::string addBinary(const std::string &name) {
    return addVar(name, 0.0, 1.0, MilpVarType::Binary);
  }

  void addLinearConstraint(const LinearExpr &expr, MilpConstraintSense sense,
                           double rhs, const std::string &name) {
    m_backend->addConstraint(expr.toTerms(m_vars), sense, rhs - expr.constant,
                             name);
    ++m_constraint_count;
  }

  void addLe(const LinearExpr &expr, double rhs, const std::string &name) {
    addLinearConstraint(expr, MilpConstraintSense::LessEqual, rhs, name);
  }

  void addGe(const LinearExpr &expr, double rhs, const std::string &name) {
    addLinearConstraint(expr, MilpConstraintSense::GreaterEqual, rhs, name);
  }

  void addEq(const LinearExpr &expr, double rhs, const std::string &name) {
    addLinearConstraint(expr, MilpConstraintSense::Equal, rhs, name);
  }

  void addLe(const LinearExpr &lhs, const LinearExpr &rhs,
             const std::string &name) {
    addLe(lhs - rhs, 0.0, name);
  }

  void addGe(const LinearExpr &lhs, const LinearExpr &rhs,
             const std::string &name) {
    addGe(lhs - rhs, 0.0, name);
  }

  void addEq(const LinearExpr &lhs, const LinearExpr &rhs,
             const std::string &name) {
    addEq(lhs - rhs, 0.0, name);
  }

  void addOneHot(const std::vector<std::string> &names,
                 const std::string &prefix) {
    LinearExpr sum;
    for (const auto &name : names) {
      sum = sum + LinearExpr::variable(name);
    }
    addEq(sum, 1.0, prefix + "__one_hot");
  }

  double lowerBound(const LinearExpr &expr) const {
    return expr.bound(m_bounds).first;
  }

  double upperBound(const LinearExpr &expr) const {
    return expr.bound(m_bounds).second;
  }

  bool requestUsesSide(const GridRouteRequest &request, Direction side) const {
    return request.start_edge == side || request.end_edge == side;
  }

  LinearExpr requestSideExpr(const RequestContext &ctx, Direction side) const {
    const auto it = ctx.side_exprs.find(side);
    if (it == ctx.side_exprs.end()) {
      throw std::runtime_error("missing_side_expr(side=" +
                               std::to_string(static_cast<int>(side)) +
                               ",net=" + std::to_string(ctx.request.net_id) +
                               ")");
    }
    return it->second;
  }

  bool requestSideExprIfPresent(const RequestContext &ctx, Direction side,
                                LinearExpr &expr) const {
    const auto it = ctx.side_exprs.find(side);
    if (it == ctx.side_exprs.end()) {
      return false;
    }
    expr = it->second;
    return true;
  }

  ThroughMode fixedVerticalMode(const RequestContext &ctx) const {
    const double u = coordForSide(ctx.request, Direction::UP);
    const double d = coordForSide(ctx.request, Direction::DOWN);
    if (std::abs(d - u) <= 1e-6) {
      return ThroughMode::Zero;
    }
    return (d > u) ? ThroughMode::Pos : ThroughMode::Neg;
  }

  ThroughMode fixedHorizontalMode(const RequestContext &ctx) const {
    const double l = coordForSide(ctx.request, Direction::LEFT);
    const double r = coordForSide(ctx.request, Direction::RIGHT);
    if (std::abs(r - l) <= 1e-6) {
      return ThroughMode::Zero;
    }
    return (r > l) ? ThroughMode::Pos : ThroughMode::Neg;
  }

  bool hasModeVars(const RequestContext &ctx) const {
    return !ctx.mode_pos_var.empty() || !ctx.mode_zero_var.empty() ||
           !ctx.mode_neg_var.empty();
  }

  LinearExpr activeVarExpr(const std::string &name) const {
    return name.empty() ? LinearExpr::constantExpr(0.0)
                        : LinearExpr::variable(name);
  }

  void addEqGated(const LinearExpr &lhs, const LinearExpr &rhs,
                  const std::string &active_var, const std::string &name) {
    if (active_var.empty()) {
      addEq(lhs, rhs, name);
      return;
    }
    const LinearExpr diff = lhs - rhs;
    const auto diff_bounds = diff.bound(m_bounds);
    const double relax =
        std::max(std::abs(diff_bounds.first), std::abs(diff_bounds.second));
    LinearExpr upper = LinearExpr::constantExpr(relax) -
                       relax * LinearExpr::variable(active_var);
    LinearExpr lower = -upper;
    addLe(diff - upper, 0.0, name + "__ub");
    addGe(diff - lower, 0.0, name + "__lb");
  }

  void addAbsVarLeGated(const LinearExpr &target, const LinearExpr &expr,
                        const std::string &prefix,
                        const LinearExpr &inactive) {
    const auto expr_bounds = expr.bound(m_bounds);
    const double upper =
        std::max(std::abs(expr_bounds.first), std::abs(expr_bounds.second));
    const std::string sign = addBinary(prefix + "__sign");
    LinearExpr pos_rhs = expr + upper * (1.0 - LinearExpr::variable(sign) +
                                         inactive);
    addLe(target - pos_rhs, 0.0, prefix + "__pos");
    LinearExpr neg_rhs = -expr + upper * (LinearExpr::variable(sign) + inactive);
    addLe(target - neg_rhs, 0.0, prefix + "__neg");
  }

  LinearExpr localToEdgeExpr(const GridRouteMutableEndpoint &endpoint,
                             const LinearExpr &local_expr) const {
    if (endpoint.edge_coord.type == GridEdgeType::VERTICAL) {
      return LinearExpr::constantExpr(endpoint.edge_length) - local_expr;
    }
    return local_expr;
  }

  void initializeRepairContext() {
    if (!m_repair_enabled) {
      return;
    }
    m_mutable_endpoints.clear();
    m_mutable_endpoint_list.clear();
    m_repair_sum_z_expr = LinearExpr{};
    m_repair_sum_a_expr = LinearExpr{};

    for (const auto &endpoint : m_batch.repair_context.mutable_endpoints) {
      const auto key = std::make_pair(endpoint.net_id, endpoint.side);
      MutableEndpointVar model;
      model.spec = endpoint;
      const std::string prefix =
          "repair_net" + std::to_string(endpoint.net_id) + "_side" +
          std::to_string(static_cast<int>(endpoint.side));
      model.coord_var = addVar(prefix + "__coord", endpoint.local_lower_bound,
                               endpoint.local_upper_bound, MilpVarType::Integer);
      const double delta_lb = endpoint.local_lower_bound - endpoint.local_current;
      const double delta_ub = endpoint.local_upper_bound - endpoint.local_current;
      model.delta_var =
          addVar(prefix + "__delta", delta_lb, delta_ub, MilpVarType::Integer);
      model.abs_var = addVar(prefix + "__abs", 0.0,
                             std::max(std::abs(delta_lb), std::abs(delta_ub)),
                             MilpVarType::Integer);
      model.change_var = addBinary(prefix + "__changed");
      model.local_expr = LinearExpr::variable(model.coord_var);
      model.edge_expr = localToEdgeExpr(endpoint, model.local_expr);

      addEq(LinearExpr::variable(model.delta_var),
            model.local_expr - endpoint.local_current,
            prefix + "__delta_def");
      addGe(LinearExpr::variable(model.abs_var),
            LinearExpr::variable(model.delta_var), prefix + "__abs_pos");
      addGe(LinearExpr::variable(model.abs_var),
            -LinearExpr::variable(model.delta_var), prefix + "__abs_neg");
      const double max_shift =
          std::max(std::abs(delta_lb), std::abs(delta_ub));
      addLe(LinearExpr::variable(model.abs_var),
            max_shift * LinearExpr::variable(model.change_var),
            prefix + "__activate");

      m_repair_sum_z_expr =
          m_repair_sum_z_expr + LinearExpr::variable(model.change_var);
      m_repair_sum_a_expr =
          m_repair_sum_a_expr + LinearExpr::variable(model.abs_var);
      auto inserted = m_mutable_endpoints.emplace(key, model);
      if (!inserted.second) {
        throw std::runtime_error("duplicate mutable endpoint for net=" +
                                 std::to_string(endpoint.net_id));
      }
    }
    for (auto &kv : m_mutable_endpoints) {
      m_mutable_endpoint_list.push_back(&kv.second);
    }
  }

  LinearExpr inactiveExpr(const std::vector<std::string> &active_vars,
                          const std::string &choose_var = "",
                          int choose_state = -1) const {
    LinearExpr expr;
    for (const auto &name : active_vars) {
      if (!name.empty()) {
        expr = expr + 1.0 - LinearExpr::variable(name);
      }
    }
    if (!choose_var.empty() && choose_state >= 0) {
      if (choose_state == 0) {
        expr = expr + LinearExpr::variable(choose_var);
      } else {
        expr = expr + 1.0 - LinearExpr::variable(choose_var);
      }
    }
    return expr;
  }

  void addAbsGe(const LinearExpr &expr, double gap,
                const std::string &prefix,
                const std::vector<std::string> &active_vars = {}) {
    const auto expr_bounds = expr.bound(m_bounds);
    const double m_left = std::max(0.0, expr_bounds.second + gap);
    const double m_right = std::max(0.0, gap - expr_bounds.first);
    const std::string sign = addBinary(prefix + "__abs_sign");
    const LinearExpr inactive = inactiveExpr(active_vars);

    LinearExpr rhs_left = LinearExpr::constantExpr(-gap);
    rhs_left = rhs_left + m_left * LinearExpr::variable(sign);
    rhs_left = rhs_left + m_left * inactive;
    addLe(expr - rhs_left, 0.0, prefix + "__abs_left");

    LinearExpr right_relax = LinearExpr::constantExpr(1.0) -
                             LinearExpr::variable(sign) + inactive;
    LinearExpr rhs_right = LinearExpr::constantExpr(gap);
    rhs_right = rhs_right + -m_right * right_relax;
    addGe(expr - rhs_right, 0.0, prefix + "__abs_right");
  }

  void addAbsGeGated(const LinearExpr &expr, double gap,
                     const std::string &prefix,
                     const LinearExpr &inactive) {
    const auto expr_bounds = expr.bound(m_bounds);
    if (expr_bounds.first >= gap - 1e-9 || expr_bounds.second <= -gap + 1e-9) {
      return;
    }
    const bool allow_neg = expr_bounds.first <= -gap + 1e-9;
    const bool allow_pos = expr_bounds.second >= gap - 1e-9;
    if (!allow_neg && !allow_pos) {
      addGe(inactive, 1.0, prefix + "__abs_impossible");
      return;
    }
    if (allow_pos && !allow_neg) {
      addLinearGeGated(expr, gap, prefix + "__abs_pos_only", inactive);
      return;
    }
    if (allow_neg && !allow_pos) {
      addLinearGeGated(-expr, gap, prefix + "__abs_neg_only", inactive);
      return;
    }
    const double m_left = std::max(0.0, expr_bounds.second + gap);
    const double m_right = std::max(0.0, gap - expr_bounds.first);
    const std::string sign = addBinary(prefix + "__abs_sign");

    LinearExpr rhs_left = LinearExpr::constantExpr(-gap);
    rhs_left = rhs_left + m_left * LinearExpr::variable(sign);
    rhs_left = rhs_left + m_left * inactive;
    addLe(expr - rhs_left, 0.0, prefix + "__abs_left");

    LinearExpr right_relax = LinearExpr::constantExpr(1.0) -
                             LinearExpr::variable(sign) + inactive;
    LinearExpr rhs_right = LinearExpr::constantExpr(gap);
    rhs_right = rhs_right + -m_right * right_relax;
    addGe(expr - rhs_right, 0.0, prefix + "__abs_right");
  }

  void addDistIntervalGe(const LinearExpr &expr, const LinearExpr &lo,
                         const LinearExpr &hi, double gap,
                         const std::string &prefix,
                         const std::vector<std::string> &active_vars,
                         const std::string &choose_var = "",
                         int choose_state = -1) {
    const LinearExpr left = expr - lo;
    const LinearExpr right = expr - hi;
    const auto left_bounds = left.bound(m_bounds);
    const auto right_bounds = right.bound(m_bounds);
    const double m_left = std::max(0.0, left_bounds.second + gap);
    const double m_right = std::max(0.0, gap - right_bounds.first);
    const std::string side = addBinary(prefix + "__side");
    const LinearExpr inactive =
        inactiveExpr(active_vars, choose_var, choose_state);

    LinearExpr left_rhs = LinearExpr::constantExpr(-gap);
    left_rhs = left_rhs + m_left * LinearExpr::variable(side);
    left_rhs = left_rhs + m_left * inactive;
    addLe(left - left_rhs, 0.0, prefix + "__left");

    LinearExpr right_relax = LinearExpr::constantExpr(1.0) -
                             LinearExpr::variable(side) + inactive;
    LinearExpr right_rhs = LinearExpr::constantExpr(gap);
    right_rhs = right_rhs + -m_right * right_relax;
    addGe(right - right_rhs, 0.0, prefix + "__right");
  }

  void addDistIntervalGeGated(const LinearExpr &expr, const LinearExpr &lo,
                              const LinearExpr &hi, double gap,
                              const std::string &prefix,
                              const LinearExpr &inactive) {
    const LinearExpr left = expr - lo;
    const LinearExpr right = expr - hi;
    const auto left_bounds = left.bound(m_bounds);
    const auto right_bounds = right.bound(m_bounds);
    const double m_left = std::max(0.0, left_bounds.second + gap);
    const double m_right = std::max(0.0, gap - right_bounds.first);
    const std::string side = addBinary(prefix + "__side");

    LinearExpr left_rhs = LinearExpr::constantExpr(-gap);
    left_rhs = left_rhs + m_left * LinearExpr::variable(side);
    left_rhs = left_rhs + m_left * inactive;
    addLe(left - left_rhs, 0.0, prefix + "__left");

    LinearExpr right_relax = LinearExpr::constantExpr(1.0) -
                             LinearExpr::variable(side) + inactive;
    LinearExpr right_rhs = LinearExpr::constantExpr(gap);
    right_rhs = right_rhs + -m_right * right_relax;
    addGe(right - right_rhs, 0.0, prefix + "__right");
  }

  void addLinearGeGated(const LinearExpr &expr, double gap,
                        const std::string &prefix,
                        const LinearExpr &inactive) {
    const auto expr_bounds = expr.bound(m_bounds);
    const double relax = std::max(0.0, gap - expr_bounds.first);
    LinearExpr rhs = LinearExpr::constantExpr(gap) + -relax * inactive;
    addGe(expr - rhs, 0.0, prefix + "__ge");
  }

  int endpointDepth(const GridRouteRequest &request, bool start) const {
    const Direction edge = start ? request.start_edge : request.end_edge;
    switch (edge) {
    case Direction::LEFT:
    case Direction::RIGHT:
      return request.grid_width;
    case Direction::UP:
    case Direction::DOWN:
      return request.grid_height;
    }
    return 0;
  }

  int endpointMin(const GridRouteRequest &request, bool start) const {
    if (start && isCornerStartPath(request.path_type)) {
      return 0;
    }
    const int required_inset = start ? request.start_inset : request.end_inset;
    const int min_required =
        std::max({1, m_consts.min_axis_stub, required_inset});
    return std::min(min_required, endpointDepth(request, start));
  }

  double cornerTurnAxisMin(const GridRouteRequest &request, bool start) const {
    if (start && isCornerStartPath(request.path_type)) {
      return 0.0;
    }
    const int required_inset = start ? request.start_inset : request.end_inset;
    // `request.min_straight_len` already carries the live corner-start trailing
    // axis floor (`min_pitch / 2` in top-level terms), so do not halve it
    // again inside detailed realization.
    const double min_required =
        std::max(static_cast<double>(m_consts.min_axis_stub),
                 static_cast<double>(required_inset));
    return std::min(min_required,
                    static_cast<double>(endpointDepth(request, start)));
  }

  double diagProjectionMin(const GridRouteRequest &request) const {
    if (request.path_type == NetPathTypeInGrid::L_TO_D ||
        request.path_type == NetPathTypeInGrid::R_TO_D) {
      return static_cast<double>(std::max(1, request.min_pitch)) / kSqrt2;
    }
    return m_consts.m_diag_proj;
  }

  double diagTopologyFloor(const GridRouteRequest &request,
                           double available_proj) const {
    if (available_proj <= 0.0) {
      return 0.0;
    }
    return std::min(available_proj, diagProjectionMin(request));
  }

  void addGatedGe(const LinearExpr &lhs, double rhs, const std::string &z,
                  const std::string &name) {
    LinearExpr gated_rhs = LinearExpr::constantExpr(rhs - m_consts.mode_big_m);
    gated_rhs = gated_rhs + m_consts.mode_big_m * LinearExpr::variable(z);
    addGe(lhs - gated_rhs, 0.0, name);
  }

  void addGatedConstGe(double lhs, double rhs, const std::string &z,
                       const std::string &name) {
    LinearExpr gated_rhs = LinearExpr::constantExpr(rhs - m_consts.mode_big_m);
    gated_rhs = gated_rhs + m_consts.mode_big_m * LinearExpr::variable(z);
    addGe(LinearExpr::constantExpr(lhs) - gated_rhs, 0.0, name);
  }

  void addGatedConstLe(double lhs, double rhs, const std::string &z,
                       const std::string &name) {
    LinearExpr gated_rhs = LinearExpr::constantExpr(rhs);
    gated_rhs = gated_rhs + -m_consts.mode_big_m * LinearExpr::variable(z);
    addLe(LinearExpr::constantExpr(lhs) - gated_rhs, 0.0, name);
  }

  RequestContext buildRequestContext(int index,
                                     const GridRouteRequest &request) {
    RequestContext ctx;
    ctx.request_id =
        "r" + std::to_string(index) + "_net" + std::to_string(request.net_id);
    ctx.request = request;
    ctx.request.grid_width = m_consts.width;
    ctx.request.grid_height = m_consts.height;
    for (Direction side :
         {Direction::UP, Direction::DOWN, Direction::LEFT, Direction::RIGHT}) {
      if (!requestUsesSide(request, side)) {
        continue;
      }
      const auto mutable_it =
          m_mutable_endpoints.find(std::make_pair(request.net_id, side));
      if (mutable_it != m_mutable_endpoints.end()) {
        ctx.side_exprs[side] = mutable_it->second.local_expr;
      } else {
        ctx.side_exprs[side] = LinearExpr::constantExpr(coordForSide(request, side));
      }
      ctx.original_side_coords[side] = coordForSide(request, side);
      ctx.present_sides.insert(side);
    }

    switch (request.path_type) {
    case NetPathTypeInGrid::U_TO_D:
      buildUToD(ctx);
      break;
    case NetPathTypeInGrid::L_TO_R:
    case NetPathTypeInGrid::R_TO_L:
      buildLToRCommon(ctx);
      break;
    case NetPathTypeInGrid::L_TO_D:
      buildLToD(ctx);
      break;
    case NetPathTypeInGrid::R_TO_D:
      buildRToD(ctx);
      break;
    case NetPathTypeInGrid::UL_TO_D:
      buildULToD(ctx);
      break;
    case NetPathTypeInGrid::UR_TO_D:
      buildURToD(ctx);
      break;
    case NetPathTypeInGrid::UL_TO_R:
      buildULToR(ctx);
      break;
    case NetPathTypeInGrid::UR_TO_L:
      buildURToL(ctx);
      break;
    default:
      throw std::runtime_error("unsupported path type for grid MILP");
    }
    filterDegeneratePrimitives(ctx);
    return ctx;
  }

  void filterDegeneratePrimitives(RequestContext &ctx) const {
    std::vector<PrimitiveExpr> filtered;
    filtered.reserve(ctx.primitives.size());
    for (const auto &primitive : ctx.primitives) {
      const LinearExpr span = primitive.hi - primitive.lo;
      const auto span_bounds = span.bound(m_bounds);
      if (span_bounds.second <= 1e-6) {
        continue;
      }
      filtered.push_back(primitive);
    }
    ctx.primitives = std::move(filtered);
    if (ctx.primitives.empty()) {
      throw std::runtime_error("all primitives degenerated for " +
                               ctx.request_id);
    }
  }

  void buildUToD(RequestContext &ctx) {
    const auto &request = ctx.request;
    const std::string &id = ctx.request_id;
    const int start_min = endpointMin(request, true);
    const int end_min = endpointMin(request, false);
    if (!m_repair_enabled) {
      const double u = coordForSide(request, Direction::UP);
      const double d = coordForSide(request, Direction::DOWN);
      switch (inferVerticalThroughMode(request)) {
      case ThroughMode::Pos: {
        const std::string b_name =
            addVar(id + "__b", 0.0, m_consts.height, MilpVarType::Integer);
        ctx.vars = {b_name};
        const LinearExpr b = LinearExpr::variable(b_name);
        addGe(b, static_cast<double>(start_min), id + "__b_min_pos");
        addGe(LinearExpr::constantExpr(m_consts.height) - b - (d - u),
              static_cast<double>(end_min), id + "__exit_pos");
        ctx.primitives = {
            {id + "__v_u", id, request.net_id, PrimitiveKind::V,
             LinearExpr::constantExpr(0.0), b, LinearExpr::constantExpr(u), {},
             {}, {}, ""},
            {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS,
             LinearExpr::constantExpr(u), LinearExpr::constantExpr(d), {}, {},
             b - u, {}, "", true},
            {id + "__v_d", id, request.net_id, PrimitiveKind::V, b + (d - u),
             LinearExpr::constantExpr(m_consts.height),
             LinearExpr::constantExpr(d), {}, {}, {}, ""}};
        break;
      }
      case ThroughMode::Neg: {
        const std::string b_name =
            addVar(id + "__b", 0.0, m_consts.height, MilpVarType::Integer);
        ctx.vars = {b_name};
        const LinearExpr b = LinearExpr::variable(b_name);
        addGe(b, static_cast<double>(start_min), id + "__b_min_neg");
        addGe(LinearExpr::constantExpr(m_consts.height) - b - (u - d),
              static_cast<double>(end_min), id + "__exit_neg");
        ctx.primitives = {
            {id + "__v_u", id, request.net_id, PrimitiveKind::V,
             LinearExpr::constantExpr(0.0), b, LinearExpr::constantExpr(u), {},
             {}, {}, ""},
            {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG,
             LinearExpr::constantExpr(d), LinearExpr::constantExpr(u), {}, {},
             {}, b + u, "", true},
            {id + "__v_d", id, request.net_id, PrimitiveKind::V, b + (u - d),
             LinearExpr::constantExpr(m_consts.height),
             LinearExpr::constantExpr(d), {}, {}, {}, ""}};
        break;
      }
      case ThroughMode::Zero:
        ctx.vars.clear();
        ctx.primitives = {{id + "__v_ud", id, request.net_id, PrimitiveKind::V,
                           LinearExpr::constantExpr(0.0),
                           LinearExpr::constantExpr(m_consts.height),
                           LinearExpr::constantExpr(u), {}, {}, {}, ""}};
        break;
      }
      return;
    }

    const LinearExpr u = requestSideExpr(ctx, Direction::UP);
    const LinearExpr d = requestSideExpr(ctx, Direction::DOWN);
    const LinearExpr delta = d - u;
    const auto delta_bounds = delta.bound(m_bounds);
    const bool allow_pos = delta_bounds.second >= 1.0 - 1e-9;
    const bool allow_neg = delta_bounds.first <= -1.0 + 1e-9;
    const bool allow_zero =
        delta_bounds.first <= 1e-9 && delta_bounds.second >= -1e-9;

    if (allow_zero && !allow_pos && !allow_neg) {
      addEq(delta, 0.0, id + "__delta_zero");
      ctx.vars.clear();
      ctx.path_length_expr = LinearExpr::constantExpr(m_consts.height);
      ctx.primitives = {
          {id + "__v_ud", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(0.0),
           LinearExpr::constantExpr(m_consts.height), u, {}, {}, {}, ""}};
      return;
    }

    if (allow_pos && !allow_zero && !allow_neg) {
      const double b_lb = static_cast<double>(start_min);
      const double b_ub =
          std::max(b_lb, static_cast<double>(m_consts.height - end_min) -
                             std::max(1.0, delta_bounds.first));
      const std::string b_name =
          addVar(id + "__b", b_lb, std::min(static_cast<double>(m_consts.height), b_ub),
                 MilpVarType::Integer);
      ctx.vars = {b_name};
      const LinearExpr b = LinearExpr::variable(b_name);
      addGe(delta, 1.0, id + "__delta_pos");
      addGe(b, static_cast<double>(start_min), id + "__b_min_pos");
      addGe(LinearExpr::constantExpr(m_consts.height) - b - delta,
            static_cast<double>(end_min), id + "__exit_pos");
      ctx.path_length_expr = LinearExpr::constantExpr(m_consts.height) +
                             (kSqrt2 - 1.0) * delta;
      ctx.primitives = {
          {id + "__v_u_pos", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(0.0), b, u, {}, {}, {}, ""},
          {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS, u, d, {},
           {}, b - u, {}, "", true},
          {id + "__v_d_pos", id, request.net_id, PrimitiveKind::V, b + delta,
           LinearExpr::constantExpr(m_consts.height), d, {}, {}, {}, ""}};
      return;
    }

    if (allow_neg && !allow_zero && !allow_pos) {
      const double b_lb = static_cast<double>(start_min);
      const double b_ub =
          std::max(b_lb, static_cast<double>(m_consts.height - end_min) -
                             std::max(1.0, -delta_bounds.second));
      const std::string b_name =
          addVar(id + "__b", b_lb, std::min(static_cast<double>(m_consts.height), b_ub),
                 MilpVarType::Integer);
      ctx.vars = {b_name};
      const LinearExpr b = LinearExpr::variable(b_name);
      addGe(-delta, 1.0, id + "__delta_neg");
      addGe(b, static_cast<double>(start_min), id + "__b_min_neg");
      addGe(LinearExpr::constantExpr(m_consts.height) - b + delta,
            static_cast<double>(end_min), id + "__exit_neg");
      ctx.path_length_expr = LinearExpr::constantExpr(m_consts.height) -
                             (kSqrt2 - 1.0) * delta;
      ctx.primitives = {
          {id + "__v_u_neg", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(0.0), b, u, {}, {}, {}, ""},
          {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG, d, u, {},
           {}, {}, b + u, "", true},
          {id + "__v_d_neg", id, request.net_id, PrimitiveKind::V, b - delta,
           LinearExpr::constantExpr(m_consts.height), d, {}, {}, {}, ""}};
      return;
    }

    const std::string b_name =
        addVar(id + "__b", 0.0, m_consts.height, MilpVarType::Integer);
    ctx.vars = {b_name};
    const LinearExpr b = LinearExpr::variable(b_name);
    std::vector<std::string> mode_vars;
    if (allow_pos) {
      ctx.mode_pos_var = addBinary(id + "__z_u_pos");
      mode_vars.push_back(ctx.mode_pos_var);
    }
    if (allow_zero) {
      ctx.mode_zero_var = addBinary(id + "__z_u_zero");
      mode_vars.push_back(ctx.mode_zero_var);
    }
    if (allow_neg) {
      ctx.mode_neg_var = addBinary(id + "__z_u_neg");
      mode_vars.push_back(ctx.mode_neg_var);
    }
    addOneHot(mode_vars, id + "__u_mode");

    const double len_ub =
        static_cast<double>(m_consts.height) +
        (kSqrt2 - 1.0) * static_cast<double>(m_consts.width);
    const std::string len_name =
        addVar(id + "__path_len", static_cast<double>(m_consts.height), len_ub,
               MilpVarType::Continuous);
    ctx.path_length_expr = LinearExpr::variable(len_name);

    if (allow_pos) {
      const LinearExpr inactive_pos =
          LinearExpr::constantExpr(1.0) - LinearExpr::variable(ctx.mode_pos_var);
      addLinearGeGated(delta, 1.0, id + "__delta_pos", inactive_pos);
      addLinearGeGated(b, static_cast<double>(start_min), id + "__b_min_pos",
                       inactive_pos);
      addLinearGeGated(LinearExpr::constantExpr(m_consts.height) - b - delta,
                       static_cast<double>(end_min), id + "__exit_pos",
                       inactive_pos);
      addEqGated(ctx.path_length_expr,
                 LinearExpr::constantExpr(m_consts.height) +
                     (kSqrt2 - 1.0) * delta,
                 ctx.mode_pos_var, id + "__path_len_pos");
      ctx.primitives.push_back(
          {id + "__v_u_pos", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(0.0), b, u, {}, {}, {}, ctx.mode_pos_var});
      ctx.primitives.push_back(
          {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS, u, d, {},
           {}, b - u, {}, ctx.mode_pos_var, true});
      ctx.primitives.push_back(
          {id + "__v_d_pos", id, request.net_id, PrimitiveKind::V, b + delta,
           LinearExpr::constantExpr(m_consts.height), d, {}, {}, {},
           ctx.mode_pos_var});
    }
    if (allow_neg) {
      const LinearExpr inactive_neg =
          LinearExpr::constantExpr(1.0) - LinearExpr::variable(ctx.mode_neg_var);
      addLinearGeGated(-delta, 1.0, id + "__delta_neg", inactive_neg);
      addLinearGeGated(b, static_cast<double>(start_min), id + "__b_min_neg",
                       inactive_neg);
      addLinearGeGated(LinearExpr::constantExpr(m_consts.height) - b + delta,
                       static_cast<double>(end_min), id + "__exit_neg",
                       inactive_neg);
      addEqGated(ctx.path_length_expr,
                 LinearExpr::constantExpr(m_consts.height) -
                     (kSqrt2 - 1.0) * delta,
                 ctx.mode_neg_var, id + "__path_len_neg");
      ctx.primitives.push_back(
          {id + "__v_u_neg", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(0.0), b, u, {}, {}, {}, ctx.mode_neg_var});
      ctx.primitives.push_back(
          {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG, d, u, {},
           {}, {}, b + u, ctx.mode_neg_var, true});
      ctx.primitives.push_back(
          {id + "__v_d_neg", id, request.net_id, PrimitiveKind::V, b - delta,
           LinearExpr::constantExpr(m_consts.height), d, {}, {}, {},
           ctx.mode_neg_var});
    }
    if (allow_zero) {
      addEqGated(delta, LinearExpr::constantExpr(0.0), ctx.mode_zero_var,
                 id + "__delta_zero");
      addEqGated(ctx.path_length_expr,
                 LinearExpr::constantExpr(m_consts.height), ctx.mode_zero_var,
                 id + "__path_len_zero");
      ctx.primitives.push_back(
          {id + "__v_ud", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(0.0),
           LinearExpr::constantExpr(m_consts.height), u, {}, {}, {},
           ctx.mode_zero_var});
    }
  }

  void buildLToRCommon(RequestContext &ctx) {
    const auto &request = ctx.request;
    const std::string &id = ctx.request_id;
    const int start_min = endpointMin(request, true);
    const int end_min = endpointMin(request, false);
    if (!m_repair_enabled) {
      const double l = coordForSide(request, Direction::LEFT);
      const double r = coordForSide(request, Direction::RIGHT);
      switch (inferHorizontalThroughMode(request)) {
      case ThroughMode::Pos: {
        const std::string a_name =
            addVar(id + "__a", 0.0, m_consts.width, MilpVarType::Integer);
        ctx.vars = {a_name};
        const LinearExpr a = LinearExpr::variable(a_name);
        addGe(a, static_cast<double>(start_min), id + "__a_min_pos");
        addGe(LinearExpr::constantExpr(m_consts.width) - a - (r - l),
              static_cast<double>(end_min), id + "__exit_pos");
        ctx.primitives = {
            {id + "__h_l", id, request.net_id, PrimitiveKind::H,
             LinearExpr::constantExpr(0.0), a, {}, LinearExpr::constantExpr(l),
             {}, {}, ""},
            {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS, a,
             a + (r - l), {}, {}, LinearExpr::constantExpr(l) - a, {}, "",
             true},
            {id + "__h_r", id, request.net_id, PrimitiveKind::H, a + (r - l),
             LinearExpr::constantExpr(m_consts.width), {},
             LinearExpr::constantExpr(r), {}, {}, ""}};
        break;
      }
      case ThroughMode::Neg: {
        const std::string a_name =
            addVar(id + "__a", 0.0, m_consts.width, MilpVarType::Integer);
        ctx.vars = {a_name};
        const LinearExpr a = LinearExpr::variable(a_name);
        addGe(a, static_cast<double>(start_min), id + "__a_min_neg");
        addGe(LinearExpr::constantExpr(m_consts.width) - a - (l - r),
              static_cast<double>(end_min), id + "__exit_neg");
        ctx.primitives = {
            {id + "__h_l", id, request.net_id, PrimitiveKind::H,
             LinearExpr::constantExpr(0.0), a, {}, LinearExpr::constantExpr(l),
             {}, {}, ""},
            {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG, a,
             a + (l - r), {}, {}, {}, LinearExpr::constantExpr(l) + a, "",
             true},
            {id + "__h_r", id, request.net_id, PrimitiveKind::H, a + (l - r),
             LinearExpr::constantExpr(m_consts.width), {},
             LinearExpr::constantExpr(r), {}, {}, ""}};
        break;
      }
      case ThroughMode::Zero:
        ctx.vars.clear();
        ctx.primitives = {{id + "__h_lr", id, request.net_id, PrimitiveKind::H,
                           LinearExpr::constantExpr(0.0),
                           LinearExpr::constantExpr(m_consts.width), {},
                           LinearExpr::constantExpr(l), {}, {}, ""}};
        break;
      }
      return;
    }

    const LinearExpr l = requestSideExpr(ctx, Direction::LEFT);
    const LinearExpr r = requestSideExpr(ctx, Direction::RIGHT);
    const LinearExpr delta = r - l;
    const auto delta_bounds = delta.bound(m_bounds);
    const bool allow_pos = delta_bounds.second >= 1.0 - 1e-9;
    const bool allow_neg = delta_bounds.first <= -1.0 + 1e-9;
    const bool allow_zero =
        delta_bounds.first <= 1e-9 && delta_bounds.second >= -1e-9;

    if (allow_zero && !allow_pos && !allow_neg) {
      addEq(delta, 0.0, id + "__delta_zero");
      ctx.vars.clear();
      ctx.path_length_expr = LinearExpr::constantExpr(m_consts.width);
      ctx.primitives = {
          {id + "__h_lr", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(0.0),
           LinearExpr::constantExpr(m_consts.width), {}, l, {}, {}, ""}};
      return;
    }

    if (allow_pos && !allow_zero && !allow_neg) {
      const double a_lb = static_cast<double>(start_min);
      const double a_ub =
          std::max(a_lb, static_cast<double>(m_consts.width - end_min) -
                             std::max(1.0, delta_bounds.first));
      const std::string a_name =
          addVar(id + "__a", a_lb, std::min(static_cast<double>(m_consts.width), a_ub),
                 MilpVarType::Integer);
      ctx.vars = {a_name};
      const LinearExpr a = LinearExpr::variable(a_name);
      addGe(delta, 1.0, id + "__delta_pos");
      addGe(a, static_cast<double>(start_min), id + "__a_min_pos");
      addGe(LinearExpr::constantExpr(m_consts.width) - a - delta,
            static_cast<double>(end_min), id + "__exit_pos");
      ctx.path_length_expr = LinearExpr::constantExpr(m_consts.width) +
                             (kSqrt2 - 1.0) * delta;
      ctx.primitives = {
          {id + "__h_l_pos", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(0.0), a, {}, l, {}, {}, ""},
          {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS, a,
           a + delta, {}, {}, l - a, {}, "", true},
          {id + "__h_r_pos", id, request.net_id, PrimitiveKind::H, a + delta,
           LinearExpr::constantExpr(m_consts.width), {}, r, {}, {}, ""}};
      return;
    }

    if (allow_neg && !allow_zero && !allow_pos) {
      const double a_lb = static_cast<double>(start_min);
      const double a_ub =
          std::max(a_lb, static_cast<double>(m_consts.width - end_min) -
                             std::max(1.0, -delta_bounds.second));
      const std::string a_name =
          addVar(id + "__a", a_lb, std::min(static_cast<double>(m_consts.width), a_ub),
                 MilpVarType::Integer);
      ctx.vars = {a_name};
      const LinearExpr a = LinearExpr::variable(a_name);
      addGe(-delta, 1.0, id + "__delta_neg");
      addGe(a, static_cast<double>(start_min), id + "__a_min_neg");
      addGe(LinearExpr::constantExpr(m_consts.width) - a + delta,
            static_cast<double>(end_min), id + "__exit_neg");
      ctx.path_length_expr = LinearExpr::constantExpr(m_consts.width) -
                             (kSqrt2 - 1.0) * delta;
      ctx.primitives = {
          {id + "__h_l_neg", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(0.0), a, {}, l, {}, {}, ""},
          {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG, a,
           a - delta, {}, {}, {}, l + a, "", true},
          {id + "__h_r_neg", id, request.net_id, PrimitiveKind::H, a - delta,
           LinearExpr::constantExpr(m_consts.width), {}, r, {}, {}, ""}};
      return;
    }

    const std::string a_name =
        addVar(id + "__a", 0.0, m_consts.width, MilpVarType::Integer);
    ctx.vars = {a_name};
    const LinearExpr a = LinearExpr::variable(a_name);
    std::vector<std::string> mode_vars;
    if (allow_pos) {
      ctx.mode_pos_var = addBinary(id + "__z_lr_pos");
      mode_vars.push_back(ctx.mode_pos_var);
    }
    if (allow_zero) {
      ctx.mode_zero_var = addBinary(id + "__z_lr_zero");
      mode_vars.push_back(ctx.mode_zero_var);
    }
    if (allow_neg) {
      ctx.mode_neg_var = addBinary(id + "__z_lr_neg");
      mode_vars.push_back(ctx.mode_neg_var);
    }
    addOneHot(mode_vars, id + "__lr_mode");

    const double len_ub =
        static_cast<double>(m_consts.width) +
        (kSqrt2 - 1.0) * static_cast<double>(m_consts.height);
    const std::string len_name =
        addVar(id + "__path_len", static_cast<double>(m_consts.width), len_ub,
               MilpVarType::Continuous);
    ctx.path_length_expr = LinearExpr::variable(len_name);

    if (allow_pos) {
      const LinearExpr inactive_pos =
          LinearExpr::constantExpr(1.0) - LinearExpr::variable(ctx.mode_pos_var);
      addLinearGeGated(delta, 1.0, id + "__delta_pos", inactive_pos);
      addLinearGeGated(a, static_cast<double>(start_min), id + "__a_min_pos",
                       inactive_pos);
      addLinearGeGated(LinearExpr::constantExpr(m_consts.width) - a - delta,
                       static_cast<double>(end_min), id + "__exit_pos",
                       inactive_pos);
      addEqGated(ctx.path_length_expr,
                 LinearExpr::constantExpr(m_consts.width) +
                     (kSqrt2 - 1.0) * delta,
                 ctx.mode_pos_var, id + "__path_len_pos");
      ctx.primitives.push_back(
          {id + "__h_l_pos", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(0.0), a, {}, l, {}, {}, ctx.mode_pos_var});
      ctx.primitives.push_back(
          {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS, a,
           a + delta, {}, {}, l - a, {}, ctx.mode_pos_var, true});
      ctx.primitives.push_back(
          {id + "__h_r_pos", id, request.net_id, PrimitiveKind::H, a + delta,
           LinearExpr::constantExpr(m_consts.width), {}, r, {}, {},
           ctx.mode_pos_var});
    }
    if (allow_neg) {
      const LinearExpr inactive_neg =
          LinearExpr::constantExpr(1.0) - LinearExpr::variable(ctx.mode_neg_var);
      addLinearGeGated(-delta, 1.0, id + "__delta_neg", inactive_neg);
      addLinearGeGated(a, static_cast<double>(start_min), id + "__a_min_neg",
                       inactive_neg);
      addLinearGeGated(LinearExpr::constantExpr(m_consts.width) - a + delta,
                       static_cast<double>(end_min), id + "__exit_neg",
                       inactive_neg);
      addEqGated(ctx.path_length_expr,
                 LinearExpr::constantExpr(m_consts.width) -
                     (kSqrt2 - 1.0) * delta,
                 ctx.mode_neg_var, id + "__path_len_neg");
      ctx.primitives.push_back(
          {id + "__h_l_neg", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(0.0), a, {}, l, {}, {}, ctx.mode_neg_var});
      ctx.primitives.push_back(
          {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG, a,
           a - delta, {}, {}, {}, l + a, ctx.mode_neg_var, true});
      ctx.primitives.push_back(
          {id + "__h_r_neg", id, request.net_id, PrimitiveKind::H, a - delta,
           LinearExpr::constantExpr(m_consts.width), {}, r, {}, {},
           ctx.mode_neg_var});
    }
    if (allow_zero) {
      addEqGated(delta, LinearExpr::constantExpr(0.0), ctx.mode_zero_var,
                 id + "__delta_zero");
      addEqGated(ctx.path_length_expr,
                 LinearExpr::constantExpr(m_consts.width), ctx.mode_zero_var,
                 id + "__path_len_zero");
      ctx.primitives.push_back(
          {id + "__h_lr", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(0.0),
           LinearExpr::constantExpr(m_consts.width), {}, l, {}, {},
           ctx.mode_zero_var});
    }
  }

  void buildLToD(RequestContext &ctx) {
    const auto &request = ctx.request;
    const std::string &id = ctx.request_id;
    const int start_min = endpointMin(request, true);
    const int end_min = endpointMin(request, false);
    if (!m_repair_enabled) {
      const double l = coordForSide(request, Direction::LEFT);
      const double d = coordForSide(request, Direction::DOWN);
      const double h_hi = std::max(0.0, d);
      const int start_slot_min = h_hi <= 0.0 ? 0 : start_min;
      const double max_tail = static_cast<double>(m_consts.height) - l;
      const int exit_min = max_tail <= 0.0 ? 0 : end_min;
      const std::string h_name =
          addVar(id + "__h", 0.0, h_hi, MilpVarType::Integer);
      ctx.vars = {h_name};
      const LinearExpr h = LinearExpr::variable(h_name);
      const double h_lb =
          std::max({0.0, static_cast<double>(start_slot_min),
                    l + d + static_cast<double>(exit_min) - m_consts.height});
      const double available_proj = std::max(0.0, d - h_lb);
      addGe(h, static_cast<double>(start_slot_min), id + "__h_min");
      addGe(LinearExpr::constantExpr(d) - h,
            diagTopologyFloor(request, available_proj),
            id + "__diag_topology_min");
      addGe(LinearExpr::constantExpr(m_consts.height - l - d) + h,
            static_cast<double>(exit_min), id + "__exit_min");
      ctx.primitives = {
          {id + "__h_l", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(0.0), h, {}, LinearExpr::constantExpr(l), {},
           {}, ""},
          {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS, h,
           LinearExpr::constantExpr(d), {}, {}, LinearExpr::constantExpr(l) - h,
           {}, "", true},
          {id + "__v_d", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(l + d) - h,
           LinearExpr::constantExpr(m_consts.height),
           LinearExpr::constantExpr(d), {}, {}, {}, ""}};
      return;
    }

    const LinearExpr l = requestSideExpr(ctx, Direction::LEFT);
    const LinearExpr d = requestSideExpr(ctx, Direction::DOWN);
    const std::string h_name =
        addVar(id + "__h", 0.0, m_consts.width, MilpVarType::Integer);
    ctx.vars = {h_name};
    const LinearExpr h = LinearExpr::variable(h_name);
    addGe(h, static_cast<double>(start_min), id + "__h_min");
    addGe(d - h, diagProjectionMin(request), id + "__diag_topology_min");
    addGe(LinearExpr::constantExpr(m_consts.height) - l - d + h,
          static_cast<double>(end_min), id + "__exit_min");
    ctx.primitives = {
        {id + "__h_l", id, request.net_id, PrimitiveKind::H,
         LinearExpr::constantExpr(0.0), h, {}, l, {}, {}, ""},
        {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS, h, d, {}, {},
         l - h, {}, "", true},
        {id + "__v_d", id, request.net_id, PrimitiveKind::V,
         l + d - h, LinearExpr::constantExpr(m_consts.height), d, {}, {}, {},
         ""}};
  }

  void buildRToD(RequestContext &ctx) {
    const auto &request = ctx.request;
    const std::string &id = ctx.request_id;
    const int start_min = endpointMin(request, true);
    const int end_min = endpointMin(request, false);
    if (!m_repair_enabled) {
      const double r = coordForSide(request, Direction::RIGHT);
      const double d = coordForSide(request, Direction::DOWN);
      const double h_hi = std::max(0.0, static_cast<double>(m_consts.width) - d);
      const int start_slot_min = h_hi <= 0.0 ? 0 : start_min;
      const double max_tail = static_cast<double>(m_consts.height) - r;
      const int exit_min = max_tail <= 0.0 ? 0 : end_min;
      const std::string h_name =
          addVar(id + "__h_r", 0.0, h_hi, MilpVarType::Integer);
      ctx.vars = {h_name};
      const LinearExpr h = LinearExpr::variable(h_name);
      const double h_lb =
          std::max({0.0, static_cast<double>(start_slot_min),
                    r + m_consts.width - d + static_cast<double>(exit_min) -
                        m_consts.height});
      const double available_proj =
          std::max(0.0, static_cast<double>(m_consts.width) - d - h_lb);
      addGe(h, static_cast<double>(start_slot_min), id + "__h_min");
      addGe(LinearExpr::constantExpr(m_consts.width - d) - h,
            diagTopologyFloor(request, available_proj),
            id + "__diag_topology_min");
      addGe(LinearExpr::constantExpr(m_consts.height - r - m_consts.width + d) +
                h,
            static_cast<double>(exit_min), id + "__exit_min");
      ctx.primitives = {
          {id + "__h_r", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(m_consts.width) - h,
           LinearExpr::constantExpr(m_consts.width), {},
           LinearExpr::constantExpr(r), {}, {}, ""},
          {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG,
           LinearExpr::constantExpr(d),
           LinearExpr::constantExpr(m_consts.width) - h, {}, {}, {},
           LinearExpr::constantExpr(r + m_consts.width) - h, "", true},
          {id + "__v_d", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(r + m_consts.width - d) - h,
           LinearExpr::constantExpr(m_consts.height),
           LinearExpr::constantExpr(d), {}, {}, {}, ""}};
      return;
    }

    const LinearExpr r = requestSideExpr(ctx, Direction::RIGHT);
    const LinearExpr d = requestSideExpr(ctx, Direction::DOWN);
    const std::string h_name =
        addVar(id + "__h_r", 0.0, m_consts.width, MilpVarType::Integer);
    ctx.vars = {h_name};
    const LinearExpr h = LinearExpr::variable(h_name);
    addGe(h, static_cast<double>(start_min), id + "__h_min");
    addGe(LinearExpr::constantExpr(m_consts.width) - d - h,
          diagProjectionMin(request), id + "__diag_topology_min");
    addGe(LinearExpr::constantExpr(m_consts.height - m_consts.width) - r + d + h,
          static_cast<double>(end_min), id + "__exit_min");
    ctx.primitives = {
        {id + "__h_r", id, request.net_id, PrimitiveKind::H,
         LinearExpr::constantExpr(m_consts.width) - h,
         LinearExpr::constantExpr(m_consts.width), {}, r, {}, {}, ""},
        {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG, d,
         LinearExpr::constantExpr(m_consts.width) - h, {}, {}, {},
         r + LinearExpr::constantExpr(m_consts.width) - h, "", true},
        {id + "__v_d", id, request.net_id, PrimitiveKind::V,
         r + LinearExpr::constantExpr(m_consts.width) - d - h,
         LinearExpr::constantExpr(m_consts.height), d, {}, {}, {}, ""}};
  }

  void buildULToD(RequestContext &ctx) {
    const auto &request = ctx.request;
    const std::string &id = ctx.request_id;
    const double end_min = cornerTurnAxisMin(request, false);
    if (!m_repair_enabled) {
      const double d = coordForSide(request, Direction::DOWN);
      if (d <= 1e-6) {
        ctx.path_length_expr = LinearExpr::constantExpr(m_consts.height);
        ctx.primitives = {
            {id + "__v_d", id, request.net_id, PrimitiveKind::V,
             LinearExpr::constantExpr(0.0),
             LinearExpr::constantExpr(m_consts.height),
             LinearExpr::constantExpr(0.0), {}, {}, {}, ""}};
        return;
      }
      const double h_hi = std::max(0.0, d);
      const std::string h_name =
          addVar(id + "__h_ul", 0.0, h_hi, MilpVarType::Integer);
      ctx.vars = {h_name};
      const LinearExpr h = LinearExpr::variable(h_name);
      addLe(h - LinearExpr::constantExpr(d), 0.0, id + "__lead_le_diag");
      addGe(LinearExpr::constantExpr(d) - h, diagProjectionMin(request),
            id + "__diag_topology_min");
      addGe(LinearExpr::constantExpr(m_consts.height - d) + h, end_min,
            id + "__exit_min");
      ctx.primitives = {
          {id + "__h_ul", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(0.0), h, {},
           LinearExpr::constantExpr(0.0), {}, {}, ""},
          {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS, h,
           LinearExpr::constantExpr(d), {}, {},
           -h, {}, "", true},
          {id + "__v_d", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(d) - h,
           LinearExpr::constantExpr(m_consts.height),
           LinearExpr::constantExpr(d), {}, {}, {}, ""},
      };
      return;
    }

    const LinearExpr d = requestSideExpr(ctx, Direction::DOWN);
    ctx.diag_active_var = addBinary(id + "__diag_active");
    const std::string h_name =
        addVar(id + "__h_ul", 0.0, m_consts.width, MilpVarType::Integer);
    ctx.vars = {h_name};
    const LinearExpr h = LinearExpr::variable(h_name);
    addLe(d - static_cast<double>(m_consts.width) *
                  LinearExpr::variable(ctx.diag_active_var),
          0.0, id + "__diag_enable");
    addLe(h - d, 0.0, id + "__lead_le_diag");
    addLinearGeGated(d - h, diagProjectionMin(request),
                     id + "__diag_topology_min",
                     inactiveExpr({ctx.diag_active_var}));
    addGe(LinearExpr::constantExpr(m_consts.height) - d + h, end_min,
          id + "__exit_min");
    ctx.primitives = {
        {id + "__h_ul", id, request.net_id, PrimitiveKind::H,
         LinearExpr::constantExpr(0.0), h, {},
         LinearExpr::constantExpr(0.0), {}, {}, ""},
        {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS, h, d, {},
         {}, -h, {}, ctx.diag_active_var, true},
        {id + "__v_d", id, request.net_id, PrimitiveKind::V, d - h,
         LinearExpr::constantExpr(m_consts.height), d, {}, {}, {}, ""}};
  }

  void buildURToD(RequestContext &ctx) {
    const auto &request = ctx.request;
    const std::string &id = ctx.request_id;
    const double end_min = cornerTurnAxisMin(request, false);
    if (!m_repair_enabled) {
      const double d = coordForSide(request, Direction::DOWN);
      if (std::abs(d - static_cast<double>(m_consts.width)) <= 1e-6) {
        ctx.path_length_expr = LinearExpr::constantExpr(m_consts.height);
        ctx.primitives = {
            {id + "__v_d", id, request.net_id, PrimitiveKind::V,
             LinearExpr::constantExpr(0.0),
             LinearExpr::constantExpr(m_consts.height),
             LinearExpr::constantExpr(m_consts.width), {}, {}, {}, ""}};
        return;
      }
      const double h_hi =
          std::max(0.0, static_cast<double>(m_consts.width) - d);
      const std::string h_name =
          addVar(id + "__h_ur", 0.0, h_hi, MilpVarType::Integer);
      ctx.vars = {h_name};
      const LinearExpr h = LinearExpr::variable(h_name);
      addLe(h + LinearExpr::constantExpr(d - m_consts.width), 0.0,
            id + "__lead_le_diag");
      addGe(LinearExpr::constantExpr(m_consts.width - d) - h,
            diagProjectionMin(request),
            id + "__diag_topology_min");
      addGe(LinearExpr::constantExpr(m_consts.height - m_consts.width + d) + h,
            end_min, id + "__exit_min");
      ctx.primitives = {
          {id + "__h_ur", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(m_consts.width) - h,
           LinearExpr::constantExpr(m_consts.width), {},
           LinearExpr::constantExpr(0.0), {}, {}, ""},
          {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG,
           LinearExpr::constantExpr(d),
           LinearExpr::constantExpr(m_consts.width) - h, {}, {}, {},
           LinearExpr::constantExpr(m_consts.width) - h, "", true},
          {id + "__v_d", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(m_consts.width - d) - h,
           LinearExpr::constantExpr(m_consts.height),
           LinearExpr::constantExpr(d), {}, {}, {}, ""}};
      return;
    }

    const LinearExpr d = requestSideExpr(ctx, Direction::DOWN);
    ctx.diag_active_var = addBinary(id + "__diag_active");
    const std::string h_name =
        addVar(id + "__h_ur", 0.0, m_consts.width, MilpVarType::Integer);
    ctx.vars = {h_name};
    const LinearExpr h = LinearExpr::variable(h_name);
    addLe(LinearExpr::constantExpr(m_consts.width) - d -
              static_cast<double>(m_consts.width) *
                  LinearExpr::variable(ctx.diag_active_var),
          0.0, id + "__diag_enable");
    addLe(h + d - LinearExpr::constantExpr(m_consts.width), 0.0,
          id + "__lead_le_diag");
    addLinearGeGated(LinearExpr::constantExpr(m_consts.width) - d - h,
                     diagProjectionMin(request), id + "__diag_topology_min",
                     inactiveExpr({ctx.diag_active_var}));
    addGe(LinearExpr::constantExpr(m_consts.height - m_consts.width) + d + h,
          end_min, id + "__exit_min");
    ctx.primitives = {
        {id + "__h_ur", id, request.net_id, PrimitiveKind::H,
         LinearExpr::constantExpr(m_consts.width) - h,
         LinearExpr::constantExpr(m_consts.width), {},
         LinearExpr::constantExpr(0.0), {}, {}, ""},
        {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG, d,
         LinearExpr::constantExpr(m_consts.width) - h, {}, {}, {},
         LinearExpr::constantExpr(m_consts.width) - h, ctx.diag_active_var,
         true},
        {id + "__v_d", id, request.net_id, PrimitiveKind::V,
         LinearExpr::constantExpr(m_consts.width) - d - h,
         LinearExpr::constantExpr(m_consts.height), d, {}, {}, {}, ""}};
  }

  void buildULToR(RequestContext &ctx) {
    const auto &request = ctx.request;
    const std::string &id = ctx.request_id;
    const double end_min = cornerTurnAxisMin(request, false);
    if (!m_repair_enabled) {
      const double r = coordForSide(request, Direction::RIGHT);
      if (r <= 1e-6) {
        ctx.path_length_expr = LinearExpr::constantExpr(m_consts.width);
        ctx.primitives = {
            {id + "__h_r", id, request.net_id, PrimitiveKind::H,
             LinearExpr::constantExpr(0.0),
             LinearExpr::constantExpr(m_consts.width), {},
             LinearExpr::constantExpr(0.0), {}, {}, ""}};
        return;
      }
      const double v_hi = std::max(0.0, r);
      const std::string v_name =
          addVar(id + "__v_ulr", 0.0, v_hi, MilpVarType::Integer);
      ctx.vars = {v_name};
      const LinearExpr v = LinearExpr::variable(v_name);
      addLe(v - LinearExpr::constantExpr(r), 0.0, id + "__lead_le_diag");
      addGe(LinearExpr::constantExpr(r) - v, diagProjectionMin(request),
            id + "__diag_topology_min");
      addGe(LinearExpr::constantExpr(m_consts.width - r) + v, end_min,
            id + "__exit_min");
      ctx.primitives = {
          {id + "__v_ul", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(0.0), v,
           LinearExpr::constantExpr(0.0), {}, {}, {}, ""},
          {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS,
           LinearExpr::constantExpr(0.0), LinearExpr::constantExpr(r) - v, {}, {},
           v, {}, "", true},
          {id + "__h_r", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(r) - v,
           LinearExpr::constantExpr(m_consts.width), {},
           LinearExpr::constantExpr(r), {}, {}, ""}};
      return;
    }

    const LinearExpr r = requestSideExpr(ctx, Direction::RIGHT);
    ctx.diag_active_var = addBinary(id + "__diag_active");
    const std::string v_name =
        addVar(id + "__v_ulr", 0.0, m_consts.height, MilpVarType::Integer);
    ctx.vars = {v_name};
    const LinearExpr v = LinearExpr::variable(v_name);
    addLe(r - static_cast<double>(m_consts.height) *
                  LinearExpr::variable(ctx.diag_active_var),
          0.0, id + "__diag_enable");
    addLe(v - r, 0.0, id + "__lead_le_diag");
    addLinearGeGated(r - v, diagProjectionMin(request), id + "__diag_topology_min",
                     inactiveExpr({ctx.diag_active_var}));
    addGe(LinearExpr::constantExpr(m_consts.width) - r + v, end_min,
          id + "__exit_min");
    ctx.primitives = {
        {id + "__v_ul", id, request.net_id, PrimitiveKind::V,
         LinearExpr::constantExpr(0.0), v,
         LinearExpr::constantExpr(0.0), {}, {}, {}, ""},
        {id + "__d_pos", id, request.net_id, PrimitiveKind::D_POS,
         LinearExpr::constantExpr(0.0), r - v, {}, {}, v, {},
         ctx.diag_active_var, true},
        {id + "__h_r", id, request.net_id, PrimitiveKind::H, r - v,
         LinearExpr::constantExpr(m_consts.width), {}, r, {}, {}, ""}};
  }

  void buildURToL(RequestContext &ctx) {
    const auto &request = ctx.request;
    const std::string &id = ctx.request_id;
    const double end_min = cornerTurnAxisMin(request, false);
    if (!m_repair_enabled) {
      const double l = coordForSide(request, Direction::LEFT);
      if (l <= 1e-6) {
        ctx.path_length_expr = LinearExpr::constantExpr(m_consts.width);
        ctx.primitives = {
            {id + "__h_l", id, request.net_id, PrimitiveKind::H,
             LinearExpr::constantExpr(0.0),
             LinearExpr::constantExpr(m_consts.width), {},
             LinearExpr::constantExpr(0.0), {}, {}, ""}};
        return;
      }
      const double v_hi = std::max(0.0, l);
      const std::string v_name =
          addVar(id + "__v_url", 0.0, v_hi, MilpVarType::Integer);
      ctx.vars = {v_name};
      const LinearExpr v = LinearExpr::variable(v_name);
      addLe(v - LinearExpr::constantExpr(l), 0.0, id + "__lead_le_diag");
      addGe(LinearExpr::constantExpr(l) - v, diagProjectionMin(request),
            id + "__diag_topology_min");
      addGe(LinearExpr::constantExpr(m_consts.width - l) + v, end_min,
            id + "__exit_min");
      ctx.primitives = {
          {id + "__v_ur", id, request.net_id, PrimitiveKind::V,
           LinearExpr::constantExpr(0.0), v,
           LinearExpr::constantExpr(m_consts.width), {}, {}, {}, ""},
          {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG,
           LinearExpr::constantExpr(m_consts.width - l) + v,
           LinearExpr::constantExpr(m_consts.width), {}, {}, {},
           LinearExpr::constantExpr(m_consts.width) + v, "", true},
          {id + "__h_l", id, request.net_id, PrimitiveKind::H,
           LinearExpr::constantExpr(0.0),
           LinearExpr::constantExpr(m_consts.width - l) + v, {},
           LinearExpr::constantExpr(l), {}, {}, ""}};
      return;
    }

    const LinearExpr l = requestSideExpr(ctx, Direction::LEFT);
    ctx.diag_active_var = addBinary(id + "__diag_active");
    const std::string v_name =
        addVar(id + "__v_url", 0.0, m_consts.height, MilpVarType::Integer);
    ctx.vars = {v_name};
    const LinearExpr v = LinearExpr::variable(v_name);
    addLe(l - static_cast<double>(m_consts.height) *
                  LinearExpr::variable(ctx.diag_active_var),
          0.0, id + "__diag_enable");
    addLe(v - l, 0.0, id + "__lead_le_diag");
    addLinearGeGated(l - v, diagProjectionMin(request), id + "__diag_topology_min",
                     inactiveExpr({ctx.diag_active_var}));
    addGe(LinearExpr::constantExpr(m_consts.width) - l + v, end_min,
          id + "__exit_min");
    ctx.primitives = {
        {id + "__v_ur", id, request.net_id, PrimitiveKind::V,
         LinearExpr::constantExpr(0.0), v,
         LinearExpr::constantExpr(m_consts.width), {}, {}, {}, ""},
        {id + "__d_neg", id, request.net_id, PrimitiveKind::D_NEG,
         LinearExpr::constantExpr(m_consts.width) - l + v,
         LinearExpr::constantExpr(m_consts.width), {}, {}, {},
         LinearExpr::constantExpr(m_consts.width) + v, ctx.diag_active_var,
         true},
        {id + "__h_l", id, request.net_id, PrimitiveKind::H,
         LinearExpr::constantExpr(0.0),
         LinearExpr::constantExpr(m_consts.width) - l + v, {}, l, {}, {},
         ""}};
  }

  void emitParallelPair(const PrimitiveExpr &a, const PrimitiveExpr &b,
                        double gap, const std::string &prefix,
                        double interval_gap = -1.0) {
    LinearExpr perp_expr;
    if (a.kind == PrimitiveKind::V) {
      perp_expr = b.x0 - a.x0;
    } else if (a.kind == PrimitiveKind::H) {
      perp_expr = b.y0 - a.y0;
    } else if (a.kind == PrimitiveKind::D_POS) {
      perp_expr = b.k - a.k;
    } else {
      perp_expr = b.q - a.q;
    }
    std::vector<std::string> active_vars;
    if (!a.active_var.empty()) {
      active_vars.push_back(a.active_var);
    }
    if (!b.active_var.empty()) {
      active_vars.push_back(b.active_var);
    }

    const double projection_gap =
        (interval_gap >= 0.0) ? interval_gap : gap;
    const std::string cert_perp = addBinary(prefix + "__cert_perp");
    const std::string cert_a_before_b =
        addBinary(prefix + "__cert_a_before_b");
    const std::string cert_b_before_a =
        addBinary(prefix + "__cert_b_before_a");
    LinearExpr cert_sum = LinearExpr::variable(cert_perp) +
                          LinearExpr::variable(cert_a_before_b) +
                          LinearExpr::variable(cert_b_before_a);
    addEq(cert_sum, 1.0, prefix + "__parallel_cert_one_hot");

    const LinearExpr inactive_base = inactiveExpr(active_vars);
    LinearExpr inactive_perp = inactive_base + 1.0 -
                               LinearExpr::variable(cert_perp);
    addAbsGeGated(perp_expr, gap, prefix + "__perp", inactive_perp);

    LinearExpr inactive_a_before_b = inactive_base + 1.0 -
                                     LinearExpr::variable(cert_a_before_b);
    addLinearGeGated(b.lo - a.hi, projection_gap,
                     prefix + "__a_before_b", inactive_a_before_b);

    LinearExpr inactive_b_before_a = inactive_base + 1.0 -
                                     LinearExpr::variable(cert_b_before_a);
    addLinearGeGated(a.lo - b.hi, projection_gap,
                     prefix + "__b_before_a", inactive_b_before_a);
  }

  void emitNonparallelPair(const LinearExpr &expr_a, const LinearExpr &lo_a,
                           const LinearExpr &hi_a, double gap_a,
                           const LinearExpr &expr_b, const LinearExpr &lo_b,
                           const LinearExpr &hi_b, double gap_b,
                           const std::string &prefix,
                           const std::vector<std::string> &active_vars) {
    const std::string cert = addBinary(prefix + "__cert");
    addDistIntervalGe(expr_a, lo_a, hi_a, gap_a, prefix + "__A", active_vars,
                      cert, 0);
    addDistIntervalGe(expr_b, lo_b, hi_b, gap_b, prefix + "__B", active_vars,
                      cert, 1);
  }

  void emitDposDnegPair(const PrimitiveExpr &d_pos,
                        const PrimitiveExpr &d_neg, double spacing,
                        const std::string &prefix,
                        const std::vector<std::string> &active_vars) {
    const std::string cert_family = addBinary(prefix + "__cert_family");
    const std::string cert_side = addBinary(prefix + "__cert_side");
    const LinearExpr inactive_base = inactiveExpr(active_vars);
    const LinearExpr witness = 0.5 * (d_neg.q - d_pos.k);
    const double gap_diag = spacing / kSqrt2;

    LinearExpr inactive_wit_pos = inactive_base +
                                  LinearExpr::variable(cert_family) +
                                  LinearExpr::variable(cert_side);
    addDistIntervalGeGated(witness, d_pos.lo, d_pos.hi, gap_diag,
                           prefix + "__wit_pos", inactive_wit_pos);

    LinearExpr inactive_wit_neg = inactive_base +
                                  LinearExpr::variable(cert_family) + 1.0 -
                                  LinearExpr::variable(cert_side);
    addDistIntervalGeGated(witness, d_neg.lo, d_neg.hi, gap_diag,
                           prefix + "__wit_neg", inactive_wit_neg);

    LinearExpr inactive_x_pos = inactive_base + 1.0 -
                                LinearExpr::variable(cert_family) +
                                LinearExpr::variable(cert_side);
    addLinearGeGated(d_neg.lo - d_pos.hi, spacing,
                     prefix + "__xgap_pos_left", inactive_x_pos);

    LinearExpr inactive_x_neg = inactive_base + 1.0 -
                                LinearExpr::variable(cert_family) + 1.0 -
                                LinearExpr::variable(cert_side);
    addLinearGeGated(d_pos.lo - d_neg.hi, spacing,
                     prefix + "__xgap_neg_left", inactive_x_neg);
  }

  void emitPrimitivePair(const PrimitiveExpr &lhs, const PrimitiveExpr &rhs,
                         double spacing, const std::string &prefix) {
    PrimitiveExpr a = lhs;
    PrimitiveExpr b = rhs;
    if (primitiveOrder(a.kind) > primitiveOrder(b.kind)) {
      std::swap(a, b);
    }
    std::vector<std::string> active_vars;
    if (!a.active_var.empty()) {
      active_vars.push_back(a.active_var);
    }
    if (!b.active_var.empty()) {
      active_vars.push_back(b.active_var);
    }

    if (a.kind == PrimitiveKind::V && b.kind == PrimitiveKind::V) {
      emitParallelPair(a, b, spacing, prefix);
      return;
    }
    if (a.kind == PrimitiveKind::H && b.kind == PrimitiveKind::H) {
      emitParallelPair(a, b, spacing, prefix);
      return;
    }
    if (a.kind == PrimitiveKind::D_POS && b.kind == PrimitiveKind::D_POS) {
      emitParallelPair(a, b, kSqrt2 * spacing, prefix, spacing / kSqrt2);
      return;
    }
    if (a.kind == PrimitiveKind::D_NEG && b.kind == PrimitiveKind::D_NEG) {
      emitParallelPair(a, b, kSqrt2 * spacing, prefix, spacing / kSqrt2);
      return;
    }
    if (a.kind == PrimitiveKind::V && b.kind == PrimitiveKind::H) {
      emitNonparallelPair(a.x0, b.lo, b.hi, spacing, b.y0, a.lo, a.hi,
                          spacing, prefix, active_vars);
      return;
    }
    if (a.kind == PrimitiveKind::V && b.kind == PrimitiveKind::D_POS) {
      emitNonparallelPair(a.x0 + b.k, a.lo, a.hi, kSqrt2 * spacing, a.x0,
                          b.lo, b.hi, spacing, prefix, active_vars);
      return;
    }
    if (a.kind == PrimitiveKind::V && b.kind == PrimitiveKind::D_NEG) {
      emitNonparallelPair(b.q - a.x0, a.lo, a.hi, kSqrt2 * spacing, a.x0,
                          b.lo, b.hi, spacing, prefix, active_vars);
      return;
    }
    if (a.kind == PrimitiveKind::H && b.kind == PrimitiveKind::D_POS) {
      const LinearExpr witness = a.y0 - b.k;
      emitNonparallelPair(witness, b.lo, b.hi, kSqrt2 * spacing, witness,
                          a.lo, a.hi, spacing, prefix, active_vars);
      return;
    }
    if (a.kind == PrimitiveKind::H && b.kind == PrimitiveKind::D_NEG) {
      const LinearExpr witness = b.q - a.y0;
      emitNonparallelPair(witness, b.lo, b.hi, kSqrt2 * spacing, witness,
                          a.lo, a.hi, spacing, prefix, active_vars);
      return;
    }
    if (a.kind == PrimitiveKind::D_POS && b.kind == PrimitiveKind::D_NEG) {
      emitDposDnegPair(a, b, spacing, prefix, active_vars);
      return;
    }
    throw std::runtime_error("uncovered primitive pair");
  }

  double pairSpacing(int net1_id, int net2_id) const {
    const auto key = orderedPair(net1_id, net2_id);
    auto it = m_pair_spacing.find(key);
    if (it == m_pair_spacing.end()) {
      return static_cast<double>(m_consts.spacing);
    }
    return std::max(static_cast<double>(m_consts.spacing), it->second);
  }

  void emitWireWireConstraints() {
    for (const auto &pair : m_batch.pair_spacings) {
      m_pair_spacing[orderedPair(pair.net1_id, pair.net2_id)] = pair.clearance;
    }
    for (size_t i = 0; i < m_contexts.size(); ++i) {
      for (size_t j = i + 1; j < m_contexts.size(); ++j) {
        const auto &a = m_contexts[i];
        const auto &b = m_contexts[j];
        const double spacing = pairSpacing(a.request.net_id, b.request.net_id);
        for (const auto &prim_a : a.primitives) {
          if (prim_a.kind != PrimitiveKind::D_POS &&
              prim_a.kind != PrimitiveKind::D_NEG) {
            continue;
          }
          for (const auto &prim_b : b.primitives) {
            if (prim_a.kind != prim_b.kind) {
              continue;
            }
            emitSameSlopeDiagonalPair(a, prim_a, b, prim_b, spacing,
                                      prim_a.primitive_id + "__" +
                                          prim_b.primitive_id);
          }
        }
      }
    }
  }

  bool fixedPrimitiveFromObstacle(const GridRouteObstacleSegment &obstacle,
                                  int index, PrimitiveExpr &primitive) const {
    if (obstacle.a == obstacle.b) {
      return false;
    }
    primitive.primitive_id = "fixed_obs_" + std::to_string(index);
    primitive.request_id = "fixed";
    primitive.net_id = obstacle.net_id;
    primitive.active_var.clear();
    if (obstacle.a.x == obstacle.b.x) {
      primitive.kind = PrimitiveKind::V;
      primitive.x0 = LinearExpr::constantExpr(obstacle.a.x);
      primitive.lo =
          LinearExpr::constantExpr(std::min(obstacle.a.y, obstacle.b.y));
      primitive.hi =
          LinearExpr::constantExpr(std::max(obstacle.a.y, obstacle.b.y));
      return true;
    }
    if (obstacle.a.y == obstacle.b.y) {
      primitive.kind = PrimitiveKind::H;
      primitive.y0 = LinearExpr::constantExpr(obstacle.a.y);
      primitive.lo =
          LinearExpr::constantExpr(std::min(obstacle.a.x, obstacle.b.x));
      primitive.hi =
          LinearExpr::constantExpr(std::max(obstacle.a.x, obstacle.b.x));
      return true;
    }
    if (std::abs(obstacle.b.x - obstacle.a.x) ==
        std::abs(obstacle.b.y - obstacle.a.y)) {
      const int lo_x = std::min(obstacle.a.x, obstacle.b.x);
      const int hi_x = std::max(obstacle.a.x, obstacle.b.x);
      primitive.lo = LinearExpr::constantExpr(lo_x);
      primitive.hi = LinearExpr::constantExpr(hi_x);
      if ((obstacle.b.y - obstacle.a.y) ==
          (obstacle.b.x - obstacle.a.x)) {
        primitive.kind = PrimitiveKind::D_POS;
        primitive.k = LinearExpr::constantExpr(obstacle.a.y - obstacle.a.x);
      } else {
        primitive.kind = PrimitiveKind::D_NEG;
        primitive.q = LinearExpr::constantExpr(obstacle.a.x + obstacle.a.y);
      }
      return true;
    }
    return false;
  }

  void emitFixedObstacleConstraints() {
    int obs_index = 0;
    for (const auto &ctx : m_contexts) {
      for (const auto &obs : ctx.request.segment_obstacles) {
        if (obs.net_id == ctx.request.net_id) {
          continue;
        }
        PrimitiveExpr obs_primitive;
        if (!fixedPrimitiveFromObstacle(obs, obs_index++, obs_primitive)) {
          continue;
        }
        const double spacing =
            std::max(obs.clearance, static_cast<double>(m_consts.spacing));
        for (const auto &primitive : ctx.primitives) {
          emitPrimitivePair(primitive, obs_primitive, spacing,
                            primitive.primitive_id + "__" +
                                obs_primitive.primitive_id);
        }
      }
    }
  }

  void emitWireVia(const PrimitiveExpr &primitive,
                   const GridRouteObstacleVia &via,
                   const std::string &prefix) {
    const double clearance = std::max(1.0, via.clearance);
    const auto active_vars = primitive.active_var.empty()
                                 ? std::vector<std::string>()
                                 : std::vector<std::string>{primitive.active_var};
    const LinearExpr inactive_base = inactiveExpr(active_vars);

    if (primitive.kind == PrimitiveKind::V ||
        primitive.kind == PrimitiveKind::H) {
      const std::string cert_axis = addBinary(prefix + "__cert_axis");
      const std::string cert_lo = addBinary(prefix + "__cert_lo");
      const std::string cert_hi = addBinary(prefix + "__cert_hi");
      LinearExpr sum = LinearExpr::variable(cert_axis) +
                       LinearExpr::variable(cert_lo) +
                       LinearExpr::variable(cert_hi);
      addEq(sum, 1.0, prefix + "__one_hot");

      if (primitive.kind == PrimitiveKind::V) {
        LinearExpr inactive_axis = inactive_base + 1.0 -
                                   LinearExpr::variable(cert_axis);
        addAbsGeGated(primitive.x0 - via.pos.x, clearance,
                      prefix + "__xgap", inactive_axis);

        LinearExpr inactive_lo = inactive_base + 1.0 -
                                 LinearExpr::variable(cert_lo);
        addLinearGeGated(primitive.lo - via.pos.y, clearance,
                         prefix + "__ylo", inactive_lo);

        LinearExpr inactive_hi = inactive_base + 1.0 -
                                 LinearExpr::variable(cert_hi);
        addLinearGeGated(LinearExpr::constantExpr(via.pos.y) - primitive.hi,
                         clearance, prefix + "__yhi", inactive_hi);
      } else {
        LinearExpr inactive_axis = inactive_base + 1.0 -
                                   LinearExpr::variable(cert_axis);
        addAbsGeGated(primitive.y0 - via.pos.y, clearance,
                      prefix + "__ygap", inactive_axis);

        LinearExpr inactive_lo = inactive_base + 1.0 -
                                 LinearExpr::variable(cert_lo);
        addLinearGeGated(primitive.lo - via.pos.x, clearance,
                         prefix + "__xlo", inactive_lo);

        LinearExpr inactive_hi = inactive_base + 1.0 -
                                 LinearExpr::variable(cert_hi);
        addLinearGeGated(LinearExpr::constantExpr(via.pos.x) - primitive.hi,
                         clearance, prefix + "__xhi", inactive_hi);
      }
      return;
    }

    const LinearExpr line_expr =
        (primitive.kind == PrimitiveKind::D_POS)
            ? (LinearExpr::constantExpr(via.pos.y - via.pos.x) - primitive.k)
            : (LinearExpr::constantExpr(via.pos.x + via.pos.y) - primitive.q);
    const LinearExpr lo_expr = primitive.lo - via.pos.x;
    const LinearExpr hi_expr =
        LinearExpr::constantExpr(via.pos.x) - primitive.hi;
    const double line_gap = kSqrt2 * clearance;

    const auto line_bounds = line_expr.bound(m_bounds);
    const auto lo_bounds = lo_expr.bound(m_bounds);
    const auto hi_bounds = hi_expr.bound(m_bounds);

    if (lo_bounds.first >= clearance - 1e-9 ||
        hi_bounds.first >= clearance - 1e-9 ||
        line_bounds.first >= line_gap - 1e-9 ||
        line_bounds.second <= -line_gap + 1e-9) {
      return;
    }

    const bool can_line = (line_bounds.first <= -line_gap + 1e-9) ||
                          (line_bounds.second >= line_gap - 1e-9);
    const bool can_lo = lo_bounds.second >= clearance - 1e-9;
    const bool can_hi = hi_bounds.second >= clearance - 1e-9;
    const int possible_count =
        (can_line ? 1 : 0) + (can_lo ? 1 : 0) + (can_hi ? 1 : 0);

    if (possible_count == 0) {
      addGe(inactive_base, 1.0, prefix + "__impossible_active");
      return;
    }
    if (possible_count == 1) {
      if (can_line) {
        addAbsGeGated(line_expr, line_gap, prefix + "__linegap", inactive_base);
      } else if (can_lo) {
        addLinearGeGated(lo_expr, clearance, prefix + "__xlo", inactive_base);
      } else {
        addLinearGeGated(hi_expr, clearance, prefix + "__xhi", inactive_base);
      }
      return;
    }

    std::vector<std::string> cert_vars;
    std::string cert_line;
    std::string cert_lo;
    std::string cert_hi;
    if (can_line) {
      cert_line = addBinary(prefix + "__cert_line");
      cert_vars.push_back(cert_line);
    }
    if (can_lo) {
      cert_lo = addBinary(prefix + "__cert_lo");
      cert_vars.push_back(cert_lo);
    }
    if (can_hi) {
      cert_hi = addBinary(prefix + "__cert_hi");
      cert_vars.push_back(cert_hi);
    }
    addOneHot(cert_vars, prefix);

    if (can_line) {
      LinearExpr inactive_line =
          inactive_base + 1.0 - LinearExpr::variable(cert_line);
      addAbsGeGated(line_expr, line_gap, prefix + "__linegap", inactive_line);
    }
    if (can_lo) {
      LinearExpr inactive_lo =
          inactive_base + 1.0 - LinearExpr::variable(cert_lo);
      addLinearGeGated(lo_expr, clearance, prefix + "__xlo", inactive_lo);
    }
    if (can_hi) {
      LinearExpr inactive_hi =
          inactive_base + 1.0 - LinearExpr::variable(cert_hi);
      addLinearGeGated(hi_expr, clearance, prefix + "__xhi", inactive_hi);
    }
  }

  void emitWireViaConstraints() {
    for (const auto &ctx : m_contexts) {
      for (const auto &primitive : ctx.primitives) {
        if (primitive.kind != PrimitiveKind::D_POS &&
            primitive.kind != PrimitiveKind::D_NEG) {
          continue;
        }
        for (const auto &via : ctx.request.via_obstacles) {
          if (skipViaForRequest(ctx.request, via)) {
            continue;
          }
          if (!isPotentialDiagonalViaConflict(primitive, via)) {
            continue;
          }
          emitWireVia(primitive, via,
                      primitive.primitive_id + "__via_" +
                          std::to_string(via.net_id) + "_" +
                          std::to_string(via.pos.x) + "_" +
                          std::to_string(via.pos.y));
        }
      }
    }
  }

  void emitRepairSharedEdgeConstraints() {
    if (!m_repair_enabled) {
      return;
    }
    for (const auto &snapshot : m_batch.repair_context.touched_edges) {
      auto edgeExprForEntry = [&](const GridRouteSharedEdgeEntry &entry)
          -> LinearExpr {
        for (const auto &kv : m_mutable_endpoints) {
          if (kv.second.spec.net_id != entry.net_id) {
            continue;
          }
          if (kv.second.spec.chiplet_idx != snapshot.chiplet_idx ||
              !(kv.second.spec.edge_coord == snapshot.edge_coord)) {
            continue;
          }
          return kv.second.edge_expr;
        }
        return LinearExpr::constantExpr(entry.current_coord);
      };
      for (size_t idx = 0; idx < snapshot.ordered_entries.size(); ++idx) {
        const auto &entry = snapshot.ordered_entries[idx];
        const LinearExpr coord_expr = edgeExprForEntry(entry);
        addGe(coord_expr, entry.lower_bound,
              "repair_edge_lb_" + std::to_string(snapshot.chiplet_idx) + "_" +
                  std::to_string(snapshot.edge_coord.row) + "_" +
                  std::to_string(snapshot.edge_coord.col) + "_" +
                  std::to_string(entry.net_id) + "_" + std::to_string(idx));
        addLe(coord_expr, entry.upper_bound,
              "repair_edge_ub_" + std::to_string(snapshot.chiplet_idx) + "_" +
                  std::to_string(snapshot.edge_coord.row) + "_" +
                  std::to_string(snapshot.edge_coord.col) + "_" +
                  std::to_string(entry.net_id) + "_" + std::to_string(idx));
      }
      for (size_t idx = 0; idx + 1 < snapshot.ordered_entries.size(); ++idx) {
        const LinearExpr lhs = edgeExprForEntry(snapshot.ordered_entries[idx + 1]);
        const LinearExpr rhs = edgeExprForEntry(snapshot.ordered_entries[idx]);
        const double gap =
            idx < snapshot.consecutive_gap_lbs.size()
                ? snapshot.consecutive_gap_lbs[idx]
                : 0.0;
        addGe(lhs - rhs, gap,
              "repair_edge_gap_" + std::to_string(snapshot.chiplet_idx) + "_" +
                  std::to_string(snapshot.edge_coord.row) + "_" +
                  std::to_string(snapshot.edge_coord.col) + "_" +
                  std::to_string(idx));
      }
    }
  }

  static bool isSolverLimitStatus(const MilpSolveInfo &info) {
#ifdef CGR_ENABLE_LPSOLVE
    if (info.backend == "lp_solve") {
      return info.status == TIMEOUT;
    }
#endif
    if (info.backend == "mindopt") {
      return info.status == MDO_TIME_LIMIT || info.status == MDO_NODE_LIMIT ||
             info.status == MDO_ITERATION_LIMIT ||
             info.status == MDO_SOLUTION_LIMIT ||
             info.status == MDO_STALLING_NODE_LIMIT;
    }
    return false;
  }

  bool solveRepairStages(GridRouteBatchResult &result) {
    auto solveStage = [&](const LinearExpr &objective,
                          const std::string &stage_name,
                          MilpSolveInfo &out_info) -> bool {
      m_backend->setObjective(objective.toTerms(m_vars), objective.constant);
      out_info = m_backend->solve();
      result.solver_status = out_info.status;
      if (!out_info.accepted) {
        std::ostringstream oss;
        oss << "repair_" << stage_name << "_no_solution(status="
            << out_info.status << ",has_solution=" << out_info.has_solution
            << ",sol_count=" << out_info.solution_count << ")";
        result.reason = oss.str();
        return false;
      }
      m_last_solve_info = out_info;
      return true;
    };

    MilpSolveInfo stage_info;
    if (!solveStage(m_repair_sum_z_expr, "sum_z", stage_info)) {
      return false;
    }
    auto values = collectValues();
    m_cached_repair_values = values;
    const long long sum_z_opt =
        std::llround(m_repair_sum_z_expr.evaluate(values));
    addLe(m_repair_sum_z_expr, static_cast<double>(sum_z_opt),
          "repair_lock_sum_z");
    result.repair_sum_z = sum_z_opt;

    if (sum_z_opt <= 0) {
      result.repair_sum_a = 0;
      addLe(m_repair_sum_a_expr, 0.0, "repair_lock_sum_a");
    } else if (solveStage(m_repair_sum_a_expr, "sum_a", stage_info)) {
      values = collectValues();
      m_cached_repair_values = values;
      const long long sum_z_cur =
          std::llround(m_repair_sum_z_expr.evaluate(values));
      const long long sum_a_opt =
          std::llround(m_repair_sum_a_expr.evaluate(values));
      addLe(m_repair_sum_a_expr, static_cast<double>(sum_a_opt),
            "repair_lock_sum_a");
      result.repair_sum_z = sum_z_cur;
      result.repair_sum_a = sum_a_opt;
    } else if (isSolverLimitStatus(stage_info) &&
               m_cached_repair_values.has_value()) {
      result.reason.clear();
      result.repair_sum_a = std::llround(
          m_repair_sum_a_expr.evaluate(m_cached_repair_values.value()));
      result.solver_status = m_last_solve_info.value().status;
      std::cerr << "[WARN] Repair sum_a hit solver limit (status="
                << stage_info.status
                << "); retaining feasible sum_z incumbent (sum_z="
                << result.repair_sum_z << ", sum_a=" << result.repair_sum_a
                << ")." << std::endl;
      return true;
    } else {
      return false;
    }

    setObjective();
    const MilpSolveInfo info = m_backend->solve();
    result.solver_status = info.status;
    if (!info.accepted) {
      if (isSolverLimitStatus(info) && m_cached_repair_values.has_value()) {
        result.reason.clear();
        result.solver_status = m_last_solve_info.value().status;
        std::cerr << "[WARN] Repair original_objective hit solver limit (status="
                  << info.status
                  << "); retaining feasible (sum_z=" << result.repair_sum_z
                  << ", sum_a=" << result.repair_sum_a << ") incumbent."
                  << std::endl;
        return true;
      }
      std::ostringstream oss;
      oss << "repair_original_objective_no_solution(status=" << info.status
          << ",has_solution=" << info.has_solution
          << ",sol_count=" << info.solution_count << ")";
      result.reason = oss.str();
      return false;
    }
    m_last_solve_info = info;
    m_cached_repair_values = collectValues();
    result.repair_sum_z = std::llround(
        m_repair_sum_z_expr.evaluate(m_cached_repair_values.value()));
    result.repair_sum_a = std::llround(
        m_repair_sum_a_expr.evaluate(m_cached_repair_values.value()));
    return true;
  }

  void finalizeRepairResult(const std::map<std::string, double> &values,
                            GridRouteBatchResult &result) const {
    result.used_repair = true;
    result.coord_changed = false;
    result.repair_change_count = 0;
    result.repair_total_shift = 0.0;
    result.repair_mode_flip_count = 0;
    result.coord_updates.clear();
    for (const auto *endpoint : m_mutable_endpoint_list) {
      const double local_coord = values.at(endpoint->coord_var);
      const double edge_coord = endpoint->edge_expr.evaluate(values);
      const double shift = std::abs(local_coord - endpoint->spec.local_current);
      if (shift > 1e-6) {
        result.coord_changed = true;
        ++result.repair_change_count;
        result.repair_total_shift += shift;
        result.coord_updates.push_back({endpoint->spec.chiplet_idx,
                                        endpoint->spec.edge_coord,
                                        endpoint->spec.net_id, edge_coord});
      }
    }
    for (const auto &ctx : m_contexts) {
      switch (ctx.request.path_type) {
      case NetPathTypeInGrid::U_TO_D: {
        if (solvedVerticalMode(ctx, values) != fixedVerticalMode(ctx)) {
          ++result.repair_mode_flip_count;
        }
        break;
      }
      case NetPathTypeInGrid::L_TO_R:
      case NetPathTypeInGrid::R_TO_L: {
        if (solvedHorizontalMode(ctx, values) != fixedHorizontalMode(ctx)) {
          ++result.repair_mode_flip_count;
        }
        break;
      }
      default:
        break;
      }
    }
  }

  LinearExpr buildPathLengthExpr(const RequestContext &ctx) const {
    if (!ctx.path_length_expr.coeffs.empty() ||
        std::abs(ctx.path_length_expr.constant) > 1e-9) {
      return ctx.path_length_expr;
    }
    const auto &request = ctx.request;
    const double W = static_cast<double>(m_consts.width);
    const double H = static_cast<double>(m_consts.height);
    const double diag_factor = kSqrt2 - 1.0;
    const double axis_factor = 2.0 - kSqrt2;

    switch (request.path_type) {
    case NetPathTypeInGrid::U_TO_D: {
      if (m_repair_enabled) {
        const LinearExpr u = requestSideExpr(ctx, Direction::UP);
        const LinearExpr d = requestSideExpr(ctx, Direction::DOWN);
        return LinearExpr::constantExpr(H) + diag_factor * (d - u);
      }
      const double u = coordForSide(request, Direction::UP);
      const double d = coordForSide(request, Direction::DOWN);
      if (inferVerticalThroughMode(request) == ThroughMode::Zero) {
        return LinearExpr::constantExpr(H);
      }
      return LinearExpr::constantExpr(H) +
             diag_factor * std::abs(d - u);
    }
    case NetPathTypeInGrid::L_TO_R:
    case NetPathTypeInGrid::R_TO_L: {
      if (m_repair_enabled) {
        const LinearExpr l = requestSideExpr(ctx, Direction::LEFT);
        const LinearExpr r = requestSideExpr(ctx, Direction::RIGHT);
        return LinearExpr::constantExpr(W) + diag_factor * (r - l);
      }
      const double l = coordForSide(request, Direction::LEFT);
      const double r = coordForSide(request, Direction::RIGHT);
      if (inferHorizontalThroughMode(request) == ThroughMode::Zero) {
        return LinearExpr::constantExpr(W);
      }
      return LinearExpr::constantExpr(W) +
             diag_factor * std::abs(r - l);
    }
    case NetPathTypeInGrid::L_TO_D: {
      if (m_repair_enabled) {
        const LinearExpr l = requestSideExpr(ctx, Direction::LEFT);
        const LinearExpr d = requestSideExpr(ctx, Direction::DOWN);
        return LinearExpr::constantExpr(H) - l + diag_factor * d +
               axis_factor * LinearExpr::variable(ctx.vars.at(0));
      }
      const double l = coordForSide(request, Direction::LEFT);
      const double d = coordForSide(request, Direction::DOWN);
      return LinearExpr::constantExpr(H - l + diag_factor * d) +
             axis_factor * LinearExpr::variable(ctx.vars.at(0));
    }
    case NetPathTypeInGrid::R_TO_D: {
      if (m_repair_enabled) {
        const LinearExpr r = requestSideExpr(ctx, Direction::RIGHT);
        const LinearExpr d = requestSideExpr(ctx, Direction::DOWN);
        return LinearExpr::constantExpr(H + diag_factor * W) - r -
               diag_factor * d +
               axis_factor * LinearExpr::variable(ctx.vars.at(0));
      }
      const double r = coordForSide(request, Direction::RIGHT);
      const double d = coordForSide(request, Direction::DOWN);
      return LinearExpr::constantExpr(H - r + diag_factor * (W - d)) +
             axis_factor * LinearExpr::variable(ctx.vars.at(0));
    }
    case NetPathTypeInGrid::UL_TO_D: {
      if (m_repair_enabled) {
        const LinearExpr d = requestSideExpr(ctx, Direction::DOWN);
        return LinearExpr::constantExpr(H) + diag_factor * d +
               axis_factor * LinearExpr::variable(ctx.vars.at(0));
      }
      const double d = coordForSide(request, Direction::DOWN);
      return LinearExpr::constantExpr(H + diag_factor * d) +
             axis_factor * LinearExpr::variable(ctx.vars.at(0));
    }
    case NetPathTypeInGrid::UR_TO_D: {
      if (m_repair_enabled) {
        const LinearExpr d = requestSideExpr(ctx, Direction::DOWN);
        return LinearExpr::constantExpr(H + diag_factor * W) -
               diag_factor * d +
               axis_factor * LinearExpr::variable(ctx.vars.at(0));
      }
      const double d = coordForSide(request, Direction::DOWN);
      return LinearExpr::constantExpr(H + diag_factor * (W - d)) +
             axis_factor * LinearExpr::variable(ctx.vars.at(0));
    }
    case NetPathTypeInGrid::UL_TO_R: {
      if (m_repair_enabled) {
        const LinearExpr r = requestSideExpr(ctx, Direction::RIGHT);
        return LinearExpr::constantExpr(W) + diag_factor * r +
               axis_factor * LinearExpr::variable(ctx.vars.at(0));
      }
      const double r = coordForSide(request, Direction::RIGHT);
      return LinearExpr::constantExpr(W + diag_factor * r) +
             axis_factor * LinearExpr::variable(ctx.vars.at(0));
    }
    case NetPathTypeInGrid::UR_TO_L: {
      if (m_repair_enabled) {
        const LinearExpr l = requestSideExpr(ctx, Direction::LEFT);
        return LinearExpr::constantExpr(W) + diag_factor * l +
               axis_factor * LinearExpr::variable(ctx.vars.at(0));
      }
      const double l = coordForSide(request, Direction::LEFT);
      return LinearExpr::constantExpr(W + diag_factor * l) +
             axis_factor * LinearExpr::variable(ctx.vars.at(0));
    }
    default:
      throw std::runtime_error("unsupported path type for length objective");
    }
  }

  void addDiagSpacingObjective(LinearExpr &objective) {
    struct GapConstraintSpec {
      LinearExpr diff;
      LinearExpr inactive;
      std::string name;
      double diff_lower = 0.0;
      bool absolute = false;
    };

    std::vector<GapConstraintSpec> specs;
    double diag_gap_upper = 0.0;
    for (size_t i = 0; i < m_contexts.size(); ++i) {
      for (size_t j = i + 1; j < m_contexts.size(); ++j) {
        const auto &ctx_a = m_contexts[i];
        const auto &ctx_b = m_contexts[j];
        for (const auto &prim_a : ctx_a.primitives) {
          if (!prim_a.objective_diag) {
            continue;
          }
          for (const auto &prim_b : ctx_b.primitives) {
            if (!prim_b.objective_diag || prim_a.kind != prim_b.kind ||
                (prim_a.kind != PrimitiveKind::D_POS &&
                 prim_a.kind != PrimitiveKind::D_NEG)) {
              continue;
            }

            std::optional<int> signed_order =
                inferTemplateDiagonalOrder(ctx_a, ctx_b, prim_a.kind);
            if (!signed_order.has_value()) {
              signed_order =
                  inferSignedSharedEdgeOrder(ctx_a, ctx_b, prim_a.kind);
            }
            LinearExpr diff =
                (prim_a.kind == PrimitiveKind::D_POS) ? (prim_b.k - prim_a.k)
                                                      : (prim_b.q - prim_a.q);
            bool absolute = false;
            if (signed_order.has_value() && signed_order.value() < 0) {
              diff = -diff;
            } else if (!signed_order.has_value()) {
              absolute = true;
            }

            std::vector<std::string> active_vars;
            if (!prim_a.active_var.empty()) {
              active_vars.push_back(prim_a.active_var);
            }
            if (!prim_b.active_var.empty()) {
              active_vars.push_back(prim_b.active_var);
            }
            const auto diff_bounds = diff.bound(m_bounds);
            diag_gap_upper = std::max(
                diag_gap_upper,
                std::max(std::abs(diff_bounds.first), std::abs(diff_bounds.second)));
            specs.push_back({diff, inactiveExpr(active_vars),
                             prim_a.primitive_id + "__diag_gap_obj__" +
                                 prim_b.primitive_id,
                             diff_bounds.first, absolute});
          }
        }
      }
    }

    if (specs.empty()) {
      return;
    }

    const double diag_gap_bound = std::max(0.0, diag_gap_upper);
    const std::string diag_gap_var_name =
        addVar("diag_gap_min", 0.0, diag_gap_bound, MilpVarType::Continuous);
    const LinearExpr diag_gap_var = LinearExpr::variable(diag_gap_var_name);
    objective = objective - m_params.diag_spacing_weight * diag_gap_var;

    for (const auto &spec : specs) {
      if (spec.absolute) {
        addAbsVarLeGated(diag_gap_var, spec.diff, spec.name, spec.inactive);
      } else {
        const double relax_coeff =
            std::max(0.0, diag_gap_bound - spec.diff_lower);
        addLe(diag_gap_var - spec.diff - relax_coeff * spec.inactive, 0.0,
              spec.name);
      }
    }
  }

  void setObjective() {
    LinearExpr objective;
    for (const auto &ctx : m_contexts) {
      objective = objective +
                  m_params.path_length_weight * buildPathLengthExpr(ctx);
      for (const auto &name : ctx.vars) {
        objective = objective +
                    m_params.regularization_weight *
                        LinearExpr::variable(name);
      }
    }
    addDiagSpacingObjective(objective);
    m_backend->setObjective(objective.toTerms(m_vars), objective.constant);
  }

  int repairSideOrder(const RequestContext &a, const RequestContext &b,
                      Direction side) const {
    const auto endpoint_a = m_mutable_endpoints.find({a.request.net_id, side});
    const auto endpoint_b = m_mutable_endpoints.find({b.request.net_id, side});
    if (endpoint_a == m_mutable_endpoints.end() ||
        endpoint_b == m_mutable_endpoints.end()) {
      return 0;
    }
    const auto &edge = endpoint_a->second.spec;
    const auto &other = endpoint_b->second.spec;
    if (edge.chiplet_idx != other.chiplet_idx ||
        !(edge.edge_coord == other.edge_coord)) {
      return 0;
    }

    const auto &snapshots = m_batch.repair_context.touched_edges;
    const auto snapshot = std::find_if(
        snapshots.begin(), snapshots.end(), [&](const auto &candidate) {
          return candidate.chiplet_idx == edge.chiplet_idx &&
                 candidate.edge_coord == edge.edge_coord;
        });
    if (snapshot == snapshots.end()) {
      return 0;
    }

    const auto &entries = snapshot->ordered_entries;
    const auto find_net = [&](int net_id) {
      return std::find_if(entries.begin(), entries.end(), [&](const auto &entry) {
        return entry.net_id == net_id;
      });
    };
    const auto first = find_net(a.request.net_id);
    const auto second = find_net(b.request.net_id);
    if (first == entries.end() || second == entries.end()) {
      return 0;
    }
    const auto first_index = first - entries.begin();
    const auto second_index = second - entries.begin();
    const auto [lo, hi] = std::minmax(first_index, second_index);
    const auto &gaps = snapshot->consecutive_gap_lbs;
    if (static_cast<size_t>(hi) > gaps.size() ||
        std::accumulate(gaps.begin() + lo, gaps.begin() + hi, 0.0) <= 1e-9) {
      return 0;
    }

    // The Repair gap rows certify this order even when endpoint box bounds
    // overlap. Vertical edge coordinates run opposite to the local scalar.
    const int edge_sign = first < second ? 1 : -1;
    return edge.edge_coord.type == GridEdgeType::VERTICAL ? -edge_sign
                                                         : edge_sign;
  }

  std::optional<int>
  inferSignedSharedEdgeOrder(const RequestContext &a, const RequestContext &b,
                            PrimitiveKind kind) const {
    const bool is_d_pos = (kind == PrimitiveKind::D_POS);
    std::optional<int> signed_order;
    for (Direction side :
         {Direction::UP, Direction::DOWN, Direction::LEFT, Direction::RIGHT}) {
      LinearExpr a_scalar;
      LinearExpr b_scalar;
      if (!requestSideExprIfPresent(a, side, a_scalar) ||
          !requestSideExprIfPresent(b, side, b_scalar)) {
        continue;
      }
      const auto delta_bounds = (b_scalar - a_scalar).bound(m_bounds);
      int local_order = 0;
      if (delta_bounds.first > 1e-9) {
        local_order = 1;
      } else if (delta_bounds.second < -1e-9) {
        local_order = -1;
      } else if (m_repair_enabled) {
        local_order = repairSideOrder(a, b, side);
      }
      if (local_order == 0) {
        continue;
      }
      const int implied = sameSlopeOrderFromSide(is_d_pos, side, local_order);
      if (!signed_order.has_value()) {
        signed_order = implied;
      } else if (signed_order.value() != implied) {
        return std::nullopt;
      }
    }
    return signed_order;
  }

  std::optional<int>
  inferTemplateDiagonalOrder(const RequestContext &a, const RequestContext &b,
                             PrimitiveKind kind) const {
    const auto a_type = a.request.path_type;
    const auto b_type = b.request.path_type;

    if (kind == PrimitiveKind::D_POS) {
      // UL_TO_R must stay above L_TO_D.  For D_POS, smaller k means above, and
      // diff = k_b - k_a in emitSameSlopeDiagonalPair().
      if (a_type == NetPathTypeInGrid::UL_TO_R &&
          b_type == NetPathTypeInGrid::L_TO_D) {
        return 1;
      }
      if (a_type == NetPathTypeInGrid::L_TO_D &&
          b_type == NetPathTypeInGrid::UL_TO_R) {
        return -1;
      }
    }

    if (kind == PrimitiveKind::D_NEG) {
      // UR_TO_L must stay above R_TO_D.  For D_NEG, smaller q means above, and
      // diff = q_b - q_a in emitSameSlopeDiagonalPair().
      if (a_type == NetPathTypeInGrid::UR_TO_L &&
          b_type == NetPathTypeInGrid::R_TO_D) {
        return 1;
      }
      if (a_type == NetPathTypeInGrid::R_TO_D &&
          b_type == NetPathTypeInGrid::UR_TO_L) {
        return -1;
      }
    }

    return std::nullopt;
  }

  void emitSameSlopeDiagonalPair(const RequestContext &ctx_a,
                                 const PrimitiveExpr &a,
                                 const RequestContext &ctx_b,
                                 const PrimitiveExpr &b, double spacing,
                                 const std::string &prefix) {
    if (a.kind != b.kind ||
        (a.kind != PrimitiveKind::D_POS && a.kind != PrimitiveKind::D_NEG)) {
      return;
    }

    const LinearExpr diff =
        (a.kind == PrimitiveKind::D_POS) ? (b.k - a.k) : (b.q - a.q);
    const double gap = kSqrt2 * spacing;
    std::vector<std::string> active_vars;
    if (!a.active_var.empty()) {
      active_vars.push_back(a.active_var);
    }
    if (!b.active_var.empty()) {
      active_vars.push_back(b.active_var);
    }
    const LinearExpr inactive = inactiveExpr(active_vars);
    std::optional<int> signed_order =
        inferTemplateDiagonalOrder(ctx_a, ctx_b, a.kind);
    if (!signed_order.has_value()) {
      signed_order = inferSignedSharedEdgeOrder(ctx_a, ctx_b, a.kind);
    }
    if (signed_order.has_value()) {
      if (signed_order.value() > 0) {
        addLinearGeGated(diff, gap, prefix + "__diag_signed", inactive);
      } else {
        addLinearGeGated(-diff, gap, prefix + "__diag_signed", inactive);
      }
      return;
    }

    std::ostringstream oss;
    oss << "missing_signed_diagonal_order(net=" << ctx_a.request.net_id << ","
        << ctx_b.request.net_id
        << ",path=" << static_cast<int>(ctx_a.request.path_type) << ","
        << static_cast<int>(ctx_b.request.path_type)
        << ",kind=" << static_cast<int>(a.kind) << ")";
    throw std::runtime_error(oss.str());
  }

  bool isPotentialDiagonalViaConflict(const PrimitiveExpr &primitive,
                                      const GridRouteObstacleVia &via) const {
    if (primitive.kind != PrimitiveKind::D_POS &&
        primitive.kind != PrimitiveKind::D_NEG) {
      return false;
    }
    const double clearance = std::max(1.0, via.clearance);
    const auto lo_bounds = primitive.lo.bound(m_bounds);
    const auto hi_bounds = primitive.hi.bound(m_bounds);
    if (via.pos.x + clearance < lo_bounds.first ||
        via.pos.x - clearance > hi_bounds.second) {
      return false;
    }

    const auto line_bounds = (primitive.kind == PrimitiveKind::D_POS)
                                 ? primitive.k.bound(m_bounds)
                                 : primitive.q.bound(m_bounds);
    const double via_line = (primitive.kind == PrimitiveKind::D_POS)
                                ? static_cast<double>(via.pos.y - via.pos.x)
                                : static_cast<double>(via.pos.x + via.pos.y);
    const double line_gap = kSqrt2 * clearance;
    if (via_line + line_gap < line_bounds.first ||
        via_line - line_gap > line_bounds.second) {
      return false;
    }
    return true;
  }

  std::map<std::string, double> collectValues() const {
    std::map<std::string, double> values;
    for (const auto &kv : m_vars) {
      double raw = 0.0;
      try {
        raw = m_backend->value(kv.second);
      } catch (const std::exception &) {
        const auto b_it = m_bounds.find(kv.first);
        raw = (b_it == m_bounds.end())
                  ? 0.0
                  : 0.5 * (b_it->second.first + b_it->second.second);
      }
      values[kv.first] = raw;
    }
    return values;
  }

  double evalSideCoord(const RequestContext &ctx, Direction side,
                       const std::map<std::string, double> &values) const {
    const auto it = ctx.side_exprs.find(side);
    if (it != ctx.side_exprs.end()) {
      return it->second.evaluate(values);
    }
    return coordForSide(ctx.request, side);
  }

  ThroughMode solvedVerticalMode(const RequestContext &ctx,
                                 const std::map<std::string, double> &values) const {
    if (!ctx.mode_pos_var.empty() && values.at(ctx.mode_pos_var) > 0.5) {
      return ThroughMode::Pos;
    }
    if (!ctx.mode_neg_var.empty() && values.at(ctx.mode_neg_var) > 0.5) {
      return ThroughMode::Neg;
    }
    if (!ctx.mode_zero_var.empty() && values.at(ctx.mode_zero_var) > 0.5) {
      return ThroughMode::Zero;
    }
    const double u = evalSideCoord(ctx, Direction::UP, values);
    const double d = evalSideCoord(ctx, Direction::DOWN, values);
    if (std::abs(d - u) <= 1e-6) {
      return ThroughMode::Zero;
    }
    return (d > u) ? ThroughMode::Pos : ThroughMode::Neg;
  }

  ThroughMode solvedHorizontalMode(
      const RequestContext &ctx,
      const std::map<std::string, double> &values) const {
    if (!ctx.mode_pos_var.empty() && values.at(ctx.mode_pos_var) > 0.5) {
      return ThroughMode::Pos;
    }
    if (!ctx.mode_neg_var.empty() && values.at(ctx.mode_neg_var) > 0.5) {
      return ThroughMode::Neg;
    }
    if (!ctx.mode_zero_var.empty() && values.at(ctx.mode_zero_var) > 0.5) {
      return ThroughMode::Zero;
    }
    const double l = evalSideCoord(ctx, Direction::LEFT, values);
    const double r = evalSideCoord(ctx, Direction::RIGHT, values);
    if (std::abs(r - l) <= 1e-6) {
      return ThroughMode::Zero;
    }
    return (r > l) ? ThroughMode::Pos : ThroughMode::Neg;
  }

  static Point2D roundPoint(double x, double y) {
    return Point2D(static_cast<int>(std::llround(x)),
                   static_cast<int>(std::llround(y)));
  }

  std::vector<Point2D>
  orientPolylineToRequest(const std::vector<Point2D> &polyline,
                          const GridRouteRequest &request) const {
    if (polyline.size() < 2) {
      return polyline;
    }
    const double forward =
        segmentLength(polyline.front(), request.start) +
        segmentLength(polyline.back(), request.end);
    const double reverse =
        segmentLength(polyline.back(), request.start) +
        segmentLength(polyline.front(), request.end);
    if (forward <= reverse) {
      return polyline;
    }
    std::vector<Point2D> reversed = polyline;
    std::reverse(reversed.begin(), reversed.end());
    return reversed;
  }

  std::vector<Point2D>
  requestPolyline(const RequestContext &ctx,
                  const std::map<std::string, double> &values) const {
    const auto &request = ctx.request;
    const double W = static_cast<double>(m_consts.width);
    const double H = static_cast<double>(m_consts.height);
    std::vector<Point2D> points;
    GridRouteRequest orient_request = request;

    auto makeSidePoint = [&](Direction side, double scalar) {
      switch (side) {
      case Direction::LEFT:
        return roundPoint(0.0, scalar);
      case Direction::RIGHT:
        return roundPoint(W, scalar);
      case Direction::UP:
        return roundPoint(scalar, 0.0);
      case Direction::DOWN:
        return roundPoint(scalar, H);
      }
      return roundPoint(0.0, 0.0);
    };
    if (ctx.present_sides.count(request.start_edge) > 0) {
      orient_request.start =
          makeSidePoint(request.start_edge,
                        evalSideCoord(ctx, request.start_edge, values));
    }
    if (ctx.present_sides.count(request.end_edge) > 0) {
      orient_request.end =
          makeSidePoint(request.end_edge,
                        evalSideCoord(ctx, request.end_edge, values));
    }

    switch (request.path_type) {
    case NetPathTypeInGrid::U_TO_D: {
      const double u = evalSideCoord(ctx, Direction::UP, values);
      const double d = evalSideCoord(ctx, Direction::DOWN, values);
      const ThroughMode mode = solvedVerticalMode(ctx, values);
      if (mode == ThroughMode::Zero) {
        points = {roundPoint(u, 0.0), roundPoint(u, H)};
      } else {
        const double b = values.at(ctx.vars[0]);
        if (mode == ThroughMode::Pos) {
          points = {roundPoint(u, 0.0), roundPoint(u, b),
                    roundPoint(d, b + (d - u)), roundPoint(d, H)};
        } else {
          points = {roundPoint(u, 0.0), roundPoint(u, b),
                    roundPoint(d, b + (u - d)), roundPoint(d, H)};
        }
      }
      break;
    }
    case NetPathTypeInGrid::L_TO_R:
    case NetPathTypeInGrid::R_TO_L: {
      const double l = evalSideCoord(ctx, Direction::LEFT, values);
      const double r = evalSideCoord(ctx, Direction::RIGHT, values);
      const ThroughMode mode = solvedHorizontalMode(ctx, values);
      if (mode == ThroughMode::Zero) {
        points = {roundPoint(0.0, l), roundPoint(W, l)};
      } else {
        const double a = values.at(ctx.vars[0]);
        if (mode == ThroughMode::Pos) {
          points = {roundPoint(0.0, l), roundPoint(a, l),
                    roundPoint(a + (r - l), r), roundPoint(W, r)};
        } else {
          points = {roundPoint(0.0, l), roundPoint(a, l),
                    roundPoint(a + (l - r), r), roundPoint(W, r)};
        }
      }
      break;
    }
    case NetPathTypeInGrid::L_TO_D: {
      const double l = evalSideCoord(ctx, Direction::LEFT, values);
      const double d = evalSideCoord(ctx, Direction::DOWN, values);
      const double h = values.at(ctx.vars[0]);
      points = {roundPoint(0.0, l), roundPoint(h, l),
                roundPoint(d, l + d - h), roundPoint(d, H)};
      break;
    }
    case NetPathTypeInGrid::R_TO_D: {
      const double r = evalSideCoord(ctx, Direction::RIGHT, values);
      const double d = evalSideCoord(ctx, Direction::DOWN, values);
      const double h = values.at(ctx.vars[0]);
      const double x1 = W - h;
      const double y2 = r + x1 - d;
      points = {roundPoint(W, r), roundPoint(x1, r), roundPoint(d, y2),
                roundPoint(d, H)};
      break;
    }
    case NetPathTypeInGrid::UL_TO_D: {
      const double d = evalSideCoord(ctx, Direction::DOWN, values);
      if (ctx.vars.empty()) {
        points = {roundPoint(0.0, 0.0), roundPoint(0.0, H)};
      } else {
        const double h = values.at(ctx.vars[0]);
        points = {roundPoint(0.0, 0.0), roundPoint(h, 0.0),
                  roundPoint(d, d - h), roundPoint(d, H)};
      }
      break;
    }
    case NetPathTypeInGrid::UR_TO_D: {
      const double d = evalSideCoord(ctx, Direction::DOWN, values);
      if (ctx.vars.empty()) {
        points = {roundPoint(W, 0.0), roundPoint(W, H)};
      } else {
        const double h = values.at(ctx.vars[0]);
        points = {roundPoint(W, 0.0), roundPoint(W - h, 0.0),
                  roundPoint(d, W - h - d), roundPoint(d, H)};
      }
      break;
    }
    case NetPathTypeInGrid::UL_TO_R: {
      const double r = evalSideCoord(ctx, Direction::RIGHT, values);
      if (ctx.vars.empty()) {
        points = {roundPoint(0.0, 0.0), roundPoint(W, 0.0)};
      } else {
        const double v = values.at(ctx.vars[0]);
        points = {roundPoint(0.0, 0.0), roundPoint(0.0, v),
                  roundPoint(r - v, r), roundPoint(W, r)};
      }
      break;
    }
    case NetPathTypeInGrid::UR_TO_L: {
      const double l = evalSideCoord(ctx, Direction::LEFT, values);
      if (ctx.vars.empty()) {
        points = {roundPoint(W, 0.0), roundPoint(0.0, 0.0)};
      } else {
        const double v = values.at(ctx.vars[0]);
        points = {roundPoint(W, 0.0), roundPoint(W, v),
                  roundPoint(W - l + v, l), roundPoint(0.0, l)};
      }
      break;
    }
    default:
      break;
    }
    return simplifyPath(orientPolylineToRequest(points, orient_request));
  }

  GridRouteResult decodeRoute(
      const RequestContext &ctx,
      const std::map<std::string, double> &values) const {
    GridRouteResult route;
    route.waypoints = requestPolyline(ctx, values);
    route.success = route.waypoints.size() >= 2;
    if (!route.success) {
      route.reason = "decoded_degenerate_path";
      return route;
    }

    route.min_clearance = kInf;
    for (size_t i = 1; i < route.waypoints.size(); ++i) {
      route.path_length += segmentLength(route.waypoints[i - 1],
                                         route.waypoints[i]);
    }
    for (size_t i = 1; i + 1 < route.waypoints.size(); ++i) {
      const int prev_dir =
          directionIndex(route.waypoints[i - 1], route.waypoints[i]);
      const int next_dir =
          directionIndex(route.waypoints[i], route.waypoints[i + 1]);
      if (prev_dir != next_dir) {
        ++route.bend_count;
      }
    }
    route.min_clearance = static_cast<double>(m_consts.spacing);
    return route;
  }

  bool validateRouteShape(GridRouteResult &route,
                          const GridRouteRequest &request) const {
    if (!route.success || route.waypoints.size() < 2) {
      route.reason = "empty_route";
      return false;
    }
    for (size_t i = 1; i < route.waypoints.size(); ++i) {
      const Point2D &a = route.waypoints[i - 1];
      const Point2D &b = route.waypoints[i];
      if (a == b || !isOctilinearSegment(a, b) ||
          !pointInsideGrid(a, request.grid_width, request.grid_height) ||
          !pointInsideGrid(b, request.grid_width, request.grid_height)) {
        std::ostringstream oss;
        oss << "invalid_octilinear_segment(net=" << request.net_id
            << ",seg=" << (i - 1) << ",a=(" << a.x << "," << a.y
            << "),b=(" << b.x << "," << b.y << "),grid=("
            << request.grid_width << "," << request.grid_height << "))";
        route.reason = oss.str();
        route.success = false;
        return false;
      }
    }
    for (size_t i = 1; i + 1 < route.waypoints.size(); ++i) {
      const int prev_dir =
          directionIndex(route.waypoints[i - 1], route.waypoints[i]);
      const int next_dir =
          directionIndex(route.waypoints[i], route.waypoints[i + 1]);
      if (!isLegalTurn(prev_dir, next_dir)) {
        route.reason = "invalid_135_turn";
        route.success = false;
        return false;
      }
    }
    return true;
  }

  bool validateBatch(GridRouteBatchResult &result) const {
    for (const auto &ctx : m_contexts) {
      auto it = result.routes.find(ctx.request.net_id);
      if (it == result.routes.end()) {
        result.reason = "missing_decoded_route";
        return false;
      }
      if (!validateRouteShape(it->second, ctx.request)) {
        result.reason = it->second.reason;
        return false;
      }
    }

    for (size_t i = 0; i < m_contexts.size(); ++i) {
      for (size_t j = i + 1; j < m_contexts.size(); ++j) {
        const auto &ctx_a = m_contexts[i];
        const auto &ctx_b = m_contexts[j];
        const double spacing = pairSpacing(ctx_a.request.net_id,
                                           ctx_b.request.net_id);
        auto &route_a = result.routes[ctx_a.request.net_id];
        auto &route_b = result.routes[ctx_b.request.net_id];
        double md = kInf;
        for (size_t a = 1; a < route_a.waypoints.size(); ++a) {
          for (size_t b = 1; b < route_b.waypoints.size(); ++b) {
            md = std::min(md,
                          segmentSegmentDistance(route_a.waypoints[a - 1],
                                                 route_a.waypoints[a],
                                                 route_b.waypoints[b - 1],
                                                 route_b.waypoints[b]));
          }
        }
        route_a.min_clearance = std::min(route_a.min_clearance, md);
        route_b.min_clearance = std::min(route_b.min_clearance, md);
        if (md + 1e-6 < spacing) {
          std::ostringstream oss;
          oss << "decoded_pair_spacing_violation(nets="
              << ctx_a.request.net_id << "," << ctx_b.request.net_id
              << ",d=" << md << ",req=" << spacing << ")";
          result.reason = oss.str();
          route_a.success = false;
          route_b.success = false;
          route_a.reason = result.reason;
          route_b.reason = result.reason;
          return false;
        }
      }
    }

    for (const auto &ctx : m_contexts) {
      auto &route = result.routes[ctx.request.net_id];
      for (const auto &via : ctx.request.via_obstacles) {
        if (skipViaForRequest(ctx.request, via)) {
          continue;
        }
        double md = kInf;
        for (size_t idx = 1; idx < route.waypoints.size(); ++idx) {
          md = std::min(md, pointSegmentDistance(via.pos,
                                                 route.waypoints[idx - 1],
                                                 route.waypoints[idx]));
        }
        route.min_clearance = std::min(route.min_clearance, md);
        if (md + 1e-6 < via.clearance) {
          std::ostringstream oss;
          oss << "decoded_via_spacing_violation(net=" << ctx.request.net_id
              << ",via_net=" << via.net_id << ",d=" << md
              << ",req=" << via.clearance << ")";
          result.reason = oss.str();
          route.success = false;
          route.reason = result.reason;
          return false;
        }
      }
      for (const auto &obs : ctx.request.segment_obstacles) {
        if (obs.net_id == ctx.request.net_id) {
          continue;
        }
        double md = kInf;
        for (size_t idx = 1; idx < route.waypoints.size(); ++idx) {
          md = std::min(md, segmentSegmentDistance(route.waypoints[idx - 1],
                                                   route.waypoints[idx],
                                                   obs.a, obs.b));
        }
        route.min_clearance = std::min(route.min_clearance, md);
        if (md + 1e-6 < obs.clearance) {
          std::ostringstream oss;
          oss << "decoded_fixed_segment_violation(net=" << ctx.request.net_id
              << ",obs_net=" << obs.net_id << ",d=" << md
              << ",req=" << obs.clearance << ")";
          result.reason = oss.str();
          route.success = false;
          route.reason = result.reason;
          return false;
        }
      }
      if (!std::isfinite(route.min_clearance)) {
        route.min_clearance = static_cast<double>(m_consts.spacing);
      }
    }
    return true;
  }

private:
  const GridRouteBatchRequest &m_batch;
  GridMilpDetailedRouter::Params m_params;
  std::string m_backend_name;
  std::unique_ptr<MilpBackend> m_backend;
  GeometryConsts m_consts;
  bool m_repair_enabled = false;
  std::map<std::string, int> m_vars;
  std::map<std::string, std::pair<double, double>> m_bounds;
  std::vector<RequestContext> m_contexts;
  std::map<std::pair<int, int>, double> m_pair_spacing;
  std::map<std::pair<int, Direction>, MutableEndpointVar> m_mutable_endpoints;
  std::vector<const MutableEndpointVar *> m_mutable_endpoint_list;
  LinearExpr m_repair_sum_z_expr;
  LinearExpr m_repair_sum_a_expr;
  std::optional<MilpSolveInfo> m_last_solve_info;
  std::optional<std::map<std::string, double>> m_cached_repair_values;
  int m_constraint_count = 0;
};

} // namespace

std::string
GridMilpDetailedRouter::resolveBackendName(const Params &params) {
  if (const char *env = std::getenv("CHIPLET_GR_GRID_MILP_SOLVER")) {
    const std::string normalized = normalizeDetailedBackendName(env);
    if (!normalized.empty()) {
      return normalized;
    }
  }
  const std::string normalized =
      normalizeDetailedBackendName(params.solver_backend);
  return normalized.empty() ? "mindopt" : normalized;
}

bool GridMilpDetailedRouter::backendSupportsConcurrentSolves(
    const std::string &backend) {
#ifdef CGR_ENABLE_LPSOLVE
  return normalizeDetailedBackendName(backend) == "lp_solve";
#else
  (void)backend;
  return false;
#endif
}

GridMilpDetailedRouter::GridMilpDetailedRouter() = default;

GridMilpDetailedRouter::GridMilpDetailedRouter(const Params &params)
    : m_params(params) {}

GridRouteResult
GridMilpDetailedRouter::route(const GridRouteRequest &request) const {
  GridRouteBatchRequest batch;
  batch.grid_width = request.grid_width;
  batch.grid_height = request.grid_height;
  batch.min_pitch = request.min_pitch;
  batch.min_straight_len = request.min_straight_len;
  batch.requests.push_back(request);
  GridRouteBatchResult batch_result = routeBatch(batch);
  GridRouteResult result;
  if (!batch_result.success) {
    result.reason = batch_result.reason;
    return result;
  }
  auto it = batch_result.routes.find(request.net_id);
  if (it == batch_result.routes.end()) {
    result.reason = "missing_single_route";
    return result;
  }
  return it->second;
}

GridRouteBatchResult
GridMilpDetailedRouter::routeBatch(const GridRouteBatchRequest &batch) const {
  try {
    GridMilpModelBuilder builder(batch, m_params);
    return builder.solve();
  } catch (const std::exception &e) {
    GridRouteBatchResult result;
    result.reason = std::string("milp_exception:") + e.what();
    return result;
  }
}
