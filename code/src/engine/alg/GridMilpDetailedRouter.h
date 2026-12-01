#ifndef GRID_MILP_DETAILED_ROUTER_H
#define GRID_MILP_DETAILED_ROUTER_H

#include "GridRouteTypes.h"
#include <string>

class GridMilpDetailedRouter {
public:
  struct Params {
    double path_length_weight = 1.0;
    double diag_spacing_weight = 1.0;
    double regularization_weight = 1e-3;
    double mip_gap = 0.0;
    double time_limit_sec = 30.0;
    int threads = 1;
    // Grid-local detailed MILP backend. Supported values: mindopt, lp_solve.
    // CHIPLET_GR_GRID_MILP_SOLVER overrides this field at runtime.
    std::string solver_backend = "mindopt";
  };

  GridMilpDetailedRouter();
  explicit GridMilpDetailedRouter(const Params &params);

  GridRouteResult route(const GridRouteRequest &request) const;
  GridRouteBatchResult routeBatch(const GridRouteBatchRequest &batch) const;

  static std::string resolveBackendName(const Params &params);
  static bool backendSupportsConcurrentSolves(const std::string &backend);

private:
  Params m_params;
};

#endif // GRID_MILP_DETAILED_ROUTER_H
