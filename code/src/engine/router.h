#pragma once

#include "engine/logger.h"
#include "engine/model/design.h"
#include "native_db/native_db.h"
#include <memory>
#include <string>

namespace d2d {

struct D2DRouterParam {
  int verbose = 1;
  int threads = 1;
  bool snaked_wiring = true;
  int min_layers = 1;
  int max_layers = 0;
  bool require_all_routing_layers = false;
  std::string vertical_capacity_mode = "window";
  double coord_stage1_gap = 0.1;
  double coord_stage2_gap = 0.1;
  double coord_crosstalk_weight = 0.5;
  double coord_jog_weight = 0.01;
  double coord_worst_xt_weight = 0.15;
  double coord_spacing_exponent = 3.0;
  int coord_pwl_points = 6;
  std::string coord_pwl_placement = "geometric";
  bool coord_uniform_spacing = false;
  std::string grid_solver = "mindopt";
  std::string rpt_name = "chiplet_gr.rpt";
};

class D2DRouter {
public:
  D2DRouter(db::DesignDB &native_db, const D2DRouterParam &param);
  ~D2DRouter() = default;

  bool loadFromDesignDB();
  bool route();
  bool writePortLocation(const std::string &rpt_file_name,
                         bool only_data_port) const;

private:
  db::DesignDB &native_db_;
  D2DRouterParam param_;
  Logger logger_;
  std::unique_ptr<cr::Design> design_;
  int max_signal_layers_ = 0;
};

} // namespace d2d
