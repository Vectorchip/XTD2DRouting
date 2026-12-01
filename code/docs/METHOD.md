# `d2d_router` Architecture & Method Mapping

`d2d_router` is a standalone C++17 signal-integrity-driven die-to-die (D2D) routing engine for 2.5D chiplet interconnects. It parses LEF, DEF, and chiplet/system YAML inputs into a lightweight native physical design database (`native_db`), executes a three-phase MILP-based routing flow per module pair, and emits routed DEF and port-location reports.

## Source Layout

```text
code/
├── CMakeLists.txt
├── docs/
│   └── METHOD.md
└── src/
    ├── app/
    │   └── main.cpp                      # CLI entry point (d2d_router)
    ├── native_db/
    │   └── native_db.{h,cpp}             # Native Tech, Macro, Inst, Net, Chiplet/Module DB
    ├── io/
    │   ├── lef_parser.{h,cpp}            # Tech LEF & Die LEF parser
    │   ├── def_io.{h,cpp}                # DEF reader & routed DEF writer
    │   ├── yaml_loader.{h,cpp}           # System/Chiplet YAML loader (yaml-cpp)
    │   └── script_runner.{h,cpp}         # Script command runner & option validation
    └── engine/
        ├── logger.h                      # Lightweight stdout/stderr logger
        ├── router.{h,cpp}                # Top-level D2DRouter facade & Mpair scheduler
        ├── model/                        # Internal chiplet/module/net/pin/track/layer model
        ├── prep/
        │   ├── chiplet_builder.{h,cpp}   # Bump/pin indexing, coordinate transforms, module grid
        │   └── track_manager.{h,cpp}     # Via sizing & snaked/straight track capacity analysis
        └── alg/
            ├── SimpleDatabase.{h,cpp}    # Normalized geometry, capacity derating & DB write-back
            ├── Heuristics.{h,cpp}        # Feasible-track pruning & pair conflict preanalysis
            ├── ILPSolver.{h,cpp}         # Phase 1 global layer/track planning MILP & lazy cutting loop
            ├── ConstraintChecker.{h,cpp} # Exact horizontal-track crossing & capacity verification
            ├── CoordinateSolver.{h,cpp}  # Phase 2 unified two-stage shared-edge coordinate MILP
            ├── GridRouteTypes.h          # Grid-local detailed routing request/result types
            ├── GridMilpDetailedRouter.{h,cpp} # Phase 3 1-DOF per-grid octilinear MILP
            ├── SegmentGenerator.{h,cpp}  # Edge ordering, Phase 2/3 orchestration, repair & area routing
            └── RoutingEngine.{h,cpp}     # Per-module-pair execution driver
```

## Method-to-Code Pipeline

### 0. Input Loading, Capacity & Preanalysis
- **Native DB & I/O** (`src/native_db/native_db.{h,cpp}`, `src/io/{lef_parser,def_io,yaml_loader}.{h,cpp}`): Loads routing/cut layers, default via masters, chiplet macro geometries, netlist (`CGR_ROUTE_CLASS` property), and chiplet/module hierarchy.
- **Bump Grid & Track Capacity** (`src/engine/prep/chiplet_builder.{h,cpp}`, `src/engine/prep/track_manager.{h,cpp}`): Computes physical bump centers, rotates module escape edges into canonical coordinates, extracts per-layer via dimensions, and derives raw vertical/horizontal track capacities using greedy diagonal packing (`snaked_wiring=true` by default) bounded by straight-through clearance with foreign via clearance $r_v$.
- **SI-Aware Capacity Derating & Pruning** (`src/engine/alg/SimpleDatabase.{h,cpp}`, `src/engine/alg/Heuristics.{h,cpp}`): Applies the `window` vertical capacity policy (0.80 reserve with progressive relaxation; also supports `paper` and `raw` ablation modes), computes feasible escape tracks per net, and classifies net-pair planarity conflicts.

### Phase 1: Global Layer & Track Planning (`src/engine/alg/ILPSolver.{h,cpp}`, `ConstraintChecker.{h,cpp}`)
- Assigns each net to a signal routing layer (`M2`, `M4`, ...) and escape tracks on both modules while enforcing vertical track capacity, cross-module planar ordering, and layer-count minimization (or `-exact_layer_count` when specified).
- Enforces horizontal track capacity via iterative lazy cut separation on exact horizontal crossing variables $u_{n,l,t,c}$, with solution verification performed by `ConstraintChecker`.
- Iteratively expands the layer budget within `[min_layer_num, max_layer_num]` if infeasible.

### Phase 2: Key-Coordinate Spacing & Crosstalk Optimization (`src/engine/alg/CoordinateSolver.{h,cpp}`, `SegmentGenerator.{h,cpp}`)
- Derives shared grid-edge net orderings and exact witness sets (same-edge, cross-edge, and foreign-via spacing witnesses) from the Phase 1 global plan.
- Solves a unified two-stage MILP **per module pair across both chiplets and all active routing layers simultaneously** using MindOpt:
  - **Stage 1** (`-coord_stage1_gap`, default `0.1`): Establishes feasible coordinates satisfying minimum collinear pitch $p$, foreign-via clearance, and terminal turn existence while minimizing baseline jogs.
  - **Stage 2** (`-coord_stage2_gap`, default `0.1`): Warm-started from Stage 1, jointly minimizes normalized crosstalk sum (`-coord_crosstalk_weight`, default `0.5`), worst-net crosstalk (`-coord_worst_xt_weight`, default `0.15`), and jog penalty (`-coord_jog_weight`, default `0.01`), using a 6-breakpoint geometric piecewise-linear approximation (`-coord_pwl_points 6`, `-coord_pwl_placement geometric`) of the spacing penalty $(p / g)^\alpha$ (`-coord_spacing_exponent 3.0`). Setting `-coord_uniform_spacing 1` activates the uniform-spacing control.

### Phase 3: 1-DOF Grid Realization, Repair & Area Routing (`src/engine/alg/GridMilpDetailedRouter.{h,cpp}`, `SegmentGenerator.{h,cpp}`)
- Quantizes shared-edge coordinates onto legal integer DBU endpoints and solves per-grid octilinear realization using a 1-DOF MILP (`GridMilpDetailedRouter`, defaulting to MindOpt and selectable via `-grid_solver lp_solve` or `CHIPLET_GR_GRID_MILP_SOLVER=lp_solve`).
- Executes bounded boundary-shift repair (up to $R_{\max} = 10$ rounds) whenever any grid cell requires endpoint adjustment to satisfy same-layer trace-to-trace spacing, via clearance, and 135-degree turn geometry.
- Connects escape endpoints across the inter-chiplet channel (area routing) and writes final wire segments and expanded adjacent-layer via stacks back into `d2d::db::DesignDB` (`SimpleDatabase::writeDataToDBBase`).

## Build & Run

```bash
# Configure and build (requires MINDOPT_ROOT or MINDOPT_HOME pointing to MindOpt SDK)
cmake -S code -B code/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build code/build

# Run a routing script
./code/build/d2d_router path/to/case.tcl
```

Key CMake options:
- `MINDOPT_ROOT`: Path to MindOpt SDK root (`include/` and `lib/`).
- `D2D_ENABLE_LPSOLVE` (`ON` by default): Enables optional `lp_solve` backend (`-DCGR_ENABLE_LPSOLVE`) for Phase 3 grid MILP.
- `D2D_ENABLE_OPENMP` (`ON` by default): Enables OpenMP parallelism across module pairs when `-threads > 1`.
