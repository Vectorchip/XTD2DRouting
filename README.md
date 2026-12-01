# Signal-Integrity-Driven Multilayer D2D Routing for 2.5-D Chiplet Interconnects

This repository provides a standalone open-source C++17 multilayer die-to-die (D2D) routing engine, UCIe-derived benchmarks (`b01`–`b06`), baseline and full-wave EM simulation scripts, and an archived layout, S-parameter, and Voltage Transfer Function (VTF) verification suite for 2.5-D chiplet interconnects.

## Repository Structure

```text
.
├── code/                # Standalone C++17 D2D routing engine (`d2d_router`) + method documentation
├── benchmark/           # Benchmark generator, b01-b06 specs & ready-to-use Ours/FR/APD inputs, regression suite
├── baseline/            # Parameterized FreeRouting, Cadence APD, and Keysight ADS scripts + canonical routed layouts
├── experiment_result/   # Archived GDS, 4/8/16 GHz Touchstone (.s*p.gz), reference CSV tables, pure-Python VTF verifier
├── docker/              # Lightweight Ubuntu 22.04 Dockerfile & docker-compose.yml
├── .env.example         # Local path & license mount template (copy to `.env`; never commit licenses)
└── License
```

## Quick Start

### 1. Configure Local Environment
Copy `.env.example` to `.env` and point `MINDOPT_HOME` and `MINDOPT_LICENSE_DIR` to your own MindOpt 2.1.2 Linux SDK and license (MindOpt binaries and licenses are not distributed in this repository):

```bash
cp .env.example .env
```

### 2. Build the Routing Engine in Docker
```bash
docker compose --env-file .env -f docker/docker-compose.yml build
docker compose --env-file .env -f docker/docker-compose.yml run --rm d2d bash -lc \
  "cmake -S /workspace/code -B /workspace/code/build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build /workspace/code/build"
```

This produces `/workspace/code/build/d2d_router` (with Phase 3 defaulting to MindOpt and optional `lp_solve` switchable via `CHIPLET_GR_GRID_MILP_SOLVER=lp_solve` or `-grid_solver lp_solve`).

### 3. Run `b01`–`b06` Routing Regression
Inside the container:
```bash
# Default single-threaded MindOpt configuration (add `--grid-solver lp_solve` for local lp_solve Phase-3 runs)
python3 /workspace/benchmark/run_regression.py \
  --router /workspace/code/build/d2d_router \
  --threads 1
```

Or run a single ready-to-use benchmark directly:
```bash
/workspace/code/build/d2d_router /workspace/benchmark/generated/ours/tcls/x_32_col_10_pitch_25__x_32_col_8_pitch_20.tcl
```

> **Note on runtime:** Measured solver wall-clock runtime depends on host CPU performance and MindOpt license/authentication latency.

### 4. Verify Multi-Frequency VTF Results (4 / 8 / 16 GHz)
Requires only Python 3 + `numpy` (no MATLAB or Keysight ADS required):
```bash
python3 experiment_result/scripts/verify_vtf.py
```

This evaluates all 30 common-stack 4/8/16 GHz Touchstone files (`b01`–`b06` across FR, APD-even, APD-space6, SIAR, and Ours) and verifies exact agreement (`< 1e-6 dB`, `0` pass-count discrepancies) against the archived reference CSV tables.

## Component Documentation
- **Routing Engine & Method Mapping**: [`code/docs/METHOD.md`](code/docs/METHOD.md)
- **Docker Build & MindOpt Setup**: [`docker/README.md`](docker/README.md)
- **Benchmarks & Regression**: [`benchmark/README.md`](benchmark/README.md)
- **Baselines & ADS EM Flow**: [`baseline/README.md`](baseline/README.md)
- **Experiment Results & VTF Verification**: [`experiment_result/README.md`](experiment_result/README.md)

## Licensing & Third-Party Tools
- Source code in this repository is provided under [`License`](License).
- **MindOpt 2.1.2**, **Cadence APD 25.1**, **Keysight ADS Momentum 2024.20**, and **FreeRouting 2.0.1** are third-party tools governed by their respective licenses and must be obtained independently by the user.
