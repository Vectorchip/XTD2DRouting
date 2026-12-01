# Docker Environment for `d2d_router`

This directory provides a lightweight Ubuntu 22.04 container image for building and running the standalone C++17 D2D routing engine (`code/`) and Python evaluation scripts.

## Prerequisites

1. **Docker** (with Docker Compose v2).
2. **MindOpt SDK (Linux x86_64)** installed on your host (e.g., `/opt/mindopt` containing `include/` and `lib/` with `libmindopt.so`, `libmindoptmilp.so`, and `libmindoptcpp_g++5.2.a`). Obtain the SDK and a free academic/community license from [Alibaba Cloud MindOpt](https://opt.aliyun.com/).
3. **MindOpt license directory** containing your license file (e.g., `mindopt.lic` or `fl_client.ini`), mounted read-only into the container. Never commit license files into this repository.

## Quick Start

Create a local, untracked `.env` file at the **repository root** from the provided template:

```bash
cp .env.example .env
```

Edit `.env` to set your local paths (and optional proxy or `APT_MIRROR` settings):

```bash
MINDOPT_HOME=/path/to/mindopt/2.1.2/linux64-x86
MINDOPT_LICENSE_DIR=/path/to/mindopt-license
MINDOPT_LICENSE_PATH=/opt/mindopt-license
# Optional: use lp_solve for Phase 3 grid MILP instead of MindOpt
# CHIPLET_GR_GRID_MILP_SOLVER=lp_solve
```

Build the image and open a shell in the `d2d` service container from the repository root:

```bash
docker compose --env-file .env -f docker/docker-compose.yml build
docker compose --env-file .env -f docker/docker-compose.yml run --rm d2d bash
```

Inside the container, configure and compile `d2d_router`:

```bash
cmake -S code -B code/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build code/build
./code/build/d2d_router --help
```

## Notes

- MindOpt loads `libmindoptmilp.so` lazily at solve time via `LIBMILP_PATH` (pre-configured to `/opt/mindopt/lib` inside the container).
- To build without `lp_solve`, pass `-DD2D_ENABLE_LPSOLVE=OFF` to CMake.
- Solver wall-clock runtime varies with host CPU performance and MindOpt license-verification latency (particularly when using cloud/floating licenses).
