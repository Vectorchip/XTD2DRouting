# 2.5D Chiplet D2D Routing Benchmarks (`b01`–`b06`)

Self-contained UCIe-derived 2.5D chiplet die-to-die (D2D) routing benchmark suite covering six cases (`b01`–`b06`, 732 total routed nets and 576 high-speed mainband channels) with shared design rules:

- **Trace width / minimum spacing / trace–via clearance**: `2 um` / `2 um` / `2 um` (`4 um` centerline pitch, `4000 DBU/um`)
- **Signal layers**: even routing layers `M2, M4, M6, M8` (`G–S–G` stripline stackup)
- **Via diameters**: `11 um` (`b01`–`b03`, `m9_p4_w2_v11.yaml`) and `7 um` (`b04`–`b06`, `m9_p4_w2_v7.yaml`)

## Benchmark Suite Overview

| Case | System Name | Bus | Mod. 1 (`W×H`) | Mod. 2 (`W×H`) | Nets (Total / Mainband) | Via Ø (um) | Gap (um) | Raw $C_c^V$ | Expected Layers | Ref. WL (um) | Ref. Runtime (s) |
| --- | --- | :---: | :---: | :---: | :---: | ---: | ---: | :---: | ---: | ---: | ---: |
| `b01` | `x_32_col_8_pitch_32__x_32_col_8_pitch_32` | x32 | 8C, 51×32 | 8C, 51×32 | 88 / 64 | 11 | 460 | 10 | 2 | 128,171 | 9.83 |
| `b02` | `x_32_col_10_pitch_25__x_32_col_8_pitch_20` | x32 | 10C, 38×25 | 8C, 51×20 | 88 / 64 | 11 | 962 | 7 / 9 | 2 | 138,895 | 7.28 |
| `b03` | `x_32_col_10_pitch_25__x_32_col_16_pitch_40` | x32 | 10C, 38×25 | 16C, 25×40 | 88 / 64 | 11 | 1057 | 7 / 4 | 2 | 142,661 | 3.90 |
| `b04` | `x_64_col_8_pitch_32__x_64_col_8_pitch_32` | x64 | 8C, 51×32 | 8C, 51×32 | 156 / 128 | 7 | 505 | 11 | 3 | 344,229 | 33.21 |
| `b05` | `x_64_col_10_pitch_25__x_64_col_10_pitch_25` | x64 | 10C, 38×25 | 10C, 38×25 | 156 / 128 | 7 | 470 | 8 | 3 | 232,388 | 19.05 |
| `b06` | `x_64_col_16_pitch_15__x_64_col_16_pitch_15` | x64 | 16C, 25×15 | 16C, 25×15 | 156 / 128 | 7 | 420 | 4 | 3 | 126,335 | 14.98 |

Structured metadata for all six cases is stored in [`specs/cases.json`](specs/cases.json).

## Directory Layout

```text
benchmark/
├── specs/                 # Raw YAML/JSON benchmark specs (b01-b06) + cases.json
├── generator/
│   ├── generate.py        # Pure-Python LEF/DEF/TCL generator (stdlib + PyYAML)
│   └── export_apd_models.py # Normalized JSON exporter for Cadence APD / baselines
├── generated/
│   ├── ours/              # Ready-to-use tech LEFs, die LEFs, connection DEFs, portable TCLs
│   ├── freerouting/       # Canonical unrouted Specctra DSN inputs (b01.dsn-b06.dsn + manifest.json)
│   └── apd/               # Normalized JSON case models (b01.json-b06.json)
├── verify_layout.py       # Independent connectivity, spacing, via-clearance, and 135-deg checker
└── run_regression.py      # End-to-end b01-b06 routing regression & verification harness
```

## Ready-to-Use Inputs

- **Ours (`generated/ours/`)**: Pre-generated `tech_lefs/` (2), `die_lefs/` (7), `connection_defs/` (6), and portable relative-path `tcls/` (6) with default solver settings (`-threads 1`, `CGR_ROUTE_CLASS` annotations). To run a single case directly from `benchmark/generated/ours/tcls/`:
  ```bash
  cd benchmark/generated/ours/tcls
  /path/to/d2d_router x_32_col_8_pitch_32__x_32_col_8_pitch_32.tcl
  ```
- **FreeRouting (`generated/freerouting/`)**: Canonical unrouted Specctra `.dsn` files (`b01.dsn`–`b06.dsn`) with SHA-256 checksums in `manifest.json`.
- **Cadence APD (`generated/apd/`)**: Normalized JSON case models (`b01.json`–`b06.json`) containing board extents, design rules, chiplet instances, bump pin coordinates, and classified 2-pin netlists.

## Regenerating Benchmarks

Requirements: Python 3.9+ and `PyYAML`.

```bash
# Regenerate all b01-b06 tech LEFs, die LEFs, connection DEFs, and portable TCLs
python benchmark/generator/generate.py

# Regenerate a subset into a custom output directory
python benchmark/generator/generate.py --cases b01,b02 --output-dir /tmp/my_bench

# Regenerate normalized APD JSON models (and cross-check against connection DEFs)
python benchmark/generator/export_apd_models.py
```

## Regression & Geometric Verification

Run all six benchmarks (or a subset) through `d2d_router` and automatically verify connectivity, same-layer trace spacing (`>= 2 um`), trace-to-foreign-via clearance (`>= 2 um`), $135^\circ$ turn style, self-crossings, and die bounds:

```bash
# Full b01-b06 regression (default: MindOpt, 1 thread)
python benchmark/run_regression.py --router /path/to/d2d_router

# Subset with lp_solve fallback for Phase 3 grid MILPs
python benchmark/run_regression.py \
  --router /path/to/d2d_router \
  --cases b01,b02,b03 \
  --threads 1 \
  --grid-solver lp_solve \
  --output-dir benchmark/_regression_out
```

Verify any routed DEF independently (pure Python standard library, no extra dependencies):

```bash
python benchmark/verify_layout.py \
  path/to/x_32_col_8_pitch_32__x_32_col_8_pitch_32__gr.def \
  --tcl benchmark/generated/ours/tcls/x_32_col_8_pitch_32__x_32_col_8_pitch_32.tcl \
  --apd-model benchmark/generated/apd/b01.json
```
