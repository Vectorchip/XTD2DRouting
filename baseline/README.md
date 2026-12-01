# Baselines and Full-Wave EM Extraction Flow

This directory contains reproducible scripts, common-stack EM configurations, and canonical routed layouts (`b01`–`b06`) for the baseline routers and Keysight ADS Momentum verification.

> **Note on third-party tools and licenses:** Commercial EDA tools (Cadence APD 25.1, Keysight ADS 2024.20), `freerouting-2.0.1.jar`, and license files are **not** bundled in this repository. Configure local installation paths in the repository-root `.env` file.

---

## Platform Compatibility Matrix

| Component | Directory | Linux / Docker | Windows Host | External Tool Requirement |
| :--- | :--- | :---: | :---: | :--- |
| **FreeRouting 2.0.1 (`FR`)** | `baseline/freerouting/` | Yes | Yes | Java 21 (`java`, `javac`) + `freerouting-2.0.1.jar` |
| **Cadence APD 25.1 ASR (`APD-even`, `APD-space6`)** | `baseline/apd/` | No | Yes | Cadence SPB 25.1 (`allegro.exe -apd`, `create_sym.exe`, `techfile.exe`) |
| **Keysight ADS Momentum 2024.20** | `baseline/ads/` | No | Yes | Keysight ADS 2024.20 (`adsMomWrapper.bat`, `ds_export.exe`, optional `strm2oa.exe`) |
| **Pure-Python VTF Evaluation** | `experiment_result/scripts/` | Yes | Yes | Python 3 + `numpy` (no MATLAB, no ADS needed) |

---

## Environment Variables (`.env`)

`baseline/common_env.py` automatically loads the repository-root `.env` file (without requiring `python-dotenv`). Define only the tools you intend to invoke:

```dotenv
# FreeRouting 2.0.1 (Linux or Windows)
FREEROUTING_JAR=/path/to/freerouting-2.0.1.jar
JAVA_BIN=java
JAVAC_BIN=javac

# Cadence SPB 25.1 APD (Windows only)
CADENCE_SPB_ROOT=/path/to/SPB_25.1
CADENCE_PRODUCT=AllegroX_SiP_Pro

# Keysight ADS 2024.20 Momentum (Windows only)
ADS_HOME=/path/to/ADS2024_Update2
ADS_LICENSE_FILE=27009@localhost
ADS_WORK_DIR=baseline/ads/runs
# Optional: path to an existing ADS OA workspace template with MyLibrary_lib tech definitions
# ADS_TEMPLATE_WORKSPACE=
```

---

## 1. FreeRouting 2.0.1 (`FR`)

FreeRouting 2.0.1 is run headlessly with fixed router settings (`baseline/freerouting/freerouting_router_settings.json`: `max_passes=100`, `fanout_max_passes=20`, `via_costs=50`, `plane_via_costs=5`, `start_ripup_costs=100`). By default, `run_freerouting.py` compiles and invokes `WaitForSession.java` to wait for non-empty Specctra `.ses` bytes before exiting (avoiding the FreeRouting 2.0.1 CLI 0-byte `.ses` race condition).

```bash
# Run all six canonical cases (b01-b06) from benchmark/generated/freerouting/
python baseline/freerouting/run_freerouting.py --all --overwrite

# Run a single case
python baseline/freerouting/run_freerouting.py b01 --output baseline/freerouting/runs
```

Each case writes `<case>.ses`, `run.log`, and `metrics.json` (wirelength, layer usage, via count, routed nets, runtime).

---

## 2. Cadence APD 25.1 ASR (`APD-even` and `APD-space6`, Windows)

Both APD baselines use `HIGH_DENSITY_INTERCON` D2D routing with the canonical signal-layer counts by default (`--layers canonical`):
- **`b01`–`b03` (x32):** `L2` (`M2, M4`)
- **`b04`–`b06` (x64):** `L3` (`M2, M4, M6`)

```powershell
# 1. Verify benchmark model parsing (b01-b06)
python baseline/apd/case_model.py

# 2. Build APD symbol libraries and board databases (.mcm) for b01-b06
python baseline/apd/build_apd_db.py --all

# 3. Run APD-even (even trace distribution on canonical L2/L3 layers)
python baseline/apd/run_asr.py --preset apd_even --all

# 4. Run APD-space6 (6 um mainband spacing rule outside bump-escape region on canonical L2/L3 layers)
python baseline/apd/run_asr.py --preset apd_space6 --all

# 5. Summarize and compare against the reference routing CSV
python baseline/apd/analyze_routing.py --coupling
```

Each run exports native CSV geometry, `<case>__gr.def`, `<case>__gr.txt`, and `metrics.json`.

---

## 3. Keysight ADS Momentum 2024.20 Common-Stack Extraction (Windows)

All five routers are evaluated on the exact same G–S–G stripline stackup (`baseline/ads/config/proj.ltd`, SHA-256 `26d7bfc9c4116ef25f448e16c74143d69c0a254d7fba2e57f8bb8f21cffd40a8`) and solver options (`baseline/ads/config/proj.opt`).

```powershell
# Standalone DEF -> flat GDSII conversion (cross-platform, requires gdspy + pyyaml)
python baseline/ads/def_to_gds.py `
  baseline/routed_layouts/ours/b01/b01__gr.def `
  baseline/ads/runs/b01__gr.gds `
  --map-out baseline/ads/runs/layers.map

# End-to-end headless ADS Momentum extraction + Touchstone export + VTF evaluation (Windows)
pwsh baseline/ads/run_ads_momentum.ps1 `
  -DefPath baseline/routed_layouts/ours/b01/b01__gr.def `
  -EndpointPath baseline/routed_layouts/ours/b01/b01__gr.txt `
  -FrequencyGHz 4,8,16
```

---

## 4. Canonical Routed Layouts (`baseline/routed_layouts/`)

Exact routed outputs for all five methods across `b01`–`b06` (60 files total, indexed with SHA-256 checksums in `baseline/routed_layouts/manifest.json`):
- `ours/b01..b06/`: `<b0i>__gr.def`, `<b0i>__gr.txt`
- `freerouting/b01..b06/`: `<b0i>.dsn`, `<b0i>.ses`
- `apd_even/b01..b06/`: `<b0i>__gr.def`, `<b0i>__gr.txt` (`L2` for `b01`–`b03`, `L3` for `b04`–`b06`)
- `apd_space6/b01..b06/`: `<b0i>__gr.def`, `<b0i>__gr.txt` (`L2` for `b01`–`b03`, `L3` for `b04`–`b06`)
- `siar/b01..b06/`: `<b0i>__gr.def`, `<b0i>__gr.txt`
