# Experiment Results & Pure-Python VTF Verification

This directory archives the electromagnetic simulation artifacts and reference CSV tables for all five routers (**Ours**, **FreeRouting**, **APD-even**, **APD-space6**, **SIAR**) across benchmarks **`b01`–`b06`** (732 total routed nets, 576 mainband channels), together with a standalone pure-Python (`numpy` + stdlib) verifier for multi-frequency VTF evaluation from the 30 archived Touchstone S-parameter files.

---

## Directory Layout

- **`gds/{ours,freerouting,apd_even,apd_space6,siar}/b01..b06.gds`**
  All 30 canonical flat GDSII layouts imported into Keysight ADS Momentum on the shared G–S–G stripline stackup (`baseline/ads/config/proj.ltd`, SHA-256 `26d7bfc9c4116ef25f448e16c74143d69c0a254d7fba2e57f8bb8f21cffd40a8`).
- **`touchstone/{ours,freerouting,apd_even,apd_space6,siar}/b01..b06.s{128,256}p.gz`**
  All 30 canonical 4 / 8 / 16 GHz (8 / 16 / 32 GT/s Nyquist) 50 Ω Touchstone files, deterministically gzip-compressed (`b01`–`b03`: 128 ports / 64 mainband channels; `b04`–`b06`: 256 ports / 128 mainband channels).
- **`touchstone/manifest.json`**
  Exact provenance and SHA-256 checksums (`raw_sha256`, `gz_sha256`, `gds_sha256`, `common_stack_proj_ltd_sha256`) and open-net exclusion records for incomplete APD layouts (`apd_even/b06`: `Net89, Net96, Net114`; `apd_space6/b03`: `Net53`; `apd_space6/b06`: `Net6, Net18, Net62`).
- **`reference_tables/`**
  Archived CSV summaries for routing metrics, per-stage runtimes, and multi-frequency VTF evaluation:
  - `routing_comparison_b01_b06.csv` — Wirelength, signal-layer count, completion, and runtime across all 5 methods.
  - `stage_runtime.csv` — Per-phase runtime breakdown (Global, Coordinate, Grid, Other, Total) for **Ours**.
  - `case_frequency_vtf.csv` — All 90 method × case × frequency VTF summary rows.
  - `method_frequency_vtf.csv` — All 15 method × frequency aggregated VTF rows (576 channels per frequency).
- **`scripts/`**
  - `compute_vtf.py` — Standalone `numpy`-only UCIe 1.1 Fig. 5-16 VTF engine supporting `.s*p` and `.s*p.gz` (`R_TX = 25 Ω`, `C_TX = 250 fF`, `C_RX = 200 fF`, 19 strongest aggressors, UCIe 4/8/16 GHz compliance limits).
  - `verify_vtf.py` — One-command multi-frequency VTF evaluation and strict numerical verification against `reference_tables/`.

---

## One-Command VTF Verification

No MATLAB or Keysight ADS installation is required—only Python 3 and `numpy`:

```bash
python experiment_result/scripts/verify_vtf.py
```

This script:
1. Loads all 30 compressed Touchstone files in `experiment_result/touchstone/` and resolves channel-to-net metadata from `baseline/routed_layouts/`.
2. Computes loaded VTF loss, crosstalk, loss/crosstalk margins, and UCIe pass counts at 4, 8, and 16 GHz (excluding open APD channels from connected loss/margin statistics while counting them as overall pass failures).
3. Prints the complete multi-frequency VTF summary (`Mean Worst`, `Mean Median`, `Min Margin`, and `Overall Pass` across all 576 mainband channels).
4. Asserts exact agreement with `reference_tables/case_frequency_vtf.csv` (90 rows) and `reference_tables/method_frequency_vtf.csv` (15 rows) within `< 1e-6 dB` and `0` pass-count discrepancies.

To evaluate an individual Touchstone file directly:

```bash
python experiment_result/scripts/compute_vtf.py \
  experiment_result/touchstone/ours/b01.s128p.gz \
  --txt baseline/routed_layouts/ours/b01/b01__gr.txt \
  --out-dir /tmp/vtf_b01
```
