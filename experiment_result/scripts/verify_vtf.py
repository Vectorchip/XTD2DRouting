"""Verify multi-frequency VTF evaluation across b01-b06 from archived Touchstone files.

Reads all 30 canonical 4/8/16 GHz Touchstone files (`experiment_result/touchstone/*/*.s*p.gz`),
computes UCIe 1.1 VTF loss, crosstalk, margins, and Nyquist-rate pass counts in pure Python
(`numpy` + stdlib only), prints the aggregated multi-frequency VTF summary, and verifies every
one of the 90 case-frequency rows and 15 method-frequency rows against
`experiment_result/reference_tables/` with tolerance `max_abs_diff_db < 1e-6` and `0` pass-count
discrepancies.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from statistics import median
import sys
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
EXP_ROOT = SCRIPT_DIR.parent
REPO_ROOT = EXP_ROOT.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from compute_vtf import (  # noqa: E402
    VtfConfig,
    analyze_touchstone,
    build_line_metadata,
    evaluate_ucie_vtf_compliance,
)

METHODS = ("Ours", "FreeRouting", "SIAR", "APD-even", "APD-space6")
SUMMARY_METHOD_ORDER = ("FreeRouting", "APD-even", "APD-space6", "SIAR", "Ours")
SUMMARY_SHORT_NAME = {
    "FreeRouting": "FR",
    "APD-even": "APD-ev",
    "APD-space6": "APD-s6",
    "SIAR": "SIAR",
    "Ours": "Ours",
}
FREQUENCIES_GHZ = (4, 8, 16)
TOLERANCE_DB = 1e-6


def _resolve_txt_path(method_dir: str, case_id: str) -> Path | None:
    candidate = REPO_ROOT / "baseline" / "routed_layouts" / method_dir / case_id / f"{case_id}__gr.txt"
    return candidate if candidate.is_file() else None


def evaluate_all(
    touchstone_root: Path,
    ref_case_csv: Path,
    ref_method_csv: Path,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], dict[tuple[str, int], dict[str, float]]]:
    manifest = json.loads((touchstone_root / "manifest.json").read_text(encoding="utf-8"))
    entries = manifest["entries"]
    if len(entries) != 30:
        raise RuntimeError(f"Expected 30 canonical Touchstone entries, found {len(entries)}")

    cfg = VtfConfig()
    case_rows: list[dict[str, Any]] = []
    pooled: dict[tuple[str, int], tuple[list[float], list[float], list[float], list[float]]] = {}

    for entry in entries:
        method = str(entry["method"])
        method_dir = str(entry["method_dir"])
        case_id = str(entry["case_id"])
        ts_path = touchstone_root / entry["touchstone_gz"]
        excluded_nets = set(entry.get("open_net_exclusions", []))

        result = analyze_touchstone(ts_path, config=cfg)
        num_lines = int(result["num_lines"])
        txt_path = _resolve_txt_path(method_dir, case_id)
        metadata = build_line_metadata(num_lines=num_lines, txt_path=txt_path)

        if excluded_nets:
            known_nets = {m["net_name"] for m in metadata}
            missing = excluded_nets - known_nets
            if missing:
                raise RuntimeError(
                    f"Open-net exclusion(s) {sorted(missing)} not found in port metadata for {method} {case_id} "
                    f"(txt={txt_path})"
                )

        freqs_ghz = result["frequencies_ghz"]
        for freq_target in FREQUENCIES_GHZ:
            matches = [idx for idx, f in enumerate(freqs_ghz) if abs(float(f) - freq_target) < 1e-3]
            if len(matches) != 1:
                raise RuntimeError(f"Frequency {freq_target} GHz not uniquely present in {ts_path}")
            f_idx = matches[0]

            valid_loss: list[float] = []
            all_xt: list[float] = []
            loss_margins: list[float] = []
            xt_margins: list[float] = []
            overall_pass = 0
            loss_only_fail = 0
            xt_only_fail = 0
            both_fail = 0

            for line_idx, meta in enumerate(metadata):
                loss_val = float(result["loss_db"][line_idx, f_idx])
                xt_val = float(result["xtalk_db"][line_idx, f_idx])
                all_xt.append(xt_val)
                if meta["net_name"] in excluded_nets:
                    continue
                valid_loss.append(loss_val)
                comp = evaluate_ucie_vtf_compliance(float(freq_target), loss_val, xt_val)
                loss_margins.append(float(comp["loss_margin_db"]))
                xt_margins.append(float(comp["crosstalk_margin_db"]))
                l_ok = bool(comp["loss_pass"])
                x_ok = bool(comp["crosstalk_pass"])
                if l_ok and x_ok:
                    overall_pass += 1
                elif not l_ok and x_ok:
                    loss_only_fail += 1
                elif l_ok and not x_ok:
                    xt_only_fail += 1
                else:
                    both_fail += 1

            open_channels = len(excluded_nets)
            if overall_pass + open_channels + loss_only_fail + xt_only_fail + both_fail != num_lines:
                raise RuntimeError(f"Channel classification mismatch for {method} {case_id} @ {freq_target} GHz")

            case_rows.append(
                {
                    "method": method,
                    "case_id": case_id,
                    "frequency_ghz": freq_target,
                    "data_rate_gts": 2 * freq_target,
                    "channels": num_lines,
                    "worst_loss_db": min(valid_loss),
                    "median_loss_db": median(valid_loss),
                    "worst_xt_db": max(all_xt),
                    "median_xt_db": median(all_xt),
                    "overall_pass": overall_pass,
                    "loss_channels": len(valid_loss),
                    "open_channels": open_channels,
                    "loss_only_fail": loss_only_fail,
                    "xt_only_fail": xt_only_fail,
                    "both_fail": both_fail,
                    "min_loss_margin_db": min(loss_margins),
                    "min_xt_margin_db": min(xt_margins),
                }
            )
            bucket = pooled.setdefault((method, freq_target), ([], [], [], []))
            bucket[0].extend(valid_loss)
            bucket[1].extend(all_xt)
            bucket[2].extend(loss_margins)
            bucket[3].extend(xt_margins)

    case_rows.sort(key=lambda r: (METHODS.index(r["method"]), r["case_id"], r["frequency_ghz"]))

    method_rows: list[dict[str, Any]] = []
    summary_stats: dict[tuple[str, int], dict[str, float]] = {}
    for method in METHODS:
        for freq_target in FREQUENCIES_GHZ:
            group = [r for r in case_rows if r["method"] == method and r["frequency_ghz"] == freq_target]
            if len(group) != 6:
                raise RuntimeError(f"Expected 6 cases for {method} @ {freq_target} GHz, got {len(group)}")
            summed = {
                key: sum(int(r[key]) for r in group)
                for key in (
                    "channels",
                    "overall_pass",
                    "loss_channels",
                    "open_channels",
                    "loss_only_fail",
                    "xt_only_fail",
                    "both_fail",
                )
            }
            loss_pool, xt_pool, loss_margin_pool, xt_margin_pool = pooled[(method, freq_target)]
            pass_pct = 100.0 * summed["overall_pass"] / summed["channels"]
            method_rows.append(
                {
                    "method": method,
                    "frequency_ghz": freq_target,
                    **summed,
                    "overall_pass_percent": pass_pct,
                    "worst_loss_db": min(loss_pool),
                    "pooled_median_loss_db": median(loss_pool),
                    "worst_xt_db": max(xt_pool),
                    "pooled_median_xt_db": median(xt_pool),
                }
            )
            summary_stats[(method, freq_target)] = {
                "mean_worst_loss_db": sum(r["worst_loss_db"] for r in group) / 6.0,
                "mean_median_loss_db": sum(r["median_loss_db"] for r in group) / 6.0,
                "min_loss_margin_db": min(loss_margin_pool),
                "mean_worst_xt_db": sum(r["worst_xt_db"] for r in group) / 6.0,
                "mean_median_xt_db": sum(r["median_xt_db"] for r in group) / 6.0,
                "min_xt_margin_db": min(xt_margin_pool),
                "overall_pass": summed["overall_pass"],
                "channels": summed["channels"],
                "overall_pass_percent": pass_pct,
            }

    # Verify all 90 case-frequency rows against reference_tables/case_frequency_vtf.csv
    with ref_case_csv.open(encoding="utf-8", newline="") as fh:
        ref_case_map = {(r["method"], r["case_id"], int(r["frequency_ghz"])): r for r in csv.DictReader(fh)}
    if len(ref_case_map) != 90:
        raise RuntimeError(f"Expected 90 rows in {ref_case_csv}, got {len(ref_case_map)}")

    max_case_diff_db = 0.0
    case_count_mismatches = 0
    for row in case_rows:
        ref = ref_case_map[(row["method"], row["case_id"], row["frequency_ghz"])]
        for col in ("worst_loss_db", "median_loss_db", "worst_xt_db", "median_xt_db"):
            diff = abs(float(row[col]) - float(ref[col]))
            max_case_diff_db = max(max_case_diff_db, diff)
        for col in ("channels", "overall_pass", "loss_channels", "open_channels", "loss_only_fail", "xt_only_fail", "both_fail"):
            if int(row[col]) != int(ref[col]):
                case_count_mismatches += 1
                print(
                    f"COUNT MISMATCH {row['method']} {row['case_id']} {row['frequency_ghz']}GHz {col}: "
                    f"computed={row[col]} ref={ref[col]}"
                )

    # Verify all 15 method-frequency rows against reference_tables/method_frequency_vtf.csv
    with ref_method_csv.open(encoding="utf-8", newline="") as fh:
        ref_method_map = {(r["method"], int(r["frequency_ghz"])): r for r in csv.DictReader(fh)}
    if len(ref_method_map) != 15:
        raise RuntimeError(f"Expected 15 rows in {ref_method_csv}, got {len(ref_method_map)}")

    max_method_diff_db = 0.0
    method_count_mismatches = 0
    for row in method_rows:
        ref = ref_method_map[(row["method"], row["frequency_ghz"])]
        for col in ("worst_loss_db", "pooled_median_loss_db", "worst_xt_db", "pooled_median_xt_db"):
            diff = abs(float(row[col]) - float(ref[col]))
            max_method_diff_db = max(max_method_diff_db, diff)
        for col in ("channels", "overall_pass", "loss_channels", "open_channels", "loss_only_fail", "xt_only_fail", "both_fail"):
            if int(row[col]) != int(ref[col]):
                method_count_mismatches += 1
                print(
                    f"AGG COUNT MISMATCH {row['method']} {row['frequency_ghz']}GHz {col}: "
                    f"computed={row[col]} ref={ref[col]}"
                )

    max_diff_db = max(max_case_diff_db, max_method_diff_db)
    total_count_mismatches = case_count_mismatches + method_count_mismatches

    _print_vtf_summary(summary_stats)
    print()
    print(f"Verified 90 case-frequency rows   : max_abs_diff_db = {max_case_diff_db:.3e}, count_mismatches = {case_count_mismatches}")
    print(f"Verified 15 method-frequency rows : max_abs_diff_db = {max_method_diff_db:.3e}, count_mismatches = {method_count_mismatches}")

    if max_diff_db >= TOLERANCE_DB or total_count_mismatches != 0:
        raise AssertionError(
            f"VTF verification failed: max_abs_diff_db={max_diff_db:.3e} (limit {TOLERANCE_DB:.1e}), "
            f"count_mismatches={total_count_mismatches}"
        )
    print("PASS: All 90 case-frequency rows and 15 method-frequency rows match reference_tables/ (< 1e-6 dB, 0 mismatches).")
    return case_rows, method_rows, summary_stats


def _print_vtf_summary(summary_stats: dict[tuple[str, int], dict[str, float]]) -> None:
    headers = [SUMMARY_SHORT_NAME[m] for m in SUMMARY_METHOD_ORDER]
    print("=" * 114)
    print("Five-Method Multi-Frequency VTF Summary Across b01-b06 (576 Mainband Channels)")
    print("=" * 114)
    loss_hdr = " ".join(f"{h:>8s}" for h in headers)
    xt_hdr = " ".join(f"{h:>8s}" for h in headers)
    print(f"{'Freq (Rate)':<16s} {'Metric':<13s} | {loss_hdr} | {xt_hdr}")
    print("-" * 114)
    for freq in FREQUENCIES_GHZ:
        label = f"{freq} GHz ({2 * freq} GT/s)"
        rows_def = [
            ("Mean Worst", "mean_worst_loss_db", "mean_worst_xt_db", "{:+.2f}", "{:+.2f}"),
            ("Mean Median", "mean_median_loss_db", "mean_median_xt_db", "{:+.2f}", "{:+.2f}"),
            ("Min Margin", "min_loss_margin_db", "min_xt_margin_db", "{:+.2f}", "{:+.2f}"),
        ]
        for idx, (metric_name, l_key, x_key, l_fmt, x_fmt) in enumerate(rows_def):
            fl = label if idx == 0 else ""
            l_vals = " ".join(f"{l_fmt.format(summary_stats[(m, freq)][l_key]):>8s}" for m in SUMMARY_METHOD_ORDER)
            x_vals = " ".join(f"{x_fmt.format(summary_stats[(m, freq)][x_key]):>8s}" for m in SUMMARY_METHOD_ORDER)
            print(f"{fl:<16s} {metric_name:<13s} | {l_vals} | {x_vals}")
        pass_vals = " ".join(
            f"{summary_stats[(m, freq)]['overall_pass_percent']:7.1f}%" for m in SUMMARY_METHOD_ORDER
        )
        print(f"{'':<16s} {'Overall Pass':<13s} | {'All connected channels pass loss':^44s} | {pass_vals}")
        print("-" * 114)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--touchstone-dir", type=Path, default=EXP_ROOT / "touchstone")
    parser.add_argument(
        "--ref-case-csv",
        type=Path,
        default=EXP_ROOT / "reference_tables" / "case_frequency_vtf.csv",
    )
    parser.add_argument(
        "--ref-method-csv",
        type=Path,
        default=EXP_ROOT / "reference_tables" / "method_frequency_vtf.csv",
    )
    args = parser.parse_args()
    evaluate_all(args.touchstone_dir, args.ref_case_csv, args.ref_method_csv)


if __name__ == "__main__":
    main()
