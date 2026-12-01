"""Summarize APD ASR routing runs against the reference routing CSV table."""
from __future__ import annotations

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
import sys

SCRIPT_DIR = Path(__file__).resolve().parent
BASELINE_DIR = SCRIPT_DIR.parent
if str(BASELINE_DIR) not in sys.path:
    sys.path.insert(0, str(BASELINE_DIR))

from common_env import REPO_ROOT  # noqa: E402

DEFAULT_WORK_ROOT = SCRIPT_DIR / "workspace"
DEFAULT_REF_CSV = REPO_ROOT / "experiment_result" / "reference_tables" / "routing_comparison_b01_b06.csv"


def _layer_lengths(run_dir: Path) -> dict[str, float]:
    csv_path = run_dir / "native_tracks.csv"
    lengths: dict[str, float] = defaultdict(float)
    if not csv_path.exists():
        return {}
    with csv_path.open(encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            layer = row["layer"].split("/")[-1].upper()
            sx, sy = float(row["start_x_um"]), float(row["start_y_um"])
            ex, ey = float(row["end_x_um"]), float(row["end_y_um"])
            lengths[layer] += math.hypot(ex - sx, ey - sy)
    return {k: round(v, 1) for k, v in sorted(lengths.items())}


def _parallel_coupling_proxy(run_dir: Path, max_c2c_um: float = 16.0) -> dict[str, float]:
    """Compute total overlapping parallel length and weighted median center-to-center distance."""
    csv_path = run_dir / "native_tracks.csv"
    if not csv_path.exists():
        return {}
    by_layer: dict[str, list[tuple[str, float, float, float, float, float, float]]] = defaultdict(list)
    with csv_path.open(encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            if row["kind"].strip().lower() != "line":
                continue
            layer = row["layer"].split("/")[-1].upper()
            net = row["net"].strip().upper()
            sx, sy = float(row["start_x_um"]), float(row["start_y_um"])
            ex, ey = float(row["end_x_um"]), float(row["end_y_um"])
            dx, dy = ex - sx, ey - sy
            seg_len = math.hypot(dx, dy)
            if seg_len < 1.0:
                continue
            by_layer[layer].append((net, sx, sy, ex, ey, dx / seg_len, dy / seg_len))

    pairs: list[tuple[float, float]] = []
    close_4um_len = 0.0
    close_8um_len = 0.0
    for segs in by_layer.values():
        n = len(segs)
        for i in range(n):
            n1, sx1, sy1, ex1, ey1, ux1, uy1 = segs[i]
            p1_a = sx1 * ux1 + sy1 * uy1
            p1_b = ex1 * ux1 + ey1 * uy1
            lo1, hi1 = min(p1_a, p1_b), max(p1_a, p1_b)
            nrm1 = -uy1 * sx1 + ux1 * sy1
            for j in range(i + 1, n):
                n2, sx2, sy2, ex2, ey2, ux2, uy2 = segs[j]
                if n1 == n2:
                    continue
                if abs(ux1 * ux2 + uy1 * uy2) < 0.999:
                    continue
                p2_a = sx2 * ux1 + sy2 * uy1
                p2_b = ex2 * ux1 + ey2 * uy1
                ov = min(hi1, max(p2_a, p2_b)) - max(lo1, min(p2_a, p2_b))
                if ov <= 0.5:
                    continue
                nrm2 = -uy1 * sx2 + ux1 * sy2
                dist_um = abs(nrm1 - nrm2)
                if dist_um <= max_c2c_um:
                    pairs.append((dist_um, ov))
                    if dist_um <= 4.5:
                        close_4um_len += ov
                    if dist_um <= 8.5:
                        close_8um_len += ov

    total_ov = sum(w for _, w in pairs)
    med = 0.0
    if total_ov > 0:
        pairs.sort(key=lambda t: t[0])
        acc = 0.0
        half = total_ov / 2.0
        for d, w in pairs:
            acc += w
            if acc >= half:
                med = d
                break
    return {
        "ov_16um": round(total_ov, 1),
        "ov_8um": round(close_8um_len, 1),
        "ov_4um": round(close_4um_len, 1),
        "med_c2c_um": round(med, 2),
    }


def _load_reference_table(ref_csv: Path) -> dict[str, dict[str, str]]:
    if not ref_csv.is_file():
        return {}
    by_case: dict[str, dict[str, str]] = {}
    with ref_csv.open(encoding="utf-8", newline="") as fh:
        for row in csv.DictReader(fh):
            cid = row.get("case", "").strip()
            if cid.startswith("b"):
                by_case[cid] = row
    return by_case


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", type=Path, default=DEFAULT_WORK_ROOT)
    parser.add_argument("--reference-csv", type=Path, default=DEFAULT_REF_CSV)
    parser.add_argument("--variants", nargs="*", default=None)
    parser.add_argument("--coupling", action="store_true")
    parser.add_argument("--report-dir", type=Path, default=None)
    args = parser.parse_args()

    ref_by_case = _load_reference_table(args.reference_csv.resolve())
    runs_root = args.work_dir.resolve() / "runs"
    if not runs_root.exists():
        print(f"No APD runs directory found at {runs_root}")
        return

    variants = args.variants or sorted(p.name for p in runs_root.iterdir() if p.is_dir())
    collected: list[dict[str, object]] = []
    for variant in variants:
        summary_path = runs_root / variant / "summary.json"
        if summary_path.exists():
            rows = json.loads(summary_path.read_text(encoding="utf-8"))
        else:
            rows = [
                json.loads(m.read_text(encoding="utf-8"))
                for m in sorted((runs_root / variant).glob("*/*/metrics.json"))
            ]
        if not rows:
            continue
        print(f"=== Variant: {variant} ===")
        for rec in rows:
            case_name = rec["case_name"]
            row_id = rec["row_id"]
            ref = ref_by_case.get(row_id, {})
            run_dir = Path(rec["run_dir"])
            ll = _layer_lengths(run_dir)
            cp = (
                _parallel_coupling_proxy(run_dir)
                if (args.coupling or args.report_dir) and rec.get("routed_nets", 0) > 0
                else {}
            )
            extra = f" coupling={cp}" if args.coupling and cp else ""
            print(
                f"  {row_id} ({rec.get('status')}): routed={rec.get('routed_nets')}/{rec.get('total_nets')} "
                f"layers={rec.get('layer_count')} wl={rec.get('wirelength_um')} drc={rec.get('drc_count')} "
                f"time={rec.get('routing_seconds')}s layer_wl={ll}{extra} "
                f"[Ours wl={ref.get('wirelength_Ours_um', '')} L={ref.get('layers_Ours', '')}]"
            )
            collected.append(
                {
                    "variant": variant,
                    "row_id": row_id,
                    "case_name": case_name,
                    "status": rec.get("status"),
                    "routed_nets": rec.get("routed_nets"),
                    "total_nets": rec.get("total_nets"),
                    "layers": rec.get("layer_count"),
                    "wirelength_um": rec.get("wirelength_um"),
                    "drc_count": rec.get("drc_count"),
                    "routing_seconds": rec.get("routing_seconds"),
                    "ov_16um": cp.get("ov_16um", ""),
                    "ov_8um": cp.get("ov_8um", ""),
                    "ov_4um": cp.get("ov_4um", ""),
                    "med_c2c_um": cp.get("med_c2c_um", ""),
                    "layer_wl": json.dumps(ll, sort_keys=True),
                    "fr_wl": ref.get("wirelength_FR_um", ""),
                    "fr_layers": ref.get("layers_FR", ""),
                    "siar_wl": ref.get("wirelength_SIAR_um", ""),
                    "siar_layers": ref.get("layers_SIAR", ""),
                    "ours_wl": ref.get("wirelength_Ours_um", ""),
                    "ours_layers": ref.get("layers_Ours", ""),
                }
            )

    if args.report_dir:
        args.report_dir.mkdir(parents=True, exist_ok=True)
        csv_path = args.report_dir / "routing_comparison.csv"
        fieldnames = list(collected[0].keys()) if collected else []
        with csv_path.open("w", encoding="utf-8", newline="") as fh:
            writer = csv.DictWriter(fh, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(collected)
        md_lines = [
            "# APD ASR Routing Comparison (b01-b06)",
            "",
            "| Variant | Case | Status | Routed | Layers | Wirelength (um) | DRC | Time (s) | ov_4um | ov_8um | ov_16um | SIAR WL / L | Ours WL / L |",
            "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ]
        for r in collected:
            md_lines.append(
                f"| {r['variant']} | {r['row_id']} | {r['status']} | {r['routed_nets']}/{r['total_nets']} | "
                f"{r['layers']} | {r['wirelength_um']} | {r['drc_count']} | {r['routing_seconds']} | "
                f"{r['ov_4um']} | {r['ov_8um']} | {r['ov_16um']} | "
                f"{r['siar_wl']} / {r['siar_layers']} | {r['ours_wl']} / {r['ours_layers']} |"
            )
        (args.report_dir / "routing_comparison.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")
        print(f"Wrote reports to {args.report_dir}")


if __name__ == "__main__":
    main()
