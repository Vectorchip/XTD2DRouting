#!/usr/bin/env python3
"""End-to-end regression and geometric verification runner for benchmarks b01-b06.

Generates a runtime TCL script per case pointing output to ``--output-dir/<case_id>/``,
invokes ``d2d_router``, captures ``CHIPLET_GR_RUNTIME_SEC``, runs ``verify_layout.py``,
prints a Markdown summary table, and exits non-zero if any case fails.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional, Sequence

BENCHMARK_ROOT = Path(__file__).resolve().parent
SPECS_DIR = BENCHMARK_ROOT / "specs"
OURS_DIR = BENCHMARK_ROOT / "generated" / "ours"
APD_DIR = BENCHMARK_ROOT / "generated" / "apd"
DEFAULT_OUTPUT_DIR = BENCHMARK_ROOT / "_regression_out"

if str(BENCHMARK_ROOT) not in sys.path:
    sys.path.insert(0, str(BENCHMARK_ROOT))

from verify_layout import resolve_tech_lef_from_tcl, verify_layout  # noqa: E402

_RUNTIME_RE = re.compile(r"CHIPLET_GR_RUNTIME_SEC:\s*([0-9]+(?:\.[0-9]+)?)")
_READ_LEF_RE = re.compile(r"^\s*read_lef\s+(.+?)\s*$")
_READ_DEF_RE = re.compile(r"^\s*read_def\s+(.+?)\s*$")
_READ_YAML_RE = re.compile(r"^\s*read_chiplet_yaml\s+-system\s+(\S+)\s+-chiplet_dir\s+(\S+)\s*$")


def _load_cases(cases_arg: str) -> List[Dict[str, Any]]:
    registry = json.loads((SPECS_DIR / "cases.json").read_text(encoding="utf-8"))["cases"]
    if cases_arg.strip().lower() in ("", "all"):
        return list(registry)

    by_id = {c["case_id"]: c for c in registry}
    by_sys = {c["system"]: c for c in registry}
    selected: List[Dict[str, Any]] = []
    seen = set()
    for token in [t.strip() for t in cases_arg.split(",") if t.strip()]:
        entry = by_id.get(token) or by_sys.get(token)
        if entry is None:
            raise SystemExit(f"Unknown case '{token}'. Available: {', '.join(by_id.keys())}")
        if entry["case_id"] not in seen:
            seen.add(entry["case_id"])
            selected.append(entry)
    return selected


def _resolve_from_template(template_tcl: Path, raw_path: str) -> str:
    p = Path(raw_path.strip().strip("'\""))
    if not p.is_absolute():
        p = (template_tcl.parent / p).resolve()
    return str(p).replace("\\", "/")


def _build_runtime_tcl(
    case: Dict[str, Any],
    template_tcl: Path,
    case_out_dir: Path,
    *,
    threads: int,
    extra_gr_args: str = "",
) -> Path:
    if not template_tcl.is_file():
        raise FileNotFoundError(
            f"Template TCL not found: {template_tcl}. Run `python benchmark/generator/generate.py` first."
        )

    lefs: List[str] = []
    def_file = ""
    sys_yaml = ""
    chiplet_dir = ""

    for raw_line in template_tcl.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        m_lef = _READ_LEF_RE.match(line)
        if m_lef:
            lefs.append(_resolve_from_template(template_tcl, m_lef.group(1)))
            continue
        m_def = _READ_DEF_RE.match(line)
        if m_def:
            def_file = _resolve_from_template(template_tcl, m_def.group(1))
            continue
        m_yaml = _READ_YAML_RE.match(line)
        if m_yaml:
            sys_yaml = _resolve_from_template(template_tcl, m_yaml.group(1))
            chiplet_dir = _resolve_from_template(template_tcl, m_yaml.group(2))

    if not lefs or not def_file or not sys_yaml or not chiplet_dir:
        raise ValueError(f"Incomplete template TCL: {template_tcl}")

    sys_name = case["system"]
    min_layers = int(case["expected_layers"])
    out_dir_posix = str(case_out_dir.resolve()).replace("\\", "/")
    gr_flags = [f"-min_layer_num {min_layers}", f"-threads {int(threads)}"]
    if extra_gr_args.strip():
        gr_flags.append(extra_gr_args.strip())
    gr_flags.append(f"-rpt {sys_name}__gr.rpt")

    lines = [
        *[f"read_lef {p}" for p in lefs],
        f"read_def {def_file}",
        f"read_chiplet_yaml -system {sys_yaml} -chiplet_dir {chiplet_dir}",
        f"cd {out_dir_posix}",
        f"chiplet_gr {' '.join(gr_flags)}",
        f"write_def {sys_name}__gr.def",
        f"chiplet_write_port_location -rpt {sys_name}__gr.txt -only_data_port",
    ]
    runtime_tcl = case_out_dir / "run.tcl"
    runtime_tcl.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return runtime_tcl


def _run_case(
    case: Dict[str, Any],
    router_bin: str,
    output_dir: Path,
    *,
    threads: int,
    grid_solver: Optional[str],
    extra_gr_args: str,
    timeout_sec: int,
) -> Dict[str, Any]:
    cid = case["case_id"]
    sys_name = case["system"]
    template_tcl = OURS_DIR / "tcls" / f"{sys_name}.tcl"
    tech_lef = resolve_tech_lef_from_tcl(template_tcl)
    apd_model = APD_DIR / f"{cid}.json"

    case_out_dir = output_dir / cid
    case_out_dir.mkdir(parents=True, exist_ok=True)
    runtime_tcl = _build_runtime_tcl(
        case,
        template_tcl,
        case_out_dir,
        threads=threads,
        extra_gr_args=extra_gr_args,
    )

    env = os.environ.copy()
    if grid_solver:
        env["CHIPLET_GR_GRID_MILP_SOLVER"] = grid_solver

    cmd = [router_bin, str(runtime_tcl)]
    t0 = time.monotonic()
    timed_out = False
    try:
        proc = subprocess.run(
            cmd,
            cwd=str(case_out_dir),
            env=env,
            capture_output=True,
            text=True,
            timeout=timeout_sec,
        )
        rc = proc.returncode
        combined_log = (proc.stdout or "") + ("\n" + proc.stderr if proc.stderr else "")
    except subprocess.TimeoutExpired as exc:
        timed_out = True
        rc = -1
        out_str = exc.stdout.decode("utf-8", errors="replace") if isinstance(exc.stdout, bytes) else (exc.stdout or "")
        err_str = exc.stderr.decode("utf-8", errors="replace") if isinstance(exc.stderr, bytes) else (exc.stderr or "")
        combined_log = out_str + ("\n" + err_str if err_str else "") + f"\n[TIMEOUT after {timeout_sec}s]\n"

    wall_sec = time.monotonic() - t0
    log_path = case_out_dir / "run.log"
    log_path.write_text(combined_log, encoding="utf-8", newline="\n")

    m_rt = _RUNTIME_RE.search(combined_log)
    runtime_sec = float(m_rt.group(1)) if m_rt else wall_sec

    routed_def = case_out_dir / f"{sys_name}__gr.def"
    verify_res: Optional[Dict[str, Any]] = None
    failure_reasons: List[str] = []

    if timed_out:
        failure_reasons.append(f"timeout({timeout_sec}s)")
    elif rc != 0:
        failure_reasons.append(f"router_rc={rc}")

    if routed_def.is_file():
        verify_res = verify_layout(
            routed_def,
            tech_lef_path=tech_lef,
            apd_model_path=apd_model if apd_model.is_file() else None,
        )
        (case_out_dir / "verify_report.json").write_text(
            json.dumps(verify_res, indent=2) + "\n", encoding="utf-8", newline="\n"
        )
        if not verify_res["overall_pass"]:
            vs = verify_res["violation_summary"]
            bad = [f"{k}={v}" for k, v in vs.items() if v > 0]
            failure_reasons.append("verify(" + ",".join(bad) + ")")
    else:
        failure_reasons.append("missing_def")

    passed = len(failure_reasons) == 0
    metrics = (verify_res or {}).get("metrics", {})
    vs = (verify_res or {}).get("violation_summary", {})
    wl_um = metrics.get("wirelength_um")
    ref_wl = float(case["reference_wirelength_um"])
    wl_diff_pct = ((float(wl_um) - ref_wl) / ref_wl * 100.0) if wl_um is not None and ref_wl > 0 else None

    return {
        "case_id": cid,
        "system": sys_name,
        "passed": passed,
        "failure_reasons": failure_reasons,
        "router_rc": rc,
        "runtime_sec": round(runtime_sec, 3),
        "routed_nets": metrics.get("routed_nets", 0),
        "total_nets": metrics.get("total_nets", case["total_nets"]),
        "layers": metrics.get("layer_count", 0),
        "expected_layers": case["expected_layers"],
        "wirelength_um": wl_um,
        "reference_wirelength_um": case["reference_wirelength_um"],
        "wl_diff_pct": round(wl_diff_pct, 3) if wl_diff_pct is not None else None,
        "spacing_violations": int(vs.get("trace_spacing", 0)),
        "via_clearance_violations": int(vs.get("via_clearance", 0)),
        "other_violations": int(
            vs.get("shorts", 0)
            + vs.get("bend_135", 0)
            + vs.get("self_crossing", 0)
            + vs.get("unrouted", 0)
            + vs.get("out_of_bounds", 0)
        ),
        "output_dir": str(case_out_dir),
    }


def _format_markdown_table(rows: List[Dict[str, Any]]) -> str:
    header = (
        "| Case | Routed/Total | Layers | WL (um) | Ref WL Diff (%) | "
        "Spacing/Clearance Violations | Runtime (s) | Status |"
    )
    sep = "| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |"
    lines = [header, sep]
    for r in rows:
        routed_str = f"{r['routed_nets']}/{r['total_nets']}"
        layers_str = str(r["layers"]) if r["layers"] else "-"
        wl_str = f"{r['wirelength_um']:.1f}" if r["wirelength_um"] is not None else "-"
        diff_str = f"{r['wl_diff_pct']:+.2f}%" if r["wl_diff_pct"] is not None else "-"
        sc_viol = f"{r['spacing_violations']}/{r['via_clearance_violations']}"
        rt_str = f"{r['runtime_sec']:.2f}"
        status = "PASS" if r["passed"] else "FAIL (" + "; ".join(r["failure_reasons"]) + ")"
        lines.append(
            f"| {r['case_id']} | {routed_str} | {layers_str} | {wl_str} | {diff_str} | "
            f"{sc_viol} | {rt_str} | {status} |"
        )
    return "\n".join(lines)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Run b01-b06 routing regression and geometric verification."
    )
    parser.add_argument("--router", required=True, help="Path to d2d_router executable")
    parser.add_argument(
        "--cases",
        default="all",
        help="Comma-separated case IDs or system names (e.g. b01,b02) or 'all' (default: all)",
    )
    parser.add_argument("--threads", type=int, default=1, help="Solver threads (default: 1)")
    parser.add_argument(
        "--grid-solver",
        choices=["mindopt", "lp_solve"],
        default=None,
        help="Optional Phase 3 grid MILP solver override via CHIPLET_GR_GRID_MILP_SOLVER",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
        help=f"Output directory for regression artifacts (default: {DEFAULT_OUTPUT_DIR})",
    )
    parser.add_argument(
        "--extra-gr-args",
        default="",
        help="Optional extra flags appended to the chiplet_gr command",
    )
    parser.add_argument(
        "--timeout",
        type=int,
        default=600,
        help="Per-case timeout in seconds (default: 600)",
    )
    parser.add_argument(
        "--json-summary",
        type=Path,
        default=None,
        help="Optional path to write JSON regression summary",
    )
    args = parser.parse_args(argv)

    cases = _load_cases(args.cases)
    args.output_dir.mkdir(parents=True, exist_ok=True)

    results: List[Dict[str, Any]] = []
    for case in cases:
        print(f"Running {case['case_id']} ({case['system']})...", flush=True)
        res = _run_case(
            case,
            args.router,
            args.output_dir,
            threads=args.threads,
            grid_solver=args.grid_solver,
            extra_gr_args=args.extra_gr_args,
            timeout_sec=args.timeout,
        )
        results.append(res)

    print()
    print(_format_markdown_table(results))

    summary = {
        "router": args.router,
        "threads": args.threads,
        "grid_solver": args.grid_solver or "default",
        "all_passed": all(r["passed"] for r in results),
        "results": results,
    }
    summary_path = args.json_summary or (args.output_dir / "regression_summary.json")
    summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8", newline="\n")

    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
