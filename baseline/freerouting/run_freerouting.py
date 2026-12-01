"""Run the FreeRouting 2.0.1 baseline on b01-b06 Specctra DSN inputs.

Reads `FREEROUTING_JAR`, `JAVA_BIN`, and `JAVAC_BIN` from repo-root `.env` or
the shell environment. Unrouted `.dsn` inputs default to
`benchmark/generated/freerouting/b01..b06.dsn`.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import json
from math import dist
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
BASELINE_DIR = SCRIPT_DIR.parent
if str(BASELINE_DIR) not in sys.path:
    sys.path.insert(0, str(BASELINE_DIR))

from common_env import (  # noqa: E402
    CASE_SPECS,
    REPO_ROOT,
    get_env_str,
    require_env_path,
    resolve_case_id,
)

DEFAULT_DSN_DIR = REPO_ROOT / "benchmark" / "generated" / "freerouting"
DEFAULT_OUTPUT_DIR = SCRIPT_DIR / "runs"
DEFAULT_SETTINGS_FILE = SCRIPT_DIR / "freerouting_router_settings.json"
TOKEN_RE = re.compile(r'"[^"\r\n]*"|[()]|[^\s()"]+')
PASS_TIME_RE = re.compile(r"Auto-router pass #\d+.*?in\s+([0-9.]+)\s*seconds", re.IGNORECASE)


def _subprocess_flags() -> int:
    if os.name == "nt":
        return getattr(subprocess, "CREATE_NO_WINDOW", 0)
    return 0


def _resolve_tool(env_key: str, default_name: str) -> str:
    configured = get_env_str(env_key)
    if configured:
        expanded = os.path.expandvars(configured)
        if Path(expanded).exists():
            return str(Path(expanded))
        found = shutil.which(expanded)
        if found:
            return found
        raise RuntimeError(
            f"Configured {env_key} could not be found: {configured}. "
            "Set a valid executable path in .env or your PATH."
        )
    found = shutil.which(default_name)
    if found:
        return found
    raise RuntimeError(
        f"Executable {default_name!r} was not found on PATH and {env_key} is not set in .env."
    )


def _read_sexpr(path: Path) -> list[Any]:
    source = path.read_text(encoding="utf-8-sig", errors="replace")
    source = re.sub(r"(?m)^\s*#[^\n]*", "", source)
    source = re.sub(r"(?mi)^\s*\(string_quote [^\n]*\)", "", source)
    stack: list[list[Any]] = [[]]
    for token in TOKEN_RE.findall(source):
        if token == "(":
            stack.append([])
        elif token == ")":
            finished = stack.pop()
            stack[-1].append(finished)
        else:
            stack[-1].append(token.strip('"'))
    if len(stack) != 1 or len(stack[0]) != 1:
        raise ValueError(f"Invalid S-expression in {path}")
    return stack[0][0]


def _sections(node: list[Any], key: str) -> list[list[Any]]:
    return [child for child in node if isinstance(child, list) and child and str(child[0]).lower() == key]


def _section(node: list[Any], key: str) -> list[Any]:
    matches = _sections(node, key)
    if len(matches) != 1:
        raise ValueError(f"Expected one {key!r} section, found {len(matches)}")
    return matches[0]


def measure_ses(path: Path) -> dict[str, Any]:
    """Compute wirelength (um), used layer count, routed nets, and via count from a `.ses` file."""
    routes = _section(_read_sexpr(path), "routes")
    _, unit, resolution = _section(routes, "resolution")
    unit_scale = {"um": 1.0, "mm": 1000.0}.get(str(unit).lower())
    if unit_scale is None:
        raise ValueError(f"Unsupported Specctra resolution unit {unit!r} in {path}")
    # The Specctra board model is scaled by 100x to keep micron geometry in integer resolution.
    scaled_to_microns = unit_scale / int(resolution) / 100.0

    track_length: dict[str, float] = defaultdict(float)
    routed_nets = 0
    total_vias = 0
    for net in _sections(_section(routes, "network_out"), "net"):
        net_has_copper = False
        for wire in _sections(net, "wire"):
            _, layer, _width, *coordinates = _section(wire, "path")
            coords = [int(x) for x in coordinates]
            points = list(zip(coords[::2], coords[1::2]))
            if len(points) >= 2:
                track_length[str(layer)] += sum(dist(a, b) for a, b in zip(points, points[1:]))
                net_has_copper = True
        vias = _sections(net, "via")
        if vias:
            total_vias += len(vias)
            net_has_copper = True
        if net_has_copper:
            routed_nets += 1

    layer_lengths = {
        layer: round(length * scaled_to_microns, 3)
        for layer, length in sorted(track_length.items())
        if length > 0
    }
    return {
        "wirelength_um": round(sum(layer_lengths.values()), 3),
        "layer_lengths_um": layer_lengths,
        "used_layers": list(layer_lengths.keys()),
        "layer_count": len(layer_lengths),
        "routed_nets": routed_nets,
        "via_count": total_vias,
    }


def _write_settings(settings_dir: Path, *, max_threads: int | None) -> Path:
    settings_dir.mkdir(parents=True, exist_ok=True)
    settings = json.loads(DEFAULT_SETTINGS_FILE.read_text(encoding="utf-8"))
    router_cfg = settings.setdefault("router", {})
    if max_threads is not None:
        router_cfg["max_threads"] = max_threads
    else:
        cpu_count = os.cpu_count() or 1
        router_cfg["max_threads"] = max(1, cpu_count - 1)
    target = settings_dir / "freerouting.json"
    target.write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")
    return target


def _resolve_dsn(case_id: str, dsn_dir: Path) -> Path:
    direct = dsn_dir / f"{case_id}.dsn"
    if direct.is_file():
        return direct
    system_name = CASE_SPECS[case_id]["system"]
    by_system = dsn_dir / f"{system_name}.dsn"
    if by_system.is_file():
        return by_system
    raise FileNotFoundError(
        f"Unrouted DSN not found for {case_id} in {dsn_dir} "
        f"(checked {direct.name} and {by_system.name}). "
        "Generate benchmark DSN inputs first or pass --dsn-dir."
    )


def run_case(
    case_id: str,
    *,
    dsn_dir: Path,
    output_dir: Path,
    jar_path: Path,
    java_bin: str,
    javac_bin: str | None,
    wait_for_ses: bool,
    timeout_s: float,
    max_threads: int | None,
    overwrite: bool,
) -> dict[str, Any]:
    spec = CASE_SPECS[case_id]
    dsn_src = _resolve_dsn(case_id, dsn_dir)
    case_dir = output_dir / case_id
    if case_dir.exists():
        if not overwrite:
            raise FileExistsError(f"Output directory already exists: {case_dir} (pass --overwrite to replace)")
        shutil.rmtree(case_dir)
    case_dir.mkdir(parents=True, exist_ok=True)

    input_dsn = case_dir / f"{case_id}.dsn"
    output_ses = case_dir / f"{case_id}.ses"
    settings_dir = case_dir / "settings"
    shutil.copyfile(dsn_src, input_dsn)
    _write_settings(settings_dir, max_threads=max_threads)

    env = dict(os.environ)
    env["APPDATA"] = str(case_dir)
    env["LOCALAPPDATA"] = str(case_dir)

    if wait_for_ses:
        assert javac_bin is not None
        subprocess.run(
            [
                javac_bin,
                "-proc:none",
                "--release",
                "21",
                "-cp",
                str(jar_path),
                "-d",
                str(case_dir),
                str(SCRIPT_DIR / "WaitForSession.java"),
            ],
            check=True,
            creationflags=_subprocess_flags(),
        )
        command = [
            java_bin,
            "-Djava.awt.headless=true",
            "-cp",
            os.pathsep.join([str(jar_path), str(case_dir)]),
            "WaitForSession",
            input_dsn.name,
            output_ses.name,
            settings_dir.name,
        ]
    else:
        command = [
            java_bin,
            "-Djava.awt.headless=true",
            f"-Duser.home={case_dir}",
            "-jar",
            str(jar_path),
            "-de",
            input_dsn.name,
            "-do",
            output_ses.name,
            "--gui.enabled=false",
            f"--user_data_path={settings_dir}",
        ]

    print(f"[FreeRouting] {case_id} ({spec['system']}) started", flush=True)
    started = time.perf_counter()
    exit_code: int | None = None
    timed_out = False
    launch_error: str | None = None
    run_log = case_dir / "run.log"
    with run_log.open("wb") as log_fh:
        try:
            proc = subprocess.run(
                command,
                cwd=case_dir,
                env=env,
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                creationflags=_subprocess_flags(),
                timeout=timeout_s,
                check=False,
            )
            exit_code = proc.returncode
        except subprocess.TimeoutExpired:
            timed_out = True
        except OSError as exc:
            launch_error = str(exc)

    elapsed_s = round(time.perf_counter() - started, 3)
    ses_exists = output_ses.is_file()
    ses_bytes = output_ses.stat().st_size if ses_exists else 0

    log_text = run_log.read_text(encoding="utf-8", errors="replace") if run_log.is_file() else ""
    pass_times = [float(m.group(1)) for m in PASS_TIME_RE.finditer(log_text)]

    metrics: dict[str, Any] = {
        "case_id": case_id,
        "system": spec["system"],
        "total_nets": spec["total_nets"],
        "exit_code": exit_code,
        "timed_out": timed_out,
        "elapsed_s": elapsed_s,
        "pass_time_sum_s": round(sum(pass_times), 3) if pass_times else None,
        "ses_exists": ses_exists,
        "ses_bytes": ses_bytes,
        "ses_file": output_ses.name if ses_exists else None,
        "wait_for_ses": wait_for_ses,
    }
    if launch_error:
        metrics["launch_error"] = launch_error

    if ses_exists and ses_bytes > 0:
        metrics.update(measure_ses(output_ses))
        metrics["completed"] = (
            exit_code == 0 and not timed_out and metrics["routed_nets"] == spec["total_nets"]
        )
    else:
        metrics["completed"] = False

    (case_dir / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")
    print(
        f"[FreeRouting] {case_id}: exit={exit_code}, routed={metrics.get('routed_nets', 0)}/{spec['total_nets']}, "
        f"layers={metrics.get('layer_count', 0)}, wl={metrics.get('wirelength_um', 0.0):.2f} um, "
        f"elapsed={elapsed_s:.2f} s",
        flush=True,
    )
    return metrics


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "cases",
        nargs="*",
        help="Case IDs (b01..b06) or system names. Omit or pass --all to run b01-b06.",
    )
    parser.add_argument("--all", action="store_true", help="Run all six canonical cases b01-b06.")
    parser.add_argument(
        "--dsn-dir",
        type=Path,
        default=DEFAULT_DSN_DIR,
        help=f"Directory containing unrouted b01..b06.dsn files (default: {DEFAULT_DSN_DIR}).",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
        help=f"Output root directory for .ses and metrics.json (default: {DEFAULT_OUTPUT_DIR}).",
    )
    parser.add_argument(
        "--direct-cli",
        action="store_true",
        help="Invoke freerouting-2.0.1.jar directly instead of WaitForSession.java.",
    )
    parser.add_argument("--timeout", type=float, default=1200.0, help="Per-case timeout in seconds.")
    parser.add_argument("--max-threads", type=int, default=None, help="Override FreeRouting router thread count.")
    parser.add_argument("--overwrite", action="store_true", help="Overwrite existing per-case output directories.")
    args = parser.parse_args()

    selected = list(CASE_SPECS.keys()) if (args.all or not args.cases) else [resolve_case_id(c) for c in args.cases]
    jar_path = require_env_path("FREEROUTING_JAR", description="FreeRouting 2.0.1 JAR")
    java_bin = _resolve_tool("JAVA_BIN", "java")
    wait_for_ses = not args.direct_cli
    javac_bin = _resolve_tool("JAVAC_BIN", "javac") if wait_for_ses else None

    output_dir = args.output.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    summary = [
        run_case(
            case_id,
            dsn_dir=args.dsn_dir.resolve(),
            output_dir=output_dir,
            jar_path=jar_path,
            java_bin=java_bin,
            javac_bin=javac_bin,
            wait_for_ses=wait_for_ses,
            timeout_s=args.timeout,
            max_threads=args.max_threads,
            overwrite=args.overwrite,
        )
        for case_id in selected
    ]
    (output_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return 0 if all(item.get("completed") for item in summary) else 1


if __name__ == "__main__":
    raise SystemExit(main())
