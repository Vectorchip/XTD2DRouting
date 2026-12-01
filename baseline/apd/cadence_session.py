"""Isolated Cadence SPB 25.1 APD/Allegro sessions (Windows only).

Reads `CADENCE_SPB_ROOT` (and optional `CADENCE_PRODUCT`) from repo-root `.env`
or the shell environment.
"""
from __future__ import annotations

import ctypes
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from typing import Any

import psutil

SCRIPT_DIR = Path(__file__).resolve().parent
BASELINE_DIR = SCRIPT_DIR.parent
if str(BASELINE_DIR) not in sys.path:
    sys.path.insert(0, str(BASELINE_DIR))

from common_env import get_env_str, require_env_path  # noqa: E402

DEFAULT_PRODUCT = "AllegroX_SiP_Pro"


def get_cadence_root() -> Path:
    """Resolve `CADENCE_SPB_ROOT` from `.env` / environment."""
    return require_env_path("CADENCE_SPB_ROOT", description="Cadence SPB 25.1 installation root")


def get_default_product() -> str:
    return get_env_str("CADENCE_PRODUCT", DEFAULT_PRODUCT) or DEFAULT_PRODUCT


def environment(install_root: Path | None = None) -> dict[str, str]:
    root = install_root if install_root is not None else get_cadence_root()
    env = os.environ.copy()
    env["CDSROOT"] = str(root)
    env["PATH"] = os.pathsep.join(
        [
            str(root / "tools" / "bin"),
            str(root / "bin"),
            env.get("PATH", ""),
        ]
    )
    return env


def request_stop(pid: int, work: Path) -> None:
    """Invoke the active native cancellation control, then post Escape locally (Windows)."""
    if os.name != "nt":
        return
    from ctypes import wintypes

    script = Path(__file__).with_name("cancel_apd.ps1")
    try:
        result = subprocess.run(
            [
                "powershell.exe",
                "-NoProfile",
                "-ExecutionPolicy",
                "Bypass",
                "-File",
                str(script),
                "-ApdProcessId",
                str(pid),
            ],
            capture_output=True,
            text=True,
            timeout=4,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        (work / "cancel_console.log").write_text(result.stdout + result.stderr, encoding="utf-8")
    except subprocess.TimeoutExpired:
        (work / "cancel_console.log").write_text(
            "Native cancellation UI did not answer within 4 seconds\n", encoding="utf-8"
        )

    user32 = ctypes.windll.user32

    @ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
    def visit(window, unused):
        owner = wintypes.DWORD()
        user32.GetWindowThreadProcessId(window, ctypes.byref(owner))
        if owner.value == pid:
            user32.PostMessageW(window, 0x0100, 0x1B, 0)
            user32.PostMessageW(window, 0x0101, 0x1B, 0)
        return True

    user32.EnumWindows(visit, 0)


def session(
    work: Path | str,
    skill: str = "",
    *,
    design: Path | str | None = None,
    symbol: Path | str | None = None,
    commands: list[str] | None = None,
    timeout: float = 180,
    gui: bool = False,
    route_budget: float | None = None,
    product: str | None = None,
    exe_mode: str = "allegro_apd",
    cpu_limit: int | None = None,
    install_root: Path | None = None,
) -> dict[str, Any]:
    """Run an isolated Cadence SPB 25.1 session executing SKILL and/or Allegro commands."""
    if os.name != "nt":
        raise RuntimeError("Cadence APD 25.1 automation is supported on Windows hosts only.")

    root = install_root if install_root is not None else get_cadence_root()
    active_product = product or get_default_product()
    work = Path(work).resolve()
    work.mkdir(parents=True, exist_ok=True)

    script = ["set noconfirm"]
    if skill:
        (work / "action.il").write_text(skill, encoding="utf-8")
        script.append('skill load("action.il")')
    script.extend(commands or [])
    script.extend(
        [
            'skill p=outfile("session_finished.txt") fprintf(p "DONE\\n") close(p)',
            "exit",
        ]
    )
    (work / "action.scr").write_text("\n".join(script) + "\n", encoding="utf-8")

    if exe_mode == "allegro_apd":
        command = [str(root / "tools" / "bin" / "allegro.exe"), "-apd"]
    elif exe_mode == "apd":
        command = [str(root / "tools" / "bin" / "apd.exe")]
    else:
        raise ValueError(f"Unsupported exe_mode: {exe_mode}")

    command.extend(
        [
            "-product",
            active_product,
            "-p",
            str(work),
            "-j",
            str(work / "apd.jrl"),
            "-s",
            str(work / "action.scr"),
        ]
    )
    if symbol:
        command.extend(["-symbol", "package", str(symbol)])
    elif design:
        source_design = Path(design).resolve()
        session_design = work / ("input" + source_design.suffix)
        shutil.copy2(source_design, session_design)
        command.append(str(session_design))
    if not gui:
        command.append("-nographic")

    started = time.monotonic()
    env = environment(root)
    evidence: dict[str, Any] = {
        "command": command,
        "started_utc": datetime.now(timezone.utc).isoformat(),
        "timeout_seconds": timeout,
        "environment": {key: env.get(key) for key in ["CDSROOT", "CDS_LIC_FILE", "CDS_LIC_ONLY"]},
        "max_threads_observed": 0,
        "max_rss_bytes": 0,
        "routing_budget_seconds": route_budget,
    }
    with (work / "console.log").open("w", encoding="utf-8") as log:
        process = subprocess.Popen(command, cwd=work, env=env, stdout=log, stderr=subprocess.STDOUT)
        handle = psutil.Process(process.pid)
        if cpu_limit is not None and cpu_limit > 0:
            try:
                affinity = handle.cpu_affinity()[:cpu_limit]
                handle.cpu_affinity(affinity)
                evidence["cpu_affinity"] = affinity
            except Exception:
                pass
        evidence["pid"] = process.pid
        (work / "active_process.json").write_text(json.dumps(evidence, indent=2), encoding="utf-8")
        routing_started = None
        cancellation_requested = None
        while process.poll() is None and time.monotonic() - started < timeout:
            try:
                evidence["max_threads_observed"] = max(evidence["max_threads_observed"], handle.num_threads())
                evidence["max_rss_bytes"] = max(evidence["max_rss_bytes"], handle.memory_info().rss)
            except psutil.NoSuchProcess:
                break
            if route_budget and (work / "route.started").exists() and routing_started is None:
                routing_started = time.monotonic() - max(
                    0.0, time.time() - (work / "route.started").stat().st_mtime
                )
            if (
                routing_started is not None
                and not (work / "route.finished").exists()
                and time.monotonic() - routing_started >= max(0.25, route_budget - 5)
                and cancellation_requested is None
            ):
                cancellation_requested = time.monotonic()
                evidence["budget_stop_requested"] = True
                request_stop(process.pid, work)
            if (
                routing_started is not None
                and not (work / "route.finished").exists()
                and time.monotonic() - routing_started >= max(0.1, route_budget - 0.5)
            ):
                evidence["routing_budget_exceeded"] = True
                break
            time.sleep(0.25)

        evidence["timed_out"] = process.poll() is None
        if evidence["timed_out"]:
            try:
                for child in handle.children(recursive=True):
                    child.terminate()
            except psutil.NoSuchProcess:
                pass
            process.terminate()
        try:
            evidence["returncode"] = process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            evidence["returncode"] = process.wait()

    evidence["elapsed_seconds"] = time.monotonic() - started
    if (work / "route.started").exists():
        finish = (
            (work / "route.finished").stat().st_mtime
            if (work / "route.finished").exists()
            else time.time()
        )
        evidence["routing_seconds"] = max(0.0, finish - (work / "route.started").stat().st_mtime)
        evidence["routing_finished"] = (work / "route.finished").exists()
    evidence["script_finished"] = (work / "session_finished.txt").exists()
    (work / "session.json").write_text(json.dumps(evidence, indent=2), encoding="utf-8")
    return evidence
