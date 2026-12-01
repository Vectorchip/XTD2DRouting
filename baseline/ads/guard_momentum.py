"""Run one ADS Momentum child process tree with a no-progress watchdog."""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import subprocess
import time

import psutil


def sample(process: psutil.Process, log_paths: list[Path]) -> tuple[dict[int, float], dict[Path, tuple[int, int]]]:
    usage: dict[int, float] = {}
    try:
        children = process.children(recursive=True)
    except psutil.NoSuchProcess:
        children = []
    for child in [process, *children]:
        try:
            cpu = child.cpu_times()
            usage[child.pid] = cpu.user + cpu.system
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
    files: dict[Path, tuple[int, int]] = {}
    for path in log_paths:
        try:
            stat = path.stat()
            files[path] = (stat.st_size, stat.st_mtime_ns)
        except FileNotFoundError:
            pass
    return usage, files


def guarded_run(
    command: list[str] | str,
    log: Path,
    idle_seconds: float,
    max_seconds: float | None = None,
    interval: float = 5.0,
) -> int:
    watched = [log, Path.cwd() / "proj.log", Path.cwd() / "proj.mrp"]
    with log.open("wb") as output, subprocess.Popen(
        command, stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT
    ) as child:
        process = psutil.Process(child.pid)
        started = last_progress = time.monotonic()
        cpu, files = sample(process, watched)
        while True:
            try:
                return child.wait(timeout=interval)
            except subprocess.TimeoutExpired:
                pass
            now = time.monotonic()
            current_cpu, current_files = sample(process, watched)
            advanced = sum(max(0.0, value - cpu.get(pid, 0.0)) for pid, value in current_cpu.items())
            if advanced >= 1.0 or files != current_files:
                last_progress, cpu, files = now, current_cpu, current_files
            elapsed = now - started
            if now - last_progress >= idle_seconds or (max_seconds is not None and elapsed >= max_seconds):
                reason = "no log or CPU progress" if now - last_progress >= idle_seconds else "diagnostic time limit"
                message = f"Momentum guard: {reason}; stopping its own process tree after {elapsed:.0f}s.\n"
                output.write(message.encode("utf-8"))
                output.flush()
                if os.name == "nt":
                    subprocess.run(
                        ["taskkill.exe", "/PID", str(child.pid), "/T", "/F"],
                        check=False,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                    )
                else:
                    child.terminate()
                child.wait(timeout=30)
                print(message, end="", flush=True)
                return 124


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--idle-seconds", type=float, default=900.0)
    parser.add_argument("--max-seconds", type=float, default=None)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command
    if command and command[0] == "--":
        command = command[1:]
    if not command or args.idle_seconds <= 0:
        parser.error("a command and a positive idle period are required")
    exec_cmd: list[str] | str = command
    if os.name == "nt" and Path(command[0]).suffix.lower() in {".bat", ".cmd"}:
        line = subprocess.list2cmdline(command)
        exec_cmd = f'"{os.environ["ComSpec"]}" /d /s /c "{line}"'
    raise SystemExit(guarded_run(exec_cmd, args.log, args.idle_seconds, args.max_seconds))


if __name__ == "__main__":
    main()
