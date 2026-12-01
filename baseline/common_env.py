"""Shared stdlib-only environment loader and canonical b01-b06 benchmark registry."""
from __future__ import annotations

import os
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_DOTENV_PATH = REPO_ROOT / ".env"

# Canonical 2.5D chiplet D2D benchmark suite (b01-b06).
CASE_SPECS: dict[str, dict[str, Any]] = {
    "b01": {
        "case_id": "b01",
        "system": "x_32_col_8_pitch_32__x_32_col_8_pitch_32",
        "bus": "x32",
        "total_nets": 88,
        "mainband_channels": 64,
        "ports": 128,
        "via_diameter_um": 11.0,
        "canonical_apd_layers": ["M2", "M4"],
    },
    "b02": {
        "case_id": "b02",
        "system": "x_32_col_10_pitch_25__x_32_col_8_pitch_20",
        "bus": "x32",
        "total_nets": 88,
        "mainband_channels": 64,
        "ports": 128,
        "via_diameter_um": 11.0,
        "canonical_apd_layers": ["M2", "M4"],
    },
    "b03": {
        "case_id": "b03",
        "system": "x_32_col_10_pitch_25__x_32_col_16_pitch_40",
        "bus": "x32",
        "total_nets": 88,
        "mainband_channels": 64,
        "ports": 128,
        "via_diameter_um": 11.0,
        "canonical_apd_layers": ["M2", "M4"],
    },
    "b04": {
        "case_id": "b04",
        "system": "x_64_col_8_pitch_32__x_64_col_8_pitch_32",
        "bus": "x64",
        "total_nets": 156,
        "mainband_channels": 128,
        "ports": 256,
        "via_diameter_um": 7.0,
        "canonical_apd_layers": ["M2", "M4", "M6"],
    },
    "b05": {
        "case_id": "b05",
        "system": "x_64_col_10_pitch_25__x_64_col_10_pitch_25",
        "bus": "x64",
        "total_nets": 156,
        "mainband_channels": 128,
        "ports": 256,
        "via_diameter_um": 7.0,
        "canonical_apd_layers": ["M2", "M4", "M6"],
    },
    "b06": {
        "case_id": "b06",
        "system": "x_64_col_16_pitch_15__x_64_col_16_pitch_15",
        "bus": "x64",
        "total_nets": 156,
        "mainband_channels": 128,
        "ports": 256,
        "via_diameter_um": 7.0,
        "canonical_apd_layers": ["M2", "M4", "M6"],
    },
}

SYSTEM_TO_CASE_ID: dict[str, str] = {spec["system"]: cid for cid, spec in CASE_SPECS.items()}

_DOTENV_LOADED = False


def resolve_case_id(case_or_system: str) -> str:
    """Resolve either a short case ID ('b01') or full system name to a canonical case ID."""
    key = case_or_system.strip()
    if key in CASE_SPECS:
        return key
    if key in SYSTEM_TO_CASE_ID:
        return SYSTEM_TO_CASE_ID[key]
    raise KeyError(
        f"Unknown benchmark {case_or_system!r}. Expected one of {sorted(CASE_SPECS)} "
        f"or their corresponding system names."
    )


def resolve_system_name(case_or_system: str) -> str:
    """Resolve either a short case ID ('b01') or full system name to its system name."""
    return CASE_SPECS[resolve_case_id(case_or_system)]["system"]


def _unquote(value: str) -> str:
    if len(value) >= 2 and value[0] == value[-1] and value[0] in {"'", '"'}:
        inner = value[1:-1]
        if value[0] == '"':
            inner = inner.replace('\\"', '"').replace("\\n", "\n")
        return inner
    return value


def load_dotenv(env_path: Path | None = None, *, override: bool = False) -> dict[str, str]:
    """Load key=value pairs from the repo-root `.env` file without third-party dependencies."""
    global _DOTENV_LOADED
    path = Path(env_path) if env_path is not None else DEFAULT_DOTENV_PATH
    loaded: dict[str, str] = {}
    if path.is_file():
        for raw_line in path.read_text(encoding="utf-8").splitlines():
            line = raw_line.strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("export "):
                line = line[len("export ") :].strip()
            if "=" not in line:
                continue
            key, raw_value = line.split("=", 1)
            key = key.strip()
            if not key:
                continue
            value = raw_value.strip()
            if value and value[0] not in {"'", '"'}:
                # Strip inline comments preceded by whitespace.
                hash_idx = value.find(" #")
                if hash_idx != -1:
                    value = value[:hash_idx].rstrip()
            value = _unquote(value)
            loaded[key] = value
            if override or key not in os.environ:
                os.environ[key] = value
    if env_path is None:
        _DOTENV_LOADED = True
    return loaded


def ensure_dotenv_loaded() -> None:
    if not _DOTENV_LOADED:
        load_dotenv()


def get_env_str(key: str, default: str | None = None) -> str | None:
    """Read a string environment variable after loading repo-root `.env`."""
    ensure_dotenv_loaded()
    value = os.environ.get(key)
    if value is None or not value.strip():
        return default
    return value.strip()


def get_env_path(
    key: str,
    default: str | Path | None = None,
    *,
    base_dir: Path | None = None,
) -> Path | None:
    """Read a filesystem path from `.env` / environment, resolving relative paths against repo root."""
    raw = get_env_str(key)
    if raw is None:
        if default is None:
            return None
        candidate = Path(default)
    else:
        candidate = Path(os.path.expandvars(raw)).expanduser()
    if not candidate.is_absolute():
        anchor = base_dir if base_dir is not None else REPO_ROOT
        candidate = (anchor / candidate).resolve()
    return candidate


def require_env_path(
    key: str,
    *,
    description: str = "",
    must_exist: bool = True,
    base_dir: Path | None = None,
) -> Path:
    """Return a configured path from `.env` / environment or raise an actionable RuntimeError."""
    path = get_env_path(key, base_dir=base_dir)
    label = f" ({description})" if description else ""
    if path is None:
        raise RuntimeError(
            f"Missing required environment variable {key}{label}. "
            f"Set {key} in {DEFAULT_DOTENV_PATH} or your shell environment."
        )
    if must_exist and not path.exists():
        raise RuntimeError(
            f"Configured {key}{label} does not exist: {path}. "
            f"Check {key} in {DEFAULT_DOTENV_PATH} or your shell environment."
        )
    return path
