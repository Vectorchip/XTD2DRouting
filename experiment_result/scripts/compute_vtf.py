"""Pure-Python (NumPy + stdlib) UCIe 1.1 VTF calculator supporting .s*p and .s*p.gz.

Implements the exact loaded UCIe 1.1 Fig. 5-16 Voltage Transfer Function (VTF)
test circuit:
  - TX termination: series R_TX = 25 Ohm and shunt C_TX = 250 fF
  - RX termination: shunt C_RX = 200 fF (open-circuit R_RX = inf)
  - Crosstalk power sum: 19 strongest aggressors (j != n)
  - UCIe compliance criteria:
      * 4 GHz (8 GT/s) and 8 GHz (16 GT/s): L > -3.0 dB, XT < min(1.5*L - 21.5, -23.0) dB
      * 16 GHz (32 GT/s):                   L > -5.0 dB, XT < min(1.5*L - 19.0, -24.0) dB
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import gzip
import json
import math
from pathlib import Path
import re
from typing import Any, TextIO

import numpy as np


@dataclass(frozen=True)
class VtfConfig:
    rtx_ohm: float = 25.0
    ctx_farad: float = 250e-15
    crx_farad: float = 200e-15
    rrx_ohm: float = float("inf")
    num_aggressors_xtalk: int = 19
    min_h_eps: float = 1e-100


@dataclass(frozen=True)
class UcieThreshold:
    band: str
    loss_threshold_db: float
    crosstalk_intercept_db: float
    crosstalk_absolute_threshold_db: float


_UCIE_DATA_RATE_TOLERANCE_GBPS = 1e-3
_UCIE_LOW_RATE_THRESHOLD = UcieThreshold(
    band="4-16Gbps",
    loss_threshold_db=-3.0,
    crosstalk_intercept_db=21.5,
    crosstalk_absolute_threshold_db=-23.0,
)
_UCIE_HIGH_RATE_THRESHOLD = UcieThreshold(
    band="24/32Gbps",
    loss_threshold_db=-5.0,
    crosstalk_intercept_db=19.0,
    crosstalk_absolute_threshold_db=-24.0,
)

_TOUCHSTONE_RE = re.compile(r"\.s(?P<nports>\d+)p(?:\.gz)?$", flags=re.IGNORECASE)
_DEF_NET_RE = re.compile(r"^-\s+(?P<name>\S+)")
_DEF_PIN_RE = re.compile(r"^\(\s*(?P<inst>\S+)\s+(?P<pin>\S+)\s*\)")


def _open_touchstone_text(path: Path) -> TextIO:
    if path.suffix.lower() == ".gz":
        return gzip.open(path, "rt", encoding="utf-8", errors="ignore")
    return path.open("r", encoding="utf-8", errors="ignore")


def read_touchstone_sparameters(path: Path) -> tuple[np.ndarray, np.ndarray, float]:
    """Parse an N-port Touchstone (.sNp or .sNp.gz) file into (frequencies_hz, S, z0)."""
    match = _TOUCHSTONE_RE.search(path.name)
    if not match:
        raise ValueError(f"Could not infer Touchstone port count from filename: {path.name}")
    num_ports = int(match.group("nports"))
    frequency_unit = "ghz"
    data_format = "ma"
    z0 = 50.0
    data_chunks: list[str] = []

    with _open_touchstone_text(path) as handle:
        for raw_line in handle:
            bang = raw_line.find("!")
            line = raw_line[:bang].strip() if bang != -1 else raw_line.strip()
            if not line or line.startswith("["):
                continue
            if line.startswith("#"):
                tokens = line[1:].lower().split()
                if tokens:
                    frequency_unit = tokens[0]
                if "ma" in tokens:
                    data_format = "ma"
                elif "ri" in tokens:
                    data_format = "ri"
                elif "db" in tokens:
                    data_format = "db"
                if "r" in tokens:
                    r_idx = tokens.index("r")
                    if r_idx + 1 < len(tokens):
                        z0 = float(tokens[r_idx + 1])
                continue
            data_chunks.append(line)

    frequency_scale = {
        "hz": 1.0,
        "khz": 1.0e3,
        "mhz": 1.0e6,
        "ghz": 1.0e9,
    }.get(frequency_unit)
    if frequency_scale is None:
        raise ValueError(f"Unsupported Touchstone frequency unit {frequency_unit!r} in {path}")

    values = np.fromstring(" ".join(data_chunks), dtype=np.float64, sep=" ")
    record_width = 1 + 2 * num_ports * num_ports
    if values.size == 0 or values.size % record_width != 0:
        raise ValueError(
            f"Touchstone scalar count {values.size} is not divisible by record width {record_width} for {path}"
        )

    num_freqs = values.size // record_width
    records = values.reshape((num_freqs, record_width))
    frequencies_hz = records[:, 0] * frequency_scale
    pair_data = records[:, 1:].reshape((num_freqs, num_ports, num_ports, 2))
    first = pair_data[..., 0]
    second = pair_data[..., 1]

    if data_format == "ri":
        s_data = first + 1j * second
    elif data_format == "ma":
        rad = np.deg2rad(second)
        s_data = first * (np.cos(rad) + 1j * np.sin(rad))
    elif data_format == "db":
        mag = np.power(10.0, first / 20.0)
        rad = np.deg2rad(second)
        s_data = mag * (np.cos(rad) + 1j * np.sin(rad))
    else:
        raise ValueError(f"Unsupported Touchstone data format: {data_format}")

    return frequencies_hz, s_data, z0


def _s_to_y(s_matrix: np.ndarray, *, z0: float) -> np.ndarray:
    identity = np.eye(s_matrix.shape[0], dtype=complex)
    numerator = identity - s_matrix
    denominator = identity + s_matrix
    return np.linalg.solve(denominator.T, numerator.T).T / z0


def _solve_transfer_for_frequency(
    y_mod: np.ndarray,
    y_tx_series: float,
    num_lines: int,
    num_ports: int,
) -> np.ndarray:
    if np.isfinite(y_tx_series):
        rhs = np.zeros((num_ports, num_lines), dtype=complex)
        tx_ports = np.arange(0, num_ports, 2)
        rhs[tx_ports, np.arange(num_lines)] = y_tx_series
        try:
            voltages = np.linalg.solve(y_mod, rhs)
            return voltages[1::2, :]
        except np.linalg.LinAlgError:
            pass

    h_slice = np.zeros((num_lines, num_lines), dtype=complex)
    for source_idx in range(num_lines):
        tx_port = 2 * source_idx
        current = np.zeros(num_ports, dtype=complex)
        current[tx_port] = y_tx_series
        if np.linalg.cond(y_mod) > 1.0 / np.finfo(float).eps:
            h_slice[:, source_idx] = np.nan
            continue
        try:
            voltages = np.linalg.solve(y_mod, current)
        except np.linalg.LinAlgError:
            h_slice[:, source_idx] = np.nan
            continue
        h_slice[:, source_idx] = voltages[1::2]
    return h_slice


def analyze_touchstone(path: Path, config: VtfConfig | None = None) -> dict[str, Any]:
    """Compute UCIe VTF loss and crosstalk (dB) for all channels and frequencies."""
    cfg = config or VtfConfig()
    frequencies, s_data, z0 = read_touchstone_sparameters(path)
    num_ports = s_data.shape[1]
    if num_ports % 2 != 0:
        raise ValueError(f"Expected an even port count, got {num_ports} for {path}")

    num_lines = num_ports // 2
    omega = 2.0 * np.pi * frequencies
    y_ctx = 1j * omega * cfg.ctx_farad
    y_crx = 1j * omega * cfg.crx_farad
    y_rrx = np.zeros_like(frequencies) if np.isinf(cfg.rrx_ohm) else np.full_like(frequencies, 1.0 / cfg.rrx_ohm)
    y_rx = y_rrx + y_crx
    y_tx_series = np.inf if cfg.rtx_ohm == 0 else 1.0 / cfg.rtx_ohm

    h = np.zeros((num_lines, num_lines, len(frequencies)), dtype=complex)
    tx_indices = np.arange(0, num_ports, 2)
    rx_indices = tx_indices + 1
    for f_idx in range(len(frequencies)):
        y_mod = _s_to_y(s_data[f_idx], z0=z0)
        tx_add = y_ctx[f_idx] + (y_tx_series if np.isfinite(y_tx_series) else 0.0)
        y_mod[tx_indices, tx_indices] += tx_add
        y_mod[rx_indices, rx_indices] += y_rx[f_idx]
        h[:, :, f_idx] = _solve_transfer_for_frequency(y_mod, y_tx_series, num_lines, num_ports)

    diag = np.diagonal(h, axis1=0, axis2=1).T  # shape: (num_lines, num_freqs)
    loss_db = 20.0 * np.log10(np.abs(diag) + cfg.min_h_eps)

    xtalk_db = np.zeros((num_lines, len(frequencies)), dtype=np.float64)
    for victim in range(num_lines):
        aggressors = [idx for idx in range(num_lines) if idx != victim]
        if not aggressors:
            xtalk_db[victim, :] = -np.inf
            continue
        hm_power = np.abs(h[victim, aggressors, :]) ** 2
        count = min(cfg.num_aggressors_xtalk, hm_power.shape[0])
        for f_idx in range(len(frequencies)):
            sorted_power = np.sort(hm_power[:, f_idx])[::-1]
            xtalk_db[victim, f_idx] = 10.0 * np.log10(np.sum(sorted_power[:count]) + cfg.min_h_eps)

    return {
        "frequencies_hz": frequencies,
        "frequencies_ghz": frequencies / 1e9,
        "loss_db": loss_db,
        "xtalk_db": xtalk_db,
        "h_db": 20.0 * np.log10(np.abs(h) + cfg.min_h_eps),
        "num_lines": num_lines,
        "z0_ohm": z0,
    }


def ucie_threshold_for_frequency(frequency_ghz: float) -> UcieThreshold | None:
    data_rate_gbps = float(frequency_ghz) * 2.0
    tol = _UCIE_DATA_RATE_TOLERANCE_GBPS
    if 4.0 - tol <= data_rate_gbps <= 16.0 + tol:
        return _UCIE_LOW_RATE_THRESHOLD
    if any(abs(data_rate_gbps - target) <= tol for target in (24.0, 32.0)):
        return _UCIE_HIGH_RATE_THRESHOLD
    return None


def evaluate_ucie_vtf_compliance(frequency_ghz: float, loss_db: float, crosstalk_db: float) -> dict[str, Any]:
    """Evaluate UCIe 1.1 VTF pass/fail criteria and margins for one channel sample."""
    data_rate_gbps = float(frequency_ghz) * 2.0
    threshold = ucie_threshold_for_frequency(frequency_ghz)
    if threshold is None:
        return {
            "data_rate_gbps": data_rate_gbps,
            "ucie_band": "unsupported",
            "loss_threshold_db": float("nan"),
            "crosstalk_linear_threshold_db": float("nan"),
            "crosstalk_absolute_threshold_db": float("nan"),
            "loss_margin_db": float("nan"),
            "crosstalk_margin_db": float("nan"),
            "loss_pass": None,
            "crosstalk_pass": None,
            "overall_pass": None,
        }

    loss_val = float(loss_db)
    xt_val = float(crosstalk_db)
    if not (math.isfinite(loss_val) and math.isfinite(xt_val)):
        return {
            "data_rate_gbps": data_rate_gbps,
            "ucie_band": threshold.band,
            "loss_threshold_db": threshold.loss_threshold_db,
            "crosstalk_linear_threshold_db": float("nan"),
            "crosstalk_absolute_threshold_db": threshold.crosstalk_absolute_threshold_db,
            "loss_margin_db": float("nan"),
            "crosstalk_margin_db": float("nan"),
            "loss_pass": None,
            "crosstalk_pass": None,
            "overall_pass": None,
        }

    xt_lin_thresh = 1.5 * loss_val - threshold.crosstalk_intercept_db
    xt_eff_thresh = min(xt_lin_thresh, threshold.crosstalk_absolute_threshold_db)
    loss_pass = loss_val > threshold.loss_threshold_db
    xt_pass = (xt_val < xt_lin_thresh) and (xt_val < threshold.crosstalk_absolute_threshold_db)
    return {
        "data_rate_gbps": data_rate_gbps,
        "ucie_band": threshold.band,
        "loss_threshold_db": threshold.loss_threshold_db,
        "crosstalk_linear_threshold_db": xt_lin_thresh,
        "crosstalk_absolute_threshold_db": threshold.crosstalk_absolute_threshold_db,
        "loss_margin_db": loss_val - threshold.loss_threshold_db,
        "crosstalk_margin_db": xt_eff_thresh - xt_val,
        "loss_pass": loss_pass,
        "crosstalk_pass": xt_pass,
        "overall_pass": loss_pass and xt_pass,
    }


def read_txt_endpoints(txt_path: Path) -> list[dict[str, str]]:
    lines = [line.strip() for line in txt_path.read_text(encoding="utf-8").splitlines() if line.strip()]
    endpoints: list[dict[str, str]] = []
    for line in lines[1:]:
        parts = line.split()
        if len(parts) < 6:
            continue
        endpoints.append(
            {
                "net_name": parts[0],
                "layer_name": parts[1],
                "x1": parts[2],
                "y1": parts[3],
                "x2": parts[4],
                "y2": parts[5],
            }
        )
    return endpoints


def read_def_net_pins(def_path: Path) -> dict[str, list[str]]:
    pins_by_net: dict[str, list[str]] = {}
    current_net: str | None = None
    in_nets = False
    for raw_line in def_path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if line.startswith("NETS "):
            in_nets = True
            continue
        if line == "END NETS":
            break
        if not in_nets:
            continue
        net_match = _DEF_NET_RE.match(line)
        if net_match:
            current_net = net_match.group("name")
            pins_by_net.setdefault(current_net, [])
            continue
        if current_net is None or not line.startswith("("):
            continue
        pin_match = _DEF_PIN_RE.match(line)
        if pin_match:
            pins_by_net[current_net].append(f"{pin_match.group('inst')}/{pin_match.group('pin')}")
    return pins_by_net


def build_line_metadata(
    *,
    num_lines: int,
    txt_path: Path | None = None,
    def_path: Path | None = None,
) -> list[dict[str, Any]]:
    endpoints = read_txt_endpoints(txt_path) if txt_path and txt_path.is_file() else []
    def_pins = read_def_net_pins(def_path) if def_path and def_path.is_file() else {}
    metadata: list[dict[str, Any]] = []
    for line_idx in range(num_lines):
        ep = endpoints[line_idx] if line_idx < len(endpoints) else {}
        net_name = str(ep.get("net_name") or f"Line{line_idx + 1}")
        pins = def_pins.get(net_name, [])
        metadata.append(
            {
                "line_index": line_idx + 1,
                "net_name": net_name,
                "pin1_name": pins[0] if len(pins) > 0 else "",
                "pin2_name": pins[1] if len(pins) > 1 else "",
                "tx_port": 2 * line_idx + 1,
                "rx_port": 2 * line_idx + 2,
            }
        )
    return metadata


def write_vtf_csv(
    result: dict[str, Any],
    out_csv: Path,
    *,
    line_metadata: list[dict[str, Any]] | None = None,
) -> Path:
    """Write per-line VTF loss, crosstalk, and UCIe compliance CSV."""
    freqs = result["frequencies_ghz"]
    loss_db = result["loss_db"]
    xtalk_db = result["xtalk_db"]
    num_lines = int(result["num_lines"])
    metadata = line_metadata or build_line_metadata(num_lines=num_lines)

    fieldnames = ["line_index", "net_name", "pin1_name", "pin2_name", "tx_port", "rx_port"]
    for freq in freqs:
        fl = f"{float(freq):.4f}"
        fieldnames.extend(
            [
                f"Loss_{fl}_GHz",
                f"Crosstalk_{fl}_GHz",
                f"LossPass_{fl}",
                f"CrosstalkPass_{fl}",
                f"OverallPass_{fl}",
            ]
        )

    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for idx in range(num_lines):
            row: dict[str, Any] = dict(metadata[idx])
            for f_idx, freq in enumerate(freqs):
                fl = f"{float(freq):.4f}"
                l_val = float(loss_db[idx, f_idx])
                x_val = float(xtalk_db[idx, f_idx])
                comp = evaluate_ucie_vtf_compliance(float(freq), l_val, x_val)
                row[f"Loss_{fl}_GHz"] = l_val
                row[f"Crosstalk_{fl}_GHz"] = x_val
                row[f"LossPass_{fl}"] = "PASS" if comp["loss_pass"] else "FAIL"
                row[f"CrosstalkPass_{fl}"] = "PASS" if comp["crosstalk_pass"] else "FAIL"
                row[f"OverallPass_{fl}"] = "PASS" if comp["overall_pass"] else "FAIL"
            writer.writerow(row)
    return out_csv


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("touchstone", type=Path, help="Input Touchstone file (.sNp or .sNp.gz).")
    parser.add_argument("--txt", type=Path, default=None, help="Optional <case>__gr.txt endpoint table.")
    parser.add_argument("--def-file", type=Path, default=None, help="Optional <case>__gr.def file.")
    parser.add_argument("--out-dir", type=Path, default=None, help="Directory to write VTF_Loss_Crosstalk_Data.csv.")
    parser.add_argument("--exclude-nets", nargs="*", default=[], help="Open net names excluded from loss/pass.")
    args = parser.parse_args()

    result = analyze_touchstone(args.touchstone)
    metadata = build_line_metadata(
        num_lines=int(result["num_lines"]),
        txt_path=args.txt,
        def_path=args.def_file,
    )
    if args.out_dir is not None:
        write_vtf_csv(result, args.out_dir / "VTF_Loss_Crosstalk_Data.csv", line_metadata=metadata)

    excluded = set(args.exclude_nets)
    summary = []
    for f_idx, freq in enumerate(result["frequencies_ghz"]):
        loss_vals = []
        xt_vals = []
        passed = 0
        for idx, meta in enumerate(metadata):
            l_val = float(result["loss_db"][idx, f_idx])
            x_val = float(result["xtalk_db"][idx, f_idx])
            xt_vals.append(x_val)
            if meta["net_name"] in excluded:
                continue
            loss_vals.append(l_val)
            comp = evaluate_ucie_vtf_compliance(float(freq), l_val, x_val)
            if comp["overall_pass"]:
                passed += 1
        summary.append(
            {
                "frequency_ghz": round(float(freq), 4),
                "channels": len(metadata),
                "open_channels": len(excluded),
                "overall_pass": passed,
                "worst_loss_db": round(min(loss_vals), 6) if loss_vals else None,
                "median_loss_db": round(float(np.median(loss_vals)), 6) if loss_vals else None,
                "worst_xt_db": round(max(xt_vals), 6),
                "median_xt_db": round(float(np.median(xt_vals)), 6),
            }
        )
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
