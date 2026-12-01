#!/usr/bin/env python3
"""Export normalized JSON case models (b01.json-b06.json) for Cadence APD / baseline flows.

Produces the exact schema consumed by Cadence APD board builders (``load_case_model``),
reading exclusively from ``benchmark/specs/`` and optionally cross-checking against
``benchmark/generated/ours/connection_defs/``.
Dependencies: Python standard library + PyYAML only.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml

try:
    from .generate import (
        BENCHMARK_ROOT,
        DEFAULT_SPECS_DIR,
        UCIE_MODULE_WIDTH_UM,
        build_nets,
        edge_dirs,
        edge_origin,
        load_bump_map,
        load_cases_registry,
        load_chiplet,
        load_system,
        load_tcl_config,
        resolve_selected_systems,
        resolve_tech_config_name,
    )
except ImportError:
    from generate import (  # type: ignore[no-redef]
        BENCHMARK_ROOT,
        DEFAULT_SPECS_DIR,
        UCIE_MODULE_WIDTH_UM,
        build_nets,
        edge_dirs,
        edge_origin,
        load_bump_map,
        load_cases_registry,
        load_chiplet,
        load_system,
        load_tcl_config,
        resolve_selected_systems,
        resolve_tech_config_name,
    )

DEFAULT_APD_OUTPUT_DIR = BENCHMARK_ROOT / "generated" / "apd"
DEFAULT_OURS_DEF_DIR = BENCHMARK_ROOT / "generated" / "ours" / "connection_defs"


def _transform_local_to_board(
    lx: float,
    ly: float,
    *,
    width: float,
    height: float,
    px: float,
    py: float,
    orientation: str,
) -> Tuple[float, float]:
    if orientation == "N":
        rx, ry = lx, ly
    elif orientation == "S":
        rx, ry = width - lx, height - ly
    elif orientation == "W":
        rx, ry = height - ly, lx
    elif orientation == "E":
        rx, ry = ly, width - lx
    else:
        raise ValueError(f"Unsupported chiplet orientation: {orientation}")
    return px + rx, py + ry


def build_apd_case_model(specs_dir: Path, case_id: str, system_name: str) -> Dict[str, Any]:
    system = load_system(specs_dir, system_name)
    tcl_cfg = load_tcl_config(specs_dir, system_name)
    tech_name = resolve_tech_config_name(specs_dir, system_name)
    tech_cfg = yaml.safe_load((specs_dir / "tech_config" / tech_name).read_text(encoding="utf-8"))

    instances: List[Dict[str, Any]] = []
    pins: List[Dict[str, Any]] = []
    chiplets_cache = {}

    for inst in system.chiplets:
        comp_name = f"C{inst.instance}"
        if inst.ref not in chiplets_cache:
            chiplets_cache[inst.ref] = load_chiplet(specs_dir, inst.ref)
        chiplet = chiplets_cache[inst.ref]
        cw = chiplet.width
        ch = chiplet.height

        instances.append(
            {
                "instance": inst.instance,
                "component": comp_name,
                "ref": inst.ref,
                "x_um": inst.x,
                "y_um": inst.y,
                "orientation": inst.orientation,
                "width_um": cw,
                "height_um": ch,
            }
        )

        pg_counts: Dict[str, int] = {}
        for mod in chiplet.modules:
            bm = load_bump_map(specs_dir, mod.bump_map)
            if mod.ucie and bm.cols > 1:
                eff_pitch_x = UCIE_MODULE_WIDTH_UM / (bm.cols - 1)
            else:
                eff_pitch_x = mod.pitch_x
            ox, oy = edge_origin(mod.edge, cw, ch)
            (dx, dy), (nx, ny) = edge_dirs(mod.edge)
            bx = ox + dx * mod.offset_longitudinal + nx * mod.offset_normal
            by = oy + dy * mod.offset_longitudinal + ny * mod.offset_normal

            for bump in bm.bumps:
                x_local = float(bump.col) * eff_pitch_x
                y_local = float(bump.row) * mod.pitch_y
                lx = bx + dx * x_local + nx * y_local
                ly = by + dy * x_local + ny * y_local
                gx, gy = _transform_local_to_board(
                    lx,
                    ly,
                    width=cw,
                    height=ch,
                    px=inst.x,
                    py=inst.y,
                    orientation=inst.orientation,
                )
                base_pin = f"{mod.name}_{bump.name}"
                if bump.type in ("power", "ground"):
                    idx = pg_counts.get(base_pin, 0) + 1
                    pg_counts[base_pin] = idx
                    pad_number = f"{base_pin}__{idx}"
                else:
                    pad_number = base_pin
                pins.append(
                    {
                        "component": comp_name,
                        "instance": inst.instance,
                        "ref": inst.ref,
                        "module_id": mod.id,
                        "module_name": mod.name,
                        "bump_name": bump.name,
                        "pin_name": base_pin,
                        "pad_number": pad_number,
                        "bump_type": bump.type,
                        "band": bump.band,
                        "subtype": bump.subtype,
                        "local_x_um": round(lx, 4),
                        "local_y_um": round(ly, 4),
                        "x_um": round(gx, 4),
                        "y_um": round(gy, 4),
                        "diameter_um": 2.0 * mod.bump_radius,
                    }
                )

    raw_nets = build_nets(specs_dir, system)
    pin_lookup = {
        (p["instance"], p["pin_name"]): p
        for p in pins
        if p["bump_type"] not in ("power", "ground")
    }
    nets: List[Dict[str, Any]] = []
    for net_idx, item in enumerate(raw_nets):
        pa = pin_lookup[(item["a_inst"], item["a_pin"])]
        pb = pin_lookup[(item["b_inst"], item["b_pin"])]
        nets.append(
            {
                "net": f"Net{net_idx}",
                "a_comp": f"C{item['a_inst']}",
                "a_pin": item["a_pin"],
                "b_comp": f"C{item['b_inst']}",
                "b_pin": item["b_pin"],
                "route_class": item["route_class"],
                "a_xy_um": [pa["x_um"], pa["y_um"]],
                "b_xy_um": [pb["x_um"], pb["y_um"]],
            }
        )

    routing_layer_cfg = tech_cfg["routing_layer"]
    via_diameter = float(tech_cfg["via_master"]["diameter"])
    return {
        "row_id": case_id,
        "case_name": system_name,
        "board": {"width_um": system.area_width, "height_um": system.area_height},
        "tech_config": tech_name,
        "tcl_config": tcl_cfg,
        "rules": {
            "routing_layers": int(tech_cfg["routing_layers"]),
            "pitch_um": float(routing_layer_cfg["pitch"]),
            "width_um": float(routing_layer_cfg["width"]),
            "spacing_um": float(routing_layer_cfg["spacing"]),
            "thickness_um": float(routing_layer_cfg["thickness"]),
            "via_diameter_um": via_diameter,
            "cut_spacing_um": float(tech_cfg["cut_layer"]["spacing"]),
            "min_signal_layers": int(tcl_cfg.get("min_layer_num", 2)),
            "even_signal_layers": ["M2", "M4", "M6", "M8"],
        },
        "instances": instances,
        "pins": pins,
        "nets": nets,
    }


def verify_model_against_connection_def(model: Dict[str, Any], def_path: Path) -> None:
    if not def_path.is_file():
        return
    def_nets: Dict[str, Tuple[str, str]] = {}
    cur: Optional[str] = None
    eps: List[str] = []
    for raw in def_path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if line.startswith("- Net"):
            cur = line.split()[1]
            eps = []
        elif cur and line.startswith("( "):
            parts = line.strip("() ").split()
            eps.append(f"{parts[0]}.{parts[1]}")
        elif cur and line == ";":
            def_nets[cur] = (eps[0], eps[1])
            cur = None

    if len(def_nets) != len(model["nets"]):
        raise ValueError(
            f"Net count mismatch for {model['row_id']}: DEF={len(def_nets)} vs model={len(model['nets'])}"
        )
    for net in model["nets"]:
        expected = (f"{net['a_comp']}.{net['a_pin']}", f"{net['b_comp']}.{net['b_pin']}")
        actual = def_nets.get(net["net"])
        if actual != expected:
            raise ValueError(
                f"Net endpoint mismatch for {model['row_id']} {net['net']}: DEF={actual} vs model={expected}"
            )


def export_apd_models(
    specs_dir: Path,
    output_dir: Path,
    cases_arg: str = "all",
    verify_def_dir: Optional[Path] = DEFAULT_OURS_DEF_DIR,
) -> List[Path]:
    selected = resolve_selected_systems(specs_dir, cases_arg)
    output_dir.mkdir(parents=True, exist_ok=True)
    written: List[Path] = []
    for entry in selected:
        case_id = entry["case_id"]
        sys_name = entry["system"]
        model = build_apd_case_model(specs_dir, case_id, sys_name)
        if verify_def_dir is not None:
            verify_model_against_connection_def(model, verify_def_dir / f"{sys_name}.def")
        out_path = output_dir / f"{case_id}.json"
        out_path.write_text(json.dumps(model, indent=2) + "\n", encoding="utf-8", newline="\n")
        written.append(out_path)
    return written


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Export normalized APD JSON models (b01.json-b06.json) from benchmark/specs."
    )
    parser.add_argument("--specs-dir", type=Path, default=DEFAULT_SPECS_DIR)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_APD_OUTPUT_DIR)
    parser.add_argument("--cases", default="all", help="Comma-separated case IDs or 'all'")
    parser.add_argument(
        "--verify-def-dir",
        type=Path,
        default=DEFAULT_OURS_DEF_DIR,
        help="Optional connection_defs directory to cross-check netlists against",
    )
    args = parser.parse_args(argv)

    written = export_apd_models(args.specs_dir, args.output_dir, args.cases, args.verify_def_dir)
    for path in written:
        payload = json.loads(path.read_text(encoding="utf-8"))
        xt = sum(1 for n in payload["nets"] if n["route_class"] == "xt_critical")
        print(
            f"[{payload['row_id']}] {payload['case_name']} "
            f"(pins={len(payload['pins'])}, nets={len(payload['nets'])}, xt_critical={xt}) -> {path}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
