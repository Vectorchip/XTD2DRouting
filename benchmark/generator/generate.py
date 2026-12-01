#!/usr/bin/env python3
"""Minimal pure-Python benchmark generator for 2.5D chiplet D2D routing (b01-b06).

Generates tech LEFs, die LEFs, connection DEFs, and portable relative-path TCL scripts
from ``benchmark/specs/`` into ``benchmark/generated/ours/`` (or ``--output-dir``).
Dependencies: Python standard library + PyYAML only.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import re
from typing import Any, Dict, List, Optional, Pattern, Tuple

import yaml

BENCHMARK_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SPECS_DIR = BENCHMARK_ROOT / "specs"
DEFAULT_OUTPUT_DIR = BENCHMARK_ROOT / "generated" / "ours"

MICRON_TO_DBU = 4000
UCIE_MODULE_WIDTH_UM = 388.8
DEFAULT_TECH_CONFIG_NAME = "m9_p4_w2_v11.yaml"
DEFAULT_ROUTE_CLASS = "default"
DEF_ROUTE_CLASS_PROPERTY = "CGR_ROUTE_CLASS"
_TAN_PI_8 = math.tan(math.pi / 8.0)

_DEFAULT_TECH_CONFIG: Dict[str, Any] = {
    "routing_layers": 9,
    "routing_layer": {
        "pitch": 4,
        "width": 2,
        "spacing": 2,
        "thickness": 2,
    },
    "cut_layer": {
        "spacing": 2,
        "width": 25,
    },
    "via_master": {
        "diameter": 11,
    },
}


@dataclass
class Bump:
    row: int
    col: int
    name: str
    type: str
    band: Optional[str] = None
    subtype: Optional[str] = None


@dataclass
class BumpMap:
    name: str
    rows: int
    cols: int
    bumps: List[Bump]


@dataclass
class Module:
    id: int
    name: str
    edge: str
    offset_longitudinal: float
    offset_normal: float
    bump_map: str
    pitch_x: float
    pitch_y: float
    bump_radius: float
    ucie: bool = False


@dataclass
class Chiplet:
    name: str
    width: float
    height: float
    modules: List[Module] = field(default_factory=list)


@dataclass
class ChipletInstance:
    ref: str
    instance: str
    x: float
    y: float
    orientation: str


@dataclass
class ConnectionEndRef:
    inst: str
    module_id: int


@dataclass
class ConnectionSpec:
    a: ConnectionEndRef
    b: ConnectionEndRef
    matcher: str
    net_profile: str = ""


@dataclass
class SystemSpec:
    name: str
    area_width: float
    area_height: float
    chiplets: List[ChipletInstance]
    connections: List[ConnectionSpec]


# ---------------------------------------------------------------------------
# Spec loaders
# ---------------------------------------------------------------------------

def _load_yaml(path: Path) -> Any:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _load_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def load_cases_registry(specs_dir: Path) -> List[Dict[str, Any]]:
    cases_path = specs_dir / "cases.json"
    if not cases_path.is_file():
        raise FileNotFoundError(f"Case registry not found: {cases_path}")
    payload = _load_json(cases_path)
    return list(payload.get("cases", []))


def load_bump_map(specs_dir: Path, name: str) -> BumpMap:
    path = specs_dir / "bump_maps" / f"{name}.json"
    if not path.is_file():
        raise FileNotFoundError(f"Bump map '{name}' not found: {path}")
    data = _load_json(path)
    bm_name = str(data.get("name") or data.get("map_name") or name)
    rows = data.get("rows")
    cols = data.get("cols")
    bumps: List[Bump] = []
    for item in data["bumps"]:
        row = int(item["row"])
        col = int(item["col"])
        bumps.append(
            Bump(
                row=row,
                col=col,
                name=str(item.get("name") or item.get("bump_name")),
                type=str(item.get("type") or item.get("bump_type")),
                band=item.get("band"),
                subtype=item.get("subtype"),
            )
        )
        if rows is None:
            rows = max((rows or 0), row + 1)
        if cols is None:
            cols = max((cols or 0), col + 1)
    return BumpMap(name=bm_name, rows=int(rows or 0), cols=int(cols or 0), bumps=bumps)


def load_chiplet(specs_dir: Path, ref: str) -> Chiplet:
    path = specs_dir / "chiplets" / f"{ref}.yaml"
    if not path.is_file():
        raise FileNotFoundError(f"Chiplet spec '{ref}' not found: {path}")
    data = _load_yaml(path)
    if path.stem != str(data["name"]):
        raise ValueError(f"Chiplet file stem '{path.stem}' must equal name '{data['name']}'")
    modules = [
        Module(
            id=int(m["id"]),
            name=str(m["name"]),
            edge=str(m["edge"]),
            offset_longitudinal=float(m["offset_longitudinal"]),
            offset_normal=float(m["offset_normal"]),
            bump_map=str(m["bump_map"]),
            pitch_x=float(m["pitch_x"]),
            pitch_y=float(m["pitch_y"]),
            bump_radius=float(m["bump_radius"]),
            ucie=bool(m.get("ucie", False)),
        )
        for m in data.get("modules", [])
    ]
    return Chiplet(
        name=str(data["name"]),
        width=float(data["width"]),
        height=float(data["height"]),
        modules=modules,
    )


def load_system(specs_dir: Path, system_name: str) -> SystemSpec:
    path = specs_dir / "systems" / f"{system_name}.yaml"
    if not path.is_file():
        raise FileNotFoundError(f"System spec '{system_name}' not found: {path}")
    data = _load_yaml(path)
    if path.stem != str(data["name"]):
        raise ValueError(f"System file stem '{path.stem}' must equal name '{data['name']}'")
    chiplets = [
        ChipletInstance(
            ref=str(c["ref"]),
            instance=str(c["instance"]),
            x=float(c["x"]),
            y=float(c["y"]),
            orientation=str(c["orientation"]),
        )
        for c in data.get("chiplets", [])
    ]
    connections = [
        ConnectionSpec(
            a=ConnectionEndRef(inst=str(item["a"]["inst"]), module_id=int(item["a"]["module_id"])),
            b=ConnectionEndRef(inst=str(item["b"]["inst"]), module_id=int(item["b"]["module_id"])),
            matcher=str(item["matcher"]),
            net_profile=str(item.get("net_profile", "")),
        )
        for item in data.get("connections", [])
    ]
    area = data.get("area", {})
    return SystemSpec(
        name=str(data["name"]),
        area_width=float(area.get("width", 0.0)),
        area_height=float(area.get("height", 0.0)),
        chiplets=chiplets,
        connections=connections,
    )


def load_tcl_config(specs_dir: Path, system_name: str) -> Dict[str, Any]:
    path = specs_dir / "tcl_config" / f"{system_name}.yaml"
    if not path.is_file():
        return {}
    return _load_yaml(path) or {}


def resolve_tech_config_name(specs_dir: Path, system_name: str) -> str:
    cfg = load_tcl_config(specs_dir, system_name)
    name = str(cfg.get("tech_config", cfg.get("tech_config_name", DEFAULT_TECH_CONFIG_NAME)) or "").strip()
    if not name:
        name = DEFAULT_TECH_CONFIG_NAME
    if not name.endswith(".yaml"):
        name = f"{name}.yaml"
    return name


def load_matcher(specs_dir: Path, name: str) -> List[Tuple[Pattern[str], Pattern[str]]]:
    path = specs_dir / "net_matchers" / f"{name}.txt"
    if not path.is_file():
        raise FileNotFoundError(f"Net matcher '{name}' not found: {path}")
    patterns: List[Tuple[Pattern[str], Pattern[str]]] = []
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        pat_a, pat_b = line.split()
        patterns.append((re.compile(pat_a), re.compile(pat_b)))
    return patterns


def load_net_profile(specs_dir: Path, name: str) -> Dict[str, Any]:
    if not name:
        return {"name": "", "default_class": DEFAULT_ROUTE_CLASS, "rules": []}
    path = specs_dir / "net_profiles" / f"{name}.yaml"
    if not path.is_file():
        raise FileNotFoundError(f"Net profile '{name}' not found: {path}")
    raw = _load_yaml(path) or {}
    rules = []
    for rule in raw.get("rules", []):
        patterns = rule.get("all_endpoints_match_any", [])
        if not isinstance(patterns, list) or not patterns:
            raise ValueError(f"Net profile '{name}' rule requires non-empty all_endpoints_match_any")
        rules.append(
            {
                "class": str(rule.get("class", DEFAULT_ROUTE_CLASS)),
                "all_endpoints_match_any": [re.compile(str(p), re.IGNORECASE) for p in patterns],
            }
        )
    return {
        "name": str(raw.get("name", name)),
        "default_class": str(raw.get("default_class", DEFAULT_ROUTE_CLASS)),
        "rules": rules,
    }


def classify_net(profile: Dict[str, Any], endpoint_names: List[str]) -> str:
    if not profile:
        return DEFAULT_ROUTE_CLASS
    for rule in profile.get("rules", []):
        compiled = rule.get("all_endpoints_match_any", [])
        if compiled and all(any(p.search(ep) for p in compiled) for ep in endpoint_names):
            return str(rule.get("class", DEFAULT_ROUTE_CLASS))
    return str(profile.get("default_class", DEFAULT_ROUTE_CLASS))


# ---------------------------------------------------------------------------
# Geometry & net construction
# ---------------------------------------------------------------------------

def edge_origin(edge: str, width: float, height: float) -> Tuple[float, float]:
    if edge == "N":
        return width, height
    if edge == "E":
        return width, 0.0
    if edge == "S":
        return 0.0, 0.0
    if edge == "W":
        return 0.0, height
    raise ValueError(f"Invalid module edge: {edge}")


def edge_dirs(edge: str) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    if edge == "N":
        return (-1.0, 0.0), (0.0, -1.0)
    if edge == "E":
        return (0.0, 1.0), (-1.0, 0.0)
    if edge == "S":
        return (1.0, 0.0), (0.0, 1.0)
    if edge == "W":
        return (0.0, -1.0), (1.0, 0.0)
    raise ValueError(f"Invalid module edge: {edge}")


def module_base(
    edge: str,
    width: float,
    height: float,
    offset_long: float,
    offset_norm: float,
) -> Tuple[float, float, Tuple[float, float], Tuple[float, float]]:
    ox, oy = edge_origin(edge, width, height)
    (dx, dy), (nx, ny) = edge_dirs(edge)
    bx = ox + dx * offset_long + nx * offset_norm
    by = oy + dy * offset_long + ny * offset_norm
    return bx, by, (dx, dy), (nx, ny)


def pin_name(module: Module, bump_name: str) -> str:
    return f"M{module.id}_{bump_name}"


def component_name(instance_id: str) -> str:
    return f"C{instance_id}"


def build_nets(specs_dir: Path, system: SystemSpec) -> List[Dict[str, str]]:
    inst_to_chiplet: Dict[str, Chiplet] = {}
    for inst in system.chiplets:
        if inst.instance not in inst_to_chiplet:
            inst_to_chiplet[inst.instance] = load_chiplet(specs_dir, inst.ref)

    nets: List[Dict[str, str]] = []
    seen_connections = set()

    for conn in system.connections:
        a_id = conn.a.inst
        b_id = conn.b.inst
        if a_id not in inst_to_chiplet or b_id not in inst_to_chiplet:
            continue
        chip_a = inst_to_chiplet[a_id]
        chip_b = inst_to_chiplet[b_id]
        mod_a = next((m for m in chip_a.modules if m.id == conn.a.module_id), None)
        mod_b = next((m for m in chip_b.modules if m.id == conn.b.module_id), None)
        if mod_a is None or mod_b is None:
            continue
        bm_a = load_bump_map(specs_dir, mod_a.bump_map)
        bm_b = load_bump_map(specs_dir, mod_b.bump_map)
        pats = load_matcher(specs_dir, conn.matcher)
        net_profile = load_net_profile(specs_dir, conn.net_profile)

        def match_direction(
            src_inst: str,
            dst_inst: str,
            src_mod: Module,
            dst_mod: Module,
            src_bm: BumpMap,
            dst_bm: BumpMap,
        ) -> List[Dict[str, str]]:
            results: List[Dict[str, str]] = []
            for pa, pb in pats:
                bumps_src = [bn.name for bn in src_bm.bumps if pa.search(bn.name)]
                bumps_dst = [bn.name for bn in dst_bm.bumps if pb.search(bn.name)]
                for n_src in bumps_src:
                    candidate = None
                    if "tx" in n_src:
                        candidate = n_src.replace("tx", "rx")
                    elif "rx" in n_src:
                        candidate = n_src.replace("rx", "tx")

                    if candidate and candidate in bumps_dst:
                        n_dst = candidate
                    elif len(bumps_dst) == 1:
                        n_dst = bumps_dst[0]
                    else:
                        n_dst = n_src

                    results.append(
                        {
                            "a_inst": src_inst,
                            "b_inst": dst_inst,
                            "a_pin": pin_name(src_mod, n_src),
                            "b_pin": pin_name(dst_mod, n_dst),
                            "route_class": classify_net(net_profile, [n_src, n_dst]),
                        }
                    )
            return results

        candidates = []
        candidates.extend(match_direction(a_id, b_id, mod_a, mod_b, bm_a, bm_b))
        candidates.extend(match_direction(b_id, a_id, mod_b, mod_a, bm_b, bm_a))

        for cand in candidates:
            conn_key = frozenset([(cand["a_inst"], cand["a_pin"]), (cand["b_inst"], cand["b_pin"])])
            if conn_key not in seen_connections:
                seen_connections.add(conn_key)
                nets.append(cand)
    return nets


# ---------------------------------------------------------------------------
# Writers: Tech LEF, Die LEF, Connection DEF, Portable TCL
# ---------------------------------------------------------------------------

def _deep_merge(base: Dict[str, Any], override: Dict[str, Any]) -> Dict[str, Any]:
    merged = dict(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merged[key] = _deep_merge(base[key], value)
        else:
            merged[key] = value
    return merged


def _expand_numeric(value: Any, count: int, field_name: str) -> List[float]:
    if isinstance(value, (int, float)):
        return [float(value)] * count
    if isinstance(value, list):
        if len(value) != count:
            raise ValueError(f"`{field_name}` expects {count} entries, got {len(value)}.")
        return [float(v) for v in value]
    raise ValueError(f"`{field_name}` must be numeric or list of numbers.")


def _format_lef_number(value: float) -> str:
    if float(value).is_integer():
        return str(int(value))
    return f"{value:.4f}".rstrip("0").rstrip(".")


def _format_name_number(value: float) -> str:
    return _format_lef_number(value).replace("-", "m").replace(".", "p")


def _token(prefix: str, values: List[float]) -> str:
    formatted = [_format_name_number(v) for v in values]
    if len(set(formatted)) == 1:
        return f"{prefix}{formatted[0]}"
    if len(formatted) <= 4:
        return f"{prefix}{'-'.join(formatted)}"
    return f"{prefix}{formatted[0]}to{formatted[-1]}x{len(formatted)}"


def _octagon_polygon_line(diameter: float) -> str:
    half = diameter / 2.0
    shoulder = half * _TAN_PI_8
    pts = [
        (-shoulder, -half),
        (shoulder, -half),
        (half, -shoulder),
        (half, shoulder),
        (shoulder, half),
        (-shoulder, half),
        (-half, shoulder),
        (-half, -shoulder),
    ]
    coords: List[str] = []
    for x, y in pts:
        coords.append(_format_lef_number(x))
        coords.append(_format_lef_number(y))
    return "    POLYGON " + " ".join(coords) + " ;"


def load_effective_tech_config(specs_dir: Path, config_name: str) -> Dict[str, Any]:
    resolved = config_name if config_name.endswith(".yaml") else f"{config_name}.yaml"
    path = specs_dir / "tech_config" / resolved
    if not path.is_file():
        raise FileNotFoundError(f"Tech config not found: {path}")
    raw = _load_yaml(path) or {}
    merged = _deep_merge(_DEFAULT_TECH_CONFIG, raw)
    routing_layers = int(merged["routing_layers"])
    cut_layers = routing_layers - 1
    routing_cfg = merged["routing_layer"]
    cut_cfg = merged["cut_layer"]
    via_cfg = merged["via_master"]
    return {
        "config_name": resolved,
        "routing_layers": routing_layers,
        "cut_layers": cut_layers,
        "routing_pitchs": _expand_numeric(routing_cfg["pitch"], routing_layers, "routing_layer.pitch"),
        "routing_widths": _expand_numeric(routing_cfg["width"], routing_layers, "routing_layer.width"),
        "routing_spacings": _expand_numeric(routing_cfg["spacing"], routing_layers, "routing_layer.spacing"),
        "routing_thicknesses": _expand_numeric(routing_cfg["thickness"], routing_layers, "routing_layer.thickness"),
        "cut_spacings": _expand_numeric(cut_cfg["spacing"], cut_layers, "cut_layer.spacing"),
        "cut_widths": _expand_numeric(cut_cfg["width"], cut_layers, "cut_layer.width"),
        "via_diameters": _expand_numeric(via_cfg["diameter"], cut_layers, "via_master.diameter"),
    }


def tech_lef_filename(effective_cfg: Dict[str, Any]) -> str:
    return (
        "tech_"
        f"rl{effective_cfg['routing_layers']}_"
        f"{_token('rp', effective_cfg['routing_pitchs'])}_"
        f"{_token('rw', effective_cfg['routing_widths'])}_"
        f"{_token('rs', effective_cfg['routing_spacings'])}_"
        f"{_token('rt', effective_cfg['routing_thicknesses'])}_"
        f"{_token('cw', effective_cfg['cut_widths'])}_"
        f"{_token('cs', effective_cfg['cut_spacings'])}_"
        f"{_token('vd', effective_cfg['via_diameters'])}.lef"
    )


def write_tech_lef(specs_dir: Path, config_name: str, out_dir: Path) -> Path:
    eff = load_effective_tech_config(specs_dir, config_name)
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / tech_lef_filename(eff)

    lines = [
        "VERSION 5.8 ;",
        'BUSBITCHARS "[]" ;',
        'DIVIDERCHAR "/" ;',
        "CLEARANCEMEASURE EUCLIDEAN ;",
        "",
        "UNITS",
        f"  DATABASE MICRONS {MICRON_TO_DBU} ;",
        "END UNITS",
        "",
    ]
    for idx in range(eff["routing_layers"]):
        layer_no = idx + 1
        lines.extend(
            [
                f"LAYER M{layer_no}",
                "  TYPE ROUTING ;",
                "  DIRECTION HORIZONTAL ;",
                f"  PITCH {_format_lef_number(eff['routing_pitchs'][idx])} ;",
                f"  WIDTH {_format_lef_number(eff['routing_widths'][idx])} ;",
                f"  SPACING {_format_lef_number(eff['routing_spacings'][idx])} ;",
                f"  THICKNESS {_format_lef_number(eff['routing_thicknesses'][idx])} ;",
                f"END M{layer_no}",
                "",
            ]
        )
        if idx >= eff["cut_layers"]:
            continue
        cut_no = idx + 1
        lines.extend(
            [
                f"LAYER V{cut_no}",
                "  TYPE CUT ;",
                f"  SPACING {_format_lef_number(eff['cut_spacings'][idx])} ;",
                f"  WIDTH {_format_lef_number(eff['cut_widths'][idx])} ;",
                f"END V{cut_no}",
                "",
            ]
        )

    for idx, diameter in enumerate(eff["via_diameters"]):
        lower = idx + 1
        upper = idx + 2
        poly_line = _octagon_polygon_line(diameter)
        lines.extend(
            [
                f"VIA VIA{lower}{upper} Default",
                f"  LAYER M{lower} ;",
                poly_line,
                f"  LAYER M{upper} ;",
                poly_line,
                f"  LAYER V{lower} ;",
                poly_line,
                f"END VIA{lower}{upper}",
                "",
            ]
        )
    lines.append("END LIBRARY")
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return out_path


def write_die_lef(specs_dir: Path, chiplet: Chiplet, out_path: Path) -> Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    lines: List[str] = [
        "VERSION 5.8 ;",
        'BUSBITCHARS "[]" ;',
        'DIVIDERCHAR "/" ;',
        f"UNITS DATABASE MICRONS {MICRON_TO_DBU} ;",
        "END UNITS",
        "PROPERTYDEFINITIONS",
        "  MACRO class STRING ;",
        "END PROPERTYDEFINITIONS",
        "",
        f"MACRO {chiplet.name}",
        "  CLASS BLOCK ;",
        f"  SIZE {chiplet.width} BY {chiplet.height} ;",
        "  SYMMETRY X Y ;",
    ]

    pin_defs: Dict[str, Dict[str, Any]] = {}
    for module in chiplet.modules:
        bm = load_bump_map(specs_dir, module.bump_map)
        if module.ucie and bm.cols > 1:
            eff_pitch_x = UCIE_MODULE_WIDTH_UM / (bm.cols - 1)
        else:
            eff_pitch_x = module.pitch_x
        bx, by, (dx, dy), (nx, ny) = module_base(
            module.edge,
            chiplet.width,
            chiplet.height,
            module.offset_longitudinal,
            module.offset_normal,
        )
        r = module.bump_radius
        rd = r * (1.0 - _TAN_PI_8)

        for bump in bm.bumps:
            x_local = bump.col * eff_pitch_x
            y_local = bump.row * module.pitch_y
            x_pos = bx + dx * x_local + nx * y_local
            y_pos = by + dy * x_local + ny * y_local

            points = [
                (x_pos - r + rd, y_pos - r),
                (x_pos + r - rd, y_pos - r),
                (x_pos + r, y_pos - r + rd),
                (x_pos + r, y_pos + r - rd),
                (x_pos + r - rd, y_pos + r),
                (x_pos - r + rd, y_pos + r),
                (x_pos - r, y_pos + r - rd),
                (x_pos - r, y_pos - r + rd),
            ]
            octagon_str = " ".join(f"{round(px, 2)} {round(py, 2)}" for px, py in points)

            if bump.type == "ground":
                direction, use = "INOUT", "GROUND"
            elif bump.type == "power":
                direction, use = "INOUT", "POWER"
            elif bump.type == "Tx":
                direction, use = "OUTPUT", "SIGNAL"
            elif bump.type == "Rx":
                direction, use = "INPUT", "SIGNAL"
            else:
                direction, use = "INOUT", "SIGNAL"

            p_name = pin_name(module, bump.name)
            if p_name not in pin_defs:
                pin_defs[p_name] = {
                    "direction": direction,
                    "use": use,
                    "polygons": [octagon_str],
                }
            else:
                existing = pin_defs[p_name]
                if existing["direction"] != direction or existing["use"] != use:
                    raise ValueError(
                        f"Inconsistent LEF pin metadata for {p_name}: "
                        f"{existing['direction']}/{existing['use']} vs {direction}/{use}"
                    )
                existing["polygons"].append(octagon_str)

    for p_name, pin_def in pin_defs.items():
        lines.append(f"  PIN {p_name}")
        lines.append(f"    DIRECTION {pin_def['direction']} ;")
        lines.append(f"    USE {pin_def['use']} ;")
        for polygon in pin_def["polygons"]:
            lines.append("    PORT")
            lines.append("      LAYER M1 ;")
            lines.append(f"      POLYGON {polygon} ;")
            lines.append("    END")
        lines.append(f"  END {p_name}")

    lines.append(f"END {chiplet.name}")
    lines.append("")
    lines.append("END LIBRARY")
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return out_path


def write_connection_def(
    system: SystemSpec,
    nets: List[Dict[str, str]],
    out_path: Path,
) -> Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    seen_components = {inst.instance: inst for inst in system.chiplets}
    ur_x = int(system.area_width * MICRON_TO_DBU)
    ur_y = int(system.area_height * MICRON_TO_DBU)

    lines: List[str] = [
        "VERSION 5.8 ;",
        'DIVIDERCHAR "/" ;',
        "DESIGN DummyTopCell ;",
        f"UNITS DISTANCE MICRONS {MICRON_TO_DBU} ;",
        "PROPERTYDEFINITIONS",
        f"  NET {DEF_ROUTE_CLASS_PROPERTY} STRING ;",
        "END PROPERTYDEFINITIONS",
        f"DIEAREA ( 0 0 ) ( {ur_x} {ur_y} ) ;",
        f"COMPONENTS {len(seen_components)} ;",
    ]
    for inst_id, inst in seen_components.items():
        px = int(inst.x * MICRON_TO_DBU)
        py = int(inst.y * MICRON_TO_DBU)
        lines.append(f"\t- {component_name(inst_id)} {inst.ref}")
        lines.append(f"\t\t+ PLACED ( {px} {py} ) {inst.orientation}")
        lines.append("\t;")
    lines.append("END COMPONENTS")
    lines.append(f"NETS {len(nets)} ;")
    for idx, net in enumerate(nets):
        route_class = net.get("route_class", DEFAULT_ROUTE_CLASS)
        lines.append(f"\t- Net{idx}")
        lines.append(f"\t\t( {component_name(net['a_inst'])} {net['a_pin']} )")
        lines.append(f"\t\t( {component_name(net['b_inst'])} {net['b_pin']} )")
        lines.append(f'\t\t+ PROPERTY {DEF_ROUTE_CLASS_PROPERTY} "{route_class}"')
        lines.append("\t;")
    lines.append("END NETS")
    lines.append("END DESIGN")

    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return out_path


def _rel_posix(target: Path, start: Path) -> str:
    return os.path.relpath(str(target.resolve()), start=str(start.resolve())).replace("\\", "/")


def write_portable_tcl(
    specs_dir: Path,
    system: SystemSpec,
    tech_lef_path: Path,
    die_lef_paths: List[Path],
    def_path: Path,
    tcl_dir: Path,
) -> Path:
    tcl_dir.mkdir(parents=True, exist_ok=True)
    tcl_path = tcl_dir / f"{system.name}.tcl"

    cfg = load_tcl_config(specs_dir, system.name)
    threads = int(cfg.get("threads", 1))
    min_layer_num = cfg.get("min_layer_num")

    tech_rel = _rel_posix(tech_lef_path, tcl_dir)
    unique_die_lefs = list(dict.fromkeys(_rel_posix(p, tcl_dir) for p in die_lef_paths))
    def_rel = _rel_posix(def_path, tcl_dir)
    sys_yaml_rel = _rel_posix(specs_dir / "systems" / f"{system.name}.yaml", tcl_dir)
    chiplets_dir_rel = _rel_posix(specs_dir / "chiplets", tcl_dir)
    out_dir_rel = f"../results/{system.name}"

    gr_flags: List[str] = []
    if min_layer_num is not None:
        gr_flags.append(f"-min_layer_num {int(min_layer_num)}")
    gr_flags.append(f"-threads {threads}")
    gr_flags.append(f"-rpt {system.name}__gr.rpt")

    lines: List[str] = [
        f"read_lef {tech_rel}",
        *[f"read_lef {p}" for p in unique_die_lefs],
        f"read_def {def_rel}",
        f"read_chiplet_yaml -system {sys_yaml_rel} -chiplet_dir {chiplets_dir_rel}",
        f"file mkdir {out_dir_rel}",
        f"cd {out_dir_rel}",
        f"chiplet_gr {' '.join(gr_flags)}",
        f"write_def {system.name}__gr.def",
        f"chiplet_write_port_location -rpt {system.name}__gr.txt -only_data_port",
    ]
    tcl_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return tcl_path


# ---------------------------------------------------------------------------
# CLI orchestration
# ---------------------------------------------------------------------------

def resolve_selected_systems(specs_dir: Path, cases_arg: str) -> List[Dict[str, Any]]:
    registry = load_cases_registry(specs_dir)
    if cases_arg.strip().lower() in ("", "all"):
        return registry

    by_id = {c["case_id"]: c for c in registry}
    by_sys = {c["system"]: c for c in registry}
    selected: List[Dict[str, Any]] = []
    seen = set()
    for token in [t.strip() for t in cases_arg.split(",") if t.strip()]:
        entry = by_id.get(token) or by_sys.get(token)
        if entry is None:
            valid = ", ".join(by_id.keys())
            raise SystemExit(f"Unknown case '{token}'. Available cases: {valid}")
        if entry["case_id"] not in seen:
            seen.add(entry["case_id"])
            selected.append(entry)
    return selected


def generate_benchmarks(
    specs_dir: Path,
    output_dir: Path,
    cases_arg: str = "all",
) -> List[Dict[str, Any]]:
    selected = resolve_selected_systems(specs_dir, cases_arg)
    tech_dir = output_dir / "tech_lefs"
    die_dir = output_dir / "die_lefs"
    def_dir = output_dir / "connection_defs"
    tcl_dir = output_dir / "tcls"
    for d in (tech_dir, die_dir, def_dir, tcl_dir):
        d.mkdir(parents=True, exist_ok=True)

    generated_chiplets: Dict[str, Path] = {}
    generated_techs: Dict[str, Path] = {}
    summaries: List[Dict[str, Any]] = []

    for entry in selected:
        case_id = entry["case_id"]
        sys_name = entry["system"]
        system = load_system(specs_dir, sys_name)

        die_lefs: List[Path] = []
        for inst in system.chiplets:
            if inst.ref not in generated_chiplets:
                chiplet = load_chiplet(specs_dir, inst.ref)
                lef_path = write_die_lef(specs_dir, chiplet, die_dir / f"{chiplet.name}.lef")
                generated_chiplets[inst.ref] = lef_path
            die_lefs.append(generated_chiplets[inst.ref])

        tech_cfg_name = resolve_tech_config_name(specs_dir, sys_name)
        if tech_cfg_name not in generated_techs:
            generated_techs[tech_cfg_name] = write_tech_lef(specs_dir, tech_cfg_name, tech_dir)
        tech_lef = generated_techs[tech_cfg_name]

        nets = build_nets(specs_dir, system)
        def_path = write_connection_def(system, nets, def_dir / f"{sys_name}.def")
        tcl_path = write_portable_tcl(specs_dir, system, tech_lef, die_lefs, def_path, tcl_dir)

        xt_count = sum(1 for n in nets if n["route_class"] == "xt_critical")
        summaries.append(
            {
                "case_id": case_id,
                "system": sys_name,
                "nets": len(nets),
                "xt_critical_nets": xt_count,
                "tech_lef": str(tech_lef),
                "def": str(def_path),
                "tcl": str(tcl_path),
            }
        )
    return summaries


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Generate LEF/DEF/TCL benchmark artifacts for b01-b06."
    )
    parser.add_argument(
        "--specs-dir",
        type=Path,
        default=DEFAULT_SPECS_DIR,
        help=f"Path to specs directory (default: {DEFAULT_SPECS_DIR})",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
        help=f"Output directory for generated LEFs/DEFs/TCLs (default: {DEFAULT_OUTPUT_DIR})",
    )
    parser.add_argument(
        "--cases",
        default="all",
        help="Comma-separated case IDs or system names (e.g. b01,b02) or 'all' (default: all)",
    )
    parser.add_argument(
        "--list",
        action="store_true",
        help="List available benchmark cases and exit",
    )
    args = parser.parse_args(argv)

    if args.list:
        for entry in load_cases_registry(args.specs_dir):
            print(f"{entry['case_id']}\t{entry['system']}\tnets={entry['total_nets']}/{entry['mainband_channels']}")
        return 0

    summaries = generate_benchmarks(args.specs_dir, args.output_dir, args.cases)
    for item in summaries:
        print(
            f"[{item['case_id']}] {item['system']} "
            f"(nets={item['nets']}, xt_critical={item['xt_critical_nets']}) -> {item['tcl']}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
