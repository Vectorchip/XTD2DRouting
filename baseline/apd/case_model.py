"""Deterministic parser for b01-b06 benchmark models and design rules."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import re
import sys
from typing import Any

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
BASELINE_DIR = SCRIPT_DIR.parent
if str(BASELINE_DIR) not in sys.path:
    sys.path.insert(0, str(BASELINE_DIR))

from common_env import (  # noqa: E402
    CASE_SPECS,
    REPO_ROOT,
    get_env_path,
    resolve_case_id,
)

UCIE_MODULE_WIDTH_UM = 388.8


def get_benchmark_specs_root(override: Path | None = None) -> Path:
    """Resolve the benchmark specs root (`benchmark/specs` by default)."""
    if override is not None:
        return override.resolve()
    configured = get_env_path("BENCHMARK_SPECS_DIR")
    if configured is not None:
        return configured
    return REPO_ROOT / "benchmark" / "specs"


def get_generated_ours_root(override: Path | None = None) -> Path:
    """Resolve the generated router inputs root (`benchmark/generated/ours` by default)."""
    if override is not None:
        return override.resolve()
    configured = get_env_path("BENCHMARK_GENERATED_DIR")
    if configured is not None:
        return configured / "ours"
    return REPO_ROOT / "benchmark" / "generated" / "ours"


def _edge_origin(edge: str, width: float, height: float) -> tuple[float, float]:
    if edge == "N":
        return width, height
    if edge == "E":
        return width, 0.0
    if edge == "S":
        return 0.0, 0.0
    if edge == "W":
        return 0.0, height
    raise ValueError(f"Invalid module edge: {edge}")


def _edge_dirs(edge: str) -> tuple[tuple[float, float], tuple[float, float]]:
    if edge == "N":
        return (-1.0, 0.0), (0.0, -1.0)
    if edge == "E":
        return (0.0, 1.0), (-1.0, 0.0)
    if edge == "S":
        return (1.0, 0.0), (0.0, 1.0)
    if edge == "W":
        return (0.0, -1.0), (1.0, 0.0)
    raise ValueError(f"Invalid module edge: {edge}")


def _transform_local_to_board(
    lx: float,
    ly: float,
    *,
    width: float,
    height: float,
    px: float,
    py: float,
    orientation: str,
) -> tuple[float, float]:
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


def _load_matcher(specs_root: Path, name: str) -> list[tuple[re.Pattern[str], re.Pattern[str]]]:
    path = specs_root / "net_matchers" / f"{name}.txt"
    patterns: list[tuple[re.Pattern[str], re.Pattern[str]]] = []
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        a, b = line.split()
        patterns.append((re.compile(a), re.compile(b)))
    return patterns


def _classify_net(net_profile: dict[str, Any], endpoints: list[str]) -> str:
    default_class = str(net_profile.get("default_class", "default"))
    for rule in net_profile.get("rules", []):
        cls_name = str(rule["class"])
        patterns = [re.compile(p) for p in rule.get("all_endpoints_match_any", [])]
        if patterns and all(any(pat.search(ep) for pat in patterns) for ep in endpoints):
            return cls_name
    return default_class


def list_cases() -> list[dict[str, Any]]:
    """Return the six canonical benchmarks (b01-b06)."""
    return [
        {
            "row_id": spec["case_id"],
            "case_name": spec["system"],
            "canonical_apd_layers": list(spec["canonical_apd_layers"]),
        }
        for spec in CASE_SPECS.values()
    ]


def _resolve_system_yaml(specs_root: Path, case_id: str, system_name: str) -> Path:
    for candidate in (
        specs_root / "systems" / f"{system_name}.yaml",
        specs_root / "systems" / f"{case_id}.yaml",
    ):
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(
        f"System YAML not found for {case_id} ({system_name}) under {specs_root / 'systems'}."
    )


def _resolve_tcl_config(specs_root: Path, case_id: str, system_name: str) -> dict[str, Any]:
    for candidate in (
        specs_root / "tcl_config" / f"{system_name}.yaml",
        specs_root / "tcl_config" / f"{case_id}.yaml",
    ):
        if candidate.is_file():
            return yaml.safe_load(candidate.read_text(encoding="utf-8")) or {}
    return {}


def load_case_model(
    case_or_system: str,
    *,
    specs_root: Path | None = None,
) -> dict[str, Any]:
    """Build the deterministic board/pin/net/rule model for one of b01-b06."""
    row_id = resolve_case_id(case_or_system)
    spec = CASE_SPECS[row_id]
    case_name = spec["system"]
    root = get_benchmark_specs_root(specs_root)

    sys_path = _resolve_system_yaml(root, row_id, case_name)
    sys_data = yaml.safe_load(sys_path.read_text(encoding="utf-8"))
    tcl_cfg = _resolve_tcl_config(root, row_id, case_name)
    default_tech = "m9_p4_w2_v11.yaml" if spec["bus"] == "x32" else "m9_p4_w2_v7.yaml"
    tech_name = str(tcl_cfg.get("tech_config", default_tech))
    if not tech_name.endswith(".yaml"):
        tech_name += ".yaml"
    tech_cfg = yaml.safe_load((root / "tech_config" / tech_name).read_text(encoding="utf-8"))

    area_w = float(sys_data["area"]["width"])
    area_h = float(sys_data["area"]["height"])

    chiplets: dict[str, dict[str, Any]] = {}
    instances: list[dict[str, Any]] = []
    pins: list[dict[str, Any]] = []

    for inst in sys_data["chiplets"]:
        inst_id = str(inst["instance"])
        ref = str(inst["ref"])
        comp_name = f"C{inst_id}"
        px = float(inst["x"])
        py = float(inst["y"])
        orient = str(inst["orientation"])

        if ref not in chiplets:
            candidates = (
                root / "chiplets" / case_name / f"{ref}.yaml",
                root / "chiplets" / row_id / f"{ref}.yaml",
                root / "chiplets" / f"{ref}.yaml",
            )
            chiplet_path = next((p for p in candidates if p.is_file()), None)
            if chiplet_path is None:
                raise FileNotFoundError(f"Chiplet spec {ref}.yaml not found under {root / 'chiplets'}")
            chiplets[ref] = yaml.safe_load(chiplet_path.read_text(encoding="utf-8"))
        cdata = chiplets[ref]
        cw = float(cdata["width"])
        ch = float(cdata["height"])

        instances.append(
            {
                "instance": inst_id,
                "component": comp_name,
                "ref": ref,
                "x_um": px,
                "y_um": py,
                "orientation": orient,
                "width_um": cw,
                "height_um": ch,
            }
        )

        pg_counts: dict[str, int] = {}
        for mod in cdata["modules"]:
            mod_name = str(mod["name"])
            bm_path = root / "bump_maps" / f"{mod['bump_map']}.json"
            bm = json.loads(bm_path.read_text(encoding="utf-8"))
            cols = bm.get("cols")
            if mod.get("ucie", False) and cols and cols > 1:
                eff_pitch_x = UCIE_MODULE_WIDTH_UM / (cols - 1)
            else:
                eff_pitch_x = float(mod["pitch_x"])
            pitch_y = float(mod["pitch_y"])
            ox, oy = _edge_origin(str(mod["edge"]), cw, ch)
            (dx, dy), (nx, ny) = _edge_dirs(str(mod["edge"]))
            bx = ox + dx * float(mod["offset_longitudinal"]) + nx * float(mod["offset_normal"])
            by = oy + dy * float(mod["offset_longitudinal"]) + ny * float(mod["offset_normal"])
            bump_radius = float(mod["bump_radius"])

            for bump in bm["bumps"]:
                x_local = float(bump["col"]) * eff_pitch_x
                y_local = float(bump["row"]) * pitch_y
                lx = bx + dx * x_local + nx * y_local
                ly = by + dy * x_local + ny * y_local
                gx, gy = _transform_local_to_board(
                    lx, ly, width=cw, height=ch, px=px, py=py, orientation=orient
                )
                bname = str(bump["name"])
                btype = str(bump["type"])
                base_pin = f"{mod_name}_{bname}"
                if btype in ("power", "ground"):
                    idx = pg_counts.get(base_pin, 0) + 1
                    pg_counts[base_pin] = idx
                    pad_number = f"{base_pin}__{idx}"
                else:
                    pad_number = base_pin
                pins.append(
                    {
                        "component": comp_name,
                        "instance": inst_id,
                        "ref": ref,
                        "module_id": int(mod["id"]),
                        "module_name": mod_name,
                        "bump_name": bname,
                        "pin_name": base_pin,
                        "pad_number": pad_number,
                        "bump_type": btype,
                        "band": bump.get("band"),
                        "subtype": bump.get("subtype"),
                        "local_x_um": round(lx, 4),
                        "local_y_um": round(ly, 4),
                        "x_um": round(gx, 4),
                        "y_um": round(gy, 4),
                        "diameter_um": 2.0 * bump_radius,
                    }
                )

    nets: list[dict[str, Any]] = []
    seen_connections: set[frozenset[tuple[str, str]]] = set()
    pin_lookup = {(p["instance"], p["pin_name"]): p for p in pins if p["bump_type"] not in ("power", "ground")}

    for conn in sys_data["connections"]:
        a_id = str(conn["a"]["inst"])
        b_id = str(conn["b"]["inst"])
        a_mod_id = int(conn["a"]["module_id"])
        b_mod_id = int(conn["b"]["module_id"])
        matcher_pats = _load_matcher(root, str(conn["matcher"]))
        profile_name = str(conn.get("net_profile", ""))
        net_profile = (
            yaml.safe_load((root / "net_profiles" / f"{profile_name}.yaml").read_text(encoding="utf-8"))
            if profile_name
            else {}
        )

        inst_map = {inst["instance"]: inst for inst in instances}
        mod_a = next(m for m in chiplets[inst_map[a_id]["ref"]]["modules"] if int(m["id"]) == a_mod_id)
        mod_b = next(m for m in chiplets[inst_map[b_id]["ref"]]["modules"] if int(m["id"]) == b_mod_id)
        bm_a = json.loads((root / "bump_maps" / f"{mod_a['bump_map']}.json").read_text(encoding="utf-8"))
        bm_b = json.loads((root / "bump_maps" / f"{mod_b['bump_map']}.json").read_text(encoding="utf-8"))

        def match_direction(
            src_inst: str,
            dst_inst: str,
            src_mod: dict[str, Any],
            dst_mod: dict[str, Any],
            src_bm: dict[str, Any],
            dst_bm: dict[str, Any],
        ) -> list[dict[str, str]]:
            res = []
            for pa, pb in matcher_pats:
                bumps_src = [b["name"] for b in src_bm["bumps"] if pa.search(b["name"])]
                bumps_dst = [b["name"] for b in dst_bm["bumps"] if pb.search(b["name"])]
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
                    res.append(
                        {
                            "a_inst": src_inst,
                            "b_inst": dst_inst,
                            "a_pin": f"{src_mod['name']}_{n_src}",
                            "b_pin": f"{dst_mod['name']}_{n_dst}",
                            "route_class": _classify_net(net_profile, [n_src, n_dst]) if net_profile else "default",
                        }
                    )
            return res

        candidates = []
        candidates.extend(match_direction(a_id, b_id, mod_a, mod_b, bm_a, bm_b))
        candidates.extend(match_direction(b_id, a_id, mod_b, mod_a, bm_b, bm_a))
        for cand in candidates:
            key = frozenset([(cand["a_inst"], cand["a_pin"]), (cand["b_inst"], cand["b_pin"])])
            if key not in seen_connections:
                seen_connections.add(key)
                net_idx = len(nets)
                pa = pin_lookup[(cand["a_inst"], cand["a_pin"])]
                pb = pin_lookup[(cand["b_inst"], cand["b_pin"])]
                nets.append(
                    {
                        "net": f"Net{net_idx}",
                        "a_comp": f"C{cand['a_inst']}",
                        "a_pin": cand["a_pin"],
                        "b_comp": f"C{cand['b_inst']}",
                        "b_pin": cand["b_pin"],
                        "route_class": cand["route_class"],
                        "a_xy_um": [pa["x_um"], pa["y_um"]],
                        "b_xy_um": [pb["x_um"], pb["y_um"]],
                    }
                )

    routing_layer_cfg = tech_cfg["routing_layer"]
    via_diameter = float(tech_cfg["via_master"]["diameter"])
    canonical_layers = list(spec["canonical_apd_layers"])
    return {
        "row_id": row_id,
        "case_name": case_name,
        "board": {"width_um": area_w, "height_um": area_h},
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
            "min_signal_layers": len(canonical_layers),
            "canonical_apd_layers": canonical_layers,
            "even_signal_layers": ["M2", "M4", "M6", "M8"],
        },
        "instances": instances,
        "pins": pins,
        "nets": nets,
    }


def verify_against_generated(
    case_or_system: str,
    *,
    specs_root: Path | None = None,
    generated_ours_root: Path | None = None,
) -> dict[str, Any]:
    """Cross-check parsed nets and coordinates against generated connection DEF and routed TXT."""
    model = load_case_model(case_or_system, specs_root=specs_root)
    row_id = model["row_id"]
    case_name = model["case_name"]
    gen_root = get_generated_ours_root(generated_ours_root)

    conn_def_candidates = (
        gen_root / "connection_defs" / f"{case_name}.def",
        gen_root / row_id / f"{case_name}.def",
        gen_root / f"{case_name}.def",
        gen_root / f"{row_id}.def",
    )
    conn_def = next((p for p in conn_def_candidates if p.is_file()), None)

    routed_txt = REPO_ROOT / "baseline" / "routed_layouts" / "ours" / row_id / f"{row_id}__gr.txt"
    report: dict[str, Any] = {
        "row_id": row_id,
        "case_name": case_name,
        "net_count": len(model["nets"]),
        "xt_critical_count": sum(1 for n in model["nets"] if n["route_class"] == "xt_critical"),
        "pin_count": len(model["pins"]),
        "canonical_apd_layers": model["rules"]["canonical_apd_layers"],
    }

    if conn_def is not None:
        text = conn_def.read_text(encoding="utf-8")
        def_nets: dict[str, tuple[str, str]] = {}
        cur = None
        eps: list[str] = []
        for raw in text.splitlines():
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
            raise AssertionError(f"Net count mismatch: {len(def_nets)} vs {len(model['nets'])}")
        for net in model["nets"]:
            expected = (f"{net['a_comp']}.{net['a_pin']}", f"{net['b_comp']}.{net['b_pin']}")
            if def_nets[net["net"]] != expected:
                raise AssertionError(f"Net mismatch on {net['net']}: {def_nets[net['net']]} vs {expected}")
        report["conn_def_verified"] = True

    if routed_txt.is_file():
        net_by_name = {n["net"]: n for n in model["nets"]}
        max_err = 0.0
        checked = 0
        for raw in routed_txt.read_text(encoding="utf-8").splitlines()[1:]:
            parts = raw.split()
            if len(parts) < 6:
                continue
            nname, _layer, x1, y1, x2, y2 = (
                parts[0],
                parts[1],
                float(parts[2]),
                float(parts[3]),
                float(parts[4]),
                float(parts[5]),
            )
            n = net_by_name[nname]
            d1 = math.hypot(n["a_xy_um"][0] - x1, n["a_xy_um"][1] - y1)
            d2 = math.hypot(n["b_xy_um"][0] - x2, n["b_xy_um"][1] - y2)
            d_alt1 = math.hypot(n["a_xy_um"][0] - x2, n["a_xy_um"][1] - y2)
            d_alt2 = math.hypot(n["b_xy_um"][0] - x1, n["b_xy_um"][1] - y1)
            max_err = max(max_err, min(max(d1, d2), max(d_alt1, d_alt2)))
            checked += 1
        report["gr_txt_checked"] = checked
        report["gr_txt_max_err_um"] = round(max_err, 6)
        if max_err >= 0.02:
            raise AssertionError(f"Coordinate discrepancy too large for {case_name}: {max_err}")

    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--specs-dir", type=Path, default=None, help="Override benchmark/specs directory.")
    parser.add_argument("--case", default=None, help="Single case ID (b01..b06) or system name.")
    args = parser.parse_args()
    cases = [args.case] if args.case else [row["row_id"] for row in list_cases()]
    for cid in cases:
        print(json.dumps(verify_against_generated(cid, specs_root=args.specs_dir)))


if __name__ == "__main__":
    main()
