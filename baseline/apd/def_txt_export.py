"""Convert exported APD native copper geometry (CSV) into DEF + __gr.txt + routing metrics."""
from __future__ import annotations

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
from typing import Any

DEF_SCALE = 4000
LAYER_TO_METAL_NUM = {"TOP": 1, "M1": 1, "M2": 2, "M3": 3, "M4": 4, "M5": 5, "M6": 6, "M7": 7, "M8": 8, "M9": 9}


def _discretize_arc(
    sx: float,
    sy: float,
    ex: float,
    ey: float,
    cx: float,
    cy: float,
    clockwise: bool,
    max_chord_err_um: float = 0.05,
) -> list[tuple[float, float]]:
    r = math.hypot(sx - cx, sy - cy)
    if r <= 1e-6:
        return [(sx, sy), (ex, ey)]
    a0 = math.atan2(sy - cy, sx - cx)
    a1 = math.atan2(ey - cy, ex - cx)
    if clockwise:
        delta = a1 - a0
        while delta >= 0:
            delta -= 2.0 * math.pi
        if abs(delta) < 1e-9:
            delta = -2.0 * math.pi
    else:
        delta = a1 - a0
        while delta <= 0:
            delta += 2.0 * math.pi
        if abs(delta) < 1e-9:
            delta = 2.0 * math.pi
    step_angle = 2.0 * math.acos(max(-1.0, min(1.0, 1.0 - max_chord_err_um / max(r, max_chord_err_um))))
    steps = max(2, int(math.ceil(abs(delta) / max(step_angle, 1e-3))))
    pts = [(sx, sy)]
    for i in range(1, steps):
        ang = a0 + delta * (i / steps)
        pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    pts.append((ex, ey))
    return pts


def _read_csv(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open(encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def _canonical_layer(layer_raw: str) -> str:
    name = layer_raw.strip().split("/")[-1].upper()
    if name == "TOP":
        return "M1"
    return name


def export_def_and_txt(
    *,
    model: dict[str, Any],
    run_dir: Path,
    out_def: Path,
    out_txt: Path,
) -> dict[str, Any]:
    tracks = _read_csv(run_dir / "native_tracks.csv")
    vias = _read_csv(run_dir / "native_vias.csv")
    constraints_text = (run_dir / "native_constraints.txt").read_text(encoding="utf-8", errors="replace")

    drc_lines = [line for line in constraints_text.splitlines() if line.startswith("NATIVE_DRC ")]
    net_canon = {n["net"].upper(): n["net"] for n in model["nets"]}

    segments_by_net: dict[str, list[dict[str, Any]]] = defaultdict(list)
    wirelength_um = 0.0
    used_layers: set[str] = set()

    for row in tracks:
        net = net_canon.get(row["net"].strip().upper(), row["net"].strip())
        layer = _canonical_layer(row["layer"])
        if layer not in LAYER_TO_METAL_NUM:
            continue
        width = float(row["width_um"])
        sx, sy = float(row["start_x_um"]), float(row["start_y_um"])
        ex, ey = float(row["end_x_um"]), float(row["end_y_um"])
        kind = row["kind"].strip().lower()
        if kind == "arc" and row["center_x_um"]:
            cx, cy = float(row["center_x_um"]), float(row["center_y_um"])
            cw = row["clockwise"].strip().lower() in ("t", "true", "1")
            pts = _discretize_arc(sx, sy, ex, ey, cx, cy, cw)
        else:
            pts = [(sx, sy), (ex, ey)]

        for p0, p1 in zip(pts, pts[1:]):
            seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            if seg_len < 1e-6:
                continue
            wirelength_um += seg_len
            used_layers.add(layer)
            segments_by_net[net].append({"layer": layer, "width": width, "p0": p0, "p1": p1})

    vias_by_net: dict[str, list[tuple[str, int, int, str]]] = defaultdict(list)
    seen_via_keys: set[tuple[str, int, int, int]] = set()
    via_points_by_net: dict[str, list[tuple[float, float, set[int]]]] = defaultdict(list)

    for row in vias:
        net_raw = row["net"].strip()
        if not net_raw or net_raw.upper() in ("VSS", "VCCIO"):
            continue
        net = net_canon.get(net_raw.upper(), net_raw)
        x = float(row["x_um"])
        y = float(row["y_um"])
        l0_name = _canonical_layer(row["first_layer"])
        l1_name = _canonical_layer(row["last_layer"])
        m0 = LAYER_TO_METAL_NUM.get(l0_name)
        m1 = LAYER_TO_METAL_NUM.get(l1_name)
        if m0 is None or m1 is None:
            continue
        lo, hi = min(m0, m1), max(m0, m1)
        ix, iy = round(x * DEF_SCALE), round(y * DEF_SCALE)
        via_points_by_net[net].append((x, y, set(range(lo, hi + 1))))
        for k in range(lo, hi):
            key = (net, k, ix, iy)
            if key in seen_via_keys:
                continue
            seen_via_keys.add(key)
            vias_by_net[net].append((f"M{k + 1}", ix, iy, f"VIA{k}{k + 1}"))

    routed_nets = 0
    unconnected_nets: list[str] = []
    txt_rows: list[str] = []
    xt_critical_nets = [n for n in model["nets"] if n["route_class"] == "xt_critical"]

    def _cluster_nodes(pts: list[tuple[int, float, float]], tol: float = 0.05) -> list[tuple[int, float, float]]:
        nodes: list[tuple[int, float, float]] = []
        for m, x, y in pts:
            if not any(nm == m and math.hypot(nx - x, ny - y) <= tol for nm, nx, ny in nodes):
                nodes.append((m, x, y))
        return nodes

    def _find_node(nodes: list[tuple[int, float, float]], m: int, x: float, y: float, tol: float = 0.05) -> int | None:
        for idx, (nm, nx, ny) in enumerate(nodes):
            if nm == m and math.hypot(nx - x, ny - y) <= tol:
                return idx
        return None

    for net in model["nets"]:
        nname = net["net"]
        ax, ay = net["a_xy_um"]
        bx, by = net["b_xy_um"]
        segs = segments_by_net.get(nname, [])
        if segs:
            raw_pts: list[tuple[int, float, float]] = [(1, ax, ay), (1, bx, by)]
            for seg in segs:
                m = LAYER_TO_METAL_NUM[seg["layer"]]
                raw_pts.append((m, seg["p0"][0], seg["p0"][1]))
                raw_pts.append((m, seg["p1"][0], seg["p1"][1]))
            for vx, vy, mset in via_points_by_net.get(nname, []):
                for m in mset:
                    raw_pts.append((m, vx, vy))
            nodes = _cluster_nodes(raw_pts)
            parent = list(range(len(nodes)))

            def find(u: int) -> int:
                while parent[u] != u:
                    parent[u] = parent[parent[u]]
                    u = parent[u]
                return u

            def union(u: int | None, v: int | None) -> None:
                if u is None or v is None:
                    return
                ru, rv = find(u), find(v)
                if ru != rv:
                    parent[ru] = rv

            for seg in segs:
                m = LAYER_TO_METAL_NUM[seg["layer"]]
                u = _find_node(nodes, m, seg["p0"][0], seg["p0"][1])
                v = _find_node(nodes, m, seg["p1"][0], seg["p1"][1])
                union(u, v)

            for vx, vy, mset in via_points_by_net.get(nname, []):
                sorted_m = sorted(mset)
                for m0, m1 in zip(sorted_m, sorted_m[1:]):
                    union(_find_node(nodes, m0, vx, vy), _find_node(nodes, m1, vx, vy))

            start_idxs = [i for i, (_m, x, y) in enumerate(nodes) if math.hypot(x - ax, y - ay) <= 0.05]
            end_idxs = [i for i, (_m, x, y) in enumerate(nodes) if math.hypot(x - bx, y - by) <= 0.05]
            connected = any(find(su) == find(eu) for su in start_idxs for eu in end_idxs)
            if connected:
                routed_nets += 1
            else:
                unconnected_nets.append(nname)
        else:
            unconnected_nets.append(nname)

    bw_dbu = round(model["board"]["width_um"] * DEF_SCALE)
    bh_dbu = round(model["board"]["height_um"] * DEF_SCALE)
    def_lines = [
        "VERSION 5.8 ;",
        'DIVIDERCHAR "/" ;',
        'BUSBITCHARS "[]" ;',
        "DESIGN DummyTopCell ;",
        f"UNITS DISTANCE MICRONS {DEF_SCALE} ;",
        "",
        "PROPERTYDEFINITIONS",
        "  NET CGR_ROUTE_CLASS STRING ;",
        "END PROPERTYDEFINITIONS",
        "",
        f"DIEAREA ( 0 0 ) ( {bw_dbu} {bh_dbu} ) ;",
        "",
        "VIAS 0 ;",
        "END VIAS",
        "",
        f"COMPONENTS {len(model['instances'])} ;",
    ]
    for inst in model["instances"]:
        px = round(inst["x_um"] * DEF_SCALE)
        py = round(inst["y_um"] * DEF_SCALE)
        def_lines.append(f"- {inst['component']} {inst['ref']}")
        def_lines.append(f"  + FIXED ( {px} {py} ) {inst['orientation']} ;")
    def_lines.extend(["END COMPONENTS", "", f"NETS {len(model['nets'])} ;", ""])

    for net in model["nets"]:
        nname = net["net"]
        def_lines.append(f"- {nname}")
        def_lines.append(f"  ( {net['a_comp']} {net['a_pin']} )")
        def_lines.append(f"  ( {net['b_comp']} {net['b_pin']} )")
        def_lines.append("  + USE SIGNAL")
        for seg in segments_by_net.get(nname, []):
            x0, y0 = round(seg["p0"][0] * DEF_SCALE), round(seg["p0"][1] * DEF_SCALE)
            x1, y1 = round(seg["p1"][0] * DEF_SCALE), round(seg["p1"][1] * DEF_SCALE)
            def_lines.append("  + ROUTED")
            def_lines.append(f"    {seg['layer']} ( {x0} {y0} ) ( {x1} {y1} )")
        for vlay, ix, iy, vname in vias_by_net.get(nname, []):
            def_lines.append(f"    NEW {vlay} ( {ix} {iy} ) {vname}")
        def_lines.append(f'  + PROPERTY CGR_ROUTE_CLASS "{net["route_class"]}"')
        def_lines.append("  ;")
        def_lines.append("")

    def_lines.extend(["END NETS", "END DESIGN", ""])
    out_def.parent.mkdir(parents=True, exist_ok=True)
    out_def.write_text("\n".join(def_lines), encoding="utf-8")

    for net in xt_critical_nets:
        nname = net["net"]
        ax, ay = net["a_xy_um"]
        bx, by = net["b_xy_um"]
        layers_a: set[int] = set()
        layers_b: set[int] = set()
        pt_a = (ax, ay)
        pt_b = (bx, by)
        for vx, vy, mset in via_points_by_net.get(nname, []):
            if math.hypot(vx - ax, vy - ay) <= 0.05:
                layers_a.update(m for m in mset if m in (2, 4, 6, 8))
                pt_a = (vx, vy)
            if math.hypot(vx - bx, vy - by) <= 0.05:
                layers_b.update(m for m in mset if m in (2, 4, 6, 8))
                pt_b = (vx, vy)
        common_even = sorted(layers_a & layers_b)
        if common_even:
            chosen_m = common_even[-1]
        else:
            seg_metals = sorted(
                {
                    LAYER_TO_METAL_NUM[s["layer"]]
                    for s in segments_by_net.get(nname, [])
                    if LAYER_TO_METAL_NUM[s["layer"]] in (2, 4, 6, 8)
                }
            )
            chosen_m = seg_metals[0] if seg_metals else 2
        txt_rows.append(f"{nname} M{chosen_m} {pt_a[0]:.4f} {pt_a[1]:.4f} {pt_b[0]:.4f} {pt_b[1]:.4f}")

    out_txt.parent.mkdir(parents=True, exist_ok=True)
    out_txt.write_text("\n".join([f"Nets {len(txt_rows)}", *txt_rows, ""]), encoding="utf-8")

    return {
        "case_name": model["case_name"],
        "row_id": model["row_id"],
        "total_nets": len(model["nets"]),
        "routed_nets": routed_nets,
        "unconnected_nets": unconnected_nets,
        "completion_rate": routed_nets / len(model["nets"]) if model["nets"] else 0.0,
        "wirelength_um": round(wirelength_um, 3),
        "used_layers": sorted(used_layers, key=lambda s: LAYER_TO_METAL_NUM[s]),
        "layer_count": len(used_layers),
        "via_count": sum(len(v) for v in vias_by_net.values()),
        "drc_count": len(drc_lines),
        "def_path": str(out_def),
        "txt_path": str(out_txt),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model_json", type=Path)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("out_def", type=Path)
    parser.add_argument("out_txt", type=Path)
    args = parser.parse_args()
    model = json.loads(args.model_json.read_text(encoding="utf-8"))
    summary = export_def_and_txt(model=model, run_dir=args.run_dir, out_def=args.out_def, out_txt=args.out_txt)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
