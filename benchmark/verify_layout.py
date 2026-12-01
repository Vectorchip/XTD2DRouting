#!/usr/bin/env python3
"""Independent geometric & connectivity verifier for 2.5D chiplet D2D routed DEFs.

Checks:
  1. Connectivity (all 2-pin nets routed & continuous; optional bump-endpoint match)
  2. Same-layer trace-to-trace spacing (>= 2 um edge-to-edge / 4 um centerline pitch)
  3. Same-layer trace-to-foreign-via clearance (>= 2 um edge-to-edge)
  4. 135-degree turn-style check (135 +/- 3 deg bends; straight within 8 deg)
  5. Same-layer inter-net shorts and intra-net self-crossings
  6. Coordinate bounds within DIEAREA

Reports wirelength (um), bend count, active routing layers, and routed/total nets.
Pure Python standard library (zero third-party dependencies).
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import re
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

BEND_ANGLE_TARGET_DEG = 135.0
BEND_ANGLE_TOL_DEG = 3.0
STRAIGHT_ANGLE_TOL_DEG = 8.0
DEFAULT_TRACE_WIDTH_UM = 2.0
DEFAULT_SPACING_UM = 2.0
DEFAULT_VIA_DIAMETER_UM = 11.0
DEFAULT_ENDPOINT_TOL_UM = 0.5


# ---------------------------------------------------------------------------
# LEF / DEF parsers
# ---------------------------------------------------------------------------

def _layer_number(layer: str) -> Optional[int]:
    m = re.match(r"^[mM](\d+)$", str(layer).strip())
    return int(m.group(1)) if m else None


def _infer_via_metal_layers(via_name: str, to_layer: str) -> List[str]:
    """Infer metal layers covered by a via master name (e.g. VIA12 -> [M1, M2])."""
    m = re.match(r"^VIA(\d)(\d)$", str(via_name).strip(), re.IGNORECASE)
    if m:
        return [f"M{m.group(1)}", f"M{m.group(2)}"]
    idx = _layer_number(to_layer)
    if idx is None:
        return []
    if idx % 2 == 1:
        out = []
        if idx - 1 >= 1:
            out.append(f"M{idx - 1}")
        out.append(f"M{idx + 1}")
        return out
    return [f"M{idx}"]


def resolve_tech_lef_from_tcl(tcl_path: Optional[Path]) -> Optional[Path]:
    if tcl_path is None or not tcl_path.is_file():
        return None
    read_lef_re = re.compile(r"^\s*read_lef\s+(.+?)\s*$")
    for raw_line in tcl_path.read_text(encoding="utf-8", errors="ignore").splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue
        m = read_lef_re.match(line)
        if not m:
            continue
        value = m.group(1).strip().strip("'\"")
        if not value:
            continue
        path = Path(value)
        if not path.is_absolute():
            path = (tcl_path.parent / path).resolve()
        return path
    return None


def parse_tech_lef(lef_path: Optional[Path]) -> Dict[str, Any]:
    """Extract DBU, routing layer width/spacing, and via master layer dimensions from tech LEF."""
    if lef_path is None or not lef_path.is_file():
        return {"dbu_per_micron": 4000, "routing_layers": {}, "via_masters": {}}

    dbu_per_micron = 4000
    routing_layers: Dict[str, Dict[str, int]] = {}
    via_raw_boxes: Dict[str, Dict[str, List[float]]] = {}

    current_layer = ""
    current_type = ""
    current_via = ""
    current_via_layer = ""

    dbu_re = re.compile(r"^\s*DATABASE\s+MICRONS\s+(\d+)\s*;")
    layer_start_re = re.compile(r"^\s*LAYER\s+(\S+)\s*$")
    via_layer_re = re.compile(r"^\s*LAYER\s+(\S+)\s*;")
    type_re = re.compile(r"^\s*TYPE\s+(\S+)\s*;")
    width_re = re.compile(r"^\s*WIDTH\s+(-?\d+(?:\.\d+)?)\s*;")
    spacing_re = re.compile(r"^\s*SPACING\s+(-?\d+(?:\.\d+)?)\s*;")
    via_start_re = re.compile(r"^\s*VIA\s+(\S+)")
    rect_re = re.compile(
        r"^\s*RECT\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s*;"
    )
    polygon_re = re.compile(r"^\s*POLYGON\s+(.+?)\s*;")
    end_re = re.compile(r"^\s*END\s+(\S+)\s*$")

    def _update_box(via_name: str, layer_name: str, xs: List[float], ys: List[float]) -> None:
        if not xs or not ys:
            return
        entry = via_raw_boxes.setdefault(via_name, {})
        box = entry.setdefault(layer_name, [float("inf"), float("inf"), float("-inf"), float("-inf")])
        box[0] = min(box[0], min(xs))
        box[1] = min(box[1], min(ys))
        box[2] = max(box[2], max(xs))
        box[3] = max(box[3], max(ys))

    with lef_path.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            m_dbu = dbu_re.search(line)
            if m_dbu:
                dbu_per_micron = int(m_dbu.group(1))
                continue

            if current_via:
                m_end = end_re.match(line.strip())
                if m_end and m_end.group(1) == current_via:
                    current_via = ""
                    current_via_layer = ""
                    continue
                m_vl = via_layer_re.match(line)
                if m_vl:
                    current_via_layer = m_vl.group(1)
                    continue
                if current_via_layer:
                    m_rect = rect_re.match(line)
                    if m_rect:
                        _update_box(
                            current_via,
                            current_via_layer,
                            [float(m_rect.group(1)), float(m_rect.group(3))],
                            [float(m_rect.group(2)), float(m_rect.group(4))],
                        )
                        continue
                    m_poly = polygon_re.match(line)
                    if m_poly:
                        coords = [float(tok) for tok in m_poly.group(1).split()]
                        if len(coords) >= 4 and len(coords) % 2 == 0:
                            _update_box(current_via, current_via_layer, coords[0::2], coords[1::2])
                continue

            m_via = via_start_re.match(line)
            if m_via:
                current_via = m_via.group(1)
                current_via_layer = ""
                continue

            if current_layer:
                m_end = end_re.match(line.strip())
                if m_end and m_end.group(1) == current_layer:
                    current_layer = ""
                    current_type = ""
                    continue
                m_type = type_re.match(line)
                if m_type:
                    current_type = m_type.group(1).upper()
                    if current_type == "ROUTING":
                        routing_layers.setdefault(current_layer, {})
                    continue
                if current_type == "ROUTING":
                    m_w = width_re.match(line)
                    if m_w:
                        routing_layers.setdefault(current_layer, {})["width_dbu"] = int(
                            round(float(m_w.group(1)) * dbu_per_micron)
                        )
                        continue
                    m_s = spacing_re.match(line)
                    if m_s:
                        routing_layers.setdefault(current_layer, {})["spacing_dbu"] = int(
                            round(float(m_s.group(1)) * dbu_per_micron)
                        )
                continue

            m_layer = layer_start_re.match(line)
            if m_layer:
                current_layer = m_layer.group(1)
                current_type = ""

    via_masters: Dict[str, Any] = {}
    for via_name, layer_boxes in via_raw_boxes.items():
        layers: Dict[str, int] = {}
        max_dim = 0
        for layer_name, box in layer_boxes.items():
            w_dbu = int(round(max(0.0, box[2] - box[0]) * dbu_per_micron))
            h_dbu = int(round(max(0.0, box[3] - box[1]) * dbu_per_micron))
            dim = max(w_dbu, h_dbu)
            layers[layer_name] = dim
            max_dim = max(max_dim, dim)
        via_masters[via_name] = {"layers": layers, "max_dim_dbu": max_dim}

    return {
        "dbu_per_micron": dbu_per_micron,
        "routing_layers": routing_layers,
        "via_masters": via_masters,
    }


def parse_def_geometry(def_path: Path, tech_info: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    dbu_per_micron = 4000
    diearea: Optional[Tuple[int, int, int, int]] = None
    declared_nets = 0
    current_net = ""
    net_pin_count: Dict[str, int] = {}
    net_connections: Dict[str, List[Dict[str, str]]] = defaultdict(list)
    segments: List[Dict[str, Any]] = []
    vias: List[Dict[str, Any]] = []

    units_re = re.compile(r"^\s*UNITS\s+DISTANCE\s+MICRONS\s+(\d+)\s*;")
    diearea_re = re.compile(
        r"^\s*DIEAREA\s*\(\s*(-?\d+)\s+(-?\d+)\s*\)\s*\(\s*(-?\d+)\s+(-?\d+)\s*\)\s*;"
    )
    nets_decl_re = re.compile(r"^\s*NETS\s+(\d+)\s*;")
    net_start_re = re.compile(r"^\s*-\s+(\S+)")
    pin_conn_re = re.compile(r"^\s*\(\s*(\S+)\s+(\S+)\s*\)\s*$")
    seg_re = re.compile(
        r"\b([A-Za-z][A-Za-z0-9_]*)\s*\(\s*(-?\d+)\s+(-?\d+)\s*\)\s*\(\s*(-?\d+)\s+(-?\d+)\s*\)"
    )
    via_re = re.compile(r"^\s*NEW\s+([A-Za-z][A-Za-z0-9_]*)\s*\(\s*(-?\d+)\s+(-?\d+)\s*\)\s*(\S+)")

    via_masters = (tech_info or {}).get("via_masters", {})
    in_nets = False

    with def_path.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if not in_nets:
                mu = units_re.search(line)
                if mu:
                    dbu_per_micron = int(mu.group(1))
                    continue
                if diearea is None:
                    md = diearea_re.search(line)
                    if md:
                        diearea = (int(md.group(1)), int(md.group(2)), int(md.group(3)), int(md.group(4)))
                        continue
                mdecl = nets_decl_re.search(line)
                if mdecl:
                    in_nets = True
                    declared_nets = int(mdecl.group(1))
                continue

            if line.strip().startswith("END NETS"):
                break

            mnet = net_start_re.search(line)
            if mnet:
                current_net = mnet.group(1)
                net_pin_count.setdefault(current_net, 0)
                continue

            if not current_net:
                continue

            mpin = pin_conn_re.search(line)
            if mpin:
                net_pin_count[current_net] = net_pin_count.get(current_net, 0) + 1
                net_connections[current_net].append({"inst": mpin.group(1), "pin": mpin.group(2)})
                continue

            mseg = seg_re.search(line)
            if mseg:
                segments.append(
                    {
                        "net": current_net,
                        "layer": mseg.group(1),
                        "x1": int(mseg.group(2)),
                        "y1": int(mseg.group(3)),
                        "x2": int(mseg.group(4)),
                        "y2": int(mseg.group(5)),
                    }
                )
                continue

            mvia = via_re.search(line)
            if mvia:
                to_layer = mvia.group(1)
                via_name = mvia.group(4)
                master = via_masters.get(via_name, {})
                master_layers: Dict[str, int] = master.get("layers", {}) if isinstance(master, dict) else {}
                if master_layers:
                    routing_layers = [ly for ly in master_layers if _layer_number(ly) is not None]
                else:
                    routing_layers = _infer_via_metal_layers(via_name, to_layer)
                vias.append(
                    {
                        "net": current_net,
                        "layer": to_layer,
                        "x": int(mvia.group(2)),
                        "y": int(mvia.group(3)),
                        "via_name": via_name,
                        "routing_layers": routing_layers,
                        "via_size_dbu": int(master.get("max_dim_dbu", 0) or 0),
                        "routing_layer_sizes_dbu": {
                            ly: int(master_layers.get(ly, 0) or 0) for ly in routing_layers
                        },
                    }
                )

    return {
        "dbu_per_micron": dbu_per_micron,
        "diearea": diearea,
        "declared_nets": declared_nets,
        "net_pin_count": net_pin_count,
        "net_connections": dict(net_connections),
        "segments": segments,
        "vias": vias,
    }


# ---------------------------------------------------------------------------
# Geometry primitives & checks
# ---------------------------------------------------------------------------

def _is_point_in_die(pt: Tuple[int, int], diearea: Optional[Tuple[int, int, int, int]]) -> bool:
    if diearea is None:
        return True
    x, y = pt
    return diearea[0] <= x <= diearea[2] and diearea[1] <= y <= diearea[3]


def _vector_angle_deg(v1: Tuple[int, int], v2: Tuple[int, int]) -> float:
    n1 = math.hypot(v1[0], v1[1])
    n2 = math.hypot(v2[0], v2[1])
    if n1 == 0.0 or n2 == 0.0:
        return 0.0
    cos_val = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)))
    return math.degrees(math.acos(cos_val))


def _connected_components(adj: Dict[Tuple[str, int, int], Set[Tuple[str, int, int]]]) -> int:
    visited: Set[Tuple[str, int, int]] = set()
    comps = 0
    for node in adj:
        if node in visited:
            continue
        comps += 1
        stack = [node]
        visited.add(node)
        while stack:
            cur = stack.pop()
            for nxt in adj.get(cur, ()):
                if nxt not in visited:
                    visited.add(nxt)
                    stack.append(nxt)
    return comps


def _orient(ax: int, ay: int, bx: int, by: int, cx: int, cy: int) -> int:
    cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    if cross > 0:
        return 1
    if cross < 0:
        return -1
    return 0


def _on_segment(ax: int, ay: int, bx: int, by: int, px: int, py: int) -> bool:
    if _orient(ax, ay, bx, by, px, py) != 0:
        return False
    return min(ax, bx) <= px <= max(ax, bx) and min(ay, by) <= py <= max(ay, by)


def _segment_intersection_type(a: Dict[str, Any], b: Dict[str, Any]) -> Optional[str]:
    ax1, ay1, ax2, ay2 = a["x1"], a["y1"], a["x2"], a["y2"]
    bx1, by1, bx2, by2 = b["x1"], b["y1"], b["x2"], b["y2"]
    o1 = _orient(ax1, ay1, ax2, ay2, bx1, by1)
    o2 = _orient(ax1, ay1, ax2, ay2, bx2, by2)
    o3 = _orient(bx1, by1, bx2, by2, ax1, ay1)
    o4 = _orient(bx1, by1, bx2, by2, ax2, ay2)

    if o1 * o2 < 0 and o3 * o4 < 0:
        return "cross_generic"

    touch = (
        (o1 == 0 and _on_segment(ax1, ay1, ax2, ay2, bx1, by1))
        or (o2 == 0 and _on_segment(ax1, ay1, ax2, ay2, bx2, by2))
        or (o3 == 0 and _on_segment(bx1, by1, bx2, by2, ax1, ay1))
        or (o4 == 0 and _on_segment(bx1, by1, bx2, by2, ax2, ay2))
    )
    if not touch:
        return None
    if o1 == 0 and o2 == 0 and o3 == 0 and o4 == 0:
        return "overlap_collinear"
    return "touch_endpoint_or_tjunction"


def _segment_distance(
    a1: Tuple[float, float],
    a2: Tuple[float, float],
    b1: Tuple[float, float],
    b2: Tuple[float, float],
) -> float:
    ux, uy = a2[0] - a1[0], a2[1] - a1[1]
    vx, vy = b2[0] - b1[0], b2[1] - b1[1]
    w0x, w0y = a1[0] - b1[0], a1[1] - b1[1]
    a = ux * ux + uy * uy
    b = ux * vx + uy * vy
    c = vx * vx + vy * vy
    d = ux * w0x + uy * w0y
    e = vx * w0x + vy * w0y
    denom = a * c - b * b

    if a == 0.0 and c == 0.0:
        return math.hypot(a1[0] - b1[0], a1[1] - b1[1])
    if a == 0.0:
        t = max(0.0, min(1.0, e / c if c else 0.0))
        return math.hypot(a1[0] - (b1[0] + vx * t), a1[1] - (b1[1] + vy * t))
    if c == 0.0:
        s = max(0.0, min(1.0, -d / a if a else 0.0))
        return math.hypot((a1[0] + ux * s) - b1[0], (a1[1] + uy * s) - b1[1])

    if abs(denom) < 1e-9:
        s = 0.0
        t = max(0.0, min(1.0, e / c if c else 0.0))
    else:
        s = max(0.0, min(1.0, (b * e - c * d) / denom))
        t = max(0.0, min(1.0, (a * e - b * d) / denom))

    pax, pay = a1[0] + ux * s, a1[1] + uy * s
    pbx, pby = b1[0] + vx * t, b1[1] + vy * t

    if denom != 0.0:
        for _ in range(2):
            t = max(0.0, min(1.0, ((pax - b1[0]) * vx + (pay - b1[1]) * vy) / c))
            pbx, pby = b1[0] + vx * t, b1[1] + vy * t
            s = max(0.0, min(1.0, ((pbx - a1[0]) * ux + (pby - a1[1]) * uy) / a))
            pax, pay = a1[0] + ux * s, a1[1] + uy * s

    return math.hypot(pax - pbx, pay - pby)


def _point_segment_distance(
    pt: Tuple[float, float], start: Tuple[float, float], end: Tuple[float, float]
) -> float:
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    if dx == 0.0 and dy == 0.0:
        return math.hypot(pt[0] - start[0], pt[1] - start[1])
    t = max(0.0, min(1.0, ((pt[0] - start[0]) * dx + (pt[1] - start[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(pt[0] - (start[0] + t * dx), pt[1] - (start[1] + t * dy))


def check_connectivity(
    segments: List[Dict[str, Any]],
    vias: List[Dict[str, Any]],
    net_pin_count: Dict[str, int],
    *,
    dbu_per_micron: int = 4000,
    expected_endpoints_um: Optional[Dict[str, Tuple[Tuple[float, float], Tuple[float, float]]]] = None,
    endpoint_tol_um: float = DEFAULT_ENDPOINT_TOL_UM,
) -> Dict[str, Any]:
    segs_by_net: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    vias_by_net: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    for s in segments:
        segs_by_net[s["net"]].append(s)
    for v in vias:
        vias_by_net[v["net"]].append(v)

    total_two_pin = 0
    routed_nets = 0
    disconnected: List[Dict[str, Any]] = []

    for net, pin_cnt in net_pin_count.items():
        if pin_cnt < 2:
            continue
        total_two_pin += 1
        net_segs = segs_by_net.get(net, [])
        net_vias = vias_by_net.get(net, [])
        if not net_segs:
            disconnected.append({"net": net, "reason": "no_route_segments"})
            continue

        adj: Dict[Tuple[str, int, int], Set[Tuple[str, int, int]]] = defaultdict(set)
        coord_layers: Dict[Tuple[int, int], Set[str]] = defaultdict(set)
        via_coords: Set[Tuple[int, int]] = set()
        all_coords_xy: Set[Tuple[int, int]] = set()

        for s in net_segs:
            n1 = (s["layer"], s["x1"], s["y1"])
            n2 = (s["layer"], s["x2"], s["y2"])
            coord_layers[(s["x1"], s["y1"])].add(s["layer"])
            coord_layers[(s["x2"], s["y2"])].add(s["layer"])
            all_coords_xy.add((s["x1"], s["y1"]))
            all_coords_xy.add((s["x2"], s["y2"]))
            adj.setdefault(n1, set())
            adj.setdefault(n2, set())
            if n1 != n2:
                adj[n1].add(n2)
                adj[n2].add(n1)

        for v in net_vias:
            coord = (v["x"], v["y"])
            via_coords.add(coord)
            all_coords_xy.add(coord)
            for ly in set([v["layer"], *v.get("routing_layers", [])]):
                coord_layers[coord].add(ly)
                adj.setdefault((ly, v["x"], v["y"]), set())

        for coord in via_coords:
            layers = sorted(coord_layers.get(coord, ()))
            if len(layers) < 2:
                continue
            nodes = [(ly, coord[0], coord[1]) for ly in layers]
            for i in range(len(nodes)):
                for j in range(i + 1, len(nodes)):
                    adj[nodes[i]].add(nodes[j])
                    adj[nodes[j]].add(nodes[i])

        comps = _connected_components(adj) if adj else 0
        if comps != 1:
            disconnected.append({"net": net, "reason": f"multi_components={comps}"})
            continue

        if expected_endpoints_um and net in expected_endpoints_um:
            ep_a, ep_b = expected_endpoints_um[net]
            min_a = min(
                math.hypot(x / dbu_per_micron - ep_a[0], y / dbu_per_micron - ep_a[1])
                for x, y in all_coords_xy
            )
            min_b = min(
                math.hypot(x / dbu_per_micron - ep_b[0], y / dbu_per_micron - ep_b[1])
                for x, y in all_coords_xy
            )
            if min_a > endpoint_tol_um or min_b > endpoint_tol_um:
                disconnected.append(
                    {
                        "net": net,
                        "reason": f"pin_endpoint_mismatch(err_a={min_a:.3f}um,err_b={min_b:.3f}um)",
                    }
                )
                continue

        routed_nets += 1

    return {
        "pass": len(disconnected) == 0,
        "routed_nets": routed_nets,
        "total_nets": total_two_pin,
        "unrouted_count": len(disconnected),
        "disconnected_sample": disconnected[:20],
    }


def check_bend_135(segments: List[Dict[str, Any]]) -> Dict[str, Any]:
    vectors: Dict[Tuple[str, str, int, int], List[Tuple[int, int]]] = defaultdict(list)
    for s in segments:
        dx = s["x2"] - s["x1"]
        dy = s["y2"] - s["y1"]
        if dx == 0 and dy == 0:
            continue
        vectors[(s["net"], s["layer"], s["x1"], s["y1"])].append((dx, dy))
        vectors[(s["net"], s["layer"], s["x2"], s["y2"])].append((-dx, -dy))

    bend_count = 0
    violations: List[Dict[str, Any]] = []
    for key, vecs in vectors.items():
        if len(vecs) != 2:
            continue
        ang = _vector_angle_deg(vecs[0], vecs[1])
        if abs(ang - 180.0) <= STRAIGHT_ANGLE_TOL_DEG:
            continue
        bend_count += 1
        if abs(ang - BEND_ANGLE_TARGET_DEG) <= BEND_ANGLE_TOL_DEG:
            continue
        violations.append(
            {
                "net": key[0],
                "layer": key[1],
                "x": key[2],
                "y": key[3],
                "angle_deg": round(ang, 3),
            }
        )

    return {
        "pass": len(violations) == 0,
        "bend_count": bend_count,
        "violation_count": len(violations),
        "sample": violations[:20],
    }


def check_self_crossings(segments: List[Dict[str, Any]]) -> Dict[str, Any]:
    segs_by_net_layer: Dict[Tuple[str, str], List[Dict[str, Any]]] = defaultdict(list)
    for s in segments:
        if s["x1"] == s["x2"] and s["y1"] == s["y2"]:
            continue
        segs_by_net_layer[(s["net"], s["layer"])].append(s)

    hits: List[Dict[str, Any]] = []
    for (net, layer), net_segs in segs_by_net_layer.items():
        n = len(net_segs)
        for i in range(n):
            a = net_segs[i]
            for j in range(i + 1, n):
                if j == i + 1 or (i == 0 and j == n - 1):
                    continue
                b = net_segs[j]
                hit_type = _segment_intersection_type(a, b)
                if not hit_type:
                    continue
                if hit_type == "touch_endpoint_or_tjunction":
                    shared = {(a["x1"], a["y1"]), (a["x2"], a["y2"])}.intersection(
                        {(b["x1"], b["y1"]), (b["x2"], b["y2"])}
                    )
                    if shared:
                        continue
                hits.append({"type": hit_type, "net": net, "layer": layer})

    return {"pass": len(hits) == 0, "count": len(hits), "sample": hits[:20]}


def check_coordinate_bounds(
    segments: List[Dict[str, Any]],
    vias: List[Dict[str, Any]],
    diearea: Optional[Tuple[int, int, int, int]],
) -> Dict[str, Any]:
    out: List[Dict[str, Any]] = []
    for s in segments:
        if not _is_point_in_die((s["x1"], s["y1"]), diearea):
            out.append({"net": s["net"], "layer": s["layer"], "point": [s["x1"], s["y1"]]})
        if not _is_point_in_die((s["x2"], s["y2"]), diearea):
            out.append({"net": s["net"], "layer": s["layer"], "point": [s["x2"], s["y2"]]})
    for v in vias:
        if not _is_point_in_die((v["x"], v["y"]), diearea):
            out.append({"net": v["net"], "layer": v["layer"], "point": [v["x"], v["y"]], "via": v["via_name"]})
    return {"pass": len(out) == 0, "count": len(out), "sample": out[:20]}


def check_spacing_and_via_clearance(
    segments: List[Dict[str, Any]],
    vias: List[Dict[str, Any]],
    *,
    dbu_per_micron: int,
    routing_layer_rules: Dict[str, Dict[str, int]],
    default_width_um: float = DEFAULT_TRACE_WIDTH_UM,
    default_spacing_um: float = DEFAULT_SPACING_UM,
    default_via_diameter_um: float = DEFAULT_VIA_DIAMETER_UM,
) -> Dict[str, Any]:
    default_w_dbu = int(round(default_width_um * dbu_per_micron))
    default_s_dbu = int(round(default_spacing_um * dbu_per_micron))
    default_via_dbu = int(round(default_via_diameter_um * dbu_per_micron))

    segs_by_layer: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    for s in segments:
        if s["x1"] == s["x2"] and s["y1"] == s["y2"]:
            continue
        layer = s["layer"]
        w_dbu = int((routing_layer_rules.get(layer) or {}).get("width_dbu", 0) or default_w_dbu)
        segs_by_layer[layer].append(
            {
                **s,
                "width_dbu": w_dbu,
                "min_x": min(s["x1"], s["x2"]),
                "max_x": max(s["x1"], s["x2"]),
                "min_y": min(s["y1"], s["y2"]),
                "max_y": max(s["y1"], s["y2"]),
            }
        )

    vias_by_layer: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    seen_via_key: Set[Tuple[str, str, int, int]] = set()
    for v in vias:
        for ly in v.get("routing_layers", ()):
            size_dbu = int(
                (v.get("routing_layer_sizes_dbu") or {}).get(ly, 0)
                or v.get("via_size_dbu", 0)
                or default_via_dbu
            )
            key = (ly, v["net"], v["x"], v["y"])
            if key in seen_via_key:
                continue
            seen_via_key.add(key)
            vias_by_layer[ly].append(
                {
                    "net": v["net"],
                    "x": v["x"],
                    "y": v["y"],
                    "via_name": v["via_name"],
                    "size_dbu": size_dbu,
                }
            )

    spacing_violations: List[Dict[str, Any]] = []
    via_violations: List[Dict[str, Any]] = []
    short_violations: List[Dict[str, Any]] = []

    for layer, layer_segs in sorted(segs_by_layer.items()):
        spacing_dbu = int((routing_layer_rules.get(layer) or {}).get("spacing_dbu", 0) or default_s_dbu)
        n = len(layer_segs)
        for i in range(n):
            a = layer_segs[i]
            wa = a["width_dbu"]
            for j in range(i + 1, n):
                b = layer_segs[j]
                if a["net"] == b["net"]:
                    continue
                wb = b["width_dbu"]
                thresh = spacing_dbu + 0.5 * (wa + wb)
                if (
                    a["max_x"] + thresh < b["min_x"]
                    or b["max_x"] + thresh < a["min_x"]
                    or a["max_y"] + thresh < b["min_y"]
                    or b["max_y"] + thresh < a["min_y"]
                ):
                    continue
                dist = _segment_distance(
                    (float(a["x1"]), float(a["y1"])),
                    (float(a["x2"]), float(a["y2"])),
                    (float(b["x1"]), float(b["y1"])),
                    (float(b["x2"]), float(b["y2"])),
                )
                if dist <= 1e-6:
                    short_violations.append(
                        {
                            "layer": layer,
                            "net_a": a["net"],
                            "net_b": b["net"],
                        }
                    )
                gap_dbu = max(0.0, dist - 0.5 * (wa + wb))
                if gap_dbu + 1e-6 < float(spacing_dbu):
                    spacing_violations.append(
                        {
                            "layer": layer,
                            "net_a": a["net"],
                            "net_b": b["net"],
                            "gap_um": round(gap_dbu / dbu_per_micron, 4),
                            "required_um": round(spacing_dbu / dbu_per_micron, 4),
                        }
                    )

        layer_vias = vias_by_layer.get(layer, [])
        for s in layer_segs:
            w = s["width_dbu"]
            for v in layer_vias:
                if s["net"] == v["net"]:
                    continue
                via_d = v["size_dbu"]
                thresh = spacing_dbu + 0.5 * (w + via_d)
                vx, vy = v["x"], v["y"]
                if (
                    vx + thresh < s["min_x"]
                    or vx - thresh > s["max_x"]
                    or vy + thresh < s["min_y"]
                    or vy - thresh > s["max_y"]
                ):
                    continue
                dist = _point_segment_distance(
                    (float(vx), float(vy)),
                    (float(s["x1"]), float(s["y1"])),
                    (float(s["x2"]), float(s["y2"])),
                )
                gap_dbu = max(0.0, dist - 0.5 * (w + via_d))
                if gap_dbu + 1e-6 < float(spacing_dbu):
                    via_violations.append(
                        {
                            "layer": layer,
                            "net": s["net"],
                            "via_net": v["net"],
                            "gap_um": round(gap_dbu / dbu_per_micron, 4),
                            "required_um": round(spacing_dbu / dbu_per_micron, 4),
                        }
                    )

    return {
        "trace_spacing": {
            "pass": len(spacing_violations) == 0,
            "count": len(spacing_violations),
            "sample": spacing_violations[:20],
        },
        "via_clearance": {
            "pass": len(via_violations) == 0,
            "count": len(via_violations),
            "sample": via_violations[:20],
        },
        "shorts": {
            "pass": len(short_violations) == 0,
            "count": len(short_violations),
            "sample": short_violations[:20],
        },
    }


def verify_layout(
    def_path: Path,
    *,
    tech_lef_path: Optional[Path] = None,
    tcl_path: Optional[Path] = None,
    apd_model_path: Optional[Path] = None,
    default_width_um: float = DEFAULT_TRACE_WIDTH_UM,
    default_spacing_um: float = DEFAULT_SPACING_UM,
    default_via_diameter_um: float = DEFAULT_VIA_DIAMETER_UM,
) -> Dict[str, Any]:
    if not def_path.is_file():
        raise FileNotFoundError(f"Routed DEF not found: {def_path}")

    resolved_tech_lef = tech_lef_path or resolve_tech_lef_from_tcl(tcl_path)
    tech_info = parse_tech_lef(resolved_tech_lef)
    geo = parse_def_geometry(def_path, tech_info=tech_info)

    dbu = geo["dbu_per_micron"]
    segments = geo["segments"]
    vias = geo["vias"]

    expected_endpoints: Optional[Dict[str, Tuple[Tuple[float, float], Tuple[float, float]]]] = None
    if apd_model_path is not None and apd_model_path.is_file():
        model = json.loads(apd_model_path.read_text(encoding="utf-8"))
        expected_endpoints = {
            n["net"]: (
                (float(n["a_xy_um"][0]), float(n["a_xy_um"][1])),
                (float(n["b_xy_um"][0]), float(n["b_xy_um"][1])),
            )
            for n in model.get("nets", [])
        }
        if resolved_tech_lef is None:
            rules = model.get("rules", {})
            default_width_um = float(rules.get("width_um", default_width_um))
            default_spacing_um = float(rules.get("spacing_um", default_spacing_um))
            default_via_diameter_um = float(rules.get("via_diameter_um", default_via_diameter_um))

    wirelength_dbu = sum(math.hypot(s["x2"] - s["x1"], s["y2"] - s["y1"]) for s in segments)
    wirelength_um = wirelength_dbu / float(dbu)
    active_layers = sorted(
        {s["layer"] for s in segments},
        key=lambda ly: (_layer_number(ly) if _layer_number(ly) is not None else 999, ly),
    )

    connectivity = check_connectivity(
        segments,
        vias,
        geo["net_pin_count"],
        dbu_per_micron=dbu,
        expected_endpoints_um=expected_endpoints,
    )
    bend_135 = check_bend_135(segments)
    self_cross = check_self_crossings(segments)
    bounds = check_coordinate_bounds(segments, vias, geo["diearea"])
    spacing_res = check_spacing_and_via_clearance(
        segments,
        vias,
        dbu_per_micron=dbu,
        routing_layer_rules=tech_info.get("routing_layers", {}),
        default_width_um=default_width_um,
        default_spacing_um=default_spacing_um,
        default_via_diameter_um=default_via_diameter_um,
    )

    checks = {
        "connectivity": connectivity,
        "trace_spacing": spacing_res["trace_spacing"],
        "via_clearance": spacing_res["via_clearance"],
        "shorts": spacing_res["shorts"],
        "bend_135": bend_135,
        "self_crossing": self_cross,
        "coordinate_bounds": bounds,
    }
    overall_pass = all(bool(v["pass"]) for v in checks.values())

    return {
        "def_path": str(def_path),
        "tech_lef_path": str(resolved_tech_lef) if resolved_tech_lef else "",
        "overall_pass": overall_pass,
        "metrics": {
            "declared_nets": geo["declared_nets"],
            "routed_nets": connectivity["routed_nets"],
            "total_nets": connectivity["total_nets"],
            "wirelength_um": round(wirelength_um, 2),
            "segment_count": len(segments),
            "via_count": len(vias),
            "bend_count": bend_135["bend_count"],
            "active_layers": active_layers,
            "layer_count": len(active_layers),
        },
        "violation_summary": {
            "unrouted": connectivity["unrouted_count"],
            "trace_spacing": spacing_res["trace_spacing"]["count"],
            "via_clearance": spacing_res["via_clearance"]["count"],
            "shorts": spacing_res["shorts"]["count"],
            "bend_135": bend_135["violation_count"],
            "self_crossing": self_cross["count"],
            "out_of_bounds": bounds["count"],
        },
        "checks": checks,
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Verify connectivity, spacing, via clearance, and 135-deg geometry on a routed DEF."
    )
    parser.add_argument("def_file", type=Path, help="Path to routed DEF file")
    parser.add_argument("--tech-lef", type=Path, default=None, help="Path to tech LEF (optional)")
    parser.add_argument("--tcl", type=Path, default=None, help="Path to TCL script to resolve tech LEF (optional)")
    parser.add_argument("--apd-model", type=Path, default=None, help="Optional APD JSON model for bump endpoint verification")
    parser.add_argument("--via-diameter", type=float, default=DEFAULT_VIA_DIAMETER_UM, help="Fallback via diameter in um if no tech LEF")
    parser.add_argument("--json", dest="as_json", action="store_true", help="Print full JSON report")
    args = parser.parse_args(argv)

    result = verify_layout(
        args.def_file,
        tech_lef_path=args.tech_lef,
        tcl_path=args.tcl,
        apd_model_path=args.apd_model,
        default_via_diameter_um=args.via_diameter,
    )

    if args.as_json:
        print(json.dumps(result, indent=2))
    else:
        m = result["metrics"]
        v = result["violation_summary"]
        status = "PASS" if result["overall_pass"] else "FAIL"
        print(
            f"[{status}] {Path(result['def_path']).name} | "
            f"nets={m['routed_nets']}/{m['total_nets']} | "
            f"layers={m['layer_count']} ({','.join(m['active_layers'])}) | "
            f"WL={m['wirelength_um']:.1f} um | bends={m['bend_count']} | "
            f"violations(spacing={v['trace_spacing']}, via={v['via_clearance']}, "
            f"shorts={v['shorts']}, bend135={v['bend_135']}, self_cross={v['self_crossing']}, "
            f"unrouted={v['unrouted']}, oob={v['out_of_bounds']})"
        )
    return 0 if result["overall_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
