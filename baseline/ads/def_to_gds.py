"""Convert a routed DEF layout (<case>__gr.def) into flat GDSII + ADS layer map.

Matches the common G-S-G stripline stackup:
  - Active even signal layers: M2->m1 (GDS 40), M4->m2 (GDS 80), M6->m3 (GDS 120), M8->m4 (GDS 160)
  - Trace width: 2.0 um
  - Via diameter: 11.0 um (b01-b03, x32) or 7.0 um (b04-b06, x64)
  - GND antipad slot clearance: via_diameter + 2.0 um (+1 um radial clearance beyond via radius,
    matching slot_mode=True and shield_via_extra_um=2.0).
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import re
from typing import Any

import gdspy
import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_PROFILE_YAML = SCRIPT_DIR / "config" / "ads_layers_m9.yaml"


@dataclass
class LayerProfile:
    routing_layers: int = 9
    ads_layer_id_base: int = 39
    ads_layer_id_step: int = 2
    library_name: str = "MyLibrary_lib"
    routing_width_um: float = 2.0
    via_diameter_um: float = 11.0
    gds_routing_start: int = 20
    gds_routing_step: int = 20
    gds_interface_offset: int = 10
    gds_via_offset: int = 15
    slot_mode: bool = True
    shield_via_extra_um: float = 2.0
    ignore_odd_layers: bool = True

    def active_metal_numbers(self) -> list[int]:
        return [m for m in range(1, self.routing_layers + 1) if self.emit_metal_layer(m)]

    def routing_gds_layer(self, metal_number: int) -> int:
        return self.gds_routing_start + (metal_number - 1) * self.gds_routing_step

    def interface_gds_layer(self, bottom_metal_number: int) -> int:
        return self.routing_gds_layer(bottom_metal_number) + self.gds_interface_offset

    def via_gds_layer(self, bottom_metal_number: int) -> int:
        return self.routing_gds_layer(bottom_metal_number) + self.gds_via_offset

    def ads_routing_index(self, metal_number: int) -> int:
        active = self.active_metal_numbers()
        if metal_number not in active:
            raise ValueError(f"Metal layer M{metal_number} is not active in ADS mapping")
        return active.index(metal_number) + 1

    def ads_routing_name(self, metal_number: int) -> str:
        return f"m{self.ads_routing_index(metal_number)}"

    def ads_interface_name(self, bottom_metal_number: int) -> str:
        idx = self.ads_routing_index(bottom_metal_number)
        return f"gnd{idx}{idx + 1}"

    def ads_via_name(self, bottom_metal_number: int) -> str:
        idx = self.ads_routing_index(bottom_metal_number)
        return f"via{idx}{idx + 1}"

    def emit_metal_layer(self, metal_number: int) -> bool:
        return not (self.ignore_odd_layers and metal_number % 2 == 1)

    def emit_interface_layer(self, bottom_metal_number: int) -> bool:
        return not (self.ignore_odd_layers and bottom_metal_number % 2 == 1)

    def emit_via_layer(self, bottom_metal_number: int) -> bool:
        return not (self.ignore_odd_layers and bottom_metal_number % 2 == 1)

    def interface_clearance_diameter(self) -> float:
        if self.slot_mode:
            return max(self.via_diameter_um, self.via_diameter_um + self.shield_via_extra_um)
        return self.via_diameter_um


def metal_number_from_layer(layer_name: str) -> int:
    match = re.fullmatch(r"M(\d+)", layer_name.upper())
    if not match:
        raise ValueError(f"Unsupported routing layer name: {layer_name}")
    return int(match.group(1))


def via_metal_numbers(via_type: str) -> tuple[int, int]:
    digits = via_type.upper().removeprefix("VIA")
    for split in range(1, len(digits)):
        bottom = int(digits[:split])
        top = int(digits[split:])
        if top == bottom + 1:
            return bottom, top
    raise ValueError(f"Unsupported via name: {via_type}")


def _parse_route_body(body: str, scale: float) -> dict[str, Any] | None:
    parts = body.split()
    if not parts:
        return None
    layer_name = parts[0].upper()
    if not re.fullmatch(r"M\d+", layer_name):
        return None
    width = None
    coord_start_idx = 1
    if len(parts) > 1 and re.fullmatch(r"-?\d+", parts[1]):
        width = int(parts[1]) / scale
        coord_start_idx = 2
    coords: list[tuple[float, float]] = []
    idx = coord_start_idx
    while idx < len(parts):
        if parts[idx] == "(" and idx + 3 < len(parts) and parts[idx + 3] == ")":
            coords.append((int(parts[idx + 1]) / scale, int(parts[idx + 2]) / scale))
            idx += 4
            continue
        idx += 1
    if len(coords) < 2:
        return None
    return {"layer": layer_name, "points": coords, "width": width}


def _parse_via_line(line: str, scale: float) -> dict[str, Any] | None:
    match = re.search(
        r"NEW\s+(?P<layer>M\d+)\s+\(\s*(?P<x>-?\d+)\s+(?P<y>-?\d+)\s*\)\s+(?P<via>VIA\d+)",
        line,
    )
    if not match:
        return None
    data = match.groupdict()
    return {
        "layer": data["layer"],
        "via_type": data["via"].upper(),
        "point": (int(data["x"]) / scale, int(data["y"]) / scale),
    }


def parse_def_routes(def_path: Path) -> dict[str, Any]:
    text = def_path.read_text(encoding="utf-8")
    units_match = re.search(r"UNITS DISTANCE MICRONS (\d+)", text)
    scale = float(units_match.group(1)) if units_match else 1000.0

    nets: list[dict[str, Any]] = []
    current: dict[str, Any] | None = None
    in_nets = False
    pending_route = False
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if line.startswith("NETS "):
            in_nets = True
            current = None
            pending_route = False
            continue
        if line == "END NETS":
            if current:
                nets.append(current)
            break
        if not in_nets:
            continue
        if line.startswith("- "):
            if current:
                nets.append(current)
            current = {"name": line.split()[1], "segments": [], "vias": []}
            pending_route = False
            continue
        if current is None:
            continue
        if line == ";":
            nets.append(current)
            current = None
            pending_route = False
            continue
        if line.startswith("+ ROUTED"):
            route_data = _parse_route_body(line.removeprefix("+ ROUTED").strip(), scale)
            if route_data is not None:
                current["segments"].append(route_data)
                pending_route = False
            else:
                pending_route = True
            continue
        if pending_route:
            route_data = _parse_route_body(line, scale)
            if route_data is not None:
                current["segments"].append(route_data)
                pending_route = False
                continue
        if line.startswith("NEW "):
            via_data = _parse_via_line(line, scale)
            if via_data is not None:
                current["vias"].append(via_data)
                continue
            body = line.removeprefix("NEW").strip()
            if "VIA" not in body.upper():
                route_data = _parse_route_body(body, scale)
                if route_data is not None:
                    current["segments"].append(route_data)
                    pending_route = False
    return {"scale": scale, "nets": nets}


def _same_point(lhs: tuple[float, float], rhs: tuple[float, float], *, tol: float = 1e-9) -> bool:
    return abs(lhs[0] - rhs[0]) <= tol and abs(lhs[1] - rhs[1]) <= tol


def _merge_connected_segments(segments: list[dict[str, Any]], profile: LayerProfile) -> list[dict[str, Any]]:
    buckets: dict[tuple[str, float], list[list[tuple[float, float]]]] = {}
    for seg in segments:
        width_um = seg.get("width") if seg.get("width") is not None else profile.routing_width_um
        key = (seg["layer"], round(float(width_um), 9))
        buckets.setdefault(key, []).append(list(seg["points"]))

    merged: list[dict[str, Any]] = []
    for (layer_name, width_um), routes in buckets.items():
        processed = [False] * len(routes)
        for idx, route in enumerate(routes):
            if processed[idx]:
                continue
            current = route.copy()
            processed[idx] = True
            changed = True
            while changed:
                changed = False
                for r_idx, cand in enumerate(routes):
                    if processed[r_idx]:
                        continue
                    if _same_point(cand[0], current[0]):
                        current = list(reversed(cand[:-1])) + current
                    elif _same_point(cand[0], current[-1]):
                        current.extend(cand[1:])
                    elif _same_point(cand[-1], current[0]):
                        current = cand[:-1] + current
                    elif _same_point(cand[-1], current[-1]):
                        current.extend(reversed(cand[:-1]))
                    else:
                        continue
                    processed[r_idx] = True
                    changed = True
            if len(current) >= 2:
                merged.append({"layer": layer_name, "points": current, "width": float(width_um)})
    return merged


def write_map_file(output_path: Path, profile: LayerProfile) -> None:
    lines: list[str] = []
    for metal in profile.active_metal_numbers():
        lines.append(f"{profile.ads_routing_name(metal)} drawing {profile.routing_gds_layer(metal)} 0")
        if metal < profile.routing_layers and profile.emit_interface_layer(metal):
            lines.append(f"{profile.ads_interface_name(metal)} drawing {profile.interface_gds_layer(metal)} 0")
        if metal < profile.routing_layers and profile.emit_via_layer(metal):
            lines.append(f"{profile.ads_via_name(metal)} drawing {profile.via_gds_layer(metal)} 0")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def create_gds_from_def(
    def_path: Path,
    output_path: Path,
    profile: LayerProfile,
    *,
    cell_name: str | None = None,
) -> dict[str, int]:
    parsed = parse_def_routes(def_path)
    lib = gdspy.GdsLibrary()
    gdspy.current_library = lib
    top = lib.new_cell((cell_name or output_path.stem)[:64])
    segment_count = 0
    via_count = 0
    clearance_d = profile.interface_clearance_diameter()

    for net in parsed["nets"]:
        filtered = [
            seg for seg in net["segments"] if profile.emit_metal_layer(metal_number_from_layer(seg["layer"]))
        ]
        for seg in _merge_connected_segments(filtered, profile):
            layer_num = profile.routing_gds_layer(metal_number_from_layer(seg["layer"]))
            top.add(gdspy.FlexPath(seg["points"], seg["width"], layer=layer_num, datatype=0))
            segment_count += 1
        for via in net["vias"]:
            bottom, top_metal = via_metal_numbers(via["via_type"])
            x, y = via["point"]
            emitted_any = False
            for metal in (bottom, top_metal):
                if profile.emit_metal_layer(metal):
                    top.add(
                        gdspy.Round((x, y), profile.via_diameter_um / 2.0, layer=profile.routing_gds_layer(metal), datatype=0)
                    )
                    emitted_any = True
            if profile.emit_interface_layer(bottom):
                top.add(gdspy.Round((x, y), clearance_d / 2.0, layer=profile.interface_gds_layer(bottom), datatype=0))
                emitted_any = True
            if profile.emit_via_layer(bottom):
                top.add(
                    gdspy.Round((x, y), profile.via_diameter_um / 2.0, layer=profile.via_gds_layer(bottom), datatype=0)
                )
                emitted_any = True
            if emitted_any:
                via_count += 1

    output_path.parent.mkdir(parents=True, exist_ok=True)
    lib.write_gds(str(output_path))
    return {"net_count": len(parsed["nets"]), "segment_count": segment_count, "via_count": via_count}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("def_path", type=Path, help="Input routed DEF file.")
    parser.add_argument("gds_path", type=Path, help="Output GDSII file.")
    parser.add_argument("--map-out", type=Path, default=None, help="Optional output ADS layer map path.")
    parser.add_argument("--cell-name", default=None, help="Top GDS cell name (default: stem of gds_path).")
    parser.add_argument("--profile", type=Path, default=DEFAULT_PROFILE_YAML)
    parser.add_argument("--wire-width", type=float, default=2.0)
    parser.add_argument("--via-diameter", type=float, default=None, help="Via diameter in um (11 for x32, 7 for x64).")
    parser.add_argument("--no-slot-mode", action="store_true")
    parser.add_argument("--shield-via-extra-um", type=float, default=2.0)
    parser.add_argument("--keep-odd-layers", action="store_true")
    args = parser.parse_args()

    raw_cfg = yaml.safe_load(args.profile.read_text(encoding="utf-8")) or {}
    via_dia = args.via_diameter
    if via_dia is None:
        name_lower = args.def_path.name.lower()
        via_dia = 7.0 if ("x_64" in name_lower or any(c in name_lower for c in ("b04", "b05", "b06"))) else 11.0

    profile = LayerProfile(
        **raw_cfg,
        routing_width_um=args.wire_width,
        via_diameter_um=via_dia,
        slot_mode=not args.no_slot_mode,
        shield_via_extra_um=args.shield_via_extra_um,
        ignore_odd_layers=not args.keep_odd_layers,
    )
    stats = create_gds_from_def(args.def_path, args.gds_path, profile, cell_name=args.cell_name)
    if args.map_out is not None:
        write_map_file(args.map_out, profile)
    print(json.dumps({"gds": str(args.gds_path), "via_diameter_um": via_dia, **stats}, indent=2))


if __name__ == "__main__":
    main()
