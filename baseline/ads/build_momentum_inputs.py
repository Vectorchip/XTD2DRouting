"""Generate ADS 2024.20 Momentum solver inputs for the common G-S-G stripline stack."""
from __future__ import annotations

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import re
from shutil import copyfile
from xml.etree import ElementTree as ET

import gdspy
from shapely.geometry import Point, Polygon

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_CONFIG_DIR = SCRIPT_DIR / "config"

# Two GDS database units cover endpoint rounding on 135-degree diagonals.
PIN_MATCH_TOLERANCE_UM = 0.002


def stream_layers(map_path: Path, substrate: str) -> dict[tuple[int, int], int]:
    masks = {
        name.lower(): int(number)
        for number, name in re.findall(r"(?m)^\s*MASK (\d+) Name=(\w+)", substrate)
    }
    result: dict[tuple[int, int], int] = {}
    for line in map_path.read_text(encoding="utf-8").splitlines():
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        layer, purpose, stream_number, datatype = line.split()
        if purpose == "drawing" and layer.lower() in masks:
            result[(int(stream_number), int(datatype))] = masks[layer.lower()]
    return result


def write_geometry(path: Path, gds: Path, layers: dict[tuple[int, int], int], pins: list[dict]) -> int:
    cells = gdspy.GdsLibrary(infile=str(gds)).top_level()
    if len(cells) != 1 or cells[0].references:
        raise ValueError("Expected a single flat top-level GDS cell.")
    point_pairs: dict[int, list[tuple[int, int, list[Point]]]] = defaultdict(list)
    coverage = {pin["number"]: False for pin in pins}
    for tx, rx in zip(pins[::2], pins[1::2], strict=True):
        if tx["layer"] != rx["layer"] or tx["channel"] != rx["channel"]:
            raise ValueError(f"Invalid TX/RX pair for {tx['channel']}")
        points = [Point(pin["x_um"], pin["y_um"]) for pin in (tx, rx)]
        point_pairs[tx["layer"]].append((tx["number"], rx["number"], points))

    shape_count = 0
    with path.open("w", encoding="ascii", newline="\r\n") as handle:
        handle.write("UNITS UM,1000;\nEDIT proj;\n")
        for gds_layer, polygons in cells[0].get_polygons(by_spec=True).items():
            if gds_layer not in layers:
                raise ValueError(f"GDS layer {gds_layer} has no mask in the configured Momentum stack.")
            layer = layers[gds_layer]
            for vertices in reversed(polygons):
                coordinates = " ".join(f"{x:.3f},{y:.3f}" for x, y in vertices)
                handle.write(f"ADD P{layer} :W0.000000  {coordinates};\n")
                shape_count += 1
                if layer not in point_pairs:
                    continue
                polygon = Polygon(vertices)
                nets = []
                for first, last, points in point_pairs[layer]:
                    matches = [
                        number
                        for number, point in zip((first, last), points)
                        if polygon.distance(point) <= PIN_MATCH_TOLERANCE_UM
                    ]
                    if matches:
                        nets.append(first)
                        coverage.update(dict.fromkeys(matches, True))
                if len(nets) > 1:
                    raise ValueError(f"Multiple channel endpoints intersect a polygon on mask {layer}: {nets}")
                if nets:
                    handle.write(
                        f"  BEGIN_ASSOC\n    ADD N{layer} :F1.000000 :R0 :T12345 'net=P{nets[0]}' 0.00, 0.00;\n"
                        "  END_ASSOC\n"
                    )
        handle.write("SAVE;\n")

    missing_pins = [f"P{number}" for number, matched in coverage.items() if not matched]
    if missing_pins:
        raise ValueError(f"No conductor polygon contains the layout pin(s): {missing_pins}")
    return shape_count


def _sub(parent: ET.Element, name: str, text: object = None, **attributes: str) -> ET.Element:
    element = ET.SubElement(parent, name, attributes)
    element.text = str(text) if text is not None else None
    return element


def write_pin_and_port_files(folder: Path, pins: list[dict]) -> None:
    pin_list = ET.Element("pin_list", version="1.0")
    port_setup = ET.Element("port_setup", version="1.3")
    group = _sub(_sub(port_setup, "calibration_group_list"), "calibration_group", id="1")
    _sub(group, "type", "Auto")
    _sub(group, "auto_split", "true")
    port_list = _sub(port_setup, "port_list")
    for pin in pins:
        number = pin["number"]
        port = _sub(port_list, "port", id=str(number))
        _sub(port, "name", f"P{number}")
        _sub(port, "plus_pin", f"P{number}")
        impedance = _sub(port, "impedance")
        _sub(impedance, "real", 50)
        _sub(impedance, "imag", 0)
        _sub(port, "calibration_group_ref", ref="1")
    for pin in sorted(pins, key=lambda data: f"P{data['number']}"):
        number = pin["number"]
        record = _sub(pin_list, "pin")
        _sub(record, "name", f"P{number}")
        _sub(record, "net", f"P{number - (number % 2 == 0)}")
        shape = _sub(_sub(record, "layout"), "shape")
        _sub(shape, "layer", pin["layer"])
        _sub(shape, "purpose", -1)
        point = _sub(shape, "point")
        _sub(point, "x", f"{pin['x_um'] / 1e6:.12g}")
        _sub(point, "y", f"{pin['y_um'] / 1e6:.12g}")
    for tag, root in (("pin", pin_list), ("prt", port_setup)):
        ET.indent(root)
        ET.ElementTree(root).write(folder / f"proj.{tag}", encoding="utf-8", xml_declaration=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("gds", type=Path)
    parser.add_argument("pin_manifest", type=Path)
    parser.add_argument("layer_map", type=Path)
    parser.add_argument("solver", type=Path)
    parser.add_argument("--stack-dir", type=Path, default=DEFAULT_CONFIG_DIR)
    parser.add_argument("--frequency-ghz", nargs="+", type=float, default=[4.0, 8.0, 16.0])
    args = parser.parse_args()

    frequencies = args.frequency_ghz
    if frequencies != sorted(set(frequencies)) or any(not math.isfinite(f) or f <= 0 for f in frequencies):
        parser.error("Frequency points must be positive, distinct, and in ascending order.")

    args.solver.mkdir(parents=True, exist_ok=True)
    stack = args.stack_dir
    substrate = (stack / "proj.ltd").read_text(encoding="ascii")
    pins = json.loads(args.pin_manifest.read_text(encoding="utf-8"))
    expected = list(range(1, len(pins) + 1))
    if len(pins) < 2 or len(pins) % 2 or [pin["number"] for pin in pins] != expected:
        raise ValueError("The input must contain consecutively numbered pairs of ADS pins.")

    count = write_geometry(args.solver / "proj_a", args.gds, stream_layers(args.layer_map, substrate), pins)
    write_pin_and_port_files(args.solver, pins)
    copyfile(stack / "proj.ltd", args.solver / "proj.ltd")
    for name in ("proj.opt", "momentum.cfg"):
        copyfile(stack / name, args.solver / name)
    opt = args.solver / "proj.opt"
    original = opt.read_text(encoding="ascii").splitlines()
    remove = re.compile(r"^\s*(?:#|DS_DIR\b|DS_NAME\b)")
    opt.write_text("\n".join(line for line in original if not remove.search(line)) + "\n", encoding="ascii")

    root = args.solver.resolve().parent
    (root / "substrates").mkdir(exist_ok=True)
    (args.solver / "proj.cfg").write_text(f"user     = {root.as_posix()}\nsite     = ~/\nsupplied = ^/\n", encoding="ascii")
    sweep = "".join(f"PT {frequency:.12g},\n" for frequency in frequencies)
    (args.solver / "proj.sti").write_text(sweep + ";\n", encoding="ascii")
    print(f"Generated Momentum inputs for {count} polygons, {len(pins)} ports, and {len(frequencies)} frequencies.")


if __name__ == "__main__":
    main()
