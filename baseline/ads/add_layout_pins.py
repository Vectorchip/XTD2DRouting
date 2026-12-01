"""Add mainband endpoint pins to an ADS OA layout using standalone ADS Python."""
from __future__ import annotations

import json
from pathlib import Path
import re
import sys

from keysight.ads import de
from keysight.ads.de.experimental_uu import db


def read_endpoints(path: Path) -> list[list[str]]:
    header, *rows = path.read_text(encoding="utf-8").splitlines()
    if header.split() != ["Nets", str(len(rows))] or not rows:
        raise ValueError(f"Invalid endpoint count in {path}")
    return [row.split() for row in rows]


def main() -> None:
    if len(sys.argv) != 5:
        raise SystemExit("Usage: add_layout_pins.py <workspace_dir> <cell_name> <endpoints.txt> <pins.json>")
    workspace, case, txt, destination = sys.argv[1:]
    rows = read_endpoints(Path(txt))
    library = "MyLibrary_lib"
    selector = f"{library}:{case}:layout"
    de.open_workspace(workspace)
    try:
        layout = db.open_design(selector, de.db.DesignMode.APPEND)
        if len(layout.terms):
            raise ValueError("Expected an imported layout with no pre-existing pins.")
        context = de.ael.de_get_design_context_from_name(selector)
        pins = []
        for index, (net, metal, x1, y1, x2, y2) in enumerate(rows):
            layer = re.fullmatch(r"M([2468])", metal)
            if layer is None:
                raise ValueError(f"Invalid signal layer for the G-S-G stripline stack: {net} {metal}")
            name = f"m{int(layer[1]) // 2}"
            layer_id = de.db.LayerId.create_layer_id_from_library_name(library, name).layer
            if layer_id != 37 + int(layer[1]):
                raise ValueError(f"Unexpected ADS layer number for {name}: {layer_id}")
            for offset, (x, y) in enumerate(((x1, y1), (x2, y2))):
                number = 2 * index + 1 + offset
                de.ael.db_create_pin(
                    context, float(x), float(y), 0.0, de.ael.db_layerid(layer_id), None, None, 2
                )
                pins.append((number, net, layer_id, float(x), float(y)))
        if len(layout.terms) != len(pins):
            raise ValueError("ADS did not create the expected number of pins.")
        actual = []
        for number, net, layer, x, y in pins:
            term = layout.terms[f"P{number}"]
            (pin,) = term.pins
            figure = pin.get_primary_pin_fig()
            data = (term.number, figure.layer_id.layer, figure.location.x, figure.location.y)
            if data[:2] != (number, layer) or max(abs(data[2] - x), abs(data[3] - y)) > 0.00051:
                raise ValueError(f"Unexpected saved ADS pin data for {net}: {data}")
            actual.append(
                {
                    "number": number,
                    "channel": net,
                    "layer": layer,
                    "x_um": data[2],
                    "y_um": data[3],
                }
            )
        layout.save_design()
        Path(destination).write_text(json.dumps(actual, indent=2) + "\n", encoding="utf-8")
        print(f"Saved {len(actual)} layout pins from {len(rows)} channels.")
    finally:
        de.close_workspace()


if __name__ == "__main__":
    main()
