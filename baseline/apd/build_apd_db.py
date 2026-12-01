"""Build Cadence SPB 25.1 APD libraries and board databases (.mcm) for b01-b06."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from cadence_session import environment, get_cadence_root, session
from case_model import list_cases, load_case_model

DEFAULT_WORK_ROOT = Path(__file__).resolve().parent / "workspace"
ALL_SIGNAL_LAYERS = ["M2", "M4", "M6", "M8"]
STACKUP_POSITIONS = {"TOP": 1, "M2": 3, "M4": 5, "M6": 7, "M8": 9, "BOTTOM": 11}

PREAMBLE = '''procedure(must(value label)
  unless(value error("APD build operation failed: %s\\n" label))
  value)
axlDBChangeDesignUnits("microns" 3)
'''


def q(value: object) -> str:
    return json.dumps(str(value).replace("\\", "/"))


def pt(x: float, y: float) -> str:
    return f"{x:.3f}:{y:.3f}"


def _chiplet_symbol_skill(
    chiplet_pins: list[dict],
    width: float,
    height: float,
    sym_name: str,
    bump_dia: float,
) -> str:
    pad_name = f"BUMP_{int(round(bump_dia))}"
    lines = [
        PREAMBLE,
        f"axlDBChangeDesignExtents(list({pt(-1000, -1000)} {pt(width + 1000, height + 1000)}))",
        f'must(axlDBCreatePadStack("{pad_name}" nil list(make_axlPadStackPad(?layer "TOP" ?type \'REGULAR ?figure \'CIRCLE ?figureSize {bump_dia:.3f}:{bump_dia:.3f})) t) "padstack")',
        f'must(axlPadstackToDisk("{pad_name}") "write padstack")',
        f'must(axlDBCreateText("C0" {pt(width / 2.0, height / 2.0)} make_axlTextOrientation(?textBlock "1" ?justify "center") "REF DES/ASSEMBLY_TOP") "refdes")',
        f'must(axlDBCreateRectangle(list({pt(0.0, 0.0)} {pt(width, height)}) t "PACKAGE GEOMETRY/PLACE_BOUND_TOP") "place bound")',
    ]
    for p in chiplet_pins:
        lines.append(
            f'must(axlDBCreatePin("{pad_name}" {pt(p["local_x_um"], p["local_y_um"])} '
            f'make_axlPinText(?number {q(p["pad_number"])} ?offset 0:0 ?text "1")) "pin {p["pad_number"]}")'
        )
    lines.extend(
        [
            f'must(axlSaveDesign(?design {q(sym_name + ".dra")} ?mode "nocheck") "save symbol")',
            'p=outfile("build.ok") fprintf(p "OK\\n") close(p)',
        ]
    )
    return "\n".join(lines)


def build_libraries(model: dict, lib_root: Path, *, rebuild: bool = False) -> dict[str, dict]:
    install = get_cadence_root()
    lib_root.mkdir(parents=True, exist_ok=True)
    libraries: dict[str, dict] = {}
    by_ref: dict[str, dict] = {}
    for inst in model["instances"]:
        ref = inst["ref"]
        if ref in by_ref:
            continue
        inst_pins = [p for p in model["pins"] if p["instance"] == inst["instance"]]
        by_ref[ref] = {"inst": inst, "pins": inst_pins}

    for ref, info in by_ref.items():
        inst = info["inst"]
        inst_pins = info["pins"]
        folder = lib_root / ref
        folder.mkdir(parents=True, exist_ok=True)
        psm = folder / f"{ref}.psm"
        txt = folder / f"{ref}.txt"
        if not rebuild and psm.exists() and txt.exists():
            libraries[ref] = {"folder": str(folder.resolve()), "name": ref}
            continue

        bump_dia = float(inst_pins[0]["diameter_um"])
        skill = _chiplet_symbol_skill(inst_pins, inst["width_um"], inst["height_um"], ref, bump_dia)
        sess = session(folder, skill, symbol=folder / f"{ref}.dra", timeout=120, install_root=install)
        if not (folder / "build.ok").exists():
            raise RuntimeError(f"Symbol build failed for {ref}: inspect {folder / 'apd.jrl'}")
        cmd = [str(install / "tools" / "bin" / "create_sym.exe"), "-p", f"{ref}.dra"]
        compiled = subprocess.run(cmd, cwd=folder, env=environment(install), capture_output=True, text=True, timeout=90)
        (folder / "compile_console.log").write_text(compiled.stdout + compiled.stderr, encoding="utf-8")
        if compiled.returncode or not psm.exists():
            raise RuntimeError(f"Symbol compilation failed for {ref}: inspect {folder / (ref + '.log')}")

        device_lines = [f"PACKAGE {ref}", "CLASS IC", f"PINCOUNT {len(inst_pins)}"]
        pin_order = [f"SIG{i + 1}" for i in range(len(inst_pins))]
        pad_nums = [p["pad_number"] for p in inst_pins]
        for prefix, vals in [("PINORDER MAIN", pin_order), ("FUNCTION G1 MAIN", pad_nums)]:
            for start in range(0, len(vals), 8):
                chunk = " ".join(vals[start : start + 8])
                line = (prefix + " " if start == 0 else "    ") + chunk
                if start + 8 < len(vals):
                    line += ","
                device_lines.append(line)
        device_lines.extend(["END", ""])
        txt.write_text("\n".join(device_lines), encoding="ascii")
        libraries[ref] = {"folder": str(folder.resolve()), "name": ref, "session": sess}
    return libraries


def _via_defs_for_case(via_dia: float) -> list[tuple[str, list[str]]]:
    """Return (via_name, covered_layers) covering microvias and TOP-to-signal spans."""
    return [
        (f"VIA{int(via_dia)}_TOP_M2", ["TOP", "M2"]),
        (f"VIA{int(via_dia)}_M2_M4", ["M2", "M4"]),
        (f"VIA{int(via_dia)}_M4_M6", ["M4", "M6"]),
        (f"VIA{int(via_dia)}_M6_M8", ["M6", "M8"]),
        (f"VIA{int(via_dia)}_TOP_M4", ["TOP", "M2", "M4"]),
        (f"VIA{int(via_dia)}_TOP_M6", ["TOP", "M2", "M4", "M6"]),
        (f"VIA{int(via_dia)}_TOP_M8", ["TOP", "M2", "M4", "M6", "M8"]),
    ]


def _board_skill(model: dict, libraries: dict[str, dict], export_script: Path) -> str:
    bw = model["board"]["width_um"]
    bh = model["board"]["height_um"]
    rules = model["rules"]
    w = rules["width_um"]
    s = rules["spacing_um"]
    via_dia = rules["via_diameter_um"]
    drill_dia = 5.0 if via_dia >= 10.0 else 3.0
    pad_folders = " ".join(q(info["folder"]) for info in libraries.values())

    lines = [
        PREAMBLE,
        f"axlDBChangeDesignExtents(list({pt(-1000, -1000)} {pt(bw + 1000, bh + 1000)}))",
        f'axlSetVariable("psmpath" list({pad_folders}))',
        f'axlSetVariable("devpath" list({pad_folders}))',
        f'axlSetVariable("padpath" list("." {pad_folders}))',
    ]

    for layer in ALL_SIGNAL_LAYERS:
        lines.append(
            f'must(axlXSectionCreate(nil \'bottom axlXSectionModify(?name "{layer}" ?layerType "CONDUCTOR" ?thickness 1.5)) "layer {layer}")'
        )
        lines.append(
            'must(axlXSectionCreate(nil \'bottom axlXSectionModify(?layerType "DIELECTRIC" ?thickness 4.5)) "dielectric")'
        )
    lines.append(
        'foreach(xs axlXSectionGet(nil \'all) cond((xs->conductor axlXSectionSet(xs axlXSectionModify(?thickness 1.5))) (xs->layerType=="DIELECTRIC" axlXSectionSet(xs axlXSectionModify(?thickness 4.5)))))'
    )

    via_defs = _via_defs_for_case(via_dia)
    via_names = []
    for vname, layers in via_defs:
        via_names.append(vname)
        pad_exprs = " ".join(
            f'make_axlPadStackPad(?layer "{lay}" ?type \'REGULAR ?figure \'CIRCLE ?figureSize {via_dia:.3f}:{via_dia:.3f})'
            for lay in layers
        )
        lines.append(
            f'drill=make_axlPadStackDrill(?holeType \'CIRCLE_DRILL ?drillDiameter {drill_dia:.3f} ?plating \'PLATED)'
        )
        lines.append(f"pads=list({pad_exprs})")
        lines.append(f'must(axlDBCreatePadStack("{vname}" drill pads t) "create via {vname}")')
        lines.append(f'must(axlPadstackToDisk("{vname}") "save via {vname}")')

    for inst in model["instances"]:
        comp = inst["component"]
        ref = inst["ref"]
        orient = inst["orientation"]
        if orient == "N":
            px, py, angle = inst["x_um"], inst["y_um"], 0.0
        elif orient == "S":
            px, py, angle = inst["x_um"] + inst["width_um"], inst["y_um"] + inst["height_um"], 180.0
        elif orient == "W":
            px, py, angle = inst["x_um"] + inst["height_um"], inst["y_um"], 90.0
        elif orient == "E":
            px, py, angle = inst["x_um"], inst["y_um"] + inst["width_um"], 270.0
        else:
            raise ValueError(f"Unsupported orientation: {orient}")
        lines.append(f'must(axlDBCreateComponent("{comp}" "{ref}" "{ref}") "comp {comp}")')
        lines.append(f'must(axlDBCreateSymbol("{comp}" {pt(px, py)} nil {angle:.1f}) "place {comp}")')

    lines.append("pinTable=makeTable('pinTable nil)")
    lines.append(
        'foreach(sym axlDBGetDesign()->symbols foreach(pin sym->pins pinTable[strcat(sym->refdes ":" pin->number)]=pin))'
    )

    lines.append('vssNet=must(axlDBCreateNet("VSS") "vss net")')
    lines.append('axlDBAddProp(vssNet list("VOLTAGE" "0 V"))')
    lines.append('vccNet=must(axlDBCreateNet("VCCIO") "vccio net")')
    lines.append('axlDBAddProp(vccNet list("VOLTAGE" "1.2 V"))')
    for p in model["pins"]:
        pin_key = f'{p["component"]}:{p["pad_number"].upper()}'
        if p["bump_type"] == "ground":
            lines.append(f'axlDBAssignNet(must(pinTable[{q(pin_key)}] "pin") vssNet)')
        elif p["bump_type"] == "power":
            lines.append(f'axlDBAssignNet(must(pinTable[{q(pin_key)}] "pin") vccNet)')

    top_m2_via = f"VIA{int(via_dia)}_TOP_M2"
    for net in model["nets"]:
        lines.append(f'net=must(axlDBCreateNet({q(net["net"])}) "net {net["net"]}")')
        lines.append(f'pa=must(pinTable[{q(net["a_comp"] + ":" + net["a_pin"].upper())}] "pin a")')
        lines.append(f'pb=must(pinTable[{q(net["b_comp"] + ":" + net["b_pin"].upper())}] "pin b")')
        lines.append('must(axlDBAssignNet(pa net) "assign a")')
        lines.append('must(axlDBAssignNet(pb net) "assign b")')
        lines.append(f'va=must(axlDBCreateVia("{top_m2_via}" pa->xy net->name) "access via a")')
        lines.append('must(axlDBAddProp(car(va) list("FIXED" t)) "fix via a")')
        lines.append(f'vb=must(axlDBCreateVia("{top_m2_via}" pb->xy net->name) "access via b")')
        lines.append('must(axlDBAddProp(car(vb) list("FIXED" t)) "fix via b")')

    lines.append(
        f'must(axlDBCreateRectangle(list({pt(0.0, 0.0)} {pt(bw, bh)}) nil "SUBSTRATE GEOMETRY/DESIGN_OUTLINE") "outline")'
    )
    lines.append(
        f'must(axlDBCreateRectangle(list({pt(10.0, 10.0)} {pt(bw - 10.0, bh - 10.0)}) nil "ROUTE KEEPIN/ALL") "keepin")'
    )

    vias_str = ":".join(via_names)
    for cset in ["DEFAULT", "SIG_PHYS"]:
        if cset != "DEFAULT":
            lines.append(f'must(axlCNSCreate(\'physical "{cset}" nil) "phys cset {cset}")')
        for key, val in [("width_min", w), ("width_max", w), ("neckwidth_min", w), ("bbvia_stagger_min", 0.0)]:
            lines.append(f'must(axlCNSSetPhysical("{cset}" nil \'{key} {val:.3f}) "phys {key}")')
        lines.append(f'must(axlCNSSetPhysical("{cset}" nil \'vias {q(vias_str)}) "phys vias")')
        for lay in ["TOP", *ALL_SIGNAL_LAYERS, "BOTTOM"]:
            allow = "t" if lay in ALL_SIGNAL_LAYERS else "nil"
            lines.append(f'must(axlCNSSetPhysical("{cset}" "{lay}" \'allow_etch {allow}) "allow {lay}")')

    all_spacing_keys = [
        "line_line", "line_shape", "shape_shape",
        "smdpin_line", "smdpin_shape", "smdpin_smdpin", "smdpin_via", "smdpin_bondpad",
        "thrupin_line", "thrupin_shape", "thrupin_smdpin", "thrupin_thrupin", "thrupin_via", "thrupin_bondpad",
        "via_line", "via_shape", "via_via", "via_bondpad",
        "bbvia_line", "bbvia_shape", "bbvia_smdpin", "bbvia_thrupin", "bbvia_via", "bbvia_bbvia", "bbvia_testvia", "bbvia_testpin", "bbvia_bondpad", "bbvia_gap",
        "uvia_line", "uvia_shape", "uvia_smdpin", "uvia_thrupin", "uvia_via", "uvia_bbvia", "uvia_uvia", "uvia_testvia", "uvia_testpin", "uvia_bondpad",
        "testpin_line", "testpin_shape", "testpin_smdpin", "testpin_thrupin", "testpin_via", "testpin_testvia", "testpin_testpin", "testpin_bondpad",
        "testvia_line", "testvia_shape", "testvia_smdpin", "testvia_thrupin", "testvia_via", "testvia_testvia", "testvia_bondpad",
        "bondpad_line", "bondpad_shape", "bondpad_bondpad",
        "hole_line", "hole_shape", "hole_thrupin", "hole_via", "hole_hole",
        "pin_hole_line", "pin_hole_pin", "pin_hole_via", "pin_hole_shape", "pin_hole_pin_hole",
        "bbvia_hole_line", "bbvia_hole_pin", "bbvia_hole_via", "bbvia_hole_shape", "bbvia_hole_bbvia_hole", "bbvia_hole_uvia_hole",
        "uvia_hole_line", "uvia_hole_pin", "uvia_hole_via", "uvia_hole_shape", "uvia_hole_pin_hole", "uvia_hole_uvia_hole",
        "thvia_hole_line", "thvia_hole_pin", "thvia_hole_via", "thvia_hole_shape", "thvia_hole_pin_hole", "thvia_hole_bbvia_hole", "thvia_hole_uvia_hole", "thvia_hole_thvia_hole",
    ]
    for cset in ["DEFAULT", "SIG_SPACE"]:
        if cset != "DEFAULT":
            lines.append(f'must(axlCNSCreate(\'spacing "{cset}" nil) "space cset {cset}")')
        for key in all_spacing_keys:
            val = rules["cut_spacing_um"] if "hole" in key else s
            lines.append(f'axlCNSSetSpacing("{cset}" nil \'{key} {val:.3f})')

    for pg in ["VSS", "VCCIO"]:
        lines.append(
            f'must(axlDBAddProp(axlDBFindByName(\'net "{pg}") list(list("PHYSICAL_CONSTRAINT_SET" "SIG_PHYS") list("SPACING_CONSTRAINT_SET" "SIG_SPACE"))) "pg csets")'
        )
    for net in model["nets"]:
        lines.append(
            f'must(axlDBAddProp(axlDBFindByName(\'net {q(net["net"])}) list(list("PHYSICAL_CONSTRAINT_SET" "SIG_PHYS") list("SPACING_CONSTRAINT_SET" "SIG_SPACE"))) "net csets")'
        )

    lines.extend(
        [
            "axlCNSSpacingModeSet('all 'on)",
            "axlCNSPhysicalModeSet('all 'on)",
            "axlCNSPhysicalModeSet('bbvia_stagger_max 'off)",
            "axlCNSPhysicalModeSet('bbvia_stagger_min 'off)",
            "axlCNSSameNetModeSet('all 'off)",
            "axlDRCUpdate(nil)",
            'must(axlSaveDesign(?design "prepared.mcm" ?mode "nocheck") "save prepared")',
            f'load({q(export_script)})',
            'p=outfile("build.ok") fprintf(p "OK\\n") close(p)',
        ]
    )
    return "\n".join(lines)


def _install_layer_sets(work: Path) -> None:
    """Install LayerSets (L2, L24, L246, L2468) into prepared.mcm via techfile.exe."""
    install = get_cadence_root()
    tcf_before = work / "constraints_before_layersets.tcf"
    res = subprocess.run(
        [str(install / "tools" / "bin" / "techfile.exe"), "-w", str(work / "prepared.mcm"), str(tcf_before)],
        cwd=work,
        env=environment(install),
        capture_output=True,
        text=True,
        timeout=120,
    )
    if res.returncode:
        raise RuntimeError(f"techfile export failed: {res.stdout}\n{res.stderr}")
    source = tcf_before.read_text(encoding="utf-8")
    ns = "http://www.cadence.com/xsd/objects"
    groups = [
        ("L2", [3]),
        ("L4", [5]),
        ("L6", [7]),
        ("L8", [9]),
        ("L24", [3, 5]),
        ("L46", [5, 7]),
        ("L246", [3, 5, 7]),
        ("L468", [5, 7, 9]),
        ("L2468", [3, 5, 7, 9]),
    ]
    objs = []
    for name, pos in groups:
        members = "".join(f'<member Kind="Layer" Name="{p}"/>' for p in pos)
        objs.append(f'<object Name="{name}">{members}</object>')
    section = f'<cft:xml-objects Name="LayerSet"><root xmlns="{ns}">{"".join(objs)}</root></cft:xml-objects>'
    updated = source.replace("</cft:dir-objects>", section + "\n</cft:dir-objects>")
    ET.fromstring(updated)
    tcf_after = work / "constraints_with_layersets.tcf"
    tcf_after.write_text(updated, encoding="utf-8")
    res2 = subprocess.run(
        [
            str(install / "tools" / "bin" / "techfile.exe"),
            "-r",
            str(tcf_after),
            str(work / "prepared.mcm"),
            str(work / "prepared_native.mcm"),
        ],
        cwd=work,
        env=environment(install),
        capture_output=True,
        text=True,
        timeout=120,
    )
    if res2.returncode:
        raise RuntimeError(f"techfile import failed: {res2.stdout}\n{res2.stderr}")


def _verify_pins(model: dict, native_pads_csv: Path) -> float:
    expected = {(p["component"], p["pad_number"].upper()): (p["x_um"], p["y_um"]) for p in model["pins"]}
    max_err = 0.0
    seen = 0
    with native_pads_csv.open(encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            key = (row["reference"], row["pad_number"].upper())
            ex, ey = expected[key]
            ax, ay = float(row["x_um"]), float(row["y_um"])
            err = ((ex - ax) ** 2 + (ey - ay) ** 2) ** 0.5
            max_err = max(max_err, err)
            seen += 1
    if seen != len(expected):
        raise RuntimeError(f"Pin count mismatch in APD DB: {seen} vs {len(expected)}")
    if max_err > 0.01:
        raise RuntimeError(f"Pin coordinate mismatch in APD DB: max_err={max_err} um")
    return max_err


def build_case(
    case_or_system: str,
    *,
    work_root: Path = DEFAULT_WORK_ROOT,
    specs_root: Path | None = None,
    rebuild: bool = False,
) -> Path:
    model = load_case_model(case_or_system, specs_root=specs_root)
    case_name = model["case_name"]
    case_dir = work_root / "cases" / case_name
    case_dir.mkdir(parents=True, exist_ok=True)
    (case_dir / "model.json").write_text(json.dumps(model, indent=2), encoding="utf-8")
    mcm_final = case_dir / "board" / "prepared_native.mcm"
    if not rebuild and mcm_final.exists():
        return mcm_final

    libs = build_libraries(model, case_dir / "libraries", rebuild=rebuild)
    board_dir = case_dir / "board"
    board_dir.mkdir(parents=True, exist_ok=True)
    for stale in board_dir.glob("*.mcm*"):
        stale.unlink(missing_ok=True)
    (board_dir / "build.ok").unlink(missing_ok=True)
    export_il = Path(__file__).with_name("export_apd.il")
    sess = session(board_dir, _board_skill(model, libs, export_il), timeout=240)
    if not (board_dir / "build.ok").exists():
        raise RuntimeError(f"Board build failed for {case_name}: inspect {board_dir / 'apd.jrl'}")
    max_err = _verify_pins(model, board_dir / "native_pads.csv")
    _install_layer_sets(board_dir)
    info = {"row_id": model["row_id"], "case_name": case_name, "pin_max_err_um": max_err, "session": sess}
    (board_dir / "build_summary.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
    print(f"BUILT {model['row_id']} ({case_name}): pins={len(model['pins'])}, nets={len(model['nets'])}, max_pin_err={max_err:.6f} um")
    return mcm_final


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", default="b01", help="Case ID (b01..b06) or full system name.")
    parser.add_argument("--all", action="store_true", help="Build all six canonical benchmarks b01-b06.")
    parser.add_argument("--work-dir", type=Path, default=DEFAULT_WORK_ROOT, help="APD workspace directory.")
    parser.add_argument("--specs-dir", type=Path, default=None, help="Override benchmark/specs directory.")
    parser.add_argument("--rebuild", action="store_true")
    args = parser.parse_args()

    work_root = args.work_dir.resolve()
    if args.all:
        for row in list_cases():
            build_case(row["row_id"], work_root=work_root, specs_root=args.specs_dir, rebuild=args.rebuild)
    else:
        build_case(args.case, work_root=work_root, specs_root=args.specs_dir, rebuild=args.rebuild)


if __name__ == "__main__":
    main()
