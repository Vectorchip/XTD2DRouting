"""Run Cadence APD 25.1 ASR baselines (APD-even and APD-space6) on b01-b06.

Canonical signal-layer counts are enforced by default (`--layers canonical`):
  - b01-b03: L2 (M2, M4)
  - b04-b06: L3 (M2, M4, M6)
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

from build_apd_db import ALL_SIGNAL_LAYERS, DEFAULT_WORK_ROOT, build_case, q
from cadence_session import session
from case_model import list_cases, load_case_model
from def_txt_export import export_def_and_txt

BASELINE_PRESETS: dict[str, dict[str, Any]] = {
    "apd_even": {
        "variant": "d2d_hdi_even_dist",
        "even_dist": True,
        "xt_spacing_um": None,
        "xt_bump_region": True,
    },
    "apd_space6": {
        "variant": "d2d_hdi_xt_space6",
        "even_dist": False,
        "xt_spacing_um": 6.0,
        "xt_bump_region": True,
    },
}


def _layer_set_for_layers(layers: list[str]) -> str:
    suffix = "".join(lay.removeprefix("M") for lay in layers)
    return f"L{suffix}"


def _build_routing_commands(
    *,
    model: dict[str, Any],
    enabled_layers: list[str],
    strategy: str = "HIGH_DENSITY_INTERCON",
    route_mode: str = "ALLOW_OPEN",
    corners: str = "45",
    pad_entry: str = "ANY",
    even_dist: bool = False,
    distance_driven: bool = False,
    use_layer_sets: bool = True,
    xt_spacing_um: float | None = None,
    xt_bump_region: bool = True,
    layer_spread_xt: bool = False,
    export_il: Path,
) -> tuple[str, list[str]]:
    """Build SKILL pre-config and Allegro command sequence for ASR D2D routing."""
    pre_lines: list[str] = ['axlDBChangeDesignUnits("microns" 3)']

    for lay in ["TOP", *ALL_SIGNAL_LAYERS, "BOTTOM"]:
        allow = "t" if lay in enabled_layers else "nil"
        pre_lines.append(f'axlCNSSetPhysical("SIG_PHYS" "{lay}" \'allow_etch {allow})')

    if use_layer_sets:
        if layer_spread_xt and len(enabled_layers) >= 2:
            all_ls = _layer_set_for_layers(enabled_layers)
            xt_idx = 0
            for net in model["nets"]:
                if net["route_class"] == "xt_critical":
                    lay = enabled_layers[xt_idx % len(enabled_layers)]
                    ls = _layer_set_for_layers([lay])
                    xt_idx += 1
                else:
                    ls = all_ls
                pre_lines.append(
                    f'axlDBAddProp(axlDBFindByName(\'net {q(net["net"])}) list("LAYERSET_GROUP" "{ls}"))'
                )
        else:
            ls = _layer_set_for_layers(enabled_layers)
            for net in model["nets"]:
                pre_lines.append(
                    f'axlDBAddProp(axlDBFindByName(\'net {q(net["net"])}) list("LAYERSET_GROUP" "{ls}"))'
                )

    if xt_spacing_um is not None and xt_spacing_um > model["rules"]["spacing_um"]:
        pre_lines.append('axlCNSCreate(\'spacing "XT_SPACE" "SIG_SPACE")')
        for key in [
            "line_line",
            "line_shape",
            "shape_shape",
            "via_line",
            "via_via",
            "bbvia_line",
            "bbvia_via",
            "bbvia_bbvia",
        ]:
            pre_lines.append(f'axlCNSSetSpacing("XT_SPACE" nil \'{key} {xt_spacing_um:.3f})')
        pre_lines.append('xtNc=axlNetClassCreate("XT_CLASS" \'("physical" "spacing"))')
        for net in model["nets"]:
            if net["route_class"] == "xt_critical":
                pre_lines.append(f'axlNetClassAdd(xtNc axlDBFindByName(\'net {q(net["net"])}))')
        pre_lines.append(
            'axlDBAddProp(xtNc list(list("PHYSICAL_CONSTRAINT_SET" "SIG_PHYS") list("SPACING_CONSTRAINT_SET" "XT_SPACE")))'
        )
        if xt_bump_region:
            for net in model["nets"]:
                if net["route_class"] == "xt_critical":
                    pre_lines.append(
                        f'axlDBDeleteProp(axlDBFindByName(\'net {q(net["net"])}) "SPACING_CONSTRAINT_SET")'
                    )
            pre_lines.append('bumpRegion=axlRegionCreate("BUMP_ESCAPE")')
            for inst in model["instances"]:
                inst_pins = [p for p in model["pins"] if p["instance"] == inst["instance"]]
                x0 = min(p["x_um"] for p in inst_pins) - 10.0
                y0 = min(p["y_um"] for p in inst_pins) - 10.0
                x1 = max(p["x_um"] for p in inst_pins) + 10.0
                y1 = max(p["y_um"] for p in inst_pins) + 10.0
                pre_lines.append(
                    f'area=axlDBCreateRectangle(list({x0:.3f}:{y0:.3f} {x1:.3f}:{y1:.3f}) nil "CONSTRAINT REGION/ALL")'
                )
                pre_lines.append("when(area axlRegionAdd(bumpRegion car(area)))")
            pre_lines.append(
                'axlCnsClassTableCreate(xtNc nil bumpRegion list(list(\'spacing "SIG_SPACE") list(\'physical "SIG_PHYS")))'
            )
        else:
            for net in model["nets"]:
                if net["route_class"] == "xt_critical":
                    pre_lines.append(
                        f'axlDBAddProp(axlDBFindByName(\'net {q(net["net"])}) list(list("SPACING_CONSTRAINT_SET" "XT_SPACE")))'
                    )

    allowed_str = " ".join(q(lay) for lay in enabled_layers)
    configure_ifr = f'''
unless(boundp('g_ifrSetupData) error("ASR setup data unavailable\\n"))
g_ifrSetupData->t_routeMode={q(route_mode)}
g_ifrSetupData->t_routeConns="D2D"
g_ifrSetupData->t_strategy={q(strategy)}
g_ifrSetupData->t_padEntry={q(pad_entry)}
g_ifrSetupData->t_corners={q(corners)}
g_ifrSetupData->b_honorConstraintsUnchecked=nil
g_ifrSetupData->b_distance_driven_routing={"t" if distance_driven else "nil"}
g_ifrSetupData->b_enable_pin_swap=nil
g_ifrSetupData->t_shieldStyle="NONE"
g_ifrSetupData->b_useLayerSets={"t" if use_layer_sets else "nil"}
g_ifrSetupData->b_2pinSignalNetOnly=t
g_ifrSetupData->b_autoflowSnaking=nil
g_ifrSetupData->b_createBreakoutOnly=nil
g_ifrSetupData->b_createStructure=nil
g_ifrSetupData->b_even_wire_distribution_on_routing_layers={"t" if even_dist else "nil"}
g_ifrSetupData->t_teardrops="FALSE"
g_ifrSetupData->b_widen=nil
foreach(layer g_ifrSetupData->l_layers
 layer->b_enable=if(member(layer->t_subclass list({allowed_str})) then t else nil))
_ifrSetupSaveConfig(g_ifrSetupData)
p=outfile("effective_asr_setup.txt")
fprintf(p "VERSION %L\\n" axlVersion('fullVersion))
fprintf(p "%L\\n" g_ifrSetupData->??)
foreach(layer g_ifrSetupData->l_layers fprintf(p "LAYER %L\\n" layer->??))
close(p)
'''.strip().replace("\n", " ")

    commands = [
        "ifr_setup",
        "skill " + configure_ifr,
        'skill p=outfile("route.started") fprintf(p "START\\n") close(p)',
        "setwindow pcb",
        "ifr_route",
        'skill p=outfile("route.finished") fprintf(p "FINISH\\n") close(p)',
        "FORM ifr_setup cancel",
        "setwindow pcb",
        "skill axlDRCUpdate(nil)",
        'skill axlSaveDesign(?design "routed.mcm" ?mode "nocheck")',
        f"skill load({q(export_il)})",
    ]
    return "\n".join(pre_lines), commands


def run_case(
    *,
    case_or_system: str,
    variant: str,
    layers_arg: str = "canonical",
    strategy: str = "HIGH_DENSITY_INTERCON",
    route_mode: str = "ALLOW_OPEN",
    corners: str = "45",
    pad_entry: str = "ANY",
    even_dist: bool = False,
    distance_driven: bool = False,
    use_layer_sets: bool = True,
    xt_spacing_um: float | None = None,
    xt_bump_region: bool = True,
    layer_spread_xt: bool = False,
    timeout: float = 600.0,
    route_budget: float | None = None,
    gui: bool = False,
    work_root: Path = DEFAULT_WORK_ROOT,
    specs_root: Path | None = None,
) -> dict[str, Any]:
    mcm = build_case(case_or_system, work_root=work_root, specs_root=specs_root)
    model = load_case_model(case_or_system, specs_root=specs_root)
    case_name = model["case_name"]
    export_il = Path(__file__).with_name("export_apd.il")

    if layers_arg == "canonical":
        # Canonical layer counts: L2 (M2,M4) for b01-b03; L3 (M2,M4,M6) for b04-b06.
        layer_schedules = [list(model["rules"]["canonical_apd_layers"])]
    elif layers_arg == "auto_min":
        start_k = int(model["rules"]["min_signal_layers"])
        layer_schedules = [ALL_SIGNAL_LAYERS[:k] for k in range(start_k, len(ALL_SIGNAL_LAYERS) + 1)]
    else:
        requested = [s.strip().upper() for s in layers_arg.split(",") if s.strip()]
        layer_schedules = [requested]

    final_result: dict[str, Any] = {}
    for enabled_layers in layer_schedules:
        run_dir = work_root / "runs" / variant / case_name / f"L{len(enabled_layers)}"
        run_dir.mkdir(parents=True, exist_ok=True)
        pre_skill, cmds = _build_routing_commands(
            model=model,
            enabled_layers=enabled_layers,
            strategy=strategy,
            route_mode=route_mode,
            corners=corners,
            pad_entry=pad_entry,
            even_dist=even_dist,
            distance_driven=distance_driven,
            use_layer_sets=use_layer_sets,
            xt_spacing_um=xt_spacing_um,
            xt_bump_region=xt_bump_region,
            layer_spread_xt=layer_spread_xt,
            export_il=export_il,
        )
        sess = session(
            run_dir,
            pre_skill,
            design=mcm,
            commands=cmds,
            timeout=timeout,
            route_budget=route_budget,
            gui=gui,
        )
        if not (run_dir / "export.ok").exists():
            final_result = {
                "case_name": case_name,
                "row_id": model["row_id"],
                "variant": variant,
                "enabled_layers": enabled_layers,
                "status": "session_failed",
                "session": sess,
                "run_dir": str(run_dir),
            }
            (run_dir / "metrics.json").write_text(json.dumps(final_result, indent=2), encoding="utf-8")
            continue

        out_def = run_dir / "exported" / f"{model['row_id']}__gr.def"
        out_txt = run_dir / "exported" / f"{model['row_id']}__gr.txt"
        summary = export_def_and_txt(model=model, run_dir=run_dir, out_def=out_def, out_txt=out_txt)
        summary.update(
            {
                "variant": variant,
                "enabled_layers": enabled_layers,
                "routing_seconds": round(float(sess.get("routing_seconds", sess["elapsed_seconds"])), 3),
                "elapsed_seconds": round(float(sess["elapsed_seconds"]), 3),
                "timed_out": sess["timed_out"],
                "run_dir": str(run_dir),
                "status": (
                    "completed"
                    if summary["routed_nets"] == summary["total_nets"] and summary["drc_count"] == 0
                    else "partial_or_drc"
                ),
            }
        )
        (run_dir / "metrics.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        final_result = summary
        print(
            f"[{variant}] {model['row_id']} ({case_name}) L={len(enabled_layers)} "
            f"routed={summary['routed_nets']}/{summary['total_nets']} "
            f"used_layers={summary['layer_count']} wl={summary['wirelength_um']:.1f} "
            f"drc={summary['drc_count']} time={summary['routing_seconds']:.2f}s"
        )
        if summary["routed_nets"] == summary["total_nets"] and summary["drc_count"] == 0:
            break
    return final_result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--preset",
        choices=sorted(BASELINE_PRESETS),
        default=None,
        help="Baseline preset: 'apd_even' or 'apd_space6'.",
    )
    parser.add_argument("--case", default="b01", help="Case ID (b01..b06) or full system name.")
    parser.add_argument("--all", action="store_true", help="Run all six canonical benchmarks b01-b06.")
    parser.add_argument("--variant", default=None, help="Output variant name (defaults to preset name).")
    parser.add_argument(
        "--layers",
        default="canonical",
        help="Layer schedule: 'canonical' (L2 for b01-b03, L3 for b04-b06), 'auto_min', or explicit list e.g. 'M2,M4,M6'.",
    )
    parser.add_argument("--strategy", default="HIGH_DENSITY_INTERCON", choices=["HIGH_DENSITY_INTERCON", "DEFAULT"])
    parser.add_argument("--route-mode", default="ALLOW_OPEN", choices=["ALLOW_OPEN", "ROUTE_FULL"])
    parser.add_argument("--corners", default="45", choices=["45", "ANY", "90"])
    parser.add_argument("--pad-entry", default="ANY", choices=["ANY", "45", "90"])
    parser.add_argument("--even-dist", action="store_true")
    parser.add_argument("--distance-driven", action="store_true")
    parser.add_argument("--no-layer-sets", action="store_true")
    parser.add_argument("--xt-spacing-um", type=float, default=None)
    parser.add_argument("--no-xt-bump-region", action="store_true")
    parser.add_argument("--layer-spread-xt", action="store_true")
    parser.add_argument("--timeout", type=float, default=600.0)
    parser.add_argument("--route-budget", type=float, default=None)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--work-dir", type=Path, default=DEFAULT_WORK_ROOT)
    parser.add_argument("--specs-dir", type=Path, default=None)
    args = parser.parse_args()

    preset_cfg = BASELINE_PRESETS.get(args.preset, {})
    variant = args.variant or preset_cfg.get("variant", "d2d_hdi_even_dist")
    even_dist = args.even_dist or bool(preset_cfg.get("even_dist", False))
    xt_spacing_um = args.xt_spacing_um if args.xt_spacing_um is not None else preset_cfg.get("xt_spacing_um")
    xt_bump_region = (not args.no_xt_bump_region) and bool(preset_cfg.get("xt_bump_region", True))

    work_root = args.work_dir.resolve()
    cases = [r["row_id"] for r in list_cases()] if args.all else [args.case]
    results = []
    for c in cases:
        res = run_case(
            case_or_system=c,
            variant=variant,
            layers_arg=args.layers,
            strategy=args.strategy,
            route_mode=args.route_mode,
            corners=args.corners,
            pad_entry=args.pad_entry,
            even_dist=even_dist,
            distance_driven=args.distance_driven,
            use_layer_sets=not args.no_layer_sets,
            xt_spacing_um=xt_spacing_um,
            xt_bump_region=xt_bump_region,
            layer_spread_xt=args.layer_spread_xt,
            timeout=args.timeout,
            route_budget=args.route_budget,
            gui=args.gui,
            work_root=work_root,
            specs_root=args.specs_dir,
        )
        results.append(res)
    summary_path = work_root / "runs" / variant / "summary.json"
    summary_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.write_text(json.dumps(results, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
