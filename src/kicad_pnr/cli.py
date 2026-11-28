"""Command line: python3 -m kicad_pnr check|run|place|review BOARD (design 6.1). Exit codes: 0 complete, 1 partial
(place: rules broken; review: a split crossing far from any allowed crossing), 2 stopped."""
import argparse
import os
from dataclasses import replace

from kicad_pnr.config import ConfigError, PnrConfig, load_config
from kicad_pnr.kicad.files import ProjectFileError
from kicad_pnr.pipeline import check_board_file, run_pipeline


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="kicad-pnr", description="Route a KiCad board whose critical nets are routed "
                                                              "and locked by hand, then check it with the KiCad DRC.")
    sub = p.add_subparsers(dest="command", required=True)
    c = sub.add_parser("check", help="what is fixed, which critical nets are ready, what blocks a run")
    c.add_argument("board")
    c.add_argument("--config", help="configuration file (default: <board>.pnr.toml next to the board)")
    r = sub.add_parser("run", help="route the board and write <board>.pnr.kicad_pcb and a report")
    r.add_argument("board")
    r.add_argument("--config", help="configuration file (default: <board>.pnr.toml next to the board)")
    r.add_argument("--in-place", action="store_true", help="overwrite the board, after a timestamped backup")
    r.add_argument("--engines", help="comma-separated engine chain, e.g. freerouting,pathfinder")
    r.add_argument("--seed", type=int)
    r.add_argument("--attempts", type=int)
    pl = sub.add_parser("place", help="place the free parts into <board>.place.kicad_pcb, with a report and a PNG")
    pl.add_argument("board")
    pl.add_argument("--config", help="configuration file (default: <board>.pnr.toml next to the board)")
    pl.add_argument("--method", choices=("global", "ring"), help="override placement.method")
    rv = sub.add_parser("review", help="split crossings of the split-aware nets over their reference planes")
    rv.add_argument("board")
    rv.add_argument("--config", help="configuration file (default: <board>.pnr.toml next to the board)")
    rv.add_argument("--nets", help="comma-separated net patterns (default: routing.split_aware_nets)")
    rv.add_argument("--fill", action="store_true", help="fill the zones first (always done when one is not filled)")
    return p


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    # the engines run in their own work folders (Freerouting with cwd set there): paths must not be relative
    args.board = os.path.abspath(args.board)
    if args.config:
        args.config = os.path.abspath(args.config)
    if not os.path.exists(args.board):
        print(f"error: {args.board}: board not found")
        return 2
    try:
        config = load_config(args.board, args.config)
    except ConfigError as e:
        print(f"error: {e}")
        return 2
    if args.command == "check":
        try:
            rep = check_board_file(args.board, config)
        except ProjectFileError as e:
            print(f"error: {e}")
            return 2
        for b in rep.blocking:
            print(f"blocking: {b}")
        for w in rep.warnings:
            print(f"warning: {w}")
        print(f"complete nets: {len(rep.complete_nets)}, backbone nets: {len(rep.backbone_nets)}, "
              f"fixed footprints: {len(rep.fixed_footprints)}")
        return 2 if rep.blocking else 0
    if args.command == "place":
        return _place(args, config)
    if args.command == "review":
        return _review(args, config)
    run = config.run
    if args.engines:
        run = replace(run, engines=tuple(e.strip() for e in args.engines.split(",") if e.strip()))
    if args.seed is not None:
        run = replace(run, seed=args.seed)
    if args.attempts is not None:
        run = replace(run, attempts=args.attempts)
    summary = run_pipeline(args.board, replace(config, run=run), in_place=args.in_place)
    status = {0: "complete", 1: "partial", 2: "stopped"}.get(summary.exit_code, "stopped")
    print(f"{status}: output {summary.output or 'none'}")
    if summary.run_dir:
        print(f"report: {os.path.join(summary.run_dir, 'report.md')}")
    if summary.error:
        print(f"error: {summary.error.strip().splitlines()[-1]}")
    if summary.accept:
        for p in summary.accept.problems[:20]:
            print(f"problem: {p.kind}: {p.message}")
    return summary.exit_code


def _place(args: argparse.Namespace, config: PnrConfig) -> int:
    from kicad_pnr.placement.run import place_board

    if args.method:
        config = replace(config, placement=replace(config.placement, method=args.method))
    try:
        res = place_board(args.board, config)
    except (ConfigError, ProjectFileError, RuntimeError) as e:
        print(f"error: {e}")
        return 2
    print(f"placed: {res.moved} parts moved, output {res.output}")
    print(f"wire {res.before['wire_mm']:.0f} -> {res.after['wire_mm']:.0f} mm, crossings "
          f"{res.before['crossings']:.0f} -> {res.after['crossings']:.0f}, rules {res.after['rules']:.1f}")
    print(f"report: {res.report}, picture: {res.picture}")
    for v in res.fit.violations[:20]:
        print(f"violation: {v.kind}: {v.message}")
    return 1 if res.fit.violations else 0


def _review(args: argparse.Namespace, config: PnrConfig) -> int:
    from kicad_pnr.kicad.planes import review_splits

    r = config.routing
    patterns = [p.strip() for p in args.nets.split(",") if p.strip()] if args.nets else list(r.split_aware_nets)
    if not patterns:
        print("error: no split-aware nets: set routing.split_aware_nets or give --nets")
        return 2
    rev = review_splits(args.board, patterns, r.reference_layer, r.split_crossings, r.split_allow_mm, args.fill)
    print("reference planes: " + ", ".join(f"{k} over {v or 'none'}" for k, v in rev.reference.items()))
    if r.split_crossings is None:
        print(f"stitching capacitors: {len(rev.stitches)} " + " ".join(name for name, _, _ in rev.stitches))
    for net in sorted(rev.lengths):
        cs = [c for c in rev.crossings if c.net == net]
        vs = [v for v in rev.voids if v.net == net]
        parts = [f"split {c.nets[0]}/{c.nets[1]} under {c.layer} at ({c.x:.1f}, {c.y:.1f})"
                 f"{' covered' if c.covered else ''}" for c in cs]
        parts += [f"void of {v.length_mm:.2f} mm under {v.layer} at ({v.x:.1f}, {v.y:.1f})" for v in vs]
        print(f"  {net:24s} {rev.lengths[net]:7.1f} mm  {'; '.join(parts) if parts else 'ok'}")
    print(f"split crossings {len(rev.crossings)}, covered {len(rev.crossings) - len(rev.uncovered)} (within "
          f"{r.split_allow_mm:g} mm of an allowed crossing), voids {len(rev.voids)}, nets "
          f"{len(rev.lengths)}")
    return 1 if rev.uncovered else 0
