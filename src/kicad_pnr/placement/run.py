"""kicad-pnr place: the placement stages on a copy of the board, with a report and a picture.

Stages: read the board (locked copper as obstacles), constraints from [placement], then either the ring placer
(method = "ring") or global placement and legalization (method = "global"), then the orientation optimiser, the fit
check, and the outputs next to the board: <board>.place.kicad_pcb, <board>.place.md, <board>.place.png.
"""
import os
import time
from collections.abc import Mapping
from dataclasses import dataclass

from kicad_pnr.config import PnrConfig
from kicad_pnr.kicad.files import board_base
from kicad_pnr.placement.constraints import FitReport, Rules, build_rules, check_placement
from kicad_pnr.placement.cost import CostModel
from kicad_pnr.placement.global_place import global_place
from kicad_pnr.placement.io import read_place_board, write_placement
from kicad_pnr.placement.legalize import legalize
from kicad_pnr.placement.model import PlaceBoard, Pos
from kicad_pnr.placement.orient import optimise_orientation
from kicad_pnr.placement.ring import place_ring

RULE_KINDS: tuple[str, ...] = ("near", "edge", "keepout_under")


@dataclass(frozen=True)
class PlaceResult:
    output: str
    report: str
    picture: str
    fit: FitReport
    before: Mapping[str, float]
    after: Mapping[str, float]
    moved: int
    seconds: float


def place_positions(board: PlaceBoard, rules: Rules, method: str) -> dict[str, Pos]:
    start = {r: (p.x, p.y, p.rot) for r, p in board.parts.items()}
    pos = place_ring(board, rules) if method == "ring" else legalize(board, rules, global_place(board, rules, start))
    return optimise_orientation(board, rules, pos)


def _report(path: str, board_path: str, method: str, rules: Rules, before: Mapping[str, float],
            after: Mapping[str, float], fit: FitReport, moved: int, seconds: float) -> None:
    free = sum(1 for r in rules.block_of if r not in rules.fixed)
    lines = [f"# Placement of {os.path.basename(board_path)}", "",
             f"Method {method}, {free} free parts ({len(rules.fixed)} fixed, {len(rules.fixed_by_copper)} of them "
             f"by locked copper), {moved} moved, {seconds:.1f} s.", "", "| term | as read | placed |", "|---|---|---|"]
    for k in ("wire_mm", "crossings", "rules", "total"):
        lines.append(f"| {k} | {before[k]:.1f} | {after[k]:.1f} |")
    lines += ["", "## Rules", ""]
    counts = {"near": len(rules.near), "edge": len(rules.edge), "keepout_under": len(rules.keepout_under)}
    for kind in RULE_KINDS:
        lines.append(f"- {kind}: {fit.met[kind]} met, {counts[kind] - fit.met[kind]} violated")
    kinds: dict[str, int] = {}
    for v in fit.violations:
        kinds[v.kind] = kinds.get(v.kind, 0) + 1
    lines.append("- other checks: " + (", ".join(f"{k} {n}" for k, n in sorted(kinds.items())
                                                 if k not in RULE_KINDS) or "none broken"))
    if fit.violations:
        lines += ["", "## Violations", ""] + [f"- {v.kind}: {v.message}" for v in fit.violations[:200]]
    with open(path, "w") as fh:
        fh.write("\n".join(lines) + "\n")


def _picture(path: str, board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos], model: CostModel) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    from kicad_pnr.placement.geometry import box_at

    o = rules.outline
    fig, ax = plt.subplots(figsize=(max(4.0, (o[2] - o[0]) / 12), max(3.0, (o[3] - o[1]) / 12)), dpi=150)
    ax.add_patch(Rectangle((o[0], o[1]), o[2] - o[0], o[3] - o[1], fill=False, lw=1.0, ec="black"))
    for ob in board.obstacles:
        if ob.kind == "area":
            ax.add_patch(Rectangle((ob.x0, ob.y0), ob.x1 - ob.x0, ob.y1 - ob.y0, fc="#f4c7c3", ec="none"))
        else:
            ax.plot([ob.x0, ob.x1], [ob.y0, ob.y1], color="#e8a33d", lw=0.4)
    for c in rules.corridors:
        ax.add_patch(Rectangle((c[0], c[1]), c[2] - c[0], c[3] - c[1], fill=False, hatch="///", ec="#999999",
                               lw=0.3))
    for reg in rules.regions.values():
        ax.add_patch(Rectangle((reg[0], reg[1]), reg[2] - reg[0], reg[3] - reg[1], fill=False, ls="--", lw=0.3,
                               ec="#5b8def"))
    _, edges = model.net_edges(pos, model.net_pins)
    for _, x0, y0, x1, y1 in edges:
        ax.plot([x0, x1], [y0, y1], color="#bbbbbb", lw=0.2)
    blocks = sorted(rules.blocks)
    cmap = plt.get_cmap("tab20")
    for ref, p in pos.items():
        b = box_at(board.parts[ref].shape, *p)
        fixed = ref in rules.fixed
        colour = "#cccccc" if fixed else cmap(blocks.index(rules.block_of[ref]) % 20)
        ax.add_patch(Rectangle((b[0], b[1]), b[2] - b[0], b[3] - b[1], fc=colour, ec="black", lw=0.2,
                               alpha=0.6 if fixed else 0.9))
        if b[2] - b[0] > 2.5 or not fixed:
            ax.text((b[0] + b[2]) / 2, (b[1] + b[3]) / 2, ref, fontsize=2.5, ha="center", va="center")
    ax.set_xlim(o[0] - 1, o[2] + 1)
    ax.set_ylim(o[3] + 1, o[1] - 1)
    ax.set_aspect("equal")
    ax.set_title("free parts coloured by block, fixed in grey, locked copper orange", fontsize=6)
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


def place_board(board_path: str, config: PnrConfig) -> PlaceResult:
    """Places the free parts of board_path into <board>.place.kicad_pcb, with the report and the picture."""
    t0 = time.monotonic()
    board = read_place_board(board_path)
    rules = build_rules(board, config.placement)
    model = CostModel(board, rules)
    start = {r: (p.x, p.y, p.rot) for r, p in board.parts.items()}
    before = model.terms(start)
    pos = place_positions(board, rules, config.placement.method)
    after = model.terms(pos)
    fit = check_placement(board, rules, pos)
    base = board_base(board_path)
    out, report, picture = base + ".place.kicad_pcb", base + ".place.md", base + ".place.png"
    moved = {r: p for r, p in pos.items() if p != start[r]}
    write_placement(board_path, out, moved)
    seconds = time.monotonic() - t0
    _report(report, board_path, config.placement.method, rules, before, after, fit, len(moved), seconds)
    _picture(picture, board, rules, pos, model)
    return PlaceResult(out, report, picture, fit, before, after, len(moved), seconds)
