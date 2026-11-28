"""Orientation optimiser: local search over the four rotations of each free part, then exact enumeration of the
rotations of small clusters (up to 6 parts around one pin group: the same IC side).

A rotation is kept only when the part stays legal (Occupancy, the region kept when it was met) and the cost drops.
`rotate` = "none" turns nothing, "passives" only the passive parts.
"""
import itertools
from collections.abc import Mapping

from kicad_pnr.placement.constraints import Occupancy, Rules
from kicad_pnr.placement.cost import CostModel
from kicad_pnr.placement.geometry import Rect, box_at, inside, overlaps
from kicad_pnr.placement.model import PlaceBoard, Pos
from kicad_pnr.placement.ring import PASSIVE, ROTATIONS

CLUSTER_MAX: int = 6


def _turnable(rules: Rules, ref: str) -> bool:
    if ref in rules.fixed or rules.rotate == "none":
        return False
    return rules.rotate == "all" or bool(PASSIVE.match(ref))


def _occupancy(board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos]) -> Occupancy:
    occ = Occupancy(board, rules)
    for r, p in pos.items():
        occ.add(r, box_at(board.parts[r].shape, *p))
    return occ


def _legal(board: PlaceBoard, rules: Rules, occ: Occupancy, ref: str, p: Pos, keep_region: bool) -> bool:
    rect: Rect = box_at(board.parts[ref].shape, *p)
    return occ.free(ref, rect, region=keep_region)


def _in_region(board: PlaceBoard, rules: Rules, ref: str, p: Pos) -> bool:
    reg = rules.region_of(ref)
    return reg is None or inside(box_at(board.parts[ref].shape, *p), reg)


def optimise_orientation(board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos], model: CostModel | None = None,
                         passes: int = 4, clusters: bool = True) -> dict[str, Pos]:
    """pos with the free parts turned to lower the cost."""
    model = model or CostModel(board, rules)
    out = dict(pos)
    occ = _occupancy(board, rules, out)
    refs = sorted(r for r in out if _turnable(rules, r) and r in model.nets_of)
    for _ in range(passes):
        changed = False
        for ref in refs:
            ctx = model.context(out, [ref])
            best, best_cost = out[ref], ctx.cost(out)
            keep = _in_region(board, rules, ref, out[ref])
            occ.remove(ref)
            for rot in ROTATIONS:
                cand = (out[ref][0], out[ref][1], rot)
                if rot == out[ref][2] or not _legal(board, rules, occ, ref, cand, keep):
                    continue
                c = ctx.cost(out | {ref: cand})
                if c < best_cost - 1e-9:
                    best, best_cost = cand, c
            if best != out[ref]:
                out[ref] = best
                changed = True
            occ.add(ref, box_at(board.parts[ref].shape, *out[ref]))
        if not changed:
            break
    if clusters:
        for group in pin_groups(board, rules, model, out, refs):
            if len(group) >= 2:
                out = optimise_cluster(board, rules, out, group, model, occ)
    return out


def pin_groups(board: PlaceBoard, rules: Rules, model: CostModel, pos: Mapping[str, Pos],
               refs: list[str]) -> list[list[str]]:
    """Clusters of at most CLUSTER_MAX free parts attached to the same side of the same IC, in order along it."""
    by_key: dict[tuple[str, str], list[tuple[float, str]]] = {}
    xy = model.pin_xy(pos, board.parts)
    for ref in refs:
        atts = [a for a in model.att_of.get(ref, []) if a.ref == ref]
        if atts:
            ic = max(atts, key=lambda a: a.weight).target
        else:
            shared = [k for net in model.nets_of.get(ref, ()) for k in model.net_pins[net] if k[0] != ref]
            if not shared:
                continue
            ic = shared[0]
        part = board.parts[ic[0]]
        tx, ty = xy[ic]
        dx, dy = tx - pos[ic[0]][0], ty - pos[ic[0]][1]
        side = ("R" if dx > 0 else "L") if abs(dx) >= abs(dy) else ("B" if dy > 0 else "T")
        along = ty if side in "LR" else tx
        by_key.setdefault((part.ref, side), []).append((along, ref))
    out = []
    for key in sorted(by_key):
        items = [r for _, r in sorted(by_key[key])]
        for i in range(0, len(items), CLUSTER_MAX):
            out.append(items[i:i + CLUSTER_MAX])
    return out


def optimise_cluster(board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos], refs: list[str],
                     model: CostModel, occ: Occupancy | None = None) -> dict[str, Pos]:
    """The best legal combination of rotations of refs (4^n candidates, n <= CLUSTER_MAX)."""
    if len(refs) > CLUSTER_MAX:
        raise ValueError(f"cluster of {len(refs)} parts, at most {CLUSTER_MAX}")
    out = dict(pos)
    occ = occ or _occupancy(board, rules, out)
    for r in refs:
        occ.remove(r)
    options: dict[str, list[Pos]] = {}
    for r in refs:
        keep = _in_region(board, rules, r, out[r])
        options[r] = [c for c in ((out[r][0], out[r][1], rot) for rot in ROTATIONS)
                      if c == out[r] or _legal(board, rules, occ, r, c, keep)]
    ctx = model.context(out, refs)
    best = {r: out[r] for r in refs}
    best_cost = ctx.cost(out)
    for combo in itertools.product(*(options[r] for r in refs)):
        cand = dict(zip(refs, combo))
        rects = {r: box_at(board.parts[r].shape, *cand[r]) for r in refs}
        if any(_clash(rules, a, rects[a], b, rects[b]) for a, b in itertools.combinations(refs, 2)):
            continue
        c = ctx.cost(out | cand)
        if c < best_cost - 1e-9:
            best, best_cost = cand, c
    out.update(best)
    for r in refs:
        occ.add(r, box_at(board.parts[r].shape, *out[r]))
    return out


def _clash(rules: Rules, a: str, ra: Rect, b: str, rb: Rect) -> bool:
    return overlaps(ra, rb, rules.gap(a, b))
