"""Legalization: free parts from their global positions to the nearest legal spot (Tetris-like, minimal displacement).

Parts go in order: the parts in a `near` rule first (each after its target), so that they find room at their pad,
then the largest courtyards (a large part finds room before the small ones fill it), then by distance from the board
centre. Each one takes the legal spot of least displacement on rings around its global position, or around the target
pad when that is too far for the rule (snapped to the grid, four rotations, its own rotation preferred), keeping its
region and its near rules (either side) when it can (ring._search). Abacus row packing does not fit mixed-size PCB
parts; a nearest-spot search with the courtyard gaps does. Greedy: a part may find the spot at its pad taken by an
earlier one (2 of 43 near rules on the reference board); rip-up and repair belong to detailed placement (task 5).
"""
import math
from collections.abc import Mapping

from kicad_pnr.placement.constraints import Occupancy, Rules
from kicad_pnr.placement.geometry import box_at, pads_at
from kicad_pnr.placement.model import PlaceBoard, Pos
from kicad_pnr.placement.ring import _search


def legalize(board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos], step: float = 0.5,
             snap: float = 0.25) -> dict[str, Pos]:
    """Legal positions of the free parts, nearest to pos. Raises RuntimeError when a part finds no room."""
    parts = board.parts
    out: dict[str, Pos] = {r: (parts[r].x, parts[r].y, parts[r].rot) for r in rules.fixed}
    occ = Occupancy(board, rules)
    for r in out:
        occ.add(r, box_at(parts[r].shape, *out[r]))
    hints = {}
    for n in rules.near:
        hints.setdefault(n.part, n)
    related: dict[str, list] = {}
    for n in rules.near:
        related.setdefault(n.part, []).append(n)
        related.setdefault(n.ref, []).append(n)

    def pad_of(ref: str, num: str) -> tuple[float, float]:
        return next((px, py) for k, px, py in pads_at(parts[ref].shape, *out[ref]) if k == num)

    def target_pad(ref: str) -> tuple[float, float] | None:
        h = hints.get(ref)
        if h is None or h.ref not in out:
            return None
        return pad_of(h.ref, h.pad)

    def near_ok(ref: str, x: float, y: float, rot: float) -> bool:
        """Every near rule between ref and a placed part kept, ref on either side."""
        mine = pads_at(parts[ref].shape, x, y, rot)
        for n in related.get(ref, ()):
            if n.part == ref and n.ref in out:
                tx, ty = pad_of(n.ref, n.pad)
                if min(math.hypot(px - tx, py - ty) for _, px, py in mine) > n.max_mm:
                    return False
            elif n.ref == ref and n.part in out:
                tx, ty = next((px, py) for k, px, py in mine if k == n.pad)
                if min(math.hypot(px - tx, py - ty) for _, px, py in pads_at(parts[n.part].shape, *out[n.part])) \
                        > n.max_mm:
                    return False
        return True

    cx, cy = (rules.area[0] + rules.area[2]) / 2, (rules.area[1] + rules.area[3]) / 2

    def depth(ref: str) -> int:
        d, seen = 0, set()
        while ref in hints and ref not in seen:
            seen.add(ref)
            ref = hints[ref].ref
            d += 1
        return d

    def area(ref: str) -> float:
        b = parts[ref].shape.box
        return (b[2] - b[0]) * (b[3] - b[1])

    order = sorted((r for r in pos if r not in rules.fixed),
                   key=lambda r: (0 if r in related else 1, depth(r), -area(r),
                                  math.hypot(pos[r][0] - cx, pos[r][1] - cy), r))
    for ref in order:
        x, y, rot = pos[ref]
        t = target_pad(ref)
        sx, sy = (x, y) if t is None or math.hypot(x - t[0], y - t[1]) <= hints[ref].max_mm else t

        def score(px: float, py: float, prot: float) -> float:
            return math.hypot(px - x, py - y) + (0.0 if prot == rot else 0.05)

        best = _search(ref, sx, sy, board, rules, occ, step, snap, score, near_ok)
        if best is None:
            raise RuntimeError(f"no room for {ref}")
        out[ref] = best
        occ.add(ref, box_at(parts[ref].shape, *best))
    return out
