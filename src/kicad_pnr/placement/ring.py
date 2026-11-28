"""Greedy ring placer (the F7 generator's place.py, generalised): each free part goes next to the pads it connects to.

Decoupling capacitors (one ground pad, one rail pad) are spread over the rail pins of the ICs of their block, one pin
each before any pin gets a second one. A part with a `near` rule goes next to that pad. Every other part is pulled
towards the placed pads of its signal nets. For each part, the free spots of a few rings around its target are compared
on wire length, with the four rotations; the spots that keep its region and its `near` distance are tried first.
"""
import math
import re
from collections.abc import Mapping

from kicad_pnr.placement.constraints import Near, Occupancy, Rules
from kicad_pnr.placement.geometry import Rect, box_at, pads_at
from kicad_pnr.placement.model import PlaceBoard, Pos

PASSIVE = re.compile(r"(R|C|D|TP|L|FB)\d")
ROTATIONS: tuple[float, ...] = (0.0, 90.0, 180.0, 270.0)


def is_ground(net: str) -> bool:
    return "GND" in net.upper()


IC = re.compile(r"(U|IC)\d")
NOT_IC = re.compile(r"(J|P|H|MH|SW|TP|Y|X|Q|LED)\d")


def is_ic(board: PlaceBoard, ref: str) -> bool:
    """An integrated circuit: reference U or IC, or another active part with 5 pads or more."""
    if IC.match(ref):
        return True
    return not PASSIVE.match(ref) and not NOT_IC.match(ref) and len(board.parts[ref].shape.pads) >= 5


def signal_nets(net: str) -> bool:
    return bool(net) and not net.startswith("unconnected")


def place_ring(board: PlaceBoard, rules: Rules, step: float = 0.5, snap: float = 0.25) -> dict[str, Pos]:
    """ref -> (x, y, rotation) for every part (fixed ones unchanged). Raises RuntimeError when a part finds no room."""
    parts = board.parts
    pos: dict[str, Pos] = {r: (parts[r].x, parts[r].y, parts[r].rot) for r in rules.fixed}
    occ = Occupancy(board, rules)
    for r in pos:
        occ.add(r, box_at(parts[r].shape, *pos[r]))
    padnets = {(r, p.number): p.net for r, part in parts.items() for p in part.shape.pads}
    net_pads: dict[str, list[tuple[str, str]]] = {}
    for (ref, num), net in padnets.items():
        if signal_nets(net):
            net_pads.setdefault(net, []).append((ref, num))
    pad_xy: dict[tuple[str, str], tuple[float, float]] = {}

    def add_pads(ref: str) -> None:
        for num, px, py in pads_at(parts[ref].shape, *pos[ref]):
            pad_xy[(ref, num)] = (px, py)

    for r in pos:
        add_pads(r)
    hints: dict[str, Near] = {}
    for n in rules.near:
        hints.setdefault(n.part, n)
    claims: dict[tuple[str, str], int] = {}

    def nets_of(ref: str) -> set[str]:
        return {p.net for p in parts[ref].shape.pads if signal_nets(p.net)}

    def rail_pin(ref: str) -> tuple[str, str, str] | None:
        """For a decoupling capacitor: (IC, pad number, rail net) of the least served rail pin of its block."""
        if not ref.startswith("C"):
            return None
        nets = nets_of(ref)
        grounds = {n for n in nets if is_ground(n)}
        if len(nets) != 2 or len(grounds) != 1:
            return None
        rail = next(iter(nets - grounds))
        best: tuple[int, int, str, str] | None = None
        for mate in rules.blocks[rules.block_of[ref]]:
            if mate not in pos or not is_ic(board, mate):
                continue
            nums = sorted({p.number for p in parts[mate].shape.pads if p.net == rail}, key=lambda n: (len(n), n))
            for k, n in enumerate(nums):
                cand = (claims.get((mate, n), 0), k, mate, n)
                if best is None or cand < best:
                    best = cand
        return None if best is None else (best[2], best[3], rail)

    def outward(ic: str, px: float, py: float) -> tuple[float, float]:
        x0, y0, x1, y1 = occ.rects[ic]
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        if abs(px - cx) / max(x1 - x0, 1e-6) > abs(py - cy) / max(y1 - y0, 1e-6):
            return (x1 + 1.0 if px > cx else x0 - 1.0), py
        return px, (y1 + 1.0 if py > cy else y0 - 1.0)

    def target(ref: str) -> tuple[tuple[float, float] | None, int, tuple[str, str, str] | None]:
        h = hints.get(ref)
        if h is not None and h.ref in pos:
            net = padnets.get((h.ref, h.pad), "")
            return pad_xy[(h.ref, h.pad)], 99, (h.ref, h.pad, net if net in nets_of(ref) else "")
        rp = rail_pin(ref)
        if rp:
            ic, num, _ = rp
            return outward(ic, *pad_xy[(ic, num)]), 99, rp
        sig = nets_of(ref) - rules.plane_nets
        pts = [pad_xy[k] for net in sig for k in net_pads.get(net, []) if k[0] != ref and k in pad_xy]
        if pts:
            return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)), len(pts), None
        mates = [m for m in rules.blocks[rules.block_of[ref]] if m in pos and not PASSIVE.match(m)]
        if mates:
            r = occ.rects[mates[0]]
            return ((r[0] + r[2]) / 2, (r[1] + r[3]) / 2), 0, None
        return None, 0, None

    def wirelength(ref: str, x: float, y: float, rot: float, rp: tuple[str, str, str] | None) -> float:
        total = 0.0
        for num, px, py in pads_at(parts[ref].shape, x, y, rot):
            net = padnets.get((ref, num), "")
            if not signal_nets(net):
                continue
            if rp and net == rp[2]:
                tx, ty = pad_xy[(rp[0], rp[1])]
                total += 3.0 * math.hypot(px - tx, py - ty)
                continue
            if net in rules.plane_nets:
                continue
            ds = [math.hypot(px - q[0], py - q[1]) for k in net_pads.get(net, []) if k[0] != ref
                  for q in (pad_xy.get(k),) if q]
            if ds:
                total += min(ds)
        return total

    def near_ok(ref: str, x: float, y: float, rot: float) -> bool:
        h = hints.get(ref)
        if h is None or h.ref not in pos:
            return True
        tx, ty = pad_xy[(h.ref, h.pad)]
        return min(math.hypot(px - tx, py - ty) for _, px, py in pads_at(parts[ref].shape, x, y, rot)) <= h.max_mm

    pending = [r for r in parts if r not in pos]
    area = {r: (parts[r].shape.box[2] - parts[r].shape.box[0]) * (parts[r].shape.box[3] - parts[r].shape.box[1])
            for r in pending}
    centre = ((rules.area[0] + rules.area[2]) / 2, (rules.area[1] + rules.area[3]) / 2)
    while pending:
        scored = []
        for rf in pending:
            if rf in hints and hints[rf].ref in pending:
                continue  # placed after the part its rule points at
            tgt, n, rp = target(rf)
            rank = 0 if rf in hints else (1 if rp else 2)
            kind = 2 if rf.startswith("TP") else (1 if PASSIVE.match(rf) else 0)
            scored.append(((0 if tgt else 1, kind, rank, -n, -area[rf], rf), rf, tgt, rp))
        if not scored:
            scored = [((0,), pending[0], None, None)]  # a cycle of near rules: break it
        scored.sort()
        _, ref, tgt, rp = scored[0]
        pending.remove(ref)
        tx, ty = tgt if tgt else centre
        best = _search(ref, tx, ty, board, rules, occ, step, snap,
                       lambda x, y, r: wirelength(ref, x, y, r, rp), near_ok)
        if best is None:
            raise RuntimeError(f"no room for {ref}")
        pos[ref] = best
        occ.add(ref, box_at(parts[ref].shape, *best))
        add_pads(ref)
        if rp and ref not in hints:
            claims[(rp[0], rp[1])] = claims.get((rp[0], rp[1]), 0) + 1
    return pos


def _search(ref: str, tx: float, ty: float, board: PlaceBoard, rules: Rules, occ: Occupancy, step: float,
            snap: float, score_of, near_ok) -> Pos | None:
    """The best free spot on rings around (tx, ty): first keeping the region and the near rule, then the near rule
    only, then the region only, then neither."""
    shape = board.parts[ref].shape
    region = rules.region_of(ref)
    tries = [(True, True), (False, True), (True, False), (False, False)]
    if region is None:
        tries = [(False, True), (False, False)]
    max_ring = int(max(rules.area[2] - rules.area[0], rules.area[3] - rules.area[1]) / step) + 1
    for use_region, use_near in tries:
        best: tuple[float, float, float, float] | None = None
        found_ring = None
        for ring in range(0, max_ring):
            if found_ring is not None and ring > found_ring + 3:
                break
            d = ring * step
            n = 1 if ring == 0 else max(8, int(2 * math.pi * d / step))
            for k in range(n):
                cx = round((tx + d * math.cos(2 * math.pi * k / n)) / snap) * snap
                cy = round((ty + d * math.sin(2 * math.pi * k / n)) / snap) * snap
                for rot in ROTATIONS:
                    rr: Rect = box_at(shape, cx, cy, rot)
                    if use_near and not near_ok(ref, cx, cy, rot):
                        continue
                    if not occ.free(ref, rr, region=use_region):
                        continue
                    score = score_of(cx, cy, rot) + 0.3 * d
                    if best is None or score < best[0]:
                        best = (score, cx, cy, rot)
                    if found_ring is None:
                        found_ring = ring
            if use_near and found_ring is None and ring * step > 20.0:
                break  # a near rule is never met this far
        if best is not None:
            return best[1], best[2], best[3]
    return None


def positions(board: PlaceBoard) -> Mapping[str, Pos]:
    """The placement of the board as read."""
    return {r: (p.x, p.y, p.rot) for r, p in board.parts.items()}
