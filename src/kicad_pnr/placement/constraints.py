"""Placement constraints from [placement] and from the board, and the fit check of a placement.

Fixed parts: the `fixed` list, the locked footprints, and the parts with locked copper ending on a pad. Blocks: the
`blocks` table, else the schematic sheets. Regions: `regions` per block, else (with `block_reach_mm`) the box of the
block's fixed parts other than connectors and holes, grown by the reach. Locked tracks, vias and rule areas that keep
footprints out are obstacles for the free parts: a part on the top side meets the copper of F.Cu (B.Cu on the bottom),
a part with through-hole pads the copper of every layer.
"""
import math
import re
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from types import MappingProxyType

from kicad_pnr.config import ConfigError, PlacementSettings
from kicad_pnr.placement.geometry import (Rect, box_at, grow, inside, overlaps, pads_at, point_rect_distance,
                                          segment_rect_distance)
from kicad_pnr.placement.model import Obstacle, PlaceBoard, Pos

# parts that do not anchor a block region: connectors, mounting holes, test points
NOT_ANCHOR = re.compile(r"(J|P|H|MH|TP)\d")


@dataclass(frozen=True)
class Near:
    part: str
    ref: str
    pad: str
    max_mm: float


@dataclass(frozen=True)
class Rules:
    fixed: frozenset[str]
    blocks: Mapping[str, tuple[str, ...]]
    block_of: Mapping[str, str]
    regions: Mapping[str, Rect]  # per block
    near: tuple[Near, ...]
    keepout_under: Mapping[str, float]  # part -> margin
    edge: Mapping[str, tuple[str, float]]  # part -> (side, max_mm)
    corridors: tuple[Rect, ...]
    plane_nets: frozenset[str]
    part_gap: float
    block_gap: float
    margin: float
    area: Rect  # outline shrunk by the margin
    outline: Rect
    crossing_weight: float = 1.0
    rotate: str = "all"
    fixed_by_copper: frozenset[str] = field(default_factory=frozenset)

    def region_of(self, ref: str) -> Rect | None:
        return self.regions.get(self.block_of.get(ref, ""))

    def gap(self, a: str, b: str) -> float:
        return self.part_gap if self.block_of.get(a) == self.block_of.get(b) else self.block_gap

    def area_of(self, ref: str) -> Rect:
        """Where the courtyard of ref must stay: the outline itself for a part with an edge rule."""
        return self.outline if ref in self.edge else self.area


def _known(key: str, ref: str, board: PlaceBoard) -> str:
    if ref not in board.parts:
        raise ConfigError(f"{key}: no footprint {ref!r} on the board")
    return ref


def build_rules(board: PlaceBoard, s: PlacementSettings) -> Rules:
    """The constraints of a board. Raises ConfigError for a reference, a pad or a block that the board lacks."""
    fixed = {_known("placement.fixed", r, board) for r in s.fixed}
    fixed |= {r for r, p in board.parts.items() if p.locked}
    by_copper = frozenset(board.copper_refs - fixed)
    fixed |= by_copper
    blocks: dict[str, list[str]] = {}
    block_of: dict[str, str] = {}
    if s.blocks is not None:
        for name, refs in s.blocks.items():
            for r in refs:
                _known(f"placement.blocks.{name}", r, board)
                block_of[r] = name
                blocks.setdefault(name, []).append(r)
        for r in board.parts:
            if r not in block_of:
                block_of[r] = r
                blocks[r] = [r]
    else:
        for r, p in board.parts.items():
            name = p.block or "root"
            block_of[r] = name
            blocks.setdefault(name, []).append(r)
    m = s.margin_mm
    o = board.outline
    area = (o[0] + m, o[1] + m, o[2] - m, o[3] - m)
    regions: dict[str, Rect] = {}
    for name, rect in s.regions.items():
        if name not in blocks:
            raise ConfigError(f"placement.regions.{name}: unknown block (blocks: {', '.join(sorted(blocks)[:20])})")
        regions[name] = rect
    if s.block_reach_mm is not None:
        for name, refs in blocks.items():
            if name in regions:
                continue
            anchors = [board.parts[r] for r in refs if r in fixed and not NOT_ANCHOR.match(r)]
            if not anchors or all(r in fixed for r in refs):
                continue
            boxes = [box_at(p.shape, p.x, p.y, p.rot) for p in anchors]
            reach = s.block_reach_mm
            regions[name] = (max(area[0], min(b[0] for b in boxes) - reach),
                             max(area[1], min(b[1] for b in boxes) - reach),
                             min(area[2], max(b[2] for b in boxes) + reach),
                             min(area[3], max(b[3] for b in boxes) + reach))
    near = []
    for i, n in enumerate(s.near):
        key = f"placement.near[{i}]"
        _known(f"{key}.part", n["part"], board)
        ref, _, pad = n["pad"].partition(".")
        _known(f"{key}.pad", ref, board)
        if pad not in {p.number for p in board.parts[ref].shape.pads}:
            raise ConfigError(f"{key}.pad: {ref} has no pad {pad!r}")
        near.append(Near(n["part"], ref, pad, n["max_mm"]))
    under = {_known(f"placement.keepout_under[{i}].part", k["part"], board): k["margin_mm"]
             for i, k in enumerate(s.keepout_under)}
    edge = {_known(f"placement.edge[{i}].part", e["part"], board): (e["side"], e["max_mm"])
            for i, e in enumerate(s.edge)}
    planes = frozenset(s.plane_nets if s.plane_nets is not None else board.zone_nets)
    return Rules(frozenset(fixed), MappingProxyType({k: tuple(v) for k, v in blocks.items()}),
                 MappingProxyType(block_of), MappingProxyType(regions), tuple(near), MappingProxyType(under),
                 MappingProxyType(edge), tuple(s.corridors), planes, s.part_gap_mm, s.block_gap_mm, m, area, o,
                 s.crossing_weight, s.rotate, by_copper)


def _obstacle_hits(o: Obstacle, rect: Rect) -> bool:
    if o.kind == "area":
        return overlaps(rect, (o.x0, o.y0, o.x1, o.y1))
    return segment_rect_distance(o.x0, o.y0, o.x1, o.y1, rect) < o.r


class Occupancy:
    """Placed courtyards and the board's obstacles, on a hash grid, for fast legality tests."""

    def __init__(self, board: PlaceBoard, rules: Rules, cell: float = 4.0) -> None:
        self.board, self.rules, self.cell = board, rules, cell
        self.rects: dict[str, Rect] = {}
        self._grid: dict[tuple[int, int], set[str]] = {}
        self._obst: dict[tuple[int, int], list[int]] = {}
        for i, o in enumerate(board.obstacles):
            lo = (min(o.x0, o.x1) - o.r, min(o.y0, o.y1) - o.r, max(o.x0, o.x1) + o.r, max(o.y0, o.y1) + o.r)
            for c in self._cells(lo):
                self._obst.setdefault(c, []).append(i)
        self._layer: dict[str, tuple[str | None, bool]] = {
            r: ("B.Cu" if p.side == "bottom" else "F.Cu", p.shape.tht) for r, p in board.parts.items()}

    def _cells(self, r: Rect) -> Iterable[tuple[int, int]]:
        c = self.cell
        for i in range(math.floor(r[0] / c), math.floor(r[2] / c) + 1):
            for j in range(math.floor(r[1] / c), math.floor(r[3] / c) + 1):
                yield i, j

    def add(self, ref: str, rect: Rect) -> None:
        self.remove(ref)
        self.rects[ref] = rect
        for c in self._cells(rect):
            self._grid.setdefault(c, set()).add(ref)

    def remove(self, ref: str) -> None:
        rect = self.rects.pop(ref, None)
        if rect is not None:
            for c in self._cells(rect):
                self._grid[c].discard(ref)

    def neighbours(self, rect: Rect, reach: float) -> set[str]:
        out: set[str] = set()
        for c in self._cells(grow(rect, reach)):
            out |= self._grid.get(c, set())
        return out

    def conflicts(self, ref: str, rect: Rect, first: bool = False, region: bool = True) -> list[tuple[str, str]]:
        """(kind, other) for every rule that rect, the courtyard of ref, breaks against what is placed."""
        out: list[tuple[str, str]] = []
        r = self.rules

        def hit(kind: str, other: str) -> bool:
            out.append((kind, other))
            return first

        if not inside(rect, r.area_of(ref)) and hit("outline", ""):
            return out
        reg = r.region_of(ref) if region else None
        if reg is not None and not inside(rect, reg) and hit("region", r.block_of[ref]):
            return out
        for k, c in enumerate(r.corridors):
            if overlaps(rect, c) and hit("corridor", str(k)):
                return out
        layer, tht = self._layer[ref]
        seen: set[int] = set()
        for c in self._cells(rect):
            for i in self._obst.get(c, ()):
                if i in seen:
                    continue
                seen.add(i)
                o = self.board.obstacles[i]
                if (tht or layer in o.layers) and _obstacle_hits(o, rect) and hit("copper", o.kind):
                    return out
        reach = max(r.part_gap, r.block_gap, max(r.keepout_under.values(), default=0.0))
        mine = r.keepout_under.get(ref)
        for other in sorted(self.neighbours(rect, reach) - {ref}):
            q = self.rects[other]
            if overlaps(rect, q, r.gap(ref, other)) and hit("overlap", other):
                return out
            if mine is not None and overlaps(grow(rect, mine), q) and hit("keepout_under", other):
                return out
            theirs = r.keepout_under.get(other)
            if theirs is not None and overlaps(rect, grow(q, theirs)) and hit("keepout_under", other):
                return out
        return out

    def free(self, ref: str, rect: Rect, region: bool = True) -> bool:
        return not self.conflicts(ref, rect, first=True, region=region)


@dataclass(frozen=True)
class Violation:
    kind: str
    ref: str
    message: str


@dataclass(frozen=True)
class FitReport:
    violations: tuple[Violation, ...]
    met: Mapping[str, int]  # rule kind -> rules met (near, edge, keepout_under)

    @property
    def ok(self) -> bool:
        return not self.violations


def pad_xy(board: PlaceBoard, pos: Mapping[str, Pos], ref: str, number: str) -> tuple[float, float]:
    p = board.parts[ref]
    for n, x, y in pads_at(p.shape, *pos[ref]):
        if n == number:
            return x, y
    raise KeyError(f"{ref} has no pad {number}")


def near_distance(board: PlaceBoard, pos: Mapping[str, Pos], n: Near) -> float:
    tx, ty = pad_xy(board, pos, n.ref, n.pad)
    p = board.parts[n.part]
    return min(math.hypot(x - tx, y - ty) for _, x, y in pads_at(p.shape, *pos[n.part]))


def edge_distance(rect: Rect, outline: Rect, side: str) -> float:
    return {"left": rect[0] - outline[0], "right": outline[2] - rect[2], "top": rect[1] - outline[1],
            "bottom": outline[3] - rect[3]}[side]


def check_placement(board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos]) -> FitReport:
    """Every broken rule of a placement: courtyard overlaps (with the gaps), outline, regions, corridors, locked
    copper, keep-out under parts, near and edge rules. Clashes between two fixed parts are the designer's and are
    not reported."""
    occ = Occupancy(board, rules)
    for ref in rules.fixed:
        occ.add(ref, box_at(board.parts[ref].shape, *pos[ref]))
    out: list[Violation] = []
    bad_under: set[str] = set()
    for ref in sorted(r for r in board.parts if r not in rules.fixed):
        rect = box_at(board.parts[ref].shape, *pos[ref])
        for kind, other in occ.conflicts(ref, rect):
            if kind == "keepout_under":
                owner, intruder = (ref, other) if ref in rules.keepout_under and other not in rules.keepout_under \
                    else (other, ref)
                bad_under.add(owner)
                out.append(Violation(kind, intruder, f"{intruder}: under {owner}"))
                continue
            out.append(Violation(kind, ref, f"{ref}: {kind} {other}".rstrip()))
        occ.add(ref, rect)
    for ref, margin in rules.keepout_under.items():
        if ref in rules.fixed:
            rect = grow(occ.rects[ref], margin)
            for other in occ.neighbours(rect, 0.0) & rules.fixed - {ref}:
                if overlaps(rect, occ.rects[other]):
                    bad_under.add(ref)
    met = {"near": 0, "edge": 0, "keepout_under": len(rules.keepout_under) - len(bad_under & set(rules.keepout_under))}
    for n in rules.near:
        d = near_distance(board, pos, n)
        if d <= n.max_mm + 1e-6:
            met["near"] += 1
        else:
            out.append(Violation("near", n.part, f"{n.part}: {d:.2f} mm from {n.ref}.{n.pad} (max {n.max_mm})"))
    for ref, (side, mx) in rules.edge.items():
        d = edge_distance(occ.rects[ref], rules.outline, side)
        if d <= mx + 1e-6:
            met["edge"] += 1
        else:
            out.append(Violation("edge", ref, f"{ref}: {d:.2f} mm from the {side} edge (max {mx})"))
    return FitReport(tuple(out), MappingProxyType(met))


def distance_to_rect(x: float, y: float, r: Rect) -> float:
    return point_rect_distance(x, y, r)
