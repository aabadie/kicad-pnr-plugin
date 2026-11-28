"""Placement cost at pin level: ratsnest wire length, ratsnest crossings and datasheet rule penalties.

Wire length: per signal net (plane nets left out), the minimum spanning tree of its pins. Crossings: pairs of
ratsnest edges of different nets that cross (a proxy for vias and layers). Rule penalties, per mm:
- decoupling capacitor (one ground pad, one rail pad): rail pad to the nearest IC pin of its rail, plus the amount by
  which the ground pad is nearer to that pin than the rail pad;
- `near` rule: the pad on the net of the target pad (any pad without a shared net) to the target pad; a series
  resistor without a rule: the end on a point-to-point net to an IC pin goes to that pin (its source);
- crystal (reference Y): each pad to the IC pin on its net.
"""
import math
import re
from collections.abc import Iterable, Mapping
from dataclasses import dataclass

import numpy as np

from kicad_pnr.placement.constraints import Rules
from kicad_pnr.placement.geometry import pads_at
from kicad_pnr.placement.model import PlaceBoard, Pos
from kicad_pnr.placement.ring import is_ground, is_ic, signal_nets

Edge = tuple[str, float, float, float, float]
PinKey = tuple[str, str]
DECAP_WEIGHT: float = 2.0
NEAR_WEIGHT: float = 2.0
SERIES_WEIGHT: float = 1.0
CRYSTAL_WEIGHT: float = 1.0


@dataclass(frozen=True)
class Attachment:
    kind: str  # "decap", "near", "series", "crystal"
    ref: str
    pad: str
    target: PinKey
    weight: float
    away_pad: str | None = None  # decap: the ground pad, which should not be nearer than pad


def crossings(edges: list[Edge], others: list[Edge] | None = None) -> int:
    """Proper crossings between edges of different nets: within edges, or (others given) between edges and
    others plus within edges."""
    if not edges:
        return 0
    a = np.array([e[1:] for e in edges], dtype=float)
    na = np.array([e[0] for e in edges])

    def count(p: np.ndarray, pn: np.ndarray, q: np.ndarray, qn: np.ndarray) -> np.ndarray:
        def side(o: np.ndarray, d: np.ndarray, r: np.ndarray) -> np.ndarray:
            return (d[..., 0] - o[..., 0]) * (r[..., 1] - o[..., 1]) - (d[..., 1] - o[..., 1]) * (r[..., 0] - o[..., 0])

        p0, p1 = p[:, None, 0:2], p[:, None, 2:4]
        q0, q1 = q[None, :, 0:2], q[None, :, 2:4]
        d1, d2 = side(q0, q1, p0), side(q0, q1, p1)
        d3, d4 = side(p0, p1, q0), side(p0, p1, q1)
        eps = 1e-9
        hit = (d1 * d2 < -eps) & (d3 * d4 < -eps)
        return hit & (pn[:, None] != qn[None, :])

    total = int(np.triu(count(a, na, a, na), 1).sum())
    if others:
        b = np.array([e[1:] for e in others], dtype=float)
        nb = np.array([e[0] for e in others])
        total += int(count(a, na, b, nb).sum())
    return total


def _mst(net: str, pts: list[tuple[float, float]]) -> tuple[float, list[Edge]]:
    n = len(pts)
    if n < 2:
        return 0.0, []
    xy = np.array(pts)
    inside = np.zeros(n, dtype=bool)
    inside[0] = True
    dist = np.hypot(xy[:, 0] - xy[0, 0], xy[:, 1] - xy[0, 1])
    parent = np.zeros(n, dtype=int)
    dist[0] = np.inf
    total = 0.0
    edges: list[Edge] = []
    for _ in range(n - 1):
        j = int(np.argmin(np.where(inside, np.inf, dist)))
        total += float(dist[j])
        i = int(parent[j])
        edges.append((net, float(xy[i, 0]), float(xy[i, 1]), float(xy[j, 0]), float(xy[j, 1])))
        inside[j] = True
        d = np.hypot(xy[:, 0] - xy[j, 0], xy[:, 1] - xy[j, 1])
        better = (~inside) & (d < dist)
        dist = np.where(better, d, dist)
        parent = np.where(better, j, parent)
        dist[j] = np.inf
    return total, edges


class CostModel:
    """The cost of placements of one board under its rules."""

    def __init__(self, board: PlaceBoard, rules: Rules) -> None:
        self.board, self.rules = board, rules
        self.net_pins: dict[str, list[PinKey]] = {}
        for ref, part in board.parts.items():
            for p in part.shape.pads:
                if signal_nets(p.net) and p.net not in rules.plane_nets:
                    self.net_pins.setdefault(p.net, []).append((ref, p.number))
        self.net_pins = {n: k for n, k in self.net_pins.items() if len(k) >= 2}
        self.nets_of: dict[str, set[str]] = {}
        for net, keys in self.net_pins.items():
            for ref, _ in keys:
                self.nets_of.setdefault(ref, set()).add(net)
        self.attachments = self._attachments()
        self.att_of: dict[str, list[Attachment]] = {}
        for a in self.attachments:
            self.att_of.setdefault(a.ref, []).append(a)
            self.att_of.setdefault(a.target[0], []).append(a)

    def _attachments(self) -> list[Attachment]:
        b, rules = self.board, self.rules
        parts = b.parts
        start = {r: (p.x, p.y, p.rot) for r, p in parts.items()}
        all_pins: dict[str, list[PinKey]] = {}
        for ref, part in parts.items():
            for p in part.shape.pads:
                if signal_nets(p.net):
                    all_pins.setdefault(p.net, []).append((ref, p.number))
        xy = self.pin_xy(start, parts)

        def nearest_ic_pin(ref: str, net: str) -> PinKey | None:
            cands = [k for k in all_pins.get(net, []) if k[0] != ref and is_ic(b, k[0])]
            if not cands:
                return None
            part = parts[ref]
            return min(cands, key=lambda k: math.hypot(xy[k][0] - part.x, xy[k][1] - part.y))

        out: list[Attachment] = []
        near_parts = set()
        for n in rules.near:
            near_parts.add(n.part)
            net = next((p.net for p in parts[n.ref].shape.pads if p.number == n.pad), "")
            pads = [p.number for p in parts[n.part].shape.pads if p.net == net and signal_nets(net)]
            pads = pads or [p.number for p in parts[n.part].shape.pads]
            for num in pads:
                out.append(Attachment("near", n.part, num, (n.ref, n.pad), NEAR_WEIGHT / len(pads)))
        for ref, part in parts.items():
            if ref in rules.fixed:
                continue
            pads = [p for p in part.shape.pads if signal_nets(p.net)]
            if ref.startswith("C") and len(pads) == 2 and sum(is_ground(p.net) for p in pads) == 1:
                rail = next(p for p in pads if not is_ground(p.net))
                gnd = next(p for p in pads if is_ground(p.net))
                pin = nearest_ic_pin(ref, rail.net)
                if pin is not None:
                    out.append(Attachment("decap", ref, rail.number, pin, DECAP_WEIGHT, gnd.number))
            elif ref.startswith("Y") and ref not in near_parts:
                for p in pads:
                    pin = nearest_ic_pin(ref, p.net)
                    if pin is not None:
                        out.append(Attachment("crystal", ref, p.number, pin, CRYSTAL_WEIGHT))
            elif re.match(r"R\d", ref) and len(pads) == 2 and ref not in near_parts:
                ends = []
                for p in pads:
                    keys = [k for k in all_pins.get(p.net, []) if k[0] != ref]
                    if len(keys) == 1 and is_ic(b, keys[0][0]) and p.net not in rules.plane_nets:
                        ends.append((p.number, keys[0]))
                if len(ends) == 1:
                    out.append(Attachment("series", ref, ends[0][0], ends[0][1], SERIES_WEIGHT))
        return out

    @staticmethod
    def pin_xy(pos: Mapping[str, Pos], parts: Mapping) -> dict[PinKey, tuple[float, float]]:
        out: dict[PinKey, tuple[float, float]] = {}
        for ref, p in pos.items():
            for num, x, y in pads_at(parts[ref].shape, *p):
                out[(ref, num)] = (x, y)
        return out

    def _xy(self, pos: Mapping[str, Pos], refs: Iterable[str]) -> dict[PinKey, tuple[float, float]]:
        return self.pin_xy({r: pos[r] for r in refs}, self.board.parts)

    def net_edges(self, pos: Mapping[str, Pos], nets: Iterable[str]) -> tuple[float, list[Edge]]:
        nets = list(nets)
        refs = {k[0] for n in nets for k in self.net_pins[n]}
        xy = self._xy(pos, refs)
        total, edges = 0.0, []
        for n in sorted(nets):
            length, e = _mst(n, [xy[k] for k in self.net_pins[n]])
            total += length
            edges += e
        return total, edges

    def rule_penalty(self, pos: Mapping[str, Pos], atts: Iterable[Attachment] | None = None) -> float:
        atts = list(self.attachments if atts is None else atts)
        if not atts:
            return 0.0
        xy = self._xy(pos, {a.ref for a in atts} | {a.target[0] for a in atts})
        total = 0.0
        for a in atts:
            px, py = xy[(a.ref, a.pad)]
            tx, ty = xy[a.target]
            d = math.hypot(px - tx, py - ty)
            total += a.weight * d
            if a.away_pad is not None:
                gx, gy = xy[(a.ref, a.away_pad)]
                total += a.weight * max(0.0, d - math.hypot(gx - tx, gy - ty))
        return total

    def terms(self, pos: Mapping[str, Pos]) -> dict[str, float]:
        wire, edges = self.net_edges(pos, self.net_pins)
        cross = crossings(edges)
        rules = self.rule_penalty(pos)
        return {"wire_mm": wire, "crossings": float(cross), "rules": rules,
                "total": wire + self.rules.crossing_weight * cross + rules}

    def total(self, pos: Mapping[str, Pos]) -> float:
        return self.terms(pos)["total"]

    def context(self, pos: Mapping[str, Pos], refs: Iterable[str]) -> "LocalContext":
        """The part of the cost that does not change while only refs move or turn."""
        refs = set(refs)
        nets = set().union(*(self.nets_of.get(r, set()) for r in refs)) if refs else set()
        _, others = self.net_edges(pos, set(self.net_pins) - nets)
        atts = {id(a): a for r in refs for a in self.att_of.get(r, [])}
        return LocalContext(self, nets, others, list(atts.values()))


@dataclass
class LocalContext:
    model: CostModel
    nets: set[str]
    others: list[Edge]
    atts: list[Attachment]

    def cost(self, pos: Mapping[str, Pos]) -> float:
        """The total cost minus a constant, for placements that differ only on the parts of this context."""
        wire, edges = self.model.net_edges(pos, self.nets)
        cross = crossings(edges, self.others)
        return wire + self.model.rules.crossing_weight * cross + self.model.rule_penalty(pos, self.atts)


def ratsnest(board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos]) -> list[Edge]:
    model = CostModel(board, rules)
    return model.net_edges(pos, model.net_pins)[1]
