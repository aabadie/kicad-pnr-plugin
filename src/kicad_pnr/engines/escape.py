"""Escape routing of fine-pitch parts (QFN, QFP, BGA) before the main router, as a min-cost network flow.

For each part of [escape] parts, the escape region is its courtyard grown by escape.margin_mm. Every signal pin
sends one unit of flow from its pad to the edge of the region, on its own layer or through a via on the other one
when the channels between the pads are full; a pin of a plane net (a net with a copper zone on a layer other than
the pad's) ends in a via into its plane instead, inside its own pad when the pad is large enough (exposed pad). The
grid pitch is the pad pitch divided by the largest whole number that keeps it at least the routing width plus the
clearance, with a node on a pad centre, so the channels between pads are counted exactly at the net class width and
clearance. The flow (engines/gridflow.py) is solved with scipy.optimize.milp; a pin that cannot escape pays a slack
cost instead of making the problem infeasible. Pins already joined to copper, pins without a net or alone on their
net, and the complete critical nets are left alone.

The result is a ChangeSet of tracks and vias that the pipeline adds as locked pre-routes before the main router.
"""
import dataclasses
import math
from dataclasses import dataclass

import numpy as np

from kicad_pnr.config import PnrConfig
from kicad_pnr.engines.gridflow import (LAYERS, Commodity, Group, Shape, distance, free_masks, grid_over,
                                        keepout_masks, nearest_point, net_rules, shapes_of, solve, touches, via_mask)
from kicad_pnr.model import Box, BoardModel, ChangeSet, PadInfo
from kicad_pnr.stages.check import critical_nets

SLACK_COST: float = 1000.0


@dataclass(frozen=True)
class EscapeResult:
    changes: ChangeSet
    escaped: dict[str, tuple[int, int]]
    notes: tuple[str, ...]


def pad_pitch(pads: list[PadInfo]) -> float | None:
    """The smallest distance between two pad centres on one row or column, or None for a single pad."""
    best: float | None = None
    for a in range(len(pads)):
        for b in range(a + 1, len(pads)):
            dx, dy = abs(pads[a].x - pads[b].x), abs(pads[a].y - pads[b].y)
            d = dx if dy < 1e-6 else dy if dx < 1e-6 else None
            if d is not None and d > 1e-6 and (best is None or d < best):
                best = d
    return best


def plane_nets(model: BoardModel) -> dict[str, frozenset[str]]:
    """Net -> the copper layers of its zones (rule areas excluded)."""
    out: dict[str, set[str]] = {}
    for z in model.zones:
        if not z.rule_area and z.net:
            out.setdefault(z.net, set()).update(z.layers)
    return {n: frozenset(v) for n, v in out.items()}


def _pad_shape(p: PadInfo) -> Shape:
    return Shape(p.net, frozenset(LAYERS.index(n) for n in p.layers if n in LAYERS), box=p.box, pad=True)


def _escape_part(model: BoardModel, config: PnrConfig, ref: str, shapes: list[Shape],
                 notes: list[str]) -> tuple[ChangeSet, int, int]:
    fp = next((f for f in model.footprints if f.ref == ref), None)
    if fp is None or fp.courtyard is None:
        notes.append(f"escape: {ref} not found or without a courtyard, skipped")
        return ChangeSet(), 0, 0
    complete, _ = critical_nets(model, config)
    planes = plane_nets(model)
    count: dict[str, int] = {}
    for p in model.pads:
        if p.net:
            count[p.net] = count.get(p.net, 0) + 1
    pads = [p for p in model.pads if p.ref == ref and p.layers]
    routed_shapes = [s for s in shapes if not s.pad]
    todo: list[PadInfo] = []
    for p in pads:
        if not p.net or count.get(p.net, 0) < 2 or p.net in complete:
            continue
        me = _pad_shape(p)
        if any(s.net == p.net and touches(me, s) for s in routed_shapes):
            continue
        todo.append(p)
    if not todo:
        notes.append(f"escape: {ref} has no pin to escape")
        return ChangeSet(), 0, 0
    widths = config.routing.autoroute_width
    clr_of = {n: net_rules(model, widths, n)[1] for n in {s.net for s in shapes}}
    need = max(sum(net_rules(model, widths, p.net)) for p in todo)
    clr_max = max(net_rules(model, widths, p.net)[1] for p in todo)
    pitch0 = pad_pitch(pads)
    pitch = pitch0 / math.floor(pitch0 / need) if pitch0 and pitch0 >= need else need
    region = fp.courtyard.grow(config.escape.margin_mm)
    anchor = min(pads, key=lambda p: (p.x, p.y))
    grid = grid_over(region, pitch, anchor.x, anchor.y)
    track_ok, via_free = keepout_masks(grid, model, 0.3)
    default = model.net_classes.get("Default")
    via_d = config.routing.via_diameter_mm or (default.via_diameter if default else 0.6)
    via_drill = config.routing.via_drill_mm or (default.via_drill if default else 0.3)
    edge = np.zeros((grid.ny, grid.nx), dtype=bool)
    edge[0, :] = edge[-1, :] = edge[:, 0] = edge[:, -1] = True
    by_net: dict[str, list[PadInfo]] = {}
    for p in todo:
        by_net.setdefault(p.net, []).append(p)
    comms: list[Commodity] = []
    order: list[PadInfo] = []
    for net, ps in sorted(by_net.items()):
        w, clr = net_rules(model, widths, net)
        w = min(w, pitch - clr_max)
        reach = np.full((grid.ny, grid.nx), np.inf)
        for p in ps:
            reach = np.minimum(reach, distance(_pad_shape(p), grid.xs, grid.ys))
        b = region
        to_edge = max(min(p.box.x0 - b.x0, b.x1 - p.box.x1, p.box.y0 - b.y0, b.y1 - p.box.y1) for p in ps)
        near = reach <= max(to_edge, 0.0) + 2.0 * pitch + 1e-6
        allowed = free_masks(grid, shapes, net, w / 2, clr, clr_of) & track_ok & near[None]
        via_ok = via_mask(grid, shapes, net, via_d / 2, clr, clr_of) & via_free
        layers = {LAYERS.index(n) for p in ps for n in p.layers if n in LAYERS}
        plane = bool(planes.get(net, frozenset()) - {LAYERS[L] for L in layers})
        groups = []
        for p in ps:
            s = _pad_shape(p)
            d = distance(s, grid.xs, grid.ys)
            attach = []
            for L in s.layers:
                for j, i in zip(*np.nonzero((d <= 0.75 * pitch) & allowed[L])):
                    x, y = grid.xy(int(j), int(i))
                    attach.append((L, int(j), int(i), *nearest_point(s, x, y)))
            groups.append(Group(attach, SLACK_COST))
            order.append(p)
            if plane and p.box.width >= via_d + 2 * clr and p.box.height >= via_d + 2 * clr:
                inner = p.box.grow(-via_d / 2)
                own = (grid.xs >= inner.x0) & (grid.xs <= inner.x1) & (grid.ys >= inner.y0) & (grid.ys <= inner.y1)
                foreign = via_mask(grid, [t for t in shapes if t.net != net], net, via_d / 2, clr, clr_of)
                via_ok = via_ok | (own & foreign & via_free)
        if plane:
            sinks = [(L, int(j), int(i)) for L in sorted(layers) for j, i in zip(*np.nonzero(allowed[L] & via_ok))]
            comms.append(Commodity(net, w, allowed, via_ok, groups, sink_vias=sinks))
        else:
            sinks = [(L, int(j), int(i), *grid.xy(int(j), int(i))) for L in (0, 1)
                     for j, i in zip(*np.nonzero(edge & allowed[L]))]
            comms.append(Commodity(net, w, allowed, via_ok, groups, sink_nodes=sinks))
    res = solve(grid, comms, via_d, via_drill, clr_max, 10.0 * pitch, config.escape.time_limit_s)
    escaped = sum(res.routed)
    lost = [f"{p.number}({p.net})" for p, ok in zip(order, res.routed) if not ok]
    notes.append(f"escape: {ref} {escaped}/{len(order)} pin(s) escaped on a {grid.nx} x {grid.ny} grid of "
                 f"{pitch:g} mm, {len(res.vias)} via(s), {res.status}"
                 + (f"; not escaped: {', '.join(lost[:20])}" if lost else ""))
    return ChangeSet(tracks=res.tracks, vias=res.vias), escaped, len(order)


def escape_routes(model: BoardModel, config: PnrConfig) -> EscapeResult:
    """Escape routes of every part of config.escape.parts (none when escape is disabled); the copper of a part's
    escapes is an obstacle for the next part."""
    if not config.escape.enabled:
        return EscapeResult(ChangeSet(), {}, ())
    shapes = shapes_of(model)
    notes: list[str] = []
    escaped: dict[str, tuple[int, int]] = {}
    total = ChangeSet()
    for ref in config.escape.parts:
        ch, n, of = _escape_part(model, config, ref, shapes, notes)
        escaped[ref] = (n, of)
        total = total.merged(ch)
        shapes = shapes + [Shape(t.net, frozenset({LAYERS.index(t.layer)}), seg=(t.x0, t.y0, t.x1, t.y1),
                                 half=t.width / 2) for t in ch.tracks]
        shapes = shapes + [Shape(v.net, frozenset({0, 1}), seg=(v.x, v.y, v.x, v.y), half=v.diameter / 2)
                           for v in ch.vias]
    return EscapeResult(total, escaped, tuple(notes))
