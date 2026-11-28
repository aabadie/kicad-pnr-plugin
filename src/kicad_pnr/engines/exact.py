"""Exact solver for small repair windows: the unconnected components of each net inside a window are joined by a 0/1
multi-commodity flow on a coarse grid (engines/gridflow.py), solved by HiGHS with a time limit.

One commodity per connection (a minimum spanning tree over the components of a net that reach into the window),
two layers and through vias. Nets with a copper zone (planes, joined by their fill) and the complete critical nets
are left alone, and nothing is ripped up: the solver only adds copper in the free space. A window with more
connections than the limit, or without a solution, gives no change.
"""
import math
import time
from dataclasses import dataclass

import numpy as np

from kicad_pnr.config import PnrConfig
from kicad_pnr.engines.base import EngineResult, RouteJob
from kicad_pnr.engines.gridflow import (Commodity, Group, Shape, free_masks, grid_over, keepout_masks, net_rules,
                                        shape_box, shapes_of, solve, touches, via_mask, distance, nearest_point)
from kicad_pnr.model import Box, BoardModel, ChangeSet
from kicad_pnr.stages.check import critical_nets


@dataclass(frozen=True)
class ExactResult:
    changes: ChangeSet
    connections: int
    routed: int
    status: str
    notes: tuple[str, ...]


def components(shapes: list[Shape]) -> list[list[Shape]]:
    """Groups the shapes of one net whose copper touches (union-find)."""
    parent = list(range(len(shapes)))

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for a in range(len(shapes)):
        for b in range(a + 1, len(shapes)):
            if find(a) != find(b) and touches(shapes[a], shapes[b]):
                parent[find(a)] = find(b)
    out: dict[int, list[Shape]] = {}
    for a, s in enumerate(shapes):
        out.setdefault(find(a), []).append(s)
    return list(out.values())


def _centre(ss: list[Shape]) -> tuple[float, float]:
    bs = [shape_box(s) for s in ss]
    return (sum((b.x0 + b.x1) / 2 for b in bs) / len(bs), sum((b.y0 + b.y1) / 2 for b in bs) / len(bs))


def _tree(comps: list[list[Shape]]) -> list[tuple[int, int]]:
    """Prim's minimum spanning tree over the component centres."""
    cs = [_centre(c) for c in comps]
    done, pairs = {0}, []
    while len(done) < len(comps):
        a, b = min(((a, b) for a in done for b in range(len(comps)) if b not in done),
                   key=lambda ab: math.dist(cs[ab[0]], cs[ab[1]]))
        pairs.append((a, b))
        done.add(b)
    return pairs


def window_connections(model: BoardModel, config: PnrConfig, window: Box,
                       shapes: list[Shape]) -> list[tuple[str, list[Shape], list[Shape]]]:
    """(net, component A in the window, component B in the window) for every missing connection of the window."""
    complete, _ = critical_nets(model, config)
    zoned = {z.net for z in model.zones if not z.rule_area}
    by_net: dict[str, list[Shape]] = {}
    for s in shapes:
        if s.net and s.net not in complete and s.net not in zoned:
            by_net.setdefault(s.net, []).append(s)
    out = []
    for net, ss in sorted(by_net.items()):
        if not any(shape_box(s).intersects(window) for s in ss):
            continue
        inside = [[s for s in c if shape_box(s).intersects(window)] for c in components(ss)]
        inside = [c for c in inside if c]
        if len(inside) > 1:
            out += [(net, inside[a], inside[b]) for a, b in _tree(inside)]
    return out


def _attach(grid, allowed: np.ndarray, comp: list[Shape]) -> list[tuple[int, int, int, float, float]]:
    """Allowed nodes within 0.75 pitch of the copper of a component, on its layers, with their nearest copper point."""
    out = []
    for s in comp:
        d = distance(s, grid.xs, grid.ys)
        for L in s.layers:
            for j, i in zip(*np.nonzero((d <= 0.75 * grid.pitch) & allowed[L])):
                x, y = grid.xy(int(j), int(i))
                ax, ay = nearest_point(s, x, y)
                out.append((L, int(j), int(i), ax, ay))
    return out


def exact_route(model: BoardModel, config: PnrConfig, window: Box, max_connections: int,
                time_limit_s: float) -> ExactResult:
    """Joins the missing connections of a window; see the module docstring."""
    shapes = shapes_of(model)
    conns = window_connections(model, config, window, shapes)
    if not conns:
        return ExactResult(ChangeSet(), 0, 0, "empty", ("exact: no missing connection in the window",))
    if len(conns) > max_connections:
        return ExactResult(ChangeSet(), len(conns), 0, "skipped",
                           (f"exact: {len(conns)} connection(s) in the window, above the limit of {max_connections}",))
    widths = config.routing.autoroute_width
    rules = {net: net_rules(model, widths, net) for net, _, _ in conns}
    clr_of = {n: net_rules(model, widths, n)[1] for n in {s.net for s in shapes}}
    step = config.routing.grid_mm
    pitch = max(0.2, max(w + c for w, c in rules.values()))
    pitch = math.ceil(pitch / step - 1e-9) * step
    grid = grid_over(window, pitch, round(window.x0 / step) * step, round(window.y0 / step) * step)
    track_ok, via_free = keepout_masks(grid, model, 0.3)
    default = model.net_classes.get("Default")
    via_d = config.routing.via_diameter_mm or (default.via_diameter if default else 0.6)
    via_drill = config.routing.via_drill_mm or (default.via_drill if default else 0.3)
    comms = []
    for net, a, b in conns:
        w, clr = rules[net]
        region = np.zeros((grid.ny, grid.nx), dtype=bool)
        span = shape_box(a[0])
        for s in a + b:
            span = span.union(shape_box(s))
        span = span.grow(2.0)
        region[(grid.xs >= span.x0) & (grid.xs <= span.x1) & (grid.ys >= span.y0) & (grid.ys <= span.y1)] = True
        allowed = free_masks(grid, shapes, net, w / 2, clr, clr_of) & track_ok & region[None]
        via_ok = via_mask(grid, shapes, net, via_d / 2, clr, clr_of) & via_free
        layer = next((lay for pat, lay in config.routing.net_layers.items() if _match(net, pat)), None)
        if layer is not None:
            allowed[1 if layer == "F.Cu" else 0] = False
            via_ok = np.zeros_like(via_ok)
        comms.append(Commodity(net, w, allowed, via_ok, [Group(_attach(grid, allowed, a))],
                               sink_nodes=_attach(grid, allowed, b)))
    clr_max = max(c for _, c in rules.values())
    t = time.monotonic()
    res = solve(grid, comms, via_d, via_drill, clr_max, 10.0 * pitch, time_limit_s)
    routed = sum(res.routed)
    notes = (f"exact: {routed}/{len(conns)} connection(s) routed on a {grid.nx} x {grid.ny} grid of {pitch:g} mm, "
             f"{res.status}, {time.monotonic() - t:.1f} s",)
    if routed < len(conns):
        return ExactResult(ChangeSet(), len(conns), routed, res.status, notes)
    return ExactResult(ChangeSet(tracks=res.tracks, vias=res.vias), len(conns), routed, res.status, notes)


def _match(net: str, pattern: str) -> bool:
    import fnmatch

    return fnmatch.fnmatchcase(net, pattern)


class ExactEngine:
    name = "exact"

    def route(self, job: RouteJob) -> EngineResult:
        t = time.monotonic()
        window = job.window or job.model.outline
        limit = min(job.config.routing.repair_exact_time_limit_s, max(job.deadline - time.monotonic(), 1.0))
        res = exact_route(job.model, job.config, window, job.config.routing.repair_exact_max_connections, limit)
        return EngineResult(res.changes, time.monotonic() - t, (), res.notes)
