"""Grid network flow shared by the escape router and the exact repair solver (pure Python, scipy HiGHS).

The routing grid has two layers (0: F.Cu, 1: B.Cu) joined by through vias. Its pitch is at least the routing width
plus the clearance of every net it carries, so two tracks on neighbouring cells always keep their clearance and one
cell can carry one net only. A commodity is the copper of one net: groups of sources (one unit of flow each, entering
the grid through attach nodes with a stub to their own copper) flow to sink nodes (grid boundary, attach nodes of
another component, or a via into a plane). The model is a 0/1 multi-commodity flow solved with scipy.optimize.milp:

- conservation per commodity and node, each source group sends one unit (or pays its slack cost when it has one);
- every node takes at most one unit of inflow over all commodities (one net per cell, disjoint paths);
- a via of commodity k at a cell forbids the inflow of every other commodity within its clearance radius.

Arcs are 4-neighbour only (tracks at 0 and 90 degrees), so tracks of different nets never cross between cells.
"""
import math
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field

import numpy as np

from kicad_pnr.model import Box, BoardModel, NewTrack, NewVia

LAYERS: tuple[str, str] = ("F.Cu", "B.Cu")


@dataclass(frozen=True)
class Shape:
    """Copper of one board item on its layers: a box (pad) or a capsule (track, via: zero length)."""
    net: str
    layers: frozenset[int]
    box: Box | None = None
    seg: tuple[float, float, float, float] | None = None
    half: float = 0.0
    pad: bool = False


def shapes_of(model: BoardModel) -> list[Shape]:
    """The copper of the pads, tracks and vias of a board on the two routing layers (through items on both)."""
    out: list[Shape] = []
    for p in model.pads:
        layers = frozenset(LAYERS.index(n) for n in p.layers if n in LAYERS)
        if layers:
            out.append(Shape(p.net, layers, box=p.box, pad=True))
    for t in model.tracks:
        if t.layer in LAYERS:
            out.append(Shape(t.net, frozenset({LAYERS.index(t.layer)}), seg=(t.x0, t.y0, t.x1, t.y1), half=t.width / 2))
    for v in model.vias:
        out.append(Shape(v.net, frozenset({0, 1}), seg=(v.x, v.y, v.x, v.y), half=v.diameter / 2))
    return out


def shape_box(s: Shape) -> Box:
    if s.box is not None:
        return s.box
    x0, y0, x1, y1 = s.seg  # type: ignore[misc]
    return Box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)).grow(s.half)


def distance(s: Shape, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Distance from points to the copper of a shape (0 inside)."""
    if s.box is not None:
        b = s.box
        dx = np.maximum(np.maximum(b.x0 - x, x - b.x1), 0.0)
        dy = np.maximum(np.maximum(b.y0 - y, y - b.y1), 0.0)
        return np.hypot(dx, dy)
    x0, y0, x1, y1 = s.seg  # type: ignore[misc]
    vx, vy = x1 - x0, y1 - y0
    n2 = vx * vx + vy * vy
    t = np.zeros_like(x) if n2 == 0 else np.clip(((x - x0) * vx + (y - y0) * vy) / n2, 0.0, 1.0)
    return np.maximum(np.hypot(x - (x0 + t * vx), y - (y0 + t * vy)) - s.half, 0.0)


def nearest_point(s: Shape, x: float, y: float) -> tuple[float, float]:
    """The point of the shape's copper axis nearest to (x, y): clamped into a pad box, projected on a track axis."""
    if s.box is not None:
        b = s.box
        return min(max(x, b.x0), b.x1), min(max(y, b.y0), b.y1)
    x0, y0, x1, y1 = s.seg  # type: ignore[misc]
    vx, vy = x1 - x0, y1 - y0
    n2 = vx * vx + vy * vy
    t = 0.0 if n2 == 0 else min(max(((x - x0) * vx + (y - y0) * vy) / n2, 0.0), 1.0)
    return x0 + t * vx, y0 + t * vy


def touches(a: Shape, b: Shape) -> bool:
    """True when two shapes share a layer and their copper overlaps (pads as boxes, sampled on the other's axis)."""
    if not a.layers & b.layers or not shape_box(a).intersects(shape_box(b)):
        return False
    if a.box is not None and b.box is not None:
        return True
    if a.box is not None:
        a, b = b, a
    x0, y0, x1, y1 = a.seg  # type: ignore[misc]
    ts = np.linspace(0.0, 1.0, 9)
    return bool(np.any(distance(b, x0 + ts * (x1 - x0), y0 + ts * (y1 - y0)) <= a.half + 1e-4))


@dataclass(frozen=True)
class Grid:
    x0: float
    y0: float
    pitch: float
    nx: int
    ny: int

    @property
    def xs(self) -> np.ndarray:
        return np.broadcast_to(self.x0 + self.pitch * np.arange(self.nx)[None, :], (self.ny, self.nx))

    @property
    def ys(self) -> np.ndarray:
        return np.broadcast_to(self.y0 + self.pitch * np.arange(self.ny)[:, None], (self.ny, self.nx))

    def xy(self, j: int, i: int) -> tuple[float, float]:
        return round(self.x0 + self.pitch * i, 6), round(self.y0 + self.pitch * j, 6)


def grid_over(box: Box, pitch: float, ax: float, ay: float) -> Grid:
    """A grid of the given pitch covering box, with a node on (ax, ay)."""
    i0 = math.ceil((box.x0 - ax) / pitch - 1e-9)
    j0 = math.ceil((box.y0 - ay) / pitch - 1e-9)
    i1 = math.floor((box.x1 - ax) / pitch + 1e-9)
    j1 = math.floor((box.y1 - ay) / pitch + 1e-9)
    return Grid(ax + i0 * pitch, ay + j0 * pitch, pitch, max(i1 - i0 + 1, 1), max(j1 - j0 + 1, 1))


def free_masks(grid: Grid, shapes: Iterable[Shape], net: str, half: float, clr: float,
               clr_of: Mapping[str, float]) -> np.ndarray:
    """(2, ny, nx): True where a track centre of `net` (half width `half`) keeps the larger of its clearance and the
    other net's clearance from foreign copper."""
    ok = np.ones((2, grid.ny, grid.nx), dtype=bool)
    xs, ys = grid.xs, grid.ys
    span = Box(grid.x0, grid.y0, grid.x0 + grid.pitch * grid.nx, grid.y0 + grid.pitch * grid.ny).grow(half + 2.0)
    for s in shapes:
        if (s.net == net and net != "") or not shape_box(s).intersects(span):
            continue
        far = distance(s, xs, ys) >= half + max(clr, clr_of.get(s.net, 0.0)) - 1e-6
        for L in s.layers:
            ok[L] &= far
    return ok


def via_mask(grid: Grid, shapes: Iterable[Shape], net: str, radius: float, clr: float,
             clr_of: Mapping[str, float]) -> np.ndarray:
    """(ny, nx): True where a through via of `net` keeps its clearance from foreign copper on both layers and does
    not overlap any pad (no via in pad)."""
    ok = np.ones((grid.ny, grid.nx), dtype=bool)
    xs, ys = grid.xs, grid.ys
    span = Box(grid.x0, grid.y0, grid.x0 + grid.pitch * grid.nx, grid.y0 + grid.pitch * grid.ny).grow(radius + 2.0)
    for s in shapes:
        if not shape_box(s).intersects(span):
            continue
        if s.net != net or net == "":
            ok &= distance(s, xs, ys) >= radius + max(clr, clr_of.get(s.net, 0.0)) - 1e-6
        elif s.pad:
            ok &= distance(s, xs, ys) > radius
    return ok


def inside_polygon(poly: Sequence[tuple[float, float]], xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Even-odd point in polygon test on arrays of points."""
    inside = np.zeros(xs.shape, dtype=bool)
    n = len(poly)
    for a in range(n):
        x0, y0 = poly[a]
        x1, y1 = poly[(a + 1) % n]
        if y0 == y1:
            continue
        cross = (ys >= min(y0, y1)) & (ys < max(y0, y1))
        xc = x0 + (ys - y0) * (x1 - x0) / (y1 - y0)
        inside ^= cross & (xs < xc)
    return inside


def keepout_masks(grid: Grid, model: BoardModel, edge_mm: float) -> tuple[np.ndarray, np.ndarray]:
    """(tracks allowed (2, ny, nx), vias allowed (ny, nx)): inside the board outline less edge_mm, outside the rule
    areas that forbid tracks (on their layers) or vias."""
    xs, ys = grid.xs, grid.ys
    o = model.outline
    inb = (xs >= o.x0 + edge_mm) & (xs <= o.x1 - edge_mm) & (ys >= o.y0 + edge_mm) & (ys <= o.y1 - edge_mm)
    tracks = np.stack([inb, inb.copy()])
    vias = inb.copy()
    for z in model.zones:
        if not z.rule_area or not (z.no_tracks or z.no_vias):
            continue
        inz = inside_polygon(z.outline, xs, ys)
        if z.no_tracks:
            for L, name in enumerate(LAYERS):
                if name in z.layers:
                    tracks[L] &= ~inz
        if z.no_vias:
            vias &= ~inz
    return tracks, vias


def attach_nodes(grid: Grid, allowed: np.ndarray, s: Shape, shapes: Sequence[Shape], half: float, clr: float,
                 clr_of: Mapping[str, float]) -> list[tuple[int, int, int, float, float]]:
    """Allowed nodes within 0.75 pitch of the copper of s, on its layers, with the point of s their stub goes to.
    A stub to a pad must be at 0 or 90 degrees, and every stub keeps the clearance to foreign copper."""
    d = distance(s, grid.xs, grid.ys)
    near = shape_box(s).grow(grid.pitch + half + 1.0)
    foreign = [t for t in shapes if t.net != s.net and shape_box(t).intersects(near)]
    out = []
    for L in s.layers:
        for j, i in zip(*np.nonzero((d <= 0.75 * grid.pitch) & allowed[L])):
            x, y = grid.xy(int(j), int(i))
            ax, ay = nearest_point(s, x, y)
            if s.box is not None and abs(ax - x) > 1e-6 and abs(ay - y) > 1e-6:
                continue
            ts = np.linspace(0.0, 1.0, 6)
            px, py = x + ts * (ax - x), y + ts * (ay - y)
            if all(L not in t.layers or
                   np.min(distance(t, px, py)) >= half + max(clr, clr_of.get(t.net, 0.0)) - 1e-6 for t in foreign):
                out.append((L, int(j), int(i), ax, ay))
    return out


@dataclass
class Group:
    """One unit of flow entering the grid at attach nodes (layer, j, i) with a stub from the node to `anchor`."""
    attach: list[tuple[int, int, int, float, float]]
    slack_cost: float | None = None


@dataclass
class Commodity:
    net: str
    width: float
    allowed: np.ndarray
    via_ok: np.ndarray
    groups: list[Group]
    sink_nodes: list[tuple[int, int, int, float, float]] = field(default_factory=list)
    sink_vias: list[tuple[int, int, int]] = field(default_factory=list)


@dataclass(frozen=True)
class FlowResult:
    status: str
    routed: tuple[bool, ...]
    tracks: frozenset[NewTrack]
    vias: frozenset[NewVia]


def _merge(segments: list[tuple[str, str, float, float, float, float, float]]) -> set[NewTrack]:
    """Joins the unit grid segments of one net and layer into maximal straight runs."""
    out: set[NewTrack] = set()
    groups: dict[tuple[str, str, float, str, float], list[tuple[float, float]]] = {}
    for net, layer, x0, y0, x1, y1, w in segments:
        if y0 == y1 and x0 != x1:
            groups.setdefault((net, layer, w, "h", y0), []).append((min(x0, x1), max(x0, x1)))
        elif x0 == x1 and y0 != y1:
            groups.setdefault((net, layer, w, "v", x0), []).append((min(y0, y1), max(y0, y1)))
        elif (x0, y0) != (x1, y1):
            out.add(NewTrack(net, layer, x0, y0, x1, y1, w))
    for (net, layer, w, kind, c), runs in groups.items():
        runs.sort()
        a, b = runs[0]
        for s, e in runs[1:] + [(math.inf, math.inf)]:
            if s <= b + 1e-9:
                b = max(b, e)
                continue
            out.add(NewTrack(net, layer, a, c, b, c, w) if kind == "h" else NewTrack(net, layer, c, a, c, b, w))
            a, b = s, e
    return out


def solve(grid: Grid, comms: Sequence[Commodity], via_d: float, via_drill: float, clearance: float,
          via_cost: float, time_limit_s: float) -> FlowResult:
    """Builds and solves the 0/1 multi-commodity flow of the module docstring. Every group without a slack cost must
    be routed; status is "optimal", "feasible" (time limit, best solution kept) or "infeasible"/"failed" (no
    tracks)."""
    from scipy.optimize import Bounds, LinearConstraint, milp
    from scipy.sparse import coo_matrix

    ny, nx, p = grid.ny, grid.nx, grid.pitch
    cost: list[float] = []
    arcs: list[tuple[int, int, int]] = []
    rows: list[int] = []
    cols: list[int] = []
    vals: list[float] = []
    lo: list[float] = []
    hi: list[float] = []
    inflow: dict[tuple[int, int, int], list[tuple[int, int]]] = {}
    via_use: dict[tuple[int, int, int], list[int]] = {}
    info: list[tuple] = []
    nrow = 0

    def var(c: float, desc: tuple) -> int:
        cost.append(c)
        info.append(desc)
        return len(cost) - 1

    def entry(r: int, v: int, a: float) -> None:
        rows.append(r)
        cols.append(v)
        vals.append(a)

    for k, cm in enumerate(comms):
        node_row: dict[tuple[int, int, int], int] = {}
        for L, j, i in zip(*np.nonzero(cm.allowed)):
            node_row[(int(L), int(j), int(i))] = nrow
            nrow += 1
            lo.append(0.0)
            hi.append(0.0)
        for (L, j, i), r in node_row.items():
            for dj, di in ((0, 1), (1, 0), (0, -1), (-1, 0)):
                q = (L, j + dj, i + di)
                if q in node_row:
                    v = var(p, ("arc", k, L, j, i, q[1], q[2]))
                    entry(r, v, -1.0)
                    entry(node_row[q], v, 1.0)
                    inflow.setdefault(q, []).append((k, v))
            if L == 0 and (1, j, i) in node_row and cm.via_ok[j, i]:
                for a, b in ((0, 1), (1, 0)):
                    v = var(via_cost, ("via", k, j, i))
                    entry(node_row[(a, j, i)], v, -1.0)
                    entry(node_row[(b, j, i)], v, 1.0)
                    inflow.setdefault((b, j, i), []).append((k, v))
                    via_use.setdefault((k, j, i), []).append(v)
        for gi, g in enumerate(cm.groups):
            r = nrow
            nrow += 1
            lo.append(1.0)
            hi.append(1.0)
            for L, j, i, ax, ay in g.attach:
                if (L, j, i) in node_row:
                    x, y = grid.xy(j, i)
                    v = var(math.hypot(x - ax, y - ay), ("src", k, L, j, i, ax, ay))
                    entry(r, v, 1.0)
                    entry(node_row[(L, j, i)], v, 1.0)
                    inflow.setdefault((L, j, i), []).append((k, v))
            if g.slack_cost is not None:
                entry(r, var(g.slack_cost, ("slack", k, gi)), 1.0)
        for L, j, i, ax, ay in cm.sink_nodes:
            if (L, j, i) in node_row:
                x, y = grid.xy(j, i)
                entry(node_row[(L, j, i)], var(math.hypot(x - ax, y - ay), ("sink", k, L, j, i, ax, ay)), -1.0)
        for L, j, i in cm.sink_vias:
            if (L, j, i) in node_row and cm.via_ok[j, i]:
                v = var(via_cost, ("pvia", k, j, i))
                entry(node_row[(L, j, i)], v, -1.0)
                via_use.setdefault((k, j, i), []).append(v)
    for q, users in inflow.items():
        for _, v in users:
            entry(nrow, v, 1.0)
        lo.append(0.0)
        hi.append(1.0)
        nrow += 1
    reach = (via_d / 2 + clearance + max((c.width for c in comms), default=0.0) / 2) / p
    rr = int(math.ceil(reach - 1e-9))
    offsets = [(dj, di) for dj in range(-rr, rr + 1) for di in range(-rr, rr + 1)
               if (dj, di) != (0, 0) and math.hypot(dj, di) < reach - 1e-9]
    for (k, j, i), vs in via_use.items():
        cells = [(L, j + dj, i + di) for dj, di in offsets + [(0, 0)] for L in (0, 1)]
        for q in cells:
            near = [v for kk, v in inflow.get(q, []) if comms[kk].net != comms[k].net]
            if not near:
                continue
            for v in near + vs:
                entry(nrow, v, 1.0)
            lo.append(-np.inf)
            hi.append(1.0)
            nrow += 1
    n = len(cost)
    if n == 0:
        return FlowResult("infeasible", tuple(False for c in comms for _ in c.groups), frozenset(), frozenset())
    a = coo_matrix((vals, (rows, cols)), shape=(nrow, n)).tocsr()
    res = milp(np.array(cost), constraints=LinearConstraint(a, np.array(lo), np.array(hi)),
               integrality=np.ones(n), bounds=Bounds(0, 1), options={"time_limit": time_limit_s, "disp": False, "mip_rel_gap": 0.05})
    if res.x is None:
        status = "infeasible" if res.status == 2 else "failed"
        return FlowResult(status, tuple(False for c in comms for _ in c.groups), frozenset(), frozenset())
    on = res.x > 0.5
    segments: list[tuple[str, str, float, float, float, float, float]] = []
    vias: set[NewVia] = set()
    slack: set[tuple[int, int]] = set()
    for v in np.nonzero(on)[0]:
        d = info[v]
        cm = comms[d[1]]
        if d[0] == "arc":
            _, _, L, j, i, j2, i2 = d
            segments.append((cm.net, LAYERS[L], *grid.xy(j, i), *grid.xy(j2, i2), cm.width))
        elif d[0] in ("src", "sink"):
            _, _, L, j, i, ax, ay = d
            segments.append((cm.net, LAYERS[L], *grid.xy(j, i), round(ax, 6), round(ay, 6), cm.width))
        elif d[0] in ("via", "pvia"):
            vias.add(NewVia(cm.net, *grid.xy(d[2], d[3]), via_d, via_drill))
        elif d[0] == "slack":
            slack.add((d[1], d[2]))
    routed = [(k, gi) not in slack for k, cm in enumerate(comms) for gi in range(len(cm.groups))]
    status = "optimal" if res.status == 0 else "feasible"
    return FlowResult(status, tuple(routed), frozenset(_merge(segments)), frozenset(vias))


def net_rules(model: BoardModel, widths: Mapping[str, float], net: str) -> tuple[float, float]:
    """(routing width, clearance) of a net: autoroute_width of its class or the class width, and the class clearance."""
    cls = model.net_class_of.get(net, "Default")
    nc = model.net_classes.get(cls) or model.net_classes.get("Default")
    width = float(widths.get(cls, nc.track_width if nc else 0.2))
    return width, (nc.clearance if nc else 0.2)
