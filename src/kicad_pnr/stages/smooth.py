"""Jog smoothing (cleanup): each chain of track segments between two junctions becomes the simplest 45-degree path.

Grid routers (PathFinder, Freerouting without its optimiser, the old grid-routed pre-routes) leave chains of 0.1 to
0.3 mm segments that jog left and right. A chain is a run of segments of one net, one layer, one width and one lock
state whose inner points join exactly two segments; it ends at a junction: a pad, a via, a branch point, a layer
change (a via), a change of width or lock state (an end shared with a locked item), an arc, or a point lying on the
middle of another segment. Pad and via positions never move.

Each chain is replaced by one straight segment when its ends are on a 0/45/90-degree line, else by the two segments
of one 45-degree bend (both bend orders tried), when that path is clear of the copper, pads, holes, keep-outs and
board edge of the other nets (net class clearance, the isolation distance of the complete critical nets) and not
longer than the chain. Otherwise sub-chains are shortcut greedily, the longest first. A DRC then checks the custom
rules of the .kicad_dru: a chain whose new copper the DRC flags is put back and the pass is redone without it.

Unlocked copper always; locked copper only with routing.smooth_locked; never the nets of critical.complete nor the
nets of a differential pair.
"""
import math
import os
import shutil
from collections.abc import Callable, Mapping
from dataclasses import dataclass

from kicad_pnr.config import PnrConfig
from kicad_pnr.kicad.drc import DrcReport, run_drc
from kicad_pnr.kicad.fill import fill_zones
from kicad_pnr.kicad.worker import run_in_kicad
from kicad_pnr.model import BoardModel, TrackInfo
from kicad_pnr.stages.check import critical_nets

Point = tuple[float, float]
Node = tuple[int, int]
ClearFn = Callable[[Point, Point], bool]

EPS: float = 1e-6
# a replacement segment shorter than this is kept only when the replaced copper already had one as short
MIN_NEW_SEGMENT: float = 0.1
PAIR_SUFFIXES: tuple[tuple[str, str], ...] = (("_P", "_N"), ("+", "-"), ("P", "N"))


@dataclass(frozen=True)
class Chain:
    net: str
    layer: str
    width: float
    locked: bool
    points: tuple[Point, ...]
    uuids: tuple[str, ...]


@dataclass(frozen=True)
class ChainResult:
    uuids: tuple[str, ...]
    net: str
    segments_before: int
    points: tuple[Point, ...]
    new_uuids: tuple[str, ...]


@dataclass(frozen=True)
class ClassStats:
    chains: int
    segments_before: int
    segments_after: int


@dataclass(frozen=True)
class SmoothReport:
    chains: int
    segments_before: int
    segments_after: int
    by_class: Mapping[str, ClassStats]
    undone: int
    reverted_all: bool


# ---------------------------------------------------------------- geometry
def _node(x: float, y: float) -> Node:
    return round(x * 1e4), round(y * 1e4)


def _dist(a: Point, b: Point) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def path_length(points: tuple[Point, ...] | list[Point]) -> float:
    return sum(_dist(a, b) for a, b in zip(points, points[1:]))


def is_octilinear(a: Point, b: Point) -> bool:
    dx, dy = abs(b[0] - a[0]), abs(b[1] - a[1])
    return dx < EPS or dy < EPS or abs(dx - dy) < EPS


def simple_paths(p: Point, q: Point) -> list[list[Point]]:
    """The simplest 45-degree paths from p to q: [[p, q]] when p-q is horizontal, vertical or diagonal, else the
    two one-bend paths (diagonal first, straight first)."""
    if _dist(p, q) < EPS:
        return []
    if is_octilinear(p, q):
        return [[p, q]]
    dx, dy = q[0] - p[0], q[1] - p[1]
    m = min(abs(dx), abs(dy))
    sx, sy = (1.0 if dx > 0 else -1.0), (1.0 if dy > 0 else -1.0)
    c1 = (round(p[0] + sx * m, 6), round(p[1] + sy * m, 6))
    c2 = (round(q[0] - sx * m, 6), round(q[1] - sy * m, 6))
    return [[p, c1, q], [p, c2, q]]


def merge_collinear(points: list[Point]) -> list[Point]:
    """Drops repeated points and the inner points where the path goes on in the same direction (same copper)."""
    out: list[Point] = []
    for p in points:
        if out and _dist(out[-1], p) < EPS:
            continue
        if len(out) >= 2:
            a, b = out[-2], out[-1]
            u, v = (b[0] - a[0], b[1] - a[1]), (p[0] - b[0], p[1] - b[1])
            cross = u[0] * v[1] - u[1] * v[0]
            dot = u[0] * v[0] + u[1] * v[1]
            if abs(cross) < EPS * max(1.0, _dist(a, b) + _dist(b, p)) and dot > 0:
                out[-1] = p
                continue
        out.append(p)
    return out


def _segment_hits_box(a: Point, b: Point, box: tuple[float, float, float, float]) -> bool:
    """Liang-Barsky: True when segment a-b meets the axis-aligned box (x0, y0, x1, y1)."""
    x0, y0, x1, y1 = box
    t0, t1 = 0.0, 1.0
    dx, dy = b[0] - a[0], b[1] - a[1]
    for p, q in ((-dx, a[0] - x0), (dx, x1 - a[0]), (-dy, a[1] - y0), (dy, y1 - a[1])):
        if abs(p) < 1e-12:
            if q < 0:
                return False
            continue
        r = q / p
        if p < 0:
            t0 = max(t0, r)
        else:
            t1 = min(t1, r)
        if t0 > t1:
            return False
    return True


def _inside(box: tuple[float, float, float, float], p: Point) -> bool:
    return box[0] - EPS <= p[0] <= box[2] + EPS and box[1] - EPS <= p[1] <= box[3] + EPS


def _point_segment(p: Point, a: Point, b: Point) -> tuple[float, float]:
    """(distance from p to segment a-b, position of its projection along a-b in mm from a)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length < EPS:
        return _dist(p, a), 0.0
    u = max(0.0, min(length, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length))
    return _dist(p, (a[0] + u * dx / length, a[1] + u * dy / length)), u


def _anchored(p: Point, anchors: list[tuple[Point, tuple[float, float, float, float]]], reached: set[int]) -> bool:
    """True when p is a junction on a pad or via of its net: at its centre, or anywhere on it (its box) when no
    track end of the net reaches its centre (the copper then joins it off-centre and must keep touching it)."""
    for i, (c, box) in enumerate(anchors):
        if _dist(p, c) < 0.01 or (i not in reached and _inside(box, p)):
            return True
    return False


# ---------------------------------------------------------------- nets and chains
def pair_nets(nets: set[str] | frozenset[str]) -> frozenset[str]:
    """Nets of a differential pair: a name ending in _P / _N, + / - or P / N whose partner net exists."""
    out: set[str] = set()
    for n in nets:
        for sp, sn in PAIR_SUFFIXES:
            for mine, other in ((sp, sn), (sn, sp)):
                if n.endswith(mine) and len(n) > len(mine) and n[:-len(mine)] + other in nets:
                    out.add(n)
    return frozenset(out)


def excluded_nets(model: BoardModel, config: PnrConfig) -> frozenset[str]:
    """Nets never smoothed: the complete critical nets and the differential pairs."""
    complete, _ = critical_nets(model, config)
    return complete | pair_nets(set(model.net_class_of))


def build_chains(model: BoardModel, excluded: frozenset[str], smooth_locked: bool) -> list[Chain]:
    """The chains of at least two segments that may be smoothed (see the module docstring)."""
    groups: dict[tuple[str, str], list[TrackInfo]] = {}
    for t in model.tracks:
        if t.net:
            groups.setdefault((t.net, t.layer), []).append(t)
    chains: list[Chain] = []
    for (net, layer), tracks in sorted(groups.items()):
        if net in excluded:
            continue
        chains += _chains_of(model, net, layer, tracks, smooth_locked)
    return chains


def _chains_of(model: BoardModel, net: str, layer: str, tracks: list[TrackInfo], smooth_locked: bool) -> list[Chain]:
    ends: dict[Node, list[tuple[int, int]]] = {}
    where: dict[Node, Point] = {}
    for i, t in enumerate(tracks):
        for k, (x, y) in enumerate(((t.x0, t.y0), (t.x1, t.y1))):
            n = _node(x, y)
            ends.setdefault(n, []).append((i, k))
            where.setdefault(n, (x, y))
    vias = [(v.x, v.y, v.diameter / 2) for v in model.vias if v.net == net]
    pads_on = [p for p in model.pads if layer in p.layers]
    net_pads = [(p.box.x0, p.box.y0, p.box.x1, p.box.y1) for p in pads_on if p.net == net]
    anchors: list[tuple[Point, tuple[float, float, float, float]]] = [((x, y), (x - r, y - r, x + r, y + r))
                                                                      for x, y, r in vias]
    anchors += [((p.x, p.y), (p.box.x0, p.box.y0, p.box.x1, p.box.y1)) for p in pads_on if p.net == net]
    reached = {i for i, (c, _) in enumerate(anchors) if any(_dist(c, q) < 0.01 for q in where.values())}

    def seg(t: TrackInfo) -> tuple[Point, Point]:
        return (t.x0, t.y0), (t.x1, t.y1)

    pinned: set[int] = set()
    for i, t in enumerate(tracks):
        a, b = seg(t)
        length = _dist(a, b)
        for n, p in where.items():
            d, u = _point_segment(p, a, b)
            if d < 1e-4 and 1e-4 < u < length - 1e-4:
                pinned.add(i)
                break
        if i in pinned:
            continue
        for x, y, r in vias:
            d, u = _point_segment((x, y), a, b)
            if d < r and r < u < length - r:
                pinned.add(i)
                break
        if i in pinned:
            continue
        for box in net_pads:
            if _segment_hits_box(a, b, box) and not _inside(box, a) and not _inside(box, b):
                pinned.add(i)
                break

    def eligible(i: int) -> bool:
        t = tracks[i]
        return not t.arc and i not in pinned and (smooth_locked or not t.locked) and _dist(*seg(t)) > EPS

    fixed: set[Node] = set()
    for n, inc in ends.items():
        p = where[n]
        if len(inc) != 2 or not all(eligible(i) for i, _ in inc):
            fixed.add(n)
            continue
        ta, tb = tracks[inc[0][0]], tracks[inc[1][0]]
        if inc[0][0] == inc[1][0] or abs(ta.width - tb.width) > EPS or ta.locked != tb.locked:
            fixed.add(n)
            continue
        if _anchored(p, anchors, reached):
            fixed.add(n)
    chains: list[Chain] = []
    visited: set[int] = set()
    for start in sorted(fixed):
        for i, k in ends[start]:
            if i in visited or not eligible(i):
                continue
            pts = [where[start]]
            uuids: list[str] = []
            cur_i, cur_k = i, k
            while True:
                visited.add(cur_i)
                t = tracks[cur_i]
                uuids.append(t.uuid)
                other = (t.x1, t.y1) if cur_k == 0 else (t.x0, t.y0)
                n = _node(*other)
                pts.append(where[n])
                if n in fixed:
                    break
                nxt = [(j, kk) for j, kk in ends[n] if j != cur_i]
                if not nxt or nxt[0][0] in visited:
                    break
                cur_i, cur_k = nxt[0]
            t0 = tracks[i]
            if len(uuids) >= 2:
                chains.append(Chain(net, layer, t0.width, t0.locked, tuple(pts), tuple(uuids)))
    return chains


# ---------------------------------------------------------------- planning
def _shortcut(p: Point, q: Point, old: list[Point], clear: ClearFn) -> list[Point] | None:
    """The first simple path from p to q with fewer points than old, not longer, with no segment shorter than both
    MIN_NEW_SEGMENT and the shortest segment of old (no new micro-jog), whose segments are all clear."""
    old_len = path_length(old)
    floor = min(MIN_NEW_SEGMENT, min(_dist(a, b) for a, b in zip(old, old[1:])))
    for cand in simple_paths(p, q):
        if len(cand) >= len(old) or path_length(cand) > old_len + EPS:
            continue
        if any(_dist(a, b) < floor - EPS for a, b in zip(cand, cand[1:])):
            continue
        if all(clear(a, b) for a, b in zip(cand, cand[1:])):
            return cand
    return None


def plan_chain(points: tuple[Point, ...] | list[Point], clear: ClearFn) -> list[Point] | None:
    """The new points of a chain, or None when no segment can be saved. The whole chain is tried first, then the
    sub-chains, greedily from the longest down; the ends of the chain never move."""
    pts = merge_collinear(list(points))
    whole = _shortcut(pts[0], pts[-1], pts, clear) if len(pts) > 2 else None
    if whole is not None:
        return whole
    span = len(pts) - 2
    while span >= 2:
        done = False
        for i in range(0, len(pts) - span):
            sub = pts[i:i + span + 1]
            cand = _shortcut(sub[0], sub[-1], sub, clear)
            if cand is not None:
                pts = merge_collinear(pts[:i] + cand + pts[i + span + 1:])
                span = min(span, len(pts) - 2)
                done = True
                break
        if not done:
            span -= 1
    return pts if len(pts) < len(points) else None


# ---------------------------------------------------------------- KiCad side
def _smooth_in_kicad(path: str, chains: list[Chain], clearance: dict[str, float], default_clear: float,
                     margin: float) -> list[ChainResult]:
    """Runs in the KiCad child: plans every chain against the obstacles of the other nets and rewrites the board.
    margin is added to every clearance; a small negative one (-1 um) accepts copper exactly at the clearance, as the
    routers leave it and as the DRC accepts it (the DRC checks the result)."""
    import pcbnew

    fm = pcbnew.FromMM
    b = pcbnew.LoadBoard(path)
    ds = b.GetDesignSettings()
    edge_clear = pcbnew.ToMM(ds.m_CopperEdgeClearance)
    hole_clear = pcbnew.ToMM(ds.m_HoleClearance)
    cell = fm(1.0)

    def cl(net: str) -> float:
        return clearance.get(net, default_clear)

    layer_ids = {b.GetLayerName(layer): int(layer) for layer in b.GetEnabledLayers().CuStack()}
    index: dict[int, dict[tuple[int, int], list[int]]] = {lid: {} for lid in layer_ids.values()}
    entries: list[tuple[str, object, float, tuple[int, int, int, int], str] | None] = []
    by_uuid: dict[str, list[int]] = {}

    def add(layer: int, net: str, shape: object, extra: float | None, uid: str) -> None:
        bb = shape.BBox()
        box = (bb.GetX(), bb.GetY(), bb.GetRight(), bb.GetBottom())
        k = len(entries)
        entries.append((net, shape, -1.0 if extra is None else extra, box, uid))
        if uid:
            by_uuid.setdefault(uid, []).append(k)
        for cx in range(box[0] // cell, box[2] // cell + 1):
            for cy in range(box[1] // cell, box[3] // cell + 1):
                index[layer].setdefault((cx, cy), []).append(k)

    for fp in b.GetFootprints():
        for pad in fp.Pads():
            for lid in layer_ids.values():
                if pad.IsOnLayer(lid):
                    add(lid, pad.GetNetname(), pad.GetEffectiveShape(lid), None, "")
                if pad.HasHole():
                    add(lid, "", pad.GetEffectiveHoleShape(), hole_clear, "")
        for z in fp.Zones():
            if z.GetIsRuleArea() and z.GetDoNotAllowTracks():
                for lid in layer_ids.values():
                    if z.IsOnLayer(lid):
                        add(lid, "", z.Outline(), 0.0, "")
    for z in b.Zones():
        if z.GetIsRuleArea() and z.GetDoNotAllowTracks():
            for lid in layer_ids.values():
                if z.IsOnLayer(lid):
                    add(lid, "", z.Outline(), 0.0, "")
    edges = [d for d in b.GetDrawings() if d.GetLayer() == pcbnew.Edge_Cuts]
    edges += [g for fp in b.GetFootprints() for g in fp.GraphicalItems() if g.GetLayer() == pcbnew.Edge_Cuts]
    for d in edges:
        for lid in layer_ids.values():
            add(lid, "", d.GetEffectiveShape(pcbnew.Edge_Cuts), edge_clear, "")
    tracks = {t.m_Uuid.AsString(): t for t in b.GetTracks()}
    for uid, t in tracks.items():
        for lid in layer_ids.values():
            if t.IsOnLayer(lid):
                add(lid, t.GetNetname(), t.GetEffectiveShape(lid), None, uid)

    def clear_fn(net: str, lid: int, width: float) -> ClearFn:
        def ok(p: Point, q: Point) -> bool:
            seg = pcbnew.SHAPE_SEGMENT(pcbnew.VECTOR2I(fm(p[0]), fm(p[1])), pcbnew.VECTOR2I(fm(q[0]), fm(q[1])),
                                       fm(width))
            bb = seg.BBox()
            reach = fm(max(1.0, edge_clear) + width)
            seen: set[int] = set()
            for cx in range((bb.GetX() - reach) // cell, (bb.GetRight() + reach) // cell + 1):
                for cy in range((bb.GetY() - reach) // cell, (bb.GetBottom() + reach) // cell + 1):
                    for k in index[lid].get((cx, cy), ()):
                        if k in seen or entries[k] is None:
                            continue
                        seen.add(k)
                        onet, shape, extra, _, _ = entries[k]
                        if onet == net and extra < 0:
                            continue
                        gap = extra if extra >= 0 else max(cl(net), cl(onet))
                        if seg.Collide(shape, fm(gap + margin)):
                            return False
            return True
        return ok

    results: list[ChainResult] = []
    for ch in chains:
        if not all(u in tracks for u in ch.uuids):
            continue
        lid = layer_ids[ch.layer]
        new = plan_chain(ch.points, clear_fn(ch.net, lid, ch.width))
        if new is None:
            continue
        model_t = tracks[ch.uuids[0]]
        new_uuids: list[str] = []
        for a, c in zip(new, new[1:]):
            n = pcbnew.PCB_TRACK(b)
            n.SetStart(pcbnew.VECTOR2I(fm(a[0]), fm(a[1])))
            n.SetEnd(pcbnew.VECTOR2I(fm(c[0]), fm(c[1])))
            n.SetWidth(model_t.GetWidth())
            n.SetLayer(lid)
            n.SetNet(model_t.GetNet())
            n.SetLocked(ch.locked)
            b.Add(n)
            uid = n.m_Uuid.AsString()
            new_uuids.append(uid)
            tracks[uid] = n
            add(lid, ch.net, n.GetEffectiveShape(lid), None, uid)
        for u in ch.uuids:
            for k in by_uuid.pop(u, []):
                entries[k] = None
            b.Delete(tracks.pop(u))
        results.append(ChainResult(ch.uuids, ch.net, len(ch.uuids), tuple(new), tuple(new_uuids)))
    pcbnew.SaveBoard(path, b)
    return results


def _drc(path: str, work_dir: str, tag: str) -> DrcReport:
    fill_zones(path)
    return run_drc(path, os.path.join(work_dir, f"smooth-{tag}.json"))


def _flagged(rep: DrcReport, base: DrcReport, owner: dict[str, tuple[str, ...]]) -> set[tuple[str, ...]]:
    """Chains (keys) whose new copper appears in a DRC error, or in an unconnected item or a dangling warning when
    their count grew (an unconnected item names any copper of the island it starts from, so an old missing
    connection can name new copper)."""
    keys: set[tuple[str, ...]] = set()
    suspects = list(rep.errors)
    if len(rep.unconnected) > len(base.unconnected):
        suspects += list(rep.unconnected)
    for v in suspects:
        for item in v.items:
            if item.uuid in owner:
                keys.add(owner[item.uuid])
    dangling = ("track_dangling", "via_dangling")
    grew = sum(v.type in dangling for v in rep.warnings) > sum(v.type in dangling for v in base.warnings)
    if grew:
        for v in rep.warnings:
            if v.type in dangling:
                for item in v.items:
                    if item.uuid in owner:
                        keys.add(owner[item.uuid])
    return keys


def smooth_jogs(path: str, model: BoardModel, config: PnrConfig, work_dir: str, rounds: int = 4) -> SmoothReport:
    """Smooths the chains of the board in place (see the module docstring). A round whose DRC flags the new copper
    of some chains is redone from the board before smoothing without them; when the DRC still has more errors or
    unconnected items than before after the last round, every change is undone."""
    os.makedirs(work_dir, exist_ok=True)
    complete, _ = critical_nets(model, config)
    iso = {n for n in complete if model.net_class_of.get(n) in config.critical.complete_netclasses}
    default = model.net_classes["Default"].clearance if "Default" in model.net_classes else 0.2
    clearance: dict[str, float] = {}
    for n, cls in model.net_class_of.items():
        c = model.net_classes[cls].clearance if cls in model.net_classes else default
        if n in iso and config.critical.isolation_mm is not None:
            c = max(c, config.critical.isolation_mm)
        clearance[n] = c
    chains = build_chains(model, excluded_nets(model, config), config.routing.smooth_locked)
    empty = SmoothReport(0, 0, 0, {}, 0, False)
    if not chains:
        return empty
    base = _drc(path, work_dir, "0")
    keep = path + ".before-smooth"
    shutil.copyfile(path, keep)
    banned: set[tuple[str, ...]] = set()
    results: list[ChainResult] = []
    ok = False
    for r in range(rounds):
        todo = [c for c in chains if c.uuids not in banned]
        results = run_in_kicad(_smooth_in_kicad, path, todo, clearance, default, -0.001)
        if not results:
            ok = True
            break
        rep = _drc(path, work_dir, str(r + 1))
        owner = {u: res.uuids for res in results for u in res.new_uuids}
        flagged = _flagged(rep, base, owner)
        if not flagged and len(rep.errors) <= len(base.errors) and len(rep.unconnected) <= len(base.unconnected):
            ok = True
            break
        shutil.copyfile(keep, path)
        if not flagged:
            break
        banned |= flagged
    if not ok:
        shutil.copyfile(keep, path)
        os.remove(keep)
        return SmoothReport(0, 0, 0, {}, len(banned), True)
    os.remove(keep)
    by: dict[str, list[int]] = {}
    for res in results:
        s = by.setdefault(model.net_class_of.get(res.net, "Default"), [0, 0, 0])
        s[0] += 1
        s[1] += res.segments_before
        s[2] += len(res.points) - 1
    stats = {k: ClassStats(*v) for k, v in sorted(by.items())}
    return SmoothReport(sum(s.chains for s in stats.values()), sum(s.segments_before for s in stats.values()),
                        sum(s.segments_after for s in stats.values()), stats, len(banned), False)
