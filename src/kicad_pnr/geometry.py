"""Geometry on the board model: off-45 segments, the signature of locked items, board diffs, point in polygon."""
import math
from collections import Counter

from kicad_pnr.model import BoardModel, ChangeSet, NewTrack, NewVia, TrackInfo, ViaInfo


def off45_tracks(model: BoardModel, tol_deg: float = 0.5) -> list[TrackInfo]:
    """The straight segments longer than 1e-4 mm whose direction is not a multiple of 45 degrees (arcs excluded)."""
    out = []
    for t in model.tracks:
        dx, dy = t.x1 - t.x0, t.y1 - t.y0
        if t.arc or math.hypot(dx, dy) <= 1e-4:
            continue
        angle = math.degrees(math.atan2(dy, dx)) % 45.0
        if min(angle, 45.0 - angle) > tol_deg:
            out.append(t)
    return out


def _q(v: float, tol: float) -> int:
    return round(v / tol)


def _track_key(t: TrackInfo | NewTrack, tol: float) -> tuple[object, ...]:
    a = (_q(t.x0, tol), _q(t.y0, tol))
    b = (_q(t.x1, tol), _q(t.y1, tol))
    return (t.net, t.layer, min(a, b), max(a, b), _q(t.width, tol))


def _via_key(v: ViaInfo | NewVia, tol: float) -> tuple[object, ...]:
    return (v.net, _q(v.x, tol), _q(v.y, tol), _q(v.diameter, tol), _q(v.drill, tol))


def locked_signature(model: BoardModel, tol_mm: float = 1e-4) -> tuple[tuple[object, ...], ...]:
    """A sorted key of every locked footprint, track, via and zone, from net, layer and geometry (no uuid: the SES
    import recreates items with new uuids). Two boards with the same signature have the same locked copper."""
    keys: list[tuple[object, ...]] = []
    keys += [("fp", f.ref, _q(f.x, tol_mm), _q(f.y, tol_mm), _q(f.rot, tol_mm), f.side) for f in model.footprints if f.locked]
    keys += [("track", t.arc) + _track_key(t, tol_mm) for t in model.tracks if t.locked]
    keys += [("via",) + _via_key(v, tol_mm) for v in model.vias if v.locked]
    keys += [("zone", z.net, z.layers, tuple((_q(x, tol_mm), _q(y, tol_mm)) for x, y in z.outline))
             for z in model.zones if z.locked]
    return tuple(sorted(keys, key=repr))


def diff_models(before: BoardModel, after: BoardModel, tol_mm: float = 1e-4) -> tuple[ChangeSet, int]:
    """(change set that turns before into after, number of locked items of before missing in after).

    Added: tracks and vias of after with no geometric match in before. Removed: unlocked tracks, arcs and vias of before
    with no match in after. Locked items are never removed: applied to before, the change set keeps them all."""
    after_tracks = Counter(_track_key(t, tol_mm) for t in after.tracks if not t.arc)
    after_arcs = Counter(_track_key(t, tol_mm) for t in after.tracks if t.arc)
    after_vias = Counter(_via_key(v, tol_mm) for v in after.vias)
    before_tracks = Counter(_track_key(t, tol_mm) for t in before.tracks if not t.arc)
    before_vias = Counter(_via_key(v, tol_mm) for v in before.vias)
    removed: set[str] = set()
    missing_locked = 0
    for t in before.tracks:
        pool = after_arcs if t.arc else after_tracks
        key = _track_key(t, tol_mm)
        if pool[key] > 0:
            pool[key] -= 1
        elif t.locked:
            missing_locked += 1
        else:
            removed.add(t.uuid)
    for v in before.vias:
        key = _via_key(v, tol_mm)
        if after_vias[key] > 0:
            after_vias[key] -= 1
        elif v.locked:
            missing_locked += 1
        else:
            removed.add(v.uuid)
    tracks = set()
    for t in after.tracks:
        key = _track_key(t, tol_mm)
        if t.arc:
            continue
        if before_tracks[key] > 0:
            before_tracks[key] -= 1
        else:
            tracks.add(NewTrack(t.net, t.layer, t.x0, t.y0, t.x1, t.y1, t.width))
    vias = set()
    for v in after.vias:
        key = _via_key(v, tol_mm)
        if before_vias[key] > 0:
            before_vias[key] -= 1
        else:
            vias.add(NewVia(v.net, v.x, v.y, v.diameter, v.drill))
    return ChangeSet(frozenset(removed), frozenset(tracks), frozenset(vias)), missing_locked


def point_in_polygon(x: float, y: float, polygon: tuple[tuple[float, float], ...]) -> bool:
    """Even-odd ray casting; a point exactly on an edge may count either way."""
    inside = False
    n = len(polygon)
    for i in range(n):
        (ax, ay), (bx, by) = polygon[i], polygon[(i + 1) % n]
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            inside = not inside
    return inside
