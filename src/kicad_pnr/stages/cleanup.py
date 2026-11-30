"""Cleanup stage (design 6.6, stage 6): duplicate vias, dangling copper, off-45 segments, jogs, narrow tracks.

From prototypes/cleanup.py, prototypes/octi_patch.py and prototypes/widen.py. Locked items are never touched, except
the overhang of a locked segment beyond a mid-segment junction (trimmed) and, with routing.smooth_locked, the jogs of
locked chains (stages/smooth.py). The DRC-driven steps work in rounds and undo a round that makes the board worse: a
round that adds an unconnected item (dangling removal), or a DRC error or an unconnected item (off-45 fix, jogs).
"""
import json
import math
import os
import shutil
from dataclasses import dataclass

from kicad_pnr.config import PnrConfig
from kicad_pnr.kicad.drc import DrcReport, run_drc
from kicad_pnr.kicad.fill import fill_zones
from kicad_pnr.kicad.worker import run_in_kicad
from kicad_pnr.model import BoardModel
from kicad_pnr.geometry import locked_signature
from kicad_pnr.kicad.read import read_board
from kicad_pnr.stages.check import critical_nets
from kicad_pnr.stages.smooth import SmoothReport, smooth_jogs

Point = tuple[float, float]


@dataclass(frozen=True)
class CleanupReport:
    merged: int
    removed: int
    trimmed: int
    off45_fixed: int
    widened: int
    narrowed_back: int
    trimmed_locked: int = 0
    smooth: SmoothReport | None = None
    locked_changes: frozenset[tuple[object, ...]] = frozenset()


def _report(path: str, work_dir: str, tag: str) -> DrcReport:
    fill_zones(path)
    return run_drc(path, os.path.join(work_dir, f"cleanup-{tag}.json"))


# ---------------------------------------------------------------- duplicate vias
def _merge_in_kicad(path: str, tol_mm: float) -> int:
    import pcbnew

    b = pcbnew.LoadBoard(path)
    vias = [t for t in b.GetTracks() if t.Type() == pcbnew.PCB_VIA_T]
    vias.sort(key=lambda v: not v.IsLocked())
    kept: list[object] = []
    removed = 0
    for v in vias:
        p = v.GetPosition()
        twin = next((k for k in kept if k.GetNetCode() == v.GetNetCode() and
                     math.hypot(pcbnew.ToMM(k.GetPosition().x - p.x), pcbnew.ToMM(k.GetPosition().y - p.y)) <= tol_mm),
                    None)
        if twin is not None and not v.IsLocked():
            b.Delete(v)
            removed += 1
        else:
            kept.append(v)
    pcbnew.SaveBoard(path, b)
    return removed


def merge_vias(path: str, tol_mm: float = 0.25) -> int:
    """Vias of the same net whose centres are within tol_mm: one is kept (a locked one if any). Returns how many were
    removed. The tracks that ended at a removed via still end on the copper of the kept one."""
    return run_in_kicad(_merge_in_kicad, path, tol_mm)


# ---------------------------------------------------------------- dangling copper
def _contact(t: object, other: object) -> Point | None:
    """Point where another connected item touches track t (its anchor on t), in mm."""
    import pcbnew

    tm = pcbnew.ToMM
    if isinstance(other, pcbnew.PAD) or other.Type() == pcbnew.PCB_VIA_T:
        p = other.GetPosition()
        return tm(p.x), tm(p.y)
    a, z = t.GetStart(), t.GetEnd()
    ax, ay, zx, zy = tm(a.x), tm(a.y), tm(z.x), tm(z.y)
    best: tuple[float, Point] | None = None
    for q in (other.GetStart(), other.GetEnd()):
        qx, qy = tm(q.x), tm(q.y)
        dx, dy = zx - ax, zy - ay
        l2 = dx * dx + dy * dy
        u = 0.0 if l2 == 0 else max(0.0, min(1.0, ((qx - ax) * dx + (qy - ay) * dy) / l2))
        d = math.hypot(ax + u * dx - qx, ay + u * dy - qy)
        if best is None or d < best[0]:
            best = (d, (qx, qy))
    return best[1] if best else None


def _is_leaf(b: object, t: object) -> bool:
    """True when every item joined to t touches it within one track width of a single point."""
    import pcbnew

    con = b.GetConnectivity()
    others = list(con.GetConnectedTracks(t)) + list(con.GetConnectedPads(t))
    pts = [p for p in (_contact(t, o) for o in others) if p is not None]
    if len(pts) <= 1:
        return True
    w = pcbnew.ToMM(t.GetWidth()) if t.Type() != pcbnew.PCB_VIA_T else pcbnew.ToMM(t.GetWidth(pcbnew.F_Cu))
    return all(math.hypot(p[0] - pts[0][0], p[1] - pts[0][1]) <= w for p in pts)


def _in_pad(b: object, t: object, q: object) -> bool:
    """True when point q (board units) lies in a pad of the board on the layer of track t."""
    for fp in b.GetFootprints():
        for pad in fp.Pads():
            if pad.IsOnLayer(t.GetLayer()) and pad.HitTest(q):
                return True
    return False


def _trim(t: object, b: object) -> bool:
    """Moves the free end of track t back to the contact nearest to it along the track. False when both ends are in
    contact, the item is a via, or the free end lies in a pad (the pad side is never trimmed)."""
    import pcbnew

    tm = pcbnew.ToMM
    if t.Type() == pcbnew.PCB_VIA_T:
        return False
    con = b.GetConnectivity()
    others = list(con.GetConnectedTracks(t)) + list(con.GetConnectedPads(t))
    pts = [p for p in (_contact(t, o) for o in others) if p is not None]
    a, z = t.GetStart(), t.GetEnd()
    ax, ay, zx, zy = tm(a.x), tm(a.y), tm(z.x), tm(z.y)
    dx, dy = zx - ax, zy - ay
    length = math.hypot(dx, dy)
    if length < 1e-6 or not pts:
        return False
    w = tm(t.GetWidth())
    us = sorted(max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (length * length))) for px, py in pts)
    free_a = us[0] * length > w
    free_z = (1.0 - us[-1]) * length > w
    if free_a == free_z:
        return False
    if _in_pad(b, t, a if free_a else z):
        return False
    u = us[0] if free_a else us[-1]
    q = pcbnew.VECTOR2I(pcbnew.FromMM(ax + u * dx), pcbnew.FromMM(ay + u * dy))
    if free_a:
        t.SetStart(q)
    else:
        t.SetEnd(q)
    return True


def _dangling_in_kicad(path: str, ids: list[str], frozen_nets: frozenset[str]) -> tuple[int, int, int]:
    """Unlocked dangling leaves are deleted and unlocked T-junction tails trimmed; a locked segment is never deleted,
    only its overhang beyond a mid-segment junction is trimmed (not on the nets of frozen_nets). Returns (removed,
    trimmed unlocked, trimmed locked)."""
    import pcbnew

    wanted = set(ids)
    b = pcbnew.LoadBoard(path)
    b.BuildConnectivity()
    doomed = []
    trimmed = trimmed_locked = 0
    for t in list(b.GetTracks()):
        if t.m_Uuid.AsString() not in wanted:
            continue
        if t.IsLocked():
            if t.GetNetname() not in frozen_nets and not _is_leaf(b, t) and _trim(t, b):
                trimmed_locked += 1
        elif _is_leaf(b, t):
            doomed.append(t)
        elif _trim(t, b):
            trimmed += 1
    for t in doomed:
        b.Delete(t)
    pcbnew.SaveBoard(path, b)
    return len(doomed), trimmed, trimmed_locked


def remove_dangling(path: str, work_dir: str, frozen_nets: frozenset[str] = frozenset()) -> tuple[int, int, int]:
    """Removes the unlocked dangling leaves listed by the DRC and trims T-junction tails, unlocked or locked (the free
    overhang of a locked pre-route that the router joined in the middle; never on the nets of frozen_nets), in rounds
    (at most 8), undoing a round that adds an unconnected item. Returns (removed, trimmed, locked trimmed)."""
    rep0 = _report(path, work_dir, "dangling-0")
    removed = trimmed = trimmed_locked = 0
    keep = path + ".before-round"
    for r in range(8):
        ids = sorted({v.items[0].uuid for v in rep0.warnings + rep0.errors
                      if v.type in ("track_dangling", "via_dangling") and v.items})
        if not ids:
            break
        shutil.copyfile(path, keep)
        n_removed, n_trimmed, n_locked = run_in_kicad(_dangling_in_kicad, path, ids, frozen_nets)
        if n_removed + n_trimmed + n_locked == 0:
            break
        rep1 = _report(path, work_dir, f"dangling-{r + 1}")
        if len(rep1.unconnected) > len(rep0.unconnected):
            shutil.copyfile(keep, path)
            break
        removed += n_removed
        trimmed += n_trimmed
        trimmed_locked += n_locked
        rep0 = rep1
    if os.path.exists(keep):
        os.remove(keep)
    return removed, trimmed, trimmed_locked


# ---------------------------------------------------------------- off-45 segments
def doglegs(p: Point, q: Point) -> list[Point | None]:
    """Corner of each 45-degree-only path from p to q: [None] when p-q is already horizontal, vertical or diagonal,
    else the corner of the diagonal-first path and that of the straight-first path."""
    dx, dy = q[0] - p[0], q[1] - p[1]
    m = min(abs(dx), abs(dy))
    if m < 1e-6 or abs(abs(dx) - abs(dy)) < 1e-6:
        return [None]
    sx, sy = (1.0 if dx > 0 else -1.0), (1.0 if dy > 0 else -1.0)
    return [(round(p[0] + sx * m, 6), round(p[1] + sy * m, 6)), (round(q[0] - sx * m, 6), round(q[1] - sy * m, 6))]


def _off45_in_kicad(path: str, mode: int) -> int:
    import pcbnew

    tm, fm = pcbnew.ToMM, pcbnew.FromMM
    b = pcbnew.LoadBoard(path)
    fixed = 0
    for t in list(b.GetTracks()):
        if t.Type() != pcbnew.PCB_TRACE_T or t.IsLocked():
            continue
        a, z = t.GetStart(), t.GetEnd()
        p, q = (tm(a.x), tm(a.y)), (tm(z.x), tm(z.y))
        if math.hypot(q[0] - p[0], q[1] - p[1]) <= 1e-4:
            continue
        angle = math.degrees(math.atan2(q[1] - p[1], q[0] - p[0])) % 45.0
        if min(angle, 45.0 - angle) <= 0.5:
            continue
        corner = doglegs(p, q)[mode]
        if corner is None:
            continue
        for s, e in ((p, corner), (corner, q)):
            n = pcbnew.PCB_TRACK(b)
            n.SetStart(pcbnew.VECTOR2I(fm(s[0]), fm(s[1])))
            n.SetEnd(pcbnew.VECTOR2I(fm(e[0]), fm(e[1])))
            n.SetWidth(t.GetWidth())
            n.SetLayer(t.GetLayer())
            n.SetNet(t.GetNet())
            b.Add(n)
        b.Delete(t)
        fixed += 1
    pcbnew.SaveBoard(path, b)
    return fixed


def fix_off45(path: str, work_dir: str) -> int:
    """Replaces every unlocked segment that is not at a multiple of 45 degrees by the two segments of a dogleg: the
    diagonal-first corner, else the straight-first one when the first adds a DRC error or an unconnected item.
    Returns how many segments were replaced (0 when both variants make the board worse)."""
    rep0 = _report(path, work_dir, "off45-0")
    keep = path + ".before-off45"
    for mode in (0, 1):
        shutil.copyfile(path, keep)
        n = run_in_kicad(_off45_in_kicad, path, mode)
        if n == 0:
            os.remove(keep)
            return 0
        rep1 = _report(path, work_dir, f"off45-{mode + 1}")
        if len(rep1.errors) > len(rep0.errors) or len(rep1.unconnected) > len(rep0.unconnected):
            shutil.copyfile(keep, path)
            continue
        os.remove(keep)
        return n
    os.remove(keep)
    return 0


# ---------------------------------------------------------------- narrow tracks
def _widen_in_kicad(path: str, iso_nets: frozenset[str], iso_mm: float | None) -> list[tuple[str, float]]:
    """From prototypes/widen.py: each unlocked segment narrower than its class width gets the widest width of its
    ladder that keeps the clearance (class clearances, isolation, board edge) to every other net on its layer."""
    import fnmatch

    import pcbnew

    margin = 0.02
    b = pcbnew.LoadBoard(path)
    with open(os.path.splitext(path)[0] + ".kicad_pro", encoding="utf-8") as fh:
        settings = json.load(fh)["net_settings"]
    clear = {c["name"]: c["clearance"] for c in settings["classes"]}
    widths = {c["name"]: c["track_width"] for c in settings["classes"]}
    pats = [(q["pattern"], q["netclass"]) for q in settings.get("netclass_patterns") or []]

    def cls(net: str) -> str:
        return next((c for pat, c in pats if fnmatch.fnmatchcase(net, pat)), "Default")

    def cl(net: str) -> float:
        if iso_mm is not None and net in iso_nets:
            return iso_mm
        return clear.get(cls(net), clear.get("Default", 0.15))

    def shape(item: object, layer: int, grow: float) -> object:
        s = pcbnew.SHAPE_POLY_SET()
        item.TransformShapeToPolygon(s, layer, pcbnew.FromMM(grow), pcbnew.FromMM(0.005), pcbnew.ERROR_OUTSIDE)
        return s

    layers = (pcbnew.F_Cu, pcbnew.B_Cu)
    others: dict[int, list[list[object]]] = {layer: [] for layer in layers}
    for fp in b.GetFootprints():
        for p in fp.Pads():
            for layer in layers:
                if p.IsOnLayer(layer):
                    others[layer].append([p.GetNetname(), shape(p, layer, 0.0), ""])
    for t in b.GetTracks():
        for layer in layers:
            if t.Type() == pcbnew.PCB_VIA_T or t.GetLayer() == layer:
                others[layer].append([t.GetNetname(), shape(t, layer, 0.0), t.m_Uuid.AsString()])
    outline = pcbnew.SHAPE_POLY_SET()
    b.GetBoardPolygonOutlines(outline)
    edge_clear = pcbnew.ToMM(b.GetDesignSettings().m_CopperEdgeClearance)
    widened: list[tuple[str, float]] = []
    for t in list(b.GetTracks()):
        if t.Type() != pcbnew.PCB_TRACE_T or t.IsLocked() or t.GetLayer() not in layers:
            continue
        net = t.GetNetname()
        w0 = pcbnew.ToMM(t.GetWidth())
        cw = widths.get(cls(net), w0)
        if w0 >= cw - 1e-6:
            continue
        ladder = []
        w = cw
        while w >= w0 + 0.05 - 1e-9:
            ladder.append(round(w, 4))
            w -= 0.1
        layer = t.GetLayer()
        done = False
        for w in ladder:
            t.SetWidth(pcbnew.FromMM(w))
            out = shape(t, layer, edge_clear + margin)
            out.BooleanSubtract(outline)
            ok = out.OutlineCount() == 0
            grown_by: dict[float, object] = {}
            for onet, s, _ in (others[layer] if ok else []):
                if onet == net:
                    continue
                g = max(cl(net), cl(onet)) + margin
                if g not in grown_by:
                    grown_by[g] = shape(t, layer, g)
                grown = grown_by[g]
                if not grown.BBox().Intersects(s.BBox()):
                    continue
                c = grown.CloneDropTriangulation()
                c.BooleanIntersection(s)
                if c.OutlineCount():
                    ok = False
                    break
            if ok:
                done = True
                uid = t.m_Uuid.AsString()
                widened.append((uid, w0))
                for entry in others[layer]:
                    if entry[2] == uid:
                        entry[1] = shape(t, layer, 0.0)
                break
        if not done:
            t.SetWidth(pcbnew.FromMM(w0))
    pcbnew.SaveBoard(path, b)
    return widened


def widen(path: str, model: BoardModel, config: PnrConfig) -> list[tuple[str, float]]:
    """Widens each unlocked track narrower than its class width to the widest width (class width down to the routed
    width + 0.05 mm, in 0.1 mm steps) that keeps the clearance. Returns (uuid, width before) of each widened
    segment."""
    complete, _ = critical_nets(model, config)
    iso = frozenset(n for n in complete if model.net_class_of.get(n) in config.critical.complete_netclasses)
    return run_in_kicad(_widen_in_kicad, path, iso, config.critical.isolation_mm)


def _set_widths_in_kicad(path: str, widths: dict[str, float]) -> int:
    import pcbnew

    b = pcbnew.LoadBoard(path)
    done = 0
    for t in b.GetTracks():
        w = widths.get(t.m_Uuid.AsString())
        if w is not None and t.Type() == pcbnew.PCB_TRACE_T:
            t.SetWidth(pcbnew.FromMM(w))
            done += 1
    pcbnew.SaveBoard(path, b)
    return done


def undo_rule_widths(path: str, widened: list[tuple[str, float]], work_dir: str) -> int:
    """Puts back the width before widening of each widened segment the DRC flags with a track_width error: widen only
    knows the class widths, while a custom rule of the .kicad_dru (for example "wider than 0.3 mm means at least
    1.5 mm") can forbid the widened width. Returns how many segments were narrowed back."""
    if not widened:
        return 0
    before = dict(widened)
    fill_zones(path)
    drc = run_drc(path, os.path.join(work_dir, "cleanup-widen-drc.json"))
    flagged = {i.uuid: before[i.uuid] for v in drc.errors if v.type == "track_width" for i in v.items
               if i.uuid in before}
    if not flagged:
        return 0
    return run_in_kicad(_set_widths_in_kicad, path, flagged)


def cleanup(path: str, model: BoardModel, config: PnrConfig, work_dir: str) -> CleanupReport:
    """Merge vias, remove dangling copper (and trim the overhang of locked segments), fix off-45 segments, smooth the
    jogs, then widen (when routing.widen is set) and undo the widenings a custom track width rule forbids, in place.
    locked_changes: the locked item keys (geometry.locked_signature) that the cleanup removed or added."""
    os.makedirs(work_dir, exist_ok=True)
    merged = merge_vias(path)
    removed, trimmed, trimmed_locked = remove_dangling(path, work_dir, critical_nets(model, config)[0])
    off45 = fix_off45(path, work_dir)
    smooth = smooth_jogs(path, read_board(path), config, work_dir)
    widened = widen(path, model, config) if config.routing.widen else []
    narrowed = undo_rule_widths(path, widened, work_dir)
    after = read_board(path)
    changes = frozenset(set(locked_signature(model)) ^ set(locked_signature(after)))
    return CleanupReport(merged, removed, trimmed, off45, len(widened) - narrowed, narrowed, trimmed_locked, smooth,
                         changes)
