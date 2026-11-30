"""PathFinder engine (design 6.9): the port of prototypes/pf_route.py, parameterised.

Negotiated congestion (McMurchie and Ebeling, 1995) on a two-layer grid inside one window:
1. Rip: unlocked tracks and vias of the nets present in the window are removed inside it; tracks that cross the
   window edge are cut there and their outer part kept. Locked copper, the complete critical nets and pads stay.
2. Connections: the zones are filled with the project rules, the outer pours emptied, and the KiCad DRC lists the
   missing links; those with an item in the routing area are routed here.
3. Every connection is routed by A* over (cell, layer, direction) through cells other nets already use if needed, at
   the cost (1 + history) x (1 + pressure x present use). After each pass the shared cells raise their history, the
   pressure grows and every connection of the nets in conflict (and of those passing close to a conflict) is routed
   again (routing.pathfinder_reroute = "net", the default); with "connection" (after CRoute, Vansteenkiste et al.
   2016) only the connections whose own path uses a conflicting cell or passes close to a conflict are, the other
   connections of their nets keeping their paths (faster passes, but more of them on an F7 window). A net occupies
   the cells within half its width plus half the clearance of its centre line, so nets that share no cell keep the
   clearance. An item of a plane net (a zone on an inner layer) that misses its connection drops a via into its
   plane where the via blocks nobody; no via ever stands on an SMD pad.
   In a window of more than routing.pathfinder_global_min_mm squared, a global routing step comes first
   (pathfinder_global.py, tiles of routing.pathfinder_global_tile_mm, 0 disables it): every connection is routed on
   the tiles with the same negotiated congestion, and its detailed A* then stays in its corridor, its tiles grown by
   one tile; a connection without a path in its corridor, or still in conflict after CORRIDOR_PASSES passes, is
   routed in the whole window from then on.
4. Output: tracks at multiples of 45 degrees (grid steps merged), vias at the layer changes.

The algorithm and its constants are those of the prototype; what was specific to the F7 is now in the settings: the
routing width of each net class, the isolation nets and distance, the fixed (complete) nets and the seed.

Backends (routing.pathfinder_backend): "python" runs the A* below; "rust" runs the same A* in the pfcore extension
(rust/pfcore, built by rust/build.sh), which returns the very same paths. With the rust backend and
routing.pathfinder_threads above 1, the connections of one pass are cut, in their seeded order, into batches of
connections of different nets whose terminal boxes (grown by the routing width and clearance) do not overlap; the
connections of a batch are routed in parallel against the occupancy at the start of the batch, then merged in order.
The result depends only on the seed, not on the thread count; it can differ from the sequential one (on three F7
repair windows it did not). The clearance check at the end of each pass runs net by net, in the box of the net's
cells grown by its clearance distance.

Memory (pf_memory.py): what grows with the nets or the connections is kept sparse (per-net cells) or small (tiles),
so the peak grows with the window's cells only; a window whose estimated peak is above routing.pathfinder_memory_mb
is not routed and leaves a "pathfinder not run" note.
"""
import fnmatch
import heapq
import importlib
import json
import math
import os
import random
import subprocess
import tempfile
import time
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field, replace
from types import ModuleType

import numpy as np
from scipy import ndimage

from kicad_pnr.config import PnrConfig
from kicad_pnr.engines import pathfinder_global as gl
from kicad_pnr.engines import pf_memory as pm
from kicad_pnr.engines import splits as sp
from kicad_pnr.engines.base import EngineResult, RouteJob
from kicad_pnr.geometry import diff_models
from kicad_pnr.kicad.files import copy_board
from kicad_pnr.kicad.fill import fill_board
from kicad_pnr.kicad.planes import reference_layers
from kicad_pnr.kicad.read import read_board
from kicad_pnr.kicad.worker import run_in_kicad
from kicad_pnr.model import BoardModel, ChangeSet
from kicad_pnr.stages.check import critical_nets

DIRS: list[tuple[int, int]] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]
Point = tuple[float, float]
# A connection routed again in more passes than this leaves its global-routing corridor (the tile capacities miss
# the congestion at the pins).
CORRIDOR_PASSES = 4


class PfcoreMissing(RuntimeError):
    """The rust backend is selected but the pfcore extension is not built."""


def load_pfcore() -> ModuleType:
    """The pfcore extension module (kicad_pnr/engines/pfcore.abi3.so), or PfcoreMissing."""
    try:
        return importlib.import_module("kicad_pnr.engines.pfcore")
    except ImportError as e:
        raise PfcoreMissing("routing.pathfinder_backend is \"rust\" but the pfcore extension is missing: build it "
                            "with rust/build.sh (needs cargo), or set pathfinder_backend = \"python\"") from e


def pfcore_available() -> bool:
    try:
        load_pfcore()
    except PfcoreMissing:
        return False
    return True


@dataclass(frozen=True)
class PathfinderSettings:
    step_mm: float
    margin_mm: float
    via_diameter_mm: float
    via_drill_mm: float
    hole_gap_mm: float
    via_cost: float
    bend: float
    pf0: float
    pf_grow: float
    hf: float
    pf_max: float
    neigh_mm: float
    delta_mm: float
    delta_hard_mm: float
    widths: Mapping[str, float]
    fixed_nets: frozenset[str]
    isolation_nets: frozenset[str]
    isolation_mm: float | None
    iterations: int
    seed: int
    backend: str = "python"
    threads: int = 1
    # "connection": a pass re-routes only the connections whose own path is in (or near) a conflict; "net": every
    # connection of a net in (or near) a conflict (routing.pathfinder_reroute)
    reroute: str = "net"
    # global routing on tiles of this side before the detailed passes (0: never), for windows of more than
    # global_min_mm x global_min_mm (routing.pathfinder_global_tile_mm, routing.pathfinder_global_min_mm)
    global_tile_mm: float = 0.0
    global_min_mm: float = 20.0
    # net name -> the only layer (0 F.Cu, 1 B.Cu) its tracks may use, without vias (routing.net_layers)
    net_layer: Mapping[str, int] = field(default_factory=dict)
    # split-aware nets (routing.split_aware_nets, names), the extra cost of a split cell (inf: forbidden), the
    # allowed crossings (None: the stitching capacitors) within split_allow_mm, and the reference layer of F.Cu and
    # B.Cu by name (empty: the nearest inner layer with copper zones)
    split_nets: frozenset[str] = frozenset()
    split_cost: float = 50.0
    split_allow_mm: float = 2.0
    split_points: tuple[Point, ...] | None = None
    reference_layer: Mapping[str, str] = field(default_factory=dict)
    # time.monotonic() after which the passes stop and the paths found so far are written (None: no limit)
    deadline: float | None = None
    # a window whose estimated peak memory is above this (MB) is not routed (routing.pathfinder_memory_mb)
    memory_mb: float = 4000.0


def settings_from(model: BoardModel, config: PnrConfig, seed: int) -> PathfinderSettings:
    """The prototype's constants, with the routing width of each class (autoroute_width or the class width), the via
    of the configuration or of the Default class, the complete nets fixed and the isolation nets of the complete
    netclasses."""
    widths = {name: float(config.routing.autoroute_width.get(name, c.track_width)) for name, c in model.net_classes.items()}
    default = model.net_classes.get("Default")
    via_d = config.routing.via_diameter_mm or (default.via_diameter if default else 0.5)
    via_drill = config.routing.via_drill_mm or (default.via_drill if default else 0.3)
    complete, _ = critical_nets(model, config)
    iso = frozenset(n for n in complete if model.net_class_of.get(n) in config.critical.complete_netclasses)
    return PathfinderSettings(step_mm=config.routing.grid_mm, margin_mm=2.0, via_diameter_mm=via_d, via_drill_mm=via_drill,
                              hole_gap_mm=0.26, via_cost=15.0, bend=0.4, pf0=0.5, pf_grow=1.3, hf=0.5, pf_max=1000.0,
                              neigh_mm=0.5, delta_mm=0.03, delta_hard_mm=0.02, widths=widths, fixed_nets=complete,
                              isolation_nets=iso, isolation_mm=config.critical.isolation_mm,
                              iterations=config.routing.pathfinder_iterations, seed=seed,
                              backend=config.routing.pathfinder_backend, threads=config.routing.pathfinder_threads,
                              reroute=config.routing.pathfinder_reroute,
                              global_tile_mm=config.routing.pathfinder_global_tile_mm,
                              global_min_mm=config.routing.pathfinder_global_min_mm,
                              net_layer={n: (0 if layer == "F.Cu" else 1) for n in model.net_class_of
                                         for pat, layer in config.routing.net_layers.items()
                                         if fnmatch.fnmatchcase(n, pat) and n not in complete},
                              split_nets=frozenset(n for n in model.net_class_of if n not in complete and any(
                                  fnmatch.fnmatchcase(n, pat) for pat in config.routing.split_aware_nets)),
                              split_cost=config.routing.split_cost, split_allow_mm=config.routing.split_allow_mm,
                              split_points=config.routing.split_crossings,
                              reference_layer=dict(config.routing.reference_layer),
                              memory_mb=float(config.routing.pathfinder_memory_mb))


def neck_width(route_width: float, pad_narrow_sides: Iterable[float], min_width: float) -> float:
    """Width of the connections of a net whose SMD pads in the window have these narrow sides: never wider than the
    narrowest pad, so that a route leaves a fine-pitch pin the way the pin's neighbours leave theirs (two POWER routes
    of 0.25 mm cannot leave adjacent pads at 0.4 mm pitch), and never below the board minimum."""
    return max(min_width, min([route_width, *pad_narrow_sides]))


def disk(r_cells: float) -> np.ndarray:
    n = int(math.ceil(r_cells))
    yy, xx = np.mgrid[-n:n + 1, -n:n + 1]
    return (xx * xx + yy * yy) <= r_cells * r_cells + 1e-9


class _Router:
    """The prototype's PF class: runs inside a KiCad child, on a copy of the board, for one window."""

    def __init__(self, path: str, zone: tuple[float, float, float, float], s: PathfinderSettings):
        import pcbnew

        self.pcbnew = pcbnew
        self.s = s
        self.log: list[str] = []
        self.path = path
        self.zone = zone
        self.layers = (pcbnew.F_Cu, pcbnew.B_Cu)
        self.b = pcbnew.LoadBoard(path)
        pro = json.load(open(os.path.splitext(path)[0] + ".kicad_pro", encoding="utf-8"))
        self.class_clear = {c["name"]: c["clearance"] for c in pro["net_settings"]["classes"]}
        self.patterns = [(q["pattern"], q["netclass"]) for q in pro["net_settings"].get("netclass_patterns") or []]
        x0, y0, x1, y1 = zone
        st = s.step_mm
        self.x0, self.y0 = round(x0 - s.margin_mm, 1), round(y0 - s.margin_mm, 1)
        self.nx = int(round((x1 + s.margin_mm - self.x0) / st)) + 1
        self.ny = int(round((y1 + s.margin_mm - self.y0) / st)) + 1
        self.xs = self.x0 + st * np.arange(self.nx)
        self.ys = self.y0 + st * np.arange(self.ny)
        e = self.b.GetBoardEdgesBoundingBox()
        tm = pcbnew.ToMM
        self.edge = (tm(e.GetLeft()), tm(e.GetTop()), tm(e.GetRight()), tm(e.GetBottom()))

    # ---------------------------------------------------------------- classes
    def cls(self, netname: str) -> str:
        for pat, c in self.patterns:
            if fnmatch.fnmatchcase(str(netname), pat):
                return c
        return "Default"

    def clr(self, netname: str) -> float:
        if self.s.isolation_mm is not None and str(netname) in self.s.isolation_nets:
            return self.s.isolation_mm
        return self.class_clear.get(self.cls(netname), 0.15)

    def width(self, netname: str) -> float:
        return self.s.widths.get(self.cls(netname), self.s.widths.get("Default", 0.15))

    def in_zone(self, x: float, y: float) -> bool:
        return self.zone[0] <= x <= self.zone[2] and self.zone[1] <= y <= self.zone[3]

    def reachable(self, it: object) -> bool:
        pcbnew, tm = self.pcbnew, self.pcbnew.ToMM
        if isinstance(it, pcbnew.PAD) or it.Type() == pcbnew.PCB_VIA_T:
            c = it.GetPosition()
            return self.in_area(tm(c.x), tm(c.y))
        return any(self.in_area(tm(v.x), tm(v.y)) for v in (it.GetStart(), it.GetEnd()))

    def in_area(self, x: float, y: float) -> bool:
        return self.x0 <= x <= self.xs[-1] and self.y0 <= y <= self.ys[-1]

    # ---------------------------------------------------------------- rasterising
    def window(self, l: float, t: float, r: float, bt: float) -> tuple[int, int, int, int]:
        st = self.s.step_mm
        return (max(0, int(math.floor((l - self.x0) / st))), min(self.nx, int(math.ceil((r - self.x0) / st)) + 1),
                max(0, int(math.floor((t - self.y0) / st))), min(self.ny, int(math.ceil((bt - self.y0) / st)) + 1))

    def capsule(self, mask: np.ndarray, ax: float, ay: float, bx: float, by: float, m: float) -> None:
        i0, i1, j0, j1 = self.window(min(ax, bx) - m, min(ay, by) - m, max(ax, bx) + m, max(ay, by) + m)
        if i0 >= i1 or j0 >= j1:
            return
        X, Y = np.meshgrid(self.xs[i0:i1], self.ys[j0:j1])
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        u = np.zeros_like(X) if l2 == 0 else np.clip(((X - ax) * dx + (Y - ay) * dy) / l2, 0.0, 1.0)
        mask[j0:j1, i0:i1] |= (X - ax - u * dx) ** 2 + (Y - ay - u * dy) ** 2 <= m * m

    def ring(self, ch: object) -> tuple[list[Point], tuple[int, int, int, int] | None, np.ndarray | None]:
        tm = self.pcbnew.ToMM
        pts = [(tm(ch.CPoint(i).x), tm(ch.CPoint(i).y)) for i in range(ch.PointCount())]
        if not pts:
            return pts, None, None
        i0, i1, j0, j1 = self.window(min(p[0] for p in pts), min(p[1] for p in pts),
                                     max(p[0] for p in pts), max(p[1] for p in pts))
        if i0 >= i1 or j0 >= j1:
            return pts, None, None
        X, Y = np.meshgrid(self.xs[i0:i1], self.ys[j0:j1])
        inside = np.zeros_like(X, dtype=bool)
        for (xa, ya), (xb, yb) in zip(pts, pts[1:] + pts[:1]):
            cond = (ya > Y) != (yb > Y)
            xint = (xb - xa) * (Y - ya) / ((yb - ya) if yb != ya else 1e-12) + xa
            inside ^= cond & (X < xint)
        return pts, (i0, i1, j0, j1), inside

    def poly(self, mask: np.ndarray, s: object) -> None:
        for k in range(s.OutlineCount()):
            _, w, inside = self.ring(s.Outline(k))
            if w is None:
                continue
            i0, i1, j0, j1 = w
            for h in range(s.HoleCount(k)):
                _, wh, ih = self.ring(s.Hole(k, h))
                if wh is None:
                    continue
                a0, a1, b0, b1 = wh
                inside[b0 - j0:b1 - j0, a0 - i0:a1 - i0] &= ~ih
            mask[j0:j1, i0:i1] |= inside

    def pad_mask(self, mask: np.ndarray, p: object, layer: int, grow: float) -> None:
        pcbnew = self.pcbnew
        s = pcbnew.SHAPE_POLY_SET()
        p.TransformShapeToPolygon(s, layer, pcbnew.FromMM(max(grow, 0.0)), pcbnew.FromMM(0.005), pcbnew.ERROR_OUTSIDE)
        self.poly(mask, s)

    # ---------------------------------------------------------------- step 1: rip
    def rip(self, nets: set[int]) -> int:
        pcbnew, tm, fm = self.pcbnew, self.pcbnew.ToMM, self.pcbnew.FromMM
        removed = 0
        zx0, zy0, zx1, zy1 = self.zone
        for t in list(self.b.GetTracks()):
            if t.IsLocked() or t.GetNetCode() not in nets:
                continue
            if t.Type() == pcbnew.PCB_VIA_T:
                if self.in_zone(tm(t.GetPosition().x), tm(t.GetPosition().y)):
                    self.b.Delete(t)
                    removed += 1
                continue
            a = (tm(t.GetStart().x), tm(t.GetStart().y))
            z = (tm(t.GetEnd().x), tm(t.GetEnd().y))
            ia, iz = self.in_zone(*a), self.in_zone(*z)
            dx, dy = z[0] - a[0], z[1] - a[1]
            t0, t1 = 0.0, 1.0
            ok = True
            for p_, q_ in ((-dx, a[0] - zx0), (dx, zx1 - a[0]), (-dy, a[1] - zy0), (dy, zy1 - a[1])):
                if abs(p_) < 1e-12:
                    if q_ < 0:
                        ok = False
                else:
                    r = q_ / p_
                    if p_ < 0:
                        t0 = max(t0, r)
                    else:
                        t1 = min(t1, r)
            if not ok or t0 > t1:
                continue
            if ia and iz:
                self.b.Delete(t)
                removed += 1
                continue
            pa = (a[0] + dx * t0, a[1] + dy * t0)
            pz = (a[0] + dx * t1, a[1] + dy * t1)
            if not ia and not iz:
                t2 = pcbnew.PCB_TRACK(self.b)
                t2.SetLayer(t.GetLayer())
                t2.SetWidth(t.GetWidth())
                t2.SetNet(t.GetNet())
                t2.SetStart(pcbnew.VECTOR2I(fm(pz[0]), fm(pz[1])))
                t2.SetEnd(t.GetEnd())
                self.b.Add(t2)
                t.SetEnd(pcbnew.VECTOR2I(fm(pa[0]), fm(pa[1])))
            elif ia:
                t.SetStart(pcbnew.VECTOR2I(fm(pz[0]), fm(pz[1])))
            else:
                t.SetEnd(pcbnew.VECTOR2I(fm(pa[0]), fm(pa[1])))
            removed += 1
        return removed

    # ---------------------------------------------------------------- step 2: connections
    def connections(self) -> list[dict[str, object]]:
        """Missing links, with the inner planes filled and the outer pours empty."""
        pcbnew = self.pcbnew
        fill_board(self.b)
        for z in self.b.Zones():
            if not z.GetIsRuleArea() and (z.IsOnLayer(self.layers[0]) or z.IsOnLayer(self.layers[1])):
                z.UnFill()
        pcbnew.SaveBoard(self.path, self.b)
        out = os.path.join(tempfile.mkdtemp(prefix="pnr-pf-"), "drc.json")
        subprocess.run(["kicad-cli", "pcb", "drc", "--format", "json", "-o", out, self.path], capture_output=True,
                       check=False)
        self.b = pcbnew.LoadBoard(self.path)
        self.b.BuildConnectivity()
        with open(out, encoding="utf-8") as fh:
            return json.load(fh)["unconnected_items"]

    def item(self, uid: str) -> object:
        for f in self.b.GetFootprints():
            for p in f.Pads():
                if p.m_Uuid.AsString() == uid:
                    return p
        for t in self.b.GetTracks():
            if t.m_Uuid.AsString() == uid:
                return t
        return None

    def plane_zones(self) -> dict[int, list[tuple[int, object]]]:
        """Net code -> [(layer, zone)] of the copper zones on the inner layers."""
        inner = [int(layer) for layer in self.b.GetEnabledLayers().CuStack() if int(layer) not in self.layers]
        out: dict[int, list[tuple[int, object]]] = {}
        for z in self.b.Zones():
            if z.GetIsRuleArea() or z.GetNetCode() <= 0:
                continue
            for layer in inner:
                if z.IsOnLayer(layer):
                    out.setdefault(z.GetNetCode(), []).append((layer, z))
        return out

    def plane_goal(self, zones: list[tuple[int, object]]) -> np.ndarray:
        """Cells where a via of the net lands inside its filled inner copper (half a via and 0.15 mm to spare)."""
        m = np.zeros((self.ny, self.nx), dtype=bool)
        for layer, z in zones:
            self.poly(m, z.GetFilledPolysList(layer))
        r = int(math.ceil((self.s.via_diameter_mm / 2 + 0.15) / self.s.step_mm))
        m = ndimage.binary_erosion(m, structure=disk(r), border_value=0)
        return m.ravel()

    def plane_joined(self, nc: int, zones: list[tuple[int, object]]) -> dict[str, object]:
        """uuid -> item of the copper of net nc joined to its inner plane: everything connected to a via or a through
        pad of the net that stands inside the plane's filled copper."""
        pcbnew = self.pcbnew

        def in_fill(pos: object) -> bool:
            return any(z.GetFilledPolysList(layer).Contains(pos) for layer, z in zones)

        seeds = [t for t in self.b.GetTracks()
                 if t.Type() == pcbnew.PCB_VIA_T and t.GetNetCode() == nc and in_fill(t.GetPosition())]
        seeds += [p for f in self.b.GetFootprints() for p in f.Pads()
                  if p.GetNetCode() == nc and p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH and in_fill(p.GetPosition())]
        joined: dict[str, object] = {}
        for sd in seeds:
            if sd.m_Uuid.AsString() not in joined:
                for x in self.cluster(sd):
                    joined[x.m_Uuid.AsString()] = x
        return joined

    def describe(self, it: object) -> str:
        pcbnew, tm = self.pcbnew, self.pcbnew.ToMM
        if isinstance(it, pcbnew.PAD):
            c = it.GetPosition()
            return f"{it.GetParentFootprint().GetReference()}.{it.GetNumber()} [{it.GetNetname()}] ({tm(c.x):.2f},{tm(c.y):.2f})"
        if it.Type() == pcbnew.PCB_VIA_T:
            c = it.GetPosition()
            return f"via [{it.GetNetname()}] ({tm(c.x):.2f},{tm(c.y):.2f})"
        a, z = it.GetStart(), it.GetEnd()
        return (f"track [{it.GetNetname()}] {'F' if it.GetLayer() == self.layers[0] else 'B'} "
                f"({tm(a.x):.2f},{tm(a.y):.2f})-({tm(z.x):.2f},{tm(z.y):.2f})")

    def cluster(self, it: object) -> list[object]:
        """Every pad, track and via joined to it by copper (zones aside)."""
        con = self.b.GetConnectivity()
        nc = it.GetNetCode()
        seen = {it.m_Uuid.AsString(): it}
        todo = [it]
        while todo:
            x = todo.pop()
            for y in list(con.GetConnectedTracks(x)) + list(con.GetConnectedPads(x)):
                u = y.m_Uuid.AsString()
                if u not in seen and y.GetNetCode() == nc:
                    seen[u] = y
                    todo.append(y)
        return list(seen.values())

    def terminal(self, it: object, w: float, passable: np.ndarray) -> dict[int, np.ndarray]:
        """Start / end cells of a connection: those of the item and of all the copper already joined to it."""
        res: dict[int, list[np.ndarray]] = {}
        for x in self.cluster(it):
            if not self.reachable(x):
                continue
            if isinstance(x, self.pcbnew.PAD):
                parts = self.cells_of(x, w)
            else:
                near = self.cells_of(x, w)
                exact = self.cells_of(x, w, 0.005)
                parts = {}
                for L in set(near) | set(exact):
                    a = near.get(L, np.zeros(0, dtype=np.int64))
                    parts[L] = np.concatenate([exact.get(L, np.zeros(0, dtype=np.int64)), a[passable[L][a]]])
            for L, cells in parts.items():
                if len(cells):
                    res.setdefault(L, []).append(cells)
        return {L: np.unique(np.concatenate(v)) for L, v in res.items()}

    def cells_of(self, it: object, w: float, r: float = 0.06) -> dict[int, np.ndarray]:
        """Grid cells (per layer index) where a route of width w may start / end on item it."""
        pcbnew, tm = self.pcbnew, self.pcbnew.ToMM
        st = self.s.step_mm
        res = {}
        for L, layer in enumerate(self.layers):
            m = np.zeros((self.ny, self.nx), dtype=bool)
            if isinstance(it, pcbnew.PAD):
                if not (it.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH) or it.IsOnLayer(layer)):
                    continue
                c = it.GetPosition()
                bb = it.GetBoundingBox()
                wx, wy = tm(bb.GetWidth()), tm(bb.GetHeight())
                reach = max(0.0, min(0.3, (max(wx, wy) - min(wx, wy)) / 2))
                if wx >= wy:
                    self.capsule(m, tm(c.x) - reach, tm(c.y), tm(c.x) + reach, tm(c.y), 0.08)
                else:
                    self.capsule(m, tm(c.x), tm(c.y) - reach, tm(c.x), tm(c.y) + reach, 0.08)
                if not m.any():
                    i = int(round((tm(c.x) - self.x0) / st))
                    j = int(round((tm(c.y) - self.y0) / st))
                    if 0 <= i < self.nx and 0 <= j < self.ny:
                        m[j, i] = True
            elif it.Type() == pcbnew.PCB_VIA_T:
                c = it.GetPosition()
                self.capsule(m, tm(c.x), tm(c.y), tm(c.x), tm(c.y), r)
            else:
                if it.GetLayer() != layer:
                    continue
                self.capsule(m, tm(it.GetStart().x), tm(it.GetStart().y), tm(it.GetEnd().x), tm(it.GetEnd().y), r)
            if m.any():
                res[L] = np.flatnonzero(m)
        return res

    # ---------------------------------------------------------------- split reference planes
    def split_map(self, band_mm: float) -> tuple[sp.SplitMap, int]:
        """The split cells of the reference planes of F.Cu and B.Cu (filled copper, antipads closed), and the number
        of allowed crossings found (routing.split_crossings, else the stitching capacitors)."""
        pcbnew, tm = self.pcbnew, self.pcbnew.ToMM
        st = self.s.step_mm
        ref = np.full((2, self.ny, self.nx), -1, dtype=np.int32)
        allowed = np.zeros((2, self.ny, self.nx), dtype=bool)
        close_r = (self.s.via_diameter_mm / 2 + 0.35) / st
        allow_r = self.s.split_allow_mm / st
        n_points = 0
        caps = [(f.GetReference(), list(f.Pads())) for f in self.b.GetFootprints()
                if f.GetReference().startswith("C") and len(f.Pads()) == 2]
        refs = reference_layers(self.b, self.s.reference_layer)
        for L, layer in enumerate(refs[int(cu)] for cu in self.layers):
            if layer is None:
                continue
            ref[L] = 0
            for z in self.b.Zones():
                if z.GetIsRuleArea() or z.GetNetCode() <= 0 or not z.IsOnLayer(layer):
                    continue
                m = np.zeros((self.ny, self.nx), dtype=bool)
                self.poly(m, z.GetFilledPolysList(layer))
                m = sp.close_antipads(m, close_r)
                ref[L][m & (ref[L] == 0)] = z.GetNetCode()
            if self.s.split_points is not None:
                points = list(self.s.split_points)
            else:
                cells = [(name, [(p.GetNetCode(), int(round((tm(p.GetPosition().x) - self.x0) / st)),
                                  int(round((tm(p.GetPosition().y) - self.y0) / st))) for p in pads])
                         for name, pads in caps]
                found = set(sp.stitching_points(ref[L], cells))
                points = [(tm(f.GetPosition().x), tm(f.GetPosition().y)) for f in self.b.GetFootprints()
                          if f.GetReference() in found]
            n_points += len(points)
            for x, y in points:
                allowed[L] |= sp.disk_at(self.nx, self.ny, (x - self.x0) / st, (y - self.y0) / st, allow_r)
        return sp.split_map(ref, band_mm / st, allowed), n_points

    # ---------------------------------------------------------------- hard obstacles
    def hard_masks(self, half: float) -> list[np.ndarray]:
        """Per layer: the board-edge band where the centre of a track (or via) of half width `half` may not go."""
        masks = []
        for _ in self.layers:
            m = np.zeros((self.ny, self.nx), dtype=bool)
            e = self.pcbnew.ToMM(self.b.GetDesignSettings().m_CopperEdgeClearance) + half + self.s.delta_hard_mm
            m[:, (self.xs < self.edge[0] + e) | (self.xs > self.edge[2] - e)] = True
            m[(self.ys < self.edge[1] + e) | (self.ys > self.edge[3] - e), :] = True
            masks.append(m)
        return masks

    def obstacle_items(self) -> list[tuple[object, int | None, str]]:
        """(item, layer index or None for both, kind) of every copper item."""
        pcbnew = self.pcbnew
        out: list[tuple[object, int | None, str]] = []
        for t in self.b.GetTracks():
            if t.Type() == pcbnew.PCB_VIA_T:
                out.append((t, None, "via"))
            elif t.GetLayer() in self.layers:
                out.append((t, self.layers.index(t.GetLayer()), "track"))
        for f in self.b.GetFootprints():
            for p in f.Pads():
                through = p.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH)
                for L, layer in enumerate(self.layers):
                    if through or p.IsOnLayer(layer):
                        out.append((p, L, "pad"))
        return out

    def draw_item(self, mask_by_layer: list[np.ndarray], it: object, L: int | None, kind: str, grow: float) -> None:
        tm = self.pcbnew.ToMM
        bb = it.GetBoundingBox()
        if tm(bb.GetRight()) + grow < self.x0 or tm(bb.GetLeft()) - grow > self.xs[-1] or \
                tm(bb.GetBottom()) + grow < self.y0 or tm(bb.GetTop()) - grow > self.ys[-1]:
            return
        if kind == "via":
            c = it.GetPosition()
            for m in mask_by_layer:
                self.capsule(m, tm(c.x), tm(c.y), tm(c.x), tm(c.y), tm(it.GetWidth(self.layers[0])) / 2 + grow)
        elif kind == "track":
            self.capsule(mask_by_layer[L], tm(it.GetStart().x), tm(it.GetStart().y), tm(it.GetEnd().x),
                         tm(it.GetEnd().y), tm(it.GetWidth()) / 2 + grow)
        else:
            self.pad_mask(mask_by_layer[L], it, self.layers[L], grow)

    # ---------------------------------------------------------------- masks
    def free_masks(self, items: list[tuple[object, int | None, str]], task_nets: set[int], net_of_task: list[int],
                   task_w: list[tuple[float, float]], no_via_in_pad: np.ndarray,
                   ref_wc: tuple[float, float]) -> tuple[pm.NetMasks, np.ndarray]:
        """Per net to route: the cells its tracks may use (2, N) and where its vias may not stand (N): the board edge
        band, the other nets' copper grown by the clearance and the rule areas, per (width, clearance) class. Kept
        as one pair of masks per class and, per net, the cells where only its own copper blocks the class. Also the
        passable cells of the reference class (common), for the global routing step."""
        pcbnew = self.pcbnew
        s = self.s
        via_d = s.via_diameter_mm
        N = self.nx * self.ny
        out = pm.NetMasks(N)
        common = np.ones((2, N), dtype=bool)
        tr = [np.zeros((self.ny, self.nx), dtype=bool) for _ in self.layers]
        vi = [np.zeros((self.ny, self.nx), dtype=bool) for _ in self.layers]
        own_items: dict[int, list[tuple[object, int | None, str]]] = {nc: [] for nc in task_nets}
        other_items: list[tuple[object, int | None, str]] = []
        for x in items:
            (own_items[x[0].GetNetCode()] if x[0].GetNetCode() in own_items else other_items).append(x)
        class_of = {nc: task_w[net_of_task.index(nc)] for nc in task_nets}
        tm = pcbnew.ToMM
        for (w, c) in sorted(set(task_w)):
            base_tr = self.hard_masks(w / 2)
            base_vi = self.hard_masks(via_d / 2)
            for it, L, kind in other_items:
                g = max(c, self.clr(it.GetNetname())) + s.delta_hard_mm
                self.draw_item(base_tr, it, L, kind, g + w / 2)
                self.draw_item(base_vi, it, L, kind, g + via_d / 2)
            cnt_tr = np.zeros((2, N), dtype=np.int16)
            cnt_vi = np.zeros(N, dtype=np.int16)
            own: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}
            for nc in task_nets:
                box: list[int] | None = None
                for it, L, kind in own_items[nc]:
                    g = max(c, self.clr(it.GetNetname())) + s.delta_hard_mm
                    self.draw_item(tr, it, L, kind, g + w / 2)
                    self.draw_item(vi, it, L, kind, g + via_d / 2)
                    bb = it.GetBoundingBox()
                    m = g + max(w, via_d) / 2 + 2 * s.step_mm
                    i0, i1, j0, j1 = self.window(tm(bb.GetLeft()) - m, tm(bb.GetTop()) - m, tm(bb.GetRight()) + m,
                                                 tm(bb.GetBottom()) + m)
                    if i0 < i1 and j0 < j1:
                        box = [i0, i1, j0, j1] if box is None else [min(box[0], i0), max(box[1], i1),
                                                                    min(box[2], j0), max(box[3], j1)]
                if box is None:
                    e = np.zeros(0, dtype=np.int32)
                    own[nc] = (e, e, e)
                    continue
                i0, i1, j0, j1 = box
                win = (slice(j0, j1), slice(i0, i1))

                def cells(m: np.ndarray) -> np.ndarray:
                    jj, ii = np.nonzero(m)
                    return ((jj + j0) * self.nx + ii + i0).astype(np.int32)

                own[nc] = (cells(tr[0][win]), cells(tr[1][win]), cells(vi[0][win] | vi[1][win]))
                for m in (*tr, *vi):
                    m[win] = False
                t0, t1, v = own[nc]
                cnt_tr[0][t0] += 1
                cnt_tr[1][t1] += 1
                cnt_vi[v] += 1
            for z in self.b.Zones():
                if z.GetIsRuleArea():
                    for L, layer in enumerate(self.layers):
                        if z.IsOnLayer(layer):
                            if z.GetDoNotAllowTracks():
                                self.poly(base_tr[L], z.Outline())
                            if z.GetDoNotAllowVias():
                                self.poly(base_vi[L], z.Outline())
            blocked = [base_tr[L].ravel() for L in range(2)]
            base_v = (base_vi[0] | base_vi[1]).ravel()
            passable = np.stack([~(blocked[L] | (cnt_tr[L] > 0)) for L in range(2)])
            if (w, c) == ref_wc:
                common = passable
            out.add_class((w, c), passable, base_v | (cnt_vi > 0) | no_via_in_pad)
            for nc in task_nets:
                if class_of[nc] != (w, c):
                    continue
                t0, t1, v = own[nc]
                open_cells = tuple(t[(cnt_tr[L][t] == 1) & ~blocked[L][t]] for L, t in enumerate((t0, t1)))
                via_open = v[(cnt_vi[v] == 1) & ~base_v[v] & ~no_via_in_pad[v]]
                out.add_net(nc, (w, c), open_cells, via_open,
                            s.net_layer.get(self.b.GetNetInfo().GetNetItem(nc).GetNetname()))
            del base_tr, base_vi, blocked, base_v, cnt_tr, cnt_vi, own
        return out, common

    # ---------------------------------------------------------------- step 3: PathFinder
    def run(self) -> list[str]:
        pcbnew, tm = self.pcbnew, self.pcbnew.ToMM
        s = self.s
        via_d, via_drill = s.via_diameter_mm, s.via_drill_mm
        zone_nets: set[int] = set()
        for f in self.b.GetFootprints():
            for p in f.Pads():
                c = p.GetPosition()
                if p.GetNetCode() > 0 and p.GetNetname() not in s.fixed_nets and self.in_zone(tm(c.x), tm(c.y)):
                    zone_nets.add(p.GetNetCode())
        for t in self.b.GetTracks():
            if t.GetNetCode() > 0 and not t.IsLocked() and t.GetNetname() not in s.fixed_nets:
                a, z = t.GetStart(), t.GetEnd()
                if self.in_zone(tm(a.x), tm(a.y)) or self.in_zone(tm(z.x), tm(z.y)):
                    zone_nets.add(t.GetNetCode())
        self.log.append(f"pathfinder: window nets {len(zone_nets)}, items ripped {self.rip(zone_nets)}")
        conns = self.connections()
        planes = self.plane_zones()
        joined_of: dict[int, dict[str, object]] = {}
        tasks: list[list[object]] = []
        plane_items: dict[str, object] = {}
        for u in conns:
            if len(u["items"]) != 2:
                continue
            its = [self.item(i["uuid"]) for i in u["items"]]
            real = [it for it in its if it is not None]
            if not real or real[0].GetNetCode() <= 0 or real[0].GetNetname() in s.fixed_nets:
                continue
            nc0 = real[0].GetNetCode()
            if nc0 in planes:
                if nc0 not in joined_of:
                    joined_of[nc0] = self.plane_joined(nc0, planes[nc0])
                for it in real:
                    if self.reachable(it) and it.m_Uuid.AsString() not in joined_of[nc0]:
                        plane_items[it.m_Uuid.AsString()] = it
                continue
            if len(real) != 2 or not any(self.reachable(it) for it in real):
                continue
            tasks.append(real)
        n_pair = len(tasks)
        tasks += [[it] for it in plane_items.values()]
        self.log.append(f"pathfinder: connections to route {n_pair} + {len(plane_items)} plane drops "
                        f"(of {len(conns)} unconnected on the board)")
        if not tasks:
            pcbnew.SaveBoard(self.path, self.b)
            return self.log
        items = self.obstacle_items()
        min_w = tm(self.b.GetDesignSettings().m_TrackMinWidth)
        pad_sides: dict[int, list[float]] = {}
        for its in tasks:
            for it in its:
                if isinstance(it, pcbnew.PAD) and it.GetAttribute() == pcbnew.PAD_ATTRIB_SMD:
                    pad_sides.setdefault(it.GetNetCode(), []).append(tm(min(it.GetSize().x, it.GetSize().y)))
        net_of_task: list[int] = []
        task_w: list[tuple[float, float]] = []
        for its in tasks:
            name = str(its[0].GetNetname())
            nc = its[0].GetNetCode()
            net_of_task.append(nc)
            task_w.append((neck_width(self.width(name), pad_sides.get(nc, []), min_w), self.clr(name)))
        task_nets = set(net_of_task)
        N = self.nx * self.ny
        smd = [np.zeros((self.ny, self.nx), dtype=bool) for _ in self.layers]
        for it, L, kind in items:
            if kind == "pad" and it.GetAttribute() == pcbnew.PAD_ATTRIB_SMD:
                self.draw_item(smd, it, L, kind, via_d / 2 + 0.05)
        no_via_in_pad = (smd[0] | smd[1]).ravel()
        del smd
        items_of: dict[int, list[tuple[object, int | None, str]]] = {}
        for x in items:
            items_of.setdefault(x[0].GetNetCode(), []).append(x)
        ref_w, ref_c = s.widths.get("Default", 0.15), self.class_clear.get("Default", 0.15)
        ref_wc = min(set(task_w), key=lambda wc: (abs(wc[0] - ref_w) + abs(wc[1] - ref_c), wc))
        plane_nets = {net_of_task[k] for k, its in enumerate(tasks) if len(its) == 1}
        est = pm.estimate(self.nx, self.ny, len(task_nets), len(tasks), len(set(task_w)),
                          len({w for w, _ in task_w}), len(plane_nets), s.threads, s.backend,
                          any(self.b.GetNetInfo().GetNetItem(nc).GetNetname() in s.split_nets for nc in task_nets))
        self.log.append(f"pathfinder: memory estimate {est.total_mb:.0f} MB ({est.describe()} MB), budget "
                        f"{s.memory_mb:.0f} MB")
        refused = pm.over_budget(est, s.memory_mb)
        if refused is not None:
            self.log.append(refused)
            return self.log
        free_by_net, common = self.free_masks(items, task_nets, net_of_task, task_w, no_via_in_pad, ref_wc)
        for nc in task_nets:
            ring = np.zeros((self.ny, self.nx), dtype=bool)
            centre = np.zeros((self.ny, self.nx), dtype=bool)
            for it, L, kind in items_of.get(nc, []):
                if L == 1:
                    continue
                if kind == "via":
                    drill = tm(it.GetDrillValue())
                elif kind == "pad" and it.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
                    drill = tm(min(it.GetDrillSize().x, it.GetDrillSize().y))
                else:
                    continue
                cx, cy = tm(it.GetPosition().x), tm(it.GetPosition().y)
                self.capsule(ring, cx, cy, cx, cy, drill / 2 + s.hole_gap_mm + via_drill / 2)
                if kind == "via":
                    self.capsule(centre, cx, cy, cx, cy, 0.06)
            if ring.any():
                free_by_net.add_ring(nc, np.flatnonzero(ring & ~centre))
        srcs = [self.terminal(its[0], task_w[k][0], free_by_net[net_of_task[k]][0]) for k, its in enumerate(tasks)]
        dsts = [self.terminal(its[1], task_w[k][0], free_by_net[net_of_task[k]][0]) if len(its) == 2 else None
                for k, its in enumerate(tasks)]
        empty = [k for k in range(len(tasks)) if not srcs[k] or dsts[k] == {}]
        if empty:
            self.log.append(f"pathfinder: connections without a terminal cell in the area (skipped): {len(empty)}")
            keep = [k for k in range(len(tasks)) if k not in empty]
            tasks = [tasks[k] for k in keep]
            srcs = [srcs[k] for k in keep]
            dsts = [dsts[k] for k in keep]
            net_of_task = [net_of_task[k] for k in keep]
            task_w = [task_w[k] for k in keep]
            task_nets = set(net_of_task)
        goal_of: dict[int, tuple[np.ndarray, np.ndarray, list[np.ndarray]]] = {}
        for nc in {net_of_task[k] for k in range(len(tasks)) if dsts[k] is None}:
            g = self.plane_goal(planes[nc])
            cu_m = [np.zeros((self.ny, self.nx), dtype=bool) for _ in self.layers]
            joined = joined_of.get(nc) or self.plane_joined(nc, planes[nc])
            for it, L, kind in items_of.get(nc, []):
                if it.m_Uuid.AsString() in joined and self.reachable(it):
                    self.draw_item(cu_m, it, L, kind, 0.0)
            cu = [cu_m[0].ravel(), cu_m[1].ravel()]
            hd = ndimage.distance_transform_edt(~(g | cu[0] | cu[1]).reshape(self.ny, self.nx)).ravel()
            goal_of[nc] = (g, hd, cu)
        order = sorted(range(len(tasks)), key=lambda k: 0 if dsts[k] is None else self.span(srcs[k], dsts[k]))
        x0, y0, x1, y1 = self.zone
        split = None
        aware = {nc for nc in task_nets if self.b.GetNetInfo().GetNetItem(nc).GetNetname() in s.split_nets}
        if aware:
            band = max(task_w[k][0] for k in range(len(tasks)) if net_of_task[k] in aware) / 2
            split, n_points = self.split_map(band)
            self.log.append(f"pathfinder: split-aware nets {len(aware)}, split cells F {int(split.mask[0].sum())} "
                            f"B {int(split.mask[1].sum())}, allowed crossings {n_points}, cost "
                            f"{'forbidden' if math.isinf(s.split_cost) else s.split_cost}")
        corridors = None
        if s.global_tile_mm > 0 and (x1 - x0) * (y1 - y0) > s.global_min_mm ** 2:
            corridors = self.corridors(srcs, dsts, net_of_task, order, common, ref_w + ref_c, split, aware)
        paths, stats = self.negotiate(srcs, dsts, net_of_task, task_w, free_by_net, goal_of, order, corridors,
                                      split, aware)
        if corridors is not None:
            self.log.append(f"pathfinder: corridors left: {len(stats['fallbacks'])} without a path in theirs, "
                            f"{len(stats['released'])} still in conflict after {CORRIDOR_PASSES} passes")
        for k in stats["first_unrouted"]:
            self.log.append("pathfinder: no path: " + " -> ".join(self.describe(it) for it in tasks[k]))
        for k in range(len(tasks)):
            if paths[k] is None:
                self.log.append("pathfinder: still unrouted: " + " -> ".join(self.describe(it) for it in tasks[k]))
        self.write(tasks, paths, task_w)
        return self.log

    def negotiate(self, srcs: list[dict[int, np.ndarray]], dsts: list[dict[int, np.ndarray] | None],
                  net_of_task: list[int], task_w: list[tuple[float, float]],
                  free_by_net: Mapping[int, tuple[np.ndarray, np.ndarray]],
                  goal_of: Mapping[int, tuple[np.ndarray, np.ndarray, list[np.ndarray]]],
                  order: list[int], corridors: list[gl.Corridor | np.ndarray | None] | None = None,
                  split: sp.SplitMap | None = None, aware: set[int] | None = None
                  ) -> tuple[list[list[tuple[int, int]] | None], dict[str, object]]:
        """The negotiated-congestion passes over the connections (cell grid only, no board): their paths and the
        statistics of the passes (passes, conflicting cells and nets at the end, connections routed in each pass,
        connections without a path in the first pass, connections that left their corridor). corridors[k]: the
        only cells (both layers) connection k may use, None for the whole window; a connection with no path in its
        corridor, or routed again in more than CORRIDOR_PASSES passes, is routed in the whole window from then on.
        split: the split cells of the reference planes; the connections of the nets in aware pay s.split_cost on
        them (or may not use them when it is inf)."""
        s = self.s
        n_tasks = len(net_of_task)
        task_nets = set(net_of_task)
        N = self.nx * self.ny
        via_d, via_drill = s.via_diameter_mm, s.via_drill_mm
        widths = sorted({w for w, _ in task_w})
        net_w = {nc: task_w[net_of_task.index(nc)][0] for nc in task_nets}
        net_wc = {nc: task_w[net_of_task.index(nc)] for nc in task_nets}
        none = np.zeros(0, dtype=np.int64)
        # per net: its track cells per layer and its via cells (sorted cell indices, never full-grid masks)
        center: dict[int, tuple[np.ndarray, np.ndarray]] = {nc: (none, none) for nc in task_nets}
        vias: dict[int, np.ndarray] = {nc: none for nc in task_nets}
        cnt_c = {w: np.zeros((2, N), dtype=np.int16) for w in widths}
        cnt_v = np.zeros(N, dtype=np.int16)
        hist = np.zeros((2, N), dtype=np.float64)
        paths: list[list[tuple[int, int]] | None] = [None] * n_tasks
        search = self.astar_rust if s.backend == "rust" else self.astar
        conflicts = self.conflicts_rust if s.backend == "rust" else self.conflicts
        hole_r = (via_drill + s.hole_gap_mm) / s.step_mm
        hole_disk = disk(hole_r)
        parallel = s.backend == "rust" and s.threads > 1
        chunk = 2 * s.threads
        boxes: tuple[int | None, ...] = (60, 150, None)
        corridor = list(corridors) if corridors is not None else [None] * n_tasks
        fallbacks: list[int] = []
        released: list[int] = []
        is_aware = [split is not None and aware is not None and net_of_task[k] in aware for k in range(n_tasks)]
        forbid = math.isinf(s.split_cost)
        split_cost = None
        if split is not None and any(is_aware) and not forbid:
            split_cost = np.ascontiguousarray(split.mask * s.split_cost, dtype=np.float64)

        def split_of(k: int) -> np.ndarray | None:
            return split_cost if is_aware[k] else None

        def occupy(nc: int, sign: int) -> None:
            wn = net_w[nc]
            for L in range(2):
                cnt_c[wn][L][center[nc][L]] += sign
            cnt_v[vias[nc]] += sign

        def rip(k: int) -> None:
            """Removes connection k from the occupancy."""
            place(k, None)

        def place(k: int, path: list[tuple[int, int]] | None) -> None:
            """Sets the path of connection k (None: none) in the occupancy."""
            nc = net_of_task[k]
            occupy(nc, -1)
            paths[k] = path
            t0, t1, v = self.occupation(nc, paths, net_of_task)
            center[nc], vias[nc] = (t0, t1), v
            occupy(nc, 1)

        def others_of(k: int, cc: Mapping[float, np.ndarray] | None = None, cv: np.ndarray | None = None
                      ) -> tuple[dict[float, np.ndarray], np.ndarray, float, float]:
            """The other nets' copper (per width) and vias seen by connection k, with its width and clearance; cc
            and cv: the use counts to read (default: the present ones)."""
            cc = cnt_c if cc is None else cc
            cv = cnt_v if cv is None else cv
            nc = net_of_task[k]
            wn = net_w[nc]
            w, c = task_w[k]
            own = cc[wn].copy()
            for L in range(2):
                own[L][center[nc][L]] -= 1
            ov = cv.copy()
            ov[vias[nc]] -= 1
            return {wo: (own if wo == wn else cc[wo]) for wo in widths}, ov, w, c

        def costs(k: int) -> tuple[np.ndarray, np.ndarray]:
            """Cells too close to the other nets' copper, for a track and for a via of connection k."""
            return conflicts(*others_of(k))

        def free(k: int) -> tuple[np.ndarray, np.ndarray]:
            """Passable cells and via block of connection k, its own vias' holes kept apart."""
            nc = net_of_task[k]
            passable, vi_block = free_by_net[nc]
            cor = corridor[k]
            if cor is not None:
                passable = passable & (cor.cells() if isinstance(cor, gl.Corridor) else cor)[None, :]
            if forbid and is_aware[k]:
                passable = passable & ~split.mask
            if len(vias[nc]):
                own_v = np.zeros(N, dtype=bool)
                own_v[vias[nc]] = True
                if s.backend == "rust":
                    near_own = load_pfcore().dilate_disk(self.nx, self.ny, own_v, hole_r)
                else:
                    near_own = ndimage.binary_dilation(own_v.reshape(self.ny, self.nx), structure=hole_disk).ravel()
                vi_block = vi_block | (near_own & ~own_v)
            return passable, vi_block

        def search_in(k: int, conf_t: np.ndarray, conf_v: np.ndarray) -> list[tuple[int, int]] | None:
            """Path of connection k in its corridor (growing boxes), else in the whole window."""
            plane = goal_of.get(net_of_task[k]) if dsts[k] is None else None
            while True:
                passable, vi_block = free(k)
                for box in boxes:
                    path = search(srcs[k], dsts[k], conf_t, conf_v, hist, pfac, passable, vi_block, box, plane,
                                  split_of(k))
                    if path is not None:
                        return path
                if corridor[k] is None:
                    return None
                corridor[k] = None
                fallbacks.append(k)

        task_box = [self.task_box(srcs[k], dsts[k], task_w[k], via_d) for k in range(n_tasks)]
        pfac = s.pf0
        to_route = list(order)
        bad: set[int] = set()
        n_conf = 0
        n_batches = 0
        routed: list[list[int]] = []
        first_unrouted: list[int] = []
        stopped = False

        def out_of_time() -> bool:
            nonlocal stopped
            stopped = stopped or (s.deadline is not None and time.monotonic() > s.deadline)
            return stopped

        for it_no in range(s.iterations):
            routed.append(list(to_route))
            if not parallel:
                for k in to_route:
                    if out_of_time():
                        break
                    rip(k)
                    conf_t, conf_v = costs(k)
                    place(k, search_in(k, conf_t, conf_v))
            else:
                batches = batches_of(to_route, net_of_task, task_box)
                n_batches += len(batches)
                for batch in batches:
                    if out_of_time():
                        break
                    # The batch sees the occupancy at its start; it is searched in chunks of 2 x threads jobs (the
                    # full-grid arrays of a job live only during its chunk) and placed once all are searched.
                    snap_c: Mapping[float, np.ndarray] = cnt_c
                    snap_v = cnt_v
                    if len(batch) > chunk:
                        snap_c = {w: a.copy() for w, a in cnt_c.items()}
                        snap_v = cnt_v.copy()
                    found_all: list[list[tuple[int, int]] | None] = []
                    for q in range(0, len(batch), chunk):
                        part = batch[q:q + chunk]
                        conf = load_pfcore().conflicts_batch(
                            self.nx, self.ny, [self.conflict_job(*others_of(k, snap_c, snap_v)) for k in part],
                            s.step_mm, s.threads)
                        for k in part:
                            rip(k)
                        jobs = []
                        for k, (conf_t, conf_v) in zip(part, conf):
                            passable, vi_block = free(k)
                            plane = goal_of.get(net_of_task[k]) if dsts[k] is None else None
                            jobs.append(_job(srcs[k], dsts[k], conf_t, conf_v, passable, vi_block, plane))
                        found = load_pfcore().astar_batch(self.nx, self.ny, jobs, hist, float(pfac), s.bend,
                                                          s.via_cost, list(boxes), s.threads, split_cost,
                                                          [is_aware[k] for k in part] if split_cost is not None
                                                          else None)
                        del jobs
                        for k, path, (conf_t, conf_v) in zip(part, found, conf):
                            if path is None and corridor[k] is not None:
                                path = search_in(k, conf_t, conf_v)
                            found_all.append(path)
                        del conf
                    del snap_c, snap_v
                    for k, path in zip(batch, found_all):
                        place(k, path)
            bad = set()
            n_conf = 0
            hot = np.zeros(N, dtype=bool)
            conf_of: dict[int, tuple[set[int], set[int], set[int]]] = {}
            for nc in task_nets:
                h0, h1, hv = self.net_conflicts(center[nc], vias[nc], net_w[nc], net_wc[nc], cnt_c, cnt_v)
                n = len(h0) + len(h1) + len(hv)
                if n:
                    bad.add(nc)
                    n_conf += n
                    conf_of[nc] = (set(h0.tolist()), set(h1.tolist()), set(hv.tolist()))
                    hist[0][h0] += s.hf
                    hist[1][h1] += s.hf
                    hist[0][hv] += s.hf
                    hist[1][hv] += s.hf
                    hot[h0] = True
                    hot[h1] = True
                    hot[hv] = True
            unrouted = [k for k in range(n_tasks) if paths[k] is None]
            self.log.append(f"pathfinder: iteration {it_no}: conflicting cells {n_conf} in {len(bad)} nets, "
                            f"unrouted {len(unrouted)}, pfac {pfac:.2f}")
            if it_no == 0:
                first_unrouted = unrouted
            if not bad and not unrouted:
                break
            if stopped:
                self.log.append(f"pathfinder: stopped in pass {it_no}: no time left in the budget")
                break
            pfac = min(s.pf_max, pfac * s.pf_grow)
            hot2 = np.zeros(N, dtype=bool)
            if hot.any():
                hot2 = ndimage.binary_dilation(hot.reshape(self.ny, self.nx),
                                               structure=disk(s.neigh_mm / s.step_mm)).ravel()
            if s.reroute == "connection":
                to_route = [k for k in order if paths[k] is None
                            or self.path_hits(paths[k], conf_of.get(net_of_task[k]), hot2)]
            else:
                near = {nc for nc in task_nets if bool(hot2[center[nc][0]].any() or hot2[center[nc][1]].any())}
                to_route = [k for k in order if net_of_task[k] in bad or net_of_task[k] in near or paths[k] is None]
            for k in to_route:
                if corridor[k] is not None and sum(k in r for r in routed) > CORRIDOR_PASSES:
                    corridor[k] = None
                    released.append(k)
            random.Random(s.seed * 1000 + it_no).shuffle(to_route)
        if parallel:
            self.log.append(f"pathfinder: {s.threads} threads, {n_batches} batches for {len(routed)} passes")
        if bad:
            self.log.append(f"pathfinder: not converged after {s.iterations} iterations: {n_conf} conflicting cells in "
                            f"{len(bad)} nets")
        stats: dict[str, object] = {"passes": len(routed), "conflicting_cells": n_conf, "conflicting_nets": len(bad),
                                    "routed": routed, "first_unrouted": first_unrouted,
                                    "fallbacks": fallbacks, "released": released}
        return paths, stats

    def net_conflicts(self, cen: tuple[np.ndarray, np.ndarray], via: np.ndarray, wn: float,
                      wc: tuple[float, float], cnt_c: Mapping[float, np.ndarray], cnt_v: np.ndarray
                      ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """The cells of one net (tracks per layer cen, vias via, routed width wn, class wc) too close to the other
        nets' copper: conflicts() restricted to the box of the net's cells grown by the largest clearance distance,
        which gives the same cells as on the whole grid (no copper farther than that distance counts)."""
        allc = np.concatenate([cen[0], cen[1], via])
        if not len(allc):
            return cen[0], cen[1], via
        nx, ny = self.nx, self.ny
        w, c = wc
        delta, via_d = self.s.delta_mm, self.s.via_diameter_mm
        reach = max([w / 2 + via_d / 2 + c + delta, via_d + c + delta]
                    + [max(w, via_d) / 2 + wo / 2 + c + delta for wo in cnt_c])
        i0, j0, i1, j1 = pm.crop_box(allc, nx, ny, pm.grow_cells(reach, self.s.step_mm))
        cw, ch = i1 - i0, j1 - j0

        def local(cells: np.ndarray) -> np.ndarray:
            return (cells // nx - j0) * cw + (cells % nx - i0)

        others: dict[float, np.ndarray] = {}
        for wo, a in cnt_c.items():
            crop = np.ascontiguousarray(a.reshape(2, ny, nx)[:, j0:j1, i0:i1].reshape(2, cw * ch))
            if wo == wn:
                crop[0][local(cen[0])] -= 1
                crop[1][local(cen[1])] -= 1
            others[wo] = crop
        ov = np.ascontiguousarray(cnt_v.reshape(ny, nx)[j0:j1, i0:i1].ravel())
        ov[local(via)] -= 1
        if self.s.backend == "rust":
            conf_t, conf_v = load_pfcore().conflicts(cw, ch, *self.conflict_job(others, ov, w, c), self.s.step_mm)
        else:
            conf_t, conf_v = _conflicts(cw, ch, self.s.step_mm, delta, via_d, others, ov, w, c)
        lv = local(via)
        return (cen[0][conf_t[0][local(cen[0])]], cen[1][conf_t[1][local(cen[1])]],
                via[conf_v[lv]])

    def corridors(self, srcs: list[dict[int, np.ndarray]], dsts: list[dict[int, np.ndarray] | None],
                  net_of_task: list[int], order: list[int], common: np.ndarray,
                  pitch_mm: float, split: sp.SplitMap | None = None,
                  aware: set[int] | None = None) -> list[gl.Corridor | None]:
        """Global routing on tiles (pathfinder_global): the corridor of every connection, None for a plane drop or
        a connection without a tile path. common: the cells passable for the reference class, pitch_mm its track
        width plus clearance. The connections of the nets in aware pay s.split_cost (in tile steps) on the tile
        edges across a split of their reference plane."""
        s = self.s
        t = max(2, int(round(s.global_tile_mm / s.step_mm)))
        g = gl.tile_capacities(common, self.nx, self.ny, t, s.step_mm, pitch_mm)
        tiles = g.tx_n * g.ty_n

        def nodes(cells: dict[int, np.ndarray]) -> list[int]:
            return sorted({L * tiles + g.tile_of(int(c)) for L, cs in cells.items() for c in cs})

        terms: list[tuple[list[int], list[int]] | None] = [
            None if dst is None else (nodes(src), nodes(dst)) for src, dst in zip(srcs, dsts)]
        pen = None
        flags = None
        if split is not None and aware:
            pen = gl.split_penalties(g, split.ref, split.allowed, s.split_cost)
            flags = [nc in aware for nc in net_of_task]
        tpaths, st = gl.global_route(g, terms, net_of_task, order, s.via_cost / t, s.pf0, s.pf_grow, s.hf,
                                     s.iterations, pen, flags)
        self.log.append(f"pathfinder: global routing on {g.tx_n} x {g.ty_n} tiles of {t} cells: {st['passes']} "
                        f"passes, overflow {st['overflow']}")
        return [None if tp is None else gl.corridor_of(g, tp) for tp in tpaths]

    def path_hits(self, path: list[tuple[int, int]], hits: tuple[set[int], set[int], set[int]] | None,
                  hot2: np.ndarray) -> bool:
        """True when this path (one connection) uses a conflicting cell of its net (hits: the track cells per layer
        and the via cells in conflict) or passes within the near-conflict distance (hot2) of a conflict."""
        cells = np.array([c for c, _ in path], dtype=np.int64)
        if hot2[cells].any():
            return True
        if hits is None:
            return False
        h0, h1, hv = hits
        for i, (c, L) in enumerate(path):
            is_via = L == 2 or (i > 0 and path[i - 1][1] != L)
            if is_via:
                if c in hv or c in h0 or c in h1:
                    return True
            elif c in (h0, h1)[L]:
                return True
        return False

    def occupation(self, nc: int, paths: list[list[tuple[int, int]] | None],
                   net_of_task: list[int]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """The cells of net nc's paths: track cells of F.Cu and of B.Cu (a via counts on both) and via cells,
        sorted."""
        cen: tuple[set[int], set[int]] = (set(), set())
        via: set[int] = set()
        for k, p in enumerate(paths):
            if p is None or net_of_task[k] != nc:
                continue
            for i, (c, L) in enumerate(p):
                if L == 2 or (i > 0 and p[i - 1][1] != L):
                    via.add(c)
                    cen[0].add(c)
                    cen[1].add(c)
                else:
                    cen[L].add(c)

        def arr(x: set[int]) -> np.ndarray:
            return np.array(sorted(x), dtype=np.int64)

        return arr(cen[0]), arr(cen[1]), arr(via)

    def conflicts(self, others: dict[float, np.ndarray], ov: np.ndarray, w: float,
                  c: float) -> tuple[np.ndarray, np.ndarray]:
        """Cells where a track (per layer) or a via of this net would be too close to another net's copper."""
        return _conflicts(self.nx, self.ny, self.s.step_mm, self.s.delta_mm, self.s.via_diameter_mm, others, ov, w, c)

    def task_box(self, src: dict[int, np.ndarray], dst: dict[int, np.ndarray] | None, wc: tuple[float, float],
                 via_d: float) -> tuple[int, int, int, int]:
        """Cell box (i0, j0, i1, j1) of the terminals of a connection, grown by its half width (or half a via),
        its clearance and the via diameter: two connections whose boxes do not overlap can be routed in parallel."""
        cells = np.concatenate([v for v in list(src.values()) + list((dst or {}).values())])
        i, j = cells % self.nx, cells // self.nx
        g = int(math.ceil((max(wc[0], via_d) / 2 + wc[1] + via_d) / self.s.step_mm))
        return int(i.min()) - g, int(j.min()) - g, int(i.max()) + g, int(j.max()) + g

    def conflicts_rust(self, others: dict[float, np.ndarray], ov: np.ndarray, w: float,
                       c: float) -> tuple[np.ndarray, np.ndarray]:
        """conflicts() in the pfcore extension: same thresholds, same cells."""
        return load_pfcore().conflicts(self.nx, self.ny, *self.conflict_job(others, ov, w, c), self.s.step_mm)

    def conflict_job(self, others: dict[float, np.ndarray], ov: np.ndarray, w: float,
                     c: float) -> tuple[list[tuple[np.ndarray, float, float]], np.ndarray, float, float]:
        """The arguments of pfcore.conflicts, with the thresholds of conflicts() computed the same way."""
        delta, via_d = self.s.delta_mm, self.s.via_diameter_mm
        occ = [(np.ascontiguousarray(oc, dtype=np.int16), w / 2 + wo / 2 + c + delta, via_d / 2 + wo / 2 + c + delta)
               for wo, oc in others.items()]
        return occ, np.ascontiguousarray(ov, dtype=np.int16), w / 2 + via_d / 2 + c + delta, via_d + c + delta

    def span(self, s: dict[int, np.ndarray], d: dict[int, np.ndarray]) -> float:
        a = next(iter(s.values()))[0] if s else 0
        z = next(iter(d.values()))[0] if d else 0
        return abs(a % self.nx - z % self.nx) + abs(a // self.nx - z // self.nx)

    def astar(self, src: dict[int, np.ndarray], dst: dict[int, np.ndarray] | None, conf_t: np.ndarray,
              conf_v: np.ndarray, hist: np.ndarray, pfac: float, passable0: np.ndarray, via_block: np.ndarray,
              box: int | None = None,
              plane: tuple[np.ndarray, np.ndarray, list[np.ndarray]] | None = None,
              split: np.ndarray | None = None) -> list[tuple[int, int]] | None:
        """A* over (cell, layer, direction) inside a window around the terminals (box cells of margin, None: the
        whole grid). dst None: the goal is a via into the plane or own copper already joined to it. split (2, N):
        extra cost of entering each cell, added to the congestion cost."""
        nx, ny = self.nx, self.ny
        bend, via_cost0 = self.s.bend, self.s.via_cost
        if dst is None and box is not None:
            box = 20 if box == 60 else 50
        allc = [int(c) for cells in list(src.values()) + list((dst or {}).values()) for c in cells]
        if box is None:
            bx0, by0, bx1, by1 = 0, 0, nx - 1, ny - 1
        else:
            cx = [c % nx for c in allc]
            cy = [c // nx for c in allc]
            bx0, by0 = max(0, min(cx) - box), max(0, min(cy) - box)
            bx1, by1 = min(nx - 1, max(cx) + box), min(ny - 1, max(cy) + box)
        lw, lh = bx1 - bx0 + 1, by1 - by0 + 1
        win = (slice(by0, by1 + 1), slice(bx0, bx1 + 1))

        def crop(a: np.ndarray) -> np.ndarray:
            return a.reshape(ny, nx)[win].ravel()

        def local(c: int) -> int:
            return (c // nx - by0) * lw + (c % nx - bx0)

        passable_np = [crop(passable0[L]).copy() for L in range(2)]
        h0, h1 = crop(hist[0]), crop(hist[1])
        cost = [((1.0 + (h0, h1)[L]) * (1.0 + pfac * crop(conf_t[L]))) for L in range(2)]
        if split is not None:
            cost = [cost[L] + crop(split[L]) for L in range(2)]
        cost = [cost[L].tolist() for L in range(2)]
        via_ok = (~crop(via_block)).tolist()
        via_cost = (via_cost0 * (1.0 + pfac * crop(conf_v)) * (1.0 + 0.5 * (h0 + h1))).tolist()
        goal_np = [np.zeros(lw * lh, dtype=bool), np.zeros(lw * lh, dtype=bool)]
        for L, cells in (dst or {}).items():
            lc = [local(int(c)) for c in cells]
            goal_np[L][lc] = True
            passable_np[L][lc] = True
        if dst is None:
            pg, hd_all, cu = plane
            for L in range(2):
                goal_np[L] |= crop(cu[L])
                passable_np[L] |= goal_np[L]
            pgoal = pg.reshape(ny, nx)[win].ravel().tolist()
            hd = crop(hd_all).tolist()

            def h(c: int) -> float:
                return hd[c]
        else:
            pgoal = None
            gx = np.array([c % nx - bx0 for cells in dst.values() for c in cells])
            gy = np.array([c // nx - by0 for cells in dst.values() for c in cells])
            tx, ty = float(gx.mean()), float(gy.mean())

            def h(c: int) -> float:
                return math.hypot(c % lw - tx, c // lw - ty)
        for L, cells in src.items():
            passable_np[L][[local(int(c)) for c in cells]] = True
        passable = [passable_np[0].tolist(), passable_np[1].tolist()]
        goal = [goal_np[0].tolist(), goal_np[1].tolist()]
        best: dict[tuple[int, int, int], float] = {}
        came: dict[tuple[int, int, int], tuple[int, int, int]] = {}
        heap: list[tuple[float, float, int, int, int]] = []
        for L, cells in src.items():
            for c in cells:
                c = local(int(c))
                best[(c, L, -1)] = 0.0
                heapq.heappush(heap, (h(c), 0.0, c, L, -1))
        end = None
        while heap:
            f, g, c, L, d = heapq.heappop(heap)
            if g > best.get((c, L, d), 1e18):
                continue
            if L == 2 or goal[L][c]:
                end = (c, L, d)
                break
            if pgoal is not None and pgoal[c] and via_ok[c]:
                ng = g + via_cost[c]
                key = (c, 2, -1)
                if ng < best.get(key, 1e18):
                    best[key] = ng
                    came[key] = (c, L, d)
                    heapq.heappush(heap, (ng, ng, c, 2, -1))
            i, j = c % lw, c // lw
            pl = passable[L]
            cl = cost[L]
            for nd, (di, dj) in enumerate(DIRS):
                ni, nj = i + di, j + dj
                if ni < 0 or nj < 0 or ni >= lw or nj >= lh:
                    continue
                n2 = nj * lw + ni
                if not pl[n2]:
                    continue
                if d >= 0 and nd != d:
                    t = min((nd - d) % 8, (d - nd) % 8)
                    if t > 2:
                        continue
                    turn = bend * t
                else:
                    turn = 0.0
                ng = g + (1.4142 if di and dj else 1.0) * cl[n2] + turn
                key = (n2, L, nd)
                if ng < best.get(key, 1e18):
                    best[key] = ng
                    came[key] = (c, L, d)
                    heapq.heappush(heap, (ng + h(n2), ng, n2, L, nd))
            if via_ok[c] and passable[1 - L][c]:
                ng = g + via_cost[c]
                key = (c, 1 - L, -1)
                if ng < best.get(key, 1e18):
                    best[key] = ng
                    came[key] = (c, L, d)
                    heapq.heappush(heap, (ng + h(c), ng, c, 1 - L, -1))
        if end is None:
            return None
        out = [end]
        while out[-1] in came:
            out.append(came[out[-1]])
        out.reverse()
        return [((c // lw + by0) * nx + c % lw + bx0, L) for (c, L, d) in out]

    def astar_rust(self, src: dict[int, np.ndarray], dst: dict[int, np.ndarray] | None, conf_t: np.ndarray,
                   conf_v: np.ndarray, hist: np.ndarray, pfac: float, passable0: np.ndarray, via_block: np.ndarray,
                   box: int | None = None,
                   plane: tuple[np.ndarray, np.ndarray, list[np.ndarray]] | None = None,
                   split: np.ndarray | None = None) -> list[tuple[int, int]] | None:
        """astar() in the pfcore extension: same arguments, same path."""
        sc, sl = _terminal_arrays(src)
        dc, dl = _terminal_arrays(dst) if dst is not None else (None, None)
        pg, hd, cu = _plane_arrays(plane) if dst is None else (None, None, None)
        return load_pfcore().astar(self.nx, self.ny, sc, sl, dc, dl, _c(conf_t), _c(conf_v), _c(hist), float(pfac),
                                   _c(passable0), _c(via_block), self.s.bend, self.s.via_cost, box, pg, hd, cu,
                                   None if split is None else _c(split))

    # ---------------------------------------------------------------- step 4: copper
    def add_via(self, net: object, x: float, y: float, placed: list[tuple[int, float, float]]) -> None:
        pcbnew, fm = self.pcbnew, self.pcbnew.FromMM
        nc = net.GetNetCode()
        if any(n == nc and math.hypot(px - x, py - y) <= 0.25 for n, px, py in placed):
            return
        v = pcbnew.PCB_VIA(self.b)
        v.SetPosition(pcbnew.VECTOR2I(fm(x), fm(y)))
        v.SetWidth(fm(self.s.via_diameter_mm))
        v.SetDrill(fm(self.s.via_drill_mm))
        v.SetNet(net)
        self.b.Add(v)
        placed.append((nc, x, y))

    def write(self, tasks: list[list[object]], paths: list[list[tuple[int, int]] | None],
              task_w: list[tuple[float, float]]) -> None:
        pcbnew, tm, fm = self.pcbnew, self.pcbnew.ToMM, self.pcbnew.FromMM
        nx, st = self.nx, self.s.step_mm
        done = 0
        placed = [(t.GetNetCode(), tm(t.GetPosition().x), tm(t.GetPosition().y)) for t in self.b.GetTracks()
                  if t.Type() == pcbnew.PCB_VIA_T]
        for k, p in enumerate(paths):
            if p is None:
                continue
            net = tasks[k][0].GetNet()
            w = task_w[k][0]
            runs: list[tuple[int, list[Point]]] = []
            drop = None
            for (c, L) in p:
                pt = (round(self.x0 + (c % nx) * st, 4), round(self.y0 + (c // nx) * st, 4))
                if L == 2:
                    drop = pt
                    continue
                if runs and runs[-1][0] == L:
                    if runs[-1][1][-1] != pt:
                        runs[-1][1].append(pt)
                else:
                    runs.append((L, [pt]))
            for ri, (L, pts) in enumerate(runs):
                simple = [pts[0]]
                for q in range(1, len(pts) - 1):
                    ax, ay = simple[-1]
                    bx, by = pts[q]
                    cx, cy = pts[q + 1]
                    if abs((bx - ax) * (cy - by) - (by - ay) * (cx - bx)) > 1e-9:
                        simple.append(pts[q])
                simple.append(pts[-1])
                for (ax, ay), (bx, by) in zip(simple, simple[1:]):
                    if math.hypot(bx - ax, by - ay) < 1e-4:
                        continue
                    t = pcbnew.PCB_TRACK(self.b)
                    t.SetStart(pcbnew.VECTOR2I(fm(ax), fm(ay)))
                    t.SetEnd(pcbnew.VECTOR2I(fm(bx), fm(by)))
                    t.SetWidth(fm(w))
                    t.SetLayer(self.layers[L])
                    t.SetNet(net)
                    self.b.Add(t)
                if ri < len(runs) - 1:
                    self.add_via(net, simple[-1][0], simple[-1][1], placed)
            if drop is not None:
                self.add_via(net, drop[0], drop[1], placed)
            done += 1
        pcbnew.SaveBoard(self.path, self.b)
        self.log.append(f"pathfinder: connections written {done} of {len(tasks)}")


def batches_of(order: list[int], net_of_task: list[int],
               boxes: list[tuple[int, int, int, int]]) -> list[list[int]]:
    """Cuts the connections of one pass, in their order, into batches that can be routed in parallel: a connection
    goes into the batch after the last one holding a connection of the same net or with an overlapping box, so that
    two dependent connections keep their order. Deterministic: depends only on the order and the boxes."""
    batches: list[list[int]] = []
    where: list[tuple[int, int]] = []
    for k in order:
        b0 = 0
        x0, y0, x1, y1 = boxes[k]
        for q, bq in where:
            u0, v0, u1, v1 = boxes[q]
            if net_of_task[q] == net_of_task[k] or (x0 <= u1 and u0 <= x1 and y0 <= v1 and v0 <= y1):
                b0 = max(b0, bq + 1)
        if b0 == len(batches):
            batches.append([])
        batches[b0].append(k)
        where.append((k, b0))
    return batches


def _conflicts(nx: int, ny: int, st: float, delta: float, via_d: float, others: Mapping[float, np.ndarray],
               ov: np.ndarray, w: float, c: float) -> tuple[np.ndarray, np.ndarray]:
    """Cells of an nx x ny grid where a track (per layer) or a via of width w and clearance c would be too close to
    the copper counted in others (per width) and ov (vias)."""
    sh = (ny, nx)
    N = nx * ny
    conf_t = np.zeros((2, N), dtype=bool)
    conf_v = np.zeros(N, dtype=bool)
    for wo, oc in others.items():
        for L in range(2):
            occ = (oc[L] > 0)
            if not occ.any():
                continue
            d = ndimage.distance_transform_edt(~occ.reshape(sh)).ravel() * st
            conf_t[L] |= d < w / 2 + wo / 2 + c + delta
            conf_v |= d < via_d / 2 + wo / 2 + c + delta
    if (ov > 0).any():
        d_v = ndimage.distance_transform_edt(~(ov > 0).reshape(sh)).ravel() * st
        conf_t |= (d_v < w / 2 + via_d / 2 + c + delta)[None, :]
        conf_v |= d_v < via_d + c + delta
    return conf_t, conf_v


def _job(src: dict[int, np.ndarray], dst: dict[int, np.ndarray] | None, conf_t: np.ndarray, conf_v: np.ndarray,
         passable: np.ndarray, via_block: np.ndarray,
         plane: tuple[np.ndarray, np.ndarray, list[np.ndarray]] | None) -> tuple[object, ...]:
    """One search of pfcore.astar_batch."""
    sc, sl = _terminal_arrays(src)
    dc, dl = _terminal_arrays(dst) if dst is not None else (None, None)
    pg, hd, cu = _plane_arrays(plane) if dst is None else (None, None, None)
    return (sc, sl, dc, dl, _c(conf_t), _c(conf_v), _c(passable), _c(via_block), pg, hd, cu)


def _c(a: np.ndarray) -> np.ndarray:
    return np.ascontiguousarray(a)


def _terminal_arrays(cells: dict[int, np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    """(cells, layers) of a terminal dict {layer: cells}, in the dict's order."""
    c = [np.asarray(v, dtype=np.int64) for v in cells.values()]
    l = [np.full(len(v), L, dtype=np.int64) for L, v in zip(cells, c)]
    if not c:
        return np.zeros(0, dtype=np.int64), np.zeros(0, dtype=np.int64)
    return np.concatenate(c), np.concatenate(l)


def _plane_arrays(plane: tuple[np.ndarray, np.ndarray, list[np.ndarray]] | None
                  ) -> tuple[np.ndarray | None, np.ndarray | None, np.ndarray | None]:
    if plane is None:
        return None, None, None
    pg, hd, cu = plane
    return _c(pg), np.ascontiguousarray(hd, dtype=np.float64), np.ascontiguousarray(np.stack(cu))


def _route_in_kicad(path: str, zone: tuple[float, float, float, float], settings: PathfinderSettings) -> list[str]:
    return _Router(path, zone, settings).run()


class PathfinderEngine:
    name: str = "pathfinder"

    def route(self, job: RouteJob) -> EngineResult:
        start = time.monotonic()
        if time.monotonic() >= job.deadline:
            return EngineResult(ChangeSet(), 0.0, (), ("pathfinder not run: no time left in the budget",))
        window = job.window or job.model.outline
        work = os.path.join(job.work_dir, "pathfinder")
        os.makedirs(work, exist_ok=True)
        n = len([f for f in os.listdir(work) if f.endswith(".kicad_pcb")])
        copy = os.path.join(work, f"window{n}.kicad_pcb")
        copy_board(job.board_path, copy)
        settings = settings_from(job.model, job.config, job.seed)
        if settings.backend == "rust":
            try:
                load_pfcore()
            except PfcoreMissing as e:
                return EngineResult(ChangeSet(), time.monotonic() - start, (), (f"pathfinder not run: {e}",))
        timeout = max(60.0, job.deadline - time.monotonic())
        # the passes stop early enough to leave the child time to write the paths found so far
        settings = replace(settings, deadline=job.deadline - min(300.0, 0.1 * timeout))
        log = run_in_kicad(_route_in_kicad, copy, (window.x0, window.y0, window.x1, window.y1), settings,
                           timeout_s=timeout)
        log_path = os.path.join(work, f"window{n}.log")
        with open(log_path, "w", encoding="utf-8") as fh:
            fh.write("\n".join(log) + "\n")
        refused = [line for line in log if line.startswith("pathfinder not run")]
        if refused:
            return EngineResult(ChangeSet(), time.monotonic() - start, (log_path,), tuple(refused))
        changes, missing = diff_models(job.model, read_board(copy))
        notes = tuple(line for line in log
                      if "still unrouted" in line or "connections written" in line or "not converged" in line)
        if missing:
            notes += (f"pathfinder: {missing} locked item(s) not found in the routed copy (kept from the input)",)
        return EngineResult(changes, time.monotonic() - start, (log_path,), notes)
