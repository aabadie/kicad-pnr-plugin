"""Reference planes of a routed board and the split crossings of its split-aware nets (pcbnew, in a KiCad child).

The reference plane of F.Cu and of B.Cu is routing.reference_layer, else the nearest inner layer with a copper zone.
Every track segment of a split-aware net is sampled every SAMPLE_MM; the reference net under each sample is the
filled zone of the reference layer that contains it. A change of net between two samples on copper is a split
crossing, at the first sample on the new net; a run of samples on no copper of at least VOID_MIN_MM is a void (a
shorter one is a via or pad antipad). A crossing is covered when an allowed crossing point lies within
routing.split_allow_mm: a point of routing.split_crossings, or else a stitching capacitor (two pads on two
different reference nets, each pad over copper of its own net) joining the same two nets.
"""
import fnmatch
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

from kicad_pnr.kicad.worker import run_in_kicad

SAMPLE_MM: float = 0.25
VOID_MIN_MM: float = 0.75


@dataclass(frozen=True)
class Crossing:
    net: str
    layer: str
    x: float
    y: float
    nets: tuple[str, str]
    covered: bool


@dataclass(frozen=True)
class Void:
    net: str
    layer: str
    x: float
    y: float
    length_mm: float


@dataclass(frozen=True)
class SplitReview:
    reference: Mapping[str, str]
    stitches: tuple[tuple[str, float, float], ...]
    lengths: Mapping[str, float]
    crossings: tuple[Crossing, ...]
    voids: tuple[Void, ...]

    @property
    def uncovered(self) -> tuple[Crossing, ...]:
        return tuple(c for c in self.crossings if not c.covered)


def reference_layers(board: object, overrides: Mapping[str, str]) -> dict[int, int | None]:
    """pcbnew F_Cu and B_Cu -> the pcbnew layer of their reference plane (None: no reference)."""
    import pcbnew

    stack = [int(layer) for layer in board.GetEnabledLayers().CuStack()]
    inner = [layer for layer in stack if layer not in (pcbnew.F_Cu, pcbnew.B_Cu)]
    zoned = {layer for layer in inner for z in board.Zones()
             if not z.GetIsRuleArea() and z.GetNetCode() > 0 and z.IsOnLayer(layer)}
    out: dict[int, int | None] = {}
    for name, cu, order in (("F.Cu", pcbnew.F_Cu, inner), ("B.Cu", pcbnew.B_Cu, inner[::-1])):
        if name in overrides:
            out[int(cu)] = int(board.GetLayerID(overrides[name]))
        else:
            out[int(cu)] = next((layer for layer in order if layer in zoned), None)
    return out


def _fills(board: object, layer: int) -> list[tuple[str, object]]:
    return [(z.GetNetname(), z.GetFilledPolysList(layer)) for z in board.Zones()
            if not z.GetIsRuleArea() and z.GetNetCode() > 0 and z.IsOnLayer(layer)]


def _plane_at(fills: list[tuple[str, object]], x: float, y: float) -> str:
    import pcbnew

    p = pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))
    for net, poly in fills:
        if poly.Contains(p):
            return net
    return ""


def review_board(board: object, patterns: Sequence[str], overrides: Mapping[str, str],
                 points: Sequence[tuple[float, float]] | None, allow_mm: float) -> SplitReview:
    """The split review of a loaded, filled pcbnew board (see the module docstring)."""
    import pcbnew

    tm = pcbnew.ToMM
    refs = reference_layers(board, overrides)
    fills = {cu: _fills(board, layer) if layer is not None else [] for cu, layer in refs.items()}
    stitches: list[tuple[str, frozenset[str], float, float]] = []
    plane_nets = {net for f in fills.values() for net, _ in f}
    for fp in board.GetFootprints():
        pads = list(fp.Pads())
        if not fp.GetReference().startswith("C") or len(pads) != 2:
            continue
        nets = [p.GetNetname() for p in pads]
        if nets[0] == nets[1] or not all(n in plane_nets for n in nets):
            continue
        if any(all(_plane_at(f, tm(p.GetPosition().x), tm(p.GetPosition().y)) == p.GetNetname() for p in pads)
               for f in fills.values() if f):
            stitches.append((fp.GetReference(), frozenset(nets), tm(fp.GetPosition().x), tm(fp.GetPosition().y)))
    crossings: list[Crossing] = []
    voids: list[Void] = []
    lengths: dict[str, float] = {}
    for t in board.GetTracks():
        net = t.GetNetname()
        if t.Type() != pcbnew.PCB_TRACE_T or not any(fnmatch.fnmatchcase(net, p) for p in patterns):
            continue
        ax, ay, bx, by = tm(t.GetStart().x), tm(t.GetStart().y), tm(t.GetEnd().x), tm(t.GetEnd().y)
        seg = ((bx - ax) ** 2 + (by - ay) ** 2) ** 0.5
        lengths[net] = lengths.get(net, 0.0) + seg
        f = fills.get(int(t.GetLayer()))
        if not f:
            continue
        layer = board.GetLayerName(t.GetLayer())
        n = max(2, int(seg / SAMPLE_MM) + 1)
        samples = [(ax + (bx - ax) * k / (n - 1), ay + (by - ay) * k / (n - 1)) for k in range(n)]
        under = [_plane_at(f, x, y) for x, y in samples]
        run = 0
        for k, (x, y) in enumerate(samples):
            run = run + 1 if under[k] == "" else 0
            if run * SAMPLE_MM >= VOID_MIN_MM and (k + 1 == n or under[k + 1] != ""):
                voids.append(Void(net, layer, round(x, 2), round(y, 2), run * SAMPLE_MM))
        last = ""
        for k, (x, y) in enumerate(samples):
            if not under[k]:
                continue
            if last and under[k] != last:
                pair = frozenset((last, under[k]))
                if points is not None:
                    near = any(((x - px) ** 2 + (y - py) ** 2) ** 0.5 <= allow_mm for px, py in points)
                else:
                    near = any(nets == pair and ((x - cx) ** 2 + (y - cy) ** 2) ** 0.5 <= allow_mm
                               for _, nets, cx, cy in stitches)
                crossings.append(Crossing(net, layer, round(x, 2), round(y, 2), (last, under[k]), near))
            last = under[k]
    names = {board.GetLayerName(cu): (board.GetLayerName(layer) if layer is not None else "")
             for cu, layer in refs.items()}
    return SplitReview(names, tuple((r, x, y) for r, _, x, y in stitches), lengths, tuple(crossings), tuple(voids))


def _review_in_kicad(path: str, patterns: tuple[str, ...], overrides: dict[str, str],
                     points: tuple[tuple[float, float], ...] | None, allow_mm: float, fill: bool) -> SplitReview:
    import pcbnew

    from kicad_pnr.kicad.fill import fill_board

    board = pcbnew.LoadBoard(path)
    if fill or not all(z.IsFilled() for z in board.Zones() if not z.GetIsRuleArea()):
        fill_board(board)
    return review_board(board, patterns, overrides, points, allow_mm)


def review_splits(path: str, patterns: Sequence[str], overrides: Mapping[str, str],
                  points: Sequence[tuple[float, float]] | None, allow_mm: float, fill: bool = False) -> SplitReview:
    """The split review of a board file (filled first when fill is set or a zone is not filled)."""
    return run_in_kicad(_review_in_kicad, path, tuple(patterns), dict(overrides),
                        None if points is None else tuple(points), allow_mm, fill)


@dataclass(frozen=True)
class Isolated:
    """What isolate_net did: unlocked items of the net removed, uuids of the other items it locked, and uuids of the
    items left on the net (pads, locked tracks and vias, zones), by which the DRC's unconnected items are matched."""
    removed: int
    locked: tuple[str, ...]
    net_items: frozenset[str]


def _isolate_in_kicad(path: str, net: str) -> Isolated:
    import pcbnew

    board = pcbnew.LoadBoard(path)
    gone = [t for t in board.GetTracks() if not t.IsLocked() and t.GetNetname() == net]
    for t in gone:
        board.Delete(t)
    locked: list[str] = []
    for t in board.GetTracks():
        if not t.IsLocked():
            t.SetLocked(True)
            locked.append(t.m_Uuid.AsString())
    items = {t.m_Uuid.AsString() for t in board.GetTracks() if t.GetNetname() == net}
    items |= {p.m_Uuid.AsString() for fp in board.GetFootprints() for p in fp.Pads() if p.GetNetname() == net}
    items |= {z.m_Uuid.AsString() for z in board.Zones() if z.GetNetname() == net}
    pcbnew.SaveBoard(path, board)
    return Isolated(len(gone), tuple(locked), frozenset(items))


def isolate_net(path: str, net: str) -> Isolated:
    """In place: removes the unlocked tracks and vias of one net and locks every other unlocked track and via, so that
    a router run on the board moves that net only (undo the locks with unlock_items)."""
    return run_in_kicad(_isolate_in_kicad, path, net)


def _unlock_in_kicad(path: str, uuids: frozenset[str]) -> int:
    import pcbnew

    board = pcbnew.LoadBoard(path)
    n = 0
    for t in board.GetTracks():
        if t.m_Uuid.AsString() in uuids:
            t.SetLocked(False)
            n += 1
    pcbnew.SaveBoard(path, board)
    return n


def unlock_items(path: str, uuids: Sequence[str]) -> int:
    """In place: unlocks the tracks and vias with these uuids; returns how many were found."""
    return run_in_kicad(_unlock_in_kicad, path, frozenset(uuids))
