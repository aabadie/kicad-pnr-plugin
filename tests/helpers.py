"""Pure Python builders of board models and DRC reports for the unit tests."""
from types import MappingProxyType

from kicad_pnr.model import Box, BoardModel, FootprintInfo, NetClass, PadInfo, TrackInfo, ViaInfo, ZoneInfo


def track(uuid: str, x0: float, y0: float, x1: float, y1: float, locked: bool = False, net: str = "N",
          width: float = 0.2, layer: str = "F.Cu", arc: bool = False) -> TrackInfo:
    return TrackInfo(uuid, net, layer, x0, y0, x1, y1, width, locked, arc)


def make_model(tracks: list[TrackInfo] | tuple[TrackInfo, ...] = (), vias: tuple[ViaInfo, ...] = (),
               pads: tuple[PadInfo, ...] = (), zones: tuple[ZoneInfo, ...] = (),
               footprints: tuple[FootprintInfo, ...] = (),
               classes: dict[str, tuple[str, float]] | None = None) -> BoardModel:
    """A 100 x 100 mm two-layer board model. classes maps a net to (class name, class track width); every other net
    is in Default, 0.2 mm."""
    net_classes = {"Default": NetClass("Default", 0.2, 0.2, 0.6, 0.3)}
    net_class_of: dict[str, str] = {}
    for net, (name, width) in (classes or {}).items():
        net_classes[name] = NetClass(name, width, 0.2, 0.6, 0.3)
        net_class_of[net] = name
    nets = {t.net for t in tracks} | {v.net for v in vias} | {p.net for p in pads}
    for net in nets:
        net_class_of.setdefault(net, "Default")
    return BoardModel("model", Box(0.0, 0.0, 100.0, 100.0), ("F.Cu", "B.Cu"), 0.1, tuple(footprints), tuple(pads),
                      tuple(tracks), tuple(vias), tuple(zones), MappingProxyType(net_classes),
                      MappingProxyType(net_class_of), True)


def check_board(board: str, tmp_path: object) -> "CheckReport":
    """Fills the board, runs the DRC, reads model and configuration, then runs the check stage."""
    import os

    from kicad_pnr.config import load_config
    from kicad_pnr.kicad.drc import run_drc
    from kicad_pnr.kicad.fill import fill_zones
    from kicad_pnr.kicad.read import read_board
    from kicad_pnr.stages.check import check

    fill_zones(board)
    drc = run_drc(board, os.path.join(str(tmp_path), "check-drc.json"))
    return check(read_board(board), load_config(board), drc)


def _unlock_in_kicad(path: str, net: str) -> int:
    import pcbnew

    b = pcbnew.LoadBoard(path)
    n = 0
    for t in b.GetTracks():
        if t.GetNetname() == net:
            t.SetLocked(False)
            n += 1
    pcbnew.SaveBoard(path, b)
    return n


def unlock_net(path: str, net: str) -> int:
    """Unlocks the tracks and vias of one net, in place. Returns how many items were unlocked."""
    from kicad_pnr.kicad.worker import run_in_kicad

    return run_in_kicad(_unlock_in_kicad, path, net)


def drc_with_pairs(pairs: list[tuple[tuple[float, float], tuple[float, float]]]) -> "DrcReport":
    """A DRC report with one unconnected item pair per entry and no error."""
    from kicad_pnr.kicad.drc import DrcItem, DrcReport, DrcViolation

    unconnected = tuple(DrcViolation("unconnected_items", "error", "Missing connection",
                                     (DrcItem(f"a{i}", "a", a[0], a[1]), DrcItem(f"b{i}", "b", b[0], b[1])))
                        for i, (a, b) in enumerate(pairs))
    return DrcReport((), (), unconnected, 0, "")


def empty_drc() -> "DrcReport":
    from kicad_pnr.kicad.drc import DrcReport

    return DrcReport((), (), (), 0, "")


def half_routed(job: object, tmp_path: object) -> str:
    """The tiny board with PathFinder run on its left half only, written to tmp_path/half.kicad_pcb."""
    import os
    from dataclasses import replace

    from kicad_pnr.engines.pathfinder import PathfinderEngine
    from kicad_pnr.kicad.apply import apply_changes
    from kicad_pnr.model import Box

    o = job.model.outline
    res = PathfinderEngine().route(replace(job, window=Box(o.x0, o.y0, (o.x0 + o.x1) / 2, o.y1)))
    out = os.path.join(str(tmp_path), "half.kicad_pcb")
    apply_changes(job.board_path, out, res.changes)
    return out


def with_changes(board: str, tmp_path: object, tracks: list | tuple = (), vias: list | tuple = (),
                 name: str = "changed") -> str:
    """A copy of board in tmp_path with the given NewTrack and NewVia items added."""
    import os

    from kicad_pnr.kicad.apply import apply_changes
    from kicad_pnr.model import ChangeSet

    out = os.path.join(str(tmp_path), name + ".kicad_pcb")
    apply_changes(board, out, ChangeSet(tracks=frozenset(tracks), vias=frozenset(vias)))
    return out


def _pad(board: str, ref: str, number: str) -> tuple[float, float]:
    from kicad_pnr.kicad.read import read_board

    p = next(p for p in read_board(board).pads if p.ref == ref and p.number == number)
    return p.x, p.y


def stub_and_tee(board: str, tmp_path: object) -> str:
    """SIG2 routed from J1.3 to U1.2 on F.Cu, plus a dead-end stub that leaves the middle of its first segment (a T)."""
    from kicad_pnr.model import NewTrack

    jx, jy = _pad(board, "J1", "3")
    ux, uy = _pad(board, "U1", "2")
    corner = 120.0
    pts = [(jx, jy), (corner, jy), (corner + (uy - jy), uy), (ux, uy)]
    tracks = [NewTrack("SIG2", "F.Cu", a[0], a[1], b[0], b[1], 0.2) for a, b in zip(pts, pts[1:])]
    tracks.append(NewTrack("SIG2", "F.Cu", 110.0, jy, 110.0, jy + 2.9, 0.2))
    return with_changes(board, tmp_path, tracks=tracks, name="stub")


def sig2_still_connected(board: str, tmp_path: object) -> bool:
    import os

    from kicad_pnr.kicad.drc import nets_of_unconnected, run_drc
    from kicad_pnr.kicad.fill import fill_zones
    from kicad_pnr.kicad.read import read_board

    fill_zones(board)
    drc = run_drc(board, os.path.join(str(tmp_path), "sig2-drc.json"))
    return "SIG2" not in nets_of_unconnected(drc, read_board(board))


def vcc_tap_at(board: str, tmp_path: object, width: float) -> str:
    """An unlocked VCC track of the given width from U1 pin 8 up to C1 pin 1 (vertical, then diagonal)."""
    from kicad_pnr.model import NewTrack

    ux, uy = _pad(board, "U1", "8")
    cx, cy = _pad(board, "C1", "1")
    mid = (ux, cy + (cx - ux))
    tracks = [NewTrack("VCC", "F.Cu", ux, uy, mid[0], mid[1], width),
              NewTrack("VCC", "F.Cu", mid[0], mid[1], cx, cy, width)]
    return with_changes(board, tmp_path, tracks=tracks, name="tap")


def sha256_of(path: str) -> str:
    import hashlib

    with open(path, "rb") as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def latest_report(board: str) -> str:
    """report.json of the newest run folder of a board."""
    import os

    runs = board[:-len(".kicad_pcb")] + ".pnr-runs"
    newest = sorted(os.listdir(runs))[-1]
    return os.path.join(runs, newest, "report.json")


def _add_zones_in_kicad(path: str) -> None:
    import pcbnew

    b = pcbnew.LoadBoard(path)
    gnd = b.FindNet("GND")
    for i, (layer, rule) in enumerate(((pcbnew.F_Cu, False), (pcbnew.F_Cu, True), (pcbnew.B_Cu, True))):
        z = pcbnew.ZONE(b)
        z.SetLayer(layer)
        if rule:
            z.SetIsRuleArea(True)
            z.SetDoNotAllowCopperPour(True)
            z.SetDoNotAllowTracks(False)
            z.SetDoNotAllowVias(False)
        else:
            z.SetNet(gnd)
        o = z.Outline()
        o.NewOutline()
        x0 = 112.0 + 4.0 * i
        for x, y in ((x0, 126.0), (x0 + 3.0, 126.0), (x0 + 3.0, 129.0), (x0, 129.0)):
            o.Append(pcbnew.FromMM(x), pcbnew.FromMM(y))
        b.Add(z)
    pcbnew.SaveBoard(path, b)


def add_extra_zones(path: str) -> None:
    """Adds a GND pour on F.Cu and two pour-only rule areas to a board, in place."""
    from kicad_pnr.kicad.worker import run_in_kicad

    run_in_kicad(_add_zones_in_kicad, path)


def add_locked_wall(board: str, x: float = 115.0, y0: float = 103.0, y1: float = 130.0) -> None:
    """A locked 0.5 mm GND track on F.Cu from (x, y0) to (x, y1): the signals of the left half of the tiny board can
    only cross it through the 3 mm gap at the top, or on B.Cu."""
    from kicad_pnr.kicad.worker import run_in_kicad

    run_in_kicad(_add_wall_in_kicad, board, x, y0, y1)


def _add_wall_in_kicad(board: str, x: float, y0: float, y1: float) -> None:
    import pcbnew

    b = pcbnew.LoadBoard(board)
    t = pcbnew.PCB_TRACK(b)
    t.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y0)))
    t.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y1)))
    t.SetWidth(pcbnew.FromMM(0.5))
    t.SetLayer(pcbnew.F_Cu)
    t.SetNet(b.FindNet("GND"))
    t.SetLocked(True)
    b.Add(t)
    pcbnew.SaveBoard(board, b)
