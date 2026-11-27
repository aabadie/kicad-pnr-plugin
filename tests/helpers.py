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
