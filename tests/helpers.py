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
