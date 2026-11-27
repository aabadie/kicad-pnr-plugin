"""Plain-data board model: what the stages need from a KiCad board, with no KiCad type (design 6.5).

Lengths are in millimetres, rounded to 1e-6 mm (the KiCad internal unit is 1 nm). Every item that KiCad identifies
keeps its uuid, so DRC items and change sets can point back to it.
"""
from collections.abc import Mapping
from dataclasses import dataclass


@dataclass(frozen=True)
class Box:
    x0: float
    y0: float
    x1: float
    y1: float

    @property
    def width(self) -> float:
        return self.x1 - self.x0

    @property
    def height(self) -> float:
        return self.y1 - self.y0

    def grow(self, m: float) -> "Box":
        return Box(self.x0 - m, self.y0 - m, self.x1 + m, self.y1 + m)

    def union(self, o: "Box") -> "Box":
        return Box(min(self.x0, o.x0), min(self.y0, o.y0), max(self.x1, o.x1), max(self.y1, o.y1))

    def intersects(self, o: "Box") -> bool:
        return self.x0 <= o.x1 and o.x0 <= self.x1 and self.y0 <= o.y1 and o.y0 <= self.y1


@dataclass(frozen=True)
class NetClass:
    name: str
    track_width: float
    clearance: float
    via_diameter: float
    via_drill: float


@dataclass(frozen=True)
class FootprintInfo:
    uuid: str
    ref: str
    value: str
    x: float
    y: float
    rot: float
    side: str
    locked: bool
    courtyard: Box | None


@dataclass(frozen=True)
class PadInfo:
    uuid: str
    ref: str
    number: str
    net: str
    x: float
    y: float
    box: Box
    smd: bool
    layers: tuple[str, ...]


@dataclass(frozen=True)
class TrackInfo:
    uuid: str
    net: str
    layer: str
    x0: float
    y0: float
    x1: float
    y1: float
    width: float
    locked: bool
    arc: bool


@dataclass(frozen=True)
class ViaInfo:
    uuid: str
    net: str
    x: float
    y: float
    diameter: float
    drill: float
    locked: bool


@dataclass(frozen=True)
class ZoneInfo:
    uuid: str
    name: str
    net: str
    layers: tuple[str, ...]
    priority: int
    rule_area: bool
    no_tracks: bool
    no_vias: bool
    no_footprints: bool
    outline: tuple[tuple[float, float], ...]
    locked: bool


@dataclass(frozen=True)
class BoardModel:
    path: str
    outline: Box
    copper_layers: tuple[str, ...]
    min_annular_mm: float
    footprints: tuple[FootprintInfo, ...]
    pads: tuple[PadInfo, ...]
    tracks: tuple[TrackInfo, ...]
    vias: tuple[ViaInfo, ...]
    zones: tuple[ZoneInfo, ...]
    net_classes: Mapping[str, NetClass]
    net_class_of: Mapping[str, str]
    has_dru: bool


@dataclass(frozen=True)
class NewTrack:
    net: str
    layer: str
    x0: float
    y0: float
    x1: float
    y1: float
    width: float


@dataclass(frozen=True)
class NewVia:
    net: str
    x: float
    y: float
    diameter: float
    drill: float


@dataclass(frozen=True)
class ChangeSet:
    """What an engine or a stage changes on a board: unlocked items removed (by uuid), tracks and vias added."""
    removed: frozenset[str] = frozenset()
    tracks: frozenset[NewTrack] = frozenset()
    vias: frozenset[NewVia] = frozenset()

    def merged(self, o: "ChangeSet") -> "ChangeSet":
        return ChangeSet(self.removed | o.removed, self.tracks | o.tracks, self.vias | o.vias)

    def is_empty(self) -> bool:
        return not (self.removed or self.tracks or self.vias)
