"""Plain-data board for placement: parts with their shape at rotation 0, outline, locked copper obstacles."""
from collections.abc import Mapping
from dataclasses import dataclass

from kicad_pnr.placement.geometry import Rect

Pos = tuple[float, float, float]  # x, y, rotation (degrees)


@dataclass(frozen=True)
class Pad:
    number: str
    x: float  # relative to the anchor, rotation 0
    y: float
    net: str


@dataclass(frozen=True)
class Shape:
    """Courtyard box and pads of a footprint at rotation 0, relative to its anchor (mm)."""
    box: Rect
    pads: tuple[Pad, ...]
    tht: bool = False


@dataclass(frozen=True)
class Part:
    ref: str
    shape: Shape
    x: float
    y: float
    rot: float
    locked: bool
    block: str  # schematic sheet (default block)
    side: str = "top"

    @property
    def nets(self) -> frozenset[str]:
        return frozenset(p.net for p in self.shape.pads if p.net)


@dataclass(frozen=True)
class Obstacle:
    """Locked copper: a track or a via (segment x0,y0 - x1,y1 of half-width r) or a rule area (rectangle)."""
    kind: str  # "track", "via", "area"
    layers: tuple[str, ...]
    x0: float
    y0: float
    x1: float
    y1: float
    r: float = 0.0


@dataclass(frozen=True)
class PlaceBoard:
    path: str
    outline: Rect
    parts: Mapping[str, Part]
    obstacles: tuple[Obstacle, ...]
    zone_nets: tuple[str, ...]
    # parts with locked copper ending on one of their pads: moving them would break pre-routed tracks
    copper_refs: frozenset[str]


def rect_part(ref: str, w: float, h: float, pads: list[tuple[str, float, float, str]], x: float = 0.0,
              y: float = 0.0, rot: float = 0.0, locked: bool = False, tht: bool = False, block: str = "") -> Part:
    """A part with a w x h courtyard centred on its anchor (tests and synthetic boards)."""
    shape = Shape((-w / 2, -h / 2, w / 2, h / 2), tuple(Pad(n, px, py, net) for n, px, py, net in pads), tht)
    return Part(ref, shape, x, y, rot, locked, block)
