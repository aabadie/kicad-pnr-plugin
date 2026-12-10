"""Placement geometry: quarter-turn rotations of footprints, rectangles, segments, and rigid block moves.

Board mm, y down. Rotations are counter-clockwise on screen, as KiCad footprint orientations, multiples of 90 degrees
(taken from a board generator's placement scripts).
"""
import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from kicad_pnr.placement.model import Shape

Rect = tuple[float, float, float, float]
Point = tuple[float, float]

# (cos, sin) of each quarter turn
_QUARTER: dict[int, tuple[int, int]] = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}


def quarter(rot: float) -> int:
    """rot rounded to a multiple of 90, in 0..270. Raises ValueError for another angle."""
    r = int(round(rot)) % 360
    if r not in _QUARTER or abs(rot - round(rot)) > 1e-6:
        raise ValueError(f"rotation {rot} is not a multiple of 90 degrees")
    return r


def rotate(x: float, y: float, rot: float) -> Point:
    """(x, y) of a footprint at rotation 0 turned by rot (KiCad: counter-clockwise on screen, y down)."""
    r = quarter(rot)
    if r == 0:
        return x, y
    if r == 90:
        return y, -x
    if r == 180:
        return -x, -y
    return -y, x


def unrotate(x: float, y: float, rot: float) -> Point:
    """The inverse of rotate."""
    return rotate(x, y, (360 - quarter(rot)) % 360)


def turn_rect(box: Rect, rot: float) -> Rect:
    """A rectangle relative to the anchor turned by rot."""
    xs, ys = [], []
    for cx, cy in ((box[0], box[1]), (box[2], box[1]), (box[0], box[3]), (box[2], box[3])):
        rx, ry = rotate(cx, cy, rot)
        xs.append(rx)
        ys.append(ry)
    return min(xs), min(ys), max(xs), max(ys)


def box_at(s: "Shape", x: float, y: float, rot: float) -> Rect:
    b = turn_rect(s.box, rot)
    return x + b[0], y + b[1], x + b[2], y + b[3]


def pads_at(s: "Shape", x: float, y: float, rot: float) -> list[tuple[str, float, float]]:
    out = []
    for p in s.pads:
        rx, ry = rotate(p.x, p.y, rot)
        out.append((p.number, x + rx, y + ry))
    return out


def overlaps(a: Rect, b: Rect, gap: float = 0.0) -> bool:
    """Open overlap of two rectangles, the first grown by gap."""
    return a[0] < b[2] + gap and b[0] < a[2] + gap and a[1] < b[3] + gap and b[1] < a[3] + gap


def inside(a: Rect, b: Rect, tol: float = 1e-6) -> bool:
    """a within b."""
    return a[0] >= b[0] - tol and a[1] >= b[1] - tol and a[2] <= b[2] + tol and a[3] <= b[3] + tol


def grow(a: Rect, m: float) -> Rect:
    return a[0] - m, a[1] - m, a[2] + m, a[3] + m


def point_rect_distance(x: float, y: float, r: Rect) -> float:
    dx = max(r[0] - x, 0.0, x - r[2])
    dy = max(r[1] - y, 0.0, y - r[3])
    return math.hypot(dx, dy)


def point_segment_distance(px: float, py: float, x0: float, y0: float, x1: float, y1: float) -> float:
    dx, dy = x1 - x0, y1 - y0
    n = dx * dx + dy * dy
    t = 0.0 if n == 0 else max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / n))
    return math.hypot(px - x0 - t * dx, py - y0 - t * dy)


def _segments_cross(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> bool:
    def side(px: float, py: float, qx: float, qy: float, rx: float, ry: float) -> float:
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)

    d1 = side(b[0], b[1], b[2], b[3], a[0], a[1])
    d2 = side(b[0], b[1], b[2], b[3], a[2], a[3])
    d3 = side(a[0], a[1], a[2], a[3], b[0], b[1])
    d4 = side(a[0], a[1], a[2], a[3], b[2], b[3])
    return d1 * d2 < 0 and d3 * d4 < 0


def segment_rect_distance(x0: float, y0: float, x1: float, y1: float, r: Rect) -> float:
    """Distance between a segment and a rectangle, 0 when they touch."""
    if point_rect_distance(x0, y0, r) == 0 or point_rect_distance(x1, y1, r) == 0:
        return 0.0
    edges = ((r[0], r[1], r[2], r[1]), (r[2], r[1], r[2], r[3]), (r[2], r[3], r[0], r[3]), (r[0], r[3], r[0], r[1]))
    if any(_segments_cross((x0, y0, x1, y1), e) for e in edges):
        return 0.0
    d = min(point_rect_distance(x0, y0, r), point_rect_distance(x1, y1, r))
    for ex, ey, _, _ in edges:
        d = min(d, point_segment_distance(ex, ey, x0, y0, x1, y1))
    return d


@dataclass(frozen=True)
class Move:
    """A rigid block move: a quarter-turn rotation about pivot, then a translation."""
    dx: float
    dy: float
    rot: int
    pivot: Point

    def __post_init__(self) -> None:
        if self.rot % 90 != 0:
            raise ValueError(f"block rotation {self.rot} is not a multiple of 90 degrees")


def move_point(p: Point, m: Move) -> Point:
    c, s = _QUARTER[m.rot % 360]
    x, y = p[0] - m.pivot[0], p[1] - m.pivot[1]
    return m.pivot[0] + x * c + y * s + m.dx, m.pivot[1] - x * s + y * c + m.dy


def move_fixed(entry: tuple[float, float, float], m: Move) -> tuple[float, float, float]:
    """A placement (x, y, rotation) moved: position moved, rotation plus m.rot, modulo 360."""
    x, y = move_point((entry[0], entry[1]), m)
    return x, y, float((entry[2] + m.rot) % 360)


def move_rect(r: Rect, m: Move) -> Rect:
    ax, ay = move_point((r[0], r[1]), m)
    bx, by = move_point((r[2], r[3]), m)
    return min(ax, bx), min(ay, by), max(ax, bx), max(ay, by)
