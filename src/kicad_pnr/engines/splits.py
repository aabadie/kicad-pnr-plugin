"""Split reference planes on a routing grid (routing.split_aware_nets), with no KiCad type.

The reference plane of a signal layer is the plane layer next to it (F.Cu: In1.Cu, B.Cu: the last inner layer on a
4-layer board, or routing.reference_layer). Its filled copper, rasterised per net and closed to fill the antipads of
vias and pads, gives the reference net of every cell (0: no copper, a void). A cell is a split cell when its reference
net is a void or differs from a 4-neighbour's (both on copper), and so is every cell within the band (half the track
width) of one: a track of a split-aware net there loses its return path. Cells within routing.split_allow_mm of an allowed crossing
(a stitching capacitor or a point of routing.split_crossings) are not.
"""
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from scipy import ndimage


@dataclass(frozen=True)
class SplitMap:
    """Per routed layer (0 F.Cu, 1 B.Cu), flat over the grid: the reference net of each cell (0: void, -1: no
    reference layer), the cells where a crossing is allowed and the split cells."""
    ref: np.ndarray
    allowed: np.ndarray
    mask: np.ndarray


def disk_at(nx: int, ny: int, i: float, j: float, r_cells: float) -> np.ndarray:
    """(ny, nx) cells within r_cells of cell (i, j)."""
    yy, xx = np.mgrid[0:ny, 0:nx]
    return (xx - i) ** 2 + (yy - j) ** 2 <= r_cells * r_cells + 1e-9


def _disk(r_cells: float) -> np.ndarray:
    n = int(np.ceil(r_cells))
    yy, xx = np.mgrid[-n:n + 1, -n:n + 1]
    return (xx * xx + yy * yy) <= r_cells * r_cells + 1e-9


def split_mask(ref: np.ndarray, band_cells: float, allowed: np.ndarray) -> np.ndarray:
    """(ny, nx) split cells of one reference layer: void cells and cells whose 4-neighbour has another net, grown by
    band_cells, without the allowed cells. A layer without a reference (every cell -1) has none."""
    if (ref < 0).all():
        return np.zeros(ref.shape, dtype=bool)
    edge = ref == 0
    h = (ref[:, 1:] != ref[:, :-1]) & (ref[:, 1:] > 0) & (ref[:, :-1] > 0)
    v = (ref[1:, :] != ref[:-1, :]) & (ref[1:, :] > 0) & (ref[:-1, :] > 0)
    edge[:, 1:] |= h
    edge[:, :-1] |= h
    edge[1:, :] |= v
    edge[:-1, :] |= v
    if band_cells >= 1.0:
        edge = ndimage.binary_dilation(edge, structure=_disk(band_cells))
    return edge & ~allowed


def split_map(ref: np.ndarray, band_cells: float, allowed: np.ndarray) -> SplitMap:
    """SplitMap of the reference nets ref (2, ny, nx) and the allowed cells (2, ny, nx)."""
    mask = np.stack([split_mask(ref[L], band_cells, allowed[L]) for L in range(2)])
    return SplitMap(ref.reshape(2, -1).copy(), allowed.reshape(2, -1).copy(), mask.reshape(2, -1))


def close_antipads(m: np.ndarray, r_cells: float) -> np.ndarray:
    """Copper of one net (ny, nx) with its holes up to 2 x r_cells wide closed (via and pad antipads)."""
    if r_cells < 1.0 or not m.any():
        return m
    st = _disk(r_cells)
    n = st.shape[0]
    padded = np.pad(m, n, mode="edge")
    return ndimage.binary_closing(padded, structure=st)[n:-n, n:-n]


Pad = tuple[int, int, int]


def stitching_points(ref: np.ndarray, caps: Sequence[tuple[str, Sequence[Pad]]]) -> list[str]:
    """The capacitors (reference, [(net code, i, j) of its two pads]) that stitch two islands of a reference layer
    ref (ny, nx): each pad lies on copper of its own net there, and the two nets differ."""
    ny, nx = ref.shape
    out = []
    for name, pads in caps:
        if len(pads) != 2 or pads[0][0] == pads[1][0]:
            continue
        if all(0 <= i < nx and 0 <= j < ny and nc > 0 and ref[j, i] == nc for nc, i, j in pads):
            out.append(name)
    return out
