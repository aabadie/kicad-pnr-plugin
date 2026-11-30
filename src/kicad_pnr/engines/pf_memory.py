"""Memory model of one PathFinder window, and the compact per-net masks that keep it independent of the nets.

The peak of a window is dominated by its full-grid arrays (N = nx * ny cells, both layers): what grows with the nets
or the connections is kept sparse (cell indices) or small (tiles). estimate() adds up, in bytes per cell, what the
engine holds at its peak; the PathFinder engine refuses a window whose estimate is above
routing.pathfinder_memory_mb instead of letting the kernel stop it.

Bytes per cell (N cells):
- grid: the history (float64, 2 layers) 16, the present use per routed width (int16, 2 layers) 4 each, the via use
  (int16) 2, the SMD no-via mask and its two layers 3, the hot cells and their dilation 2; with split-aware nets the
  reference nets (int32, 2 layers) 8, the allowed crossings and the split mask 4 and the split cost (float64) 16.
- classes: per (width, clearance) class the passable cells (2 layers) and the via block, 3 each, shared by its nets;
  while they are built, the base and count masks of one class and the drawing scratch, 22 once.
- planes: per net with plane drops the via goal 1, the heuristic (float64) 8 and the joined copper 2.
- search: per concurrent search (1, or 2 x threads jobs for a parallel batch) the other nets' copper of the own
  width and vias (int16) 6, the conflict cells 3, the passable / via-block copies 3 and the corridor 1; per worker
  the distance transform (scipy: float64 output and int32 indices, rust: two int64 buffers) 16 to 17, and the search
  states (rust: 19 states of 16 bytes per cell, dense up to DENSE_STATES then a hash map of the states it visits;
  python: lists of the costs of the whole box, about 140).
- nets: the sparse occupancy, terminals and corridors, a fixed allowance per net and per connection.
- process: the interpreter, numpy, scipy and the loaded pcbnew board.
"""
import math
from collections.abc import Iterator, Mapping
from dataclasses import dataclass

import numpy as np

MB: float = 1024.0 * 1024.0
PROCESS_MB: float = 500.0
# rust: above this many search states (cells x 19), a search keeps its states in a hash map (rust/pfcore search.rs)
DENSE_STATES: int = 1 << 23
# a whole-grid search visits about this share of its states (hash map entries of about 40 bytes)
SPARSE_SHARE: float = 0.25
PER_NET_BYTES: float = 256.0 * 1024
PER_CONNECTION_BYTES: float = 64.0 * 1024


@dataclass(frozen=True)
class MemoryEstimate:
    cells: int
    parts_mb: Mapping[str, float]

    @property
    def total_mb(self) -> float:
        return float(sum(self.parts_mb.values()))

    def describe(self) -> str:
        return ", ".join(f"{k} {v:.0f}" for k, v in self.parts_mb.items())


def estimate(nx: int, ny: int, nets: int, connections: int, classes: int, widths: int, plane_nets: int,
             threads: int, backend: str, split: bool) -> MemoryEstimate:
    """The peak memory of one window of nx x ny cells (see the module docstring for the terms)."""
    n = float(nx * ny)
    grid = 16 + 4 * widths + 2 + 3 + 2 + (28 if split else 0)
    cls = 3 * classes + 22
    parallel = backend == "rust" and threads > 1
    jobs = 2 * threads if parallel else 1
    workers = threads if parallel else 1
    if backend == "rust":
        states = 19 * n
        dense = min(states, DENSE_STATES) * 16
        sparse = states * SPARSE_SHARE * 40 if states > DENSE_STATES else 0.0
        worker = 17 * n + dense + sparse + 4 * n
    else:
        worker = 16 * n + 140 * n + 19 * n * SPARSE_SHARE * 120
    parts = {
        "process": PROCESS_MB,
        "grid": grid * n / MB,
        "classes": cls * n / MB,
        "planes": plane_nets * 11 * n / MB,
        "nets": (nets * PER_NET_BYTES + connections * PER_CONNECTION_BYTES) / MB,
        "search": (jobs * 13 * n + workers * worker) / MB,
    }
    return MemoryEstimate(nx * ny, parts)


def over_budget(e: MemoryEstimate, budget_mb: float) -> str | None:
    """The note of a window whose estimate is above the budget, None when it fits."""
    if e.total_mb <= budget_mb:
        return None
    return (f"pathfinder not run: estimated peak {e.total_mb:.0f} MB for {e.cells} cells is above "
            f"routing.pathfinder_memory_mb = {budget_mb:.0f} ({e.describe()} MB): use smaller windows, a coarser "
            f"grid_mm, fewer pathfinder_threads, or raise the budget")


@dataclass
class _NetFree:
    cls: tuple[float, float]
    open_cells: tuple[np.ndarray, np.ndarray]
    via_open: np.ndarray
    only: int | None
    ring: np.ndarray


class NetMasks(Mapping[int, tuple[np.ndarray, np.ndarray]]):
    """net code -> (passable (2, N), via_block (N,)), built on demand from the masks of the net's class and the few
    cells where only the net's own copper blocks the class (and its own holes' rings): the same arrays as one dense
    copy per net, at the memory of one copy per class. The last net asked is cached."""

    def __init__(self, n: int):
        self.n = n
        self.shared: dict[tuple[float, float], tuple[np.ndarray, np.ndarray]] = {}
        self.nets: dict[int, _NetFree] = {}
        self._last: tuple[int, tuple[np.ndarray, np.ndarray]] | None = None

    def add_class(self, wc: tuple[float, float], passable: np.ndarray, via_block: np.ndarray) -> None:
        self.shared[wc] = (passable, via_block)

    def add_net(self, nc: int, wc: tuple[float, float], open_cells: tuple[np.ndarray, np.ndarray],
                via_open: np.ndarray, only: int | None) -> None:
        self.nets[nc] = _NetFree(wc, open_cells, via_open, only, np.zeros(0, dtype=np.int32))
        self._last = None

    def add_ring(self, nc: int, cells: np.ndarray) -> None:
        self.nets[nc].ring = cells.astype(np.int32)
        self._last = None

    def __getitem__(self, nc: int) -> tuple[np.ndarray, np.ndarray]:
        if self._last is not None and self._last[0] == nc:
            return self._last[1]
        f = self.nets[nc]
        base_p, base_v = self.shared[f.cls]
        passable = base_p.copy()
        for L in range(2):
            passable[L][f.open_cells[L]] = True
        if f.only is not None:
            passable[1 - f.only] = False
            via_block = np.ones(self.n, dtype=bool)
        else:
            via_block = base_v.copy()
            via_block[f.via_open] = False
        via_block[f.ring] = True
        self._last = (nc, (passable, via_block))
        return passable, via_block

    def __iter__(self) -> Iterator[int]:
        return iter(self.nets)

    def __len__(self) -> int:
        return len(self.nets)


def crop_box(cells: np.ndarray, nx: int, ny: int, grow: int) -> tuple[int, int, int, int]:
    """(i0, j0, i1, j1), end exclusive: the box of these flat cells grown by grow cells, clipped to the grid."""
    i, j = cells % nx, cells // nx
    return (max(0, int(i.min()) - grow), max(0, int(j.min()) - grow), min(nx, int(i.max()) + grow + 1),
            min(ny, int(j.max()) + grow + 1))


def grow_cells(r_mm: float, step_mm: float) -> int:
    return int(math.ceil(r_mm / step_mm)) + 1
