"""The rust A* (pfcore) on small synthetic grids, against the Python reference A* of the PathFinder engine."""
import math
import random

import numpy as np
import pytest

from kicad_pnr.engines import pathfinder as pf

Path = list[tuple[int, int]]


def _settings() -> pf.PathfinderSettings:
    return pf.PathfinderSettings(step_mm=0.1, margin_mm=2.0, via_diameter_mm=0.5, via_drill_mm=0.3, hole_gap_mm=0.26,
                                 via_cost=15.0, bend=0.4, pf0=0.5, pf_grow=1.3, hf=0.5, pf_max=1000.0, neigh_mm=0.5,
                                 delta_mm=0.03, delta_hard_mm=0.02, widths={}, fixed_nets=frozenset(),
                                 isolation_nets=frozenset(), isolation_mm=None, iterations=60, seed=1)


def _router(nx: int, ny: int) -> pf._Router:
    """A router with only the grid size and the settings: enough for its A*, no board, no pcbnew."""
    r = object.__new__(pf._Router)
    r.nx, r.ny, r.s = nx, ny, _settings()
    return r


class Grid:
    """Every input of one search, all cells free and cost 1 unless a test changes them."""

    def __init__(self, nx: int, ny: int):
        n = nx * ny
        self.nx, self.ny = nx, ny
        self.conf_t = np.zeros((2, n), dtype=bool)
        self.conf_v = np.zeros(n, dtype=bool)
        self.hist = np.zeros((2, n), dtype=np.float64)
        self.passable = np.ones((2, n), dtype=bool)
        self.via_block = np.zeros(n, dtype=bool)
        self.pfac = 0.5

    def cell(self, i: int, j: int) -> int:
        return j * self.nx + i

    def search(self, backend: str, src: dict[int, np.ndarray], dst: dict[int, np.ndarray] | None,
               box: int | None = None,
               plane: tuple[np.ndarray, np.ndarray, list[np.ndarray]] | None = None) -> Path | None:
        r = _router(self.nx, self.ny)
        fn = r.astar if backend == "python" else r.astar_rust
        return fn(src, dst, self.conf_t, self.conf_v, self.hist, self.pfac, self.passable, self.via_block, box, plane)


def _cells(*cells: int) -> np.ndarray:
    return np.array(cells, dtype=np.int64)


def _both(g: Grid, src: dict[int, np.ndarray], dst: dict[int, np.ndarray] | None, **kw: object) -> Path | None:
    """Rust path, after checking that the Python reference finds the very same one."""
    py = g.search("python", src, dst, **kw)
    rs = g.search("rust", src, dst, **kw)
    assert rs == py
    return rs


def _steps_are_45_degrees(g: Grid, path: Path) -> None:
    """Every move on a layer is one of the 8 neighbours, and a route never turns by more than 90 degrees."""
    last = None
    for (a, la), (b, lb) in zip(path, path[1:]):
        if la != lb:
            last = None
            continue
        d = (b % g.nx - a % g.nx, b // g.nx - a // g.nx)
        assert d in pf.DIRS
        nd = pf.DIRS.index(d)
        if last is not None:
            assert min((nd - last) % 8, (last - nd) % 8) <= 2
        last = nd


pytestmark = pytest.mark.skipif(not pf.pfcore_available(), reason="pfcore not built: run rust/build.sh")


def test_hypot_is_bit_for_bit_the_python_one():
    pc = pf.load_pfcore()
    rnd = random.Random(7)
    for _ in range(20000):
        a, b = rnd.randint(0, 300) - rnd.random() * 300, rnd.randint(-300, 300) / rnd.randint(1, 400)
        assert pc.py_hypot(a, b) == math.hypot(a, b)


def test_straight_line():
    g = Grid(12, 5)
    path = _both(g, {0: _cells(g.cell(1, 2))}, {0: _cells(g.cell(9, 2))})
    assert path == [(g.cell(i, 2), 0) for i in range(1, 10)]


def test_via_change_to_a_goal_on_the_other_layer():
    g = Grid(12, 5)
    g.passable[1] = False
    path = _both(g, {0: _cells(g.cell(1, 2))}, {1: _cells(g.cell(9, 2))})
    assert path is not None and path[0] == (g.cell(1, 2), 0) and path[-1] == (g.cell(9, 2), 1)
    layers = [L for _, L in path]
    assert layers.count(1) == 1 and layers[-1] == 1


def test_blocked_cells_are_never_crossed():
    g = Grid(12, 9)
    wall = [g.cell(5, j) for j in range(0, 8)]
    for L in range(2):
        g.passable[L][wall] = False
    g.via_block[:] = True
    path = _both(g, {0: _cells(g.cell(1, 2))}, {0: _cells(g.cell(9, 2))})
    assert path is not None and not set(wall) & {c for c, _ in path}
    assert g.cell(5, 8) in {c for c, _ in path}


def test_fully_blocked_gives_no_path():
    g = Grid(10, 5)
    for L in range(2):
        g.passable[L][[g.cell(5, j) for j in range(5)]] = False
    assert _both(g, {0: _cells(g.cell(1, 2))}, {0: _cells(g.cell(8, 2))}) is None


def test_history_cost_makes_a_detour():
    g = Grid(14, 9)
    g.via_block[:] = True
    straight = _both(g, {0: _cells(g.cell(1, 4))}, {0: _cells(g.cell(12, 4))})
    assert {c for c, _ in straight} == {g.cell(i, 4) for i in range(1, 13)}
    g.hist[0][[g.cell(i, 4) for i in range(3, 11)]] = 20.0
    detour = _both(g, {0: _cells(g.cell(1, 4))}, {0: _cells(g.cell(12, 4))})
    assert not {c for c, _ in detour} & {g.cell(i, 4) for i in range(3, 11)}


def test_present_congestion_makes_a_detour():
    g = Grid(14, 9)
    g.via_block[:] = True
    g.pfac = 100.0
    g.conf_t[0][[g.cell(i, 4) for i in range(3, 11)]] = True
    path = _both(g, {0: _cells(g.cell(1, 4))}, {0: _cells(g.cell(12, 4))})
    assert not {c for c, _ in path} & {g.cell(i, 4) for i in range(3, 11)}


def test_moves_are_45_degrees_only():
    g = Grid(30, 30)
    g.via_block[:] = True
    for L in range(2):
        g.passable[L][[g.cell(i, 15) for i in range(3, 30)]] = False
    path = _both(g, {0: _cells(g.cell(25, 25))}, {0: _cells(g.cell(20, 4))})
    assert path is not None
    _steps_are_45_degrees(g, path)


def test_plane_drop_ends_with_a_via_into_the_plane():
    g = Grid(20, 10)
    n = g.nx * g.ny
    goal = np.zeros(n, dtype=bool)
    goal[g.cell(15, 5)] = True
    cu = [np.zeros(n, dtype=bool), np.zeros(n, dtype=bool)]
    ii, jj = np.meshgrid(np.arange(g.nx), np.arange(g.ny))
    hd = np.hypot(ii - 15, jj - 5).ravel().astype(np.float64)
    path = _both(g, {0: _cells(g.cell(2, 5))}, None, box=60, plane=(goal, hd, cu))
    assert path is not None and path[-1] == (g.cell(15, 5), 2)


def test_box_limits_the_search():
    g = Grid(60, 60)
    for L in range(2):
        g.passable[L][[g.cell(10, j) for j in range(0, 59)]] = False
    src, dst = {0: _cells(g.cell(8, 5))}, {0: _cells(g.cell(12, 5))}
    assert _both(g, src, dst, box=3) is None
    assert _both(g, src, dst, box=None) is not None


@pytest.mark.parametrize("seed", range(40))
def test_random_grids_give_the_python_path(seed: int):
    rnd = random.Random(seed)
    nx, ny = rnd.randint(8, 40), rnd.randint(8, 40)
    g = Grid(nx, ny)
    n = nx * ny
    rs = np.random.default_rng(seed)
    g.passable = rs.random((2, n)) > 0.25
    g.via_block = rs.random(n) > 0.7
    g.conf_t = rs.random((2, n)) > 0.8
    g.conf_v = rs.random(n) > 0.8
    g.hist = np.where(rs.random((2, n)) > 0.7, rs.integers(0, 6, (2, n)) * 0.5, 0.0)
    g.pfac = float(rs.choice([0.5, 1.3, 7.2, 1000.0]))
    src = {0: np.unique(rs.integers(0, n, 3)).astype(np.int64)}
    if seed % 2:
        src[1] = np.unique(rs.integers(0, n, 2)).astype(np.int64)
    dst = {int(seed % 3 == 0): np.unique(rs.integers(0, n, 4)).astype(np.int64)}
    box = [None, 3, 8][seed % 3]
    _both(g, src, dst, box=box)


def test_batch_returns_what_the_single_searches_return():
    pc = pf.load_pfcore()
    rnd = np.random.default_rng(3)
    nx, ny = 30, 25
    n = nx * ny
    hist = np.where(rnd.random((2, n)) > 0.7, 1.5, 0.0)
    jobs, expected = [], []
    for k in range(12):
        passable = rnd.random((2, n)) > 0.2
        vb = rnd.random(n) > 0.6
        ct, cv = rnd.random((2, n)) > 0.8, rnd.random(n) > 0.8
        sc = np.unique(rnd.integers(0, n, 2)).astype(np.int64)
        dc = np.unique(rnd.integers(0, n, 3)).astype(np.int64)
        sl, dl = np.zeros(len(sc), dtype=np.int64), np.ones(len(dc), dtype=np.int64)
        jobs.append((sc, sl, dc, dl, ct, cv, passable, vb, None, None, None))
        r = _router(nx, ny)
        want = None
        for box in (60, 150, None):
            want = r.astar({0: sc}, {1: dc}, ct, cv, hist, 2.0, passable, vb, box, None)
            if want is not None:
                break
        expected.append(want)
    for threads in (1, 3):
        got = pc.astar_batch(nx, ny, jobs, hist, 2.0, 0.4, 15.0, [60, 150, None], threads)
        assert got == expected



@pytest.mark.parametrize("seed", range(12))
def test_rust_conflicts_are_the_python_ones(seed: int):
    rs = np.random.default_rng(seed)
    nx, ny = int(rs.integers(20, 90)), int(rs.integers(20, 90))
    n = nx * ny
    r = _router(nx, ny)
    others = {wo: (rs.random((2, n)) > rs.choice([0.97, 0.995, 1.0])).astype(np.int16) * int(rs.integers(1, 3))
              for wo in (0.15, 0.2, 0.25)}
    ov = (rs.random(n) > rs.choice([0.99, 1.0])).astype(np.int16)
    w, c = float(rs.choice([0.15, 0.2, 0.25])), float(rs.choice([0.15, 0.2, 2.0]))
    py_t, py_v = r.conflicts(others, ov, w, c)
    rs_t, rs_v = r.conflicts_rust(others, ov, w, c)
    assert rs_t.dtype == bool and rs_t.shape == (2, n) and rs_v.shape == (n,)
    assert np.array_equal(rs_t, py_t) and np.array_equal(rs_v, py_v)


@pytest.mark.parametrize("seed", range(8))
def test_rust_disk_dilation_is_the_scipy_one(seed: int):
    from scipy import ndimage

    rs = np.random.default_rng(seed)
    nx, ny = int(rs.integers(10, 70)), int(rs.integers(10, 70))
    m = rs.random((ny, nx)) > rs.choice([0.9, 0.99, 0.999])
    radius = float(rs.choice([(0.3 + 0.26) / 0.1, 2.0, 3.3, 0.5]))
    want = ndimage.binary_dilation(m, structure=pf.disk(radius)).ravel()
    got = pf.load_pfcore().dilate_disk(nx, ny, np.ascontiguousarray(m.ravel()), radius)
    assert np.array_equal(got, want)


def test_conflicts_batch_returns_what_the_single_calls_return():
    rs = np.random.default_rng(5)
    nx, ny = 40, 30
    n = nx * ny
    r = _router(nx, ny)
    cases = []
    for _ in range(6):
        others = {wo: (rs.random((2, n)) > 0.98).astype(np.int16) for wo in (0.2, 0.25)}
        cases.append((others, (rs.random(n) > 0.995).astype(np.int16), 0.2, float(rs.choice([0.15, 2.0]))))
    want = [r.conflicts(*case) for case in cases]
    for threads in (1, 3):
        got = pf.load_pfcore().conflicts_batch(nx, ny, [r.conflict_job(*case) for case in cases], 0.1, threads)
        assert all(np.array_equal(gt, wt) and np.array_equal(gv, wv) for (gt, gv), (wt, wv) in zip(got, want))


def test_a_whole_grid_search_above_the_dense_buffers_gives_the_python_path():
    """500 x 500 cells x 19 states is above the dense per-thread buffers: the rust search keeps its states in a hash
    map, with the same path."""
    g = Grid(500, 500)
    rnd = np.random.default_rng(3)
    g.hist[:] = rnd.random((2, g.nx * g.ny)) * 2
    for j in range(0, 480):
        g.passable[0][g.cell(250, j)] = False
    path = _both(g, {0: _cells(g.cell(20, 30))}, {0: _cells(g.cell(470, 60))}, box=None)
    assert path is not None and path[-1] == (g.cell(470, 60), 0)
