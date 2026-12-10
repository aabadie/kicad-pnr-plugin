"""Split-aware routing: the split mask of a reference plane and the PathFinder passes of split-aware nets, on
synthetic grids (no board, no pcbnew)."""
import math
from dataclasses import replace

import numpy as np
import pytest

from kicad_pnr.engines import pathfinder as pf
from kicad_pnr.engines import pathfinder_global as gl
from kicad_pnr.engines import splits

NX, NY = 80, 50
N = NX * NY
GAP = (39, 41)
Path = list[tuple[int, int]]
backends = ["python"] + (["rust"] if pf.pfcore_available() else [])


def _ref_layers() -> np.ndarray:
    """Reference nets under F.Cu (In1: GND, net 1, solid) and B.Cu (In2: net 5 left of a void gap, net 6 right)."""
    ref = np.zeros((2, NY, NX), dtype=np.int64)
    ref[0] = 1
    ref[1, :, :GAP[0]] = 5
    ref[1, :, GAP[1] + 1:] = 6
    return ref


def _map(allow: list[tuple[int, int]] = ()) -> splits.SplitMap:
    """Split map of _ref_layers with a band of one cell, crossings allowed within 20 cells of the points."""
    ok = np.zeros((NY, NX), dtype=bool)
    for i, j in allow:
        ok |= splits.disk_at(NX, NY, i, j, 20.0)
    return splits.split_map(_ref_layers(), 1.0, np.stack([ok, ok]))


def _mask(allow: list[tuple[int, int]] = ()) -> np.ndarray:
    return _map(allow).mask


def test_split_mask_marks_the_gap_and_its_band_but_not_a_solid_plane():
    m = _mask()
    b = m[1].reshape(NY, NX)
    assert not m[0].any()
    assert b[:, GAP[0] - 1:GAP[1] + 2].all()
    assert not b[:, :GAP[0] - 1].any() and not b[:, GAP[1] + 2:].any()


def test_split_mask_spares_the_cells_near_an_allowed_crossing():
    b = _mask([(40, 10)])[1].reshape(NY, NX)
    assert not b[10, :].any() and b[40, 40]


def test_split_mask_marks_a_change_of_net_without_a_gap():
    ref = np.full((10, 10), 5, dtype=np.int64)
    ref[:, 5:] = 6
    m = splits.split_mask(ref, 0.0, np.zeros((10, 10), dtype=bool))
    assert m[:, 4:6].all() and not m[:, :4].any() and not m[:, 6:].any()


def _router(backend: str, cost: float) -> pf._Router:
    r = object.__new__(pf._Router)
    s = pf.PathfinderSettings(step_mm=0.1, margin_mm=2.0, via_diameter_mm=0.5, via_drill_mm=0.3, hole_gap_mm=0.26,
                              via_cost=15.0, bend=0.4, pf0=0.5, pf_grow=1.3, hf=0.5, pf_max=1000.0, neigh_mm=0.5,
                              delta_mm=0.03, delta_hard_mm=0.02, widths={}, fixed_nets=frozenset(),
                              isolation_nets=frozenset(), isolation_mm=None, iterations=30, seed=1)
    r.nx, r.ny, r.s, r.log = NX, NY, replace(s, backend=backend, split_cost=cost), []
    return r


def _b(i: int, j: int) -> dict[int, np.ndarray]:
    return {1: np.array([j * NX + i], dtype=np.int64)}


def _negotiate(backend: str, aware: set[int], cost: float = 50.0, allow: list[tuple[int, int]] = (),
               b_only: bool = False, threads: int = 1, tiles: bool = False) -> tuple[list[Path | None], np.ndarray]:
    """Net 1 from (10, 25) to (70, 25) on B.Cu, across the gap of the In2 planes; net 2 far below, never across.
    b_only: net 1 may not use F.Cu (it must cross on B.Cu)."""
    srcs = [_b(10, 25), _b(10, 45)]
    dsts = [_b(70, 25), _b(30, 45)]
    nets = [1, 2]
    free = {}
    for nc in (1, 2):
        passable = np.ones((2, N), dtype=bool)
        if b_only and nc == 1:
            passable[0] = False
        free[nc] = (passable, np.zeros(N, dtype=bool))
    r = _router(backend, cost)
    r.s = replace(r.s, threads=threads)
    sm = _map(allow)
    order = [1, 0]
    cor = None
    if tiles:
        r.s = replace(r.s, global_tile_mm=1.0)
        cor = r.corridors(srcs, dsts, nets, order, np.ones((2, N), dtype=bool), 0.35, sm, aware)
    paths, _ = r.negotiate(srcs, dsts, nets, [(0.2, 0.15)] * 2, free, {}, order, cor, sm, aware)
    return paths, sm.mask


def _b_cells(path: Path) -> list[int]:
    return [c for c, L in path if L == 1]


@pytest.mark.parametrize("backend", backends)
def test_an_aware_net_leaves_the_split_layer_to_cross(backend: str):
    paths, mask = _negotiate(backend, {1})
    assert paths[0] is not None and not mask[1][_b_cells(paths[0])].any()
    assert any(L == 0 for _, L in paths[0])


@pytest.mark.parametrize("backend", backends)
def test_a_net_that_is_not_aware_goes_straight_across(backend: str):
    paths, mask = _negotiate(backend, set())
    assert paths[0] is not None and all(L == 1 for _, L in paths[0]) and mask[1][_b_cells(paths[0])].any()


@pytest.mark.parametrize("backend", backends)
@pytest.mark.parametrize("cost", [50.0, math.inf])
def test_an_aware_net_that_must_cross_crosses_at_the_allowed_point(backend: str, cost: float):
    paths, _ = _negotiate(backend, {1}, cost, allow=[(40, 10)], b_only=True)
    gap = [c for c in _b_cells(paths[0]) if GAP[0] <= c % NX <= GAP[1]]
    assert gap and all(math.hypot(c % NX - 40, c // NX - 10) <= 20.0 for c in gap)


@pytest.mark.parametrize("backend", backends)
def test_forbidden_without_an_allowed_point_leaves_the_connection_unrouted(backend: str):
    paths, _ = _negotiate(backend, {1}, math.inf, b_only=True)
    assert paths[0] is None and paths[1] is not None


@pytest.mark.parametrize("backend", backends)
def test_the_global_step_keeps_an_aware_net_away_from_the_split(backend: str):
    paths, mask = _negotiate(backend, {1}, tiles=True)
    assert paths[0] is not None and not mask[1][_b_cells(paths[0])].any()


@pytest.mark.skipif(not pf.pfcore_available(), reason="pfcore not built: run rust/build.sh")
@pytest.mark.parametrize("case", [dict(), dict(b_only=True, allow=[(40, 10)]), dict(cost=math.inf, allow=[(40, 10)]),
                                  dict(threads=2)])
def test_rust_gives_the_python_paths_with_a_split(case: dict):
    rs = _negotiate("rust", {1}, **case)[0]
    py = _negotiate("python", {1}, **{k: v for k, v in case.items() if k != "threads"})[0]
    assert rs == py


def test_tile_split_edges_join_tiles_of_different_reference_nets():
    t = 10
    g = gl.tile_capacities(np.ones((2, N), dtype=bool), NX, NY, t, 0.1, 0.35)
    ref = _ref_layers().reshape(2, N)
    pen = gl.split_penalties(g, ref, np.zeros((2, N), dtype=bool), 7.0)
    assert pen[g.h_edge(1, 3, 2)] == 7.0 and pen[g.h_edge(1, 2, 2)] == 0.0 and pen[g.h_edge(0, 3, 2)] == 0.0
    allowed = np.zeros((2, N), dtype=bool)
    allowed[1, 2 * t * NX + 45] = True
    pen = gl.split_penalties(g, ref, allowed, 7.0)
    assert pen[g.h_edge(1, 3, 2)] == 0.0 and pen[g.h_edge(1, 3, 1)] == 7.0


def test_split_settings_are_read_and_checked(tmp_path):
    from kicad_pnr.config import ConfigError, load_config

    board = str(tmp_path / "b.kicad_pcb")
    (tmp_path / "b.pnr.toml").write_text(
        '[routing]\nsplit_aware_nets = ["ETH_*"]\nsplit_crossings = [[10, 20.5]]\nsplit_cost = "forbid"\n'
        'split_allow_mm = 1.5\nreference_layer = { "B.Cu" = "In2.Cu" }\nsplit_reroute = true\n')
    r = load_config(board).routing
    assert r.split_aware_nets == ("ETH_*",) and r.split_crossings == ((10.0, 20.5),)
    assert math.isinf(r.split_cost) and r.split_allow_mm == 1.5 and r.split_reroute
    assert dict(r.reference_layer) == {"B.Cu": "In2.Cu"}
    defaults = load_config(str(tmp_path / "none.kicad_pcb")).routing
    assert defaults.split_aware_nets == () and defaults.split_crossings is None and defaults.split_cost == 50.0
    assert defaults.split_allow_mm == 2.0 and not defaults.split_reroute
    for bad, key in (('split_cost = "high"', "split_cost"), ("split_crossings = [[1]]", "split_crossings"),
                     ('reference_layer = { "In1.Cu" = "In2.Cu" }', "reference_layer")):
        (tmp_path / "b.pnr.toml").write_text(f"[routing]\n{bad}\n")
        with pytest.raises(ConfigError, match=rf"routing\.{key}"):
            load_config(board)


def test_stitching_capacitors_join_two_islands_on_their_own_nets():
    ref = _ref_layers()[1]
    caps = [("C1", (("a", 5), (38, 10)), (("b", 6), (43, 10))),
            ("C2", (("a", 5), (20, 10)), (("g", 1), (21, 10))),
            ("C3", (("a", 5), (20, 30)), (("b", 6), (21, 30)))]
    pads = [(ref_, [(nc, i, j) for (_, nc), (i, j) in (p, q)]) for ref_, p, q in caps]
    assert splits.stitching_points(ref, pads) == ["C1"]


def test_review_finds_the_reference_planes_of_the_reference_board(reference_board, capsys):
    from kicad_pnr.cli import main
    from kicad_pnr.kicad.planes import review_splits

    rev = review_splits(reference_board, ["ADC_*"], {}, None, 2.0)
    assert dict(rev.reference) == {"F.Cu": "In1.Cu", "B.Cu": "In2.Cu"}
    assert all(n.startswith("ADC_") for n in rev.lengths)
    assert main(["review", reference_board, "--nets", "ADC_*"]) in (0, 1)
    assert "reference planes: F.Cu over In1.Cu, B.Cu over In2.Cu" in capsys.readouterr().out
