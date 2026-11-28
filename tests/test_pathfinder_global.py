"""Global routing of the PathFinder engine on synthetic grids."""
import numpy as np

from kicad_pnr.engines import pathfinder_global as gl


def test_run_capacity_counts_centre_lines_at_the_pitch():
    assert gl.run_capacity(np.ones(20, dtype=bool), 0.1, 0.35) == 6
    assert gl.run_capacity(np.zeros(20, dtype=bool), 0.1, 0.35) == 0
    assert gl.run_capacity(np.array([True] + [False] * 5 + [True] * 4), 0.1, 0.35) == 2


def test_tile_capacities_follow_the_free_width_of_each_boundary():
    nx = ny = 40
    passable = np.ones((2, nx * ny), dtype=bool)
    m = passable[0].reshape(ny, nx)
    m[0:10, 20] = False
    m[20, 20:40] = False
    g = gl.tile_capacities(passable, nx, ny, 20, 0.1, 0.35)
    assert (g.tx_n, g.ty_n) == (2, 2)
    assert g.cap[g.h_edge(0, 0, 0)] == 3 and g.cap[g.h_edge(1, 0, 0)] == 6
    assert g.cap[g.h_edge(0, 0, 1)] == 6
    assert g.cap[g.v_edge(0, 1, 0)] == 0 and g.cap[g.v_edge(0, 0, 0)] == 6


def test_global_route_spreads_nets_over_the_capacity():
    nx, ny, t = 60, 60, 20
    g = gl.tile_capacities(np.ones((2, nx * ny), dtype=bool), nx, ny, t, 0.1, 1.0)
    assert g.cap[g.h_edge(0, 0, 1)] == 2
    tiles = g.tx_n * g.ty_n
    term = [([1 * 3 + 0], [1 * 3 + 2])] * 6
    paths, stats = gl.global_route(g, term, list(range(6)), list(range(6)), 0.75, 0.5, 1.3, 0.5, 30)
    assert stats["overflow"] == 0 and all(p is not None for p in paths)
    assert len({tuple(p) for p in paths}) > 1
    assert all(p[0] % tiles == 3 and p[-1] % tiles == 5 for p in paths)


def test_corridor_is_the_path_tiles_grown_by_one_tile():
    nx, ny, t = 100, 60, 20
    g = gl.tile_capacities(np.ones((2, nx * ny), dtype=bool), nx, ny, t, 0.1, 0.35)
    c = gl.corridor(g, [0, 1]).reshape(ny, nx)
    assert c[0:40, 0:60].all() and not c[40:, :].any() and not c[:, 60:].any()
