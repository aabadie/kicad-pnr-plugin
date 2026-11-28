"""The negotiated-congestion passes of the PathFinder engine on a synthetic grid (no board, no pcbnew)."""
from dataclasses import replace

import numpy as np
import pytest

from kicad_pnr.engines import pathfinder as pf

NX, NY = 80, 50
Path = list[tuple[int, int]]


def _router(backend: str, reroute: str) -> pf._Router:
    r = object.__new__(pf._Router)
    s = pf.PathfinderSettings(step_mm=0.1, margin_mm=2.0, via_diameter_mm=0.5, via_drill_mm=0.3, hole_gap_mm=0.26,
                              via_cost=15.0, bend=0.4, pf0=0.5, pf_grow=1.3, hf=0.5, pf_max=1000.0, neigh_mm=0.5,
                              delta_mm=0.03, delta_hard_mm=0.02, widths={}, fixed_nets=frozenset(),
                              isolation_nets=frozenset(), isolation_mm=None, iterations=30, seed=1)
    r.nx, r.ny, r.s, r.log = NX, NY, replace(s, backend=backend, reroute=reroute), []
    return r


def _t(i: int, j: int) -> dict[int, np.ndarray]:
    return {0: np.array([j * NX + i], dtype=np.int64)}


def _negotiate(backend: str, reroute: str) -> tuple[list[Path | None], dict[str, object]]:
    """Net 1: connection 0 far from everything, connection 1 crossing connection 2 of net 2."""
    srcs = [_t(5, 5), _t(5, 30), _t(40, 15)]
    dsts = [_t(30, 5), _t(75, 30), _t(40, 45)]
    nets = [1, 1, 2]
    free = {nc: (np.ones((2, NX * NY), dtype=bool), np.zeros(NX * NY, dtype=bool)) for nc in (1, 2)}
    r = _router(backend, reroute)
    order = sorted(range(3), key=lambda k: r.span(srcs[k], dsts[k]))
    return r.negotiate(srcs, dsts, nets, [(0.2, 0.15)] * 3, free, {}, order)


backends = ["python"] + (["rust"] if pf.pfcore_available() else [])


@pytest.mark.parametrize("backend", backends)
def test_a_connection_without_conflict_keeps_its_path_across_passes(backend: str):
    paths, stats = _negotiate(backend, "connection")
    routed = stats["routed"]
    assert len(routed) > 1 and stats["conflicting_cells"] == 0 and all(p is not None for p in paths)
    assert all(0 not in r for r in routed[1:])
    assert 1 in routed[1] and 2 in routed[1]


@pytest.mark.parametrize("backend", backends)
def test_net_mode_reroutes_every_connection_of_a_net_in_conflict(backend: str):
    paths, stats = _negotiate(backend, "net")
    assert stats["conflicting_cells"] == 0 and 0 in stats["routed"][1]


@pytest.mark.skipif(not pf.pfcore_available(), reason="pfcore not built: run rust/build.sh")
@pytest.mark.parametrize("reroute", ["net", "connection"])
def test_rust_negotiation_gives_the_python_paths(reroute: str):
    assert _negotiate("rust", reroute) == _negotiate("python", reroute)
