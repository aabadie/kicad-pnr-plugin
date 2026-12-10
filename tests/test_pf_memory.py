"""PathFinder memory: the peak estimate, the budget refusal, and a measured peak that does not grow with the nets."""
import json
import os
import subprocess
import sys
from dataclasses import replace

import pytest

from kicad_pnr.engines import pf_memory as pm
from kicad_pnr.engines import pathfinder as pf

SRC: str = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src")


def _est(**kw: object) -> pm.MemoryEstimate:
    base: dict[str, object] = dict(nx=300, ny=300, nets=50, connections=150, classes=2, widths=2, plane_nets=1,
                                   threads=1, backend="rust", split=False)
    base.update(kw)
    return pm.estimate(**base)


def test_estimate_parts_add_up_to_the_total():
    e = _est()
    assert e.total_mb == pytest.approx(sum(e.parts_mb.values()))
    assert e.cells == 300 * 300 and set(e.parts_mb) >= {"process", "grid", "classes", "planes", "nets", "search"}


def test_estimate_grows_with_the_cells_and_not_with_the_nets_times_the_cells():
    small, big = _est(nx=300, ny=300), _est(nx=1500, ny=1500)
    cells = ("grid", "classes", "planes", "search")
    assert sum(big.parts_mb[k] for k in cells) == pytest.approx(25 * sum(small.parts_mb[k] for k in cells), rel=0.2)
    few, many = _est(nx=1500, ny=1500, nets=10, connections=30), _est(nx=1500, ny=1500, nets=400, connections=1500)
    assert many.total_mb - few.total_mb < 250
    assert many.parts_mb["grid"] == few.parts_mb["grid"]


def test_estimate_counts_threads_planes_classes_and_split():
    e = _est(nx=1500, ny=1500)
    assert _est(nx=1500, ny=1500, threads=8).total_mb > e.total_mb + 300
    assert _est(nx=1500, ny=1500, plane_nets=5).parts_mb["planes"] == pytest.approx(5 * e.parts_mb["planes"])
    assert _est(nx=1500, ny=1500, classes=4).parts_mb["classes"] > e.parts_mb["classes"]
    assert _est(nx=1500, ny=1500, split=True).parts_mb["grid"] > e.parts_mb["grid"]


def test_whole_reference_board_estimate_fits_the_default_budget():
    e = pm.estimate(nx=1551, ny=1511, nets=400, connections=1500, classes=4, widths=3, plane_nets=8, threads=1,
                    backend="rust", split=True)
    assert e.total_mb < 4000


def test_budget_note():
    e = _est()
    assert pm.over_budget(e, 100000) is None
    note = pm.over_budget(e, 1)
    assert note is not None and note.startswith("pathfinder not run: estimated peak") and "pathfinder_memory_mb" in note


def test_a_window_over_the_budget_is_refused_cleanly(tiny_job):
    config = replace(tiny_job.config, routing=replace(tiny_job.config.routing, pathfinder_memory_mb=1))
    res = pf.PathfinderEngine().route(replace(tiny_job, config=config))
    assert any(n.startswith("pathfinder not run: estimated peak") for n in res.notes)
    assert res.changes.is_empty()


PEAK_SCRIPT: str = r"""
import json, resource, sys
import numpy as np
from kicad_pnr.engines import pathfinder as pf

n_nets, backend = int(sys.argv[1]), sys.argv[2]
NX = NY = 1000
r = object.__new__(pf._Router)
r.nx, r.ny, r.log = NX, NY, []
r.s = pf.PathfinderSettings(step_mm=0.1, margin_mm=2.0, via_diameter_mm=0.5, via_drill_mm=0.3, hole_gap_mm=0.26,
                            via_cost=15.0, bend=0.4, pf0=0.5, pf_grow=1.3, hf=0.5, pf_max=1000.0, neigh_mm=0.5,
                            delta_mm=0.03, delta_hard_mm=0.02, widths={}, fixed_nets=frozenset(),
                            isolation_nets=frozenset(), isolation_mm=None, iterations=3, seed=1, backend=backend)
shared = (np.ones((2, NX * NY), dtype=bool), np.zeros(NX * NY, dtype=bool))
srcs, dsts, nets = [], [], []
for q in range(n_nets):
    i, j = 30 + (q % 16) * 60, 30 + (q // 16) * 40
    srcs.append({0: np.array([j * NX + i], dtype=np.int64)})
    dsts.append({0: np.array([j * NX + i + 20], dtype=np.int64)})
    nets.append(q + 1)
free = {nc: shared for nc in nets}
before = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
paths, stats = r.negotiate(srcs, dsts, nets, [(0.2, 0.15)] * n_nets, free, {}, list(range(n_nets)))
after = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
assert all(p is not None for p in paths) and stats["conflicting_cells"] == 0
print(json.dumps({"before_mb": before / 1024, "after_mb": after / 1024}))
"""


def _peak(n_nets: int, backend: str) -> float:
    env = dict(os.environ, PYTHONPATH=SRC)
    out = subprocess.run([sys.executable, "-c", PEAK_SCRIPT, str(n_nets), backend], capture_output=True, text=True,
                         env=env, check=True, timeout=600)
    return float(json.loads(out.stdout.strip().splitlines()[-1])["after_mb"])


@pytest.mark.parametrize("backend", ["python"] + (["rust"] if pf.pfcore_available() else []))
def test_negotiation_peak_does_not_grow_with_the_nets_times_the_grid(backend: str):
    """1000 x 1000 cells: 150 more nets used to cost about 12 MB each (dense occupancy per net and the conflict check
    of every net at once on the whole grid); now the peak stays within a few full-grid arrays."""
    few, many = _peak(10, backend), _peak(160, backend)
    assert many - few < 150, (few, many)
