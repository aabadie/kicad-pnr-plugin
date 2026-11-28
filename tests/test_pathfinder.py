"""PathFinder engine: the prototype, parameterised by the board's classes and the configuration."""
import sys

import pytest

from dataclasses import replace

from kicad_pnr.config import load_config
from kicad_pnr.engines import pathfinder as pf
from kicad_pnr.engines.pathfinder import PathfinderEngine, neck_width, settings_from
from kicad_pnr.geometry import off45_tracks
from kicad_pnr.kicad.apply import apply_changes
from kicad_pnr.kicad.drc import run_drc
from kicad_pnr.kicad.fill import fill_zones
from kicad_pnr.kicad.read import read_board


def test_settings_from_tiny(tiny_board):
    s = settings_from(read_board(tiny_board), load_config(tiny_board), seed=3)
    assert s.widths["Default"] == 0.2 and s.widths["POWER"] == 0.5
    assert s.fixed_nets == {"ISO_A", "ISO_B"} and s.isolation_mm == 1.0 and s.seed == 3


def test_routes_tiny_whole_board(tiny_job, tmp_path):
    res = PathfinderEngine().route(tiny_job)
    out = str(tmp_path / "pf.kicad_pcb")
    apply_changes(tiny_job.board_path, out, res.changes)
    fill_zones(out)
    r = run_drc(out, str(tmp_path / "drc.json"))
    assert r.errors == () and r.unconnected == ()
    assert off45_tracks(read_board(out)) == []


@pytest.mark.parametrize("reroute", ["net", "connection"])
def test_routes_tiny_clean_with_the_global_step_forced_on(tiny_job, tmp_path, reroute):
    routing = replace(tiny_job.config.routing, pathfinder_global_tile_mm=2.0, pathfinder_global_min_mm=0.0,
                      pathfinder_reroute=reroute)
    res = PathfinderEngine().route(replace(tiny_job, config=replace(tiny_job.config, routing=routing)))
    log = open(res.log_paths[0], encoding="utf-8").read()
    assert "global routing on" in log
    out = str(tmp_path / "pf.kicad_pcb")
    apply_changes(tiny_job.board_path, out, res.changes)
    fill_zones(out)
    r = run_drc(out, str(tmp_path / "drc.json"))
    assert r.errors == () and r.unconnected == ()
    assert off45_tracks(read_board(out)) == []


def test_pathfinder_keeps_a_restricted_net_on_its_layer(tiny_job):
    from helpers import add_locked_wall
    from kicad_pnr.kicad.read import read_board

    add_locked_wall(tiny_job.board_path)
    tiny_job = replace(tiny_job, model=read_board(tiny_job.board_path))
    routing = replace(tiny_job.config.routing, net_layers={"SIG*": "F.Cu"})
    job = replace(tiny_job, config=replace(tiny_job.config, routing=routing))
    res = PathfinderEngine().route(job)
    sig = [t for t in res.changes.tracks if t.net.startswith("SIG")]
    assert sig and {t.layer for t in sig} == {"F.Cu"}
    assert not [v for v in res.changes.vias if v.net.startswith("SIG")]


def test_same_seed_same_result(tiny_job):
    assert PathfinderEngine().route(tiny_job).changes == PathfinderEngine().route(tiny_job).changes


def test_neck_width_never_exceeds_the_narrowest_smd_pad_nor_goes_below_the_minimum():
    assert neck_width(0.25, [0.2, 0.8], 0.1) == 0.2
    assert neck_width(0.25, [0.3], 0.1) == 0.25
    assert neck_width(0.25, [0.08], 0.1) == 0.1
    assert neck_width(0.25, [], 0.1) == 0.25


def test_connections_of_a_pad_narrower_than_the_route_width_take_the_pad_width(tiny_job):
    routing = replace(tiny_job.config.routing, autoroute_width={"Default": 0.7})
    res = PathfinderEngine().route(replace(tiny_job, config=replace(tiny_job.config, routing=routing)))
    widths = {t.width for t in res.changes.tracks if t.net in ("SIG1", "SIG2", "SIG3", "SIG4", "/sub/SIG 5")}
    assert widths == {0.6}


def test_missing_extension_is_a_clear_error(monkeypatch):
    monkeypatch.setitem(sys.modules, "kicad_pnr.engines.pfcore", None)
    assert not pf.pfcore_available()
    with pytest.raises(pf.PfcoreMissing, match="rust/build.sh"):
        pf.load_pfcore()


def test_rust_backend_without_the_extension_does_not_route(tiny_job, monkeypatch):
    monkeypatch.setitem(sys.modules, "kicad_pnr.engines.pfcore", None)
    routing = replace(tiny_job.config.routing, pathfinder_backend="rust")
    res = PathfinderEngine().route(replace(tiny_job, config=replace(tiny_job.config, routing=routing)))
    assert res.changes.is_empty()
    assert any("rust/build.sh" in n for n in res.notes)


@pytest.mark.skipif(not pf.pfcore_available(), reason="pfcore not built: run rust/build.sh")
@pytest.mark.parametrize("half", [False, True])
def test_rust_backend_gives_the_python_result_on_tiny(tiny_job, half):
    from kicad_pnr.model import Box

    o = tiny_job.model.outline
    job = replace(tiny_job, window=Box(o.x0, o.y0, (o.x0 + o.x1) / 2, o.y1) if half else None)
    rust = replace(job.config.routing, pathfinder_backend="rust")
    python = replace(job.config.routing, pathfinder_backend="python")
    py = PathfinderEngine().route(replace(job, config=replace(job.config, routing=python)))
    rs = PathfinderEngine().route(replace(job, config=replace(job.config, routing=rust)))
    assert rs.changes == py.changes and not py.changes.is_empty()


def test_batches_keep_dependent_connections_in_order():
    boxes = [(0, 0, 10, 10), (20, 0, 30, 10), (5, 5, 25, 8), (40, 40, 50, 50), (41, 41, 42, 42), (60, 0, 70, 5)]
    nets = [1, 2, 3, 4, 5, 1]
    assert pf.batches_of([0, 1, 2, 3, 4, 5], nets, boxes) == [[0, 1, 3], [2, 4, 5]]
    assert pf.batches_of([5, 4, 3, 2, 1, 0], nets, boxes) == [[5, 4, 2], [3, 1, 0]]


@pytest.mark.skipif(not pf.pfcore_available(), reason="pfcore not built: run rust/build.sh")
def test_parallel_rust_backend_routes_tiny_and_does_not_depend_on_the_thread_count(tiny_job, tmp_path):
    def run(threads: int):
        routing = replace(tiny_job.config.routing, pathfinder_backend="rust", pathfinder_threads=threads)
        return PathfinderEngine().route(replace(tiny_job, config=replace(tiny_job.config, routing=routing)))

    two, four = run(2), run(4)
    assert two.changes == four.changes
    out = str(tmp_path / "pf.kicad_pcb")
    apply_changes(tiny_job.board_path, out, four.changes)
    fill_zones(out)
    r = run_drc(out, str(tmp_path / "drc.json"))
    assert r.errors == () and r.unconnected == ()
    assert off45_tracks(read_board(out)) == []


def test_split_aware_nets_without_a_reference_plane_route_as_before(tiny_job):
    routing = replace(tiny_job.config.routing, split_aware_nets=("SIG*",))
    res = PathfinderEngine().route(replace(tiny_job, config=replace(tiny_job.config, routing=routing)))
    log = open(res.log_paths[0], encoding="utf-8").read()
    assert "split-aware nets" in log and "split cells F 0 B 0" in log
    assert res.changes == PathfinderEngine().route(tiny_job).changes
