"""PathFinder engine: the prototype, parameterised by the board's classes and the configuration."""
from dataclasses import replace

from kicad_pnr.config import load_config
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
