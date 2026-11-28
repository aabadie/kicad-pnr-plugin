"""The whole pipeline on the tiny board."""
import json
import os

import pytest

from conftest import requires_freerouting
from helpers import latest_report, sha256_of
from kicad_pnr.cli import main
from kicad_pnr.kicad.read import read_board


@requires_freerouting
@pytest.mark.freerouting
def test_run_tiny_end_to_end(tiny_board):
    digest = sha256_of(tiny_board)
    assert main(["run", tiny_board]) == 0
    out = tiny_board.replace(".kicad_pcb", ".pnr.kicad_pcb")
    assert os.path.exists(out) and sha256_of(tiny_board) == digest
    rep = json.load(open(latest_report(tiny_board)))
    assert rep["accept"]["problems"] == [] and rep["after"]["unconnected"] == 0
    assert any(t.net == "/sub/SIG 5" and not t.locked for t in read_board(out).tracks)


def test_run_with_pathfinder_only(tiny_board):
    assert main(["run", tiny_board, "--engines", "pathfinder"]) == 0


def test_run_with_escape_routes_as_locked_preroutes(tiny_board):
    toml = tiny_board.replace(".kicad_pcb", ".pnr.toml")
    with open(toml, "a") as fh:
        fh.write('\n[escape]\nenabled = true\nparts = ["U1"]\n')
    code = main(["run", tiny_board, "--engines", "pathfinder"])
    rep = json.load(open(latest_report(tiny_board)))
    assert any(n.startswith("escape: U1 6/6") for n in rep["engine_notes"]), rep["engine_notes"]
    assert code == 0


def _fake_review(nets: tuple[str, ...]):
    from kicad_pnr.kicad.planes import Crossing, SplitReview

    def review(path, patterns, overrides, points, allow_mm, fill=False):
        return SplitReview({"F.Cu": "", "B.Cu": ""}, (), {n: 1.0 for n in nets},
                           tuple(Crossing(n, "B.Cu", 0.0, 0.0, ("A", "B"), False) for n in nets), ())
    return review


def _split_run(tiny_board, monkeypatch, nets: tuple[str, ...]) -> dict:
    import kicad_pnr.pipeline as pl

    monkeypatch.setattr(pl, "review_splits", _fake_review(nets))
    with open(tiny_board.replace(".kicad_pcb", ".pnr.toml"), "a") as fh:
        fh.write('\n[routing]\nsplit_aware_nets = ["SIG*"]\nsplit_reroute = true\n')
    assert main(["run", tiny_board, "--engines", "pathfinder,pathfinder"]) == 0
    return json.load(open(latest_report(tiny_board)))


def test_split_reroute_routes_the_nets_again_with_the_isolation_kept(tiny_board, monkeypatch):
    rep = _split_run(tiny_board, monkeypatch, ("SIG1", "SIG2", "SIG3", "SIG4"))
    notes = rep["engine_notes"]
    assert any(n.startswith("split reroute:") and "4 net(s) removed" in n for n in notes), notes
    assert any(n.startswith("split reroute kept: 0 error(s) and 0 unconnected") for n in notes), notes
    assert rep["accept"]["problems"] == [] and rep["after"]["errors"] == 0 and rep["after"]["unconnected"] == 0


def test_split_reroute_that_makes_the_board_worse_is_reverted(tiny_board, monkeypatch):
    import kicad_pnr.pipeline as pl
    from kicad_pnr.kicad.files import copy_board
    from kicad_pnr.stages.repair import RepairResult

    def no_repair(src, out, model, config, engines, work, deadline):
        copy_board(src, out)
        return RepairResult(None, (), None, ())

    monkeypatch.setattr(pl, "repair", no_repair)
    rep = _split_run(tiny_board, monkeypatch, ("SIG1",))
    assert any(n.startswith("split reroute reverted") for n in rep["engine_notes"]), rep["engine_notes"]
    assert rep["after"]["unconnected"] == 0
