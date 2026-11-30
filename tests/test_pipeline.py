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
    """One uncovered crossing per net, none on the trial board of a net (its file name starts with the net)."""
    from kicad_pnr.kicad.planes import Crossing, SplitReview

    def review(path, patterns, overrides, points, allow_mm, fill=False):
        name = os.path.basename(path)
        left = tuple(n for n in nets if not name.startswith(n + "-"))
        return SplitReview({"F.Cu": "", "B.Cu": ""}, (), {n: 1.0 for n in nets},
                           tuple(Crossing(n, "B.Cu", 0.0, 0.0, ("A", "B"), False) for n in left), ())
    return review


def _split_run(tiny_board, monkeypatch, nets: tuple[str, ...]) -> dict:
    import kicad_pnr.stages.split as split

    monkeypatch.setattr(split, "review_splits", _fake_review(nets))
    with open(tiny_board.replace(".kicad_pcb", ".pnr.toml"), "a") as fh:
        fh.write('\n[routing]\nsplit_aware_nets = ["SIG*"]\nsplit_reroute = true\n')
    assert main(["run", tiny_board, "--engines", "pathfinder,pathfinder"]) == 0
    return json.load(open(latest_report(tiny_board)))


def test_split_reroute_routes_the_nets_again_one_at_a_time(tiny_board, monkeypatch):
    rep = _split_run(tiny_board, monkeypatch, ("SIG1", "SIG2"))
    notes = rep["engine_notes"]
    assert any(n.startswith("split reroute SIG1, pass 1 (3 mm): crossings 1 -> 0, kept") for n in notes), notes
    assert any(n.startswith("split reroute SIG2, pass 1 (3 mm): crossings 1 -> 0, kept") for n in notes), notes
    assert any(n.startswith("split reroute total:") and "2 of 2 net(s) kept" in n for n in notes), notes
    assert not any("net(s) removed and routed again" in n for n in notes)
    assert rep["accept"]["problems"] == [] and rep["after"]["errors"] == 0 and rep["after"]["unconnected"] == 0


def test_split_reroute_that_makes_the_board_worse_is_reverted(tiny_board, monkeypatch):
    import kicad_pnr.stages.split as split
    from kicad_pnr.engines.base import EngineResult
    from kicad_pnr.model import ChangeSet

    class Nothing:
        name = "nothing"

        def route(self, job):
            return EngineResult(ChangeSet(), 0.0, (), ())

    monkeypatch.setattr(split, "make_engine", lambda name: Nothing())
    rep = _split_run(tiny_board, monkeypatch, ("SIG1",))
    notes = rep["engine_notes"]
    assert any(n.startswith("split reroute SIG1, pass 1 (3 mm): crossings 1 -> 0, reverted") and "DRC worse" in n
               for n in notes), notes
    assert rep["after"]["unconnected"] == 0
