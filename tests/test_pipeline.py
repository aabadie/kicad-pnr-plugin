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
