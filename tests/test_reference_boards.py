"""Runs on real boards (slow): the F7 run 8 input, and the prepared gateway."""
import pytest

from kicad_pnr.cli import main


@pytest.mark.slow
def test_f7_run8_completes(f7_board):
    assert main(["run", f7_board]) == 0
