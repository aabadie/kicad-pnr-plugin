"""Runs on real boards (slow): the reference board."""
import pytest

from kicad_pnr.cli import main


@pytest.mark.slow
def test_reference_board_completes(reference_board):
    assert main(["run", reference_board]) == 0
