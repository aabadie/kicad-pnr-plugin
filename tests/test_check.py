"""Check stage: critical nets and blocking problems before any routing."""
import pytest

from helpers import check_board, unlock_net
from kicad_pnr.config import config_path_for


def test_tiny_passes(tiny_board, tmp_path):
    rep = check_board(tiny_board, tmp_path)
    assert rep.blocking == ()
    assert rep.complete_nets == {"ISO_A", "ISO_B"} and rep.backbone_nets == {"VCC"}
    assert {"J1", "J2", "R3", "U1"} <= set(rep.fixed_footprints)


def test_unlocked_complete_net_blocks(tiny_board, tmp_path):
    unlock_net(tiny_board, "ISO_A")
    rep = check_board(tiny_board, tmp_path)
    assert any("ISO_A" in b for b in rep.blocking)


def test_backbone_without_locked_copper_blocks(tiny_board, tmp_path):
    with open(config_path_for(tiny_board), "a") as fh:
        fh.write('nets = ["SIG1"]\n')
    rep = check_board(tiny_board, tmp_path)
    assert any("SIG1" in b for b in rep.blocking)


@pytest.mark.slow
def test_reference_board_passes(reference_board, tmp_path):
    rep = check_board(reference_board, tmp_path)
    assert rep.blocking == ()
    assert len([n for n in rep.complete_nets if "_TRD_" in n]) == 16
