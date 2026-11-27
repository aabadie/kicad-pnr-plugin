"""Repair stage: automatic windows around what the bulk router leaves."""
import time

import pytest

from helpers import drc_with_pairs, half_routed
from kicad_pnr.kicad.read import read_board
from kicad_pnr.stages.repair import repair, windows_from_drc


def test_close_items_merge():
    assert len(windows_from_drc(drc_with_pairs([((10, 10), (12, 10)), ((15, 12), (16, 14))]))) == 1


def test_far_items_stay_apart():
    assert len(windows_from_drc(drc_with_pairs([((10, 10), (12, 10)), ((80, 80), (82, 81))]))) == 2


def test_long_connection_keeps_its_box():
    (w,) = windows_from_drc(drc_with_pairs([((10, 10), (60, 10))]))
    assert w.width == pytest.approx(56.0)


def test_repair_finishes_a_half_routed_tiny(tiny_job, tmp_path):
    half = half_routed(tiny_job, tmp_path)
    res = repair(half, str(tmp_path / "r.kicad_pcb"), read_board(half), tiny_job.config, ("pathfinder",),
                 str(tmp_path), time.monotonic() + 600)
    assert res.windows, "the half-routed board left nothing to repair: the test proves nothing"
    assert res.drc.errors == () and res.drc.unconnected == ()
