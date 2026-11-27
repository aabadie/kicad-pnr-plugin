"""Cleanup stage: duplicate vias, dangling copper, off-45 segments, narrow tracks."""
import pytest

from helpers import sig2_still_connected, stub_and_tee, vcc_tap_at, with_changes
from kicad_pnr.config import load_config
from kicad_pnr.geometry import off45_tracks
from kicad_pnr.kicad.read import read_board
from kicad_pnr.model import NewTrack, NewVia
from kicad_pnr.stages.cleanup import fix_off45, merge_vias, remove_dangling, widen


def test_duplicate_via_merged(tiny_board, tmp_path):
    p = with_changes(tiny_board, tmp_path, vias=[NewVia("SIG1", 112.0, 112.0, 0.6, 0.3), NewVia("SIG1", 112.1, 112.0, 0.6, 0.3)])
    assert merge_vias(p) == 1


def test_dangling_stub_removed_and_t_junction_kept(tiny_board, tmp_path):
    p = stub_and_tee(tiny_board, tmp_path)
    removed, trimmed = remove_dangling(p, str(tmp_path))
    assert removed >= 1
    assert sig2_still_connected(p, tmp_path)


def test_off45_segment_replaced(tiny_board, tmp_path):
    p = with_changes(tiny_board, tmp_path, tracks=[NewTrack("SIG3", "F.Cu", 118.0, 110.0, 119.732, 111.0, 0.2)])
    assert fix_off45(p, str(tmp_path)) == 1 and off45_tracks(read_board(p)) == []


def test_widen_vcc_tap(tiny_board, tmp_path):
    p = vcc_tap_at(tiny_board, tmp_path, 0.25)
    assert widen(p, read_board(p), load_config(p)) >= 1
    assert max(t.width for t in read_board(p).tracks if t.net == "VCC" and not t.locked) == pytest.approx(0.5)
