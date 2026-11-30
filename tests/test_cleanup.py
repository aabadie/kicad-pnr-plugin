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
    removed, trimmed, _ = remove_dangling(p, str(tmp_path))
    assert removed >= 1
    assert sig2_still_connected(p, tmp_path)


def test_off45_segment_replaced(tiny_board, tmp_path):
    p = with_changes(tiny_board, tmp_path, tracks=[NewTrack("SIG3", "F.Cu", 118.0, 110.0, 119.732, 111.0, 0.2)])
    assert fix_off45(p, str(tmp_path)) == 1 and off45_tracks(read_board(p)) == []


def test_widen_vcc_tap(tiny_board, tmp_path):
    p = vcc_tap_at(tiny_board, tmp_path, 0.25)
    assert len(widen(p, read_board(p), load_config(p))) >= 1
    assert max(t.width for t in read_board(p).tracks if t.net == "VCC" and not t.locked) == pytest.approx(0.5)


def test_widening_that_breaks_a_custom_width_rule_is_undone(tiny_board, tmp_path):
    import os

    from kicad_pnr.kicad.drc import run_drc
    from kicad_pnr.stages.cleanup import cleanup

    p = vcc_tap_at(tiny_board, tmp_path, 0.25)
    with open(os.path.splitext(p)[0] + ".kicad_dru", "a", encoding="utf-8") as fh:
        fh.write('(rule "wide power or nothing"\n'
                 '  (condition "A.Type == \'Track\' && A.NetName == \'VCC\' && A.Width > 0.3mm")\n'
                 '  (constraint track_width (min 1.5mm)))\n')
    rep = cleanup(p, read_board(p), load_config(p), str(tmp_path / "work"))
    assert rep.narrowed_back >= 1
    taps = [t.width for t in read_board(p).tracks if t.net == "VCC" and not t.locked]
    assert taps and max(taps) == pytest.approx(0.25)
    unlocked = {t.uuid for t in read_board(p).tracks if not t.locked}
    drc = run_drc(p, str(tmp_path / "after.json"))
    assert not [i for v in drc.errors if v.type == "track_width" for i in v.items if i.uuid in unlocked]
