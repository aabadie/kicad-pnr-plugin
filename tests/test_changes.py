"""Change sets: computed by diffing boards, applied without touching locked items."""
import pytest

from helpers import make_model, track
from kicad_pnr.geometry import diff_models, locked_signature, off45_tracks
from kicad_pnr.kicad.apply import LockedItemError, apply_changes
from kicad_pnr.kicad.read import read_board
from kicad_pnr.model import ChangeSet, NewTrack, NewVia


def test_off45_detects_30_degree_track():
    m = make_model(tracks=[track("t0", 0, 0, 1, 0), track("t1", 0, 0, 1, 1), track("t2", 0, 0, 1.732, 1.0)])
    assert [t.uuid for t in off45_tracks(m)] == ["t2"]


def test_apply_then_diff_round_trip(tiny_board, tmp_path):
    before = read_board(tiny_board)
    change = ChangeSet(tracks=frozenset({NewTrack("SIG1", "F.Cu", 110.0, 110.0, 112.0, 112.0, 0.2)}),
                       vias=frozenset({NewVia("SIG1", 112.0, 112.0, 0.6, 0.3)}))
    out = str(tmp_path / "out.kicad_pcb")
    apply_changes(tiny_board, out, change)
    assert diff_models(before, read_board(out)) == (change, 0)


def test_removing_a_locked_item_is_refused(tiny_board, tmp_path):
    locked = next(t for t in read_board(tiny_board).tracks if t.locked)
    with pytest.raises(LockedItemError):
        apply_changes(tiny_board, str(tmp_path / "o.kicad_pcb"), ChangeSet(removed=frozenset({locked.uuid})))


def test_locked_signature_survives_a_copy(tiny_board, tmp_path):
    copy = str(tmp_path / "c.kicad_pcb")
    apply_changes(tiny_board, copy, ChangeSet())
    assert locked_signature(read_board(copy)) == locked_signature(read_board(tiny_board))


def test_apply_can_lock_the_new_items(tiny_board, tmp_path):
    change = ChangeSet(tracks=frozenset({NewTrack("SIG1", "F.Cu", 110.0, 110.0, 112.0, 112.0, 0.2)}),
                       vias=frozenset({NewVia("SIG1", 112.0, 112.0, 0.6, 0.3)}))
    out = str(tmp_path / "out.kicad_pcb")
    apply_changes(tiny_board, out, change, lock=True)
    m = read_board(out)
    assert any(t.locked and t.net == "SIG1" and t.x0 == 110.0 for t in m.tracks)
    assert all(v.locked for v in m.vias if v.net == "SIG1")
