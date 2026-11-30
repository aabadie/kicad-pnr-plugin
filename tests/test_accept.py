"""Acceptance checks: complete or partial, from the DRC, the angles and the locked items."""
import pytest

from helpers import empty_drc, make_model, track
from kicad_pnr.stages.accept import accept


def test_clean_output_is_complete():
    m = make_model(tracks=[track("t0", 0, 0, 2, 0, locked=True)])
    rep = accept(m, m, empty_drc(), frozenset(), frozenset())
    assert rep.complete and rep.problems == ()


def test_locked_off45_is_reported_not_changed():
    m = make_model(tracks=[track("t0", 0, 0, 1.732, 1.0, locked=True)])
    rep = accept(m, m, empty_drc(), frozenset(), frozenset())
    assert not rep.complete
    assert [p.kind for p in rep.problems] == ["off45"] and "locked" in rep.problems[0].message


def test_changed_locked_track_is_a_problem():
    a = make_model(tracks=[track("t0", 0, 0, 2, 0, locked=True)])
    b = make_model(tracks=[track("t0", 0, 0, 3, 0, locked=True)])
    assert "locked_changed" in [p.kind for p in accept(a, b, empty_drc(), frozenset(), frozenset()).problems]


def test_narrow_length_by_net():
    m = make_model(tracks=[track("t0", 0, 0, 4, 0, net="VCC", width=0.25)], classes={"VCC": ("POWER", 0.5)})
    assert accept(m, m, empty_drc(), frozenset(), frozenset()).narrow_mm_by_net == {"VCC": pytest.approx(4.0)}


def test_locked_change_reported_by_the_cleanup_is_allowed():
    from kicad_pnr.geometry import locked_signature

    a = make_model(tracks=[track("t0", 0, 0, 2, 0, locked=True)])
    b = make_model(tracks=[track("t0", 0, 0, 3, 0, locked=True)])
    allowed = frozenset(set(locked_signature(a)) ^ set(locked_signature(b)))
    assert accept(a, b, empty_drc(), frozenset(), frozenset(), allowed).complete
