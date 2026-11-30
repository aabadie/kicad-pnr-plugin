"""Repair stage: automatic windows around what the bulk router leaves."""
import time

import pytest

from helpers import drc_with_pairs, half_routed
from kicad_pnr.engines.base import EngineResult
from kicad_pnr.model import ChangeSet, NewTrack
import kicad_pnr.stages.repair as repair_module
from kicad_pnr.config import load_config
from kicad_pnr.kicad.read import read_board
from kicad_pnr.kicad.worker import KicadStepError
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


class _ShortingEngine:
    """An engine that joins J1.2 (SIG1) to J1.3 (SIG2) with a SIG1 track: a short the DRC flags. A track touching
    pads of one net only would not do: KiCad gives it the net of those pads when it loads the board."""
    name = "shorting"

    def route(self, job):
        bad = NewTrack("SIG1", "F.Cu", 103.0, 106.54, 103.0, 109.08, 0.2)
        return EngineResult(ChangeSet(tracks=frozenset({bad})), 0.0, (), ())


def test_repair_reverts_a_window_that_makes_the_board_worse(tiny_board, tmp_path, monkeypatch):
    monkeypatch.setattr(repair_module, "make_engine", lambda name: _ShortingEngine())
    model = read_board(tiny_board)
    res = repair(tiny_board, str(tmp_path / "r.kicad_pcb"), model, load_config(tiny_board), ("shorting",),
                 str(tmp_path), time.monotonic() + 600, rounds=1)
    assert res.drc.errors == ()
    assert res.changes.is_empty()
    assert any("reverted" in n for n in res.notes)


class _NoChangeEngine:
    """Changes nothing, so that every round of repair sees the same problems."""
    name = "nochange"

    def route(self, job):
        return EngineResult(ChangeSet(), 0.0, (), ())


def test_a_window_not_fixed_is_retried_with_a_larger_margin(tiny_board, tmp_path, monkeypatch):
    margins: list[float] = []
    real = repair_module.windows_from_drc

    def recording_windows(report, margin_mm=3.0, max_side_mm=40.0):
        margins.append(margin_mm)
        return real(report, margin_mm, max_side_mm)[:1]

    monkeypatch.setattr(repair_module, "make_engine", lambda name: _NoChangeEngine())
    monkeypatch.setattr(repair_module, "windows_from_drc", recording_windows)
    repair(tiny_board, str(tmp_path / "r.kicad_pcb"), read_board(tiny_board), load_config(tiny_board),
           ("nochange",), str(tmp_path), time.monotonic() + 600)
    assert margins == [3.0, 8.0]


def test_repair_strategy_replaces_pathfinder_by_the_ordered_strategies(tiny_board, tmp_path, monkeypatch):
    import dataclasses

    called: list[str] = []

    def recording(name):
        called.append(name)
        return _NoChangeEngine()

    monkeypatch.setattr(repair_module, "make_engine", recording)
    cfg = load_config(tiny_board)
    cfg = dataclasses.replace(cfg, routing=dataclasses.replace(cfg.routing, repair_strategy=("pathfinder", "exact")))
    repair(tiny_board, str(tmp_path / "r.kicad_pcb"), read_board(tiny_board), cfg, ("pathfinder",), str(tmp_path),
           time.monotonic() + 600, rounds=1)
    assert called and called[:2] == ["pathfinder", "exact"] and set(called) == {"pathfinder", "exact"}


def test_exact_strategy_repairs_the_tiny_board(tiny_board, tmp_path):
    import dataclasses

    cfg = load_config(tiny_board)
    cfg = dataclasses.replace(cfg, routing=dataclasses.replace(cfg.routing, repair_strategy=("exact",),
                                                               repair_exact_time_limit_s=10.0))
    model = read_board(tiny_board)
    res = repair(tiny_board, str(tmp_path / "r.kicad_pcb"), model, cfg, ("pathfinder",), str(tmp_path),
                 time.monotonic() + 600, rounds=1)
    assert any("exact:" in n for n in res.notes), res.notes
    assert any(", exact: kept" in n for n in res.notes), res.notes
    assert res.drc.errors == ()


class _TimedOutEngine:
    """Fails like a KiCad child killed at its timeout (a window started at the end of the budget)."""
    name = "timedout"

    def route(self, job):
        raise KicadStepError("_route_in_kicad: no result within 60 s, the KiCad child was killed")


def test_a_window_whose_kicad_child_times_out_is_skipped(tiny_board, tmp_path, monkeypatch):
    monkeypatch.setattr(repair_module, "make_engine", lambda name: _TimedOutEngine())
    res = repair(tiny_board, str(tmp_path / "r.kicad_pcb"), read_board(tiny_board), load_config(tiny_board),
                 ("timedout",), str(tmp_path), time.monotonic() + 600, rounds=1)
    assert res.changes.is_empty()
    assert any("timedout failed" in n and "no result within 60 s" in n for n in res.notes)
