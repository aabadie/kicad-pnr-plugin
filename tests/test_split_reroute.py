"""Split reroute net by net (stages/split.py) on a routed copy of the tiny board, with the split review and the
engines monkeypatched."""
import os
import time
from dataclasses import replace

import pytest

import kicad_pnr.stages.split as split
from kicad_pnr.config import PnrConfig, load_config
from kicad_pnr.engines.base import EngineResult, RouteJob
from kicad_pnr.engines.pathfinder import PathfinderEngine
from kicad_pnr.kicad.apply import apply_changes
from kicad_pnr.kicad.drc import run_drc
from kicad_pnr.kicad.fill import fill_zones
from kicad_pnr.kicad.planes import Crossing, SplitReview
from kicad_pnr.kicad.worker import KicadStepError
from kicad_pnr.model import Box, ChangeSet, NewTrack


@pytest.fixture
def routed_tiny(tiny_job, tmp_path) -> str:
    """The tiny board routed by PathFinder, clean."""
    out = str(tmp_path / "routed.kicad_pcb")
    apply_changes(tiny_job.board_path, out, PathfinderEngine().route(tiny_job).changes)
    fill_zones(out)
    drc = run_drc(out, str(tmp_path / "routed-drc.json"))
    assert not drc.errors and not drc.unconnected
    return out


def _config(board: str, **routing: object) -> PnrConfig:
    cfg = load_config(board)
    return replace(cfg, routing=replace(cfg.routing, split_aware_nets=("SIG*",), split_reroute=True, **routing))


def _review_by_path(table: dict[str, dict[str, int]], base: dict[str, int]):
    """A fake review: the counts of the first table key found in the board's file name, else base."""
    def review(path, patterns, overrides, points, allow_mm, fill=False):
        name = os.path.basename(path)
        counts = next((c for key, c in table.items() if key in name), base)
        cr = tuple(Crossing(n, "B.Cu", 0.0, 0.0, ("A", "B"), False) for n, k in counts.items() for _ in range(k))
        return SplitReview({"F.Cu": "", "B.Cu": ""}, (), {}, cr, ())
    return review


def _stripped(job: RouteJob) -> set[str]:
    return {n for n in ("SIG1", "SIG2", "SIG3") if not any(t.net == n for t in job.model.tracks)}


class _Selective:
    """PathFinder, except on SIG2 where it shorts J1.2 (SIG1) to J1.3 (SIG2)."""
    name = "selective"

    def route(self, job: RouteJob) -> EngineResult:
        if "SIG2" in _stripped(job):
            bad = NewTrack("SIG1", "F.Cu", 103.0, 106.54, 103.0, 109.08, 0.2)
            return EngineResult(ChangeSet(tracks=frozenset({bad})), 0.0, (), ())
        return PathfinderEngine().route(job)


def test_a_net_improved_is_kept_and_the_others_reverted(routed_tiny, tmp_path, monkeypatch):
    base = {"SIG1": 2, "SIG2": 1, "SIG3": 1}
    table = {"SIG1": {"SIG1": 0, "SIG2": 1, "SIG3": 1}, "SIG2": {"SIG1": 0, "SIG2": 0, "SIG3": 1},
             "SIG3": {"SIG1": 0, "SIG2": 1, "SIG3": 1}}
    monkeypatch.setattr(split, "review_splits", _review_by_path(table, base))
    monkeypatch.setattr(split, "make_engine", lambda name: _Selective())
    run_dir = str(tmp_path / "run")
    os.makedirs(run_dir)
    out, notes = split.split_reroute(routed_tiny, run_dir, _config(routed_tiny), ("pathfinder",),
                                     str(tmp_path / "work"), time.monotonic() + 900)
    text = "\n".join(notes)
    assert out != routed_tiny, text
    assert "split reroute SIG1, pass 1 (3 mm): crossings 2 -> 0, kept" in text
    assert "split reroute SIG2, pass 1 (3 mm): crossings 1 -> 0, reverted" in text and "DRC worse" in text
    assert "split reroute SIG3, pass 1 (3 mm): crossings 1 -> 1, reverted" in text
    assert "split reroute SIG2, pass 2 (8 mm)" in text and "split reroute SIG3, pass 2 (8 mm)" in text
    assert "SIG1, pass 2" not in text
    assert "split reroute total: uncovered crossings 4 -> 2, 1 of 3 net(s) kept" in text
    fill_zones(out)
    drc = run_drc(out, str(tmp_path / "out-drc.json"))
    assert not drc.errors and not drc.unconnected


def test_the_order_is_most_uncovered_crossings_first():
    assert split.split_order({"B": 1, "A": 1, "C": 3}) == ["C", "A", "B"]


class _TimedOut:
    name = "timedout"

    def route(self, job: RouteJob) -> EngineResult:
        raise KicadStepError("_route_in_kicad: no result within 60 s, the KiCad child was killed")


def test_a_kicad_child_timeout_is_skipped(routed_tiny, tmp_path, monkeypatch):
    monkeypatch.setattr(split, "review_splits", _review_by_path({}, {"SIG1": 1, "SIG2": 1}))
    monkeypatch.setattr(split, "make_engine", lambda name: _TimedOut())
    run_dir = str(tmp_path / "run")
    os.makedirs(run_dir)
    out, notes = split.split_reroute(routed_tiny, run_dir, _config(routed_tiny), ("pathfinder",),
                                     str(tmp_path / "work"), time.monotonic() + 900)
    text = "\n".join(notes)
    assert out == routed_tiny
    assert "split reroute SIG1, pass 1, window 1, pathfinder failed, skipped: _route_in_kicad: no result" in text
    assert "split reroute SIG2, pass 1 (3 mm): crossings 1 -> 1, reverted" in text, text


class _Slow:
    """Changes nothing and takes 1.5 s; records the start time and the deadline of each job."""
    name = "slow"

    def __init__(self, calls: list[tuple[float, float]]) -> None:
        self.calls = calls

    def route(self, job: RouteJob) -> EngineResult:
        self.calls.append((time.monotonic(), job.deadline))
        time.sleep(1.5)
        return EngineResult(ChangeSet(), 1.5, (), ())


def test_the_time_cap_of_a_net_is_respected(routed_tiny, tmp_path, monkeypatch):
    calls: list[tuple[float, float]] = []
    monkeypatch.setattr(split, "review_splits", _review_by_path({}, {"SIG1": 1}))
    monkeypatch.setattr(split, "make_engine", lambda name: _Slow(calls))
    monkeypatch.setattr(split, "windows_from_drc", lambda report, margin_mm: [Box(100, 100, 110, 110),
                                                                              Box(110, 100, 120, 110)])
    run_dir = str(tmp_path / "run")
    os.makedirs(run_dir)
    cfg = _config(routed_tiny, split_reroute_net_s=1.0)
    out, notes = split.split_reroute(routed_tiny, run_dir, cfg, ("pathfinder",), str(tmp_path / "work"),
                                     time.monotonic() + 900)
    text = "\n".join(notes)
    assert len(calls) == 2, text
    assert all(deadline - started <= 1.0 for started, deadline in calls)
    assert text.count("time cap reached") == 2 and out == routed_tiny


def test_split_reroute_net_s_is_read_and_checked(tmp_path):
    from kicad_pnr.config import ConfigError

    board = str(tmp_path / "b.kicad_pcb")
    assert load_config(board).routing.split_reroute_net_s == 180.0
    (tmp_path / "b.pnr.toml").write_text("[routing]\nsplit_reroute_net_s = 60\n")
    assert load_config(board).routing.split_reroute_net_s == 60.0
    (tmp_path / "b.pnr.toml").write_text("[routing]\nsplit_reroute_net_s = 0\n")
    with pytest.raises(ConfigError, match=r"routing\.split_reroute_net_s"):
        load_config(board)
