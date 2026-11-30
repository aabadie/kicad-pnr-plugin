"""Jog smoothing (stages/smooth.py) and the trim of a locked overhang (stages/cleanup.py)."""
import math
import os

import pytest

from helpers import make_model, track, with_changes
from kicad_pnr.config import load_config
from kicad_pnr.geometry import off45_tracks
from kicad_pnr.kicad.read import read_board
from kicad_pnr.model import NewTrack, NewVia, PadInfo, Box, ViaInfo
from kicad_pnr.stages.smooth import build_chains, pair_nets, plan_chain, simple_paths, smooth_jogs

Point = tuple[float, float]


def _segments(points: list[Point], net: str = "SIG1", layer: str = "F.Cu", width: float = 0.2) -> list[NewTrack]:
    return [NewTrack(net, layer, a[0], a[1], b[0], b[1], width) for a, b in zip(points, points[1:])]


def _zigzag(x0: float, x1: float, y: float) -> list[Point]:
    """Horizontal from (x0, y) to (x1, y) with 0.1 mm jogs up and back every 0.4 mm (grid router style)."""
    pts = [(x0, y)]
    x = x0
    up = False
    while x + 0.4 < x1 - 1e-9:
        x = round(x + 0.3, 6)
        pts.append((x, round(y + 0.1, 6) if up else y))
        x = round(x + 0.1, 6)
        up = not up
        pts.append((x, round(y + 0.1, 6) if up else y))
    pts.append((x1, round(y + 0.1, 6) if up else y))
    if up:
        pts.append((x1 + 0.1, y))
    return pts


def _staircase(p: Point, n: int, step: float = 0.1) -> list[Point]:
    pts = [p]
    x, y = p
    for _ in range(n):
        x = round(x + step, 6)
        pts.append((x, y))
        y = round(y + step, 6)
        pts.append((x, y))
    return pts


def _tracks_of(path: str, net: str, layer: str = "F.Cu") -> list:
    return [t for t in read_board(path).tracks if t.net == net and t.layer == layer]


def _set_config(board: str, text: str, base: str | None = None) -> None:
    """Writes <board>.pnr.toml: the configuration of base (a board) when given, then text."""
    head = ""
    if base is not None:
        with open(base[:-len(".kicad_pcb")] + ".pnr.toml", encoding="utf-8") as fh:
            head = fh.read()
    with open(board[:-len(".kicad_pcb")] + ".pnr.toml", "w", encoding="utf-8") as fh:
        fh.write(head + text)


# ---------------------------------------------------------------- pure planning
def test_simple_paths() -> None:
    assert simple_paths((0.0, 0.0), (3.0, 0.0)) == [[(0.0, 0.0), (3.0, 0.0)]]
    assert simple_paths((0.0, 0.0), (2.0, 2.0)) == [[(0.0, 0.0), (2.0, 2.0)]]
    assert simple_paths((0.0, 0.0), (3.0, 1.0)) == [[(0.0, 0.0), (1.0, 1.0), (3.0, 1.0)],
                                                     [(0.0, 0.0), (2.0, 0.0), (3.0, 1.0)]]


def test_plan_straightens_a_zigzag() -> None:
    pts = _zigzag(0.0, 4.0, 0.0)
    assert plan_chain(pts, lambda a, b: True) == [(0.0, 0.0), (pts[-1][0], 0.0)]


def test_plan_uses_the_other_bend_when_one_is_blocked() -> None:
    pts = _staircase((0.0, 0.0), 10) + [(4.0, 1.0)]

    def clear(a: Point, b: Point) -> bool:
        return not (a == (0.0, 0.0) and b == (1.0, 1.0))

    assert plan_chain(pts, clear) == [(0.0, 0.0), (3.0, 0.0), (4.0, 1.0)]


def test_plan_shortcuts_sub_chains_when_the_whole_chain_is_blocked() -> None:
    pts = _zigzag(0.0, 4.0, 0.0)
    new = plan_chain(pts, lambda a, b: not (a[0] < 2.0 < b[0] or b[0] < 2.0 < a[0]))
    assert new is not None and len(new) < len(pts)
    assert new[0] == pts[0] and new[-1] == pts[-1]


def test_plan_keeps_a_chain_when_nothing_is_clear() -> None:
    pts = _zigzag(0.0, 2.0, 0.0)
    assert plan_chain(pts, lambda a, b: False) is None


def test_plan_makes_no_micro_jog() -> None:
    pts = [(0.0, 0.0), (1.0, 0.0), (1.3, 0.3), (2.0, 0.3), (2.29, 0.01), (3.0, 0.01)]
    new = plan_chain(pts, lambda a, b: True)
    assert new is None or all(math.hypot(b[0] - a[0], b[1] - a[1]) >= 0.1 for a, b in zip(new, new[1:]))


def test_plan_never_lengthens() -> None:
    pts = [(0.0, 0.0), (1.0, 1.0), (3.0, 1.0), (4.0, 0.0)]
    new = plan_chain(pts, lambda a, b: True)
    assert new == [(0.0, 0.0), (4.0, 0.0)]


def test_pair_nets() -> None:
    assert pair_nets({"USB_D+", "USB_D-", "ETH_TXP", "ETH_TXN", "KSZ_PME_N", "VCC_EN"}) == \
        {"USB_D+", "USB_D-", "ETH_TXP", "ETH_TXN"}


def test_chains_stop_at_pads_vias_branches_and_locked_ends() -> None:
    tracks = [track("a", 0, 0, 1, 0), track("b", 1, 0, 2, 0.1), track("c", 2, 0.1, 3, 0.1),
              track("d", 3, 0.1, 4, 0.1, locked=True), track("e", 4, 0.1, 5, 0.1, locked=True),
              track("f", 2, 0.1, 2, 1)]
    model = make_model(tracks, vias=(ViaInfo("v", "N", 5, 0.1, 0.6, 0.3, False),),
                       pads=(PadInfo("p", "U1", "1", "N", 0, 0, Box(-0.2, -0.2, 0.2, 0.2), True, ("F.Cu",)),))
    unlocked = build_chains(model, frozenset(), False)
    assert [c.uuids for c in unlocked] == [("a", "b")]
    both = build_chains(model, frozenset(), True)
    assert sorted(c.uuids for c in both) == [("a", "b"), ("d", "e")]
    assert build_chains(model, frozenset({"N"}), True) == []


def test_a_segment_joined_in_its_middle_is_not_smoothed() -> None:
    tracks = [track("a", 0, 0, 1, 0), track("b", 1, 0, 2, 0.1), track("c", 2, 0.1, 3, 0.1),
              track("t", 0.5, 0, 0.5, 1)]
    model = make_model(tracks)
    assert all("a" not in c.uuids for c in build_chains(model, frozenset(), False))


# ---------------------------------------------------------------- on the tiny board
def test_zigzag_straightened(tiny_board, tmp_path) -> None:
    pts = _zigzag(110.0, 116.0, 116.0)
    p = with_changes(tiny_board, tmp_path, tracks=_segments(pts),
                     vias=[NewVia("SIG1", pts[0][0], pts[0][1], 0.6, 0.3),
                           NewVia("SIG1", pts[-1][0], pts[-1][1], 0.6, 0.3)])
    rep = smooth_jogs(p, read_board(p), load_config(p), str(tmp_path / "work"))
    assert rep.chains == 1 and rep.segments_before == len(pts) - 1 and rep.segments_after == 1
    assert rep.by_class["Default"].chains == 1
    ts = _tracks_of(p, "SIG1")
    assert len(ts) == 1 and {(ts[0].x0, ts[0].y0), (ts[0].x1, ts[0].y1)} == {pts[0], pts[-1]}
    assert ts[0].width == pytest.approx(0.2) and not ts[0].locked


def test_obstacle_gives_a_one_bend_path(tiny_board, tmp_path) -> None:
    pts = _zigzag(110.0, 114.0, 116.0)
    pts += _staircase(pts[-1], 20)[1:]
    q = pts[-1]
    p = with_changes(tiny_board, tmp_path, tracks=_segments(pts),
                     vias=[NewVia("SIG1", 110.0, 116.0, 0.6, 0.3), NewVia("SIG1", q[0], q[1], 0.6, 0.3),
                           NewVia("GND", 111.0, 117.0, 0.6, 0.3)])
    rep = smooth_jogs(p, read_board(p), load_config(p), str(tmp_path / "work"))
    ts = _tracks_of(p, "SIG1")
    assert rep.chains == 1 and len(ts) == 2
    corner = (round(q[0] - 2.0, 6), 116.0)
    assert corner in {(t.x0, t.y0) for t in ts} | {(t.x1, t.y1) for t in ts}
    assert off45_tracks(read_board(p)) == []


def test_fully_blocked_chain_is_kept(tiny_board, tmp_path) -> None:
    pts = [(110.0, 116.0), (111.0, 116.0), (111.5, 116.5), (112.0, 116.0), (113.0, 116.0)]
    p = with_changes(tiny_board, tmp_path, tracks=_segments(pts),
                     vias=[NewVia("SIG1", 110.0, 116.0, 0.6, 0.3), NewVia("SIG1", 113.0, 116.0, 0.6, 0.3),
                           NewVia("GND", 111.5, 115.7, 0.4, 0.2)])
    rep = smooth_jogs(p, read_board(p), load_config(p), str(tmp_path / "work"))
    assert rep.chains == 0 and len(_tracks_of(p, "SIG1")) == 4


def test_locked_untouched_by_default_and_smoothed_with_the_key(tiny_board, tmp_path) -> None:
    from kicad_pnr.kicad.apply import apply_changes
    from kicad_pnr.model import ChangeSet

    pts = _zigzag(110.0, 116.0, 116.0)
    p = str(tmp_path / "locked.kicad_pcb")
    apply_changes(tiny_board, p, ChangeSet(tracks=frozenset(_segments(pts)),
                                           vias=frozenset({NewVia("SIG1", pts[0][0], pts[0][1], 0.6, 0.3),
                                                           NewVia("SIG1", pts[-1][0], pts[-1][1], 0.6, 0.3)})),
                  lock=True)
    before = sorted((t.x0, t.y0, t.x1, t.y1) for t in _tracks_of(p, "SIG1"))
    rep = smooth_jogs(p, read_board(p), load_config(p), str(tmp_path / "w1"))
    assert rep.chains == 0 and sorted((t.x0, t.y0, t.x1, t.y1) for t in _tracks_of(p, "SIG1")) == before
    _set_config(p, "\n[routing]\nsmooth_locked = true\n")
    rep = smooth_jogs(p, read_board(p), load_config(p), str(tmp_path / "w2"))
    ts = _tracks_of(p, "SIG1")
    assert rep.chains == 1 and len(ts) == 1 and ts[0].locked


def test_critical_nets_untouched(tiny_board, tmp_path) -> None:
    pts = _zigzag(112.0, 118.0, 127.0)
    p = with_changes(tiny_board, tmp_path, tracks=_segments(pts, net="ISO_A"),
                     vias=[NewVia("ISO_A", pts[0][0], pts[0][1], 0.6, 0.3),
                           NewVia("ISO_A", pts[-1][0], pts[-1][1], 0.6, 0.3)])
    _set_config(p, "\n[routing]\nsmooth_locked = true\n", tiny_board)
    n = len(_tracks_of(p, "ISO_A"))
    rep = smooth_jogs(p, read_board(p), load_config(p), str(tmp_path / "work"))
    assert rep.chains == 0 and len(_tracks_of(p, "ISO_A")) == n


def test_drc_not_worse_on_the_tiny_board(tiny_job, tmp_path) -> None:
    from helpers import half_routed
    from kicad_pnr.kicad.drc import run_drc
    from kicad_pnr.kicad.fill import fill_zones

    half = half_routed(tiny_job, tmp_path)
    pts = _zigzag(110.0, 116.0, 116.0)
    p = with_changes(half, tmp_path, tracks=_segments(pts, net="SIG4"),
                     vias=[NewVia("SIG4", pts[0][0], pts[0][1], 0.6, 0.3),
                           NewVia("SIG4", pts[-1][0], pts[-1][1], 0.6, 0.3)], name="zz")
    fill_zones(p)
    d0 = run_drc(p, str(tmp_path / "d0.json"))
    n0 = len(read_board(p).tracks)
    rep = smooth_jogs(p, read_board(p), load_config(p), str(tmp_path / "work"))
    fill_zones(p)
    d1 = run_drc(p, str(tmp_path / "d1.json"))
    assert rep.chains >= 1 and len(read_board(p).tracks) < n0
    assert len(d1.errors) <= len(d0.errors) and len(d1.unconnected) <= len(d0.unconnected)
    assert off45_tracks(read_board(p)) == []


def test_locked_overhang_trimmed_on_the_free_side_only(tiny_board, tmp_path) -> None:
    from helpers import _pad
    from kicad_pnr.kicad.apply import apply_changes
    from kicad_pnr.model import ChangeSet
    from kicad_pnr.stages.cleanup import remove_dangling

    jx, jy = _pad(tiny_board, "J1", "3")
    ux, uy = _pad(tiny_board, "U1", "2")
    pre = str(tmp_path / "pre.kicad_pcb")
    apply_changes(tiny_board, pre, ChangeSet(tracks=frozenset({NewTrack("SIG2", "F.Cu", jx, jy, 115.0, jy, 0.2)})),
                  lock=True)
    p = with_changes(pre, tmp_path, tracks=[NewTrack("SIG2", "F.Cu", 110.0, jy, 110.0, uy, 0.2),
                                            NewTrack("SIG2", "F.Cu", 110.0, uy, ux, uy, 0.2)], name="joined")
    removed, trimmed, trimmed_locked = remove_dangling(p, str(tmp_path / "work"))
    assert trimmed_locked == 1
    locked = [t for t in _tracks_of(p, "SIG2") if t.locked]
    assert len(locked) == 1
    ends = {(locked[0].x0, locked[0].y0), (locked[0].x1, locked[0].y1)}
    assert ends == {(jx, jy), (110.0, jy)}
    assert math.isclose(sum(math.hypot(t.x1 - t.x0, t.y1 - t.y0) for t in locked), 110.0 - jx)
    assert os.path.exists(p)
