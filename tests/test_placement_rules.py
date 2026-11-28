"""Placement geometry, constraint model and fit checks on synthetic boards (M3 tasks 1 and 2)."""
from types import MappingProxyType

import pytest

from kicad_pnr.config import ConfigError, PlacementSettings
from kicad_pnr.placement.constraints import build_rules, check_placement
from kicad_pnr.placement.geometry import Move, box_at, move_fixed, move_rect, pads_at, rotate
from kicad_pnr.placement.model import Obstacle, PlaceBoard, rect_part


def _board(parts, obstacles=(), copper_refs=()) -> PlaceBoard:
    return PlaceBoard("", (0.0, 0.0, 40.0, 30.0), {p.ref: p for p in parts}, tuple(obstacles), ("GND",),
                      frozenset(copper_refs))


def _ic(x=20.0, y=15.0, locked=True, block="a"):
    return rect_part("U1", 4.0, 4.0, [("1", -2.5, -1.0, "VCC"), ("2", -2.5, 1.0, "SIG"), ("3", 2.5, 0.0, "GND"),
                                      ("4", 2.5, 1.0, "OUT")], x, y, locked=locked, block=block)


def _cap(x=10.0, y=10.0, rot=0.0, ref="C1", block="a"):
    return rect_part(ref, 1.6, 0.8, [("1", -0.5, 0.0, "VCC"), ("2", 0.5, 0.0, "GND")], x, y, rot, block=block)


def test_rotation_follows_kicad():
    assert rotate(1.0, 0.0, 90) == (0.0, -1.0) and rotate(1.0, 0.0, 270) == (0.0, 1.0)
    p = _cap()
    assert box_at(p.shape, 0.0, 0.0, 90) == pytest.approx((-0.4, -0.8, 0.4, 0.8))
    assert [(n, round(x, 6), round(y, 6)) for n, x, y in pads_at(p.shape, 1.0, 1.0, 90)] == [("1", 1.0, 1.5),
                                                                                             ("2", 1.0, 0.5)]


def test_block_moves():
    m = Move(10.0, 0.0, 90, (0.0, 0.0))
    assert move_fixed((1.0, 0.0, 0.0), m) == pytest.approx((10.0, -1.0, 90.0))
    assert move_rect((0.0, 0.0, 2.0, 1.0), m) == pytest.approx((10.0, -2.0, 11.0, 0.0))
    with pytest.raises(ValueError):
        Move(0.0, 0.0, 45, (0.0, 0.0))


def test_fixed_parts_come_from_config_locks_and_locked_copper():
    b = _board([_ic(locked=True), _cap(), _cap(ref="C2"), _cap(ref="C3")], copper_refs=["C3"])
    r = build_rules(b, PlacementSettings(fixed=("C2",)))
    assert r.fixed == frozenset({"U1", "C2", "C3"})
    with pytest.raises(ConfigError, match="placement.fixed"):
        build_rules(b, PlacementSettings(fixed=("C9",)))


def test_blocks_default_to_sheets_and_regions_from_reach():
    b = _board([_ic(block="pwr"), _cap(block="pwr"), _cap(ref="C2", block="mcu")])
    r = build_rules(b, PlacementSettings(block_reach_mm=5.0))
    assert dict(r.blocks) == {"pwr": ("U1", "C1"), "mcu": ("C2",)}
    assert r.region_of("C1") == pytest.approx((13.0, 8.0, 27.0, 22.0))
    assert r.region_of("C2") is None
    r = build_rules(b, PlacementSettings(blocks=MappingProxyType({"x": ("C1", "C2")}),
                                         regions=MappingProxyType({"x": (0.0, 0.0, 10.0, 10.0)})))
    assert r.block_of["C1"] == "x" and r.block_of["U1"] == "U1" and r.region_of("C2") == (0.0, 0.0, 10.0, 10.0)
    with pytest.raises(ConfigError, match="placement.regions.pwr"):
        build_rules(b, PlacementSettings(regions=MappingProxyType({"pwr2": (0.0, 0.0, 1.0, 1.0)}),
                                         blocks=None))


def test_rule_references_are_checked():
    b = _board([_ic(), _cap()])
    for s in (PlacementSettings(near=(MappingProxyType({"part": "C1", "pad": "U1.9", "max_mm": 1.0}),)),
              PlacementSettings(near=(MappingProxyType({"part": "C7", "pad": "U1.1", "max_mm": 1.0}),)),
              PlacementSettings(edge=(MappingProxyType({"part": "J1", "side": "left", "max_mm": 0.5}),))):
        with pytest.raises(ConfigError, match="placement"):
            build_rules(b, s)


def _kinds(board, settings, pos=None) -> set[tuple[str, str]]:
    rules = build_rules(board, settings)
    rep = check_placement(board, rules, pos or {r: (p.x, p.y, p.rot) for r, p in board.parts.items()})
    return {(v.kind, v.ref) for v in rep.violations}


def test_check_finds_overlap_outline_and_corridor():
    b = _board([_ic(), _cap(20.5, 15.0), _cap(-0.5, 5.0, ref="C2"), _cap(30.0, 5.0, ref="C3")])
    kinds = _kinds(b, PlacementSettings(corridors=((29.0, 4.0, 31.0, 6.0),)))
    assert {("overlap", "C1"), ("outline", "C2"), ("corridor", "C3")} <= kinds
    assert not {k for k in kinds if k[1] == "U1"}


def test_check_near_edge_and_keepout_under():
    b = _board([_ic(), _cap(16.0, 14.0), rect_part("J1", 3.0, 6.0, [("1", 0.0, 0.0, "SIG")], 1.6, 15.0, block="a"),
                rect_part("Y1", 3.0, 2.0, [("1", -1.0, 0.0, "X1"), ("2", 1.0, 0.0, "X2")], 30.0, 20.0, block="a"),
                _cap(30.0, 22.2, ref="C2")])
    near = MappingProxyType({"part": "C1", "pad": "U1.1", "max_mm": 2.0})
    edge = MappingProxyType({"part": "J1", "side": "left", "max_mm": 0.5})
    under = MappingProxyType({"part": "Y1", "margin_mm": 1.0})
    s = PlacementSettings(near=(near,), edge=(edge,), keepout_under=(under,))
    rules = build_rules(b, s)
    rep = check_placement(b, rules, {r: (p.x, p.y, p.rot) for r, p in b.parts.items()})
    assert rep.met == {"near": 1, "edge": 1, "keepout_under": 0}
    assert {(v.kind, v.ref) for v in rep.violations} == {("keepout_under", "C2")}
    far = {r: (p.x, p.y, p.rot) for r, p in b.parts.items()} | {"C1": (8.0, 8.0, 0.0), "J1": (5.0, 15.0, 0.0)}
    kinds = {(v.kind, v.ref) for v in check_placement(b, rules, far).violations}
    assert {("near", "C1"), ("edge", "J1")} <= kinds


def test_locked_copper_is_an_obstacle():
    track_f = Obstacle("track", ("F.Cu",), 5.0, 25.0, 15.0, 25.0, 0.1)
    track_b = Obstacle("track", ("B.Cu",), 5.0, 5.0, 15.0, 5.0, 0.1)
    via = Obstacle("via", ("F.Cu", "B.Cu"), 30.0, 25.0, 30.0, 25.0, 0.3)
    tht = rect_part("J2", 3.0, 3.0, [("1", 0.0, 0.0, "SIG")], 10.0, 5.0, tht=True, block="a")
    b = _board([_ic(), _cap(10.0, 25.0), _cap(10.0, 5.0, ref="C2"), tht, _cap(30.0, 25.0, ref="C3")],
               [track_f, track_b, via])
    kinds = _kinds(b, PlacementSettings())
    assert {("copper", "C1"), ("copper", "J2"), ("copper", "C3")} <= kinds
    assert ("copper", "C2") not in kinds
