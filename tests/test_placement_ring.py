"""Ring placer (the F7 place.py generalised): synthetic board, the tiny board and the F7 run 8 input."""
import os
from dataclasses import replace
from types import MappingProxyType

import pytest

from conftest import requires_f7
from kicad_pnr.config import PlacementSettings, load_config
from kicad_pnr.placement.constraints import build_rules, check_placement, near_distance
from kicad_pnr.placement.model import Obstacle, PlaceBoard, rect_part
from kicad_pnr.placement.ring import place_ring

DATA: str = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")


def _synthetic(obstacles=()) -> PlaceBoard:
    ic = rect_part("U1", 4.0, 4.0, [("1", -2.5, -1.0, "VCC"), ("2", -2.5, 1.0, "SIG"), ("3", 2.5, 0.0, "GND"),
                                    ("4", 2.5, 1.0, "OUT"), ("5", 0.0, -2.5, "EN")], 20.0, 15.0, locked=True)
    j = rect_part("J1", 2.0, 5.0, [("1", 0.0, -1.27, "OUT"), ("2", 0.0, 1.27, "GND")], 37.0, 15.0, locked=True)
    c = rect_part("C1", 1.6, 0.8, [("1", -0.5, 0.0, "VCC"), ("2", 0.5, 0.0, "GND")], 5.0, 5.0)
    r = rect_part("R1", 1.6, 0.8, [("1", -0.5, 0.0, "OUT"), ("2", 0.5, 0.0, "OUT2")], 5.0, 25.0)
    r2 = rect_part("R2", 1.6, 0.8, [("1", -0.5, 0.0, "EN"), ("2", 0.5, 0.0, "GND")], 35.0, 25.0)
    parts = [ic, j, c, r, r2]
    return PlaceBoard("", (0.0, 0.0, 40.0, 30.0), {p.ref: p for p in parts}, tuple(obstacles), ("GND",),
                      frozenset())


def _start(b: PlaceBoard):
    return {r: (p.x, p.y, p.rot) for r, p in b.parts.items()}


def test_ring_places_decap_at_its_pin_and_hinted_part_at_its_pad():
    b = _synthetic()
    near = MappingProxyType({"part": "R2", "pad": "U1.5", "max_mm": 2.0})
    rules = build_rules(b, PlacementSettings(near=(near,)))
    pos = place_ring(b, rules)
    rep = check_placement(b, rules, pos)
    assert rep.ok, rep.violations
    assert near_distance(b, pos, rules.near[0]) <= 2.0
    assert abs(pos["C1"][0] - 17.0) < 2.5 and abs(pos["C1"][1] - 14.0) < 2.5
    assert {r: pos[r] for r in ("U1", "J1")} == {r: _start(b)[r] for r in ("U1", "J1")}


def test_ring_keeps_parts_off_locked_tracks_and_corridors():
    track = Obstacle("track", ("F.Cu",), 14.0, 13.0, 14.0, 17.0, 0.15)
    b = _synthetic([track])
    rules = build_rules(b, PlacementSettings(corridors=((15.0, 10.0, 17.5, 20.0),)))
    pos = place_ring(b, rules)
    assert check_placement(b, rules, pos).ok


def _place_board(board: str, toml: str):
    from kicad_pnr.placement.io import read_place_board

    b = read_place_board(board)
    rules = build_rules(b, load_config(board, toml).placement)
    return b, rules, place_ring(b, rules)


def test_ring_places_the_tiny_board(tmp_path):
    toml = tmp_path / "t.pnr.toml"
    toml.write_text('[placement]\nmethod = "ring"\n[[placement.near]]\npart = "C1"\npad = "U1.8"\nmax_mm = 3\n'
                    '[[placement.near]]\npart = "R4"\npad = "U1.6"\nmax_mm = 3\n')
    b, rules, pos = _place_board(os.path.join(DATA, "tiny", "tiny.kicad_pcb"), str(toml))
    assert rules.fixed == frozenset({"J1", "J2", "U1", "R3"})
    rep = check_placement(b, rules, pos)
    assert rep.ok, rep.violations
    assert rep.met["near"] == 2


@requires_f7
def test_ring_places_the_f7_run8_input_with_the_f7_rules():
    board = os.path.join(DATA, "f7_run8", "f7.kicad_pcb")
    b, rules, pos = _place_board(board, os.path.join(DATA, "f7_run8", "f7_place.pnr.toml"))
    free = [r for r in b.parts if r not in rules.fixed]
    assert len(free) > 50
    rep = check_placement(b, rules, pos)
    assert not [v for v in rep.violations if v.kind != "region"], rep.violations[:10]
    assert rep.met["near"] == len(rules.near)
    # regions are soft: a near rule may pull a part out of its block (D11 to the latch U12 of another block); the
    # current F7 placement of this board breaks seven
    current = check_placement(b, rules, {r: (p.x, p.y, p.rot) for r, p in b.parts.items()})
    assert len(rep.violations) < len([v for v in current.violations if v.kind == "region"])
