"""Pin-level cost and the orientation optimiser on synthetic parts (M3 task 3)."""
import itertools
from types import MappingProxyType

from kicad_pnr.config import PlacementSettings
from kicad_pnr.placement.constraints import build_rules, check_placement
from kicad_pnr.placement.cost import CostModel, crossings, ratsnest
from kicad_pnr.placement.model import PlaceBoard, rect_part
from kicad_pnr.placement.orient import optimise_cluster, optimise_orientation


def _board(parts) -> PlaceBoard:
    return PlaceBoard("", (0.0, 0.0, 40.0, 30.0), {p.ref: p for p in parts}, (), ("GND",), frozenset())


def _pos(b):
    return {r: (p.x, p.y, p.rot) for r, p in b.parts.items()}


def _ic(pads):
    return rect_part("U1", 4.0, 6.0, pads, 20.0, 15.0, locked=True)


def _two(ref, a, b, x, y, rot=0.0):
    return rect_part(ref, 1.6, 0.8, [("1", -0.5, 0.0, a), ("2", 0.5, 0.0, b)], x, y, rot)


def test_crossing_count():
    edges = [("a", 0.0, 0.0, 2.0, 2.0), ("b", 0.0, 2.0, 2.0, 0.0), ("c", 3.0, 0.0, 3.0, 2.0), ("d", 2.0, 2.0, 4.0, 2.0)]
    assert crossings(edges) == 1


def test_decoupling_capacitor_turns_its_rail_pad_to_the_pin():
    ic = _ic([("1", -2.5, -2.0, "VCC"), ("2", -2.5, 2.0, "GND"), ("3", 2.5, 0.0, "SIG")])
    cap = _two("C1", "VCC", "GND", 16.0, 13.0, 0.0)  # pad 1 (VCC) away from the pin at x 17.5
    b = _board([ic, cap])
    rules = build_rules(b, PlacementSettings())
    model = CostModel(b, rules)
    before = model.terms(_pos(b))
    out = optimise_orientation(b, rules, _pos(b))
    assert out["C1"][2] == 180.0
    assert model.terms(out)["rules"] < before["rules"]
    assert check_placement(b, rules, out).ok


def test_series_resistor_turns_to_its_source():
    ic = _ic([("1", -2.5, 0.0, "SRC"), ("2", 2.5, 0.0, "GND")])
    j = rect_part("J1", 2.0, 2.0, [("1", 0.0, 0.0, "DST")], 5.0, 15.0, locked=True)
    r = rect_part("R1", 1.6, 0.8, [("1", -0.5, 0.0, "SRC"), ("2", 0.5, 0.0, "DST")], 15.0, 17.0, 90.0)
    b = _board([ic, j, r])
    rules = build_rules(b, PlacementSettings())
    out = optimise_orientation(b, rules, _pos(b))
    assert out["R1"][2] == 180.0  # SRC pad towards the IC pin on its right


def test_near_rule_sets_the_source_of_a_series_resistor():
    ic = _ic([("1", -2.5, -2.0, "A"), ("2", -2.5, 2.0, "B")])
    r = rect_part("R1", 1.6, 0.8, [("1", -0.5, 0.0, "A"), ("2", 0.5, 0.0, "B")], 15.0, 15.0, 0.0)
    b = _board([ic, r])
    near = MappingProxyType({"part": "R1", "pad": "U1.2", "max_mm": 5.0})
    rules = build_rules(b, PlacementSettings(near=(near,)))
    out = optimise_orientation(b, rules, _pos(b))
    assert out["R1"][2] == 270.0  # pad 2 (net B) towards U1.2 below-right: (0.5, 0) turned 270 -> (0, 0.5)


def test_crystal_pads_face_the_oscillator_pins():
    ic = _ic([("1", -2.5, -1.0, "XI"), ("2", -2.5, 1.0, "XO"), ("3", 2.5, 0.0, "GND")])
    y = rect_part("Y1", 2.5, 2.0, [("1", -1.0, 0.0, "XI"), ("2", 1.0, 0.0, "XO")], 14.0, 15.0, 0.0)
    b = _board([ic, y])
    rules = build_rules(b, PlacementSettings())
    out = optimise_orientation(b, rules, _pos(b))
    assert out["Y1"][2] == 270.0  # pad 1 up, towards XI


def test_orientation_removes_ratsnest_crossings():
    ic = _ic([("1", -2.5, -1.0, "N1"), ("2", -2.5, 1.0, "N2")])
    r1 = rect_part("R1", 1.6, 0.8, [("1", -0.5, 0.0, "N1"), ("2", 0.5, 0.0, "N2")], 14.0, 15.0, 90.0)
    b = _board([ic, r1])  # same wire length both ways up: only the crossing decides
    rules = build_rules(b, PlacementSettings())
    assert crossings(ratsnest(b, rules, _pos(b))) == 1
    out = optimise_orientation(b, rules, _pos(b))
    assert out["R1"][2] == 270.0 and crossings(ratsnest(b, rules, out)) == 0


def test_exact_cluster_matches_brute_force():
    ic = _ic([("1", -2.5, -2.0, "VCC"), ("2", -2.5, 0.0, "SIG"), ("3", -2.5, 2.0, "EN"), ("4", 2.5, 0.0, "GND")])
    c = _two("C1", "VCC", "GND", 15.5, 12.5, 0.0)
    r = _two("R1", "SIG", "OUT", 15.5, 15.0, 90.0)
    r2 = _two("R2", "EN", "GND", 15.5, 17.5, 180.0)
    j = rect_part("J1", 2.0, 2.0, [("1", 0.0, 0.0, "OUT")], 5.0, 15.0, locked=True)
    b = _board([ic, c, r, r2, j])
    rules = build_rules(b, PlacementSettings())
    model = CostModel(b, rules)
    start = _pos(b)
    out = optimise_cluster(b, rules, start, ["C1", "R1", "R2"], model)
    best = min(model.total(start | {k: (*start[k][:2], a) for k, a in zip(("C1", "R1", "R2"), rots)})
               for rots in itertools.product((0.0, 90.0, 180.0, 270.0), repeat=3))
    assert abs(model.total(out) - best) < 1e-9
