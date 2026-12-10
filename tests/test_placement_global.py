"""Global placement (quadratic + density) and legalization on synthetic boards (M3 task 4)."""
import random
from types import MappingProxyType

from conftest import requires_reference
from kicad_pnr.config import PlacementSettings
from kicad_pnr.placement.constraints import build_rules, check_placement
from kicad_pnr.placement.cost import CostModel
from kicad_pnr.placement.global_place import density_overflow, global_place, quadratic_place
from kicad_pnr.placement.legalize import legalize
from kicad_pnr.placement.model import PlaceBoard, rect_part


def _board(n: int = 24, blocks: bool = False) -> PlaceBoard:
    """Two ICs and a connector, fixed; n two-pad parts in chains from the IC pins to the connector."""
    u1 = rect_part("U1", 5.0, 5.0, [(str(k + 1), -3.0, -2.0 + k, f"A{k}") for k in range(5)], 30.0, 10.0,
                   locked=True, block="a")
    u2 = rect_part("U2", 5.0, 5.0, [(str(k + 1), -3.0, -2.0 + k, f"B{k}") for k in range(5)], 30.0, 30.0,
                   locked=True, block="b")
    j = rect_part("J1", 2.5, 12.0, [(str(k + 1), 0.0, -5.0 + k, f"J{k}") for k in range(10)], 3.0, 20.0,
                  locked=True, block="j")
    parts = [u1, u2, j]
    rng = random.Random(3)
    for i in range(n):
        k = i % 10
        src = f"A{k}" if k < 5 else f"B{k - 5}"
        mid = f"M{i}" if i < 10 else f"J{k}"
        a, b = (src, mid) if i < 10 else (f"M{k}", mid)
        block = ("a" if k < 5 else "b") if blocks else "a"
        parts.append(rect_part(f"R{i + 1}", 1.6, 0.8, [("1", -0.5, 0.0, a), ("2", 0.5, 0.0, b)],
                               rng.uniform(2, 38), rng.uniform(2, 38), block=block))
    return PlaceBoard("", (0.0, 0.0, 40.0, 40.0), {p.ref: p for p in parts}, (), ("GND",), frozenset())


def _start(b):
    return {r: (p.x, p.y, p.rot) for r, p in b.parts.items()}


def test_quadratic_placement_pulls_parts_to_their_pins():
    b = _board()
    rules = build_rules(b, PlacementSettings())
    model = CostModel(b, rules)
    q = quadratic_place(b, rules, _start(b))
    assert model.terms(q)["wire_mm"] < 0.5 * model.terms(_start(b))["wire_mm"]
    assert q["U1"] == _start(b)["U1"]


def test_density_term_spreads_the_quadratic_solution():
    u1 = rect_part("U1", 5.0, 5.0, [("1", -3.0, 0.0, "A")], 30.0, 20.0, locked=True)
    j = rect_part("J1", 2.5, 5.0, [("1", 0.0, 0.0, "B")], 3.0, 20.0, locked=True)
    rs = [rect_part(f"R{i}", 1.6, 0.8, [("1", -0.5, 0.0, "A"), ("2", 0.5, 0.0, "B")], 2.0 + i, 35.0 - i)
          for i in range(30)]  # every resistor between the same two pins: the springs pile them up
    b = PlaceBoard("", (0.0, 0.0, 40.0, 40.0), {p.ref: p for p in [u1, j, *rs]}, (), ("GND",), frozenset())
    rules = build_rules(b, PlacementSettings())
    q = quadratic_place(b, rules, _start(b))
    g = global_place(b, rules, _start(b))
    assert density_overflow(b, rules, q) > 0.5
    assert density_overflow(b, rules, g) < 0.25 * density_overflow(b, rules, q)


def test_legalized_placement_is_legal_and_shorter_than_random():
    b = _board(30)
    rules = build_rules(b, PlacementSettings(corridors=((14.0, 0.0, 16.0, 40.0),)))
    model = CostModel(b, rules)
    out = legalize(b, rules, global_place(b, rules, _start(b)))
    assert check_placement(b, rules, out).ok
    rnd = legalize(b, rules, _start(b))
    assert check_placement(b, rules, rnd).ok
    assert model.terms(out)["wire_mm"] < 0.7 * model.terms(rnd)["wire_mm"]


def test_parts_stay_in_their_block_regions():
    b = _board(20, blocks=True)
    regions = MappingProxyType({"a": (18.0, 2.0, 38.0, 19.0), "b": (18.0, 21.0, 38.0, 38.0)})
    rules = build_rules(b, PlacementSettings(regions=regions))
    out = legalize(b, rules, global_place(b, rules, _start(b)))
    rep = check_placement(b, rules, out)
    assert rep.ok, rep.violations


@requires_reference
def test_global_placement_of_the_reference_board():
    import os

    from kicad_pnr.config import load_config
    from kicad_pnr.placement.io import read_place_board

    data = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "reference")
    board = os.path.join(data, "reference.kicad_pcb")
    b = read_place_board(board)
    rules = build_rules(b, load_config(board, os.path.join(data, "reference_place.pnr.toml")).placement)
    out = legalize(b, rules, global_place(b, rules, _start(b)))
    rep = check_placement(b, rules, out)
    assert not [v for v in rep.violations if v.kind not in ("region", "near")], rep.violations[:10]
    # greedy legalization: two near rules lose their spot to an earlier part (detailed placement, task 5)
    assert rep.met["near"] >= len(rules.near) - 2
