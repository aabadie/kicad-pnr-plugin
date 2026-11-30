"""Exact repair solver: multi-commodity 0/1 flow on a window grid (scipy HiGHS)."""
import numpy as np

from helpers import make_model
from kicad_pnr.config import PnrConfig, RoutingSettings, RunSettings, CriticalSettings, PlacementSettings
from kicad_pnr.engines.exact import exact_route
from kicad_pnr.engines.gridflow import Shape, distance
from kicad_pnr.model import Box, PadInfo


def pad(uuid: str, net: str, x: float, y: float, w: float = 0.6, h: float = 0.6,
        layers: tuple[str, ...] = ("F.Cu",)) -> PadInfo:
    return PadInfo(uuid, "U", uuid, net, x, y, Box(x - w / 2, y - h / 2, x + w / 2, y + h / 2), True, layers)


CONFIG = PnrConfig(RunSettings(), RoutingSettings(), CriticalSettings(), PlacementSettings(), None)


def _clearance_ok(model, changes, clr: float) -> bool:
    """Every new track keeps clr from the copper of other nets (pads of the model and the other new tracks)."""
    shapes = [Shape(p.net, frozenset({0}), box=p.box) for p in model.pads if "F.Cu" in p.layers]
    shapes += [Shape(p.net, frozenset({1}), box=p.box) for p in model.pads if "B.Cu" in p.layers]
    new = [(t, Shape(t.net, frozenset({0 if t.layer == "F.Cu" else 1}), seg=(t.x0, t.y0, t.x1, t.y1),
                     half=t.width / 2)) for t in changes.tracks]
    shapes += [Shape(v.net, frozenset({0, 1}), seg=(v.x, v.y, v.x, v.y), half=v.diameter / 2) for v in changes.vias]
    for t, me in new:
        ts = np.linspace(0, 1, 21)
        xs, ys = t.x0 + ts * (t.x1 - t.x0), t.y0 + ts * (t.y1 - t.y0)
        for s in shapes + [o for _, o in new]:
            if s.net != t.net and s.layers & me.layers and np.min(distance(s, xs, ys)) < clr + t.width / 2 - 1e-6:
                return False
    return True


def test_two_crossing_connections_use_a_via():
    pads = (pad("a1", "A", 12.0, 15.0), pad("a2", "A", 18.0, 15.0), pad("b1", "B", 15.0, 12.0),
            pad("b2", "B", 15.0, 18.0))
    model = make_model(pads=pads)
    res = exact_route(model, CONFIG, Box(12.0, 12.0, 18.0, 18.0), max_connections=12, time_limit_s=30.0)
    assert res.connections == 2 and res.routed == 2
    assert len(res.changes.vias) >= 1
    assert {t.net for t in res.changes.tracks} == {"A", "B"}
    assert _clearance_ok(model, res.changes, 0.2)


def test_infeasible_window_returns_no_change():
    wall = tuple(pad(f"w{k}", "W", 15.0, 10.0 + 0.5 * k, layers=("F.Cu", "B.Cu")) for k in range(21))
    pads = (pad("a1", "A", 11.0, 15.0), pad("a2", "A", 19.0, 15.0)) + wall
    res = exact_route(make_model(pads=pads), CONFIG, Box(10.0, 10.0, 20.0, 20.0), max_connections=12,
                      time_limit_s=30.0)
    assert res.connections == 1 and res.routed == 0
    assert res.changes.is_empty()


def test_too_many_connections_are_left_alone():
    pads = tuple(pad(f"{n}{k}", f"N{n}", 11.0 + k * 8.0, 11.0 + n * 0.9) for n in range(5) for k in range(2))
    res = exact_route(make_model(pads=pads), CONFIG, Box(10.0, 10.0, 20.0, 20.0), max_connections=4,
                      time_limit_s=30.0)
    assert res.connections == 5 and res.changes.is_empty()
