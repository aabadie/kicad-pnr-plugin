"""Escape routing of fine-pitch parts: min-cost flow from the pins to the edge of the escape region."""
from helpers import make_model
from test_exact import CONFIG, _clearance_ok, pad
import dataclasses

from kicad_pnr.config import EscapeSettings
from kicad_pnr.engines.escape import escape_routes
from kicad_pnr.model import Box, FootprintInfo, PadInfo, ZoneInfo


def qfn() -> tuple[tuple[PadInfo, ...], FootprintInfo]:
    """A QFN-like part at (50, 50): five 0.25 x 0.8 mm pads per side at a 0.5 mm pitch, an exposed GND pad, one
    GND pin on the left side; every other pin has its own net."""
    pads: list[PadInfo] = []
    k = 0
    for side in range(4):
        for n in range(5):
            o = -1.0 + 0.5 * n
            x, y, w, h = [(47.0, 50 + o, 0.8, 0.25), (53.0, 50 + o, 0.8, 0.25), (50 + o, 47.0, 0.25, 0.8),
                          (50 + o, 53.0, 0.25, 0.8)][side]
            net = "GND" if (side, n) == (0, 4) else f"S{k}"
            p = pad(f"p{k}", net, x, y, w, h)
            pads.append(dataclasses.replace(p, ref="U", number=str(k + 1)))
            k += 1
    pads.append(dataclasses.replace(pad("ep", "GND", 50.0, 50.0, 2.6, 2.6), ref="U", number="21"))
    far = [dataclasses.replace(pad(f"f{k}", f"S{k}", 70.0, 30.0 + k), ref="J") for k in range(20)]
    fp = FootprintInfo("u", "U", "QFN", 50.0, 50.0, 0.0, "top", False, Box(46.0, 46.0, 54.0, 54.0))
    return tuple(pads + far), fp


def gnd_plane() -> ZoneInfo:
    return ZoneInfo("z", "GND", "GND", ("B.Cu",), 0, False, False, False, False,
                    ((0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)), False)


def test_escape_of_a_qfn_like_part():
    pads, fp = qfn()
    model = make_model(pads=pads, footprints=(fp,), zones=(gnd_plane(),))
    cfg = dataclasses.replace(CONFIG, escape=EscapeSettings(enabled=True, parts=("U",), margin_mm=1.0))
    res = escape_routes(model, cfg)
    assert res.escaped["U"] == (21, 21)
    region = Box(45.0, 45.0, 55.0, 55.0)
    signal = {f"S{k}" for k in range(20) if k != 4}
    for net in signal:
        ends = [(t.x0, t.y0) for t in res.changes.tracks if t.net == net] + \
               [(t.x1, t.y1) for t in res.changes.tracks if t.net == net]
        assert any(abs(x - region.x0) < 0.26 or abs(x - region.x1) < 0.26 or abs(y - region.y0) < 0.26 or
                   abs(y - region.y1) < 0.26 for x, y in ends), net
    assert {v.net for v in res.changes.vias} >= {"GND"}
    assert _clearance_ok(model, res.changes, 0.2)


def test_escape_disabled_or_unknown_part_does_nothing():
    pads, fp = qfn()
    model = make_model(pads=pads, footprints=(fp,), zones=(gnd_plane(),))
    assert escape_routes(model, CONFIG).changes.is_empty()
    cfg = dataclasses.replace(CONFIG, escape=EscapeSettings(enabled=True, parts=("U99",)))
    res = escape_routes(model, cfg)
    assert res.changes.is_empty() and any("U99" in n for n in res.notes)


def test_escape_on_the_tiny_board(tiny_board, tmp_path):
    from kicad_pnr.config import load_config
    from kicad_pnr.kicad.apply import apply_changes
    from kicad_pnr.kicad.drc import run_drc
    from kicad_pnr.kicad.fill import fill_zones
    from kicad_pnr.kicad.read import read_board

    cfg = dataclasses.replace(load_config(tiny_board), escape=EscapeSettings(enabled=True, parts=("U1",)))
    res = escape_routes(read_board(tiny_board), cfg)
    n, of = res.escaped["U1"]
    assert of == 6 and n == of, res.notes
    out = str(tmp_path / "esc.kicad_pcb")
    apply_changes(tiny_board, out, res.changes, lock=True)
    fill_zones(out)
    drc = run_drc(out, str(tmp_path / "drc.json"))
    assert drc.errors == (), drc.errors
