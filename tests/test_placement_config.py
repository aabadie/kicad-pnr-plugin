"""[placement] keys of the board configuration (M3)."""
import pytest

from kicad_pnr.config import ConfigError, load_config

FULL = """[placement]
method = "ring"
fixed = ["J1"]
plane_nets = ["GND"]
part_gap_mm = 0.4
block_gap_mm = 1.0
margin_mm = 0.3
block_reach_mm = 6
corridors = [[0, 0, 5, 5], [10, 10, 12, 20]]
crossing_weight = 2.0
blocks = { power = ["U1", "C1"], mcu = ["U2"] }
regions = { power = [0, 0, 20, 20] }
[[placement.near]]
part = "C1"
pad = "U1.3"
max_mm = 2.5
[[placement.keepout_under]]
part = "Y1"
margin_mm = 0.5
[[placement.edge]]
part = "J1"
side = "left"
"""


def _cfg(tmp_path, text: str):
    (tmp_path / "b.pnr.toml").write_text(text)
    return load_config(str(tmp_path / "b.kicad_pcb"))


def test_defaults(tmp_path):
    p = load_config(str(tmp_path / "b.kicad_pcb")).placement
    assert p.method == "global" and p.fixed == () and p.near == () and p.blocks is None
    assert (p.part_gap_mm, p.block_gap_mm, p.margin_mm, p.block_reach_mm) == (0.5, 1.2, 0.4, None)
    assert p.plane_nets is None and p.corridors == () and dict(p.regions) == {}


def test_reads_every_key(tmp_path):
    p = _cfg(tmp_path, FULL).placement
    assert p.method == "ring" and p.fixed == ("J1",) and p.plane_nets == ("GND",)
    assert (p.part_gap_mm, p.block_gap_mm, p.margin_mm, p.block_reach_mm) == (0.4, 1.0, 0.3, 6.0)
    assert p.corridors == ((0.0, 0.0, 5.0, 5.0), (10.0, 10.0, 12.0, 20.0))
    assert dict(p.blocks) == {"power": ("U1", "C1"), "mcu": ("U2",)}
    assert dict(p.regions) == {"power": (0.0, 0.0, 20.0, 20.0)}
    assert (p.near[0]["part"], p.near[0]["pad"], p.near[0]["max_mm"]) == ("C1", "U1.3", 2.5)
    assert p.keepout_under[0]["part"] == "Y1" and p.keepout_under[0]["margin_mm"] == 0.5
    assert p.edge[0]["side"] == "left" and p.edge[0]["max_mm"] == 0.5
    assert p.crossing_weight == 2.0


@pytest.mark.parametrize("text, key", [
    ('[placement]\nmethod = "magic"\n', r"placement\.method"),
    ("[placement]\ncorridors = [[0, 0, 5]]\n", r"placement\.corridors"),
    ("[placement]\ncorridors = [[5, 0, 0, 5]]\n", r"placement\.corridors"),
    ('[placement]\nregions = { a = [0, 0, 1] }\n', r"placement\.regions\.a"),
    ('[placement]\nblocks = { b = ["U1"] }\nregions = { a = [0, 0, 1, 1] }\n', r"placement\.regions\.a: .*block"),
    ('[placement]\nblocks = { a = "U1" }\n', r"placement\.blocks\.a"),
    ('[[placement.near]]\npart = "C1"\npad = "U1"\nmax_mm = 1\n', r"placement\.near\[0\]\.pad"),
    ('[[placement.near]]\npart = "C1"\nmax_mm = 1\n', r"placement\.near\[0\]\.pad"),
    ('[[placement.edge]]\npart = "J1"\nside = "north"\n', r"placement\.edge\[0\]\.side"),
    ('[[placement.keepout_under]]\nref = "Y1"\n', r"placement\.keepout_under\[0\]\.ref"),
    ('[placement]\nwhatever = 1\n', r"placement\.whatever"),
])
def test_bad_values_raise(tmp_path, text, key):
    with pytest.raises(ConfigError, match=key):
        _cfg(tmp_path, text)
