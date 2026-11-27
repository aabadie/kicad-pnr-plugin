"""Zone fill with the custom rules, and the kicad-cli DRC."""
from kicad_pnr.kicad.drc import nets_of_unconnected, run_drc
from kicad_pnr.kicad.fill import fill_zones
from kicad_pnr.kicad.read import read_board


def test_tiny_drc(tiny_board, tmp_path):
    fill_zones(tiny_board)
    r = run_drc(tiny_board, str(tmp_path / "drc.json"))
    assert r.errors == ()
    assert nets_of_unconnected(r, read_board(tiny_board)) == {"SIG1", "SIG2", "SIG3", "SIG4", "/sub/SIG 5", "VCC", "GND"}
