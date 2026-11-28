"""kicad-pnr place BOARD: placement on a copy, report and picture (M3)."""
import os

from kicad_pnr.cli import main
from kicad_pnr.placement.io import read_place_board


def test_place_writes_board_report_and_png(tiny_board, capsys):
    toml = tiny_board[:-len(".kicad_pcb")] + ".pnr.toml"
    with open(toml, "a") as fh:
        fh.write('\n[placement]\n[[placement.near]]\npart = "C1"\npad = "U1.8"\nmax_mm = 3\n')
    assert main(["place", tiny_board]) == 0
    base = tiny_board[:-len(".kicad_pcb")]
    out = base + ".place.kicad_pcb"
    for path in (out, base + ".place.md", base + ".place.png"):
        assert os.path.exists(path), path
    report = open(base + ".place.md").read()
    assert "wire_mm" in report and "crossings" in report and "near: 1 met, 0 violated" in report
    before, after = read_place_board(tiny_board), read_place_board(out)
    assert after.parts["J1"].x == before.parts["J1"].x and after.parts["U1"].y == before.parts["U1"].y
    assert "placed" in capsys.readouterr().out
