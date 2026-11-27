"""Reading a KiCad board into the plain board model."""
import os

import pytest

from kicad_pnr.kicad.files import ProjectFileError, project_file
from kicad_pnr.kicad.read import read_board


def test_read_tiny(tiny_board):
    m = read_board(tiny_board)
    assert {f.ref for f in m.footprints} == {"J1", "J2", "U1", "R1", "R2", "R3", "R4", "C1"}
    assert {f.ref for f in m.footprints if f.locked} == {"J1", "J2"}
    assert m.copper_layers == ("F.Cu", "B.Cu") and m.has_dru
    assert (m.net_class_of["ISO_A"], m.net_class_of["VCC"], m.net_class_of["SIG1"]) == ("ISO", "POWER", "Default")
    iso = [t for t in m.tracks if t.net in ("ISO_A", "ISO_B")]
    assert iso and all(t.locked for t in iso)
    assert any(z.net == "GND" and z.layers == ("B.Cu",) and not z.rule_area for z in m.zones)


def test_missing_project_file_is_a_clear_error(tiny_board):
    os.remove(project_file(tiny_board, ".kicad_pro"))
    with pytest.raises(ProjectFileError, match=r"tiny\.kicad_pro"):
        read_board(tiny_board)
