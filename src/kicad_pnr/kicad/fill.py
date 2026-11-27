"""Zone fill with the custom rules of the .kicad_dru applied (design 5, lesson L8).

pcbnew's ZONE_FILLER ignores the custom rules unless the board's DRC engine was initialised first, which
WriteDRCReport does: so the fill always writes a throw-away DRC report before filling.
"""
import os
import tempfile

from kicad_pnr.kicad.worker import run_in_kicad


def fill_board(board: object) -> None:
    """Fills every zone of a pcbnew BOARD already loaded in a KiCad child, with the custom rules applied."""
    import pcbnew

    report = os.path.join(tempfile.mkdtemp(prefix="pnr-fill-"), "fill.rpt")
    pcbnew.WriteDRCReport(board, report, pcbnew.EDA_UNITS_MM, False)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())


def _fill_in_kicad(path: str) -> None:
    import pcbnew

    board = pcbnew.LoadBoard(path)
    fill_board(board)
    pcbnew.SaveBoard(path, board)


def fill_zones(path: str) -> None:
    """Fills the zones of a board file in place."""
    run_in_kicad(_fill_in_kicad, path)
