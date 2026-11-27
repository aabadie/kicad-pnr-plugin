"""Names and copies of a board file and of the project files that sit next to it."""
import os
import shutil


class ProjectFileError(FileNotFoundError):
    """The .kicad_pro of a board is missing: without it the net classes and design rules are unknown."""


def board_base(board_path: str) -> str:
    """The board path without its .kicad_pcb extension."""
    return board_path[:-len(".kicad_pcb")] if board_path.endswith(".kicad_pcb") else board_path


def project_file(board_path: str, ext: str) -> str:
    """The project file with extension ext (".kicad_pro", ".kicad_dru", ".kicad_sch") next to the board."""
    return board_base(board_path) + ext


def require_project(board_path: str) -> str:
    """The .kicad_pro next to the board, or ProjectFileError naming it."""
    pro = project_file(board_path, ".kicad_pro")
    if not os.path.exists(pro):
        raise ProjectFileError(f"{pro}: project file not found next to the board (net classes and rules live there)")
    return pro


def copy_board(src: str, dst: str) -> None:
    """Copies the .kicad_pcb, and the .kicad_pro and .kicad_dru when they exist, under dst's base name."""
    if os.path.abspath(src) == os.path.abspath(dst):
        return
    shutil.copyfile(src, dst)
    for ext in (".kicad_pro", ".kicad_dru"):
        if os.path.exists(project_file(src, ext)):
            shutil.copyfile(project_file(src, ext), project_file(dst, ext))
