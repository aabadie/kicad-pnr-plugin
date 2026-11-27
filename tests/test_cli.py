"""Command line: check and run, exit codes."""
import os

from helpers import unlock_net
from kicad_pnr.cli import main


def test_check_cli_exit_codes(tiny_board):
    assert main(["check", tiny_board]) == 0
    unlock_net(tiny_board, "ISO_A")
    assert main(["check", tiny_board]) == 2


def test_in_place_refuses_while_kicad_has_the_board_open(tiny_board):
    lock = os.path.join(os.path.dirname(tiny_board), "~tiny.kicad_pcb.lck")
    open(lock, "w").close()
    assert main(["run", tiny_board, "--in-place"]) == 2


def test_missing_project_file_stops_with_2(tiny_board):
    os.remove(tiny_board.replace(".kicad_pcb", ".kicad_pro"))
    assert main(["check", tiny_board]) == 2
    assert main(["run", tiny_board]) == 2


def test_a_relative_board_path_reaches_the_pipeline_as_an_absolute_path(tiny_board, monkeypatch):
    import kicad_pnr.cli as cli
    from kicad_pnr.pipeline import RunSummary

    seen: list[str] = []

    def fake_run(board: str, config, in_place: bool = False) -> RunSummary:
        seen.append(board)
        return RunSummary(board=board, output=None, run_dir="", exit_code=2, check=None, accept=None,
                          stage_seconds={}, before={}, after={}, engine_notes=(), versions={}, seed=1)

    monkeypatch.setattr(cli, "run_pipeline", fake_run)
    monkeypatch.chdir(os.path.dirname(os.path.dirname(tiny_board)))
    relative = os.path.relpath(tiny_board)
    cli.main(["run", relative])
    assert seen == [os.path.abspath(relative)]
