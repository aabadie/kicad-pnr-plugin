"""Shared fixtures: copies of the test boards in tmp_path, the Freerouting and reference board availability markers."""
import os
import shutil

import pytest

DATA: str = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
JAR_2_6: str = os.path.expanduser("~/.local/share/kicad-pnr/freerouting-2.6.0.jar")
JAVA_25: str = "/usr/lib/jvm/java-25-openjdk-amd64/bin/java"

requires_freerouting = pytest.mark.skipif(not (os.path.exists(JAR_2_6) and os.path.exists(JAVA_25)),
                                          reason="needs Java 25 and the Freerouting 2.6.0 jar")

REFERENCE_BOARD: str = os.path.join(DATA, "reference", "reference.kicad_pcb")
requires_reference = pytest.mark.skipif(not os.path.exists(REFERENCE_BOARD),
                                        reason="needs the reference board (tests/data/reference, not published)")


def copy_set(folder: str, name: str, dst_dir: str) -> str:
    """Copies <name>.kicad_pcb, .kicad_pro, .kicad_dru and .pnr.toml from tests/data/<folder> into dst_dir and returns
    the path of the board copy."""
    for ext in (".kicad_pcb", ".kicad_pro", ".kicad_dru", ".pnr.toml"):
        src = os.path.join(DATA, folder, name + ext)
        if os.path.exists(src):
            shutil.copy(src, os.path.join(dst_dir, name + ext))
    return os.path.join(dst_dir, name + ".kicad_pcb")


@pytest.fixture
def tiny_board(tmp_path) -> str:
    return copy_set("tiny", "tiny", str(tmp_path))


@pytest.fixture
def reference_board(tmp_path) -> str:
    if not os.path.exists(REFERENCE_BOARD):
        pytest.skip("needs the reference board (tests/data/reference, not published)")
    return copy_set("reference", "reference", str(tmp_path))


@pytest.fixture
def tiny_config(tiny_board):
    from kicad_pnr.config import load_config

    return load_config(tiny_board)


@pytest.fixture
def tiny_job(tiny_board, tmp_path):
    import time

    from kicad_pnr.config import load_config
    from kicad_pnr.engines.base import RouteJob
    from kicad_pnr.kicad.read import read_board

    work = tmp_path / "work"
    work.mkdir()
    return RouteJob(tiny_board, read_board(tiny_board), load_config(tiny_board), str(work), None, 1,
                    time.monotonic() + 600)
