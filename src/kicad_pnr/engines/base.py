"""What every routing engine takes and returns (design 6.8)."""
from dataclasses import dataclass
from typing import Protocol

from kicad_pnr.config import PnrConfig
from kicad_pnr.engines import ENGINE_NAMES
from kicad_pnr.model import Box, BoardModel, ChangeSet


@dataclass(frozen=True)
class RouteJob:
    board_path: str
    model: BoardModel
    config: PnrConfig
    work_dir: str
    window: Box | None
    seed: int
    deadline: float


@dataclass(frozen=True)
class EngineResult:
    changes: ChangeSet
    seconds: float
    log_paths: tuple[str, ...]
    notes: tuple[str, ...]


class Engine(Protocol):
    name: str

    def route(self, job: RouteJob) -> EngineResult:
        """Routes the board of job (the whole board when job.window is None) and returns the change set to apply to
        job.board_path. Never raises for an engine that cannot run: the reason goes into the notes."""
        ...


def make_engine(name: str) -> Engine:
    """The engine called name in run.engines."""
    if name == "freerouting":
        from kicad_pnr.engines.freerouting import FreeroutingEngine

        return FreeroutingEngine()
    if name == "pathfinder":
        from kicad_pnr.engines.pathfinder import PathfinderEngine

        return PathfinderEngine()
    if name == "exact":
        from kicad_pnr.engines.exact import ExactEngine

        return ExactEngine()
    raise ValueError(f"unknown engine {name!r} (known: {', '.join(ENGINE_NAMES)})")
