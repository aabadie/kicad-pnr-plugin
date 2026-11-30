"""Repair stage (design 6.6, stage 5): the engines after the first one, on windows the tool computes itself.

A window is the box of an unconnected item pair or of a DRC error, grown by a margin; boxes merge while their union
stays within max_side_mm on both sides, so that one PathFinder run covers a cluster of problems but never a whole
board. No coordinate is ever given by hand.
"""
import os
import time
from dataclasses import dataclass

from kicad_pnr.config import PnrConfig
from kicad_pnr.engines.base import RouteJob, make_engine
from kicad_pnr.geometry import diff_models
from kicad_pnr.kicad.apply import apply_changes
from kicad_pnr.kicad.drc import DrcReport, DrcViolation, run_drc
from kicad_pnr.kicad.files import copy_board
from kicad_pnr.kicad.fill import fill_zones
from kicad_pnr.kicad.read import read_board
from kicad_pnr.kicad.worker import KicadStepError
from kicad_pnr.model import Box, BoardModel, ChangeSet


@dataclass(frozen=True)
class RepairResult:
    changes: ChangeSet
    windows: tuple[Box, ...]
    drc: DrcReport
    notes: tuple[str, ...]


def _box_of(v: DrcViolation, margin_mm: float) -> Box | None:
    if not v.items:
        return None
    xs, ys = [i.x for i in v.items], [i.y for i in v.items]
    return Box(min(xs), min(ys), max(xs), max(ys)).grow(margin_mm)


def windows_from_drc(report: DrcReport, margin_mm: float = 3.0, max_side_mm: float = 40.0) -> list[Box]:
    """Windows around the unconnected items and the DRC errors of a report, merged while the union of two boxes keeps
    both sides within max_side_mm. A single problem larger than that keeps its own box."""
    boxes = [b for v in report.unconnected + report.errors if (b := _box_of(v, margin_mm)) is not None]
    merged = True
    while merged:
        merged = False
        for i in range(len(boxes)):
            for j in range(i + 1, len(boxes)):
                u = boxes[i].union(boxes[j])
                if u.width <= max_side_mm and u.height <= max_side_mm:
                    boxes[i] = u
                    del boxes[j]
                    merged = True
                    break
            if merged:
                break
    return boxes


def _clip(b: Box, outline: Box) -> Box:
    return Box(max(b.x0, outline.x0), max(b.y0, outline.y0), min(b.x1, outline.x1), min(b.y1, outline.y1))


REPAIR_MARGINS_MM: tuple[float, ...] = (3.0, 8.0)


def strategies_for(engines: tuple[str, ...], config: PnrConfig) -> list[str]:
    """The engines run on each repair window: "pathfinder" in run.engines stands for the ordered list
    routing.repair_strategy; a name already listed is not run twice."""
    out: list[str] = []
    for name in engines:
        for n in (config.routing.repair_strategy if name == "pathfinder" else (name,)):
            if n not in out:
                out.append(n)
    return out


def repair(board_path: str, out_path: str, model: BoardModel, config: PnrConfig, engines: tuple[str, ...],
           work_dir: str, deadline: float, rounds: int = 2) -> RepairResult:
    """Copies board_path to out_path and runs each engine on each window there; up to `rounds` rounds, stopping once
    the board is clean or the deadline has passed. The windows are clipped to the board outline.

    Round r grows its windows by REPAIR_MARGINS_MM[r] (the last value repeats): a problem left by a small window is
    retried in a larger one, whose edge cuts the tracks crossing it farther from the crowded area, where a gridded
    engine can rejoin them.

    A window's result is kept only when it makes the board better: after it the DRC must find no more errors than
    before and fewer errors and unconnected items together. Otherwise the board goes back to its state before that
    window (an engine that does not converge, such as PathFinder in a crowded window, must not leave shorts behind).
    The change set returned is relative to `model` (the board at board_path)."""
    copy_board(board_path, out_path)
    fill_zones(out_path)
    os.makedirs(work_dir, exist_ok=True)
    drc = run_drc(out_path, os.path.join(work_dir, "repair-drc-0.json"))
    backup = os.path.join(work_dir, "repair-backup.kicad_pcb")
    used: list[Box] = []
    notes: list[str] = []
    for r in range(rounds):
        if not drc.errors and not drc.unconnected:
            break
        if time.monotonic() >= deadline:
            notes.append("repair stopped: no time left in the budget")
            break
        margin = REPAIR_MARGINS_MM[min(r, len(REPAIR_MARGINS_MM) - 1)]
        windows = [_clip(w, model.outline) for w in windows_from_drc(drc, margin_mm=margin)]
        notes.append(f"repair round {r + 1}: {len(windows)} window(s) with a {margin:g} mm margin for "
                     f"{len(drc.unconnected)} unconnected item(s) and {len(drc.errors)} DRC error(s)")
        for i, w in enumerate(windows):
            for name in strategies_for(engines, config):
                if time.monotonic() >= deadline:
                    break
                job = RouteJob(out_path, read_board(out_path), config, work_dir, w, config.run.seed, deadline)
                try:
                    res = make_engine(name).route(job)
                except KicadStepError as e:
                    notes.append(f"repair round {r + 1}, window {i + 1}, {name} failed, board left as it was: {e}")
                    continue
                notes.extend(res.notes)
                if res.changes.is_empty():
                    continue
                copy_board(out_path, backup)
                apply_changes(out_path, out_path, res.changes)
                fill_zones(out_path)
                trial = run_drc(out_path, os.path.join(work_dir, f"repair-r{r + 1}-w{i + 1}-{name}.json"))
                where = f"repair round {r + 1}, window {i + 1}, {name}"
                counts = (f"{len(trial.errors)} error(s) and {len(trial.unconnected)} unconnected item(s), against "
                          f"{len(drc.errors)} and {len(drc.unconnected)} before")
                worse = (len(trial.errors) > len(drc.errors) or
                         len(trial.errors) + len(trial.unconnected) >= len(drc.errors) + len(drc.unconnected))
                if worse:
                    copy_board(backup, out_path)
                    notes.append(f"{where}: reverted, {counts}")
                else:
                    drc = trial
                    notes.append(f"{where}: kept, {counts}")
            used.append(w)
    changes, missing = diff_models(model, read_board(out_path))
    if missing:
        notes.append(f"repair: {missing} locked item(s) of the input not found in the repaired board")
    return RepairResult(changes, tuple(used), drc, tuple(notes))
