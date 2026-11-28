"""The pipeline (design 6.4, 6.6, 6.11): check, preroute, route, repair, cleanup, fill, DRC, accept, report, output.

Every stage works on copies in the run folder <board>.pnr-runs/<timestamp>/; the input board is never modified, except
with in_place, and then only after a timestamped backup. Route and repair are skipped once the time budget has run
out; cleanup, fill, DRC, acceptance and report always run. Exit codes: 0 complete, 1 partial, 2 stopped (blocking
check, missing project file, or an error).
"""
import glob
import hashlib
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
import traceback
from collections.abc import Mapping
from dataclasses import dataclass, field

from kicad_pnr import __version__
from kicad_pnr.config import PnrConfig
from kicad_pnr.engines.base import RouteJob, make_engine
from kicad_pnr.engines.escape import escape_routes
from kicad_pnr.kicad.apply import apply_changes
from kicad_pnr.kicad.drc import DrcReport, run_drc
from kicad_pnr.kicad.files import board_base, copy_board, project_file, require_project
from kicad_pnr.kicad.fill import fill_zones
from kicad_pnr.kicad.planes import review_splits, strip_nets
from kicad_pnr.kicad.read import read_board
from kicad_pnr.model import BoardModel, ChangeSet
from kicad_pnr.stages.accept import AcceptReport, accept
from kicad_pnr.stages.check import CheckReport, check
from kicad_pnr.stages.cleanup import cleanup
from kicad_pnr.stages.repair import repair, windows_from_drc
from kicad_pnr.stages.report import render_box, write_report


@dataclass(frozen=True)
class RunSummary:
    board: str
    output: str | None
    run_dir: str
    exit_code: int
    check: CheckReport | None
    accept: AcceptReport | None
    stage_seconds: Mapping[str, float]
    before: Mapping[str, float]
    after: Mapping[str, float]
    engine_notes: tuple[str, ...]
    versions: Mapping[str, str]
    seed: int
    config: PnrConfig | None = None
    drc: Mapping[str, object] = field(default_factory=dict)
    error: str | None = None


def _metrics(model: BoardModel, drc: DrcReport) -> dict[str, float]:
    return {"unconnected": len(drc.unconnected), "errors": len(drc.errors), "vias": len(model.vias),
            "track_mm": round(sum(math.hypot(t.x1 - t.x0, t.y1 - t.y0) for t in model.tracks), 1)}


def _versions(config: PnrConfig) -> dict[str, str]:
    out = {"kicad_pnr": __version__, "python": sys.version.split()[0]}
    try:
        out["kicad_cli"] = subprocess.run(["kicad-cli", "--version"], capture_output=True, text=True,
                                          check=False).stdout.strip()
    except OSError:
        out["kicad_cli"] = "not found"
    if "freerouting" in config.run.engines:
        jar = os.path.expanduser(config.routing.freerouting_jar)
        out["freerouting_jar"] = jar
        if os.path.exists(jar):
            with open(jar, "rb") as fh:
                out["freerouting_sha256"] = hashlib.sha256(fh.read()).hexdigest()
    return out


def _lock_file(board_path: str) -> str:
    return os.path.join(os.path.dirname(os.path.abspath(board_path)), f"~{os.path.basename(board_path)}.lck")


def preroute_manual(report: CheckReport) -> ChangeSet:
    """The v1 pre-route stage (design 6.13): critical nets are routed by hand, so nothing is drawn here. The check
    stage has already asserted their state; the v2 constraint pre-router takes this slot."""
    return ChangeSet()


def check_board_file(board_path: str, config: PnrConfig) -> CheckReport:
    """Runs the check stage on a filled copy of a board (the board itself is not touched)."""
    require_project(board_path)
    tmp = tempfile.mkdtemp(prefix="pnr-check-")
    copy = os.path.join(tmp, os.path.basename(board_path))
    copy_board(board_path, copy)
    fill_zones(copy)
    drc = run_drc(copy, os.path.join(tmp, "drc.json"))
    return check(read_board(copy), config, drc)


def _parity_drc(result: str, input_board: str, out_json: str) -> DrcReport:
    """Final DRC with schematic parity: the result is copied under the input's name next to copies of the project's
    schematics and libraries, since kicad-cli finds the schematic by the board's name."""
    src_dir = os.path.dirname(os.path.abspath(input_board))
    tmp = tempfile.mkdtemp(prefix="pnr-parity-")
    board = os.path.join(tmp, os.path.basename(input_board))
    copy_board(result, board)
    for pattern in ("*.kicad_sch", "*.kicad_sym", "sym-lib-table", "fp-lib-table"):
        for f in glob.glob(os.path.join(src_dir, pattern)):
            shutil.copy(f, tmp)
    for d in glob.glob(os.path.join(src_dir, "*.pretty")):
        shutil.copytree(d, os.path.join(tmp, os.path.basename(d)))
    return run_drc(board, out_json, parity=True)


def _drc_summary(drc: DrcReport) -> dict[str, object]:
    by_type: dict[str, int] = {}
    for v in drc.errors:
        by_type[v.type] = by_type.get(v.type, 0) + 1
    return {"errors_by_type": by_type, "unconnected": len(drc.unconnected), "parity": drc.parity,
            "warnings": len(drc.warnings)}


def keeps_board(before: DrcReport, after: DrcReport) -> bool:
    """A split reroute is kept only when the DRC finds no more errors and no more unconnected items than before."""
    return len(after.errors) <= len(before.errors) and len(after.unconnected) <= len(before.unconnected)


def split_reroute(current: str, run_dir: str, model: BoardModel, config: PnrConfig, engines: tuple[str, ...],
                  work: str, deadline: float) -> tuple[str, tuple[str, ...]]:
    """routing.split_reroute, after the repair stage: the unlocked copper of the split-aware nets that cross a split
    away from every allowed crossing is removed (on a copy) and the repair engines route them again, split-aware,
    with the isolation and every other rule of the repair stage. The result is kept only when the DRC finds no more
    errors and no more unconnected items than on the board before (keeps_board); otherwise the board before is
    returned, so that the step never makes a board worse."""
    r = config.routing
    rev = review_splits(current, r.split_aware_nets, r.reference_layer, r.split_crossings, r.split_allow_mm)
    nets = sorted({c.net for c in rev.uncovered})
    if not nets:
        return current, (f"split reroute: {len(rev.crossings)} split crossing(s), all near an allowed crossing",)
    if time.monotonic() >= deadline:
        return current, ("split reroute skipped: no time left in the budget",)
    fill_zones(current)
    before = run_drc(current, os.path.join(run_dir, "02-split-before-drc.json"))
    stripped = os.path.join(run_dir, "02-split-strip.kicad_pcb")
    copy_board(current, stripped)
    removed = strip_nets(stripped, nets)
    fill_zones(stripped)
    out = os.path.join(run_dir, "02-split.kicad_pcb")
    rep = repair(stripped, out, read_board(stripped), config, engines, os.path.join(work, "split"), deadline)
    fill_zones(out)
    after = run_drc(out, os.path.join(run_dir, "02-split-drc.json"))
    head = (f"split reroute: {len(rev.uncovered)} of {len(rev.crossings)} split crossing(s) away from an allowed "
            f"crossing; {removed} item(s) of {len(nets)} net(s) removed and routed again")
    counts = (f"{len(after.errors)} error(s) and {len(after.unconnected)} unconnected item(s), against "
              f"{len(before.errors)} and {len(before.unconnected)} before")
    if keeps_board(before, after):
        return out, (head, *rep.notes, f"split reroute kept: {counts}")
    return current, (head, *rep.notes, f"split reroute reverted: {counts}")


def run_pipeline(board_path: str, config: PnrConfig, in_place: bool = False) -> RunSummary:
    """Runs the whole pipeline on a board and writes the report; see the module docstring."""
    start = time.monotonic()
    deadline = start + config.run.time_budget_min * 60.0
    versions = _versions(config)
    seconds: dict[str, float] = {}
    notes: list[str] = []
    empty: dict[str, float] = {}
    if in_place and os.path.exists(_lock_file(board_path)):
        return RunSummary(board_path, None, "", 2, None, None, seconds, empty, empty, (), versions, config.run.seed,
                          config, error=f"close the board in KiCad first: {_lock_file(board_path)} exists")
    stamp = time.strftime("%Y%m%d-%H%M%S")
    run_dir = f"{board_base(board_path)}.pnr-runs/{stamp}"
    n = 1
    while os.path.exists(run_dir):
        n += 1
        run_dir = f"{board_base(board_path)}.pnr-runs/{stamp}-{n}"
    os.makedirs(run_dir)
    work = os.path.join(run_dir, "work")
    check_rep: CheckReport | None = None
    before: dict[str, float] = {}
    try:
        require_project(board_path)
        t = time.monotonic()
        inp = os.path.join(run_dir, "00-input.kicad_pcb")
        copy_board(board_path, inp)
        fill_zones(inp)
        drc0 = run_drc(inp, os.path.join(run_dir, "00-input-drc.json"))
        model = read_board(inp)
        check_rep = check(model, config, drc0)
        before = _metrics(model, drc0)
        seconds["check"] = time.monotonic() - t
        if check_rep.blocking:
            summary = RunSummary(board_path, None, run_dir, 2, check_rep, None, seconds, before, empty, (), versions,
                                 config.run.seed, config, error="the check stage found blocking problems")
            write_report(summary)
            return summary
        preroute_manual(check_rep)
        notes.append("preroute: manual pre-routes (v1)")
        if config.escape.enabled and config.escape.parts:
            t = time.monotonic()
            esc = escape_routes(model, config)
            notes.extend(esc.notes)
            if not esc.changes.is_empty():
                escaped = os.path.join(run_dir, "00-escape.kicad_pcb")
                apply_changes(inp, escaped, esc.changes, lock=True)
                fill_zones(escaped)
                inp = escaped
                model = read_board(inp)
            seconds["escape"] = time.monotonic() - t
        engines = config.run.engines
        t = time.monotonic()
        current = os.path.join(run_dir, "01-route.kicad_pcb")
        if time.monotonic() < deadline:
            res = make_engine(engines[0]).route(RouteJob(inp, model, config, work, None, config.run.seed, deadline))
            notes.extend(res.notes)
            apply_changes(inp, current, res.changes)
        else:
            copy_board(inp, current)
            notes.append("route skipped: no time left in the budget")
        seconds["route"] = time.monotonic() - t
        if len(engines) > 1:
            t = time.monotonic()
            fill_zones(current)
            drc1 = run_drc(current, os.path.join(run_dir, "01-route-drc.json"))
            if (drc1.errors or drc1.unconnected) and time.monotonic() < deadline:
                repaired = os.path.join(run_dir, "02-repair.kicad_pcb")
                rep = repair(current, repaired, read_board(current), config, engines[1:], work, deadline)
                notes.extend(rep.notes)
                current = repaired
            elif drc1.errors or drc1.unconnected:
                notes.append("repair skipped: no time left in the budget")
            seconds["repair"] = time.monotonic() - t
            r = config.routing
            if r.split_reroute and r.split_aware_nets:
                t = time.monotonic()
                current, split_notes = split_reroute(current, run_dir, model, config, engines[1:], work, deadline)
                notes.extend(split_notes)
                seconds["split_reroute"] = time.monotonic() - t
        t = time.monotonic()
        cleaned = os.path.join(run_dir, "03-cleanup.kicad_pcb")
        copy_board(current, cleaned)
        report_cleanup = cleanup(cleaned, read_board(cleaned), config, work)
        notes.append(f"cleanup: {report_cleanup.merged} via(s) merged, {report_cleanup.removed} dangling item(s) "
                     f"removed, {report_cleanup.trimmed} trimmed, {report_cleanup.off45_fixed} off-45 segment(s) "
                     f"fixed, {report_cleanup.widened} segment(s) widened, {report_cleanup.narrowed_back} narrowed back "
                     f"(custom track width rule)")
        current = cleaned
        seconds["cleanup"] = time.monotonic() - t
        t = time.monotonic()
        fill_zones(current)
        final_json = os.path.join(run_dir, "04-final-drc.json")
        if os.path.exists(project_file(board_path, ".kicad_sch")):
            drc = _parity_drc(current, board_path, final_json)
        else:
            drc = run_drc(current, final_json)
            notes.append("final DRC without schematic parity: no schematic next to the board")
        after_model = read_board(current)
        acc = accept(model, after_model, drc, check_rep.complete_nets, check_rep.backbone_nets)
        seconds["drc_accept"] = time.monotonic() - t
        for i, box in enumerate(windows_from_drc(drc)[:20]):
            render_box(current, box, final_json, os.path.join(run_dir, f"problem-{i + 1}.png"))
        if in_place:
            backup = f"{board_path}.pnr-bak-{stamp}"
            shutil.copyfile(board_path, backup)
            shutil.copyfile(current, board_path)
            output = board_path
            notes.append(f"output written in place, backup {backup}")
        else:
            output = f"{board_base(board_path)}.pnr.kicad_pcb"
            copy_board(current, output)
        summary = RunSummary(board_path, output, run_dir, 0 if acc.complete else 1, check_rep, acc, seconds, before,
                             _metrics(after_model, drc), tuple(notes), versions, config.run.seed, config,
                             _drc_summary(drc))
    except Exception:
        summary = RunSummary(board_path, None, run_dir, 2, check_rep, None, seconds, before, empty, tuple(notes),
                             versions, config.run.seed, config, error=traceback.format_exc())
    write_report(summary)
    return summary
