"""Split reroute (routing.split_reroute), after the repair stage: the split-aware nets that cross a split of their
reference plane away from every allowed crossing are routed again one at a time, each in its own transaction.

Order: the net with the most uncovered crossings first (ties by name). For each net, on a copy of the board:
1. isolate: the unlocked tracks and vias of the net are removed and every other unlocked item is locked, so that the
   router moves this net only (PathFinder rips the unlocked copper of every net in its window);
2. windows: the DRC lists the missing connections of the net; their boxes, grown by the margin of the pass, merge as
   in the repair stage (windows_from_drc) and are clipped to the outline;
3. route: the repair strategies run on each window, split-aware, until one of them changes something; a KiCad child
   that fails or times out leaves the window as it was. The routing of a net has a time cap
   (routing.split_reroute_net_s, from its first window): no window starts after it or after the deadline of the run,
   and a job never gets a deadline past them (PathFinder still gives its KiCad child at least 60 s);
4. accept: the locks are taken off again, and the copy replaces the board only when the DRC finds no more errors
   and no more unconnected items than on the board (keeps_board), the uncovered crossings of the net went down and
   those of the board did not go up. Otherwise the board stays as it was before this net.

A second pass, with the larger margin of REPAIR_MARGINS_MM, retries the nets the first pass did not keep, while time
remains. The notes give, per net and pass, the crossings before and after, kept or reverted and the seconds, then a
total.
"""
import os
import re
import time
from dataclasses import dataclass

from kicad_pnr.config import PnrConfig
from kicad_pnr.engines.base import RouteJob, make_engine
from kicad_pnr.kicad.apply import apply_changes
from kicad_pnr.kicad.drc import DrcReport, run_drc
from kicad_pnr.kicad.files import copy_board
from kicad_pnr.kicad.fill import fill_zones
from kicad_pnr.kicad.planes import SplitReview, isolate_net, review_splits, unlock_items
from kicad_pnr.kicad.read import read_board
from kicad_pnr.kicad.worker import KicadStepError
from kicad_pnr.model import Box
from kicad_pnr.stages.repair import REPAIR_MARGINS_MM, strategies_for, windows_from_drc


def keeps_board(before: DrcReport, after: DrcReport) -> bool:
    """The DRC finds no more errors and no more unconnected items after than before."""
    return len(after.errors) <= len(before.errors) and len(after.unconnected) <= len(before.unconnected)


def uncovered_by_net(rev: SplitReview) -> dict[str, int]:
    out: dict[str, int] = {}
    for c in rev.uncovered:
        out[c.net] = out.get(c.net, 0) + 1
    return out


def split_order(counts: dict[str, int]) -> list[str]:
    """The nets to route again: most uncovered crossings first, then by name."""
    return sorted(counts, key=lambda n: (-counts[n], n))


def _slug(net: str) -> str:
    return re.sub(r"[^A-Za-z0-9_]+", "_", net).strip("_") or "net"


@dataclass(frozen=True)
class NetTrial:
    net: str
    pass_no: int
    before: int
    after: int | None
    kept: bool
    seconds: float
    why: str
    retry: bool = True


def _review(path: str, config: PnrConfig) -> dict[str, int]:
    r = config.routing
    return uncovered_by_net(review_splits(path, r.split_aware_nets, r.reference_layer, r.split_crossings,
                                          r.split_allow_mm))


def _net_windows(drc: DrcReport, net_items: frozenset[str], margin: float, outline: Box) -> list[Box]:
    own = tuple(v for v in drc.unconnected if any(i.uuid in net_items for i in v.items))
    mine = DrcReport((), (), own, 0, drc.json_path)
    return [Box(max(w.x0, outline.x0), max(w.y0, outline.y0), min(w.x1, outline.x1), min(w.y1, outline.y1))
            for w in windows_from_drc(mine, margin_mm=margin)]


def _try_net(board: str, net: str, pass_no: int, margin: float, drc: DrcReport, counts: dict[str, int],
             config: PnrConfig, engines: tuple[str, ...], folder: str, deadline: float,
             notes: list[str]) -> tuple[str, DrcReport, dict[str, int], NetTrial]:
    """One transaction; returns (candidate board or "", its DRC, its counts, the trial)."""
    start = time.monotonic()
    trial = os.path.join(folder, f"{_slug(net)}-p{pass_no}.kicad_pcb")
    copy_board(board, trial)
    iso = isolate_net(trial, net)
    fill_zones(trial)
    stripped = run_drc(trial, os.path.join(folder, f"{_slug(net)}-p{pass_no}-strip-drc.json"))
    model = read_board(trial)
    windows = _net_windows(stripped, iso.net_items, margin, model.outline)

    if not windows:
        return "", drc, counts, NetTrial(net, pass_no, counts[net], None, False, time.monotonic() - start,
                                         "no missing connection once its unlocked copper is removed", retry=False)
    net_deadline = min(deadline, time.monotonic() + config.routing.split_reroute_net_s)
    capped = False
    for i, w in enumerate(windows):
        if time.monotonic() >= net_deadline:
            capped = True
            break
        for name in strategies_for(engines, config):
            if time.monotonic() >= net_deadline:
                capped = True
                break
            job = RouteJob(trial, model, config, folder, w, config.run.seed, net_deadline)
            try:
                res = make_engine(name).route(job)
            except KicadStepError as e:
                notes.append(f"split reroute {net}, pass {pass_no}, window {i + 1}, {name} failed, skipped: {e}")
                continue
            notes.extend(f"split reroute {net}: {n}" for n in res.notes)
            if not res.changes.is_empty():
                apply_changes(trial, trial, res.changes)
                model = read_board(trial)
                break
    unlock_items(trial, iso.locked)
    fill_zones(trial)
    after = run_drc(trial, os.path.join(folder, f"{_slug(net)}-p{pass_no}-drc.json"))
    new = _review(trial, config)
    got = new.get(net, 0)
    cap = ", time cap reached" if capped else ""
    if not keeps_board(drc, after):
        why = (f"DRC worse: {len(after.errors)} error(s) and {len(after.unconnected)} unconnected item(s), against "
               f"{len(drc.errors)} and {len(drc.unconnected)}{cap}")
    elif got >= counts[net]:
        why = f"its uncovered crossings did not go down{cap}"
    elif sum(new.values()) > sum(counts.values()):
        why = f"the board's uncovered crossings went up, {sum(counts.values())} -> {sum(new.values())}{cap}"
    else:
        return trial, after, new, NetTrial(net, pass_no, counts[net], got, True, time.monotonic() - start,
                                           f"{iso.removed} item(s) removed, {len(windows)} window(s){cap}")
    return "", drc, counts, NetTrial(net, pass_no, counts[net], got, False, time.monotonic() - start, why)


def split_reroute(current: str, run_dir: str, config: PnrConfig, engines: tuple[str, ...], work: str,
                  deadline: float) -> tuple[str, tuple[str, ...]]:
    """See the module docstring. Returns the board to go on with (current when no net was kept) and the notes."""
    counts = _review(current, config)
    total0 = sum(counts.values())
    if not counts:
        return current, ("split reroute: no split crossing away from an allowed crossing",)
    if time.monotonic() >= deadline:
        return current, ("split reroute skipped: no time left in the budget",)
    start = time.monotonic()
    folder = os.path.join(work, "split")
    os.makedirs(folder, exist_ok=True)
    board = os.path.join(run_dir, "02-split.kicad_pcb")
    copy_board(current, board)
    fill_zones(board)
    drc = run_drc(board, os.path.join(run_dir, "02-split-before-drc.json"))
    drc0 = drc
    order = split_order(counts)
    notes = [f"split reroute: {total0} uncovered crossing(s) on {len(order)} net(s), one net at a time: "
             + ", ".join(f"{n} {counts[n]}" for n in order)]
    kept: list[str] = []
    todo = order
    for pass_no, margin in enumerate(REPAIR_MARGINS_MM, start=1):
        failed: list[str] = []
        for net in todo:
            if time.monotonic() >= deadline:
                notes.append(f"split reroute {net}, pass {pass_no}: not tried, no time left in the budget")
                failed.append(net)
                continue
            cand, cdrc, ccounts, t = _try_net(board, net, pass_no, margin, drc, counts, config, engines, folder,
                                              deadline, notes)
            after = "-" if t.after is None else str(t.after)
            notes.append(f"split reroute {net}, pass {pass_no} ({margin:g} mm): crossings {t.before} -> {after}, "
                         f"{'kept' if t.kept else 'reverted'}, {t.seconds:.0f} s; {t.why}")
            if t.kept:
                copy_board(cand, board)
                drc, counts = cdrc, ccounts
                kept.append(net)
            elif t.retry:
                failed.append(net)
        todo = failed
        if not todo or time.monotonic() >= deadline:
            break
    total = sum(counts.values())
    notes.append(f"split reroute total: uncovered crossings {total0} -> {total}, {len(kept)} of {len(order)} net(s) "
                 f"kept, DRC {len(drc.errors)} error(s) and {len(drc.unconnected)} unconnected item(s), against "
                 f"{len(drc0.errors)} and {len(drc0.unconnected)} before, {time.monotonic() - start:.0f} s")
    return (board if kept else current), tuple(notes)
