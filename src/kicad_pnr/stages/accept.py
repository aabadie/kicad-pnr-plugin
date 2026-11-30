"""Acceptance checks (design 6.10): a run is complete only when the result passes all of them.

- the KiCad DRC finds no error and no unconnected item (warnings are only reported);
- no straight segment is off a multiple of 45 degrees (a locked one is reported as drawn by the designer);
- every locked footprint, track, via and zone is unchanged (except the changes the cleanup reports);
- the copper of every complete critical net is unchanged.
Also reported, not judged: per net the length of track narrower than its class width (track width policy, 6.10), and
per backbone net the number of tracks and vias the tool added.
"""
import math
from collections.abc import Mapping
from dataclasses import dataclass

from kicad_pnr.geometry import diff_models, locked_signature, off45_tracks
from kicad_pnr.kicad.drc import DrcReport, DrcViolation
from kicad_pnr.model import BoardModel


@dataclass(frozen=True)
class Problem:
    kind: str
    message: str
    x: float | None = None
    y: float | None = None


@dataclass(frozen=True)
class AcceptReport:
    complete: bool
    problems: tuple[Problem, ...]
    narrow_mm_by_net: Mapping[str, float]
    backbone_additions: Mapping[str, int]


def _where(v: DrcViolation) -> tuple[float | None, float | None]:
    return (v.items[0].x, v.items[0].y) if v.items else (None, None)


def _net_copper(model: BoardModel, nets: frozenset[str]) -> tuple[tuple[object, ...], ...]:
    keys = [("t", t.net, t.layer, t.arc, round(t.x0, 4), round(t.y0, 4), round(t.x1, 4), round(t.y1, 4),
             round(t.width, 4)) for t in model.tracks if t.net in nets]
    keys += [("v", v.net, round(v.x, 4), round(v.y, 4), round(v.diameter, 4), round(v.drill, 4))
             for v in model.vias if v.net in nets]
    return tuple(sorted(keys, key=repr))


def accept(before: BoardModel, after: BoardModel, drc: DrcReport, complete_nets: frozenset[str],
           backbone_nets: frozenset[str], allowed_locked: frozenset[tuple[object, ...]] = frozenset()) -> AcceptReport:
    """Judges the result `after` of a run on the input `before`, with drc the DRC of the filled result.
    allowed_locked: locked item keys that the cleanup changed on purpose (overhang trim, routing.smooth_locked)."""
    problems: list[Problem] = []
    for v in drc.errors:
        problems.append(Problem("drc_error", f"{v.type}: {v.description}", *_where(v)))
    for v in drc.unconnected:
        names = " / ".join(i.description for i in v.items)
        problems.append(Problem("unconnected", f"missing connection: {names}", *_where(v)))
    for t in off45_tracks(after):
        who = "locked, drawn by the designer: left untouched" if t.locked else "drawn by the tool"
        problems.append(Problem("off45", f"track of {t.net} on {t.layer} is not at a multiple of 45 degrees ({who})",
                                t.x0, t.y0))
    changed = len((set(locked_signature(before)) ^ set(locked_signature(after))) - allowed_locked)
    if changed:
        problems.append(Problem("locked_changed", f"locked items differ between the input and the result "
                                                  f"({changed} item key(s) added or missing)"))
    for net in sorted(complete_nets):
        if _net_copper(before, frozenset({net})) != _net_copper(after, frozenset({net})):
            problems.append(Problem("complete_net_changed", f"complete net {net}: its copper changed"))
    narrow: dict[str, float] = {}
    for t in after.tracks:
        cls = after.net_classes.get(after.net_class_of.get(t.net, "Default"))
        if t.arc or cls is None or t.width >= cls.track_width - 1e-6:
            continue
        narrow[t.net] = narrow.get(t.net, 0.0) + math.hypot(t.x1 - t.x0, t.y1 - t.y0)
    changes, _ = diff_models(before, after)
    added: dict[str, int] = {}
    for item in list(changes.tracks) + list(changes.vias):
        if item.net in backbone_nets:
            added[item.net] = added.get(item.net, 0) + 1
    return AcceptReport(not problems, tuple(problems), narrow, added)
