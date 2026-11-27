"""Check stage (design 6.6, stage 1): what is fixed, which critical nets are ready, what blocks a run.

Blocking problems stop the run before any routing; warnings go into the report. Critical nets come in two kinds
(design 2): "complete" nets are drawn entirely by hand and locked, "backbone" nets have their wide paths drawn and
locked by hand and get their remaining connections from the tool.
"""
import fnmatch
import os
from dataclasses import dataclass
from itertools import combinations

from kicad_pnr.config import PnrConfig
from kicad_pnr.engines import ENGINE_NAMES
from kicad_pnr.geometry import point_in_polygon
from kicad_pnr.kicad.drc import DrcReport, nets_of_unconnected
from kicad_pnr.kicad.files import project_file
from kicad_pnr.model import Box, BoardModel, ZoneInfo


@dataclass(frozen=True)
class CheckReport:
    blocking: tuple[str, ...]
    warnings: tuple[str, ...]
    complete_nets: frozenset[str]
    backbone_nets: frozenset[str]
    fixed_footprints: tuple[str, ...]


def _matches(net: str, cls: str, classes: tuple[str, ...], patterns: tuple[str, ...]) -> bool:
    return cls in classes or any(fnmatch.fnmatchcase(net, p) for p in patterns)


def critical_nets(model: BoardModel, config: PnrConfig) -> tuple[frozenset[str], frozenset[str]]:
    """(complete, backbone): a net is in a set when its class is listed in that set's netclasses or its name matches
    one of that set's net patterns."""
    c = config.critical
    complete = {n for n, cls in model.net_class_of.items()
                if _matches(n, cls, c.complete_netclasses, c.complete_nets)}
    backbone = {n for n, cls in model.net_class_of.items()
                if _matches(n, cls, c.backbone_netclasses, c.backbone_nets)}
    return frozenset(complete), frozenset(backbone)


def _inside(box: Box, x: float, y: float) -> bool:
    return box.x0 <= x <= box.x1 and box.y0 <= y <= box.y1


def _outline_box(z: ZoneInfo) -> Box:
    xs, ys = [p[0] for p in z.outline], [p[1] for p in z.outline]
    return Box(min(xs), min(ys), max(xs), max(ys))


def _overlap(a: ZoneInfo, b: ZoneInfo) -> bool:
    """Approximate outline overlap: bounding boxes meet and a vertex of one lies inside the other."""
    if not a.outline or not b.outline or not _outline_box(a).intersects(_outline_box(b)):
        return False
    return (any(point_in_polygon(x, y, b.outline) for x, y in a.outline)
            or any(point_in_polygon(x, y, a.outline) for x, y in b.outline))


def _fixed_footprints(model: BoardModel) -> tuple[str, ...]:
    """Locked footprints, and footprints with a pad touched by locked copper of its net (track end or via centre
    inside the pad box): moving them would break the locked copper."""
    fixed = {f.ref for f in model.footprints if f.locked}
    ends = [(t.net, t.x0, t.y0) for t in model.tracks if t.locked] + \
           [(t.net, t.x1, t.y1) for t in model.tracks if t.locked] + \
           [(v.net, v.x, v.y) for v in model.vias if v.locked]
    for pad in model.pads:
        if pad.net and any(net == pad.net and _inside(pad.box, x, y) for net, x, y in ends):
            fixed.add(pad.ref)
    return tuple(sorted(fixed))


def check(model: BoardModel, config: PnrConfig, drc: DrcReport) -> CheckReport:
    """Blocking problems and warnings of a board before routing (design 6.6). drc is the DRC of the filled input."""
    complete, backbone = critical_nets(model, config)
    blocking: list[str] = []
    warnings: list[str] = []
    unconnected = nets_of_unconnected(drc, model)
    for net in sorted(complete & unconnected):
        blocking.append(f"complete net {net}: unconnected items left (route it entirely by hand and lock it)")
    unlocked = {t.net for t in model.tracks if not t.locked} | {v.net for v in model.vias if not v.locked}
    for net in sorted(complete & unlocked):
        blocking.append(f"complete net {net}: unlocked tracks or vias (lock them)")
    backbone_copper = {t.net for t in model.tracks if t.locked} | {z.net for z in model.zones if not z.rule_area}
    for net in sorted(backbone - backbone_copper):
        blocking.append(f"backbone net {net}: no locked track and no zone (draw and lock its wide paths)")
    for net in sorted(complete & backbone):
        blocking.append(f"net {net} is both complete and backbone in the configuration")
    c = config.critical
    if c.isolation_mm is not None and not any(cls in c.complete_netclasses for cls in model.net_class_of.values()):
        blocking.append("critical.complete.isolation_mm is set but no net belongs to critical.complete.netclasses")
    for name in config.run.engines:
        if name not in ENGINE_NAMES:
            blocking.append(f"run.engines: unknown engine {name!r} (known: {', '.join(ENGINE_NAMES)})")

    pours = [z for z in model.zones if not z.rule_area]
    for a, b in combinations(pours, 2):
        shared = sorted(set(a.layers) & set(b.layers))
        if a.net != b.net and shared and _overlap(a, b):
            warnings.append(f"zones of {a.net} and {b.net} overlap on {', '.join(shared)}: Freerouting 2.6 warns "
                            f"about overlapping plane areas but still routes")
    for z in model.zones:
        if not (z.rule_area and z.no_tracks and z.outline):
            continue
        for pad in model.pads:
            if (pad.smd and pad.net and pad.net not in complete and set(pad.layers) & set(z.layers)
                    and point_in_polygon(pad.x, pad.y, z.outline)):
                warnings.append(f"keep-out {z.name or z.uuid} encloses the centre of pad {pad.ref}.{pad.number} "
                                f"({pad.net}): Freerouting 2.6 drops such a keep-out")
                break
    for f in model.footprints:
        if f.courtyard is None:
            warnings.append(f"footprint {f.ref} has no courtyard")
    if not model.has_dru:
        warnings.append("no .kicad_dru next to the board: no custom rules")
    else:
        with open(project_file(model.path, ".kicad_dru"), encoding="utf-8") as fh:
            rules = fh.read().count("(rule ")
        warnings.append(f"{rules} custom rule(s) in the .kicad_dru: only the DRC checks them, apart from "
                        f"critical.complete.isolation_mm")
    return CheckReport(tuple(blocking), tuple(warnings), complete, backbone, _fixed_footprints(model))
