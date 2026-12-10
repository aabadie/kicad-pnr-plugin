"""Freerouting engine (design 6.8): DSN out, Freerouting as a separate process, SES back in, change set by diff.

Freerouting is GPL-3.0 and is only ever run as a separate process. Version 2.x collects usage data unless told not
to: the command line always disables it, together with the GUI. Freerouting is not deterministic, so `attempts`
copies run in parallel and the best imported result wins on (unconnected items, DRC errors, vias, track length).
"""
import fnmatch
import json
import math
import os
import re
import shutil
import subprocess
import time

from kicad_pnr.config import PnrConfig
from kicad_pnr.engines.base import EngineResult, RouteJob
from kicad_pnr.geometry import diff_models
from kicad_pnr.kicad.drc import run_drc
from kicad_pnr.kicad.files import copy_board, project_file
from kicad_pnr.kicad.fill import fill_board, fill_zones
from kicad_pnr.kicad.keepouts import add_keepouts_to_board
from kicad_pnr.kicad.project import class_of, read_net_settings
from kicad_pnr.kicad.read import read_board
from kicad_pnr.kicad.worker import run_in_kicad
from kicad_pnr.model import BoardModel, ChangeSet
from kicad_pnr.stages.check import critical_nets

ISOLATION_MARGIN_MM: float = 0.5


def jar_version(jar_path: str) -> tuple[int, int, int]:
    """(major, minor, patch) from a jar named freerouting-X.Y.Z.jar; ValueError otherwise."""
    m = re.fullmatch(r"freerouting-(\d+)\.(\d+)\.(\d+)\.jar", os.path.basename(jar_path))
    if not m:
        raise ValueError(f"{jar_path}: expected a jar named freerouting-X.Y.Z.jar")
    return int(m.group(1)), int(m.group(2)), int(m.group(3))


def board_min_track_um(board_path: str) -> int | None:
    """The minimum track width of the board's project file rules, in micrometres (None when it has none)."""
    with open(project_file(board_path, ".kicad_pro"), encoding="utf-8") as fh:
        rules = json.load(fh).get("board", {}).get("design_settings", {}).get("rules", {})
    width = rules.get("min_track_width")
    return int(round(float(width) * 1000)) if width else None


def freerouting_command(config: PnrConfig, dsn: str, ses: str, threads: int, neck_um: int | None = None) -> list[str]:
    """The command line of one Freerouting run. 2.x: no GUI, no usage data, max_passes, the neck-down width (never
    below the board minimum track width: Freerouting necked to 0.075 mm on a board) and the optional job timeout and
    optimiser switch; 1.x: the old -mp flag."""
    jar = os.path.expanduser(config.routing.freerouting_jar)
    passes = config.routing.freerouting_passes
    if jar_version(jar)[0] >= 2:
        cmd = [config.routing.java, "-jar", jar, "--gui.enabled=false",
               "--usage_and_diagnostic_data.disable_analytics=true", "-de", dsn, "-do", ses,
               f"--router.autorouter.max_passes={passes}", "-mt", str(threads)]
        if neck_um is not None:
            cmd.append(f"--router.neck_width_um={neck_um}")
        minutes = config.routing.freerouting_timeout_min
        if minutes is not None:
            cmd.append(f"--router.job_timeout={minutes // 60:02d}:{minutes % 60:02d}:00")
        if not config.routing.freerouting_optimizer:
            cmd.append("--router.optimizer.enabled=false")
        return cmd
    return [config.routing.java, "-jar", jar, "-de", dsn, "-do", ses, "-mp", str(passes)]


def _prepare_in_kicad(path: str, dsn_path: str, keep_unlocked: bool, iso_nets: frozenset[str],
                      iso_mm: float | None, exempt_refs: tuple[str, ...]) -> tuple[str, ...]:
    """Runs in the KiCad child on a throw-away copy: outer pours out, pour-only rule areas out, isolation keep-outs in,
    fill, DSN export. From prototypes/route_dsn.py and prototypes/iso_keepout.py."""
    import pcbnew

    board = pcbnew.LoadBoard(path)
    # Delete, not Remove: a zone taken off with Remove is freed by its Python wrapper while pcbnew still refers to it,
    # which corrupts the SWIG objects returned afterwards (seen on the reference board: GetEnabledLayers lost its type)
    pours = rule_areas = 0
    for zone in list(board.Zones()):
        if zone.GetIsRuleArea():
            if not zone.GetDoNotAllowTracks() and not zone.GetDoNotAllowVias():
                board.Delete(zone)
                rule_areas += 1
        elif zone.GetLayer() in (pcbnew.F_Cu, pcbnew.B_Cu):
            board.Delete(zone)
            pours += 1
    locked = 0
    if keep_unlocked:
        for t in board.GetTracks():
            if not t.IsLocked():
                t.SetLocked(True)
                locked += 1
    areas = deleted = 0
    if iso_mm is not None and iso_nets:
        areas, deleted = add_keepouts_to_board(board, iso_nets, iso_mm, ISOLATION_MARGIN_MM, exempt_refs)
    fill_board(board)
    if not pcbnew.ExportSpecctraDSN(board, dsn_path):
        raise RuntimeError(f"DSN export failed for {path}")
    return (f"DSN: {pours} outer pour(s) and {rule_areas} pour-only rule area(s) left out, {locked} unlocked item(s) "
            f"protected, {areas} isolation keep-out(s), {deleted} item(s) inside them deleted",)


def _empty_pins(dsn_path: str, nets: frozenset[str]) -> int:
    """Empties the pin list of every net of `nets` in the DSN text, so that Freerouting leaves those nets alone."""
    with open(dsn_path, encoding="utf-8") as fh:
        text = fh.read()
    emptied = 0

    def repl(m: re.Match[str]) -> str:
        nonlocal emptied
        if m.group(1).strip('"') in nets:
            emptied += 1
            return f"(net {m.group(1)}\n      (pins)"
        return m.group(0)

    text = re.sub(r'\(net ("[^"]*"|\S+)\s*\(pins [^)]*\)', repl, text)
    with open(dsn_path, "w", encoding="utf-8") as fh:
        fh.write(text)
    return emptied


# Added to every clearance of the DSN (micrometres): Freerouting works on a micrometre grid and can end 1 um short of a
# rule (0.1489 mm against 0.15 mm on the reference board); the KiCad DRC is the reference.
DSN_CLEARANCE_MARGIN_UM: float = 5.0
_CLEARANCE = re.compile(r"\(clearance ([0-9.]+)")


def pad_dsn_clearances(text: str, margin_um: float) -> str:
    """Every "(clearance N" of a DSN text with N + margin_um."""
    return _CLEARANCE.sub(lambda m: f"(clearance {float(m.group(1)) + margin_um:g}", text)


def _dsn_token(name: str) -> str:
    return f'"{name}"' if re.search(r'[\s()"]', name) else name


def restrict_dsn_layers(text: str, layer_of_net: dict[str, str]) -> tuple[str, int]:
    """Moves every net of layer_of_net out of its DSN class into a copy of that class whose circuit uses only the given
    layer (Specctra use_layer), named <class>__<layer>; a class left without nets is dropped. Returns the new text and
    the number of nets moved."""
    out: list[str] = []
    moved = 0
    pos = 0
    for m in re.finditer(r"\(class ", text):
        if m.start() < pos:
            continue
        depth, i = 0, m.start()
        while True:
            ch = text[i]
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    break
            elif ch == '"':
                i = text.index('"', i + 1)
            i += 1
        end = i + 1
        body = text[m.end():i]
        # names end at the first parenthesis outside a quoted name ("unconnected-(J1-SBU1-PadA8)" is a name)
        first = next((t.start() for t in re.finditer(r'"[^"]*"|\(', body) if t.group(0) == "("), len(body))
        tokens = re.findall(r'"[^"]*"|[^\s"]+', body[:first])
        cls, names = tokens[0], [t.strip('"') for t in tokens[1:]]
        tail = body[first:]
        keep = [n for n in names if n not in layer_of_net]
        by_layer: dict[str, list[str]] = {}
        for n in names:
            if n in layer_of_net:
                by_layer.setdefault(layer_of_net[n], []).append(n)
        if not by_layer:
            continue
        blocks: list[str] = []
        if keep:
            blocks.append(f"(class {cls} " + " ".join(_dsn_token(n) for n in keep) + "\n      " + tail.lstrip() + ")")
        for layer, nets in by_layer.items():
            if "(circuit" in tail:
                new_tail = tail.replace("(circuit", f"(circuit\n        (use_layer {layer})", 1)
            else:
                new_tail = f"(circuit\n        (use_layer {layer})\n      )\n      " + tail.lstrip()
            blocks.append(f"(class {cls}__{layer} " + " ".join(_dsn_token(n) for n in nets) + "\n      "
                          + new_tail.lstrip() + ")")
            moved += len(nets)
        out.append(text[pos:m.start()])
        out.append("\n    ".join(blocks))
        pos = end
    out.append(text[pos:])
    return "".join(out), moved


def prepare_dsn(board_path: str, dsn_path: str, model: BoardModel, config: PnrConfig) -> tuple[str, ...]:
    """Writes the DSN of board_path for Freerouting. The board itself is not changed: a copy next to the DSN gets the
    autoroute widths in its project file, the isolation keep-outs and the other preparations. Returns notes."""
    src = os.path.join(os.path.dirname(os.path.abspath(dsn_path)), "dsn-source.kicad_pcb")
    copy_board(board_path, src)
    widths = config.routing.autoroute_width
    if widths:
        pro = project_file(src, ".kicad_pro")
        with open(pro, encoding="utf-8") as fh:
            data = json.load(fh)
        for c in data.get("net_settings", {}).get("classes", []):
            if c.get("name") in widths:
                c["track_width"] = widths[c["name"]]
        with open(pro, "w", encoding="utf-8") as fh:
            json.dump(data, fh, indent=2)
    complete, _ = critical_nets(model, config)
    c = config.critical
    iso_nets = frozenset(n for n in complete if model.net_class_of.get(n) in c.complete_netclasses)
    notes = run_in_kicad(_prepare_in_kicad, src, os.path.abspath(dsn_path), config.routing.keep_unlocked_copper,
                         iso_nets, c.isolation_mm, c.isolation_exempt_footprints)
    emptied = _empty_pins(dsn_path, complete)
    with open(dsn_path, encoding="utf-8") as fh:
        text = fh.read()
    layer_of_net = {n: layer for n in model.net_class_of for pat, layer in config.routing.net_layers.items()
                    if fnmatch.fnmatchcase(n, pat) and n not in complete}
    text, moved = restrict_dsn_layers(pad_dsn_clearances(text, DSN_CLEARANCE_MARGIN_UM), layer_of_net)
    with open(dsn_path, "w", encoding="utf-8") as fh:
        fh.write(text)
    return notes + (f"DSN: {emptied} complete net(s) left out of the routing",
                    f"DSN: clearances + {DSN_CLEARANCE_MARGIN_UM:g} um against Freerouting rounding",
                    f"DSN: {moved} net(s) restricted to one layer (routing.net_layers)")


def _fix_annular(board: object, via_sizes: dict[str, tuple[float, float]]) -> int:
    """Every via with an annular width below the board minimum keeps its routed diameter and gets the widest drill
    that leaves the minimum annular width; only when that drill would be below the board minimum drill does it take its
    net class via size. Freerouting 2.6 routes small vias on wide-class nets and the SES import gives them the class
    drill (annular width 0, design L9); growing them to the class diameter broke clearances on the reference board."""
    import pcbnew

    ds = board.GetDesignSettings()
    min_annular = ds.m_ViasMinAnnularWidth
    min_drill = ds.m_MinThroughDrill
    fixed = 0
    for t in board.GetTracks():
        if t.Type() != pcbnew.PCB_VIA_T:
            continue
        diameter = t.GetWidth(pcbnew.F_Cu)
        if (diameter - t.GetDrillValue()) // 2 >= min_annular:
            continue
        drill = diameter - 2 * min_annular
        if drill >= min_drill:
            t.SetDrill(drill)
        elif t.GetNetname() in via_sizes:
            d, h = via_sizes[t.GetNetname()]
            t.SetWidth(pcbnew.FromMM(d))
            t.SetDrill(pcbnew.FromMM(h))
        else:
            continue
        fixed += 1
    return fixed


def _fix_annular_in_kicad(path: str, via_sizes: dict[str, tuple[float, float]]) -> int:
    import pcbnew

    board = pcbnew.LoadBoard(path)
    fixed = _fix_annular(board, via_sizes)
    pcbnew.SaveBoard(path, board)
    return fixed


def fix_via_annular(path: str, via_sizes: dict[str, tuple[float, float]]) -> int:
    """_fix_annular on a board file, in a KiCad child. Returns the number of vias changed."""
    return run_in_kicad(_fix_annular_in_kicad, path, via_sizes)


def _import_in_kicad(path: str, ses_path: str, via_sizes: dict[str, tuple[float, float]]) -> int:
    """Runs in the KiCad child: SES import, then the vias without a minimum annular ring are fixed (_fix_annular)."""
    import pcbnew

    board = pcbnew.LoadBoard(path)
    if not pcbnew.ImportSpecctraSES(board, ses_path):
        raise RuntimeError(f"SES import failed: {ses_path}")
    fixed = _fix_annular(board, via_sizes)
    pcbnew.SaveBoard(path, board)
    return fixed


def import_session(board_path: str, ses_path: str, out_path: str) -> int:
    """Copies board_path to out_path and imports the Freerouting session there. Returns the number of vias fixed
    because their annular width was below the board minimum (_fix_annular)."""
    copy_board(board_path, out_path)
    classes, patterns = read_net_settings(project_file(board_path, ".kicad_pro"))
    nets = run_in_kicad(_net_names_in_kicad, board_path)
    sizes = {}
    for net in nets:
        cls = classes.get(class_of(net, patterns)) or classes.get("Default")
        if cls is not None:
            sizes[net] = (cls.via_diameter, cls.via_drill)
    return run_in_kicad(_import_in_kicad, out_path, ses_path, sizes)


def _fix_width_in_kicad(path: str) -> int:
    import pcbnew

    board = pcbnew.LoadBoard(path)
    minimum = board.GetDesignSettings().m_TrackMinWidth
    fixed = 0
    for t in board.GetTracks():
        if t.Type() != pcbnew.PCB_VIA_T and t.GetWidth() < minimum:
            t.SetWidth(minimum)
            fixed += 1
    pcbnew.SaveBoard(path, board)
    return fixed


def fix_below_minimum_width(path: str) -> int:
    """Gives the board minimum width to every track narrower than it, in place: Freerouting necks tracks down at some
    pins below the minimum (0.09 mm on a real board for a 0.1 mm minimum). Returns how many tracks were widened."""
    return run_in_kicad(_fix_width_in_kicad, path)


def _net_names_in_kicad(path: str) -> list[str]:
    import pcbnew

    board = pcbnew.LoadBoard(path)
    return [str(name) for name in board.GetNetsByName().keys() if str(name)]


def _track_length(model: BoardModel) -> float:
    return sum(math.hypot(t.x1 - t.x0, t.y1 - t.y0) for t in model.tracks)


class FreeroutingEngine:
    name: str = "freerouting"

    def route(self, job: RouteJob) -> EngineResult:
        start = time.monotonic()
        cfg = job.config
        jar = os.path.expanduser(cfg.routing.freerouting_jar)
        reason = ""
        if not os.path.exists(jar):
            reason = f"jar not found: {jar}"
        elif not (os.path.exists(cfg.routing.java) or shutil.which(cfg.routing.java)):
            reason = f"java not found: {cfg.routing.java}"
        else:
            try:
                jar_version(jar)
            except ValueError as e:
                reason = str(e)
        if not reason and time.monotonic() >= job.deadline:
            reason = "no time left in the budget"
        if reason:
            return EngineResult(ChangeSet(), time.monotonic() - start, (), (f"freerouting not run: {reason}",))
        work = os.path.abspath(os.path.join(job.work_dir, "freerouting"))
        os.makedirs(work, exist_ok=True)
        dsn = os.path.join(work, "board.dsn")
        notes = list(prepare_dsn(job.board_path, dsn, job.model, cfg))
        attempts = cfg.run.attempts
        threads = max(1, ((os.cpu_count() or 2) - 1) // attempts)
        neck = board_min_track_um(job.board_path)
        runs = []
        for i in range(attempts):
            ses = os.path.join(work, f"attempt{i}.ses")
            log = os.path.join(work, f"attempt{i}.log")
            with open(log, "w", encoding="utf-8") as fh:
                proc = subprocess.Popen(freerouting_command(cfg, dsn, ses, threads, neck), cwd=work, stdout=fh,
                                        stderr=subprocess.STDOUT)
            runs.append((proc, ses, log))
        while any(p.poll() is None for p, _, _ in runs):
            if time.monotonic() >= job.deadline:
                for p, _, _ in runs:
                    if p.poll() is None:
                        p.kill()
                notes.append("freerouting: the time budget ran out, unfinished attempts were killed")
                break
            time.sleep(1.0)
        for p, _, _ in runs:
            p.wait()
        best: tuple[tuple[float, ...], BoardModel, int] | None = None
        for i, (proc, ses, _) in enumerate(runs):
            if not (os.path.exists(ses) and os.path.getsize(ses) > 0):
                notes.append(f"freerouting attempt {i}: no session written (exit code {proc.returncode})")
                continue
            out = os.path.join(work, f"routed{i}.kicad_pcb")
            fixed = import_session(job.board_path, ses, out)
            widened = fix_below_minimum_width(out)
            fill_zones(out)
            drc = run_drc(out, os.path.join(work, f"routed{i}-drc.json"))
            routed = read_board(out)
            score = (len(drc.unconnected), len(drc.errors), len(routed.vias), _track_length(routed))
            notes.append(f"freerouting attempt {i}: {len(drc.unconnected)} unconnected, {len(drc.errors)} DRC errors, "
                         f"{len(routed.vias)} vias, {fixed} via(s) without annular ring fixed (drill narrowed, or class size), {widened} track(s) widened to the "
                         f"board minimum")
            if best is None or score < best[0]:
                best = (score, routed, i)
        logs = tuple(log for _, _, log in runs)
        if best is None:
            return EngineResult(ChangeSet(), time.monotonic() - start, logs, tuple(notes))
        changes, missing = diff_models(job.model, best[1])
        notes.append(f"freerouting: attempt {best[2]} kept; {missing} locked item(s) not found after the import "
                     f"(kept from the input)")
        return EngineResult(changes, time.monotonic() - start, logs, tuple(notes))
