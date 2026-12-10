"""Freerouting engine: DSN preparation, command line, keep-outs, SES import."""
import re
from dataclasses import replace

import pytest

from conftest import requires_freerouting
from helpers import add_extra_zones
from kicad_pnr.config import load_config
from kicad_pnr.engines.freerouting import (FreeroutingEngine, fix_below_minimum_width, freerouting_command,
                                           jar_version, prepare_dsn)
from kicad_pnr.kicad.apply import apply_changes
from kicad_pnr.kicad.drc import run_drc
from kicad_pnr.kicad.fill import fill_zones
from kicad_pnr.kicad.keepouts import add_isolation_keepouts, remove_pnr_keepouts
from kicad_pnr.kicad.read import read_board


def test_jar_version_from_name():
    assert jar_version("/x/freerouting-2.6.0.jar") == (2, 6, 0)
    with pytest.raises(ValueError):
        jar_version("/x/router.jar")


def test_command_line_disables_analytics(tiny_config):
    cmd = freerouting_command(tiny_config, "a.dsn", "a.ses", 3)
    assert "--usage_and_diagnostic_data.disable_analytics=true" in cmd and "--gui.enabled=false" in cmd
    old = replace(tiny_config, routing=replace(tiny_config.routing, freerouting_jar="/x/freerouting-1.9.0.jar"))
    assert "-mp" in freerouting_command(old, "a.dsn", "a.ses", 3)


def test_command_line_stops_freerouting_early_when_asked(tiny_config):
    """A job timeout and no optimiser: Freerouting hands back its best board early and PathFinder finishes it."""
    default = freerouting_command(tiny_config, "a.dsn", "a.ses", 3)
    assert not [a for a in default if a.startswith("--router.job_timeout") or a.startswith("--router.optimizer")]
    early = replace(tiny_config, routing=replace(tiny_config.routing, freerouting_timeout_min=30,
                                                 freerouting_optimizer=False))
    cmd = freerouting_command(early, "a.dsn", "a.ses", 3)
    assert "--router.job_timeout=00:30:00" in cmd and "--router.optimizer.enabled=false" in cmd


def test_dsn_clearances_get_a_safety_margin():
    """Freerouting rounds to the micron and left 0.1489 mm against a 0.15 mm rule on the reference board: every clearance of the
    DSN grows by DSN_CLEARANCE_MARGIN_UM, the smd_smd ones included, and nothing else changes."""
    from kicad_pnr.engines.freerouting import DSN_CLEARANCE_MARGIN_UM, pad_dsn_clearances

    text = "(rule\n  (width 150)\n  (clearance 150)\n  (clearance 37.5 (type smd_smd))\n)\n(via V (clearance 200))"
    out = pad_dsn_clearances(text, DSN_CLEARANCE_MARGIN_UM)
    m = DSN_CLEARANCE_MARGIN_UM
    assert f"(clearance {150 + m:g})" in out and f"(clearance {37.5 + m:g} (type smd_smd))" in out
    assert f"(clearance {200 + m:g})" in out and "(width 150)" in out
    assert DSN_CLEARANCE_MARGIN_UM > 0


def test_a_via_without_annular_ring_keeps_its_routed_diameter(tiny_board, tmp_path):
    """Freerouting 2.6 routes small vias on wide-class nets; the SES import then gives them the class drill (annular 0).
    Growing them to the class diameter broke clearances on the reference board: the drill is narrowed instead, to the
    board minimum annular width, so the via keeps the diameter Freerouting checked."""
    from helpers import with_changes
    from kicad_pnr.engines.freerouting import fix_via_annular
    from kicad_pnr.model import NewVia

    p = with_changes(tiny_board, tmp_path, vias=[NewVia("VCC", 120.0, 120.0, 0.5, 0.5)])
    assert fix_via_annular(p, {"VCC": (1.0, 0.5)}) == 1
    v = [v for v in read_board(p).vias if v.net == "VCC" and not v.locked]
    assert len(v) == 1 and v[0].diameter == pytest.approx(0.5) and v[0].drill == pytest.approx(0.3)


def test_freerouting_never_necks_below_the_board_minimum_width(tiny_board, tiny_config):
    """Freerouting 2.6 necked a +3V3A track down to 0.075 mm on the reference board; widened to the 0.1 mm minimum it
    broke a clearance. The neck width is set to the board minimum track width of the project file."""
    from kicad_pnr.engines.freerouting import board_min_track_um

    assert board_min_track_um(tiny_board) == 100
    cmd = freerouting_command(tiny_config, "a.dsn", "a.ses", 3, neck_um=100)
    assert "--router.neck_width_um=100" in cmd
    old = replace(tiny_config, routing=replace(tiny_config.routing, freerouting_jar="/x/freerouting-1.9.0.jar"))
    assert not [a for a in freerouting_command(old, "a.dsn", "a.ses", 3, neck_um=100) if "neck" in a]


def test_dsn_protects_locked_copper_and_skips_complete_nets(tiny_board, tmp_path):
    dsn = str(tmp_path / "t.dsn")
    prepare_dsn(tiny_board, dsn, read_board(tiny_board), load_config(tiny_board))
    text = open(dsn).read()
    wire_types = re.findall(r"\(wire \(path [^)]*\)\(net [^)]*\)\(type (\w+)\)\)", text)
    assert wire_types and set(wire_types) <= {"fix", "protect"}
    assert re.search(r'\(net "?ISO_A"?\s*\(pins\s*\)', text)


def test_isolation_keepouts_on_both_layers(tiny_board):
    assert add_isolation_keepouts(tiny_board, frozenset({"ISO_A", "ISO_B"}), 1.0, 0.5, ("J2", "R3")) == 2
    assert remove_pnr_keepouts(tiny_board) == 2


def test_missing_jar_gives_empty_result(tiny_job):
    job = replace(tiny_job, config=replace(tiny_job.config, routing=replace(tiny_job.config.routing,
                                                                             freerouting_jar="/nope/freerouting-2.6.0.jar")))
    res = FreeroutingEngine().route(job)
    assert res.changes.is_empty() and any("freerouting not run" in n for n in res.notes)


@requires_freerouting
@pytest.mark.freerouting
def test_tiny_routes_completely(tiny_job, tmp_path):
    res = FreeroutingEngine().route(tiny_job)
    out = str(tmp_path / "routed.kicad_pcb")
    apply_changes(tiny_job.board_path, out, res.changes)
    fill_zones(out)
    r = run_drc(out, str(tmp_path / "drc.json"))
    assert r.errors == () and r.unconnected == ()


def test_dsn_net_layers_move_nets_to_a_single_layer_class():
    """Nets restricted to one layer leave their class for a copy of it that uses only that layer (Specctra use_layer):
    fast nets stay over the solid ground plane (reference board)."""
    from kicad_pnr.engines.freerouting import restrict_dsn_layers

    text = ("(network\n    (class kicad_default A \"/x/B C\" \"unconnected-(J1-SBU1-PadA8)\" D\n      (circuit\n        (use_via V)\n      )\n"
            "      (rule\n        (width 150)\n        (clearance 150)\n      )\n    )\n"
            "    (class HS E F\n      (rule\n        (width 200)\n      )\n    )\n)")
    out, moved = restrict_dsn_layers(text, {"/x/B C": "F.Cu", "E": "F.Cu", "F": "B.Cu"})
    assert moved == 3
    assert "(class kicad_default A \"unconnected-(J1-SBU1-PadA8)\" D" in out
    assert "(class HS\n" not in out and "(class HS " not in out
    assert "(class kicad_default__F.Cu \"/x/B C\"" in out and "(class HS__F.Cu E" in out and "(class HS__B.Cu F" in out
    block = out[out.index("(class kicad_default__F.Cu"):]
    block = block[:block.index("(class", 5)]
    assert "(use_layer F.Cu)" in block and "(use_via V)" in block and "(width 150)" in block


@requires_freerouting
@pytest.mark.freerouting
def test_freerouting_keeps_a_restricted_net_on_its_layer(tiny_job):
    """With a locked F.Cu wall across the tiny board, Freerouting crosses it on B.Cu (2 vias on SIG1 / SIG2 without the
    restriction, checked 2026-11-28); restricted to F.Cu, the SIG nets take the gap at the top instead."""
    from helpers import add_locked_wall
    from kicad_pnr.kicad.read import read_board as read

    add_locked_wall(tiny_job.board_path)
    tiny_job = replace(tiny_job, model=read(tiny_job.board_path))
    routing = replace(tiny_job.config.routing, net_layers={"SIG*": "F.Cu"})
    job = replace(tiny_job, config=replace(tiny_job.config, routing=routing))
    res = FreeroutingEngine().route(job)
    sig1 = [t for t in res.changes.tracks if t.net == "SIG1"]
    assert sig1 and {t.layer for t in res.changes.tracks if t.net.startswith("SIG")} == {"F.Cu"}
    assert not [v for v in res.changes.vias if v.net.startswith("SIG")]


def test_prepare_dsn_survives_removing_several_zones(tiny_board, tmp_path):
    add_extra_zones(tiny_board)
    notes = prepare_dsn(tiny_board, str(tmp_path / "z.dsn"), read_board(tiny_board), load_config(tiny_board))
    assert any("2 outer pour(s) and 2 pour-only rule area(s) left out" in n and "2 isolation keep-out(s)" in n
               for n in notes)


def test_tracks_below_the_minimum_width_are_widened(tiny_board, tmp_path):
    from helpers import with_changes
    from kicad_pnr.model import NewTrack

    p = with_changes(tiny_board, tmp_path, tracks=[NewTrack("SIG3", "F.Cu", 118.0, 110.0, 119.0, 110.0, 0.09)])
    assert fix_below_minimum_width(p) == 1
    assert min(t.width for t in read_board(p).tracks) == pytest.approx(0.1)
