"""Builds the tiny test board of kicad-pnr (plan Task 2) and checks it.

2 copper layers, 40 x 30 mm at (100, 100) mm. Locked: the headers J1 and J2, the ISO_A / ISO_B pair (routed J2 to R3)
and the VCC backbone (J1.1 to U1.8). Everything else is left unrouted; a GND zone covers B.Cu, with solid pad connections (with thermal
reliefs, an autorouted GND track on B.Cu can leave a THT pad's spokes on an isolated island). The net "/sub/SIG 5"
carries a sheet path and a space. The checks at the end run on a filled copy: no DRC error, the nets with unconnected
items are exactly the expected ones, every segment is at a multiple of 45 degrees.
Usage: python3 tests/data/make_tiny.py <out dir>   (writes tiny.kicad_pcb, .kicad_pro, .kicad_dru, .pnr.toml)
"""
import copy
import json
import math
import os
import subprocess
import sys
import tempfile

import pcbnew

FP_DIR: str = "/usr/share/kicad/footprints"
HERE: str = os.path.dirname(os.path.abspath(__file__))
X0, Y0, W, H = 100.0, 100.0, 40.0, 30.0
EXPECTED_UNCONNECTED: set[str] = {"SIG1", "SIG2", "SIG3", "SIG4", "/sub/SIG 5", "VCC", "GND"}

# ref: (library, footprint, x, y, orientation, locked, {pad number: net})
PARTS: dict[str, tuple[str, str, float, float, float, bool, dict[str, str]]] = {
    "J1": ("Connector_PinHeader_2.54mm", "PinHeader_1x04_P2.54mm_Vertical", 103.0, 104.0, 0.0, True,
           {"1": "VCC", "2": "SIG1", "3": "SIG2", "4": "GND"}),
    "J2": ("Connector_PinHeader_2.54mm", "PinHeader_1x02_P2.54mm_Vertical", 103.0, 122.0, 0.0, True,
           {"1": "ISO_A", "2": "ISO_B"}),
    "U1": ("Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm", 130.0, 112.0, 0.0, False,
           {"1": "SIG1", "2": "SIG2", "3": "SIG3", "4": "GND", "5": "SIG4", "6": "/sub/SIG 5", "8": "VCC"}),
    "R1": ("Resistor_SMD", "R_0603_1608Metric", 122.0, 106.0, 0.0, False, {"1": "VCC", "2": "SIG3"}),
    "R2": ("Resistor_SMD", "R_0603_1608Metric", 135.5, 118.0, 0.0, False, {"1": "SIG4", "2": "GND"}),
    "R3": ("Resistor_SMD", "R_0603_1608Metric", 110.0, 123.27, 0.0, False, {"1": "ISO_A", "2": "ISO_B"}),
    "R4": ("Resistor_SMD", "R_0603_1608Metric", 137.0, 112.6, 0.0, False, {"1": "/sub/SIG 5", "2": "GND"}),
    "C1": ("Capacitor_SMD", "C_0603_1608Metric", 134.0, 107.5, 0.0, False, {"1": "VCC", "2": "GND"}),
}

# net classes: name -> (track width, clearance, via diameter, via drill)
CLASSES: dict[str, tuple[float, float, float, float]] = {
    "Default": (0.2, 0.2, 0.6, 0.3), "POWER": (0.5, 0.2, 0.6, 0.3), "ISO": (0.3, 0.2, 0.6, 0.3),
}
PATTERNS: list[tuple[str, str]] = [("VCC", "POWER"), ("ISO_*", "ISO")]
DRU: str = ("(version 1)\n"
            "(rule \"isolation\"\n"
            "  (condition \"A.hasNetclass('ISO') && !B.hasNetclass('ISO')\")\n"
            "  (constraint clearance (min 1.0mm)))\n")
PNR_TOML: str = ("[run]\nattempts = 1\ntime_budget_min = 10\n\n"
                 "[critical.complete]\nnetclasses = [\"ISO\"]\nisolation_mm = 1.0\n"
                 "isolation_exempt_footprints = [\"J2\", \"R3\"]\n\n"
                 "[critical.backbone]\nnetclasses = [\"POWER\"]\n")


def mm(x: float, y: float) -> pcbnew.VECTOR2I:
    return pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))


def pad_xy(board: pcbnew.BOARD, ref: str, number: str) -> tuple[float, float]:
    pad = board.FindFootprintByReference(ref).FindPadByNumber(number)
    p = pad.GetPosition()
    return pcbnew.ToMM(p.x), pcbnew.ToMM(p.y)


def add_track(board: pcbnew.BOARD, nets: dict[str, pcbnew.NETINFO_ITEM], net: str, pts: list[tuple[float, float]],
              width: float) -> None:
    """Locked F.Cu polyline through pts. Every segment must be horizontal, vertical or diagonal."""
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        dx, dy = bx - ax, by - ay
        if not (abs(dx) < 1e-9 or abs(dy) < 1e-9 or abs(abs(dx) - abs(dy)) < 1e-9):
            raise ValueError(f"{net}: segment {ax, ay} -> {bx, by} is not at a multiple of 45 degrees")
        t = pcbnew.PCB_TRACK(board)
        t.SetStart(mm(ax, ay))
        t.SetEnd(mm(bx, by))
        t.SetWidth(pcbnew.FromMM(width))
        t.SetLayer(pcbnew.F_Cu)
        t.SetNet(nets[net])
        t.SetLocked(True)
        board.Add(t)


def build(path: str) -> None:
    board = pcbnew.BOARD()
    board.SetCopperLayerCount(2)
    names = sorted({n for part in PARTS.values() for n in part[6].values()})
    nets: dict[str, pcbnew.NETINFO_ITEM] = {}
    for name in names:
        nets[name] = pcbnew.NETINFO_ITEM(board, name)
        board.Add(nets[name])
    edge = pcbnew.PCB_SHAPE(board)
    edge.SetShape(pcbnew.SHAPE_T_RECT)
    edge.SetStart(mm(X0, Y0))
    edge.SetEnd(mm(X0 + W, Y0 + H))
    edge.SetLayer(pcbnew.Edge_Cuts)
    edge.SetWidth(pcbnew.FromMM(0.1))
    board.Add(edge)
    for ref, (lib, name, x, y, rot, locked, pads) in PARTS.items():
        fp = pcbnew.FootprintLoad(os.path.join(FP_DIR, lib + ".pretty"), name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref)
        fp.SetValue(name)
        fp.SetPosition(mm(x, y))
        fp.SetOrientationDegrees(rot)
        board.Add(fp)
        for pad in fp.Pads():
            if pad.GetNumber() in pads:
                pad.SetNet(nets[pads[pad.GetNumber()]])
        fp.SetLocked(locked)
    j2a, j2b = pad_xy(board, "J2", "1"), pad_xy(board, "J2", "2")
    r3a, r3b = pad_xy(board, "R3", "1"), pad_xy(board, "R3", "2")
    add_track(board, nets, "ISO_A", [j2a, (r3a[0] - abs(r3a[1] - j2a[1]), j2a[1]), r3a], 0.3)
    add_track(board, nets, "ISO_B", [j2b, (r3b[0] - abs(r3b[1] - j2b[1]), j2b[1]), r3b], 0.3)
    j1v, u1v = pad_xy(board, "J1", "1"), pad_xy(board, "U1", "8")
    add_track(board, nets, "VCC", [j1v, (u1v[0] - (u1v[1] - j1v[1]), j1v[1]), u1v], 0.5)
    zone = pcbnew.ZONE(board)
    zone.SetLayer(pcbnew.B_Cu)
    zone.SetNet(nets["GND"])
    zone.SetZoneName("GND_BOTTOM")
    zone.SetMinThickness(pcbnew.FromMM(0.2))
    zone.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    outline = zone.Outline()
    outline.NewOutline()
    for x, y in ((X0 + 0.5, Y0 + 0.5), (X0 + W - 0.5, Y0 + 0.5), (X0 + W - 0.5, Y0 + H - 0.5), (X0 + 0.5, Y0 + H - 0.5)):
        outline.Append(pcbnew.FromMM(x), pcbnew.FromMM(y))
    board.Add(zone)
    pcbnew.SaveBoard(path, board)


def write_project(out_dir: str) -> None:
    pro = json.load(open(os.path.join(HERE, "template.kicad_pro"), encoding="utf-8"))
    template = pro["net_settings"]["classes"][0]
    classes = []
    for i, (name, (track, clear, via_d, via_drill)) in enumerate(CLASSES.items()):
        c = copy.deepcopy(template)
        c.update({"name": name, "track_width": track, "clearance": clear, "via_diameter": via_d, "via_drill": via_drill,
                  "priority": 2147483647 if name == "Default" else i})
        classes.append(c)
    pro["net_settings"]["classes"] = classes
    pro["net_settings"]["netclass_patterns"] = [{"netclass": c, "pattern": p} for p, c in PATTERNS]
    pro["net_settings"]["netclass_assignments"] = None
    pro["meta"]["filename"] = "tiny.kicad_pro"
    with open(os.path.join(out_dir, "tiny.kicad_pro"), "w", encoding="utf-8") as fh:
        json.dump(pro, fh, indent=2)
    with open(os.path.join(out_dir, "tiny.kicad_dru"), "w", encoding="utf-8") as fh:
        fh.write(DRU)
    with open(os.path.join(out_dir, "tiny.pnr.toml"), "w", encoding="utf-8") as fh:
        fh.write(PNR_TOML)


def verify(out_dir: str) -> None:
    """Fills a copy with the custom rules, runs the kicad-cli DRC and checks errors, unconnected nets and angles."""
    tmp = tempfile.mkdtemp()
    for ext in (".kicad_pcb", ".kicad_pro", ".kicad_dru"):
        with open(os.path.join(out_dir, "tiny" + ext), "rb") as src, open(os.path.join(tmp, "tiny" + ext), "wb") as dst:
            dst.write(src.read())
    path = os.path.join(tmp, "tiny.kicad_pcb")
    board = pcbnew.LoadBoard(path)
    pcbnew.WriteDRCReport(board, os.path.join(tmp, "fill.rpt"), pcbnew.EDA_UNITS_MM, False)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(path, board)
    report = os.path.join(tmp, "drc.json")
    subprocess.run(["kicad-cli", "pcb", "drc", "--format", "json", "-o", report, path], capture_output=True, check=False)
    drc = json.load(open(report, encoding="utf-8"))
    errors = [v for v in drc["violations"] if v["severity"] == "error"]
    if errors:
        raise SystemExit("tiny board DRC errors: " + "; ".join(v["description"] for v in errors))
    net_of: dict[str, str] = {}
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            net_of[pad.m_Uuid.AsString()] = pad.GetNetname()
    for t in board.GetTracks():
        net_of[t.m_Uuid.AsString()] = t.GetNetname()
    for z in board.Zones():
        net_of[z.m_Uuid.AsString()] = z.GetNetname()
    unconnected = {net_of.get(i["uuid"], "?") for u in drc["unconnected_items"] for i in u["items"]}
    if unconnected != EXPECTED_UNCONNECTED:
        raise SystemExit(f"tiny board unconnected nets {sorted(unconnected)}, expected {sorted(EXPECTED_UNCONNECTED)}")
    for t in board.GetTracks():
        if t.Type() != pcbnew.PCB_TRACE_T:
            continue
        a, b = t.GetStart(), t.GetEnd()
        angle = math.degrees(math.atan2(b.y - a.y, b.x - a.x)) % 45.0
        if min(angle, 45.0 - angle) > 0.5:
            raise SystemExit(f"tiny board track of {t.GetNetname()} is off 45 degrees")


if __name__ == "__main__":
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    build(os.path.join(out, "tiny.kicad_pcb"))
    write_project(out)
    verify(out)
    print("tiny board OK", flush=True)
    os._exit(0)
