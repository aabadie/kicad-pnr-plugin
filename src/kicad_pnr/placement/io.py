"""Reads a board for placement and writes a placement back, through pcbnew in a child process."""
from collections.abc import Mapping
from types import MappingProxyType

from kicad_pnr.kicad.files import copy_board
from kicad_pnr.kicad.worker import run_in_kicad
from kicad_pnr.placement.model import Obstacle, Pad, Part, PlaceBoard, Pos, Shape

Rect = tuple[float, float, float, float]


def _mm(v: int) -> float:
    return round(v / 1e6, 6)


def _read_in_kicad(path: str) -> tuple[Rect, list[Part], list[Obstacle], list[str], list[str]]:
    import pcbnew

    board = pcbnew.LoadBoard(path)
    copper = [int(layer) for layer in board.GetEnabledLayers().CuStack()]
    names = {layer: board.GetLayerName(layer) for layer in copper}

    def cu(layer_set: object) -> tuple[str, ...]:
        return tuple(names[layer] for layer in copper if layer_set.Contains(layer))

    ends: dict[str, list[tuple[int, int]]] = {}
    obstacles: list[Obstacle] = []
    for t in board.GetTracks():
        if not t.IsLocked():
            continue
        if t.Type() == pcbnew.PCB_VIA_T:
            p = t.GetPosition()
            r = _mm(t.GetWidth(pcbnew.F_Cu)) / 2
            obstacles.append(Obstacle("via", tuple(names.values()), _mm(p.x), _mm(p.y), _mm(p.x), _mm(p.y), r))
            ends.setdefault(t.GetNetname(), []).append((p.x, p.y))
        else:
            a, b = t.GetStart(), t.GetEnd()
            obstacles.append(Obstacle("track", (board.GetLayerName(t.GetLayer()),), _mm(a.x), _mm(a.y), _mm(b.x),
                                      _mm(b.y), _mm(t.GetWidth()) / 2))
            ends.setdefault(t.GetNetname(), []).extend([(a.x, a.y), (b.x, b.y)])
    zone_nets: set[str] = set()
    for z in board.Zones():
        if z.GetIsRuleArea():
            if z.GetDoNotAllowFootprints():
                bb = z.GetBoundingBox()
                obstacles.append(Obstacle("area", cu(z.GetLayerSet()), _mm(bb.GetX()), _mm(bb.GetY()),
                                          _mm(bb.GetRight()), _mm(bb.GetBottom())))
        elif z.GetNetname():
            zone_nets.add(z.GetNetname())
    parts: list[Part] = []
    touched: list[str] = []
    for fp in board.GetFootprints():
        if not list(fp.Pads()):
            continue  # logos and drawings: nothing to place or route
        ref = fp.GetReference()
        pos = fp.GetPosition()
        rot = round(fp.GetOrientationDegrees(), 6) % 360
        for pad in fp.Pads():
            pts = ends.get(pad.GetNetname()) if pad.GetNetname() else None
            if pts and any(pad.HitTest(pcbnew.VECTOR2I(x, y)) for x, y in pts):
                touched.append(ref)
                break
        tht = any(p.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH) for p in fp.Pads())
        fp.SetOrientationDegrees(0)
        fp.BuildCourtyardCaches()
        box = None
        for layer in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
            poly = fp.GetCourtyard(layer)
            if poly.OutlineCount():
                bb = poly.BBox()
                box = (_mm(bb.GetX() - pos.x), _mm(bb.GetY() - pos.y), _mm(bb.GetRight() - pos.x),
                       _mm(bb.GetBottom() - pos.y))
                break
        if box is None:
            bb = fp.GetBoundingBox(False)
            box = (_mm(bb.GetX() - pos.x), _mm(bb.GetY() - pos.y), _mm(bb.GetRight() - pos.x),
                   _mm(bb.GetBottom() - pos.y))
        pads = tuple(Pad(p.GetNumber(), _mm(p.GetPosition().x - pos.x), _mm(p.GetPosition().y - pos.y),
                         p.GetNetname()) for p in fp.Pads() if p.GetNumber())
        path = fp.GetPath().AsString().strip("/").split("/")
        block = fp.GetSheetname() or (f"sheet-{path[0][:8]}" if len(path) > 1 else "root")
        parts.append(Part(ref, Shape(box, pads, tht), _mm(pos.x), _mm(pos.y), rot, fp.IsLocked(), block,
                          "bottom" if fp.IsFlipped() else "top"))
    bb = board.GetBoardEdgesBoundingBox()
    outline = (_mm(bb.GetX()), _mm(bb.GetY()), _mm(bb.GetRight()), _mm(bb.GetBottom()))
    return outline, parts, obstacles, sorted(zone_nets), touched


def read_place_board(path: str) -> PlaceBoard:
    """The placement view of a .kicad_pcb."""
    outline, parts, obstacles, zone_nets, touched = run_in_kicad(_read_in_kicad, path)
    return PlaceBoard(path, outline, MappingProxyType({p.ref: p for p in parts}), tuple(obstacles),
                      tuple(zone_nets), frozenset(touched))


def _write_in_kicad(path: str, pos: dict[str, Pos]) -> int:
    import pcbnew

    board = pcbnew.LoadBoard(path)
    n = 0
    for fp in board.GetFootprints():
        p = pos.get(fp.GetReference())
        if p is None:
            continue
        fp.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(p[0]), pcbnew.FromMM(p[1])))
        fp.SetOrientationDegrees(p[2])
        n += 1
    pcbnew.SaveBoard(path, board)
    return n


def write_placement(src: str, dst: str, pos: Mapping[str, Pos]) -> int:
    """Copies src to dst (with its project files) and moves the footprints of pos there. Returns how many moved."""
    copy_board(src, dst)
    return run_in_kicad(_write_in_kicad, dst, dict(pos))
