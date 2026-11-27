"""read_board: a .kicad_pcb (and its .kicad_pro) into a BoardModel, through pcbnew in a child process."""
import os
from types import MappingProxyType

from kicad_pnr.kicad.files import project_file, require_project
from kicad_pnr.kicad.project import class_of, read_net_settings
from kicad_pnr.kicad.worker import run_in_kicad
from kicad_pnr.model import Box, BoardModel, FootprintInfo, PadInfo, TrackInfo, ViaInfo, ZoneInfo

Raw = tuple[Box, tuple[str, ...], float, tuple[FootprintInfo, ...], tuple[PadInfo, ...], tuple[TrackInfo, ...],
            tuple[ViaInfo, ...], tuple[ZoneInfo, ...]]


def _mm(v: int) -> float:
    return round(v / 1e6, 6)


def _box(b: object) -> Box:
    return Box(_mm(b.GetX()), _mm(b.GetY()), _mm(b.GetRight()), _mm(b.GetBottom()))


def _read_in_kicad(path: str) -> Raw:
    """Runs in the KiCad child: every item of the board as plain data."""
    import pcbnew

    board = pcbnew.LoadBoard(path)
    copper = [int(layer) for layer in board.GetEnabledLayers().CuStack()]
    names = {layer: board.GetLayerName(layer) for layer in copper}

    def cu_layers(layer_set: object) -> tuple[str, ...]:
        return tuple(names[layer] for layer in copper if layer_set.Contains(layer))

    footprints, pads = [], []
    for fp in board.GetFootprints():
        fp.BuildCourtyardCaches()
        court = None
        for layer in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
            poly = fp.GetCourtyard(layer)
            if poly.OutlineCount():
                court = _box(poly.BBox())
                break
        pos = fp.GetPosition()
        footprints.append(FootprintInfo(fp.m_Uuid.AsString(), fp.GetReference(), fp.GetValue(), _mm(pos.x), _mm(pos.y),
                                        round(fp.GetOrientationDegrees(), 6), "bottom" if fp.IsFlipped() else "top",
                                        fp.IsLocked(), court))
        for pad in fp.Pads():
            p = pad.GetPosition()
            pads.append(PadInfo(pad.m_Uuid.AsString(), fp.GetReference(), pad.GetNumber(), pad.GetNetname(), _mm(p.x),
                                _mm(p.y), _box(pad.GetBoundingBox()), pad.GetAttribute() == pcbnew.PAD_ATTRIB_SMD,
                                cu_layers(pad.GetLayerSet())))
    tracks, vias = [], []
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            p = t.GetPosition()
            vias.append(ViaInfo(t.m_Uuid.AsString(), t.GetNetname(), _mm(p.x), _mm(p.y), _mm(t.GetWidth(pcbnew.F_Cu)),
                                _mm(t.GetDrillValue()), t.IsLocked()))
        else:
            a, b = t.GetStart(), t.GetEnd()
            tracks.append(TrackInfo(t.m_Uuid.AsString(), t.GetNetname(), board.GetLayerName(t.GetLayer()), _mm(a.x),
                                    _mm(a.y), _mm(b.x), _mm(b.y), _mm(t.GetWidth()), t.IsLocked(),
                                    t.Type() == pcbnew.PCB_ARC_T))
    zones = []
    for z in board.Zones():
        ring = z.Outline().COutline(0) if z.Outline().OutlineCount() else None
        pts = tuple((_mm(ring.CPoint(i).x), _mm(ring.CPoint(i).y)) for i in range(ring.PointCount())) if ring else ()
        zones.append(ZoneInfo(z.m_Uuid.AsString(), z.GetZoneName(), z.GetNetname(), cu_layers(z.GetLayerSet()),
                              int(z.GetAssignedPriority()), z.GetIsRuleArea(), z.GetDoNotAllowTracks(),
                              z.GetDoNotAllowVias(), z.GetDoNotAllowFootprints(), pts, z.IsLocked()))
    return (_box(board.GetBoardEdgesBoundingBox()), tuple(names[layer] for layer in copper),
            _mm(board.GetDesignSettings().m_ViasMinAnnularWidth), tuple(footprints), tuple(pads), tuple(tracks),
            tuple(vias), tuple(zones))


def read_board(path: str) -> BoardModel:
    """The board model of a .kicad_pcb. Raises ProjectFileError when its .kicad_pro is missing."""
    classes, patterns = read_net_settings(require_project(path))
    outline, layers, annular, footprints, pads, tracks, vias, zones = run_in_kicad(_read_in_kicad, path)
    nets = {p.net for p in pads} | {t.net for t in tracks} | {v.net for v in vias} | {z.net for z in zones}
    nets.discard("")
    return BoardModel(path, outline, layers, annular, footprints, pads, tracks, vias, zones, MappingProxyType(classes),
                      MappingProxyType({n: class_of(n, patterns) for n in sorted(nets)}),
                      os.path.exists(project_file(path, ".kicad_dru")))
