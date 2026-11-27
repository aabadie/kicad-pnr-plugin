"""Temporary isolation keep-outs for the autorouter (design 6.8, from prototypes/iso_keepout.py).

The DSN cannot express a clearance rule between net classes, so around the copper of the isolation nets the
autorouter gets rule areas forbidding tracks and vias, inflated by the isolation distance plus a margin (the router
lets a track edge enter a keep-out by half its width). The pads of the exempt footprints (the parts that straddle the
barrier, such as the PoE jack and module) are cut out of the keep-out, so that Freerouting 2.6 does not drop a
keep-out enclosing a routable pad. Unlocked copper of other nets already inside a keep-out is deleted from that copy.
"""
from kicad_pnr.kicad.worker import run_in_kicad

KEEPOUT_NAME: str = "PNR_KEEPOUT"


def add_keepouts_to_board(board: object, nets: frozenset[str], distance_mm: float, margin_mm: float,
                          exempt_refs: tuple[str, ...]) -> tuple[int, int]:
    """Runs in a KiCad child on a loaded board. Returns (keep-out areas added, unlocked items of other nets deleted)."""
    import pcbnew

    grow = pcbnew.FromMM(distance_mm + margin_mm)
    err = pcbnew.FromMM(0.02)
    copper = [int(layer) for layer in board.GetEnabledLayers().CuStack()]
    areas = []
    for layer in copper:
        poly = pcbnew.SHAPE_POLY_SET()
        for fp in board.GetFootprints():
            for pad in fp.Pads():
                if pad.IsOnLayer(layer) and pad.GetNetname() in nets:
                    pad.TransformShapeToPolygon(poly, layer, grow, err, pcbnew.ERROR_OUTSIDE)
        for t in board.GetTracks():
            if t.GetNetname() in nets and t.IsOnLayer(layer):
                t.TransformShapeToPolygon(poly, layer, grow, err, pcbnew.ERROR_OUTSIDE)
        if poly.OutlineCount() == 0:
            continue
        cut = pcbnew.SHAPE_POLY_SET()
        for fp in board.GetFootprints():
            if fp.GetReference() not in exempt_refs:
                continue
            for pad in fp.Pads():
                if pad.IsOnLayer(layer) and pad.GetNetname() not in nets:
                    pad.TransformShapeToPolygon(cut, layer, pcbnew.FromMM(0.2), err, pcbnew.ERROR_OUTSIDE)
        if cut.OutlineCount():
            poly.BooleanSubtract(cut)
        poly.Simplify()
        if poly.OutlineCount() == 0:
            continue
        zone = pcbnew.ZONE(board)
        board.Add(zone)
        zone.SetIsRuleArea(True)
        zone.SetZoneName(KEEPOUT_NAME)
        zone.SetDoNotAllowTracks(True)
        zone.SetDoNotAllowVias(True)
        zone.SetDoNotAllowCopperPour(False)
        zone.SetDoNotAllowPads(False)
        zone.SetDoNotAllowFootprints(False)
        zone.SetLayer(layer)
        zone.Outline().Append(poly)
        areas.append(zone)
    doomed = []
    for t in board.GetTracks():
        if t.IsLocked() or t.GetNetname() in nets:
            continue
        pts = [t.GetPosition()] if t.Type() == pcbnew.PCB_VIA_T else [t.GetStart(), t.GetEnd()]
        for zone in areas:
            if t.IsOnLayer(zone.GetLayer()) and any(zone.Outline().Collide(p, t.GetWidth() // 2) for p in pts):
                doomed.append(t)
                break
    for t in doomed:
        board.Delete(t)
    return len(areas), len(doomed)


def _add_in_kicad(path: str, nets: frozenset[str], distance_mm: float, margin_mm: float,
                  exempt_refs: tuple[str, ...]) -> int:
    import pcbnew

    board = pcbnew.LoadBoard(path)
    areas, _ = add_keepouts_to_board(board, nets, distance_mm, margin_mm, exempt_refs)
    pcbnew.SaveBoard(path, board)
    return areas


def _remove_in_kicad(path: str) -> int:
    import pcbnew

    board = pcbnew.LoadBoard(path)
    doomed = [z for z in board.Zones() if z.GetIsRuleArea() and z.GetZoneName() == KEEPOUT_NAME]
    for z in doomed:
        board.Delete(z)
    pcbnew.SaveBoard(path, board)
    return len(doomed)


def add_isolation_keepouts(path: str, nets: frozenset[str], distance_mm: float, margin_mm: float,
                           exempt_refs: tuple[str, ...]) -> int:
    """Adds the isolation keep-outs to a board file in place. Returns the number of keep-out areas (one per copper
    layer that holds copper of the nets)."""
    return run_in_kicad(_add_in_kicad, path, nets, distance_mm, margin_mm, exempt_refs)


def remove_pnr_keepouts(path: str) -> int:
    """Removes the keep-outs added by add_isolation_keepouts from a board file in place. Returns how many."""
    return run_in_kicad(_remove_in_kicad, path)
