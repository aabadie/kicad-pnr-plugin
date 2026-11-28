"""apply_changes: writes a change set onto a copy of a board, never touching a locked item."""
from kicad_pnr.kicad.files import copy_board
from kicad_pnr.kicad.worker import run_in_kicad
from kicad_pnr.model import ChangeSet, NewTrack, NewVia


class LockedItemError(RuntimeError):
    """A change set asked to remove a locked item."""


def _apply_in_kicad(path: str, removed: list[str], tracks: list[NewTrack], vias: list[NewVia],
                    lock: bool = False) -> list[str]:
    """Runs in the KiCad child. Returns the locked uuids asked for removal, and then changes nothing."""
    import pcbnew

    board = pcbnew.LoadBoard(path)
    by_uuid = {t.m_Uuid.AsString(): t for t in board.GetTracks()}
    locked = [u for u in removed if u in by_uuid and by_uuid[u].IsLocked()]
    if locked:
        return locked
    missing = [u for u in removed if u not in by_uuid]
    if missing:
        raise KeyError(f"items to remove are not on the board: {missing[:5]}")
    for u in removed:
        board.Delete(by_uuid[u])

    def net(name: str) -> object:
        item = board.FindNet(name)
        if item is None:
            raise KeyError(f"net {name!r} is not on the board")
        return item

    def mm(x: float, y: float) -> object:
        return pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))

    for t in tracks:
        item = pcbnew.PCB_TRACK(board)
        item.SetStart(mm(t.x0, t.y0))
        item.SetEnd(mm(t.x1, t.y1))
        item.SetWidth(pcbnew.FromMM(t.width))
        item.SetLayer(board.GetLayerID(t.layer))
        item.SetNet(net(t.net))
        item.SetLocked(lock)
        board.Add(item)
    for v in vias:
        item = pcbnew.PCB_VIA(board)
        item.SetViaType(pcbnew.VIATYPE_THROUGH)
        item.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        item.SetPosition(mm(v.x, v.y))
        item.SetWidth(pcbnew.FromMM(v.diameter))
        item.SetDrill(pcbnew.FromMM(v.drill))
        item.SetNet(net(v.net))
        item.SetLocked(lock)
        board.Add(item)
    pcbnew.SaveBoard(path, board)
    return []


def _order(t: NewTrack | NewVia) -> tuple[object, ...]:
    return tuple(vars(t).values())


def apply_changes(src: str, dst: str, changes: ChangeSet, lock: bool = False) -> None:
    """Copies src to dst (board and project files), then removes and adds the items of the change set in dst (locked
    when lock is true: pre-routes such as the escape routes).
    Raises LockedItemError, leaving dst a plain copy, when the change set removes a locked item."""
    copy_board(src, dst)
    locked = run_in_kicad(_apply_in_kicad, dst, sorted(changes.removed), sorted(changes.tracks, key=_order),
                          sorted(changes.vias, key=_order), lock)
    if locked:
        raise LockedItemError(f"the change set removes locked items: {locked[:5]}")
