"""Global placement: quadratic (analytical) placement with pin-level nets, then an electrostatic density term.

Quadratic step (FastPlace / SimPL style): each signal net (plane nets left out) is a clique of springs between its
pins, weight 1 / (pins - 1), with the pin offsets of each part at its current rotation, plus one spring per rule
attachment of the cost model (decoupling rail pad to its IC pin, near rule, series resistor, crystal) with the rule
weight; fixed parts are anchors; a
weak spring to the start position (or to the region centre) keeps every part determined. One sparse solve per axis
(scipy).

Density step (ePlace / RePlAce style): the courtyards are charges on a bin grid; the potential of the density map is
solved by a cosine transform (Neumann boundary, scipy.fft.dctn), and each free part moves along the field, with the
spring gradient, by gradient descent while the density weight grows. Fixed parts, corridors, locked copper and the
area outside the outline (by its margin) are fixed charges. Regions and the outline add quadratic penalties, and every
step projects the parts back inside the outline.
"""
import math
from collections.abc import Mapping

import numpy as np
import scipy.fft
import scipy.sparse
import scipy.sparse.linalg

from kicad_pnr.placement.constraints import Rules
from kicad_pnr.placement.cost import CostModel
from kicad_pnr.placement.geometry import box_at, rotate
from kicad_pnr.placement.model import PlaceBoard, Pos
from kicad_pnr.placement.ring import signal_nets

ANCHOR_WEIGHT: float = 1e-3


def _free(rules: Rules, pos: Mapping[str, Pos]) -> list[str]:
    return sorted(r for r in pos if r not in rules.fixed)


def _springs(board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos]) -> list[tuple[str, float, float, str, float,
                                                                                       float, float]]:
    """(ref a, offset x, offset y, ref b, offset x, offset y, weight) for every pin pair of every signal net."""
    pins: dict[str, list[tuple[str, float, float]]] = {}
    for ref, part in board.parts.items():
        for p in part.shape.pads:
            if signal_nets(p.net) and p.net not in rules.plane_nets:
                ox, oy = rotate(p.x, p.y, pos[ref][2])
                pins.setdefault(p.net, []).append((ref, ox, oy))
    out = []
    for keys in pins.values():
        refs = {k[0] for k in keys}
        if len(keys) < 2 or len(refs) < 2 or refs <= rules.fixed:
            continue
        w = 1.0 / (len(keys) - 1)
        for i in range(len(keys)):
            for j in range(i + 1, len(keys)):
                a, b = keys[i], keys[j]
                if a[0] != b[0]:
                    out.append((a[0], a[1], a[2], b[0], b[1], b[2], w))
    offset: dict[tuple[str, str], tuple[float, float]] = {}
    for ref, part in board.parts.items():
        for p in part.shape.pads:
            offset[(ref, p.number)] = rotate(p.x, p.y, pos[ref][2])
    for a in CostModel(board, rules).attachments:
        oa, ob = offset[(a.ref, a.pad)], offset[a.target]
        out.append((a.ref, oa[0], oa[1], a.target[0], ob[0], ob[1], a.weight))
    return out


def _system(board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos], free: list[str]
            ) -> tuple[scipy.sparse.csr_matrix, np.ndarray, np.ndarray]:
    idx = {r: i for i, r in enumerate(free)}
    n = len(free)
    rows, cols, vals = [], [], []
    bx, by = np.zeros(n), np.zeros(n)
    for a, ax, ay, b, bxo, byo, w in _springs(board, rules, pos):
        ia, ib = idx.get(a), idx.get(b)
        if ia is not None and ib is not None:
            rows += [ia, ib, ia, ib]
            cols += [ia, ib, ib, ia]
            vals += [w, w, -w, -w]
            bx[ia] -= w * (ax - bxo)
            bx[ib] += w * (ax - bxo)
            by[ia] -= w * (ay - byo)
            by[ib] += w * (ay - byo)
        elif ia is not None:
            rows.append(ia)
            cols.append(ia)
            vals.append(w)
            bx[ia] += w * (pos[b][0] + bxo - ax)
            by[ia] += w * (pos[b][1] + byo - ay)
        elif ib is not None:
            rows.append(ib)
            cols.append(ib)
            vals.append(w)
            bx[ib] += w * (pos[a][0] + ax - bxo)
            by[ib] += w * (pos[a][1] + ay - byo)
    for r, i in idx.items():
        reg = rules.region_of(r)
        cx, cy = ((reg[0] + reg[2]) / 2, (reg[1] + reg[3]) / 2) if reg else pos[r][:2]
        rows.append(i)
        cols.append(i)
        vals.append(ANCHOR_WEIGHT)
        bx[i] += ANCHOR_WEIGHT * cx
        by[i] += ANCHOR_WEIGHT * cy
    a = scipy.sparse.csr_matrix((vals, (rows, cols)), shape=(n, n))
    return a, bx, by


def _clamp(board: PlaceBoard, rules: Rules, ref: str, x: float, y: float, rot: float) -> tuple[float, float]:
    b = box_at(board.parts[ref].shape, x, y, rot)
    area = rules.area_of(ref)
    dx = max(area[0] - b[0], 0.0) - max(b[2] - area[2], 0.0)
    dy = max(area[1] - b[1], 0.0) - max(b[3] - area[3], 0.0)
    return x + dx, y + dy


def quadratic_place(board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos]) -> dict[str, Pos]:
    """The minimum of the spring energy: free parts at their quadratic optimum, inside the outline."""
    free = _free(rules, pos)
    out = dict(pos)
    if not free:
        return out
    a, bx, by = _system(board, rules, pos, free)
    xs = scipy.sparse.linalg.spsolve(a.tocsc(), bx)
    ys = scipy.sparse.linalg.spsolve(a.tocsc(), by)
    for i, r in enumerate(free):
        out[r] = (*_clamp(board, rules, r, float(xs[i]), float(ys[i]), pos[r][2]), pos[r][2])
    return out


class _Grid:
    def __init__(self, board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos], free: list[str], binsize: float):
        o = rules.outline
        self.x0, self.y0 = o[0], o[1]
        self.nx = max(4, math.ceil((o[2] - o[0]) / binsize))
        self.ny = max(4, math.ceil((o[3] - o[1]) / binsize))
        self.bw = (o[2] - o[0]) / self.nx
        self.bh = (o[3] - o[1]) / self.ny
        self.fixed = np.zeros((self.nx, self.ny))
        for r in rules.fixed:
            if r in pos:
                self.splat(self.fixed, box_at(board.parts[r].shape, *pos[r]))
        for c in rules.corridors:
            self.splat(self.fixed, c)
        for ob in board.obstacles:
            if ob.kind == "area":
                self.splat(self.fixed, (ob.x0, ob.y0, ob.x1, ob.y1))
            else:
                steps = max(1, int(math.hypot(ob.x1 - ob.x0, ob.y1 - ob.y0) / (0.5 * min(self.bw, self.bh))))
                for k in range(steps + 1):
                    t = k / steps
                    x, y = ob.x0 + t * (ob.x1 - ob.x0), ob.y0 + t * (ob.y1 - ob.y0)
                    self.splat(self.fixed, (x - ob.r, y - ob.r, x + ob.r, y + ob.r), scale=0.5)
        a = rules.area
        inner = np.zeros((self.nx, self.ny))
        self.splat(inner, a)
        self.fixed += self.bw * self.bh - inner  # outside the outline margin: full
        self.fixed = np.minimum(self.fixed, self.bw * self.bh)

    def splat(self, grid: np.ndarray, r: tuple[float, float, float, float], scale: float = 1.0) -> None:
        xe = self.x0 + self.bw * np.arange(self.nx + 1)
        ye = self.y0 + self.bh * np.arange(self.ny + 1)
        ox = np.clip(np.minimum(xe[1:], r[2]) - np.maximum(xe[:-1], r[0]), 0.0, None)
        oy = np.clip(np.minimum(ye[1:], r[3]) - np.maximum(ye[:-1], r[1]), 0.0, None)
        if ox.any() and oy.any():
            grid += scale * np.outer(ox, oy)

    def field(self, rho: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Electric field (per bin) of the density rho: -grad psi, laplacian psi = -rho, Neumann boundary."""
        a = scipy.fft.dctn(rho, type=2, norm="ortho")
        wu = (np.pi * np.arange(self.nx) / self.nx) / self.bw
        wv = (np.pi * np.arange(self.ny) / self.ny) / self.bh
        den = wu[:, None] ** 2 + wv[None, :] ** 2
        den[0, 0] = 1.0
        a = a / den
        a[0, 0] = 0.0
        psi = scipy.fft.idctn(a, type=2, norm="ortho")
        gx, gy = np.gradient(psi, self.bw, self.bh)
        return -gx, -gy

    def sample(self, f: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Bilinear interpolation of a bin-centred field at the points (x, y)."""
        u = np.clip((x - self.x0) / self.bw - 0.5, 0.0, self.nx - 1.0)
        v = np.clip((y - self.y0) / self.bh - 0.5, 0.0, self.ny - 1.0)
        i = np.minimum(u.astype(int), self.nx - 2)
        j = np.minimum(v.astype(int), self.ny - 2)
        fu, fv = u - i, v - j
        return ((1 - fu) * (1 - fv) * f[i, j] + fu * (1 - fv) * f[i + 1, j] + (1 - fu) * fv * f[i, j + 1]
                + fu * fv * f[i + 1, j + 1])


def _bin_size(board: PlaceBoard, free: list[str]) -> float:
    sizes = sorted(max(board.parts[r].shape.box[2] - board.parts[r].shape.box[0],
                       board.parts[r].shape.box[3] - board.parts[r].shape.box[1]) for r in free)
    return max(0.5, 2.0 * sizes[len(sizes) // 2]) if sizes else 1.0


def density_overflow(board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos], binsize: float | None = None) -> float:
    """Sum over bins of the courtyard area above the free room of the bin, over the area of the free parts."""
    free = _free(rules, pos)
    if not free:
        return 0.0
    g = _Grid(board, rules, pos, free, binsize or _bin_size(board, free))
    rho = np.zeros((g.nx, g.ny))
    total = 0.0
    for r in free:
        b = box_at(board.parts[r].shape, *pos[r])
        g.splat(rho, b)
        total += (b[2] - b[0]) * (b[3] - b[1])
    return float(np.clip(rho + g.fixed - g.bw * g.bh, 0.0, None).sum() / total)


def global_place(board: PlaceBoard, rules: Rules, pos: Mapping[str, Pos], iterations: int = 400,
                 target_overflow: float = 0.08, region_weight: float = 4.0) -> dict[str, Pos]:
    """Quadratic placement, then gradient descent on spring energy + density energy + region penalties."""
    q = quadratic_place(board, rules, pos)
    free = _free(rules, q)
    if not free:
        return q
    a, bx, by = _system(board, rules, q, free)
    binsize = _bin_size(board, free)
    g = _Grid(board, rules, q, free, binsize)
    # parts piled on one spot feel the same field: a small deterministic spread breaks the tie
    k = np.arange(len(free))
    x = np.array([q[r][0] for r in free]) + 0.25 * binsize * np.cos(2.399963 * k) * np.sqrt((k + 1) / len(free))
    y = np.array([q[r][1] for r in free]) + 0.25 * binsize * np.sin(2.399963 * k) * np.sqrt((k + 1) / len(free))
    rects = [box_at(board.parts[r].shape, 0.0, 0.0, q[r][2]) for r in free]
    areas = np.array([(b[2] - b[0]) * (b[3] - b[1]) for b in rects])
    regions = [rules.region_of(r) for r in free]
    lam = None
    step = 0.25 * binsize
    for _ in range(iterations):
        rho = g.fixed.copy()
        for k, b in enumerate(rects):
            g.splat(rho, (x[k] + b[0], y[k] + b[1], x[k] + b[2], y[k] + b[3]))
        overflow = np.clip(rho - g.bw * g.bh, 0.0, None).sum() / areas.sum()
        if overflow < target_overflow:
            break
        ex, ey = g.field(rho / (g.bw * g.bh))
        fx = g.sample(ex, x, y) * areas
        fy = g.sample(ey, x, y) * areas
        wx, wy = a @ x - bx, a @ y - by
        px, py = np.zeros(len(free)), np.zeros(len(free))
        for k, reg in enumerate(regions):
            if reg is None:
                continue
            b = rects[k]
            px[k] = region_weight * (min(0.0, x[k] + b[0] - reg[0]) + max(0.0, x[k] + b[2] - reg[2]))
            py[k] = region_weight * (min(0.0, y[k] + b[1] - reg[1]) + max(0.0, y[k] + b[3] - reg[3]))
        if lam is None:
            lam = 0.1 * (np.abs(wx).sum() + np.abs(wy).sum() + 1e-9) / (np.abs(fx).sum() + np.abs(fy).sum() + 1e-9)
        gx = wx + px - lam * fx
        gy = wy + py - lam * fy
        norm = np.max(np.hypot(gx, gy)) + 1e-12
        x = x - step * gx / norm
        y = y - step * gy / norm
        for k, r in enumerate(free):
            x[k], y[k] = _clamp(board, rules, r, float(x[k]), float(y[k]), q[r][2])
        lam *= 1.05
    out = dict(q)
    for k, r in enumerate(free):
        out[r] = (float(x[k]), float(y[k]), q[r][2])
    return out
