"""Global routing for the PathFinder engine: the connections of a large window are first routed on a coarse grid of
tiles, and the detailed A* of each connection is then kept inside its corridor (its tiles grown by one tile).

Tile edges: a planar edge joins two tiles side by side on one layer; its capacity is the number of tracks of the
reference class (track width + clearance apart) whose centre lines fit in the free runs of the cells on the boundary
column (or row) between the two tiles, free meaning passable in the detailed router's mask of that class (blocked
cells, keep-outs and copper of every net, grown by half the track width and the clearance). A via edge joins the two
layers of a tile, without capacity. Every connection is routed by A* on the tiles with the negotiated-congestion
cost (1 + history) x (1 + pressure x over-use), over-use counted in nets; after each pass the over-used edges raise
their history and the connections through an over-used edge are routed again, until no edge is over-used or the
passes run out.

Split-aware connections (routing.split_aware_nets) also pay a penalty on the planar edges that join two tiles of
different reference nets (the net under most of each tile, a void counting as a net of its own), unless either tile
holds a cell where a crossing is allowed; with the crossing forbidden, those edges are closed to them.
"""
import heapq
import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class TileGrid:
    """Tiles of t x t cells over an nx x ny cell grid, and the capacity of every edge.

    Planar edge ids: layer L, horizontal edge (tile (tx, ty) to (tx + 1, ty)) at L * (nh + nv) + ty * (tx_n - 1) + tx,
    vertical edge (tile (tx, ty) to (tx, ty + 1)) at L * (nh + nv) + nh + ty * tx_n + tx."""
    nx: int
    ny: int
    t: int
    tx_n: int
    ty_n: int
    cap: np.ndarray

    @property
    def nh(self) -> int:
        return (self.tx_n - 1) * self.ty_n

    @property
    def nv(self) -> int:
        return self.tx_n * (self.ty_n - 1)

    def tile_of(self, cell: int) -> int:
        return (cell // self.nx) // self.t * self.tx_n + (cell % self.nx) // self.t

    def h_edge(self, L: int, tx: int, ty: int) -> int:
        return L * (self.nh + self.nv) + ty * (self.tx_n - 1) + tx

    def v_edge(self, L: int, tx: int, ty: int) -> int:
        return L * (self.nh + self.nv) + self.nh + ty * self.tx_n + tx


def run_capacity(free: np.ndarray, step_mm: float, pitch_mm: float) -> int:
    """Tracks at pitch_mm whose centre lines fit in the free cells of one boundary line: a run of r free cells spans
    (r - 1) steps and holds floor((r - 1) x step / pitch) + 1 of them."""
    n = 0
    r = 0
    for f in list(free) + [False]:
        if f:
            r += 1
        elif r:
            n += int(math.floor((r - 1) * step_mm / pitch_mm + 1e-9)) + 1
            r = 0
    return n


def tile_capacities(passable: np.ndarray, nx: int, ny: int, t: int, step_mm: float, pitch_mm: float) -> TileGrid:
    """The tile grid of t x t cells over passable ((2, nx * ny), True where a centre line of the reference class may
    go) with the capacity of every planar edge."""
    tx_n, ty_n = int(math.ceil(nx / t)), int(math.ceil(ny / t))
    g = TileGrid(nx, ny, t, tx_n, ty_n, np.zeros(0, dtype=np.int64))
    cap = np.zeros(2 * (g.nh + g.nv), dtype=np.int64)
    for L in range(2):
        m = passable[L].reshape(ny, nx)
        for ty in range(ty_n):
            rows = slice(ty * t, min(ny, (ty + 1) * t))
            for tx in range(tx_n - 1):
                cap[g.h_edge(L, tx, ty)] = run_capacity(m[rows, (tx + 1) * t], step_mm, pitch_mm)
        for ty in range(ty_n - 1):
            for tx in range(tx_n):
                cols = slice(tx * t, min(nx, (tx + 1) * t))
                cap[g.v_edge(L, tx, ty)] = run_capacity(m[(ty + 1) * t, cols], step_mm, pitch_mm)
    return TileGrid(nx, ny, t, tx_n, ty_n, cap)


def _dominant(ref: np.ndarray, nx: int, ny: int, t: int, tx_n: int, ty_n: int) -> np.ndarray:
    """(ty_n, tx_n) reference net under most cells of each tile (ref: flat over the grid)."""
    out = np.zeros((ty_n, tx_n), dtype=np.int64)
    m = ref.reshape(ny, nx)
    for ty in range(ty_n):
        for tx in range(tx_n):
            vals, counts = np.unique(m[ty * t:(ty + 1) * t, tx * t:(tx + 1) * t], return_counts=True)
            out[ty, tx] = vals[int(np.argmax(counts))]
    return out


def split_penalties(g: TileGrid, ref: np.ndarray, allowed: np.ndarray, penalty: float) -> np.ndarray:
    """Per planar edge: penalty when the two tiles have different dominant reference nets on that layer (ref (2, N)
    reference net per cell, 0 a void, -1 no reference layer) and neither holds an allowed cell (allowed (2, N)), else
    0."""
    out = np.zeros(len(g.cap), dtype=np.float64)
    for L in range(2):
        if (ref[L] < 0).all():
            continue
        dom = _dominant(ref[L], g.nx, g.ny, g.t, g.tx_n, g.ty_n)
        ok = np.zeros((g.ty_n, g.tx_n), dtype=bool)
        am = allowed[L].reshape(g.ny, g.nx)
        for ty in range(g.ty_n):
            for tx in range(g.tx_n):
                ok[ty, tx] = am[ty * g.t:(ty + 1) * g.t, tx * g.t:(tx + 1) * g.t].any()
        for ty in range(g.ty_n):
            for tx in range(g.tx_n - 1):
                if dom[ty, tx] != dom[ty, tx + 1] and not (ok[ty, tx] or ok[ty, tx + 1]):
                    out[g.h_edge(L, tx, ty)] = penalty
        for ty in range(g.ty_n - 1):
            for tx in range(g.tx_n):
                if dom[ty, tx] != dom[ty + 1, tx] and not (ok[ty, tx] or ok[ty + 1, tx]):
                    out[g.v_edge(L, tx, ty)] = penalty
    return out


def _neighbours(g: TileGrid, node: int) -> list[tuple[int, int]]:
    """(neighbour node, edge id or -1 for the via) of a node L * tiles + tile."""
    tiles = g.tx_n * g.ty_n
    L, tile = divmod(node, tiles)
    ty, tx = divmod(tile, g.tx_n)
    out = [((1 - L) * tiles + tile, -1)]
    if tx + 1 < g.tx_n:
        out.append((node + 1, g.h_edge(L, tx, ty)))
    if tx > 0:
        out.append((node - 1, g.h_edge(L, tx - 1, ty)))
    if ty + 1 < g.ty_n:
        out.append((node + g.tx_n, g.v_edge(L, tx, ty)))
    if ty > 0:
        out.append((node - g.tx_n, g.v_edge(L, tx, ty - 1)))
    return out


def tile_astar(g: TileGrid, src: list[int], dst: list[int], edge_cost: np.ndarray, via_cost: float,
               adj: list[list[tuple[int, int]]]) -> list[int] | None:
    """Cheapest node path from any src node to any dst node; a planar step costs edge_cost[edge] (at least 1)."""
    tiles = g.tx_n * g.ty_n
    goal = set(dst)
    gt = [(n % tiles % g.tx_n, n % tiles // g.tx_n) for n in dst]

    def h(n: int) -> float:
        tx, ty = n % tiles % g.tx_n, n % tiles // g.tx_n
        return float(min(abs(tx - a) + abs(ty - b) for a, b in gt))

    best: dict[int, float] = {}
    came: dict[int, int] = {}
    heap: list[tuple[float, float, int]] = []
    for n in src:
        best[n] = 0.0
        heapq.heappush(heap, (h(n), 0.0, n))
    end = None
    while heap:
        _, gc, n = heapq.heappop(heap)
        if gc > best.get(n, 1e18):
            continue
        if n in goal:
            end = n
            break
        for m, e in adj[n]:
            ng = gc + (via_cost if e < 0 else float(edge_cost[e]))
            if math.isinf(ng):
                continue
            if ng < best.get(m, 1e18):
                best[m] = ng
                came[m] = n
                heapq.heappush(heap, (ng + h(m), ng, m))
    if end is None:
        return None
    out = [end]
    while out[-1] in came:
        out.append(came[out[-1]])
    out.reverse()
    return out


def _edges_of(path: list[int], adj: list[list[tuple[int, int]]]) -> list[int]:
    return [e for a, b in zip(path, path[1:]) for m, e in adj[a] if m == b and e >= 0]


def global_route(g: TileGrid, terminals: list[tuple[list[int], list[int]] | None], nets: list[int], order: list[int],
                 via_cost: float, pf0: float, pf_grow: float, hf: float, passes: int,
                 split_pen: np.ndarray | None = None, aware: list[bool] | None = None
                 ) -> tuple[list[list[int] | None], dict[str, int]]:
    """Negotiated congestion on the tiles. terminals[k]: (source nodes, goal nodes) of connection k, None for a
    connection left out. split_pen (per edge, inf: closed) is added to the cost of the connections k with aware[k].
    Returns the node path of every connection and {"passes", "overflow"} (the over-use, in nets, left after the
    last pass)."""
    tiles = g.tx_n * g.ty_n
    adj = [_neighbours(g, n) for n in range(2 * tiles)]
    n_e = len(g.cap)
    hist = np.zeros(n_e, dtype=np.float64)
    per_net: dict[int, dict[int, int]] = {nc: {} for nc in set(nets)}
    use = np.zeros(n_e, dtype=np.int64)
    paths: list[list[int] | None] = [None] * len(terminals)
    edges: list[list[int]] = [[] for _ in terminals]

    def add(k: int, sign: int) -> None:
        own = per_net[nets[k]]
        for e in set(edges[k]):
            c = own.get(e, 0)
            own[e] = c + sign
            if c == 0 and sign > 0:
                use[e] += 1
            elif c == 1 and sign < 0:
                use[e] -= 1
                del own[e]

    pfac = pf0
    to_route = [k for k in order if terminals[k] is not None]
    over = 0
    done = 0
    for _ in range(passes):
        done += 1
        for k in to_route:
            add(k, -1)
            mine = np.zeros(n_e, dtype=bool)
            mine[list(per_net[nets[k]])] = True
            extra = np.where(mine, 0, np.maximum(0, use + 1 - g.cap))
            cost = (1.0 + hist) * (1.0 + pfac * extra)
            if split_pen is not None and aware is not None and aware[k]:
                cost = cost + split_pen
            src, dst = terminals[k]
            p = tile_astar(g, src, dst, cost, via_cost, adj)
            paths[k] = p
            edges[k] = _edges_of(p, adj) if p is not None else []
            add(k, 1)
        excess = np.maximum(0, use - g.cap)
        over = int(excess.sum())
        if not over:
            break
        hist += hf * excess
        pfac *= pf_grow
        hot = excess > 0
        to_route = [k for k in order if terminals[k] is not None and any(hot[e] for e in edges[k])]
    return paths, {"passes": done, "overflow": over}


@dataclass(frozen=True)
class Corridor:
    """The corridor of one connection kept as its tiles (ty_n, tx_n): the cells are built only when searched."""
    nx: int
    ny: int
    t: int
    tiles: np.ndarray

    def cells(self) -> np.ndarray:
        """Cells (nx * ny, both layers alike) inside the corridor."""
        return np.repeat(np.repeat(self.tiles, self.t, axis=0), self.t, axis=1)[:self.ny, :self.nx].ravel()

    def __getitem__(self, cell: int) -> bool:
        j, i = divmod(int(cell), self.nx)
        return bool(self.tiles[j // self.t, i // self.t])

    def all(self) -> bool:
        return bool(self.tiles.all())


def corridor_of(g: TileGrid, path: list[int]) -> Corridor:
    """The tiles of a node path grown by one tile."""
    tiles = g.tx_n * g.ty_n
    tm = np.zeros((g.ty_n, g.tx_n), dtype=bool)
    for n in path:
        ty, tx = divmod(n % tiles, g.tx_n)
        tm[max(0, ty - 1):ty + 2, max(0, tx - 1):tx + 2] = True
    return Corridor(g.nx, g.ny, g.t, tm)


def corridor(g: TileGrid, path: list[int]) -> np.ndarray:
    """Cells (nx * ny, both layers alike) of the tiles of a node path grown by one tile."""
    return corridor_of(g, path).cells()
