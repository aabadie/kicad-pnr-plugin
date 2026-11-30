//! A* over (cell, layer, direction), the exact port of `_Router.astar` in engines/pathfinder.py.
//!
//! Same arithmetic in the same order as the Python reference, the heuristic computed with CPython's hypot, and the
//! open list ordered by the whole tuple (f, g, cell, layer, direction): every pushed tuple is distinct, so the pop
//! order, and therefore the path, does not depend on the heap implementation.

use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use crate::pyhypot::hypot;

pub const DIRS: [(i64, i64); 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];
const INF: f64 = 1e18;
/// Directions per (cell, layer): -1 (none) and 0..7.
const ND: usize = 9;

/// Inputs on the whole grid (row-major, nx * ny cells); per-layer arrays are two slices.
pub struct Grids<'a> {
    pub nx: usize,
    pub ny: usize,
    pub conf_t: [&'a [bool]; 2],
    pub conf_v: &'a [bool],
    pub hist: [&'a [f64]; 2],
    pub passable: [&'a [bool]; 2],
    pub via_block: &'a [bool],
    /// Extra cost per cell of a split-aware connection (split cells of its reference plane), None for the others.
    pub split: Option<[&'a [f64]; 2]>,
}

/// The plane goal of a connection without a destination: via cells into the plane, the heuristic (distance to the
/// plane or own copper, in cells) and the own copper already joined to the plane, per layer.
pub struct Plane<'a> {
    pub goal: &'a [bool],
    pub hd: &'a [f64],
    pub cu: [&'a [bool]; 2],
}

pub struct Params {
    pub pfac: f64,
    pub bend: f64,
    pub via_cost: f64,
}

#[derive(Clone, Copy, PartialEq)]
struct Item {
    f: f64,
    g: f64,
    c: usize,
    l: u8,
    d: i8,
}

impl Eq for Item {}

impl Ord for Item {
    /// Reversed lexicographic order on (f, g, c, l, d): BinaryHeap is a max-heap, this makes it a min-heap.
    fn cmp(&self, o: &Self) -> Ordering {
        o.f.total_cmp(&self.f)
            .then(o.g.total_cmp(&self.g))
            .then(o.c.cmp(&self.c))
            .then(o.l.cmp(&self.l))
            .then(o.d.cmp(&self.d))
    }
}

impl PartialOrd for Item {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

/// Per-thread search buffers, reused between calls; an entry is valid when its stamp is the current generation.
#[derive(Default)]
struct Buffers {
    gen: u32,
    stamp: Vec<u32>,
    best: Vec<f64>,
    came: Vec<u32>,
    heap: BinaryHeap<Item>,
}

thread_local! {
    static BUF: RefCell<Buffers> = RefCell::new(Buffers::default());
}

const NO_PARENT: u32 = u32::MAX;
/// Above this many states (cells x 19) a search keeps its states in a hash map instead of the per-thread dense
/// buffers (16 bytes per state, kept between calls): 128 MB per thread at most.
const DENSE_STATES: usize = 1 << 23;

/// The best cost and parent of each visited state.
trait States {
    fn get(&self, k: usize) -> f64;
    fn set(&mut self, k: usize, g: f64, parent: u32);
    fn parent(&self, k: usize) -> u32;
}

struct Dense<'b> {
    stamp: &'b mut Vec<u32>,
    best: &'b mut Vec<f64>,
    came: &'b mut Vec<u32>,
    gen: u32,
}

impl States for Dense<'_> {
    #[inline]
    fn get(&self, k: usize) -> f64 {
        if self.stamp[k] == self.gen { self.best[k] } else { INF }
    }
    #[inline]
    fn set(&mut self, k: usize, g: f64, parent: u32) {
        self.stamp[k] = self.gen;
        self.best[k] = g;
        self.came[k] = parent;
    }
    #[inline]
    fn parent(&self, k: usize) -> u32 {
        if self.stamp[k] == self.gen { self.came[k] } else { NO_PARENT }
    }
}

struct Sparse {
    map: HashMap<usize, (f64, u32)>,
}

impl States for Sparse {
    fn get(&self, k: usize) -> f64 {
        self.map.get(&k).map_or(INF, |v| v.0)
    }
    fn set(&mut self, k: usize, g: f64, parent: u32) {
        self.map.insert(k, (g, parent));
    }
    fn parent(&self, k: usize) -> u32 {
        self.map.get(&k).map_or(NO_PARENT, |v| v.1)
    }
}

#[inline]
fn key(c: usize, l: u8, d: i8) -> usize {
    if l == 2 {
        // The plane terminal state (only direction -1) lives after the two layers.
        return c * (2 * ND + 1) + 2 * ND;
    }
    c * (2 * ND + 1) + l as usize * ND + (d + 1) as usize
}

#[inline]
fn unkey(k: usize) -> (usize, u8, i8) {
    let c = k / (2 * ND + 1);
    let r = k % (2 * ND + 1);
    if r == 2 * ND {
        return (c, 2, -1);
    }
    (c, (r / ND) as u8, (r % ND) as i8 - 1)
}

/// Returns the path as (global cell, layer) from a source cell to the goal, or None. src and dst are (global cell,
/// layer) lists; dst None means the plane goal.
pub fn astar(
    g: &Grids,
    src: &[(usize, u8)],
    dst: Option<&[(usize, u8)]>,
    p: &Params,
    box_cells: Option<i64>,
    plane: Option<&Plane>,
) -> Option<Vec<(usize, u8)>> {
    let (nx, ny) = (g.nx as i64, g.ny as i64);
    let mut bx = box_cells;
    if dst.is_none() {
        if let Some(b) = bx {
            bx = Some(if b == 60 { 20 } else { 50 });
        }
    }
    let (bx0, by0, bx1, by1) = match bx {
        None => (0, 0, nx - 1, ny - 1),
        Some(b) => {
            let all = src.iter().chain(dst.unwrap_or(&[]).iter());
            let (mut x0, mut y0, mut x1, mut y1) = (i64::MAX, i64::MAX, i64::MIN, i64::MIN);
            for &(c, _) in all {
                let (x, y) = (c as i64 % nx, c as i64 / nx);
                x0 = x0.min(x);
                y0 = y0.min(y);
                x1 = x1.max(x);
                y1 = y1.max(y);
            }
            ((x0 - b).max(0), (y0 - b).max(0), (x1 + b).min(nx - 1), (y1 + b).min(ny - 1))
        }
    };
    let lw = (bx1 - bx0 + 1) as usize;
    let lh = (by1 - by0 + 1) as usize;
    let n = lw * lh;
    let glob = |c: usize| -> usize { (c / lw + by0 as usize) * g.nx + c % lw + bx0 as usize };
    let local = |c: usize| -> usize {
        ((c as i64 / nx - by0) as usize) * lw + (c as i64 % nx - bx0) as usize
    };
    let mut goal = [vec![false; n], vec![false; n]];
    let mut extra = [vec![false; n], vec![false; n]];
    if let Some(d) = dst {
        for &(c, l) in d {
            let lc = local(c);
            goal[l as usize][lc] = true;
            extra[l as usize][lc] = true;
        }
    } else if let Some(pl) = plane {
        for l in 0..2 {
            for lc in 0..n {
                if pl.cu[l][glob(lc)] {
                    goal[l][lc] = true;
                    extra[l][lc] = true;
                }
            }
        }
    }
    for &(c, l) in src {
        extra[l as usize][local(c)] = true;
    }
    let (tx, ty) = match dst {
        Some(d) => {
            let (mut sx, mut sy) = (0i64, 0i64);
            for &(c, _) in d {
                sx += c as i64 % nx - bx0;
                sy += c as i64 / nx - by0;
            }
            (sx as f64 / d.len() as f64, sy as f64 / d.len() as f64)
        }
        None => (0.0, 0.0),
    };
    let h = |c: usize| -> f64 {
        match plane {
            Some(pl) if dst.is_none() => pl.hd[glob(c)],
            _ => hypot((c % lw) as f64 - tx, (c / lw) as f64 - ty),
        }
    };
    let passable = |l: usize, c: usize| -> bool { g.passable[l][glob(c)] || extra[l][c] };
    let cost = |l: usize, c: usize| -> f64 {
        let gc = glob(c);
        let base = (1.0 + g.hist[l][gc]) * (1.0 + p.pfac * (g.conf_t[l][gc] as u8 as f64));
        match g.split {
            Some(s) => base + s[l][gc],
            None => base,
        }
    };
    let via_cost = |c: usize| -> f64 {
        let gc = glob(c);
        p.via_cost * (1.0 + p.pfac * (g.conf_v[gc] as u8 as f64)) * (1.0 + 0.5 * (g.hist[0][gc] + g.hist[1][gc]))
    };
    let via_ok = |c: usize| -> bool { !g.via_block[glob(c)] };
    let pgoal = |c: usize| -> bool {
        match plane {
            Some(pl) if dst.is_none() => pl.goal[glob(c)],
            _ => false,
        }
    };
    let has_pgoal = dst.is_none() && plane.is_some();

    let size = n * (2 * ND + 1);
    let run = |st: &mut dyn States, heap: &mut BinaryHeap<Item>| -> Option<Vec<usize>> {
        for &(c, l) in src {
            let lc = local(c);
            st.set(key(lc, l, -1), 0.0, NO_PARENT);
            heap.push(Item { f: h(lc), g: 0.0, c: lc, l, d: -1 });
        }
        let mut end: Option<usize> = None;
        while let Some(it) = heap.pop() {
            let (c, l, d, gg) = (it.c, it.l, it.d, it.g);
            let k = key(c, l, d);
            if gg > st.get(k) {
                continue;
            }
            if l == 2 || goal[l as usize][c] {
                end = Some(k);
                break;
            }
            let mut relax = |nk: usize, ng: f64, f: f64, c2: usize, l2: u8, d2: i8, heap: &mut BinaryHeap<Item>| {
                if ng < st.get(nk) {
                    st.set(nk, ng, k as u32);
                    heap.push(Item { f, g: ng, c: c2, l: l2, d: d2 });
                }
            };
            if has_pgoal && pgoal(c) && via_ok(c) {
                let ng = gg + via_cost(c);
                relax(key(c, 2, -1), ng, ng, c, 2, -1, heap);
            }
            let (i, j) = ((c % lw) as i64, (c / lw) as i64);
            let lu = l as usize;
            for (nd, &(di, dj)) in DIRS.iter().enumerate() {
                let (ni, nj) = (i + di, j + dj);
                if ni < 0 || nj < 0 || ni >= lw as i64 || nj >= lh as i64 {
                    continue;
                }
                let n2 = nj as usize * lw + ni as usize;
                if !passable(lu, n2) {
                    continue;
                }
                let nd = nd as i8;
                let turn = if d >= 0 && nd != d {
                    let t = ((nd - d).rem_euclid(8)).min((d - nd).rem_euclid(8));
                    if t > 2 {
                        continue;
                    }
                    p.bend * t as f64
                } else {
                    0.0
                };
                let w = if di != 0 && dj != 0 { 1.4142 } else { 1.0 };
                // Python: g + w * cost + turn, added left to right.
                let ng = gg + w * cost(lu, n2) + turn;
                relax(key(n2, l, nd), ng, ng + h(n2), n2, l, nd, heap);
            }
            if via_ok(c) && passable(1 - lu, c) {
                let ng = gg + via_cost(c);
                relax(key(c, 1 - l, -1), ng, ng + h(c), c, 1 - l, -1, heap);
            }
        }
        let end = end?;
        let mut out = vec![end];
        loop {
            let parent = st.parent(*out.last().unwrap());
            if parent == NO_PARENT {
                break;
            }
            out.push(parent as usize);
        }
        out.reverse();
        Some(out)
    };
    let keys = if size <= DENSE_STATES {
        BUF.with(|cell| {
            let mut b = cell.borrow_mut();
            if b.stamp.len() < size {
                b.stamp.resize(size, 0);
                b.best.resize(size, INF);
                b.came.resize(size, NO_PARENT);
            }
            b.gen = b.gen.wrapping_add(1);
            if b.gen == 0 {
                b.stamp.iter_mut().for_each(|s| *s = 0);
                b.gen = 1;
            }
            let gen = b.gen;
            b.heap.clear();
            let Buffers { stamp, best, came, heap, .. } = &mut *b;
            let mut st = Dense { stamp, best, came, gen };
            run(&mut st, heap)
        })
    } else {
        // A search on a large grid (a whole board) keeps only the states it visits.
        let mut st = Sparse { map: HashMap::new() };
        run(&mut st, &mut BinaryHeap::new())
    };
    Some(
        keys?
            .into_iter()
            .map(|k| {
                let (c, l, _) = unkey(k);
                (glob(c), l)
            })
            .collect(),
    )
}
