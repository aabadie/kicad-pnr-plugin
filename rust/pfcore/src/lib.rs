//! pfcore: the hot core of the kicad-pnr PathFinder router, as a Python extension module.
//!
//! `astar` is the exact port of `_Router.astar` (one search, one box); `astar_batch` runs several independent
//! searches, each with its box schedule, on a rayon pool of a given size. The arrays come from numpy without copy.

mod dist;
mod pyhypot;
mod search;

use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

use numpy::{IntoPyArray, PyArray1, PyArray2, PyReadonlyArray1, PyReadonlyArray2, PyUntypedArrayMethods};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use rayon::prelude::*;

use search::{Grids, Params, Plane};

type Path = Vec<(usize, u8)>;

fn flat<'a, T: numpy::Element>(a: &'a PyReadonlyArray1<'_, T>, n: usize, what: &str) -> PyResult<&'a [T]> {
    let s = a.as_slice().map_err(|_| PyValueError::new_err(format!("{what}: expected a contiguous array")))?;
    if s.len() != n {
        return Err(PyValueError::new_err(format!("{what}: expected {n} cells, got {}", s.len())));
    }
    Ok(s)
}

fn layers<'a, T: numpy::Element>(a: &'a PyReadonlyArray2<'_, T>, n: usize, what: &str) -> PyResult<[&'a [T]; 2]> {
    let shape = a.shape();
    if shape != [2, n] {
        return Err(PyValueError::new_err(format!("{what}: expected shape (2, {n}), got {shape:?}")));
    }
    let s = a.as_slice().map_err(|_| PyValueError::new_err(format!("{what}: expected a contiguous array")))?;
    Ok([&s[..n], &s[n..]])
}

fn terminals(c: &PyReadonlyArray1<'_, i64>, l: &PyReadonlyArray1<'_, i64>, n: usize, what: &str) -> PyResult<Path> {
    let (c, l) = (c.as_array(), l.as_array());
    if c.len() != l.len() {
        return Err(PyValueError::new_err(format!("{what}: cells and layers differ in length")));
    }
    c.iter()
        .zip(l.iter())
        .map(|(&c, &l)| {
            if c < 0 || c as usize >= n || !(0..2).contains(&l) {
                Err(PyValueError::new_err(format!("{what}: cell {c} layer {l} outside the grid")))
            } else {
                Ok((c as usize, l as u8))
            }
        })
        .collect()
}

fn to_py(p: Option<Path>) -> Option<Vec<(i64, i64)>> {
    p.map(|v| v.into_iter().map(|(c, l)| (c as i64, l as i64)).collect())
}

type PlaneArrays<'a, 'py> = (
    &'a Option<PyReadonlyArray1<'py, bool>>,
    &'a Option<PyReadonlyArray1<'py, f64>>,
    &'a Option<PyReadonlyArray2<'py, bool>>,
);

fn plane_of<'a>(arrays: PlaneArrays<'a, '_>, n: usize) -> PyResult<Option<Plane<'a>>> {
    match arrays {
        (Some(pg), Some(hd), Some(cu)) => Ok(Some(Plane {
            goal: flat(pg, n, "plane_goal")?,
            hd: flat(hd, n, "plane_hd")?,
            cu: layers(cu, n, "plane_cu")?,
        })),
        (None, None, None) => Ok(None),
        _ => Err(PyValueError::new_err("plane: give plane_goal, plane_hd and plane_cu together")),
    }
}

fn dst_of(
    c: &Option<PyReadonlyArray1<'_, i64>>,
    l: &Option<PyReadonlyArray1<'_, i64>>,
    n: usize,
) -> PyResult<Option<Path>> {
    match (c, l) {
        (Some(c), Some(l)) => Ok(Some(terminals(c, l, n, "dst")?)),
        (None, None) => Ok(None),
        _ => Err(PyValueError::new_err("dst: give both cells and layers or neither")),
    }
}

/// One A* search; returns [(cell, layer)] (layer 2: the via into the plane) or None.
#[pyfunction]
#[pyo3(signature = (nx, ny, src_c, src_l, dst_c, dst_l, conf_t, conf_v, hist, pfac, passable, via_block, bend,
                    via_cost, box_cells=None, plane_goal=None, plane_hd=None, plane_cu=None, split=None))]
#[allow(clippy::too_many_arguments)]
fn astar(
    py: Python<'_>,
    nx: usize,
    ny: usize,
    src_c: PyReadonlyArray1<'_, i64>,
    src_l: PyReadonlyArray1<'_, i64>,
    dst_c: Option<PyReadonlyArray1<'_, i64>>,
    dst_l: Option<PyReadonlyArray1<'_, i64>>,
    conf_t: PyReadonlyArray2<'_, bool>,
    conf_v: PyReadonlyArray1<'_, bool>,
    hist: PyReadonlyArray2<'_, f64>,
    pfac: f64,
    passable: PyReadonlyArray2<'_, bool>,
    via_block: PyReadonlyArray1<'_, bool>,
    bend: f64,
    via_cost: f64,
    box_cells: Option<i64>,
    plane_goal: Option<PyReadonlyArray1<'_, bool>>,
    plane_hd: Option<PyReadonlyArray1<'_, f64>>,
    plane_cu: Option<PyReadonlyArray2<'_, bool>>,
    split: Option<PyReadonlyArray2<'_, f64>>,
) -> PyResult<Option<Vec<(i64, i64)>>> {
    let n = nx * ny;
    let split = match &split {
        Some(a) => Some(layers(a, n, "split")?),
        None => None,
    };
    let g = Grids {
        nx,
        ny,
        conf_t: layers(&conf_t, n, "conf_t")?,
        conf_v: flat(&conf_v, n, "conf_v")?,
        hist: layers(&hist, n, "hist")?,
        passable: layers(&passable, n, "passable")?,
        via_block: flat(&via_block, n, "via_block")?,
        split,
    };
    let src = terminals(&src_c, &src_l, n, "src")?;
    if src.is_empty() {
        return Err(PyValueError::new_err("src: no cell"));
    }
    let dst = dst_of(&dst_c, &dst_l, n)?;
    let plane = plane_of((&plane_goal, &plane_hd, &plane_cu), n)?;
    if dst.is_none() && plane.is_none() {
        return Err(PyValueError::new_err("a search needs dst or a plane goal"));
    }
    let p = Params { pfac, bend, via_cost };
    let res = py.detach(|| search::astar(&g, &src, dst.as_deref(), &p, box_cells, plane.as_ref()));
    Ok(to_py(res))
}

/// One search of a batch: owned terminals, borrowed grids.
struct Job<'a> {
    src: Path,
    dst: Option<Path>,
    conf_t: [&'a [bool]; 2],
    conf_v: &'a [bool],
    passable: [&'a [bool]; 2],
    via_block: &'a [bool],
    plane: Option<Plane<'a>>,
    split: bool,
}

type JobArrays<'py> = (
    PyReadonlyArray1<'py, i64>,
    PyReadonlyArray1<'py, i64>,
    Option<PyReadonlyArray1<'py, i64>>,
    Option<PyReadonlyArray1<'py, i64>>,
    PyReadonlyArray2<'py, bool>,
    PyReadonlyArray1<'py, bool>,
    PyReadonlyArray2<'py, bool>,
    PyReadonlyArray1<'py, bool>,
    Option<PyReadonlyArray1<'py, bool>>,
    Option<PyReadonlyArray1<'py, f64>>,
    Option<PyReadonlyArray2<'py, bool>>,
);

fn pool(threads: usize) -> PyResult<Arc<rayon::ThreadPool>> {
    static POOLS: OnceLock<Mutex<HashMap<usize, Arc<rayon::ThreadPool>>>> = OnceLock::new();
    let mut pools = POOLS.get_or_init(|| Mutex::new(HashMap::new())).lock().unwrap();
    if let Some(p) = pools.get(&threads) {
        return Ok(p.clone());
    }
    let p = rayon::ThreadPoolBuilder::new()
        .num_threads(threads)
        .build()
        .map_err(|e| PyValueError::new_err(format!("rayon pool: {e}")))?;
    let p = Arc::new(p);
    pools.insert(threads, p.clone());
    Ok(p)
}

/// Independent searches, each tried with every box of `boxes` in turn (None: the whole grid) until one finds a
/// path, run on `threads` threads. Each job is (src_c, src_l, dst_c, dst_l, conf_t, conf_v, passable, via_block,
/// plane_goal, plane_hd, plane_cu); hist and pfac are shared. split (2, N), when given, is the extra cost of the
/// jobs whose split_jobs entry is true. The result keeps the order of the jobs.
#[pyfunction]
#[pyo3(signature = (nx, ny, jobs, hist, pfac, bend, via_cost, boxes, threads, split=None, split_jobs=None))]
#[allow(clippy::too_many_arguments)]
fn astar_batch(
    py: Python<'_>,
    nx: usize,
    ny: usize,
    jobs: Vec<JobArrays<'_>>,
    hist: PyReadonlyArray2<'_, f64>,
    pfac: f64,
    bend: f64,
    via_cost: f64,
    boxes: Vec<Option<i64>>,
    threads: usize,
    split: Option<PyReadonlyArray2<'_, f64>>,
    split_jobs: Option<Vec<bool>>,
) -> PyResult<Vec<Option<Vec<(i64, i64)>>>> {
    let n = nx * ny;
    let hist = layers(&hist, n, "hist")?;
    let split = match &split {
        Some(a) => Some(layers(a, n, "split")?),
        None => None,
    };
    if let Some(f) = &split_jobs {
        if f.len() != jobs.len() {
            return Err(PyValueError::new_err("split_jobs: expected one flag per job"));
        }
    }
    let mut parsed: Vec<Job> = Vec::with_capacity(jobs.len());
    for (q, j) in jobs.iter().enumerate() {
        let src = terminals(&j.0, &j.1, n, "src")?;
        if src.is_empty() {
            return Err(PyValueError::new_err("src: no cell"));
        }
        let dst = dst_of(&j.2, &j.3, n)?;
        let plane = plane_of((&j.8, &j.9, &j.10), n)?;
        if dst.is_none() && plane.is_none() {
            return Err(PyValueError::new_err("a search needs dst or a plane goal"));
        }
        parsed.push(Job {
            src,
            dst,
            conf_t: layers(&j.4, n, "conf_t")?,
            conf_v: flat(&j.5, n, "conf_v")?,
            passable: layers(&j.6, n, "passable")?,
            via_block: flat(&j.7, n, "via_block")?,
            plane,
            split: split_jobs.as_ref().is_some_and(|f| f[q]),
        });
    }
    let p = Params { pfac, bend, via_cost };
    let run = |j: &Job| -> Option<Path> {
        let g = Grids {
            nx,
            ny,
            conf_t: j.conf_t,
            conf_v: j.conf_v,
            hist,
            passable: j.passable,
            via_block: j.via_block,
            split: if j.split { split } else { None },
        };
        boxes.iter().find_map(|&b| search::astar(&g, &j.src, j.dst.as_deref(), &p, b, j.plane.as_ref()))
    };
    let pool = pool(threads.max(1))?;
    let res: Vec<Option<Path>> = py.detach(|| {
        if threads <= 1 {
            parsed.iter().map(run).collect()
        } else {
            pool.install(|| parsed.par_iter().map(run).collect())
        }
    });
    Ok(res.into_iter().map(to_py).collect())
}

type Occ<'a> = Vec<([&'a [i16]; 2], f64, f64)>;

fn conflicts_core(occ: &Occ, ov: &[i16], r_tv: f64, r_vv: f64, nx: usize, ny: usize, step: f64) -> (Vec<bool>, Vec<bool>) {
    let n = nx * ny;
    let mut ct = vec![false; 2 * n];
    let mut cv = vec![false; n];
    for (oc, rt, rv) in occ.iter() {
        for (l, layer) in oc.iter().enumerate() {
            let set: Vec<bool> = layer.iter().map(|&x| x > 0).collect();
            if !set.iter().any(|&b| b) {
                continue;
            }
            for (p, d2) in dist::sq_edt(&set, nx, ny).into_iter().enumerate() {
                let d = dist::mm(d2, step);
                if d < *rt {
                    ct[l * n + p] = true;
                }
                if d < *rv {
                    cv[p] = true;
                }
            }
        }
    }
    let set: Vec<bool> = ov.iter().map(|&x| x > 0).collect();
    if set.iter().any(|&b| b) {
        for (p, d2) in dist::sq_edt(&set, nx, ny).into_iter().enumerate() {
            let d = dist::mm(d2, step);
            if d < r_tv {
                ct[p] = true;
                ct[n + p] = true;
            }
            if d < r_vv {
                cv[p] = true;
            }
        }
    }
    (ct, cv)
}

type ConfArrays<'py> = (Bound<'py, PyArray2<bool>>, Bound<'py, PyArray1<bool>>);

fn conf_to_py<'py>(py: Python<'py>, n: usize, t: Vec<bool>, v: Vec<bool>) -> ConfArrays<'py> {
    let t = numpy::ndarray::Array2::from_shape_vec((2, n), t).expect("shape").into_pyarray(py);
    (t, v.into_pyarray(py))
}

type OccArrays<'py> = Vec<(PyReadonlyArray2<'py, i16>, f64, f64)>;

fn occ_of<'a>(others: &'a OccArrays<'_>, n: usize) -> PyResult<Occ<'a>> {
    others.iter().map(|(a, rt, rv)| Ok((layers(a, n, "others")?, *rt, *rv))).collect()
}

/// `_Router.conflicts`: per layer, the cells where a track of this net comes too close to another net's copper,
/// and the cells where a via of it does. `others` is [(occupancy (2, N) of the other nets of one width, track
/// threshold, via threshold)], `ov` the other nets' vias; the thresholds are in mm, computed by the caller.
#[pyfunction]
#[allow(clippy::too_many_arguments)]
fn conflicts<'py>(
    py: Python<'py>,
    nx: usize,
    ny: usize,
    others: OccArrays<'py>,
    ov: PyReadonlyArray1<'py, i16>,
    r_tv: f64,
    r_vv: f64,
    step: f64,
) -> PyResult<ConfArrays<'py>> {
    let n = nx * ny;
    let occ = occ_of(&others, n)?;
    let ov = flat(&ov, n, "ov")?;
    let (t, v) = py.detach(|| conflicts_core(&occ, ov, r_tv, r_vv, nx, ny, step));
    Ok(conf_to_py(py, n, t, v))
}

/// Several `conflicts` calls, each job (others, ov, r_tv, r_vv), on `threads` threads; results in job order.
#[pyfunction]
fn conflicts_batch<'py>(
    py: Python<'py>,
    nx: usize,
    ny: usize,
    jobs: Vec<(OccArrays<'py>, PyReadonlyArray1<'py, i16>, f64, f64)>,
    step: f64,
    threads: usize,
) -> PyResult<Vec<ConfArrays<'py>>> {
    let n = nx * ny;
    let mut parsed: Vec<(Occ, &[i16], f64, f64)> = Vec::with_capacity(jobs.len());
    for (others, ov, r_tv, r_vv) in jobs.iter() {
        parsed.push((occ_of(others, n)?, flat(ov, n, "ov")?, *r_tv, *r_vv));
    }
    let pool = pool(threads.max(1))?;
    let run = |j: &(Occ, &[i16], f64, f64)| conflicts_core(&j.0, j.1, j.2, j.3, nx, ny, step);
    let res: Vec<(Vec<bool>, Vec<bool>)> = py.detach(|| {
        if threads <= 1 {
            parsed.iter().map(run).collect()
        } else {
            pool.install(|| parsed.par_iter().map(run).collect())
        }
    });
    Ok(res.into_iter().map(|(t, v)| conf_to_py(py, n, t, v)).collect())
}

/// binary_dilation of a (ny, nx) mask, given flat, by disk(r).
#[pyfunction]
fn dilate_disk<'py>(
    py: Python<'py>,
    nx: usize,
    ny: usize,
    mask: PyReadonlyArray1<'py, bool>,
    r: f64,
) -> PyResult<Bound<'py, PyArray1<bool>>> {
    let m = flat(&mask, nx * ny, "mask")?;
    let out = py.detach(|| dist::dilate_disk(m, nx, ny, r));
    Ok(out.into_pyarray(py))
}

/// CPython's math.hypot as ported here (exposed for the tests).
#[pyfunction]
fn py_hypot(a: f64, b: f64) -> f64 {
    pyhypot::hypot(a, b)
}

#[pymodule]
fn pfcore(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(astar, m)?)?;
    m.add_function(wrap_pyfunction!(astar_batch, m)?)?;
    m.add_function(wrap_pyfunction!(py_hypot, m)?)?;
    m.add_function(wrap_pyfunction!(conflicts, m)?)?;
    m.add_function(wrap_pyfunction!(conflicts_batch, m)?)?;
    m.add_function(wrap_pyfunction!(dilate_disk, m)?)?;
    Ok(())
}
