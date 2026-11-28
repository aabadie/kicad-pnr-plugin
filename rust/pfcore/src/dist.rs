//! Exact squared Euclidean distance transform (Felzenszwalb and Huttenlocher) and the clearance maps built on it.
//!
//! scipy's distance_transform_edt is exact too and returns sqrt(dx^2 + dy^2) of the nearest feature, so
//! sqrt(d2) * step compared with the same threshold gives the same cells as the Python reference.

const INF: i64 = i64::MAX / 4;

/// d2[p] = min over set cells q of |p - q|^2 (INF when no cell is set), on a ny x nx row-major grid.
pub fn sq_edt(set: &[bool], nx: usize, ny: usize) -> Vec<i64> {
    let n = nx * ny;
    let mut col = vec![INF; n];
    for i in 0..nx {
        let mut last: i64 = -1;
        for j in 0..ny {
            if set[j * nx + i] {
                last = j as i64;
            }
            if last >= 0 {
                col[j * nx + i] = j as i64 - last;
            }
        }
        last = -1;
        for j in (0..ny).rev() {
            if set[j * nx + i] {
                last = j as i64;
            }
            if last >= 0 {
                let d = last - j as i64;
                let k = j * nx + i;
                if col[k] == INF || d < col[k] {
                    col[k] = d;
                }
            }
        }
    }
    let mut out = vec![INF; n];
    let mut f = vec![INF; nx];
    let mut v = vec![0usize; nx];
    let mut z = vec![0f64; nx + 1];
    for j in 0..ny {
        for i in 0..nx {
            let c = col[j * nx + i];
            f[i] = if c == INF { INF } else { c * c };
        }
        // Lower envelope of the parabolas (x - q)^2 + f[q] of the finite f[q].
        let mut k: isize = -1;
        for q in 0..nx {
            if f[q] == INF {
                continue;
            }
            loop {
                if k < 0 {
                    k = 0;
                    v[0] = q;
                    z[0] = f64::NEG_INFINITY;
                    z[1] = f64::INFINITY;
                    break;
                }
                let p = v[k as usize];
                let s = ((f[q] + (q * q) as i64) - (f[p] + (p * p) as i64)) as f64 / (2 * q - 2 * p) as f64;
                if s <= z[k as usize] {
                    k -= 1;
                    continue;
                }
                k += 1;
                v[k as usize] = q;
                z[k as usize] = s;
                z[k as usize + 1] = f64::INFINITY;
                break;
            }
        }
        if k < 0 {
            continue;
        }
        let mut kk = 0usize;
        for x in 0..nx {
            while z[kk + 1] < x as f64 {
                kk += 1;
            }
            let p = v[kk];
            let dx = x as i64 - p as i64;
            out[j * nx + x] = dx * dx + f[p];
        }
    }
    out
}

/// Distance in mm as scipy gives it: sqrt of the squared cell distance, times the step.
#[inline]
pub fn mm(d2: i64, step: f64) -> f64 {
    (d2 as f64).sqrt() * step
}

/// binary_dilation by disk(r) (cells with x^2 + y^2 <= r^2 + 1e-9), border value 0.
pub fn dilate_disk(set: &[bool], nx: usize, ny: usize, r: f64) -> Vec<bool> {
    let lim = r * r + 1e-9;
    let n = r.ceil() as i64;
    if !set.iter().any(|&b| b) {
        return vec![false; nx * ny];
    }
    sq_edt(set, nx, ny)
        .into_iter()
        .map(|d2| d2 != INF && d2 <= 2 * n * n && (d2 as f64) <= lim)
        .collect()
}
