//! CPython's math.hypot for two finite arguments (Modules/mathmodule.c, vector_norm), bit for bit.
//!
//! The libm hypot differs from CPython's in the last bit for about 0.6 % of the A* heuristic inputs, which is enough
//! to change the tie-breaking of the search; this port keeps the Rust paths equal to the Python ones.

#[inline]
fn frexp_exp(x: f64) -> i32 {
    // x finite and > 0. Exponent e such that x = m * 2^e with 0.5 <= m < 1.
    let bits = x.to_bits();
    let raw = ((bits >> 52) & 0x7ff) as i32;
    if raw == 0 {
        // Subnormal: scale into the normal range first.
        let y = x * f64::from_bits(0x4350000000000000); // 2^54
        return frexp_exp(y) - 54;
    }
    raw - 1022
}

#[inline]
fn ldexp_one(e: i32) -> f64 {
    // 2^e for -1022 <= e <= 1023.
    f64::from_bits(((e + 1023) as u64) << 52)
}

#[inline]
fn dl_mul(x: f64, y: f64) -> (f64, f64) {
    let z = x * y;
    let zz = x.mul_add(y, -z);
    (z, zz)
}

#[inline]
fn dl_fast_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    let y = (a - x) + b;
    (x, y)
}

fn vector_norm(vec: &mut [f64], max: f64) -> f64 {
    if max == 0.0 || vec.len() <= 1 {
        return max;
    }
    let max_e = frexp_exp(max);
    if max_e < -1023 {
        let dbl_min = f64::MIN_POSITIVE;
        for v in vec.iter_mut() {
            *v /= dbl_min;
        }
        return dbl_min * vector_norm(vec, max / dbl_min);
    }
    let scale = ldexp_one(-max_e);
    let (mut csum, mut frac1, mut frac2) = (1.0f64, 0.0f64, 0.0f64);
    for &v in vec.iter() {
        let x = v * scale;
        let (hi, lo) = dl_mul(x, x);
        let (s, t) = dl_fast_sum(csum, hi);
        csum = s;
        frac1 += lo;
        frac2 += t;
    }
    let mut h = (csum - 1.0 + (frac1 + frac2)).sqrt();
    let (hi, lo) = dl_mul(-h, h);
    let (s, t) = dl_fast_sum(csum, hi);
    csum = s;
    frac1 += lo;
    frac2 += t;
    let x = csum - 1.0 + (frac1 + frac2);
    h += x / (2.0 * h);
    h / scale
}

/// math.hypot(a, b) of CPython 3.11 to 3.14, for finite a and b.
pub fn hypot(a: f64, b: f64) -> f64 {
    let mut v = [a.abs(), b.abs()];
    let max = v[0].max(v[1]);
    vector_norm(&mut v, max)
}
