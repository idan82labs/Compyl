//! Small vector helpers on plain arrays, in MuJoCo's layout: vectors `[f64; 3]`, row-major
//! 3×3 matrices `[f64; 9]` whose columns are the frame axes, quaternions `[w, x, y, z]`.
//!
//! Nothing here contracts `a*b + c` into a fused multiply-add, and square roots and
//! trigonometry come from `libm`, so results are bit-identical on every platform.

pub use forma_dyn::math::{Quat, M3, MINVAL, V3};

/// MuJoCo's `mjMAXVAL`.
pub const MAXVAL: f64 = 1e10;

#[inline]
pub fn sqrt(x: f64) -> f64 {
    libm::sqrt(x)
}
#[inline]
pub fn add(a: &V3, b: &V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
pub fn sub(a: &V3, b: &V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
pub fn scl(a: &V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
/// `a + s·b`.
#[inline]
pub fn add_scl(a: &V3, b: &V3, s: f64) -> V3 {
    [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s]
}
#[inline]
pub fn dot(a: &V3, b: &V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
pub fn cross(a: &V3, b: &V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
#[inline]
pub fn norm(a: &V3) -> f64 {
    sqrt(dot(a, a))
}
#[inline]
pub fn dist(a: &V3, b: &V3) -> f64 {
    norm(&sub(a, b))
}
/// Normalise in place as MuJoCo's `mju_normalize3` does (`[1, 0, 0]` below `MINVAL`); returns
/// the norm before normalisation.
#[inline]
pub fn normalize(v: &mut V3) -> f64 {
    let n = norm(v);
    if n < MINVAL {
        *v = [1.0, 0.0, 0.0];
    } else {
        let inv = 1.0 / n;
        v[0] *= inv;
        v[1] *= inv;
        v[2] *= inv;
    }
    n
}
#[inline]
pub fn normalized(v: &V3) -> V3 {
    let mut r = *v;
    normalize(&mut r);
    r
}
/// `m·v`.
#[inline]
pub fn mul_mv(m: &M3, v: &V3) -> V3 {
    [
        m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
        m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
        m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
    ]
}
/// `mᵀ·v`.
#[inline]
pub fn mul_mtv(m: &M3, v: &V3) -> V3 {
    [
        m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
        m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
        m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
    ]
}
/// `a·b`.
pub fn mul_mm(a: &M3, b: &M3) -> M3 {
    let mut r = [0.0; 9];
    for i in 0..3 {
        for j in 0..3 {
            r[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
        }
    }
    r
}
/// `aᵀ·b`.
pub fn mul_mtm(a: &M3, b: &M3) -> M3 {
    let mut r = [0.0; 9];
    for i in 0..3 {
        for j in 0..3 {
            r[3 * i + j] = a[i] * b[j] + a[3 + i] * b[3 + j] + a[6 + i] * b[6 + j];
        }
    }
    r
}
pub fn transpose(a: &M3) -> M3 {
    [a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]]
}
/// Column `k` of `m` (axis `k` of the frame).
#[inline]
pub fn col(m: &M3, k: usize) -> V3 {
    [m[k], m[3 + k], m[6 + k]]
}
pub const IDENTITY: M3 = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

#[inline]
pub fn clip(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

/// Complete a contact frame from its first row (the normal) and an optional second row,
/// exactly as MuJoCo's `mju_makeFrame` (4.1): rows are normal, tangent 1, tangent 2.
pub fn make_frame(frame: &mut [f64; 9]) {
    let mut x = [frame[0], frame[1], frame[2]];
    normalize(&mut x);
    frame[0] = x[0];
    frame[1] = x[1];
    frame[2] = x[2];
    let mut y = [frame[3], frame[4], frame[5]];
    if dot(&y, &y) < 0.25 {
        y = [0.0; 3];
        if frame[1] < 0.5 && frame[1] > -0.5 {
            y[1] = 1.0;
        } else {
            y[2] = 1.0;
        }
    }
    let eps_sqr = MINVAL * MINVAL;
    let tmp = cross(&x, &y);
    if dot(&tmp, &tmp) < eps_sqr {
        let mut z;
        let mut norm2 = x[1] * x[1] + x[2] * x[2];
        if norm2 >= eps_sqr {
            z = [0.0, x[2], -x[1]];
        } else {
            z = [-x[2], 0.0, x[0]];
            norm2 = x[0] * x[0] + x[2] * x[2];
        }
        let inv = 1.0 / sqrt(norm2);
        z = scl(&z, inv);
        let y2 = cross(&z, &x);
        frame[3..6].copy_from_slice(&y2);
        frame[6..9].copy_from_slice(&z);
    } else {
        let y2 = cross(&tmp, &x);
        let inv = 1.0 / sqrt(dot(&y2, &y2));
        let y2 = scl(&y2, inv);
        let z = cross(&x, &y2);
        frame[3..6].copy_from_slice(&y2);
        frame[6..9].copy_from_slice(&z);
    }
}

/// Rotation matrix of a unit quaternion `[w x y z]` (MuJoCo's `mju_quat2Mat`).
pub fn quat2mat(q: &Quat) -> M3 {
    forma_dyn::math::quat2mat(q)
}
/// Hamilton product.
pub fn mul_quat(a: &Quat, b: &Quat) -> Quat {
    forma_dyn::math::mul_quat(a, b)
}
/// Quaternion of a rotation by `angle` about the unit `axis`.
pub fn axis_angle_quat(axis: &V3, angle: f64) -> Quat {
    let s = libm::sin(0.5 * angle);
    [
        libm::cos(0.5 * angle),
        axis[0] * s,
        axis[1] * s,
        axis[2] * s,
    ]
}
