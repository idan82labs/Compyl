//! Small fixed-size linear algebra on plain arrays.
//!
//! Conventions (the same as MuJoCo, so states and model data can be exchanged without
//! conversion):
//! * vectors are `[f64; 3]`; 3×3 matrices are row-major `[f64; 9]`;
//! * quaternions are `[w, x, y, z]`, Hamilton product, unit norm, `q` rotates a vector from the
//!   local frame into the parent frame (`v_parent = q ⊗ v_local ⊗ q⁻¹`);
//! * spatial vectors are `[angular(3); linear(3)]` (see [`crate::spatial`]).
//!
//! Transcendental functions come from the pure-Rust `libm` crate so that results are
//! bit-identical on every platform. Nothing here contracts `a*b + c` into a fused multiply-add.

/// Smallest value treated as non-zero (MuJoCo's `mjMINVAL`).
pub const MINVAL: f64 = 1e-15;
/// π.
pub const PI: f64 = std::f64::consts::PI;

pub type V3 = [f64; 3];
pub type M3 = [f64; 9];
pub type Quat = [f64; 4];

#[inline]
pub fn sin(x: f64) -> f64 {
    libm::sin(x)
}
#[inline]
pub fn cos(x: f64) -> f64 {
    libm::cos(x)
}
#[inline]
pub fn atan2(y: f64, x: f64) -> f64 {
    libm::atan2(y, x)
}
#[inline]
pub fn exp(x: f64) -> f64 {
    libm::exp(x)
}
#[inline]
pub fn tan(x: f64) -> f64 {
    libm::tan(x)
}
#[inline]
pub fn sqrt(x: f64) -> f64 {
    x.sqrt()
}

#[inline]
pub fn add3(a: &V3, b: &V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
pub fn sub3(a: &V3, b: &V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
pub fn scl3(a: &V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
#[inline]
pub fn dot3(a: &V3, b: &V3) -> f64 {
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
pub fn norm3(a: &V3) -> f64 {
    sqrt(dot3(a, a))
}

/// Normalise in place; returns the original norm. Below [`MINVAL`] the vector becomes x̂.
pub fn normalize3(a: &mut V3) -> f64 {
    let n = norm3(a);
    if n < MINVAL {
        *a = [1.0, 0.0, 0.0];
    } else {
        let s = 1.0 / n;
        a[0] *= s;
        a[1] *= s;
        a[2] *= s;
    }
    n
}

/// Normalise a quaternion in place; returns the original norm. Below [`MINVAL`] it becomes
/// the identity.
pub fn normalize4(q: &mut Quat) -> f64 {
    let n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if n < MINVAL {
        *q = [1.0, 0.0, 0.0, 0.0];
    } else if (n - 1.0).abs() > MINVAL {
        let s = 1.0 / n;
        q[0] *= s;
        q[1] *= s;
        q[2] *= s;
        q[3] *= s;
    }
    n
}

/// Hamilton product `a ⊗ b`.
#[inline]
pub fn mul_quat(a: &Quat, b: &Quat) -> Quat {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

#[inline]
pub fn neg_quat(q: &Quat) -> Quat {
    [q[0], -q[1], -q[2], -q[3]]
}

/// Rotate `v` by the unit quaternion `q`.
#[inline]
pub fn rot_vec_quat(v: &V3, q: &Quat) -> V3 {
    if v[0] == 0.0 && v[1] == 0.0 && v[2] == 0.0 {
        return [0.0; 3];
    }
    // v + 2w (u × v) + 2 u × (u × v), u = q.xyz
    let u = [q[1], q[2], q[3]];
    let t = cross(&u, v);
    let t2 = [2.0 * t[0], 2.0 * t[1], 2.0 * t[2]];
    let c = cross(&u, &t2);
    [
        v[0] + q[0] * t2[0] + c[0],
        v[1] + q[0] * t2[1] + c[1],
        v[2] + q[0] * t2[2] + c[2],
    ]
}

/// Rotation matrix (row-major) of a unit quaternion.
pub fn quat2mat(q: &Quat) -> M3 {
    if q[0] == 1.0 && q[1] == 0.0 && q[2] == 0.0 && q[3] == 0.0 {
        return [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    }
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let (q00, q01, q02, q03) = (w * w, w * x, w * y, w * z);
    let (q11, q12, q13) = (x * x, x * y, x * z);
    let (q22, q23, q33) = (y * y, y * z, z * z);
    [
        q00 + q11 - q22 - q33,
        2.0 * (q12 - q03),
        2.0 * (q13 + q02),
        2.0 * (q12 + q03),
        q00 - q11 + q22 - q33,
        2.0 * (q23 - q01),
        2.0 * (q13 - q02),
        2.0 * (q23 + q01),
        q00 - q11 - q22 + q33,
    ]
}

/// Unit quaternion of a proper rotation matrix (row-major).
pub fn mat2quat(m: &M3) -> Quat {
    let tr = m[0] + m[4] + m[8];
    let mut q = if tr > 0.0 {
        let s = sqrt(tr + 1.0) * 2.0;
        [
            0.25 * s,
            (m[7] - m[5]) / s,
            (m[2] - m[6]) / s,
            (m[3] - m[1]) / s,
        ]
    } else if m[0] > m[4] && m[0] > m[8] {
        let s = sqrt(1.0 + m[0] - m[4] - m[8]) * 2.0;
        [
            (m[7] - m[5]) / s,
            0.25 * s,
            (m[1] + m[3]) / s,
            (m[2] + m[6]) / s,
        ]
    } else if m[4] > m[8] {
        let s = sqrt(1.0 + m[4] - m[0] - m[8]) * 2.0;
        [
            (m[2] - m[6]) / s,
            (m[1] + m[3]) / s,
            0.25 * s,
            (m[5] + m[7]) / s,
        ]
    } else {
        let s = sqrt(1.0 + m[8] - m[0] - m[4]) * 2.0;
        [
            (m[3] - m[1]) / s,
            (m[2] + m[6]) / s,
            (m[5] + m[7]) / s,
            0.25 * s,
        ]
    };
    normalize4(&mut q);
    q
}

/// Quaternion of a rotation by `angle` about the unit `axis`.
#[inline]
pub fn axis_angle_quat(axis: &V3, angle: f64) -> Quat {
    if angle == 0.0 {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let s = sin(angle * 0.5);
    [cos(angle * 0.5), axis[0] * s, axis[1] * s, axis[2] * s]
}

/// Rotation vector of a quaternion (angle in (−π, π]) divided by `dt`.
pub fn quat2vel(q: &Quat, dt: f64) -> V3 {
    let mut axis = [q[1], q[2], q[3]];
    let sin_a_2 = normalize3(&mut axis);
    let mut speed = 2.0 * atan2(sin_a_2, q[0]);
    if speed > PI {
        speed -= 2.0 * PI;
    }
    speed /= dt;
    scl3(&axis, speed)
}

/// `log(qb⁻¹ ⊗ qa)` as a rotation vector (expressed in `qb`'s frame).
pub fn sub_quat(qa: &Quat, qb: &Quat) -> V3 {
    let d = mul_quat(&neg_quat(qb), qa);
    quat2vel(&d, 1.0)
}

/// Integrate a quaternion by the body-frame angular velocity `vel` over `scale` seconds:
/// `q ← normalize(q) ⊗ exp(vel·scale)`.
pub fn quat_integrate(q: &mut Quat, vel: &V3, scale: f64) {
    let mut axis = *vel;
    let angle = scale * normalize3(&mut axis);
    let qrot = axis_angle_quat(&axis, angle);
    normalize4(q);
    *q = mul_quat(q, &qrot);
}

/// Quaternion that rotates ẑ onto `vec`.
pub fn quat_z2vec(vec: &V3) -> Quat {
    let mut v = *vec;
    if normalize3(&mut v) < MINVAL {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let z = [0.0, 0.0, 1.0];
    let mut axis = cross(&z, &v);
    let s = normalize3(&mut axis);
    if s < MINVAL {
        // parallel or anti-parallel
        if v[2] < 0.0 {
            return [0.0, 1.0, 0.0, 0.0];
        }
        return [1.0, 0.0, 0.0, 0.0];
    }
    let a = atan2(s, dot3(&z, &v));
    axis_angle_quat(&axis, a)
}

#[inline]
pub fn mat_vec(m: &M3, v: &V3) -> V3 {
    [
        m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
        m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
        m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
    ]
}

#[inline]
pub fn mat_t_vec(m: &M3, v: &V3) -> V3 {
    [
        m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
        m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
        m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
    ]
}

pub fn mat_mul(a: &M3, b: &M3) -> M3 {
    let mut r = [0.0; 9];
    for i in 0..3 {
        for j in 0..3 {
            r[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
        }
    }
    r
}

pub fn transpose(a: &M3) -> M3 {
    [a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]]
}

/// `R diag(d) Rᵀ` as a full symmetric matrix.
pub fn rotate_diag(r: &M3, d: &V3) -> M3 {
    let mut out = [0.0; 9];
    for i in 0..3 {
        for j in 0..3 {
            out[3 * i + j] = r[3 * i] * d[0] * r[3 * j]
                + r[3 * i + 1] * d[1] * r[3 * j + 1]
                + r[3 * i + 2] * d[2] * r[3 * j + 2];
        }
    }
    out
}

/// Eigen-decomposition of a symmetric 3×3 matrix by cyclic Jacobi rotations.
/// Returns `(eigenvalues, R)` with `A = R diag(λ) Rᵀ`, eigenvalues sorted in decreasing
/// order (MuJoCo's convention for principal inertias), `R` a proper rotation.
pub fn eig3_sym(a: &M3) -> (V3, M3) {
    let mut m = *a;
    let mut v = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    for _sweep in 0..64 {
        let off = m[1] * m[1] + m[2] * m[2] + m[5] * m[5];
        let diag = m[0] * m[0] + m[4] * m[4] + m[8] * m[8];
        if off <= 1e-36 * diag || off == 0.0 {
            break;
        }
        for &(p, q) in &[(0usize, 1usize), (0, 2), (1, 2)] {
            let apq = m[3 * p + q];
            if apq == 0.0 {
                continue;
            }
            let app = m[3 * p + p];
            let aqq = m[3 * q + q];
            let theta = (aqq - app) / (2.0 * apq);
            let t = theta.signum() / (theta.abs() + sqrt(theta * theta + 1.0));
            let t = if theta == 0.0 { 1.0 } else { t };
            let c = 1.0 / sqrt(t * t + 1.0);
            let s = t * c;
            // m ← Jᵀ m J with J the rotation in the (p, q) plane
            for k in 0..3 {
                let mkp = m[3 * k + p];
                let mkq = m[3 * k + q];
                m[3 * k + p] = c * mkp - s * mkq;
                m[3 * k + q] = s * mkp + c * mkq;
            }
            for k in 0..3 {
                let mpk = m[3 * p + k];
                let mqk = m[3 * q + k];
                m[3 * p + k] = c * mpk - s * mqk;
                m[3 * q + k] = s * mpk + c * mqk;
            }
            for k in 0..3 {
                let vkp = v[3 * k + p];
                let vkq = v[3 * k + q];
                v[3 * k + p] = c * vkp - s * vkq;
                v[3 * k + q] = s * vkp + c * vkq;
            }
        }
    }
    let mut idx = [0usize, 1, 2];
    let ev = [m[0], m[4], m[8]];
    idx.sort_by(|&i, &j| ev[j].total_cmp(&ev[i]));
    let vals = [ev[idx[0]], ev[idx[1]], ev[idx[2]]];
    let mut r = [0.0; 9];
    for (col, &i) in idx.iter().enumerate() {
        for row in 0..3 {
            r[3 * row + col] = v[3 * row + i];
        }
    }
    // make it a proper rotation
    let c0 = [r[0], r[3], r[6]];
    let c1 = [r[1], r[4], r[7]];
    let c2 = [r[2], r[5], r[8]];
    if dot3(&cross(&c0, &c1), &c2) < 0.0 {
        r[2] = -r[2];
        r[5] = -r[5];
        r[8] = -r[8];
    }
    (vals, r)
}
