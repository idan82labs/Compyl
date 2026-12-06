//! Spatial (6D) algebra in MuJoCo's "com-based" convention.
//!
//! Every spatial quantity of a kinematic tree is expressed in **world axes at one reference
//! point `o`**: the centre of mass of the whole tree (`subtree_com` of its root body). A motion
//! vector is `[ω; v_o]` (angular velocity; linear velocity of the body point that coincides
//! with `o`), a force vector `[n_o; f]` (moment about `o`; force). With a fixed reference point
//! there are no frame transforms between bodies: a child's velocity is its parent's plus
//! `S q̇` (Featherstone 2008, §2.13 "ground coordinates"). A single reference per tree, at its
//! centre of mass, keeps lever arms short and the arithmetic well conditioned.
//!
//! A rigid-body inertia about `o` is stored in 10 numbers (MuJoCo's `cinert`):
//! `[Ixx Iyy Izz Ixy Ixz Iyz | hx hy hz | m]` with `I` the rotational inertia about `o`
//! and `h = m (c − o)` the first moment of mass.

use crate::math::{cross, M3, V3};

pub type Motion = [f64; 6];
pub type Force = [f64; 6];
pub type Inertia10 = [f64; 10];

/// `I · v` for a 10-number rigid-body inertia: `n = I ω + h × v`, `f = m v − h × ω`.
#[inline]
pub fn mul_inert_vec(i: &Inertia10, v: &Motion) -> Force {
    [
        i[0] * v[0] + i[3] * v[1] + i[4] * v[2] - i[8] * v[4] + i[7] * v[5],
        i[3] * v[0] + i[1] * v[1] + i[5] * v[2] + i[8] * v[3] - i[6] * v[5],
        i[4] * v[0] + i[5] * v[1] + i[2] * v[2] - i[7] * v[3] + i[6] * v[4],
        i[8] * v[1] - i[7] * v[2] + i[9] * v[3],
        i[6] * v[2] - i[8] * v[0] + i[9] * v[4],
        i[7] * v[0] - i[6] * v[1] + i[9] * v[5],
    ]
}

/// Motion cross product `v ×ᵐ u = [ω×ω_u; ω×v_u + v×ω_u]`.
#[inline]
pub fn cross_motion(v: &Motion, u: &Motion) -> Motion {
    [
        -v[2] * u[1] + v[1] * u[2],
        v[2] * u[0] - v[0] * u[2],
        -v[1] * u[0] + v[0] * u[1],
        -v[2] * u[4] + v[1] * u[5] - v[5] * u[1] + v[4] * u[2],
        v[2] * u[3] - v[0] * u[5] + v[5] * u[0] - v[3] * u[2],
        -v[1] * u[3] + v[0] * u[4] - v[4] * u[0] + v[3] * u[1],
    ]
}

/// Force cross product `v ×* f = [ω×n + v×f; ω×f]`.
#[inline]
pub fn cross_force(v: &Motion, f: &Force) -> Force {
    [
        -v[2] * f[1] + v[1] * f[2] - v[5] * f[4] + v[4] * f[5],
        v[2] * f[0] - v[0] * f[2] + v[5] * f[3] - v[3] * f[5],
        -v[1] * f[0] + v[0] * f[1] - v[4] * f[3] + v[3] * f[4],
        -v[2] * f[4] + v[1] * f[5],
        v[2] * f[3] - v[0] * f[5],
        -v[1] * f[3] + v[0] * f[4],
    ]
}

#[inline]
pub fn dot6(a: &[f64; 6], b: &[f64; 6]) -> f64 {
    // summation order of MuJoCo's dot product, so near-cancelling sums round alike
    ((a[0] * b[0] + a[2] * b[2]) + (a[1] * b[1] + a[3] * b[3])) + (a[4] * b[4] + a[5] * b[5])
}

#[inline]
pub fn add6(a: &[f64; 6], b: &[f64; 6]) -> [f64; 6] {
    [
        a[0] + b[0],
        a[1] + b[1],
        a[2] + b[2],
        a[3] + b[3],
        a[4] + b[4],
        a[5] + b[5],
    ]
}

#[inline]
pub fn scl6(a: &[f64; 6], s: f64) -> [f64; 6] {
    [a[0] * s, a[1] * s, a[2] * s, a[3] * s, a[4] * s, a[5] * s]
}

/// Motion subspace of a rotation about `axis` through a point at `offset = o − anchor`
/// from the anchor: `[axis; axis × offset]`. `offset = None` gives a translation `[0; axis]`.
#[inline]
pub fn dof_com(axis: &V3, offset: Option<&V3>) -> Motion {
    match offset {
        Some(off) => {
            let l = cross(axis, off);
            [axis[0], axis[1], axis[2], l[0], l[1], l[2]]
        }
        None => [0.0, 0.0, 0.0, axis[0], axis[1], axis[2]],
    }
}

/// Rigid-body inertia about `o` from principal moments `inert`, principal axes `mat`
/// (world, row-major), centre-of-mass offset `dif = c − o` and mass.
pub fn inert_com(inert: &V3, mat: &M3, dif: &V3, mass: f64) -> Inertia10 {
    // R diag(I) Rᵀ
    let mut r = [0.0; 10];
    // same operation order as MuJoCo's mju_inertCom: t = diag(I) Rᵀ, then R t
    let e = |i: usize, j: usize| -> f64 {
        mat[3 * i] * (mat[3 * j] * inert[0])
            + mat[3 * i + 1] * (mat[3 * j + 1] * inert[1])
            + mat[3 * i + 2] * (mat[3 * j + 2] * inert[2])
    };
    r[0] = e(0, 0);
    r[1] = e(1, 1);
    r[2] = e(2, 2);
    r[3] = e(0, 1);
    r[4] = e(0, 2);
    r[5] = e(1, 2);
    // parallel axis: + m (|d|² E − d dᵀ)
    r[0] += mass * (dif[1] * dif[1] + dif[2] * dif[2]);
    r[1] += mass * (dif[0] * dif[0] + dif[2] * dif[2]);
    r[2] += mass * (dif[0] * dif[0] + dif[1] * dif[1]);
    r[3] -= mass * dif[0] * dif[1];
    r[4] -= mass * dif[0] * dif[2];
    r[5] -= mass * dif[1] * dif[2];
    r[6] = mass * dif[0];
    r[7] = mass * dif[1];
    r[8] = mass * dif[2];
    r[9] = mass;
    r
}

/// Full symmetric 6×6 (row-major) of a 10-number inertia, in `[angular; linear]` order.
pub fn inert_to_6x6(i: &Inertia10) -> [f64; 36] {
    let (h0, h1, h2, m) = (i[6], i[7], i[8], i[9]);
    // n = I ω + [h]× v ; f = −[h]× ω + m v  ([h]× v = h × v)
    let hx = [0.0, -h2, h1, h2, 0.0, -h0, -h1, h0, 0.0];
    let mut a = [0.0; 36];
    let rot = [i[0], i[3], i[4], i[3], i[1], i[5], i[4], i[5], i[2]];
    for r in 0..3 {
        for c in 0..3 {
            a[6 * r + c] = rot[3 * r + c];
            a[6 * r + 3 + c] = hx[3 * r + c];
            a[6 * (3 + r) + c] = -hx[3 * r + c];
        }
        a[6 * (3 + r) + 3 + r] = m;
    }
    a
}
