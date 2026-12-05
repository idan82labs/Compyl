//! Floating-base recursive Newton–Euler inverse dynamics (Featherstone 2008, ch. 5 and 9;
//! R3 §5.4), written with world-frame vectors.
//!
//! Generalised coordinates follow MuJoCo exactly so states and forces can be exchanged
//! without conversion:
//! * qpos: base `[x y z qw qx qy qz]` (body origin, `world_from_base`), then per ball joint
//!   `[qw qx qy qz]` (rotation of the body relative to its rest frame in the parent);
//! * qvel/qacc: base `[v; ω]` with `v` the world-frame velocity of the base origin and `ω` the
//!   angular velocity in base axes, then per ball joint the relative angular velocity in the
//!   child's axes; qacc is the time derivative of qvel;
//! * generalised force: base `[F; τ]` with `F` the world-frame force at the base origin and
//!   `τ` the moment about the base origin in base axes; per ball joint the moment the parent
//!   applies to the child about the joint centre, in child axes.
//!
//! Forward pass (root to leaves, body origin `p`, rotation `R`, `r = p_i − p_parent`):
//! `ω_i = ω_p + R_i ω̂_i`, `v_i = v_p + ω_p × r`, `α_i = α_p + R_i ω̂̇_i + ω_p × (R_i ω̂_i)`,
//! `a_i = a_p + α_p × r + ω_p × (ω_p × r)`, with the gravity trick `a_0 = v̇_0 − g`.
//! Body wrench about its origin: `F = m a_c`, `M = I_w α + ω × I_w ω + d × F` (`d` = COM
//! offset). External forces are subtracted, then the backward pass accumulates children:
//! `F_p += F_i`, `M_p += M_i + r × F_i`. Ball joint torque `τ_i = R_iᵀ M_i + armature·ω̂̇_i`.

use crate::idyn::model::{get_quat, Model};
use crate::math::{Pose, Quat, M3, V3};

/// A force applied to a body at a world point (e.g. a contact force).
#[derive(Clone, Copy, Debug)]
pub struct ExtForce {
    pub body: usize,
    pub point: V3,
    pub force: V3,
}

/// World kinematics of every body for one state.
#[derive(Clone, Debug)]
pub struct BodyKin {
    pub pose: Vec<Pose>,
    /// Angular velocity (world).
    pub omega: Vec<V3>,
    /// Linear velocity of the body origin (world).
    pub vel: Vec<V3>,
    /// Angular acceleration (world).
    pub alpha: Vec<V3>,
    /// Linear acceleration of the body origin (world), *without* the gravity shift.
    pub acc: Vec<V3>,
    /// Relative angular velocity of each ball joint in world axes (`R_i ω̂_i`).
    pub w_rel: Vec<V3>,
}

fn v3(s: &[f64]) -> V3 {
    V3::new(s[0], s[1], s[2])
}

/// World pose of every body.
pub fn fk(model: &Model, q: &[f64]) -> Vec<Pose> {
    let mut out: Vec<Pose> = Vec::with_capacity(model.bodies.len());
    for (i, b) in model.bodies.iter().enumerate() {
        let a = b.qpos_adr;
        let pose = match b.parent {
            None => Pose::from_parts(v3(&q[a..a + 3]), get_quat(&q[a + 3..a + 7])),
            Some(p) => out[p] * b.rest * Pose::from_rotation(get_quat(&q[a..a + 4])),
        };
        debug_assert_eq!(out.len(), i);
        out.push(pose);
    }
    out
}

/// Forward kinematics with velocities and accelerations (no gravity shift).
pub fn kinematics(model: &Model, q: &[f64], v: &[f64], a: &[f64]) -> BodyKin {
    let pose = fk(model, q);
    let n = model.bodies.len();
    let mut omega = vec![V3::ZERO; n];
    let mut vel = vec![V3::ZERO; n];
    let mut alpha = vec![V3::ZERO; n];
    let mut acc = vec![V3::ZERO; n];
    let mut w_rel = vec![V3::ZERO; n];
    for (i, b) in model.bodies.iter().enumerate() {
        let d = b.dof_adr;
        let rot = pose[i].rotation;
        match b.parent {
            None => {
                vel[i] = v3(&v[d..d + 3]);
                omega[i] = rot.mul_vec3(v3(&v[d + 3..d + 6]));
                acc[i] = v3(&a[d..d + 3]);
                alpha[i] = rot.mul_vec3(v3(&a[d + 3..d + 6]));
            }
            Some(p) => {
                let r = pose[i].translation - pose[p].translation;
                let wr = rot.mul_vec3(v3(&v[d..d + 3]));
                w_rel[i] = wr;
                omega[i] = omega[p] + wr;
                vel[i] = vel[p] + omega[p].cross(r);
                alpha[i] = alpha[p] + rot.mul_vec3(v3(&a[d..d + 3])) + omega[p].cross(wr);
                acc[i] = acc[p] + alpha[p].cross(r) + omega[p].cross(omega[p].cross(r));
            }
        }
    }
    BodyKin {
        pose,
        omega,
        vel,
        alpha,
        acc,
        w_rel,
    }
}

fn world_inertia(rot: Quat, i_local: &M3) -> M3 {
    let r = M3::from_quat(rot);
    r * *i_local * r.transpose()
}

/// Inverse dynamics: the generalised force (MuJoCo `qfrc_inverse` layout) that produces
/// acceleration `a` at state `(q, v)` under gravity and the external forces `ext`.
pub fn rnea(model: &Model, q: &[f64], v: &[f64], a: &[f64], ext: &[ExtForce]) -> Vec<f64> {
    rnea_kin(model, &kinematics(model, q, v, a), a, ext, true)
}

/// [`rnea`] on precomputed kinematics. `gravity = false` drops the gravity term.
pub fn rnea_kin(
    model: &Model,
    k: &BodyKin,
    a: &[f64],
    ext: &[ExtForce],
    gravity: bool,
) -> Vec<f64> {
    let n = model.bodies.len();
    let g = if gravity { model.gravity } else { V3::ZERO };
    let mut force = vec![V3::ZERO; n];
    let mut moment = vec![V3::ZERO; n];
    for (i, b) in model.bodies.iter().enumerate() {
        let pose = k.pose[i];
        let d = pose.rotation.mul_vec3(b.com);
        let w = k.omega[i];
        let al = k.alpha[i];
        // Gravity trick: every body accelerates by −g in the computation.
        let a_c = k.acc[i] - g + al.cross(d) + w.cross(w.cross(d));
        let f = a_c * b.mass;
        let iw = world_inertia(pose.rotation, &b.inertia);
        let n_c = iw * al + w.cross(iw * w);
        force[i] = f;
        moment[i] = n_c + d.cross(f);
    }
    for e in ext {
        if e.body < n {
            let o = k.pose[e.body].translation;
            force[e.body] -= e.force;
            moment[e.body] -= (e.point - o).cross(e.force);
        }
    }
    let mut tau = vec![0.0; model.nv];
    for i in (0..n).rev() {
        let b = &model.bodies[i];
        let rot = k.pose[i].rotation;
        let dof = b.dof_adr;
        match b.parent {
            Some(p) => {
                let t = rot.inverse().mul_vec3(moment[i]);
                let al = v3(&a[dof..dof + 3]);
                let t = t + al * b.armature;
                tau[dof..dof + 3].copy_from_slice(&[t.x, t.y, t.z]);
                let r = k.pose[i].translation - k.pose[p].translation;
                let (fi, mi) = (force[i], moment[i]);
                force[p] += fi;
                moment[p] += mi + r.cross(fi);
            }
            None => {
                let f = force[i];
                let t = rot.inverse().mul_vec3(moment[i]);
                tau[dof..dof + 6].copy_from_slice(&[f.x, f.y, f.z, t.x, t.y, t.z]);
            }
        }
    }
    tau
}

/// Joint-space inertia matrix (row-major `nv × nv`) by unit-acceleration RNEA columns
/// (no gravity, zero velocity).
pub fn mass_matrix(model: &Model, q: &[f64]) -> Vec<f64> {
    let nv = model.nv;
    let zero = vec![0.0; nv];
    let mut m = vec![0.0; nv * nv];
    let mut e = vec![0.0; nv];
    for c in 0..nv {
        e.iter_mut().for_each(|x| *x = 0.0);
        e[c] = 1.0;
        let k = kinematics(model, q, &zero, &e);
        let col = rnea_kin(model, &k, &e, &[], false);
        for r in 0..nv {
            m[r * nv + c] = col[r];
        }
    }
    m
}

/// Forward dynamics `a = M⁻¹(τ − b(q, v) + Jᵀf)` by RNEA and a Cholesky solve. Used by the
/// self-consistency tests; MuJoCo is the independent reference.
pub fn forward(
    model: &Model,
    q: &[f64],
    v: &[f64],
    tau: &[f64],
    ext: &[ExtForce],
) -> Option<Vec<f64>> {
    let nv = model.nv;
    let zero = vec![0.0; nv];
    let bias = rnea(model, q, v, &zero, ext);
    let rhs: Vec<f64> = tau.iter().zip(&bias).map(|(t, b)| t - b).collect();
    let m = mass_matrix(model, q);
    cholesky_solve(&m, &rhs, nv)
}

/// Solve `A x = b` for symmetric positive definite `A` (row-major `n × n`).
pub fn cholesky_solve(a: &[f64], b: &[f64], n: usize) -> Option<Vec<f64>> {
    let mut l = vec![0.0; n * n];
    for i in 0..n {
        for j in 0..=i {
            let mut s = a[i * n + j];
            for k in 0..j {
                s -= l[i * n + k] * l[j * n + k];
            }
            if i == j {
                if s <= 0.0 {
                    return None;
                }
                l[i * n + i] = s.sqrt();
            } else {
                l[i * n + j] = s / l[j * n + j];
            }
        }
    }
    let mut y = vec![0.0; n];
    for i in 0..n {
        let mut s = b[i];
        for k in 0..i {
            s -= l[i * n + k] * y[k];
        }
        y[i] = s / l[i * n + i];
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let mut s = y[i];
        for k in i + 1..n {
            s -= l[k * n + i] * x[k];
        }
        x[i] = s / l[i * n + i];
    }
    Some(x)
}

/// Whole-body centre of mass, its velocity and acceleration (world, without gravity).
pub fn com(model: &Model, k: &BodyKin) -> (V3, V3, V3) {
    let (mut c, mut cv, mut ca) = (V3::ZERO, V3::ZERO, V3::ZERO);
    for (i, b) in model.bodies.iter().enumerate() {
        let d = k.pose[i].rotation.mul_vec3(b.com);
        let w = k.omega[i];
        c += (k.pose[i].translation + d) * b.mass;
        cv += (k.vel[i] + w.cross(d)) * b.mass;
        ca += (k.acc[i] + k.alpha[i].cross(d) + w.cross(w.cross(d))) * b.mass;
    }
    (c / model.mass, cv / model.mass, ca / model.mass)
}

/// Centroidal angular momentum about the COM (world).
pub fn angular_momentum(model: &Model, k: &BodyKin) -> V3 {
    let (c, cv, _) = com(model, k);
    let mut l = V3::ZERO;
    for (i, b) in model.bodies.iter().enumerate() {
        let rot = k.pose[i].rotation;
        let d = rot.mul_vec3(b.com);
        let w = k.omega[i];
        let x = k.pose[i].translation + d - c;
        let vc = k.vel[i] + w.cross(d) - cv;
        l += x.cross(vc) * b.mass + world_inertia(rot, &b.inertia) * w;
    }
    l
}
