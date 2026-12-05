//! Model-level kinematic helpers: point Jacobians, generalised forces of point forces, and
//! finite-difference derivatives of the recursive Newton–Euler inverse dynamics.

use crate::idyn::model::Model;
use crate::idyn::rnea::{self, ExtForce};
use crate::math::{Pose, V3};
use crate::wbto::traj::{chan_dof, exp3, q_of, split_q};

/// Channels on the path from the base to body `b` (base channel 0 first, then descendants).
pub fn chain(model: &Model, b: usize) -> Vec<usize> {
    let mut out = Vec::new();
    let mut i = Some(b);
    while let Some(x) = i {
        out.push(x);
        i = model.bodies[x].parent;
    }
    out.reverse();
    out
}

/// Jacobian of a world point fixed to body `b` with respect to the generalised tangent
/// (3 × nv, row-major): base translation `I`, base rotation and every ancestor ball joint
/// `−[p − o_i]× R_i` (right-perturbation in body axes).
pub fn point_jac(model: &Model, poses: &[Pose], b: usize, p: V3, out: &mut [f64]) {
    let nv = model.nv;
    out.iter_mut().for_each(|x| *x = 0.0);
    for r in 0..3 {
        out[r * nv + r] = 1.0;
    }
    for c in chain(model, b) {
        let d = chan_dof(model, c);
        let rot = poses[c].rotation;
        let r = p - poses[c].translation;
        for j in 0..3 {
            let mut e = V3::ZERO;
            e[j] = 1.0;
            // dp = (R e) × r
            let col = rot.mul_vec3(e).cross(r);
            out[d + j] = col.x;
            out[nv + d + j] = col.y;
            out[2 * nv + d + j] = col.z;
        }
    }
}

/// Generalised force `Jᵀf` of a world force `f` at world point `p` on body `b` (MuJoCo
/// `qfrc` layout: base `[F; τ_local]`, joints moment in child axes).
pub fn gen_force(model: &Model, poses: &[Pose], b: usize, p: V3, f: V3, out: &mut [f64]) {
    out.iter_mut().for_each(|x| *x = 0.0);
    out[0] = f.x;
    out[1] = f.y;
    out[2] = f.z;
    for c in chain(model, b) {
        let d = chan_dof(model, c);
        let m = (p - poses[c].translation).cross(f);
        let t = poses[c].rotation.inverse().mul_vec3(m);
        out[d] = t.x;
        out[d + 1] = t.y;
        out[d + 2] = t.z;
    }
}

/// A force applied at a point fixed to a body (body-frame point).
#[derive(Clone, Copy, Debug)]
pub struct BodyForce {
    pub body: usize,
    pub local: V3,
    pub force: V3,
}

fn ext_of(poses: &[Pose], fs: &[BodyForce]) -> Vec<ExtForce> {
    fs.iter()
        .map(|f| ExtForce {
            body: f.body,
            point: poses[f.body].transform_point(f.local),
            force: f.force,
        })
        .collect()
}

/// Inverse dynamics with body-fixed point forces.
pub fn id(model: &Model, q: &[f64], v: &[f64], a: &[f64], fs: &[BodyForce]) -> Vec<f64> {
    let k = rnea::kinematics(model, q, v, a);
    let ext = ext_of(&k.pose, fs);
    rnea::rnea_kin(model, &k, a, &ext, true)
}

/// Derivatives of [`id`]: `∂τ/∂q` (tangent, right-perturbation; forces stay attached to their
/// body points), `∂τ/∂v` and `∂τ/∂a = M(q)`, all `nv × nv` row-major, by forward
/// differences except `M`, which is exact.
pub struct IdDerivs {
    pub tau: Vec<f64>,
    pub dq: Vec<f64>,
    pub dv: Vec<f64>,
    pub da: Vec<f64>,
}

pub fn id_derivs(model: &Model, q: &[f64], v: &[f64], a: &[f64], fs: &[BodyForce]) -> IdDerivs {
    let nv = model.nv;
    let tau = id(model, q, v, a, fs);
    let mut dq = vec![0.0; nv * nv];
    let mut dv = vec![0.0; nv * nv];
    let (p0, r0) = split_q(model, q);
    let hq = 1e-7;
    for col in 0..nv {
        let qp = if col < 3 {
            let mut p = p0;
            p[col] += hq;
            q_of(model, p, |c| r0[c])
        } else {
            // Which channel owns this dof.
            let c = (0..r0.len())
                .find(|&c| {
                    let d = chan_dof(model, c);
                    col >= d && col < d + 3
                })
                .unwrap_or(0);
            let d = chan_dof(model, c);
            let mut e = V3::ZERO;
            e[col - d] = hq;
            q_of(model, p0, |i| if i == c { r0[i] * exp3(e) } else { r0[i] })
        };
        let t = id(model, &qp, v, a, fs);
        for r in 0..nv {
            dq[r * nv + col] = (t[r] - tau[r]) / hq;
        }
    }
    let k = rnea::kinematics(model, q, v, a);
    let ext = ext_of(&k.pose, fs);
    let mut vp = v.to_vec();
    for col in 0..nv {
        let h = 1e-6 * (1.0 + v[col].abs());
        vp[col] = v[col] + h;
        let kk = rnea::kinematics(model, q, &vp, a);
        let t = rnea::rnea_kin(model, &kk, a, &ext, true);
        vp[col] = v[col];
        for r in 0..nv {
            dv[r * nv + col] = (t[r] - tau[r]) / h;
        }
    }
    let da = rnea::mass_matrix(model, q);
    IdDerivs { tau, dq, dv, da }
}
