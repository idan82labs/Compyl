//! Jacobians of points and frames in world axes, and their velocity-product terms `J̇q̇`,
//! from the com-based quantities of the position and velocity stages (`cdof`, `cvel`,
//! `cdof_dot`).

use crate::data::Data;
use crate::math::{add3, cross, sub3, V3};
use crate::model::Model;
use crate::spatial::Motion;

/// Last dof of `body` or of its nearest ancestor that has dofs (`None` if the chain to the
/// world has no dofs). Following [`crate::model::Dof::parent`] from it visits every dof that
/// moves the body.
pub fn chain_tip(m: &Model, mut body: usize) -> Option<usize> {
    while body != 0 {
        let b = &m.bodies[body];
        if b.dofnum > 0 {
            return Some(b.dofadr + b.dofnum - 1);
        }
        body = b.parent;
    }
    None
}

/// Accumulate `scale · J` of the world point `p` on `body` into `jp` (3 rows × nv, row-major)
/// and, if given, `scale · J_rot` into `jr`.
pub fn add_point_jac(
    m: &Model,
    d: &Data,
    body: usize,
    p: &V3,
    scale: f64,
    jp: &mut [f64],
    mut jr: Option<&mut [f64]>,
) {
    let nv = m.nv;
    let r = sub3(p, &d.subtree_com[m.bodies[body].root]);
    let mut k = chain_tip(m, body);
    while let Some(i) = k {
        let c = &d.cdof[i];
        let w = [c[0], c[1], c[2]];
        let v = add3(&[c[3], c[4], c[5]], &cross(&w, &r));
        for a in 0..3 {
            jp[a * nv + i] += scale * v[a];
        }
        if let Some(jr) = jr.as_deref_mut() {
            for a in 0..3 {
                jr[a * nv + i] += scale * w[a];
            }
        }
        k = m.dofs[i].parent;
    }
}

/// Velocity-product (bias) spatial accelerations `Σ cdof_dot · q̇` of every body, without
/// gravity and with zero `q̈` (com-based, like `cacc` of the RNE forward pass).
pub fn bias_acc(m: &Model, d: &Data, out: &mut [Motion]) {
    out[0] = [0.0; 6];
    for i in 1..m.nbody() {
        let b = &m.bodies[i];
        let mut a = out[b.parent];
        for k in b.dofadr..b.dofadr + b.dofnum {
            let v = d.qvel[k];
            for (x, y) in a.iter_mut().zip(d.cdof_dot[k].iter()) {
                *x += y * v;
            }
        }
        out[i] = a;
    }
}

/// Velocity and classical bias acceleration (`J̇q̇`) of the world point `p` on `body`, and
/// the body's angular velocity and angular bias acceleration.
pub struct PointKin {
    pub vel: V3,
    pub acc: V3,
    pub omega: V3,
    pub alpha: V3,
}

pub fn point_kin(m: &Model, d: &Data, cacc: &[Motion], body: usize, p: &V3) -> PointKin {
    let r = sub3(p, &d.subtree_com[m.bodies[body].root]);
    let cv = &d.cvel[body];
    let ca = &cacc[body];
    let omega = [cv[0], cv[1], cv[2]];
    let alpha = [ca[0], ca[1], ca[2]];
    let vel = add3(&[cv[3], cv[4], cv[5]], &cross(&omega, &r));
    // classical acceleration of a body-fixed point: a_o + α × r + ω × v_p
    let acc = add3(
        &add3(&[ca[3], ca[4], ca[5]], &cross(&alpha, &r)),
        &cross(&omega, &vel),
    );
    PointKin {
        vel,
        acc,
        omega,
        alpha,
    }
}
