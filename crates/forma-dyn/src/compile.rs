//! Compile-time quantities that depend on `qpos0` or `qpos_spring` (MuJoCo's `mj_setConst`):
//! damping of position actuators given as a damping ratio, tendon spring lengths, and the
//! second anchor / relative pose of loop-closure constraints.

use crate::data::Data;
use crate::math::{self, mat_t_vec, mul_quat, neg_quat, Quat, V3};
use crate::model::{BiasType, GainType, Model, Transmission};
use crate::{smooth, Result};

/// Fill the qpos0-dependent constants.
pub fn set_const(m: &mut Model) -> Result<()> {
    let mut d = Data::new(m);
    // qpos0 kinematics and inertia
    d.qpos.copy_from_slice(&m.qpos0);
    smooth::fwd_position(m, &mut d);
    // damping ratio → kv: kv = ratio · 2 · sqrt(kp · m_reflected), m = 1/(mᵀ M⁻¹ m)
    let nv = m.nv;
    let mut mom = vec![0.0; nv];
    for i in 0..m.actuators.len() {
        let a = &m.actuators[i];
        if a.gaintype != GainType::Fixed || a.biastype != BiasType::Affine {
            continue;
        }
        if a.gainprm[0] != -a.biasprm[1] || a.biasprm[2] <= 0.0 {
            continue;
        }
        mom.fill(0.0);
        match a.trn {
            Transmission::Joint(j) => mom[m.joints[j].dofadr] = a.gear,
            Transmission::Tendon(t) => {
                for k in 0..nv {
                    mom[k] = a.gear * d.ten_j[t * nv + k];
                }
            }
        }
        let mut x = mom.clone();
        smooth::solve_m(m, &d, &mut x);
        let w: f64 = mom.iter().zip(&x).map(|(a, b)| a * b).sum();
        let mass = if w > math::MINVAL { 1.0 / w } else { 0.0 };
        let kp = a.gainprm[0];
        let damping = a.biasprm[2] * 2.0 * (kp * mass).sqrt();
        m.actuators[i].biasprm[2] = -damping;
    }
    invweight0(m, &d);
    // tendon spring lengths at qpos_spring
    if m.tendons.iter().any(|t| t.lengthspring == [-1.0, -1.0]) {
        d.qpos.copy_from_slice(&m.qpos_spring);
        smooth::tendon_transmission(m, &mut d);
        for (t, ten) in m.tendons.iter_mut().enumerate() {
            if ten.lengthspring == [-1.0, -1.0] {
                ten.lengthspring = [d.ten_length[t], d.ten_length[t]];
            }
        }
    }
    Ok(())
}

/// MuJoCo's `body_invweight0` / `dof_invweight0`: mean diagonal of `J M⁻¹ Jᵀ` at `qpos0`
/// for each body's COM (translation, rotation) and each joint's dofs. Used only to scale the
/// soft-constraint regulariser of [`crate::model::ConstraintMode::MujocoSoft`]. MuJoCo's
/// shortcut for "simple" bodies (`body_simple == 2`) is not reproduced; it agrees with the
/// general formula when those bodies have no armature.
fn invweight0(m: &mut Model, d: &Data) {
    let nv = m.nv;
    let nb = m.nbody();
    let mut jac = vec![0.0; 6 * nv];
    let mut col = vec![0.0; nv];
    let mut biw = vec![[0.0; 2]; nb];
    for (i, w) in biw.iter_mut().enumerate().skip(1) {
        if crate::jac::chain_tip(m, i).is_none() {
            continue;
        }
        jac.fill(0.0);
        let (jp, jr) = jac.split_at_mut(3 * nv);
        crate::jac::add_point_jac(m, d, i, &d.xipos[i], 1.0, jp, Some(jr));
        let mut a = [0.0; 6];
        for r in 0..6 {
            col.copy_from_slice(&jac[r * nv..(r + 1) * nv]);
            smooth::solve_m(m, d, &mut col);
            a[r] = col
                .iter()
                .zip(&jac[r * nv..(r + 1) * nv])
                .map(|(x, y)| x * y)
                .sum();
        }
        *w = [(a[0] + a[1] + a[2]) / 3.0, (a[3] + a[4] + a[5]) / 3.0];
    }
    let mut diw = vec![0.0; nv];
    for j in &m.joints {
        let n = j.jtype.nv();
        let mut diag = [0.0; 6];
        for (k, dk) in diag.iter_mut().enumerate().take(n) {
            col.fill(0.0);
            col[j.dofadr + k] = 1.0;
            smooth::solve_m(m, d, &mut col);
            *dk = col[j.dofadr + k];
        }
        match n {
            6 => {
                let (t, r) = (
                    (diag[0] + diag[1] + diag[2]) / 3.0,
                    (diag[3] + diag[4] + diag[5]) / 3.0,
                );
                diw[j.dofadr..j.dofadr + 3].fill(t);
                diw[j.dofadr + 3..j.dofadr + 6].fill(r);
            }
            3 => diw[j.dofadr..j.dofadr + 3].fill((diag[0] + diag[1] + diag[2]) / 3.0),
            _ => diw[j.dofadr] = diag[0],
        }
    }
    m.body_invweight0 = biw;
    m.dof_invweight0 = diw;
    let mut tiw = vec![0.0; m.tendons.len()];
    for (t, w) in tiw.iter_mut().enumerate() {
        col.copy_from_slice(&d.ten_j[t * nv..(t + 1) * nv]);
        smooth::solve_m(m, d, &mut col);
        *w = col
            .iter()
            .zip(&d.ten_j[t * nv..(t + 1) * nv])
            .map(|(x, y)| x * y)
            .sum();
    }
    m.tendon_invweight0 = tiw;
    // MuJoCo's stat.meaninertia: mean diagonal of M at qpos0
    let diag: f64 = (0..nv)
        .map(|i| d.qm[m.m_rowadr[i] + m.m_rownnz[i] - 1])
        .sum();
    m.meaninertia = if nv > 0 && diag > 0.0 {
        diag / nv as f64
    } else {
        1.0
    };
}

/// Body poses at `qpos0`.
fn poses0(m: &Model) -> Data {
    let mut d = Data::new(m);
    d.qpos.copy_from_slice(&m.qpos0);
    smooth::kinematics(m, &mut d);
    d
}

/// The point `p1` given in body `b1`'s frame, expressed in body `b2`'s frame at `qpos0`.
pub fn point_in_other_body(m: &Model, b1: usize, p1: &V3, b2: usize) -> V3 {
    let d = poses0(m);
    let w = math::add3(&math::mat_vec(&d.xmat[b1], p1), &d.xpos[b1]);
    mat_t_vec(&d.xmat[b2], &math::sub3(&w, &d.xpos[b2]))
}

/// Weld reference at `qpos0`: the position of `anchor` (body2 frame) in body1's frame and
/// body2's orientation relative to body1 (MuJoCo `mj_setConst`).
pub fn weld_relpose(m: &Model, b1: usize, b2: usize, anchor: &V3) -> (V3, Quat) {
    let d = poses0(m);
    let w = math::add3(&math::mat_vec(&d.xmat[b2], anchor), &d.xpos[b2]);
    let p = mat_t_vec(&d.xmat[b1], &math::sub3(&w, &d.xpos[b1]));
    let mut q = mul_quat(&neg_quat(&d.xquat[b1]), &d.xquat[b2]);
    math::normalize4(&mut q);
    (p, q)
}
