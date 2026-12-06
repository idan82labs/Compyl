//! Tree algorithms of the smooth dynamics: forward kinematics, com-based inertias and motion
//! subspaces, composite-rigid-body inertia (CRBA), the sparse `LᵀDL` factorisation of the
//! joint-space inertia in tree order, velocities, passive forces and recursive Newton–Euler.
//!
//! Sources: Featherstone, *Rigid Body Dynamics Algorithms* (2008): RNEA §5.3, CRBA §6.2, the
//! sparse `LᵀDL` factorisation that preserves the branch-induced sparsity of `H` §6.5 (eq. 6.30
//! and Table 6.3). The com-based ground-coordinate formulation, the multi-joint-per-body
//! convention and the data layout follow MuJoCo's documented pipeline (`mj_kinematics`,
//! `mj_comPos`, `mj_crb`, `mj_factorM`, `mj_comVel`, `mj_rne`; Apache-2.0 source).

use crate::data::Data;
use crate::math::{
    self, add3, axis_angle_quat, mat_vec, mul_quat, normalize4, quat2mat, rot_vec_quat, scl3, sub3,
    sub_quat, MINVAL,
};
use crate::model::{JointType, Model, Transmission};
use crate::spatial::{
    add6, cross_force, cross_motion, dof_com, dot6, inert_com, mul_inert_vec, Motion,
};

/// Forward kinematics: body poses (`xpos`, `xquat`, `xmat`), inertial frames (`xipos`,
/// `ximat`), joint anchors and axes, from `d.qpos`.
pub fn kinematics(m: &Model, d: &mut Data) {
    d.xpos[0] = [0.0; 3];
    d.xquat[0] = [1.0, 0.0, 0.0, 0.0];
    d.xmat[0] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    d.xipos[0] = [0.0; 3];
    d.ximat[0] = d.xmat[0];
    for i in 1..m.nbody() {
        let b = &m.bodies[i];
        let (mut xpos, mut xquat);
        if b.jntnum == 1 && m.joints[b.jntadr].jtype == JointType::Free {
            let j = &m.joints[b.jntadr];
            let a = j.qposadr;
            xpos = [d.qpos[a], d.qpos[a + 1], d.qpos[a + 2]];
            xquat = [d.qpos[a + 3], d.qpos[a + 4], d.qpos[a + 5], d.qpos[a + 6]];
            normalize4(&mut xquat);
            d.xanchor[b.jntadr] = xpos;
            d.xaxis[b.jntadr] = j.axis;
        } else {
            let p = b.parent;
            if p != 0 {
                xpos = add3(&mat_vec(&d.xmat[p], &b.pos), &d.xpos[p]);
                xquat = mul_quat(&d.xquat[p], &b.quat);
            } else {
                xpos = b.pos;
                xquat = b.quat;
            }
            for jid in b.jntadr..b.jntadr + b.jntnum {
                let j = &m.joints[jid];
                let qa = j.qposadr;
                let xaxis = rot_vec_quat(&j.axis, &xquat);
                let xanchor = add3(&rot_vec_quat(&j.pos, &xquat), &xpos);
                match j.jtype {
                    JointType::Slide => {
                        let s = d.qpos[qa] - m.qpos0[qa];
                        xpos = add3(&xpos, &scl3(&xaxis, s));
                    }
                    JointType::Ball | JointType::Hinge => {
                        let qloc = if j.jtype == JointType::Ball {
                            let mut q =
                                [d.qpos[qa], d.qpos[qa + 1], d.qpos[qa + 2], d.qpos[qa + 3]];
                            normalize4(&mut q);
                            q
                        } else {
                            axis_angle_quat(&j.axis, d.qpos[qa] - m.qpos0[qa])
                        };
                        xquat = mul_quat(&xquat, &qloc);
                        let v = rot_vec_quat(&j.pos, &xquat);
                        xpos = sub3(&xanchor, &v);
                    }
                    JointType::Free => unreachable!("free joints are alone in their body"),
                }
                d.xanchor[jid] = xanchor;
                d.xaxis[jid] = xaxis;
            }
        }
        normalize4(&mut xquat);
        d.xquat[i] = xquat;
        d.xpos[i] = xpos;
        d.xmat[i] = quat2mat(&xquat);
        // inertial frame
        d.xipos[i] = add3(&mat_vec(&d.xmat[i], &b.ipos), &xpos);
        let xiq = mul_quat(&xquat, &b.iquat);
        d.ximat[i] = quat2mat(&xiq);
    }
}

/// Subtree centres of mass, com-based body inertias `cinert` and motion subspaces `cdof`.
pub fn com_pos(m: &Model, d: &mut Data) {
    let nb = m.nbody();
    for i in 0..nb {
        d.subtree_com[i] = scl3(&d.xipos[i], m.bodies[i].mass);
    }
    for i in (1..nb).rev() {
        let p = m.bodies[i].parent;
        let c = d.subtree_com[i];
        d.subtree_com[p] = add3(&d.subtree_com[p], &c);
    }
    for i in 0..nb {
        let sm = m.bodies[i].subtreemass;
        if sm < MINVAL {
            d.subtree_com[i] = d.xipos[i];
        } else {
            d.subtree_com[i] = scl3(&d.subtree_com[i], 1.0 / sm);
        }
    }
    d.cinert[0] = [0.0; 10];
    for i in 1..nb {
        let b = &m.bodies[i];
        let off = sub3(&d.xipos[i], &d.subtree_com[b.root]);
        d.cinert[i] = inert_com(&b.inertia, &d.ximat[i], &off, b.mass);
    }
    for i in 1..nb {
        let b = &m.bodies[i];
        for jid in b.jntadr..b.jntadr + b.jntnum {
            let j = &m.joints[jid];
            let da = j.dofadr;
            let off = sub3(&d.subtree_com[b.root], &d.xanchor[jid]);
            let xm = &d.xmat[i];
            match j.jtype {
                JointType::Free => {
                    for k in 0..3 {
                        let mut c = [0.0; 6];
                        c[3 + k] = 1.0;
                        d.cdof[da + k] = c;
                    }
                    for k in 0..3 {
                        let axis = [xm[k], xm[k + 3], xm[k + 6]];
                        d.cdof[da + 3 + k] = dof_com(&axis, Some(&off));
                    }
                }
                JointType::Ball => {
                    for k in 0..3 {
                        let axis = [xm[k], xm[k + 3], xm[k + 6]];
                        d.cdof[da + k] = dof_com(&axis, Some(&off));
                    }
                }
                JointType::Slide => d.cdof[da] = dof_com(&d.xaxis[jid], None),
                JointType::Hinge => d.cdof[da] = dof_com(&d.xaxis[jid], Some(&off)),
            }
        }
    }
}

/// Fixed-tendon lengths and actuator lengths.
pub fn tendon_transmission(m: &Model, d: &mut Data) {
    for (t, ten) in m.tendons.iter().enumerate() {
        let mut l = 0.0;
        for &(j, c) in &ten.wraps {
            l += c * d.qpos[m.joints[j].qposadr];
        }
        d.ten_length[t] = l;
    }
    for (i, a) in m.actuators.iter().enumerate() {
        d.actuator_length[i] = match a.trn {
            Transmission::Joint(j) => a.gear * d.qpos[m.joints[j].qposadr],
            Transmission::Tendon(t) => a.gear * d.ten_length[t],
        };
    }
}

/// Composite-rigid-body algorithm: the joint-space inertia `qm` (sparse rows), including
/// armature on the diagonal.
pub fn crb(m: &Model, d: &mut Data) {
    let nb = m.nbody();
    d.crb.copy_from_slice(&d.cinert);
    for i in (1..nb).rev() {
        let p = m.bodies[i].parent;
        if p > 0 {
            let c = d.crb[i];
            for (a, b) in d.crb[p].iter_mut().zip(c.iter()) {
                *a += b;
            }
        }
    }
    d.qm.fill(0.0);
    for i in 0..m.nv {
        let adr = m.m_rowadr[i];
        let mut madr = adr + m.m_rownnz[i] - 1;
        d.qm[madr] = m.dofs[i].armature;
        let buf = mul_inert_vec(&d.crb[m.dofs[i].body], &d.cdof[i]);
        let mut j = Some(i);
        while let Some(jj) = j {
            d.qm[madr] += dot6(&d.cdof[jj], &buf);
            j = m.dofs[jj].parent;
            madr = madr.wrapping_sub(1);
        }
    }
}

/// In-place sparse `LᵀDL` factorisation of a matrix with the sparsity of the joint-space
/// inertia (Featherstone 2008, Table 6.3; rows hold ancestors then the diagonal). On return
/// `mat` holds `L` (unit lower, off-diagonal entries) and `D` (diagonal entries); `diaginv`
/// holds `1/D`. Pivots below [`MINVAL`] are clamped; returns the first clamped dof.
pub fn factor_ldl(m: &Model, mat: &mut [f64], diaginv: &mut [f64]) -> Option<usize> {
    let mut clamped = None;
    for k in (0..m.nv).rev() {
        let start = m.m_rowadr[k];
        let diag = m.m_rownnz[k] - 1;
        let end = start + diag;
        if mat[end] < MINVAL {
            mat[end] = MINVAL;
            if clamped.is_none() {
                clamped = Some(k);
            }
        }
        let inv_d = 1.0 / mat[end];
        diaginv[k] = inv_d;
        // update the triangle above row k: L(i, 0..=i) −= L(k, i)/D(k) · L(k, 0..=i).
        // Row i (an ancestor of k) is stored before row k and holds exactly the ancestors of
        // k up to i, in the same order.
        let (before, rowk) = mat.split_at_mut(start);
        let rowk = &rowk[..diag];
        let cols = &m.m_colind[start..end];
        for t in (0..diag).rev() {
            let i = cols[t];
            let tmp = rowk[t] * inv_d;
            let iadr = m.m_rowadr[i];
            let (dst, src) = (&mut before[iadr..=iadr + t], &rowk[..=t]);
            let (mut dc, mut sc) = (dst.chunks_exact_mut(2), src.chunks_exact(2));
            for (a, b) in (&mut dc).zip(&mut sc) {
                let v = [a[0] - tmp * b[0], a[1] - tmp * b[1]];
                a.copy_from_slice(&v);
            }
            if let (Some(a), Some(b)) = (dc.into_remainder().first_mut(), sc.remainder().first()) {
                *a -= tmp * b;
            }
        }
        for v in &mut mat[start..end] {
            *v *= inv_d;
        }
    }
    clamped
}

/// `x ← L⁻ᵀ x` with a factor from [`factor_ldl`] (the first half of [`solve_ldl`]). For a
/// right-hand side supported on some dofs, the result is supported on those dofs and their
/// ancestors.
pub fn solve_lt(m: &Model, mat: &[f64], x: &mut [f64]) {
    for i in (0..m.nv).rev() {
        let dg = m.m_rownnz[i] - 1;
        let xi = x[i];
        if dg > 0 && xi != 0.0 {
            let adr = m.m_rowadr[i];
            for (&c, &l) in m.m_colind[adr..adr + dg].iter().zip(&mat[adr..adr + dg]) {
                x[c] -= l * xi;
            }
        }
    }
}

/// `x ← L⁻¹ x` with a factor from [`factor_ldl`] (the last half of [`solve_ldl`]).
pub fn solve_l(m: &Model, mat: &[f64], x: &mut [f64]) {
    for i in 0..m.nv {
        let dg = m.m_rownnz[i] - 1;
        if dg > 0 {
            let adr = m.m_rowadr[i];
            let mut s = 0.0;
            for (&c, &l) in m.m_colind[adr..adr + dg].iter().zip(&mat[adr..adr + dg]) {
                s += l * x[c];
            }
            x[i] -= s;
        }
    }
}

/// Solve `(LᵀDL) x = x` in place with a factor from [`factor_ldl`].
pub fn solve_ldl(m: &Model, mat: &[f64], diaginv: &[f64], x: &mut [f64]) {
    solve_lt(m, mat, x);
    for (v, di) in x.iter_mut().zip(diaginv) {
        *v *= di;
    }
    solve_l(m, mat, x);
}

/// Factor the joint-space inertia `qm` into `qld`.
pub fn factor_m(m: &Model, d: &mut Data) -> Option<usize> {
    d.qld.copy_from_slice(&d.qm);
    factor_ldl(m, &mut d.qld, &mut d.qld_diaginv)
}

/// `x = M⁻¹ x` with the current factor.
pub fn solve_m(m: &Model, d: &Data, x: &mut [f64]) {
    solve_ldl(m, &d.qld, &d.qld_diaginv, x);
}

/// `out = M v` from the sparse rows.
pub fn mul_m(m: &Model, qm: &[f64], v: &[f64], out: &mut [f64]) {
    for i in 0..m.nv {
        let adr = m.m_rowadr[i];
        let n = m.m_rownnz[i];
        let mut s = qm[adr + n - 1] * v[i];
        for t in 0..n - 1 {
            let j = m.m_colind[adr + t];
            s += qm[adr + t] * v[j];
        }
        out[i] = s;
    }
    for i in 0..m.nv {
        let adr = m.m_rowadr[i];
        let n = m.m_rownnz[i];
        for t in 0..n - 1 {
            let j = m.m_colind[adr + t];
            out[j] += qm[adr + t] * v[i];
        }
    }
}

/// Dense `nv × nv` copy (row-major) of a sparse symmetric matrix in `qm` layout.
pub fn dense_m(m: &Model, qm: &[f64]) -> Vec<f64> {
    let nv = m.nv;
    let mut out = vec![0.0; nv * nv];
    for i in 0..nv {
        let adr = m.m_rowadr[i];
        for t in 0..m.m_rownnz[i] {
            let j = m.m_colind[adr + t];
            out[i * nv + j] = qm[adr + t];
            out[j * nv + i] = qm[adr + t];
        }
    }
    out
}

/// Body velocities `cvel` and the motion-subspace derivatives `cdof_dot = cvel ×ᵐ cdof`
/// (parent velocity for the dofs of one joint), tendon and actuator velocities.
pub fn com_vel(m: &Model, d: &mut Data) {
    d.cvel[0] = [0.0; 6];
    for i in 1..m.nbody() {
        let b = &m.bodies[i];
        let mut cvel = d.cvel[b.parent];
        let bda = b.dofadr;
        for jid in b.jntadr..b.jntadr + b.jntnum {
            let j = &m.joints[jid];
            let da = j.dofadr;
            match j.jtype {
                JointType::Free => {
                    for k in 0..3 {
                        d.cdof_dot[da + k] = [0.0; 6];
                    }
                    let mut tmp = [0.0; 6];
                    for k in 0..3 {
                        tmp = add6(&tmp, &crate::spatial::scl6(&d.cdof[da + k], d.qvel[da + k]));
                    }
                    cvel = add6(&cvel, &tmp);
                    for k in 3..6 {
                        d.cdof_dot[da + k] = cross_motion(&cvel, &d.cdof[da + k]);
                    }
                    let mut tmp = [0.0; 6];
                    for k in 3..6 {
                        tmp = add6(&tmp, &crate::spatial::scl6(&d.cdof[da + k], d.qvel[da + k]));
                    }
                    cvel = add6(&cvel, &tmp);
                }
                JointType::Ball => {
                    for k in 0..3 {
                        d.cdof_dot[da + k] = cross_motion(&cvel, &d.cdof[da + k]);
                    }
                    let mut tmp = [0.0; 6];
                    for k in 0..3 {
                        tmp = add6(&tmp, &crate::spatial::scl6(&d.cdof[da + k], d.qvel[da + k]));
                    }
                    cvel = add6(&cvel, &tmp);
                }
                _ => {
                    d.cdof_dot[da] = cross_motion(&cvel, &d.cdof[da]);
                    cvel = add6(&cvel, &crate::spatial::scl6(&d.cdof[da], d.qvel[da]));
                }
            }
        }
        let _ = bda;
        d.cvel[i] = cvel;
    }
    let nv = m.nv;
    for t in 0..m.tendons.len() {
        let mut v = 0.0;
        for k in 0..nv {
            v += d.ten_j[t * nv + k] * d.qvel[k];
        }
        d.ten_velocity[t] = v;
    }
    for (i, a) in m.actuators.iter().enumerate() {
        d.actuator_velocity[i] = match a.trn {
            Transmission::Joint(j) => a.gear * d.qvel[m.joints[j].dofadr],
            Transmission::Tendon(t) => a.gear * d.ten_velocity[t],
        };
    }
}

/// Passive forces: joint springs (about `qpos_spring`), dof dampers, tendon springs and
/// dampers.
pub fn passive(m: &Model, d: &mut Data) {
    d.qfrc_spring.fill(0.0);
    d.qfrc_damper.fill(0.0);
    if !m.opt.disable.spring {
        for j in &m.joints {
            if j.stiffness == 0.0 {
                continue;
            }
            let (pa, da) = (j.qposadr, j.dofadr);
            let k = j.stiffness;
            match j.jtype {
                JointType::Free | JointType::Ball => {
                    let (mut pa, mut da) = (pa, da);
                    if j.jtype == JointType::Free {
                        for c in 0..3 {
                            d.qfrc_spring[da + c] -= k * (d.qpos[pa + c] - m.qpos_spring[pa + c]);
                        }
                        pa += 3;
                        da += 3;
                    }
                    let mut q = [d.qpos[pa], d.qpos[pa + 1], d.qpos[pa + 2], d.qpos[pa + 3]];
                    normalize4(&mut q);
                    let qs = [
                        m.qpos_spring[pa],
                        m.qpos_spring[pa + 1],
                        m.qpos_spring[pa + 2],
                        m.qpos_spring[pa + 3],
                    ];
                    let dif = sub_quat(&q, &qs);
                    for c in 0..3 {
                        d.qfrc_spring[da + c] -= k * dif[c];
                    }
                }
                _ => {
                    d.qfrc_spring[da] = -k * (d.qpos[pa] - m.qpos_spring[pa]);
                }
            }
        }
    }
    if !m.opt.disable.damper {
        for (i, dof) in m.dofs.iter().enumerate() {
            if dof.damping != 0.0 {
                d.qfrc_damper[i] = -dof.damping * d.qvel[i];
            }
        }
    }
    let nv = m.nv;
    for (t, ten) in m.tendons.iter().enumerate() {
        let mut fs = 0.0;
        let mut fd = 0.0;
        if !m.opt.disable.spring && ten.stiffness != 0.0 {
            let l = d.ten_length[t];
            let [lo, hi] = ten.lengthspring;
            let x = if l > hi {
                l - hi
            } else if l < lo {
                l - lo
            } else {
                0.0
            };
            fs = -ten.stiffness * x;
        }
        if !m.opt.disable.damper && ten.damping != 0.0 {
            fd = -ten.damping * d.ten_velocity[t];
        }
        if fs != 0.0 || fd != 0.0 {
            for k in 0..nv {
                let jj = d.ten_j[t * nv + k];
                if jj != 0.0 {
                    d.qfrc_spring[k] += jj * fs;
                    d.qfrc_damper[k] += jj * fd;
                }
            }
        }
    }
    for i in 0..nv {
        d.qfrc_passive[i] = d.qfrc_spring[i] + d.qfrc_damper[i];
    }
}

/// Recursive Newton–Euler in com-based coordinates: `result = M(q) qacc + c(q, q̇)` when
/// `qacc` is given, the bias `c(q, q̇)` (Coriolis, centrifugal, gravity) otherwise. Armature is
/// **not** included (it is a joint-space term; see [`inverse`]).
pub fn rne(m: &Model, d: &mut Data, qacc: Option<&[f64]>, result: &mut [f64]) {
    let nb = m.nbody();
    d.cacc[0] = [0.0; 6];
    if !m.opt.disable.gravity {
        let g = m.opt.gravity;
        d.cacc[0] = [0.0, 0.0, 0.0, -g[0], -g[1], -g[2]];
    }
    for i in 1..nb {
        let b = &m.bodies[i];
        let mut acc = d.cacc[b.parent];
        for k in b.dofadr..b.dofadr + b.dofnum {
            let v = d.qvel[k];
            let cd = &d.cdof_dot[k];
            for c in 0..6 {
                acc[c] += cd[c] * v;
            }
        }
        if let Some(qa) = qacc {
            for k in b.dofadr..b.dofadr + b.dofnum {
                let a = qa[k];
                let cd = &d.cdof[k];
                for c in 0..6 {
                    acc[c] += cd[c] * a;
                }
            }
        }
        d.cacc[i] = acc;
        let f = mul_inert_vec(&d.cinert[i], &acc);
        let iv = mul_inert_vec(&d.cinert[i], &d.cvel[i]);
        let g = cross_force(&d.cvel[i], &iv);
        d.cfrc[i] = add6(&f, &g);
    }
    d.cfrc[0] = [0.0; 6];
    for i in (1..nb).rev() {
        let p = m.bodies[i].parent;
        if p > 0 {
            let c = d.cfrc[i];
            d.cfrc[p] = add6(&d.cfrc[p], &c);
        }
    }
    for (k, r) in result.iter_mut().enumerate().take(m.nv) {
        *r = dot6(&d.cdof[k], &d.cfrc[m.dofs[k].body]);
    }
}

/// Map Cartesian wrenches `xfrc_applied` to generalised forces and add them to `qfrc`.
pub fn xfrc_accumulate(m: &Model, d: &mut Data, qfrc: &mut [f64]) {
    let nb = m.nbody();
    let mut any = false;
    for i in 1..nb {
        let x = &d.xfrc_applied[i];
        if x.iter().any(|v| *v != 0.0) {
            any = true;
            // spatial force at o = subtree_com of the root: [τ + (c − o) × f ; f]
            let r = sub3(&d.xipos[i], &d.subtree_com[m.bodies[i].root]);
            let f = [x[0], x[1], x[2]];
            let t = add3(&[x[3], x[4], x[5]], &math::cross(&r, &f));
            d.cfrc[i] = [t[0], t[1], t[2], f[0], f[1], f[2]];
        } else {
            d.cfrc[i] = [0.0; 6];
        }
    }
    if !any {
        return;
    }
    d.cfrc[0] = [0.0; 6];
    for i in (1..nb).rev() {
        let p = m.bodies[i].parent;
        if p > 0 {
            let c = d.cfrc[i];
            d.cfrc[p] = add6(&d.cfrc[p], &c);
        }
    }
    for (k, q) in qfrc.iter_mut().enumerate().take(m.nv) {
        *q += dot6(&d.cdof[k], &d.cfrc[m.dofs[k].body]);
    }
}

/// Position stage: kinematics, com quantities, tendons and actuator lengths, `M` and its
/// factor.
pub fn fwd_position(m: &Model, d: &mut Data) {
    kinematics(m, d);
    com_pos(m, d);
    tendon_transmission(m, d);
    crb(m, d);
    factor_m(m, d);
}

/// Velocity stage: velocities, passive forces and the bias force.
pub fn fwd_velocity(m: &Model, d: &mut Data) {
    com_vel(m, d);
    passive(m, d);
    let mut bias = std::mem::take(&mut d.qfrc_bias);
    rne(m, d, None, &mut bias);
    d.qfrc_bias = bias;
}

/// Inverse dynamics: `qfrc = M qacc + c(q, q̇) − passive`, the generalised force that, with the
/// passive forces, produces `qacc` (MuJoCo `qfrc_inverse` without constraints). Requires the
/// position and velocity stages.
pub fn inverse(m: &Model, d: &mut Data, qacc: &[f64], qfrc: &mut [f64]) {
    rne(m, d, Some(qacc), qfrc);
    for i in 0..m.nv {
        qfrc[i] += m.dofs[i].armature * qacc[i] - d.qfrc_passive[i];
    }
}

/// Motion vector of a body's angular velocity and the velocity of its point at `o`.
pub fn body_velocity(d: &Data, body: usize) -> Motion {
    d.cvel[body]
}
