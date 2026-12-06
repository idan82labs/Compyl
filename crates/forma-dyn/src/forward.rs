//! Actuation, forward dynamics and the integrators.
//!
//! Actuators follow MuJoCo's semantics exactly (`mj_fwdActuation`): controls are clamped to
//! `ctrlrange`, `force = gain·input + bias` with fixed or affine gain/bias in actuator length
//! and velocity, input `ctrl` or the activation `act` (or its next-step value with `actearly`),
//! first-order activation dynamics (integrator, filter, exact filter) clamped to `actrange`,
//! forces clamped to `forcerange`, and `qfrc_actuator = gear · J_trnᵀ · force`.
//!
//! Integrators (`mj_Euler`, `mj_implicitSkip` for implicitfast, `mj_RungeKutta`):
//! * **Euler**: semi-implicit; velocities first, positions with the new velocities; if any dof
//!   has damping or any joint is actuated, the velocity update solves `(M + h D) a = f`
//!   (implicit damping).
//! * **implicitfast**: `(M − h ∂f/∂q̇) a = f` with `∂f/∂q̇` from damping and actuator velocity
//!   terms restricted to the sparsity of `M`; free rigid subtrees additionally get the
//!   derivative of their gyroscopic force through a local 6×6 solve.
//! * **RK4**: the classic tableau on `(qpos, qvel, act)`, positions advanced on the manifold,
//!   with MuJoCo's Runge–Kutta–Munthe-Kaas correction of rotational rates.

use crate::data::Data;
use crate::math::{self, MINVAL};
use crate::model::{BiasType, DynType, GainType, Integrator, JointType, Model, Transmission};
use crate::smooth;

const MAXVAL: f64 = 1e10;

fn clip(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

/// Next activation after one step from `act` with rate `act_dot` (MuJoCo
/// `mj_nextActivation`).
pub fn next_activation(m: &Model, i: usize, act: f64, act_dot: f64) -> f64 {
    next_activation_h(m, i, act, act_dot, m.opt.timestep)
}

/// [`next_activation`] over a step of length `h`.
pub(crate) fn next_activation_h(m: &Model, i: usize, act: f64, act_dot: f64, h: f64) -> f64 {
    let a = &m.actuators[i];
    let mut v = if a.dyntype == DynType::FilterExact {
        let tau = a.dynprm[0].max(MINVAL);
        act + act_dot * tau * (1.0 - math::exp(-h / tau))
    } else {
        act + act_dot * h
    };
    if a.actlimited {
        v = clip(v, a.actrange[0], a.actrange[1]);
    }
    v
}

/// Clamped control of actuator `i` (the value actuation uses).
fn ctrl_of(m: &Model, d: &Data, i: usize, bad: bool) -> f64 {
    if bad {
        return 0.0;
    }
    let a = &m.actuators[i];
    let c = d.ctrl[i];
    if !m.opt.disable.clampctrl && a.ctrllimited {
        clip(c, a.ctrlrange[0], a.ctrlrange[1])
    } else {
        c
    }
}

/// Actuator forces, activation derivatives and `qfrc_actuator`.
pub fn fwd_actuation(m: &Model, d: &mut Data) {
    d.qfrc_actuator.fill(0.0);
    d.actuator_force.fill(0.0);
    if m.nu == 0 || m.opt.disable.actuation {
        d.act_dot.fill(0.0);
        return;
    }
    // any bad control zeroes all controls
    let bad = (0..m.nu).any(|i| {
        let c = ctrl_of(m, d, i, false);
        c.is_nan() || !(-MAXVAL..=MAXVAL).contains(&c)
    });
    for (i, a) in m.actuators.iter().enumerate() {
        if let Some(adr) = a.actadr {
            let u = ctrl_of(m, d, i, bad);
            d.act_dot[adr] = match a.dyntype {
                DynType::Integrator => u,
                DynType::Filter | DynType::FilterExact => {
                    let tau = a.dynprm[0].max(MINVAL);
                    (u - d.act[adr]) / tau
                }
                DynType::None => 0.0,
            };
        }
    }
    for (i, a) in m.actuators.iter().enumerate() {
        let len = d.actuator_length[i];
        let vel = d.actuator_velocity[i];
        let gain = match a.gaintype {
            GainType::Fixed => a.gainprm[0],
            GainType::Affine => a.gainprm[0] + a.gainprm[1] * len + a.gainprm[2] * vel,
        };
        let input = match a.actadr {
            None => ctrl_of(m, d, i, bad),
            Some(adr) => {
                if a.actearly {
                    next_activation_h(m, i, d.act[adr], d.act_dot[adr], timestep(m, d))
                } else {
                    d.act[adr]
                }
            }
        };
        let bias = match a.biastype {
            BiasType::None => 0.0,
            BiasType::Affine => a.biasprm[0] + a.biasprm[1] * len + a.biasprm[2] * vel,
        };
        let mut f = gain * input + bias;
        if a.forcelimited {
            f = clip(f, a.forcerange[0], a.forcerange[1]);
        }
        d.actuator_force[i] = f;
    }
    let nv = m.nv;
    for (i, a) in m.actuators.iter().enumerate() {
        let f = d.actuator_force[i];
        match a.trn {
            Transmission::Joint(j) => d.qfrc_actuator[m.joints[j].dofadr] += a.gear * f,
            Transmission::Tendon(t) => {
                for k in 0..nv {
                    let jj = d.ten_j[t * nv + k];
                    if jj != 0.0 {
                        d.qfrc_actuator[k] += a.gear * jj * f;
                    }
                }
            }
        }
    }
    // joint-level actuator force limits (MuJoCo clamps the total per hinge/slide dof)
    for j in &m.joints {
        if j.actfrclimited {
            let v = &mut d.qfrc_actuator[j.dofadr];
            *v = clip(*v, j.actfrcrange[0], j.actfrcrange[1]);
        }
    }
}

/// `qfrc_smooth = passive − bias + applied + actuator + Jᵀ xfrc` and
/// `qacc_smooth = M⁻¹ qfrc_smooth`.
pub fn fwd_acceleration(m: &Model, d: &mut Data) {
    for i in 0..m.nv {
        d.qfrc_smooth[i] =
            d.qfrc_passive[i] - d.qfrc_bias[i] + d.qfrc_applied[i] + d.qfrc_actuator[i];
    }
    let mut q = std::mem::take(&mut d.qfrc_smooth);
    smooth::xfrc_accumulate(m, d, &mut q);
    d.qfrc_smooth = q;
    d.qacc_smooth.copy_from_slice(&d.qfrc_smooth);
    let mut x = std::mem::take(&mut d.qacc_smooth);
    smooth::solve_m(m, d, &mut x);
    d.qacc_smooth = x;
}

/// Full forward dynamics at the current state: fills every stage and `qacc`
/// (constrained if the model has active holonomic constraints or limits).
pub fn forward(m: &Model, d: &mut Data) {
    d.contacts.clear();
    smooth::fwd_position(m, d);
    smooth::fwd_velocity(m, d);
    fwd_actuation(m, d);
    fwd_acceleration(m, d);
    fwd_constraint_stage(m, d);
}

/// Forward dynamics with contacts: [`forward`], with the contacts of `src` at the position
/// stage (stored in [`Data::contacts`]) solved together with every other constraint row by
/// the convex solve ([`crate::solver`]).
pub fn forward_with(
    m: &Model,
    d: &mut Data,
    src: &mut dyn crate::contact::ContactSource,
) -> crate::Result<()> {
    smooth::fwd_position(m, d);
    let mut c = std::mem::take(&mut d.contacts);
    c.clear();
    let r = if m.opt.disable.contact || m.opt.disable.constraint {
        Ok(())
    } else {
        src.contacts(m, d, &mut c)
    };
    d.contacts = c;
    r?;
    smooth::fwd_velocity(m, d);
    fwd_actuation(m, d);
    fwd_acceleration(m, d);
    fwd_constraint_stage(m, d);
    Ok(())
}

/// The constraint stage: the convex solve when there are contacts (or friction loss in
/// MuJoCo-soft mode), otherwise the holonomic solve.
fn fwd_constraint_stage(m: &Model, d: &mut Data) {
    if crate::solver::needed(m, d) {
        crate::constraint::clear_hard(d);
        crate::solver::solve(m, d);
    } else {
        crate::constraint::fwd_constraint(m, d);
    }
}

/// Step with contacts from `src` ([`forward_with`], then the integrator and, in hard mode, the
/// post-step projections). Euler and implicitfast only: the other integrators evaluate the
/// dynamics at intermediate states, where contacts would have to be found again
/// ([`crate::DynError::Unsupported`]). Hard-mode step-size control does not apply.
pub fn step_with(
    m: &Model,
    d: &mut Data,
    src: &mut dyn crate::contact::ContactSource,
) -> crate::Result<()> {
    if !matches!(
        m.opt.integrator,
        Integrator::Euler | Integrator::ImplicitFast
    ) {
        return Err(crate::DynError::Unsupported(format!(
            "step_with: integrator {:?} with contacts (Euler and implicitfast only)",
            m.opt.integrator
        )));
    }
    check_state(m, d);
    d.substeps = 1;
    d.h_sub = 0.0;
    forward_with(m, d, src)?;
    match m.opt.integrator {
        Integrator::Euler => euler(m, d),
        _ => implicit_fast(m, d),
    }
    crate::constraint::post_step(m, d);
    Ok(())
}

/// Integrate positions: `qpos ← qpos ⊕ h·qvel` (quaternions on the manifold).
pub fn integrate_pos(m: &Model, qpos: &mut [f64], qvel: &[f64], h: f64) {
    for j in &m.joints {
        let (mut pa, mut va) = (j.qposadr, j.dofadr);
        match j.jtype {
            JointType::Free | JointType::Ball => {
                if j.jtype == JointType::Free {
                    for i in 0..3 {
                        qpos[pa + i] += h * qvel[va + i];
                    }
                    pa += 3;
                    va += 3;
                }
                let mut q = [qpos[pa], qpos[pa + 1], qpos[pa + 2], qpos[pa + 3]];
                math::quat_integrate(&mut q, &[qvel[va], qvel[va + 1], qvel[va + 2]], h);
                qpos[pa..pa + 4].copy_from_slice(&q);
            }
            _ => qpos[pa] += h * qvel[va],
        }
    }
}

/// Normalise the quaternions of a qpos vector.
pub fn normalize_quat(m: &Model, qpos: &mut [f64]) {
    for j in &m.joints {
        let pa = match j.jtype {
            JointType::Free => j.qposadr + 3,
            JointType::Ball => j.qposadr,
            _ => continue,
        };
        let mut q = [qpos[pa], qpos[pa + 1], qpos[pa + 2], qpos[pa + 3]];
        math::normalize4(&mut q);
        qpos[pa..pa + 4].copy_from_slice(&q);
    }
}

/// Advance activations, velocities (`qvel += h·qacc`) and positions (with `qvel_pos` if
/// given, else the new `qvel`), and time.
fn advance(m: &Model, d: &mut Data, act_dot: &[f64], qacc: &[f64], qvel_pos: Option<&[f64]>) {
    let h = timestep(m, d);
    if m.na > 0 && !m.opt.disable.actuation {
        for (i, a) in m.actuators.iter().enumerate() {
            if let Some(adr) = a.actadr {
                d.act[adr] = next_activation_h(m, i, d.act[adr], act_dot[adr], h);
            }
        }
    }
    for i in 0..m.nv {
        d.qvel[i] += h * qacc[i];
    }
    let mut qpos = std::mem::take(&mut d.qpos);
    match qvel_pos {
        Some(v) => integrate_pos(m, &mut qpos, v, h),
        None => integrate_pos(m, &mut qpos, &d.qvel, h),
    }
    d.qpos = qpos;
    d.time += h;
}

/// Add `−h·∂qfrc/∂q̇` terms of a symmetric rank-one block `b·mᵀm` restricted to the
/// sparsity of `M` (MuJoCo's implicitfast gathers its derivative into `M`'s pattern).
fn add_outer_sparse(m: &Model, qh: &mut [f64], mom: &[(usize, f64)], scale: f64) {
    for &(i, mi) in mom {
        for &(j, mj) in mom {
            // entry (i, j) with j an ancestor-or-self of i
            let adr = m.m_rowadr[i];
            let n = m.m_rownnz[i];
            if let Some(t) = m.m_colind[adr..adr + n].iter().position(|&c| c == j) {
                qh[adr + t] += scale * mi * mj;
            }
        }
    }
}

/// Moment arms of actuator `i`: (dof, ∂length/∂q).
fn actuator_moment(m: &Model, d: &Data, i: usize, out: &mut Vec<(usize, f64)>) {
    out.clear();
    let a = &m.actuators[i];
    match a.trn {
        Transmission::Joint(j) => out.push((m.joints[j].dofadr, a.gear)),
        Transmission::Tendon(t) => {
            for k in 0..m.nv {
                let jj = d.ten_j[t * m.nv + k];
                if jj != 0.0 {
                    out.push((k, a.gear * jj));
                }
            }
        }
    }
}

/// The velocity-derivative scalar of actuator `i` (MuJoCo `mjd_actuatorVelDeriv`), or `None`
/// when the actuator is force-clamped.
fn actuator_vel_deriv(m: &Model, d: &Data, i: usize) -> Option<f64> {
    let a = &m.actuators[i];
    if a.forcelimited {
        let f = d.actuator_force[i];
        if f <= a.forcerange[0] || f >= a.forcerange[1] {
            return None;
        }
    }
    // joint total actuator force clamped by the joint's actuatorfrcrange (MuJoCo skips it)
    if let Transmission::Joint(j) = a.trn {
        let jt = &m.joints[j];
        if jt.actfrclimited {
            let f = d.qfrc_actuator[jt.dofadr];
            if f <= jt.actfrcrange[0] || f >= jt.actfrcrange[1] {
                return None;
            }
        }
    }
    let mut bv = 0.0;
    if a.biastype == BiasType::Affine {
        bv = a.biasprm[2];
    }
    if a.gaintype == GainType::Affine && a.gainprm[2] != 0.0 {
        let input = match a.actadr {
            None => ctrl_of(m, d, i, false),
            Some(adr) => {
                if a.actearly {
                    next_activation_h(m, i, d.act[adr], d.act_dot[adr], timestep(m, d))
                } else {
                    d.act[adr]
                }
            }
        };
        bv += a.gainprm[2] * input;
    }
    Some(bv)
}

/// Step with the model's integrator. Calls [`forward`] first (as `mj_step` does).
///
/// With hard constraints the step projects onto them afterwards; whether that succeeded is
/// recorded in `d.con` (`proj_converged`, `unsatisfied`, `rank`, `inconsistent`,
/// `proj_iters`, `residual_after`, `shake_converged`) and counted over the step's substeps in
/// `d.con.failed_substeps`. [`step_checked`] turns a failure into an error.
pub fn step(m: &Model, d: &mut Data) {
    check_state(m, d);
    d.substeps = 0;
    d.con.failed_substeps = 0;
    if crate::constraint::adaptive(m) {
        substep(m, d, m.opt.timestep, 0);
        d.h_sub = 0.0;
    } else {
        one_step(m, d);
        d.substeps = 1;
        d.con.failed_substeps += usize::from(!d.con.proj_converged);
    }
}

/// [`step`], returning an error when a (sub)step's projection left hard constraints violated
/// beyond `projection_tol`: the residual, the iterations, the rank of the constraint
/// Jacobian, whether the rows are inconsistent (a least-squares point: no configuration
/// satisfies them) or the projection did not converge, and the constraints concerned. The
/// state is kept (finite, at the projection's last iterate).
pub fn step_checked(m: &Model, d: &mut Data) -> crate::Result<()> {
    step(m, d);
    let c = &d.con;
    if c.failed_substeps == 0 {
        return Ok(());
    }
    let names: Vec<&str> = c
        .unsatisfied
        .iter()
        .map(|&i| m.constraints[i].name.as_str())
        .collect();
    let (rank, rows) = c.rank.unwrap_or((0, 0));
    Err(crate::DynError::Invalid(format!(
        "hard constraints not satisfied: residual {:.3e} after {} projection iterations \
         (tolerance {:.1e}) on {} of {} substeps; {}; Jacobian rank {rank} of {rows} rows; \
         constraints {names:?}",
        c.residual_after,
        c.proj_iters,
        m.opt.projection_tol,
        c.failed_substeps,
        d.substeps,
        if c.inconsistent {
            "inconsistent (least-squares point)"
        } else {
            "not converged"
        },
    )))
}

/// Length of the step being taken: the model's timestep, or a substep's.
pub(crate) fn timestep(m: &Model, d: &Data) -> f64 {
    if d.h_sub > 0.0 {
        d.h_sub
    } else {
        m.opt.timestep
    }
}

fn one_step(m: &Model, d: &mut Data) {
    forward(m, d);
    match m.opt.integrator {
        Integrator::Euler => euler(m, d),
        Integrator::ImplicitFast => implicit_fast(m, d),
        Integrator::Rk4 => rk4(m, d),
        Integrator::Variational => variational(m, d),
    }
    crate::constraint::post_step(m, d);
}

/// A first-order hard-constraint step of length `h`, rejected and replaced by two steps of
/// `h/2` when its SHAKE correction does not resolve the constraint geometry over the step
/// (see [`crate::model::Options::substep_tol`]).
fn substep(m: &Model, d: &mut Data, h: f64, depth: usize) {
    let (nq, nv, na) = (m.nq, m.nv, m.na);
    if d.save.len() <= depth {
        d.save
            .resize_with(depth + 1, || vec![0.0; 1 + nq + nv + na]);
    }
    {
        let s = &mut d.save[depth];
        s[0] = d.time;
        s[1..1 + nq].copy_from_slice(&d.qpos);
        s[1 + nq..1 + nq + nv].copy_from_slice(&d.qvel);
        s[1 + nq + nv..].copy_from_slice(&d.act);
    }
    d.h_sub = h;
    one_step(m, d);
    // First-order steps: the SHAKE correction converged and is small against the step's
    // motion; RK4: the same for its plain position and velocity projections. Every step: the
    // projection converged, unless the rows are inconsistent (no step size satisfies them;
    // see ConWork).
    let c = &d.con;
    let local = if m.opt.integrator == Integrator::Rk4 {
        c.proj_rel <= m.opt.substep_tol && c.vel_rel <= m.opt.substep_vel_tol
    } else {
        c.shake_converged && c.shake_rel <= m.opt.substep_tol
    };
    let accept = local && (c.proj_converged || c.inconsistent);
    if accept || depth >= m.opt.substep_max_depth {
        d.substeps += 1;
        d.con.failed_substeps += usize::from(!d.con.proj_converged);
        return;
    }
    {
        let s = &d.save[depth];
        d.time = s[0];
        d.qpos.copy_from_slice(&s[1..1 + nq]);
        d.qvel.copy_from_slice(&s[1 + nq..1 + nq + nv]);
        d.act.copy_from_slice(&s[1 + nq + nv..]);
    }
    substep(m, d, h / 2.0, depth + 1);
    substep(m, d, h / 2.0, depth + 1);
}

/// Reset to qpos0 if the state is not finite or exceeds 1e10 (MuJoCo `mj_checkPos/Vel`).
fn check_state(m: &Model, d: &mut Data) {
    let bad = |x: &f64| x.is_nan() || x.abs() > MAXVAL;
    if d.qpos.iter().any(bad) || d.qvel.iter().any(bad) {
        let t = d.time;
        d.reset(m);
        d.time = t;
    }
}

/// Semi-implicit Euler, implicit in damping.
pub fn euler(m: &Model, d: &mut Data) {
    let h = timestep(m, d);
    let damping = !m.opt.disable.eulerdamp
        && !m.opt.disable.damper
        && (m.dofs.iter().any(|x| x.damping > 0.0) || m.dofs.iter().any(|x| m.jnt_actuated[x.jnt]));
    let mut qacc = std::mem::take(&mut d.scratch_nv[0]);
    if !damping {
        qacc.copy_from_slice(&d.qacc);
    } else {
        d.qh.copy_from_slice(&d.qm);
        for i in 0..m.nv {
            let adr = m.m_rowadr[i] + m.m_rownnz[i] - 1;
            d.qh[adr] += h * m.dofs[i].damping;
        }
        let (mut qh, mut di) = (std::mem::take(&mut d.qh), std::mem::take(&mut d.qh_diaginv));
        smooth::factor_ldl(m, &mut qh, &mut di);
        for i in 0..m.nv {
            qacc[i] = d.qfrc_smooth[i] + d.qfrc_constraint[i];
        }
        smooth::solve_ldl(m, &qh, &di, &mut qacc);
        d.qh = qh;
        d.qh_diaginv = di;
    }
    let act_dot = std::mem::take(&mut d.act_dot);
    advance(m, d, &act_dot, &qacc, None);
    d.act_dot = act_dot;
    d.scratch_nv[0] = qacc;
}

/// The Lie-group variational integrator ([`crate::variational`]), expects [`forward`] already
/// called.
pub fn variational(m: &Model, d: &mut Data) {
    let h = timestep(m, d);
    crate::variational::step(m, d, h);
    if m.na > 0 && !m.opt.disable.actuation {
        for (i, a) in m.actuators.iter().enumerate() {
            if let Some(adr) = a.actadr {
                d.act[adr] = next_activation_h(m, i, d.act[adr], d.act_dot[adr], h);
            }
        }
    }
    d.time += h;
}

/// implicitfast.
pub fn implicit_fast(m: &Model, d: &mut Data) {
    let h = timestep(m, d);
    d.qh.copy_from_slice(&d.qm);
    let mut qh = std::mem::take(&mut d.qh);
    // −h·qDeriv: damping (diagonal)
    if !m.opt.disable.damper {
        for i in 0..m.nv {
            let adr = m.m_rowadr[i] + m.m_rownnz[i] - 1;
            qh[adr] += h * m.dofs[i].damping;
        }
    }
    let mut mom = std::mem::take(&mut d.mom);
    if !m.opt.disable.actuation {
        for i in 0..m.nu {
            if let Some(bv) = actuator_vel_deriv(m, d, i) {
                if bv != 0.0 {
                    actuator_moment(m, d, i, &mut mom);
                    add_outer_sparse(m, &mut qh, &mom, -h * bv);
                }
            }
        }
    }
    if !m.opt.disable.damper {
        for (t, ten) in m.tendons.iter().enumerate() {
            if ten.damping != 0.0 {
                mom.clear();
                for k in 0..m.nv {
                    let jj = d.ten_j[t * m.nv + k];
                    if jj != 0.0 {
                        mom.push((k, jj));
                    }
                }
                add_outer_sparse(m, &mut qh, &mom, h * ten.damping);
            }
        }
    }
    // copy of the free-rigid blocks before the global factor overwrites qh
    let mut blocks = std::mem::take(&mut d.free_blocks);
    blocks.clear();
    for (j, jn) in m.joints.iter().enumerate() {
        if !m.jnt_free_rigid[j] {
            continue;
        }
        let adr = jn.dofadr;
        let mut a = [0.0; 36];
        for r in 0..6 {
            let ra = m.m_rowadr[adr + r];
            for k in 0..m.m_rownnz[adr + r] {
                let c = m.m_colind[ra + k] - adr;
                a[6 * r + c] = qh[ra + k];
                a[6 * c + r] = qh[ra + k];
            }
        }
        // + h·∂bias/∂q̇ of the rigid subtree (gyroscopic)
        let b = free_bias_vel(m, d, j);
        for k in 0..36 {
            a[k] += h * b[k];
        }
        blocks.push((adr, a));
        // the global factor keeps M on these rows (as MuJoCo does)
        for r in 0..6 {
            let ra = m.m_rowadr[adr + r];
            let n = m.m_rownnz[adr + r];
            qh[ra..ra + n].copy_from_slice(&d.qm[ra..ra + n]);
        }
    }
    let mut di = std::mem::take(&mut d.qh_diaginv);
    smooth::factor_ldl(m, &mut qh, &mut di);
    let mut qacc = std::mem::take(&mut d.scratch_nv[0]);
    for i in 0..m.nv {
        qacc[i] = d.qfrc_smooth[i] + d.qfrc_constraint[i];
    }
    let mut rhs = std::mem::take(&mut d.scratch_nv[1]);
    rhs.copy_from_slice(&qacc);
    smooth::solve_ldl(m, &qh, &di, &mut qacc);
    for (adr, a) in blocks.iter_mut() {
        let mut b = [0.0; 6];
        b.copy_from_slice(&rhs[*adr..*adr + 6]);
        if let Some(x) = lu6_solve(a, &b) {
            qacc[*adr..*adr + 6].copy_from_slice(&x);
        }
    }
    d.scratch_nv[1] = rhs;
    d.free_blocks = blocks;
    d.mom = mom;
    d.qh = qh;
    d.qh_diaginv = di;
    let act_dot = std::mem::take(&mut d.act_dot);
    advance(m, d, &act_dot, &qacc, None);
    d.act_dot = act_dot;
    d.scratch_nv[0] = qacc;
}

/// `∂qfrc_bias/∂q̇` (6×6, row-major) of a free rigid subtree (MuJoCo `mjd_freeBias_vel`).
fn free_bias_vel(m: &Model, d: &Data, jnt: usize) -> [f64; 36] {
    let body = m.joints[jnt].body;
    let adr = m.joints[jnt].dofadr;
    let crb = &d.crb[body];
    let mass = crb[9];
    let iw = [
        crb[0], crb[3], crb[4], crb[3], crb[1], crb[5], crb[4], crb[5], crb[2],
    ];
    let s = math::sub3(&d.subtree_com[body], &d.xpos[body]);
    let r = &d.xmat[body];
    let w = math::mat_vec(r, &[d.qvel[adr + 3], d.qvel[adr + 4], d.qvel[adr + 5]]);
    let ws = math::cross(&w, &s);
    let iww = math::mat_vec(&iw, &w);
    let wds = math::dot3(&w, &s);
    let k = [
        s[0] * w[0] - wds,
        s[0] * w[1] - ws[2],
        s[0] * w[2] + ws[1],
        s[1] * w[0] + ws[2],
        s[1] * w[1] - wds,
        s[1] * w[2] - ws[0],
        s[2] * w[0] - ws[1],
        s[2] * w[1] + ws[0],
        s[2] * w[2] - wds,
    ];
    let lin = math::mat_mul(&k, r);
    let mut c = [0.0; 9];
    for col in 0..3 {
        let sxk0 = s[1] * k[6 + col] - s[2] * k[3 + col];
        let sxk1 = s[2] * k[col] - s[0] * k[6 + col];
        let sxk2 = s[0] * k[3 + col] - s[1] * k[col];
        let wiw0 = w[1] * iw[6 + col] - w[2] * iw[3 + col];
        let wiw1 = w[2] * iw[col] - w[0] * iw[6 + col];
        let wiw2 = w[0] * iw[3 + col] - w[1] * iw[col];
        c[col] = -mass * sxk0
            + wiw0
            + if col == 1 {
                iww[2]
            } else if col == 2 {
                -iww[1]
            } else {
                0.0
            };
        c[3 + col] = -mass * sxk1
            + wiw1
            + if col == 0 {
                -iww[2]
            } else if col == 2 {
                iww[0]
            } else {
                0.0
            };
        c[6 + col] = -mass * sxk2
            + wiw2
            + if col == 0 {
                iww[1]
            } else if col == 1 {
                -iww[0]
            } else {
                0.0
            };
    }
    let rot = math::mat_mul(&math::mat_mul(&math::transpose(r), &c), r);
    let mut b = [0.0; 36];
    for rr in 0..3 {
        for cc in 0..3 {
            b[6 * rr + 3 + cc] = -mass * lin[3 * rr + cc];
            b[6 * (rr + 3) + 3 + cc] = rot[3 * rr + cc];
        }
    }
    b
}

/// Solve a 6×6 system by LU with partial pivoting; `None` if singular.
fn lu6_solve(a: &mut [f64; 36], b: &[f64; 6]) -> Option<[f64; 6]> {
    let mut x = *b;
    let mut piv = [0usize, 1, 2, 3, 4, 5];
    for k in 0..6 {
        let mut p = k;
        for r in k + 1..6 {
            if a[6 * r + k].abs() > a[6 * p + k].abs() {
                p = r;
            }
        }
        if a[6 * p + k].abs() < MINVAL {
            return None;
        }
        if p != k {
            for c in 0..6 {
                a.swap(6 * k + c, 6 * p + c);
            }
            piv.swap(k, p);
            x.swap(k, p);
        }
        for r in k + 1..6 {
            let f = a[6 * r + k] / a[6 * k + k];
            a[6 * r + k] = f;
            for c in k + 1..6 {
                a[6 * r + c] -= f * a[6 * k + c];
            }
            x[r] -= f * x[k];
        }
    }
    for k in (0..6).rev() {
        let mut s = x[k];
        for c in k + 1..6 {
            s -= a[6 * k + c] * x[c];
        }
        x[k] = s / a[6 * k + k];
    }
    Some(x)
}

/// Runge–Kutta 4 (MuJoCo `mj_RungeKutta(m, d, 4)`), expects [`forward`] already called.
pub fn rk4(m: &Model, d: &mut Data) {
    let (nq, nv, na) = (m.nq, m.nv, m.na);
    let h = timestep(m, d);
    const A: [f64; 9] = [0.5, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0];
    const B: [f64; 4] = [1.0 / 6.0, 1.0 / 3.0, 1.0 / 3.0, 1.0 / 6.0];
    let c = [0.5, 0.5, 1.0];
    let time = d.time;
    let mut x = std::mem::take(&mut d.rk_x);
    let mut f = std::mem::take(&mut d.rk_f);
    let mut dx = std::mem::take(&mut d.rk_dx);
    x[0][..nq].copy_from_slice(&d.qpos);
    x[0][nq..nq + nv].copy_from_slice(&d.qvel);
    f[0][..nv].copy_from_slice(&d.qacc);
    if na > 0 {
        x[0][nq + nv..].copy_from_slice(&d.act);
        f[0][nv..].copy_from_slice(&d.act_dot);
    }
    for i in 1..4 {
        dx.fill(0.0);
        for j in 0..i {
            let a = A[(i - 1) * 3 + j];
            if a == 0.0 {
                // MuJoCo adds the zero-weighted terms too; skipping them changes nothing
                continue;
            }
            for k in 0..nv {
                dx[k] += a * x[j][nq + k];
            }
            for k in 0..nv + na {
                dx[nv + k] += a * f[j][k];
            }
        }
        let (head, tail) = x.split_at_mut(i);
        let xi = &mut tail[0];
        xi.copy_from_slice(&head[0]);
        integrate_pos(m, &mut xi[..nq], &dx[..nv], h);
        for k in 0..nv + na {
            xi[nq + k] += h * dx[nv + k];
        }
        d.qpos.copy_from_slice(&xi[..nq]);
        d.qvel.copy_from_slice(&xi[nq..nq + nv]);
        if na > 0 {
            d.act.copy_from_slice(&xi[nq + nv..]);
        }
        d.time = time + c[i - 1] * h;
        rk_correct_vel(m, &mut xi[nq..nq + nv], &dx[..nv], h);
        forward(m, d);
        f[i][..nv].copy_from_slice(&d.qacc);
        if na > 0 {
            f[i][nv..].copy_from_slice(&d.act_dot);
        }
    }
    dx.fill(0.0);
    for j in 0..4 {
        for k in 0..nv {
            dx[k] += B[j] * x[j][nq + k];
        }
        for k in 0..nv + na {
            dx[nv + k] += B[j] * f[j][k];
        }
    }
    d.time = time;
    d.qpos.copy_from_slice(&x[0][..nq]);
    d.qvel.copy_from_slice(&x[0][nq..nq + nv]);
    if na > 0 {
        d.act.copy_from_slice(&x[0][nq + nv..]);
    }
    let (dq, rest) = dx.split_at(nv);
    let (dv, da) = rest.split_at(nv);
    advance(m, d, da, dv, Some(dq));
    d.qacc.copy_from_slice(dv);
    d.rk_x = x;
    d.rk_f = f;
    d.rk_dx = dx;
}

/// Map rotational rates of ball/free joints to rotation-vector rates (MuJoCo `rkCorrectVel`).
fn rk_correct_vel(m: &Model, vel: &mut [f64], dqvel: &[f64], h: f64) {
    for j in &m.joints {
        let va = match j.jtype {
            JointType::Free => j.dofadr + 3,
            JointType::Ball => j.dofadr,
            _ => continue,
        };
        let rot = [h * dqvel[va], h * dqvel[va + 1], h * dqvel[va + 2]];
        let v = [vel[va], vel[va + 1], vel[va + 2]];
        let r = deriv_expmap(&rot, &v);
        vel[va..va + 3].copy_from_slice(&r);
    }
}

#[expect(
    clippy::excessive_precision,
    reason = "MuJoCo's literals, kept digit for digit"
)]
fn bortz_coef(xx: f64) -> f64 {
    const K: [f64; 9] = [
        0.083333333333333384,
        0.0013888888888859755,
        3.3068783094433201e-05,
        8.2671949071520734e-07,
        2.0876900642039142e-08,
        5.2828494303844588e-10,
        1.3455485951057888e-11,
        3.1615515500778219e-13,
        1.230313397310169e-14,
    ];
    if xx < 1.75 * 1.75 {
        let mut r = K[8];
        for i in (0..8).rev() {
            r = K[i] + xx * r;
        }
        return r;
    }
    let x = xx.sqrt();
    (1.0 - 0.5 * x / math::tan(0.5 * x)) / xx
}

/// `dexp⁻¹_{−r}(v)` (MuJoCo `mju_derivExpmap`).
pub fn deriv_expmap(expmap: &[f64; 3], vel: &[f64; 3]) -> [f64; 3] {
    let mut r = *expmap;
    let mut xx = math::dot3(&r, &r);
    if xx > math::PI * math::PI {
        let x = xx.sqrt();
        let scale = (x - 2.0 * math::PI * libm::floor(x / (2.0 * math::PI) + 0.5)) / x;
        for v in r.iter_mut() {
            *v *= scale;
        }
        xx = math::dot3(&r, &r);
    }
    let c = bortz_coef(xx);
    let rxv = math::cross(&r, vel);
    let rxrxv = math::cross(&r, &rxv);
    [
        vel[0] + 0.5 * rxv[0] + c * rxrxv[0],
        vel[1] + 0.5 * rxv[1] + c * rxrxv[1],
        vel[2] + 0.5 * rxv[2] + c * rxrxv[2],
    ]
}
