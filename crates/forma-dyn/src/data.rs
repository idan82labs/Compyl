//! Simulation state and workspace. All buffers are allocated once by [`Data::new`]; the step
//! and every algorithm reuse them (no allocation per step).

use crate::math::{Quat, M3, V3};
use crate::model::Model;
use crate::spatial::{Inertia10, Motion};

/// State (`time, qpos, qvel, act`), inputs (`ctrl, qfrc_applied, xfrc_applied`) and every
/// intermediate quantity of the pipeline, laid out like MuJoCo's `mjData`.
#[derive(Clone, Debug)]
pub struct Data {
    // ---- state and inputs
    pub time: f64,
    pub qpos: Vec<f64>,
    pub qvel: Vec<f64>,
    pub act: Vec<f64>,
    pub ctrl: Vec<f64>,
    /// Generalised forces applied by the user.
    pub qfrc_applied: Vec<f64>,
    /// Cartesian wrenches per body `[force(3); torque(3)]` in world axes, applied at the body's
    /// centre of mass.
    pub xfrc_applied: Vec<[f64; 6]>,
    /// Acceleration of the last forward call / step.
    pub qacc: Vec<f64>,

    // ---- position stage
    pub xpos: Vec<V3>,
    pub xquat: Vec<Quat>,
    pub xmat: Vec<M3>,
    pub xipos: Vec<V3>,
    pub ximat: Vec<M3>,
    pub xanchor: Vec<V3>,
    pub xaxis: Vec<V3>,
    pub subtree_com: Vec<V3>,
    pub cinert: Vec<Inertia10>,
    pub cdof: Vec<Motion>,
    pub crb: Vec<Inertia10>,
    /// Joint-space inertia, sparse rows ([`Model::m_rowadr`]).
    pub qm: Vec<f64>,
    /// `LᵀDL` factor of `qm` in the same layout (`D` on the diagonal entries).
    pub qld: Vec<f64>,
    pub qld_diaginv: Vec<f64>,
    pub ten_length: Vec<f64>,
    /// Dense tendon Jacobians, `ntendon × nv`.
    pub ten_j: Vec<f64>,
    pub actuator_length: Vec<f64>,

    // ---- velocity stage
    pub cvel: Vec<Motion>,
    pub cdof_dot: Vec<Motion>,
    pub ten_velocity: Vec<f64>,
    pub actuator_velocity: Vec<f64>,
    pub qfrc_spring: Vec<f64>,
    pub qfrc_damper: Vec<f64>,
    pub qfrc_passive: Vec<f64>,
    /// Coriolis, centrifugal and gravity forces `c(q, q̇)` (MuJoCo `qfrc_bias`).
    pub qfrc_bias: Vec<f64>,

    // ---- acceleration stage
    pub act_dot: Vec<f64>,
    pub actuator_force: Vec<f64>,
    pub qfrc_actuator: Vec<f64>,
    pub qfrc_smooth: Vec<f64>,
    /// Unconstrained acceleration `M⁻¹ qfrc_smooth`.
    pub qacc_smooth: Vec<f64>,
    /// Constraint forces `Jᵀλ` of the holonomic constraint solve.
    pub qfrc_constraint: Vec<f64>,

    // ---- scratch (reused)
    pub(crate) qh: Vec<f64>,
    pub(crate) qh_diaginv: Vec<f64>,
    pub(crate) scratch_nv: [Vec<f64>; 4],
    pub(crate) mom: Vec<(usize, f64)>,
    pub(crate) free_blocks: Vec<(usize, [f64; 36])>,
    pub(crate) cacc: Vec<Motion>,
    pub(crate) cfrc: Vec<Motion>,
    /// RK4 stages: X (nq+nv+na) ×4, F (nv+na) ×4, dX (2nv+na).
    pub(crate) rk_x: Vec<Vec<f64>>,
    pub(crate) rk_f: Vec<Vec<f64>>,
    pub(crate) rk_dx: Vec<f64>,
    /// Articulated-body algorithm workspace.
    pub(crate) aba: crate::aba::AbaWork,
    /// Constraint rows, multipliers and projection statistics of the last step.
    pub con: crate::constraint::ConWork,
    /// Number of (sub)steps the last [`crate::forward::step`] took: 1 unless an adaptive
    /// hard-constraint step was subdivided ([`crate::model::Options::substep_tol`]).
    pub substeps: usize,
    /// Length of the substep being taken (0: the model's timestep).
    pub(crate) h_sub: f64,
    /// Saved `(time, qpos, qvel, act)` per substep depth, for rejecting a substep.
    pub(crate) save: Vec<Vec<f64>>,
    /// Workspace and statistics of the variational integrator.
    pub var: crate::variational::VarWork,
    /// Contacts of the last [`crate::forward::forward_with`] (from its contact source).
    pub contacts: Vec<crate::contact::Contact>,
    /// Rows, forces and statistics of the last convex constraint solve ([`crate::solver`]).
    pub efc: crate::solver::Efc,
    /// Acceleration of the last convex solve, the warm start of the next one (MuJoCo's
    /// `qacc_warmstart`); used when `warm_valid`.
    pub qacc_warmstart: Vec<f64>,
    pub warm_valid: bool,
    /// Normal force of each contact of the last solve, by key (the first estimate of the
    /// friction bounds of [`crate::model::ContactDamping::Step`]).
    pub contact_fn_prev: Vec<(crate::contact::ContactKey, f64)>,
}

impl Data {
    pub fn new(m: &Model) -> Data {
        let (nq, nv, nu, na, nb) = (m.nq, m.nv, m.nu, m.na, m.nbody());
        let nt = m.tendons.len();
        let nc = m.nc();
        let z = |n: usize| vec![0.0; n];
        let mut d = Data {
            time: 0.0,
            qpos: m.qpos0.clone(),
            qvel: z(nv),
            act: z(na),
            ctrl: z(nu),
            qfrc_applied: z(nv),
            xfrc_applied: vec![[0.0; 6]; nb],
            qacc: z(nv),
            xpos: vec![[0.0; 3]; nb],
            xquat: vec![[1.0, 0.0, 0.0, 0.0]; nb],
            xmat: vec![[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]; nb],
            xipos: vec![[0.0; 3]; nb],
            ximat: vec![[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]; nb],
            xanchor: vec![[0.0; 3]; m.njnt()],
            xaxis: vec![[0.0; 3]; m.njnt()],
            subtree_com: vec![[0.0; 3]; nb],
            cinert: vec![[0.0; 10]; nb],
            cdof: vec![[0.0; 6]; nv],
            crb: vec![[0.0; 10]; nb],
            qm: z(nc),
            qld: z(nc),
            qld_diaginv: z(nv),
            ten_length: z(nt),
            ten_j: z(nt * nv),
            actuator_length: z(nu),
            cvel: vec![[0.0; 6]; nb],
            cdof_dot: vec![[0.0; 6]; nv],
            ten_velocity: z(nt),
            actuator_velocity: z(nu),
            qfrc_spring: z(nv),
            qfrc_damper: z(nv),
            qfrc_passive: z(nv),
            qfrc_bias: z(nv),
            act_dot: z(na),
            actuator_force: z(nu),
            qfrc_actuator: z(nv),
            qfrc_smooth: z(nv),
            qacc_smooth: z(nv),
            qfrc_constraint: z(nv),
            qh: z(nc),
            qh_diaginv: z(nv),
            scratch_nv: [z(nv), z(nv), z(nv), z(nv)],
            mom: Vec::with_capacity(nv),
            free_blocks: Vec::with_capacity(m.njnt()),
            cacc: vec![[0.0; 6]; nb],
            cfrc: vec![[0.0; 6]; nb],
            rk_x: (0..4).map(|_| z(nq + nv + na)).collect(),
            rk_f: (0..4).map(|_| z(nv + na)).collect(),
            rk_dx: z(2 * nv + na),
            aba: crate::aba::AbaWork::new(m),
            con: crate::constraint::ConWork::new(m),
            substeps: 0,
            h_sub: 0.0,
            save: Vec::new(),
            var: Default::default(),
            contacts: Vec::new(),
            efc: Default::default(),
            qacc_warmstart: z(nv),
            warm_valid: false,
            contact_fn_prev: Vec::new(),
        };
        // fixed tendon Jacobians are constant
        for (t, ten) in m.tendons.iter().enumerate() {
            for &(j, c) in &ten.wraps {
                d.ten_j[t * nv + m.joints[j].dofadr] += c;
            }
        }
        d
    }

    /// Reset to `qpos0`, zero velocity, activation, controls and applied forces.
    pub fn reset(&mut self, m: &Model) {
        self.time = 0.0;
        self.qpos.copy_from_slice(&m.qpos0);
        self.qvel.fill(0.0);
        self.act.fill(0.0);
        self.ctrl.fill(0.0);
        self.qfrc_applied.fill(0.0);
        self.xfrc_applied.fill([0.0; 6]);
        self.qacc.fill(0.0);
        self.warm_valid = false;
        self.contact_fn_prev.clear();
    }

    /// Copy of the state `(time, qpos, qvel, act)` as bytes (little-endian f64), for hashing.
    pub fn state_bytes(&self) -> Vec<u8> {
        let mut v =
            Vec::with_capacity(8 * (1 + self.qpos.len() + self.qvel.len() + self.act.len()));
        v.extend_from_slice(&self.time.to_le_bytes());
        for x in self.qpos.iter().chain(&self.qvel).chain(&self.act) {
            v.extend_from_slice(&x.to_le_bytes());
        }
        v
    }
}
