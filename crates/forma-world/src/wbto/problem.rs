//! The projection problem: residuals, constraints and their Jacobians on the key frames.
//!
//! Every internal sample `s` contributes
//! * **dense rows** in `(q_s, q̇_s, q̈_s, f_s)` through inverse dynamics `τ_s = ID(q, q̇, q̈) −
//!   Σ Jᵀf`: the six unactuated base rows (equality, `F/BW`, `M/(BW·h)`), normalised effort
//!   `τ/τ_scale` on every joint dof (cost), and each anatomical torque component against its
//!   limit (inequality, `|τ·u| ≤ frac·limit`);
//! * joint and base **accelerations** (cost);
//! * **contacts** of every held point: on its surface (`sdf = 0`) and not sliding between
//!   consecutive samples (equality); its force in the friction cone shrunk to the lint's
//!   inscribed pyramid at the PASS fraction, with a unilateral normal (inequality); a force
//!   regulariser that grows near the ends of a span so loads shift smoothly;
//! * **penetration** of every contact point that is not held (`sdf ≥ 0`, inequality).
//!
//! Every key contributes posture, base and end-effector **tracking** of the reference, the
//! lint's joint **ranges of motion** and its **pop** measure (M11: leave-one-out cubic
//! residual of every rotation channel and of the hips, hands and feet; inequalities).
//!
//! Equalities and inequalities use the Powell–Hestenes–Rockafellar augmented Lagrangian in
//! least-squares form (`√ρ(c + λ/ρ)`, `√ρ·max(0, g + λ/ρ)`), so the whole objective is a sum of
//! squares that Gauss–Newton linearises. Forces appear only in their own sample's rows and are
//! eliminated per sample (Schur complement), leaving a banded system in the keys.

use std::f64::consts::PI;

use crate::idyn::model::Model;
use crate::idyn::rnea;
use crate::lint::angles::AngleModel;
use crate::lint::scene::Scene;
use crate::math::{up_of, Quat, V3};
use crate::skeleton::{PoseFrame, Skeleton};
use crate::types::World;
use crate::wbto::band::{chol_dense, dot, Band};
use crate::wbto::kin::{gen_force, id, id_derivs, point_jac, BodyForce};
use crate::wbto::traj::{
    chan_dof, d1, d2, exp3, frame_of, local_alpha, local_w, log3, q_of, retract_q, stencil, Keys,
    Samples,
};
use crate::wbto::Options;

/// A contact point on a body.
#[derive(Clone, Debug)]
pub struct Pt {
    pub body: usize,
    pub local: V3,
    pub name: String,
}

/// A contact span on clip frames.
#[derive(Clone, Debug)]
pub struct SpanI {
    pub point: usize,
    pub f0: usize,
    pub f1: usize,
    pub surface: Option<usize>,
}

/// One anatomical torque component with its limits.
#[derive(Clone, Debug)]
pub struct Lim {
    pub body: usize,
    /// Component axis in the body's own axes at zero joint rotation (`rest⁻¹·â·sign`).
    pub u_rest: V3,
    /// Raw limits, N·m (∞ = not judged).
    pub lim_pos: f64,
    pub lim_neg: f64,
    pub joint: String,
    pub pos_name: String,
    pub neg_name: String,
}

/// Interpolation Jacobian of one sample: `δ_t = Σ_K P_{t,K} δ_K`.
#[derive(Clone, Debug, Default)]
pub struct Interp {
    pub klo: usize,
    pub khi: usize,
    pub wpos: Vec<(usize, f64)>,
    /// `[K − klo][channel]` 3×3 row-major.
    pub rot: Vec<Vec<[f64; 9]>>,
}

/// Velocity/acceleration stencil Jacobian of one sample.
#[derive(Clone, Debug, Default)]
pub struct Sten {
    pub lo: usize,
    pub hi: usize,
    /// Scalar weights of the base translation: `v = Σ c1_t p_t`, `a = Σ c2_t p_t`.
    pub c1: Vec<f64>,
    pub c2: Vec<f64>,
    /// `[t − lo][channel]` 3×3: `dω_s = Σ_t V_t δ_t`, `dα_s = Σ_t A_t δ_t`.
    pub rv: Vec<Vec<[f64; 9]>>,
    pub ra: Vec<Vec<[f64; 9]>>,
}

/// Augmented-Lagrangian multipliers and penalties.
#[derive(Clone, Debug)]
pub struct Duals {
    pub base: Vec<[f64; 6]>,
    pub gap: Vec<Vec<f64>>,
    pub slip: Vec<Vec<[f64; 2]>>,
    pub fnorm: Vec<Vec<f64>>,
    pub fric: Vec<Vec<f64>>,
    pub tq: Vec<Vec<[f64; 2]>>,
    pub pen: Vec<Vec<f64>>,
    /// Range of motion `[key][spec][side]`.
    pub rom: Vec<Vec<[f64; 2]>>,
    pub rho_rom: f64,
    /// Pops `[key][channel]` and velocity steps `[key][point]`.
    pub pop: Vec<Vec<f64>>,
    pub jump: Vec<Vec<f64>>,
    pub rho_pop: f64,
    pub rho_jump: f64,
    pub rho_base: f64,
    pub rho_contact: f64,
    pub rho_cone: f64,
    pub rho_torque: f64,
    pub rho_pen: f64,
}

/// Constraint violations (max over the clip), with where they occur.
#[derive(Clone, Debug, Default)]
pub struct Viol {
    /// Base residual force / BW and moment / (BW·h).
    pub base: (f64, usize),
    /// Contact gap, m.
    pub gap: (f64, usize),
    /// Slip per sample, m.
    pub slip: (f64, usize),
    /// Friction-cone or unilateral violation, BW.
    pub cone: (f64, usize),
    /// Torque component over the allowed fraction of the limit (fraction of the limit) and
    /// the limit index.
    pub torque: (f64, usize, usize),
    /// Range-of-motion excess, degrees (key, spec).
    pub rom: (f64, usize, usize),
    /// Pop excess, degrees (key, channel), and velocity-step excess, m/s (key, point).
    pub pop: (f64, usize, usize),
    pub jump: (f64, usize, usize),
    /// Penetration of a free point, m.
    pub pen: (f64, usize),
}

fn upd(slot: &mut (f64, usize), v: f64, s: usize) {
    if v > slot.0 {
        *slot = (v, s);
    }
}

/// Unit scales of the constraint rows.
pub const GAP_UNIT: f64 = 1e-3;
pub const SLIP_UNIT: f64 = 1e-4;
pub const PEN_UNIT: f64 = 1e-3;
/// Smoothing of the friction-cone norm, BW.
const CONE_EPS: f64 = 1e-4;

/// The fixed part of the problem.
pub struct Problem<'a> {
    pub model: &'a Model,
    pub world: &'a World,
    pub scene: Scene,
    pub opts: &'a Options,
    pub nv: usize,
    pub nch: usize,
    pub bw: f64,
    pub h: f64,
    pub up: V3,
    pub n: usize,
    pub k: usize,
    pub dt: f64,
    pub reference: Keys,
    pub points: Vec<Pt>,
    pub spans: Vec<SpanI>,
    /// Held points per sample: `(point, span)`.
    pub held: Vec<Vec<(usize, usize)>>,
    /// Force-regulariser multiplier per held point per sample.
    pub ramp: Vec<Vec<f64>>,
    pub limits: Vec<Lim>,
    /// Effort normaliser per dof (base dofs unused).
    pub tau_scale: Vec<f64>,
    /// Union key range per sample.
    pub ranges: Vec<(usize, usize)>,
    pub band_w: usize,
    /// End effectors `(body, local point)` and their reference positions per key.
    pub effectors: Vec<(usize, V3)>,
    pub eff_ref: Vec<Vec<V3>>,
    /// Friction coefficient used in the cones per span (μ · friction_frac · cos(π/sides)).
    pub mu_eff: Vec<f64>,
    /// Range of motion at the keys (the lint's M9 angle model), when enabled.
    pub rom: Option<Rom>,
    /// Key smoothness as lint M11 judges it, when enabled.
    pub pops: Option<Pops>,
}

/// Lint M11's leave-one-out cubic prediction weights at offsets −2m, −m, +m, +2m.
pub const POP_W: [f64; 4] = [-1.0 / 6.0, 4.0 / 6.0, 4.0 / 6.0, -1.0 / 6.0];
const POP_OFF: [usize; 4] = [0, 1, 3, 4];

/// Key smoothness constraints (lint M11 on the written clip): at every key with a full
/// stencil, the rotation residual of every channel `|Σ w·log(q_g q_f⁻¹)|` (degrees) and the
/// equivalent velocity step `3·fps/m · |x_f − Σ w·x_g|` of the hips, hands and feet (m/s)
/// stay within their bounds: `pop_frac` of the lint's thresholds, or the reference's own
/// residual where that is larger.
pub struct Pops {
    /// Stencil stride (`lint::m11_pops::stride`).
    pub m: usize,
    /// Velocity-step factor `3·fps/m`.
    pub step: f64,
    /// Bodies whose origin (joint position) is judged for velocity steps.
    pub points: Vec<usize>,
    /// Per key and channel, degrees.
    pub rot_bound: Vec<Vec<f64>>,
    /// Per key and point, m/s.
    pub dv_bound: Vec<Vec<f64>>,
}

impl Pops {
    /// Keys `f − 2m … f + 2m` of the stencil centred on `f`, if it fits.
    pub fn stencil(&self, nk: usize, f: usize) -> Option<[usize; 5]> {
        let m = self.m;
        if f < 2 * m || f + 2 * m >= nk {
            return None;
        }
        Some([f - 2 * m, f - m, f, f + m, f + 2 * m])
    }
}

/// Rotation residual vector of the stencil `ks` (centre `ks[2]`) of rotations `q(k)`, rad.
pub fn pop_rot(q: &dyn Fn(usize) -> Quat, ks: &[usize; 5]) -> V3 {
    let inv = q(ks[2]).inverse();
    let mut p = V3::ZERO;
    for (w, &i) in POP_W.iter().zip(&POP_OFF) {
        let mut d = q(ks[i]) * inv;
        if d.w < 0.0 {
            d = -d;
        }
        p += log3(d) * *w;
    }
    p
}

/// Position residual vector `x_f − Σ w·x_g` of the stencil `ks`.
pub fn pop_pos(x: &dyn Fn(usize) -> V3, ks: &[usize; 5]) -> V3 {
    let mut p = x(ks[2]);
    for (w, &i) in POP_W.iter().zip(&POP_OFF) {
        p -= x(ks[i]) * *w;
    }
    p
}

/// Coefficient of key `ks[i]` in [`pop_pos`].
fn pop_coef(i: usize) -> f64 {
    match i {
        0 | 4 => -POP_W[0],
        1 | 3 => -POP_W[1],
        _ => 1.0,
    }
}

/// Joint range-of-motion constraints: the lint's anatomical angles (degrees) at every key,
/// `−bound_neg ≤ angle ≤ bound_pos`, where a bound is the range of motion or, where the
/// reference already exceeds it, the reference's own angle (the projection does not repair
/// the reference's kinematics, but never makes a range violation worse).
pub struct Rom {
    pub angles: AngleModel,
    pub skeleton: Skeleton,
    pub frames: Vec<PoseFrame>,
    /// Per key and spec: (positive bound, negative bound), degrees (∞ when not limited).
    pub bounds: Vec<Vec<(f64, f64)>>,
}

impl Rom {
    /// Angles at generalised position `q` of key `f`.
    pub fn eval(&self, model: &Model, f: usize, q: &[f64]) -> Vec<f64> {
        let fr = frame_of(model, &self.skeleton, &self.frames[f], q);
        self.angles.eval(&self.skeleton.fk(&fr))
    }
}

/// Decision variables.
#[derive(Clone, Debug)]
pub struct Vars {
    pub keys: Keys,
    /// Force per held point per sample (world, N).
    pub forces: Vec<Vec<V3>>,
}

/// Per-sample kinematic state.
pub struct Kin {
    pub smp: Samples,
    pub q: Vec<Vec<f64>>,
    pub v: Vec<Vec<f64>>,
    pub a: Vec<Vec<f64>>,
}

impl Problem<'_> {
    pub fn kin(&self, keys: &Keys) -> Kin {
        let smp = keys.interpolate();
        let q = crate::wbto::traj::sample_qs(self.model, &smp);
        let (v, a) = crate::wbto::traj::states(self.model, &smp, self.dt);
        Kin { smp, q, v, a }
    }

    pub fn body_forces(&self, s: usize, forces: &[V3]) -> Vec<BodyForce> {
        self.held[s]
            .iter()
            .zip(forces)
            .map(|(&(p, _), f)| BodyForce {
                body: self.points[p].body,
                local: self.points[p].local,
                force: *f,
            })
            .collect()
    }

    fn surf(&self, span: usize, p: V3) -> (f64, V3) {
        match self.scene.query_on(self.spans[span].surface, p) {
            Some(h) => (h.sdf, h.normal),
            None => (0.0, self.up),
        }
    }

    /// Torque component of limit `l` from the body's torque and relative rotation.
    pub fn comp(&self, l: &Lim, tau: &[f64], rel: Quat) -> (f64, V3, V3) {
        let d = self.model.bodies[l.body].dof_adr;
        let tb = V3::new(tau[d], tau[d + 1], tau[d + 2]);
        let u = rel.inverse().mul_vec3(l.u_rest);
        (tb.dot(u), u, tb)
    }

    pub fn allowed(&self, l: &Lim) -> (f64, f64) {
        (
            self.opts.torque_frac * l.lim_pos,
            self.opts.torque_frac * l.lim_neg,
        )
    }

    /// Per-sample interpolation Jacobians.
    pub fn interp_jac(&self, keys: &Keys, smp: &Samples) -> Vec<Interp> {
        let _ = smp;
        let h = 1e-6;
        (0..self.n)
            .map(|t| {
                let (f, tf) = keys.seg(t);
                let (klo, khi) = keys.key_range(t);
                let nk = khi - klo + 1;
                let mut rot = vec![vec![[0.0; 9]; self.nch]; nk];
                if tf == 0.0 {
                    for r in rot[f - klo].iter_mut() {
                        *r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
                    }
                    return Interp {
                        klo,
                        khi,
                        wpos: vec![(f, 1.0)],
                        rot,
                    };
                }
                for (ki, kk) in (klo..=khi).enumerate() {
                    for (c, slot) in rot[ki].iter_mut().enumerate() {
                        // Differenced on the smooth evaluation of the same interpolation
                        // (its value differs from the lint's by ~1e-8 rad, which would
                        // otherwise enter the difference quotient).
                        let rti = keys.rot_with(c, t, kk, keys.rot[c][kk]).inverse();
                        let mut m = [0.0; 9];
                        for j in 0..3 {
                            let mut e = V3::ZERO;
                            e[j] = h;
                            let rp = keys.rot_with(c, t, kk, keys.rot[c][kk] * exp3(e));
                            let rm = keys.rot_with(c, t, kk, keys.rot[c][kk] * exp3(-e));
                            let d = (log3(rti * rp) - log3(rti * rm)) / (2.0 * h);
                            m[j] = d.x;
                            m[3 + j] = d.y;
                            m[6 + j] = d.z;
                        }
                        *slot = m;
                    }
                }
                Interp {
                    klo,
                    khi,
                    wpos: keys.pos_weights(t),
                    rot,
                }
            })
            .collect()
    }

    /// Velocity and acceleration stencil Jacobians of sample `s`.
    pub fn sten_jac(&self, smp: &Samples, s: usize) -> Sten {
        let n = self.n;
        let dt = self.dt;
        let (lo, hi) = stencil(n, s);
        let nt = hi - lo + 1;
        let mut c1 = vec![0.0; nt];
        let mut c2 = vec![0.0; nt];
        for (i, t) in (lo..=hi).enumerate() {
            let imp = |j: usize| if j == t { V3::X } else { V3::ZERO };
            c1[i] = d1(&imp, n, s, dt).x;
            c2[i] = d2(&imp, n, s, dt).x;
        }
        let h = 1e-6;
        let mut rv = vec![vec![[0.0; 9]; self.nch]; nt];
        let mut ra = vec![vec![[0.0; 9]; self.nch]; nt];
        for c in 0..self.nch {
            let tr = &smp.rot[c];
            let base = |i: usize| tr[i];
            let w0 = local_w(&base, n, s, dt);
            let a0 = local_alpha(&base, n, s, dt);
            for (i, t) in (lo..=hi).enumerate() {
                for j in 0..3 {
                    let mut e = V3::ZERO;
                    e[j] = h;
                    let pert = tr[t] * exp3(e);
                    let acc = |x: usize| if x == t { pert } else { tr[x] };
                    let dw = (local_w(&acc, n, s, dt) - w0) / h;
                    let da = (local_alpha(&acc, n, s, dt) - a0) / h;
                    for r in 0..3 {
                        rv[i][c][r * 3 + j] = dw[r];
                        ra[i][c][r * 3 + j] = da[r];
                    }
                }
            }
        }
        Sten {
            lo,
            hi,
            c1,
            c2,
            rv,
            ra,
        }
    }
}

/// Local normal equations of one sample (keys `klo..` local, forces eliminated later).
pub struct LocalNe {
    pub klo: usize,
    pub cols: usize,
    pub m: usize,
    pub hkk: Vec<f64>,
    pub hkf: Vec<f64>,
    pub hff: Vec<f64>,
    pub gk: Vec<f64>,
    pub gf: Vec<f64>,
}

impl LocalNe {
    fn new(klo: usize, cols: usize, m: usize) -> Self {
        Self {
            klo,
            cols,
            m,
            hkk: vec![0.0; cols * cols],
            hkf: vec![0.0; cols * m],
            hff: vec![0.0; m * m],
            gk: vec![0.0; cols],
            gf: vec![0.0; m],
        }
    }

    /// Add one row with key-space entries `jk` (dense over `cols`, or sparse via `idx`) and
    /// force entries `jf` (dense over `m`), residual `r`.
    fn dense_row(&mut self, jk: &[f64], jf: &[f64], r: f64) {
        let cols = self.cols;
        for i in 0..cols {
            let a = jk[i];
            if a == 0.0 {
                continue;
            }
            self.gk[i] += a * r;
            let row = &mut self.hkk[i * cols + i..i * cols + cols];
            for (h, b) in row.iter_mut().zip(&jk[i..cols]) {
                *h += a * b;
            }
            for (j, b) in jf.iter().enumerate() {
                self.hkf[i * self.m + j] += a * b;
            }
        }
        self.force_part(jf, r);
    }

    fn force_part(&mut self, jf: &[f64], r: f64) {
        let m = self.m;
        for i in 0..m {
            let a = jf[i];
            if a == 0.0 {
                continue;
            }
            self.gf[i] += a * r;
            for (j, b) in jf.iter().enumerate().take(m).skip(i) {
                self.hff[i * m + j] += a * b;
            }
        }
    }

    fn sparse_row(&mut self, idx: &[usize], val: &[f64], r: f64) {
        let cols = self.cols;
        for (a_i, &i) in idx.iter().enumerate() {
            let a = val[a_i];
            if a == 0.0 {
                continue;
            }
            self.gk[i] += a * r;
            for (b_i, &j) in idx.iter().enumerate() {
                let (lo, hi) = if i <= j { (i, j) } else { (j, i) };
                // Upper triangle only; each unordered pair once per direction.
                if i <= j {
                    self.hkk[lo * cols + hi] += a * val[b_i];
                }
            }
        }
    }
}

/// Map rows given per stencil sample (`rows × nt·nv`, sample-tangent space) to key space
/// (`rows × cols`) through the interpolation Jacobians.
#[expect(
    clippy::too_many_arguments,
    reason = "the stencil's geometry; grouping it would only move the list"
)]
fn map_rows(
    pb: &Problem,
    jt: &[f64],
    rows: usize,
    lo: usize,
    nt: usize,
    interp: &[Interp],
    klo: usize,
    cols: usize,
    chans: Option<&[usize]>,
) -> Vec<f64> {
    let nv = pb.nv;
    let mut out = vec![0.0; rows * cols];
    let all: Vec<usize> = (0..pb.nch).collect();
    let chans = chans.unwrap_or(&all);
    for ti in 0..nt {
        let t = lo + ti;
        let ip = &interp[t];
        for r in 0..rows {
            let src = &jt[r * nt * nv + ti * nv..r * nt * nv + (ti + 1) * nv];
            let dst = &mut out[r * cols..(r + 1) * cols];
            // Base translation.
            if src[0] != 0.0 || src[1] != 0.0 || src[2] != 0.0 {
                for &(kk, w) in &ip.wpos {
                    let o = (kk - klo) * nv;
                    for j in 0..3 {
                        dst[o + j] += src[j] * w;
                    }
                }
            }
            for &c in chans {
                let d = chan_dof(pb.model, c);
                let (s0, s1, s2) = (src[d], src[d + 1], src[d + 2]);
                if s0 == 0.0 && s1 == 0.0 && s2 == 0.0 {
                    continue;
                }
                for (ki, kk) in (ip.klo..=ip.khi).enumerate() {
                    let m = &ip.rot[ki][c];
                    let o = (kk - klo) * nv + d;
                    for j in 0..3 {
                        dst[o + j] += s0 * m[j] + s1 * m[3 + j] + s2 * m[6 + j];
                    }
                }
            }
        }
    }
    out
}

/// Result of evaluating one sample.
pub struct SampleEval {
    pub cost: f64,
    pub ne: Option<LocalNe>,
}

impl Problem<'_> {
    /// Cost (and optionally local normal equations) of sample `s`.
    pub fn eval_sample(
        &self,
        s: usize,
        kin: &Kin,
        forces: &[V3],
        du: &Duals,
        interp: Option<&[Interp]>,
        viol: &mut Viol,
    ) -> SampleEval {
        let model = self.model;
        let nv = self.nv;
        let dt = self.dt;
        let o = self.opts;
        let held = &self.held[s];
        let m = 3 * held.len();
        let bf = self.body_forces(s, forces);
        let jac = interp.is_some();
        let (klo, khi) = self.ranges[s];
        let cols = (khi - klo + 1) * nv;
        let mut ne = if jac {
            Some(LocalNe::new(klo, cols, m))
        } else {
            None
        };
        let mut cost = 0.0;
        let q = &kin.q[s];
        let poses = rnea::fk(model, q);

        // ------------------------------------------------------------ dense rows
        // Rows: base 6, effort (nv−6), limits (2 each, only when active).
        let derivs = if jac {
            Some(id_derivs(model, q, &kin.v[s], &kin.a[s], &bf))
        } else {
            None
        };
        let tau = match &derivs {
            Some(d) => d.tau.clone(),
            None => id(model, q, &kin.v[s], &kin.a[s], &bf),
        };
        // Row list: (residual, weights over τ rows (index, coef), extra q-term on a channel).
        struct DRow {
            r: f64,
            tau: Vec<(usize, f64)>,
            extra: Option<(usize, V3)>,
        }
        let mut drows: Vec<DRow> = Vec::new();
        let sb = du.rho_base.sqrt();
        upd(
            &mut viol.base,
            (V3::new(tau[0], tau[1], tau[2]).length() / self.bw)
                .max(V3::new(tau[3], tau[4], tau[5]).length() / (self.bw * self.h)),
            s,
        );
        for (i, t) in tau.iter().enumerate().take(6) {
            let scale = if i < 3 { self.bw } else { self.bw * self.h };
            let c = t / scale;
            drows.push(DRow {
                r: sb * (c + du.base[s][i] / du.rho_base),
                tau: vec![(i, sb / scale)],
                extra: None,
            });
        }
        let we = (o.w_effort * dt).sqrt();
        for (d, t) in tau.iter().enumerate().take(nv).skip(6) {
            drows.push(DRow {
                r: we * t / self.tau_scale[d],
                tau: vec![(d, we / self.tau_scale[d])],
                extra: None,
            });
        }
        let st = du.rho_torque.sqrt();
        for (li, l) in self.limits.iter().enumerate() {
            let rel = kin.smp.rot[l.body][s];
            let (comp, u, tb) = self.comp(l, &tau, rel);
            let (ap, an) = self.allowed(l);
            let d = model.bodies[l.body].dof_adr;
            for (side, (allow, raw), sign) in
                [(0, (ap, l.lim_pos), 1.0), (1, (an, l.lim_neg), -1.0)]
            {
                if !raw.is_finite() || raw <= 0.0 {
                    continue;
                }
                let g = (sign * comp - allow) / raw;
                if g > viol.torque.0 {
                    viol.torque = (g, s, li);
                }
                let z = g + du.tq[s][li][side] / du.rho_torque;
                if z > 0.0 {
                    let coef = st * sign / raw;
                    drows.push(DRow {
                        r: st * z,
                        tau: vec![(d, coef * u.x), (d + 1, coef * u.y), (d + 2, coef * u.z)],
                        extra: Some((l.body, tb.cross(u) * coef)),
                    });
                }
            }
        }
        for dr in &drows {
            cost += dr.r * dr.r;
        }
        if let (Some(ne), Some(dv), Some(interp)) = (ne.as_mut(), derivs.as_ref(), interp) {
            let sten = self.sten_jac(&kin.smp, s);
            let (lo, hi) = (sten.lo, sten.hi);
            let nt = hi - lo + 1;
            // G_t (nv × nv) for each stencil sample, τ-row space.
            let mut g = vec![0.0; nt * nv * nv];
            for ti in 0..nt {
                let t = lo + ti;
                let gt = &mut g[ti * nv * nv..(ti + 1) * nv * nv];
                if t == s {
                    gt.copy_from_slice(&dv.dq);
                }
                // Base translation: v and a are scalar combinations.
                let (w1, w2) = (sten.c1[ti], sten.c2[ti]);
                for r in 0..nv {
                    for j in 0..3 {
                        gt[r * nv + j] += dv.dv[r * nv + j] * w1 + dv.da[r * nv + j] * w2;
                    }
                }
                for c in 0..self.nch {
                    let d = chan_dof(model, c);
                    let mv = &sten.rv[ti][c];
                    let ma = &sten.ra[ti][c];
                    if mv.iter().all(|x| *x == 0.0) && ma.iter().all(|x| *x == 0.0) {
                        continue;
                    }
                    for r in 0..nv {
                        let pv = &dv.dv[r * nv + d..r * nv + d + 3];
                        let pa = &dv.da[r * nv + d..r * nv + d + 3];
                        for j in 0..3 {
                            gt[r * nv + d + j] += pv[0] * mv[j]
                                + pv[1] * mv[3 + j]
                                + pv[2] * mv[6 + j]
                                + pa[0] * ma[j]
                                + pa[1] * ma[3 + j]
                                + pa[2] * ma[6 + j];
                        }
                    }
                }
            }
            // τ rows in t-space laid out row-major rows × (nt·nv).
            let mut jt = vec![0.0; nv * nt * nv];
            for r in 0..nv {
                for ti in 0..nt {
                    jt[r * nt * nv + ti * nv..r * nt * nv + (ti + 1) * nv]
                        .copy_from_slice(&g[ti * nv * nv + r * nv..ti * nv * nv + (r + 1) * nv]);
                }
            }
            let jk_tau = map_rows(self, &jt, nv, lo, nt, interp, klo, cols, None);
            // ∂τ/∂f = −Jᵀ (unit forces at the held points).
            let mut jf_tau = vec![0.0; nv * m];
            let mut gf = vec![0.0; nv];
            for (hi_, &(p, _)) in held.iter().enumerate() {
                let pt = &self.points[p];
                let pw = poses[pt.body].transform_point(pt.local);
                for ax in 0..3 {
                    let mut e = V3::ZERO;
                    e[ax] = 1.0;
                    gen_force(model, &poses, pt.body, pw, e, &mut gf);
                    for r in 0..nv {
                        jf_tau[r * m + 3 * hi_ + ax] = -gf[r];
                    }
                }
            }
            let mut jk = vec![0.0; cols];
            let mut jf = vec![0.0; m];
            for dr in &drows {
                jk.iter_mut().for_each(|x| *x = 0.0);
                jf.iter_mut().for_each(|x| *x = 0.0);
                for &(ti, c) in &dr.tau {
                    for (x, y) in jk.iter_mut().zip(&jk_tau[ti * cols..(ti + 1) * cols]) {
                        *x += c * y;
                    }
                    for (x, y) in jf.iter_mut().zip(&jf_tau[ti * m..(ti + 1) * m]) {
                        *x += c * y;
                    }
                }
                if let Some((body, e)) = dr.extra {
                    // Direct dependence on the body's own rotation at sample s.
                    let d = model.bodies[body].dof_adr;
                    let ip = &interp[s];
                    for (ki, kk) in (ip.klo..=ip.khi).enumerate() {
                        let mm = &ip.rot[ki][body];
                        let o = (kk - klo) * nv + d;
                        for j in 0..3 {
                            jk[o + j] += e.x * mm[j] + e.y * mm[3 + j] + e.z * mm[6 + j];
                        }
                    }
                }
                ne.dense_row(&jk, &jf, dr.r);
            }

            // -------------------------------------------------------- accelerations
            let wa = (o.w_acc * dt).sqrt();
            let wab = (o.w_acc_lin * dt).sqrt();
            for c in 0..self.nch {
                let d = chan_dof(model, c);
                let w = wa;
                for r in 0..3 {
                    let res = w * kin.a[s][d + r];
                    cost += res * res;
                    let (idx, val) = chan_row(self, &sten, interp, klo, c, r, w);
                    ne.sparse_row(&idx, &val, res);
                }
            }
            // Base linear acceleration.
            for r in 0..3 {
                let res = wab * kin.a[s][r];
                cost += res * res;
                let mut acc: Vec<(usize, f64)> = Vec::new();
                for ti in 0..nt {
                    let t = lo + ti;
                    let w2 = sten.c2[ti];
                    if w2 == 0.0 {
                        continue;
                    }
                    for &(kk, wp) in &interp[t].wpos {
                        let col = (kk - klo) * nv + r;
                        match acc.iter_mut().find(|e| e.0 == col) {
                            Some(e) => e.1 += wab * w2 * wp,
                            None => acc.push((col, wab * w2 * wp)),
                        }
                    }
                }
                let (idx, val): (Vec<usize>, Vec<f64>) = acc.into_iter().unzip();
                ne.sparse_row(&idx, &val, res);
            }
        } else {
            let wa = (o.w_acc * dt).sqrt();
            let wab = (o.w_acc_lin * dt).sqrt();
            for c in 0..self.nch {
                let d = chan_dof(model, c);
                for r in 0..3 {
                    let res = wa * kin.a[s][d + r];
                    cost += res * res;
                }
            }
            for r in 0..3 {
                let res = wab * kin.a[s][r];
                cost += res * res;
            }
        }

        // ------------------------------------------------------------ contacts
        let sc = du.rho_contact.sqrt();
        let scone = du.rho_cone.sqrt();
        let mut pj = vec![0.0; 3 * nv];
        let mut pj_prev = vec![0.0; 3 * nv];
        let poses_prev = if s > 0 {
            Some(rnea::fk(model, &kin.q[s - 1]))
        } else {
            None
        };
        for (hi_, &(p, span)) in held.iter().enumerate() {
            let pt = &self.points[p];
            let pw = poses[pt.body].transform_point(pt.local);
            let (sdf, n) = self.surf(span, pw);
            // Gap (equality).
            let c = sdf / GAP_UNIT;
            upd(&mut viol.gap, sdf.abs(), s);
            let r = sc * (c + du.gap[s][hi_] / du.rho_contact);
            cost += r * r;
            if let (Some(ne), Some(interp)) = (ne.as_mut(), interp) {
                point_jac(model, &poses, pt.body, pw, &mut pj);
                let row: Vec<f64> = (0..nv)
                    .map(|j| {
                        sc / GAP_UNIT * (n.x * pj[j] + n.y * pj[nv + j] + n.z * pj[2 * nv + j])
                    })
                    .collect();
                let (idx, val) = sample_row(self, interp, klo, s, &row, pt.body);
                ne.sparse_row(&idx, &val, r);
            }
            // Slip against the previous sample of the same span (equality, tangential).
            let prev_held = s > 0
                && self.held[s - 1]
                    .iter()
                    .any(|&(pp, sp)| pp == p && sp == span);
            if let (true, Some(pz)) = (prev_held, poses_prev.as_ref()) {
                let pp = pz[pt.body].transform_point(pt.local);
                let dpos = pw - pp;
                let t1 = n.any_orthonormal_vector();
                let t2 = n.cross(t1);
                upd(&mut viol.slip, (dpos - n * dpos.dot(n)).length(), s);
                if let (Some(_), Some(_)) = (ne.as_ref(), interp) {
                    point_jac(model, &poses, pt.body, pw, &mut pj);
                    point_jac(model, pz, pt.body, pp, &mut pj_prev);
                }
                for (ti, tv) in [t1, t2].iter().enumerate() {
                    let c = dpos.dot(*tv) / SLIP_UNIT;
                    let r = sc * (c + du.slip[s][hi_][ti] / du.rho_contact);
                    cost += r * r;
                    if let (Some(ne), Some(interp)) = (ne.as_mut(), interp) {
                        let k = sc / SLIP_UNIT;
                        let row_s: Vec<f64> = (0..nv)
                            .map(|j| k * (tv.x * pj[j] + tv.y * pj[nv + j] + tv.z * pj[2 * nv + j]))
                            .collect();
                        let row_p: Vec<f64> = (0..nv)
                            .map(|j| {
                                -k * (tv.x * pj_prev[j]
                                    + tv.y * pj_prev[nv + j]
                                    + tv.z * pj_prev[2 * nv + j])
                            })
                            .collect();
                        let (mut idx, mut val) = sample_row(self, interp, klo, s, &row_s, pt.body);
                        let (idx2, val2) = sample_row(self, interp, klo, s - 1, &row_p, pt.body);
                        merge(&mut idx, &mut val, &idx2, &val2);
                        ne.sparse_row(&idx, &val, r);
                    }
                }
            }
            // Cone (inequality) on the force, and the regulariser.
            let f = forces[hi_] / self.bw;
            let fnn = f.dot(n);
            let ft = f - n * fnn;
            let ftn = (ft.length_squared() + CONE_EPS * CONE_EPS).sqrt();
            let mu = self.mu_eff[span];
            let g_n = -fnn;
            let g_t = ftn - CONE_EPS - mu * fnn;
            upd(&mut viol.cone, g_n.max(g_t).max(0.0), s);
            let mut jf = vec![0.0; m];
            for (gi, (g, lam)) in [(g_n, du.fnorm[s][hi_]), (g_t, du.fric[s][hi_])]
                .iter()
                .enumerate()
            {
                let z = g + lam / du.rho_cone;
                if z <= 0.0 {
                    continue;
                }
                let r = scone * z;
                cost += r * r;
                if let Some(ne) = ne.as_mut() {
                    let grad = if gi == 0 {
                        -n
                    } else {
                        // ∂‖f_t‖/∂f = f_t/‖f_t‖ (projected), minus μ n.
                        ft / ftn - n * mu
                    };
                    jf.iter_mut().for_each(|x| *x = 0.0);
                    for ax in 0..3 {
                        jf[3 * hi_ + ax] = scone * grad[ax] / self.bw;
                    }
                    ne.force_part(&jf, r);
                }
            }
            let wf = (o.w_force * dt * self.ramp[s][hi_]).sqrt();
            for ax in 0..3 {
                let r = wf * f[ax];
                cost += r * r;
                if let Some(ne) = ne.as_mut() {
                    jf.iter_mut().for_each(|x| *x = 0.0);
                    jf[3 * hi_ + ax] = wf / self.bw;
                    ne.force_part(&jf, r);
                }
            }
        }

        // ------------------------------------------------------------ penetration
        if !self.scene.is_empty() {
            let sp = du.rho_pen.sqrt();
            for (p, pt) in self.points.iter().enumerate() {
                if held.iter().any(|&(hp, _)| hp == p) {
                    continue;
                }
                let pw = poses[pt.body].transform_point(pt.local);
                let Some(hit) = self.scene.query(pw) else {
                    continue;
                };
                upd(&mut viol.pen, (-hit.sdf).max(0.0), s);
                let g = -hit.sdf / PEN_UNIT;
                let z = g + du.pen[s][p] / du.rho_pen;
                if z <= 0.0 {
                    continue;
                }
                let r = sp * z;
                cost += r * r;
                if let (Some(ne), Some(interp)) = (ne.as_mut(), interp) {
                    point_jac(model, &poses, pt.body, pw, &mut pj);
                    let n = hit.normal;
                    let row: Vec<f64> = (0..nv)
                        .map(|j| {
                            -sp / PEN_UNIT * (n.x * pj[j] + n.y * pj[nv + j] + n.z * pj[2 * nv + j])
                        })
                        .collect();
                    let (idx, val) = sample_row(self, interp, klo, s, &row, pt.body);
                    ne.sparse_row(&idx, &val, r);
                }
            }
        }
        SampleEval { cost, ne }
    }

    /// Cost and normal equations of the key-level rows (tracking) of key `f`.
    pub fn eval_key(
        &self,
        keys: &Keys,
        f: usize,
        du: &Duals,
        viol: &mut Viol,
        band: Option<(&mut Band, &mut [f64])>,
    ) -> f64 {
        let nv = self.nv;
        let o = self.opts;
        let model = self.model;
        let wk = 1.0 / keys.fps;
        let mut cost = 0.0;
        let mut rows: Vec<(Vec<(usize, f64)>, f64)> = Vec::new();
        // Base translation.
        let wb = (o.w_base * wk).sqrt();
        let dp = keys.pos[f] - self.reference.pos[f];
        for j in 0..3 {
            rows.push((vec![(j, wb)], wb * dp[j]));
        }
        // Rotations.
        for c in 0..self.nch {
            let w = if c == 0 { o.w_base_rot } else { o.w_posture };
            let w = (w * wk).sqrt();
            let d = chan_dof(model, c);
            let e = log3(self.reference.rot[c][f].inverse() * keys.rot[c][f]);
            for j in 0..3 {
                rows.push((vec![(d + j, w)], w * e[j]));
            }
        }
        // End effectors.
        if !self.effectors.is_empty() && o.w_effector > 0.0 {
            let q = keys.q(model, f);
            let poses = rnea::fk(model, &q);
            let mut pj = vec![0.0; 3 * nv];
            let w = (o.w_effector * wk).sqrt();
            for (e, &(b, local)) in self.effectors.iter().enumerate() {
                let p = poses[b].transform_point(local);
                let d = p - self.eff_ref[f][e];
                point_jac(model, &poses, b, p, &mut pj);
                for r in 0..3 {
                    let entries: Vec<(usize, f64)> = (0..nv)
                        .filter(|&j| pj[r * nv + j] != 0.0)
                        .map(|j| (j, w * pj[r * nv + j]))
                        .collect();
                    rows.push((entries, w * d[r]));
                }
            }
        }
        // Range of motion (shifted penalty, degrees).
        if let Some(rom) = self.rom.as_ref() {
            let q = keys.q(model, f);
            let vals = rom.eval(model, f, &q);
            let sr = du.rho_rom.sqrt();
            let mut active: Vec<(usize, f64, f64)> = Vec::new();
            for (i, (&v, &(bp, bn))) in vals.iter().zip(&rom.bounds[f]).enumerate() {
                for (side, gval, sign) in [(0, v - bp, 1.0), (1, -v - bn, -1.0)] {
                    if !gval.is_finite() {
                        continue;
                    }
                    if gval > viol.rom.0 {
                        viol.rom = (gval, f, i);
                    }
                    let z = gval + du.rom[f][i][side] / du.rho_rom;
                    if z > 0.0 {
                        active.push((i, sign, sr * z));
                    }
                }
            }
            if !active.is_empty() {
                // Angle Jacobian by central differences over the rotation channels.
                let h = 1e-6;
                let mut jac = vec![vec![0.0; nv]; vals.len()];
                if band.is_some() {
                    for c in 0..self.nch {
                        let d = chan_dof(model, c);
                        for j in 0..3 {
                            let mut st = vec![0.0; nv];
                            st[d + j] = h;
                            let qp = retract_q(model, &q, &st);
                            st[d + j] = -h;
                            let qm = retract_q(model, &q, &st);
                            let vp = rom.eval(model, f, &qp);
                            let vm = rom.eval(model, f, &qm);
                            for (i, row) in jac.iter_mut().enumerate() {
                                row[d + j] = (vp[i] - vm[i]) / (2.0 * h);
                            }
                        }
                    }
                }
                for (i, sign, r) in active {
                    let ent: Vec<(usize, f64)> = jac[i]
                        .iter()
                        .enumerate()
                        .filter(|(_, a)| **a != 0.0)
                        .map(|(j, a)| (j, sr * sign * a))
                        .collect();
                    rows.push((ent, r));
                }
            }
        }
        // Pops and velocity steps (shifted penalties over the stencil's keys; absolute
        // indices).
        let o0 = f * nv;
        for (ent, _) in rows.iter_mut() {
            for e in ent.iter_mut() {
                e.0 += o0;
            }
        }
        if let Some(pp) = self.pops.as_ref() {
            self.pop_rows(pp, keys, f, du, viol, band.is_some(), &mut rows);
        }
        for (_, r) in &rows {
            cost += r * r;
        }
        if let Some((band, g)) = band {
            for (ent, r) in &rows {
                for &(i, a) in ent {
                    g[i] += a * r;
                    for &(j, b) in ent {
                        if j <= i {
                            band.add(i, j, a * b);
                        }
                    }
                }
            }
        }
        cost
    }

    /// M11 rows of the stencil centred on key `f` (absolute key-space indices).
    #[expect(
        clippy::too_many_arguments,
        reason = "one call site; the arguments are the evaluation's state"
    )]
    fn pop_rows(
        &self,
        pp: &Pops,
        keys: &Keys,
        f: usize,
        du: &Duals,
        viol: &mut Viol,
        jac: bool,
        rows: &mut Vec<(Vec<(usize, f64)>, f64)>,
    ) {
        let nv = self.nv;
        let model = self.model;
        let Some(ks) = pp.stencil(keys.len(), f) else {
            return;
        };
        let h = 1e-6;
        // Rotation channels, degrees.
        let sr = du.rho_pop.sqrt();
        for c in 0..self.nch {
            let rc = &keys.rot[c];
            let p = pop_rot(&|k| rc[k], &ks);
            let val = p.length().to_degrees();
            let gval = val - pp.rot_bound[f][c];
            if gval > viol.pop.0 {
                viol.pop = (gval, f, c);
            }
            let z = gval + du.pop[f][c] / du.rho_pop;
            if z <= 0.0 {
                continue;
            }
            let mut ent = Vec::new();
            if jac {
                let d = chan_dof(model, c);
                for &kk in &ks {
                    for j in 0..3 {
                        let mut e = V3::ZERO;
                        e[j] = h;
                        let qp = rc[kk] * exp3(e);
                        let qm = rc[kk] * exp3(-e);
                        let vp = pop_rot(&|k| if k == kk { qp } else { rc[k] }, &ks).length();
                        let vm = pop_rot(&|k| if k == kk { qm } else { rc[k] }, &ks).length();
                        let a = (vp - vm).to_degrees() / (2.0 * h);
                        if a != 0.0 {
                            ent.push((kk * nv + d + j, sr * a));
                        }
                    }
                }
            }
            rows.push((ent, sr * z));
        }
        // Velocity steps of the hips, hands and feet, m/s.
        if pp.points.is_empty() {
            return;
        }
        let poses: Vec<Vec<crate::math::Pose>> = ks
            .iter()
            .map(|&k| rnea::fk(model, &keys.q(model, k)))
            .collect();
        let sj = du.rho_jump.sqrt();
        let mut pj = vec![0.0; 3 * nv];
        for (pi, &b) in pp.points.iter().enumerate() {
            let x = |k: usize| {
                let i = ks.iter().position(|&kk| kk == k).unwrap_or(2);
                poses[i][b].translation
            };
            let r = pop_pos(&x, &ks);
            let val = pp.step * r.length();
            let gval = val - pp.dv_bound[f][pi];
            if gval > viol.jump.0 {
                viol.jump = (gval, f, pi);
            }
            let z = gval + du.jump[f][pi] / du.rho_jump;
            if z <= 0.0 {
                continue;
            }
            let mut ent = Vec::new();
            if jac && r.length() > 0.0 {
                let u = r / r.length();
                for (i, &kk) in ks.iter().enumerate() {
                    let pos = poses[i][b].translation;
                    point_jac(model, &poses[i], b, pos, &mut pj);
                    let cf = pop_coef(i) * pp.step;
                    for j in 0..nv {
                        let a = u.x * pj[j] + u.y * pj[nv + j] + u.z * pj[2 * nv + j];
                        if a != 0.0 {
                            ent.push((kk * nv + j, sj * cf * a));
                        }
                    }
                }
            }
            rows.push((ent, sj * z));
        }
    }
}

/// Key-space entries of acceleration component `r` of channel `c` at the sample of `sten`.
fn chan_row(
    pb: &Problem,
    sten: &Sten,
    interp: &[Interp],
    klo: usize,
    c: usize,
    r: usize,
    w: f64,
) -> (Vec<usize>, Vec<f64>) {
    let nv = pb.nv;
    let d = chan_dof(pb.model, c);
    let mut acc: Vec<(usize, f64)> = Vec::new();
    for (ti, t) in (sten.lo..=sten.hi).enumerate() {
        let a = &sten.ra[ti][c];
        let arow = [a[r * 3], a[r * 3 + 1], a[r * 3 + 2]];
        if arow.iter().all(|x| *x == 0.0) {
            continue;
        }
        let ip = &interp[t];
        for (ki, kk) in (ip.klo..=ip.khi).enumerate() {
            let m = &ip.rot[ki][c];
            for j in 0..3 {
                let v = w * (arow[0] * m[j] + arow[1] * m[3 + j] + arow[2] * m[6 + j]);
                let col = (kk - klo) * nv + d + j;
                match acc.iter_mut().find(|e| e.0 == col) {
                    Some(e) => e.1 += v,
                    None => acc.push((col, v)),
                }
            }
        }
    }
    acc.into_iter().unzip()
}

/// Key-space entries of a row given in the tangent of sample `t` (only base and the chain of
/// `body` are non-zero).
fn sample_row(
    pb: &Problem,
    interp: &[Interp],
    klo: usize,
    t: usize,
    row: &[f64],
    body: usize,
) -> (Vec<usize>, Vec<f64>) {
    let nv = pb.nv;
    let ip = &interp[t];
    let mut acc: Vec<(usize, f64)> = Vec::new();
    let mut push = |col: usize, v: f64| match acc.iter_mut().find(|e| e.0 == col) {
        Some(e) => e.1 += v,
        None => acc.push((col, v)),
    };
    for &(kk, w) in &ip.wpos {
        for (j, x) in row.iter().enumerate().take(3) {
            if *x != 0.0 {
                push((kk - klo) * nv + j, x * w);
            }
        }
    }
    for c in crate::wbto::kin::chain(pb.model, body) {
        let d = chan_dof(pb.model, c);
        let (s0, s1, s2) = (row[d], row[d + 1], row[d + 2]);
        for (ki, kk) in (ip.klo..=ip.khi).enumerate() {
            let m = &ip.rot[ki][c];
            for j in 0..3 {
                push(
                    (kk - klo) * nv + d + j,
                    s0 * m[j] + s1 * m[3 + j] + s2 * m[6 + j],
                );
            }
        }
    }
    acc.into_iter().unzip()
}

fn merge(idx: &mut Vec<usize>, val: &mut Vec<f64>, idx2: &[usize], val2: &[f64]) {
    for (i, v) in idx2.iter().zip(val2) {
        match idx.iter().position(|x| x == i) {
            Some(p) => val[p] += v,
            None => {
                idx.push(*i);
                val.push(*v);
            }
        }
    }
}

/// Eliminate the forces of a local system into the band: `H_KK − H_Kf H_ff⁻¹ H_fK`.
/// Returns what back-substitution needs: the factor of `H_ff`, `Y = L⁻¹H_fK` and `z = L⁻¹g_f`.
pub struct Elim {
    pub klo: usize,
    pub cols: usize,
    pub m: usize,
    pub l: Vec<f64>,
    pub y: Vec<f64>,
    pub z: Vec<f64>,
}

pub fn eliminate(
    ne: &mut LocalNe,
    mu: f64,
    band: &mut Band,
    g: &mut [f64],
    nv: usize,
) -> Option<Elim> {
    let (cols, m) = (ne.cols, ne.m);
    // Mirror upper triangles.
    for i in 0..cols {
        for j in 0..i {
            ne.hkk[i * cols + j] = ne.hkk[j * cols + i];
        }
    }
    let mut elim = None;
    if m > 0 {
        for i in 0..m {
            for j in 0..i {
                ne.hff[i * m + j] = ne.hff[j * m + i];
            }
            ne.hff[i * m + i] += mu * ne.hff[i * m + i].max(1e-12) + 1e-12;
        }
        let l = chol_dense(&ne.hff, m)?;
        // Y = L⁻¹ H_fK  (m × cols): forward substitution column by column.
        let mut y = vec![0.0; m * cols];
        for c in 0..cols {
            for i in 0..m {
                let mut sacc = ne.hkf[c * m + i];
                for k in 0..i {
                    sacc -= l[i * m + k] * y[k * cols + c];
                }
                y[i * cols + c] = sacc / l[i * m + i];
            }
        }
        let mut z = ne.gf.clone();
        for i in 0..m {
            let sacc = dot(&l[i * m..i * m + i], &z[..i]);
            z[i] = (z[i] - sacc) / l[i * m + i];
        }
        // H_KK −= YᵀY, g_K −= Yᵀz.
        for k in 0..m {
            let yk = &y[k * cols..(k + 1) * cols];
            let zk = z[k];
            for i in 0..cols {
                let a = yk[i];
                if a == 0.0 {
                    continue;
                }
                ne.gk[i] -= a * zk;
                let row = &mut ne.hkk[i * cols..i * cols + i + 1];
                for (h, b) in row.iter_mut().zip(&yk[..=i]) {
                    *h -= a * b;
                }
            }
        }
        elim = Some(Elim {
            klo: ne.klo,
            cols,
            m,
            l,
            y,
            z,
        });
    }
    let o = ne.klo * nv;
    for i in 0..cols {
        g[o + i] += ne.gk[i];
        let row = &ne.hkk[i * cols..i * cols + i + 1];
        for (j, v) in row.iter().enumerate() {
            if *v != 0.0 {
                band.add(o + i, o + j, *v);
            }
        }
    }
    if m == 0 {
        return Some(Elim {
            klo: ne.klo,
            cols,
            m: 0,
            l: Vec::new(),
            y: Vec::new(),
            z: Vec::new(),
        });
    }
    elim
}

/// Force step of a sample from the key step: `δf = −L⁻ᵀ(z + Y δK)`.
pub fn force_step(e: &Elim, dk: &[f64], nv: usize) -> Vec<f64> {
    let m = e.m;
    if m == 0 {
        return Vec::new();
    }
    let o = e.klo * nv;
    let mut w: Vec<f64> = (0..m)
        .map(|i| e.z[i] + dot(&e.y[i * e.cols..(i + 1) * e.cols], &dk[o..o + e.cols]))
        .collect();
    for i in (0..m).rev() {
        w[i] /= e.l[i * m + i];
        let wi = w[i];
        for (k, x) in w.iter_mut().enumerate().take(i) {
            *x -= e.l[i * m + k] * wi;
        }
    }
    w.iter().map(|x| -x).collect()
}

/// Rest-pose angle of friction-pyramid inscription.
pub fn inscribed(sides: usize) -> f64 {
    (PI / sides.max(3) as f64).cos()
}

/// Gravity direction helper.
pub fn up_dir(world: &World) -> V3 {
    up_of(world.rules.gravity)
}

/// Quaternion helper for tests.
pub fn q_at(pb: &Problem, keys: &Keys, f: usize) -> Vec<f64> {
    q_of(pb.model, keys.pos[f], |c| keys.rot[c][f])
}
