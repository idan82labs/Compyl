//! Per-sample inverse dynamics of a clip with contact-force distribution.
//!
//! For every internal sample:
//! 1. RNEA without contacts gives the wrench the environment must supply: the base
//!    generalised force `[F; τ]`, i.e. `F_req = M(c̈ − g)` and, about the COM, `N_req`.
//! 2. Contacts active at the sample are exactly the lint's (`lint::contacts::label`, then
//!    `Contacts::active`), with the lint's surface normal and friction per point
//!    (`Scene::query_on`, default friction otherwise).
//! 3. Forces: the lint's regularised problem (R3 §5.3) over friction-pyramid generators —
//!    `min_{λ≥0} ‖Gλ − w_req‖² + ε‖λ‖²` in body-weight units (forces / BW, moments about the
//!    COM / (BW·h_com)), the same columns as M6/M7 (8-sided inscribed pyramids, one edge
//!    aligned with the required tangential force), ε = 1e-6. It minimises the base residual
//!    first and the generator-weight norm second. The lint's active-set NNLS stops at a KKT
//!    tolerance far above ε (it only needs the residual) and returns sparse, arbitrary splits;
//!    here the problem is solved to convergence through its 6-D strongly convex dual
//!    ([`min_norm_nnls`]), so the split between simultaneous contacts is the unique
//!    minimum-norm one. Normal forces are unilateral by construction.
//! 4. RNEA again with those forces applied at the contact points gives the joint torques and
//!    the base residual (the "hand of god" wrench that no contact can supply).

use std::f64::consts::TAU;

use crate::idyn::model::Model;
use crate::idyn::rnea::{self, BodyKin, ExtForce};
use crate::idyn::state::States;
use crate::lint::contacts::Contacts;
use crate::lint::nnls::{self, Col};
use crate::lint::scene::Scene;
use crate::lint::Thresholds;
use crate::math::{up_of, V3};
use crate::skeleton::Character;
use crate::types::World;

/// Regulariser ε (normalised units), as the lint.
const EPS: f64 = 1e-6;
/// ZMP is reported only above this normal load (fraction of BW), as the lint's M5.
const ZMP_MIN_FN_BW: f64 = crate::lint::dynamics::ZMP_MIN_FN_BW;

/// One loaded contact point at one sample.
#[derive(Clone, Debug)]
pub struct ContactForce {
    /// Index into `Skeleton::contacts`.
    pub point: usize,
    /// Model body the point belongs to.
    pub body: usize,
    /// World position, m.
    pub pos: V3,
    /// Surface normal (unit, world).
    pub normal: V3,
    pub mu: f64,
    /// Force the surface applies to the body, N (world).
    pub force: V3,
    /// World body the point rests on, when known.
    pub surface: Option<usize>,
}

/// Inverse dynamics of one internal sample.
#[derive(Clone, Debug)]
pub struct Sample {
    pub s: usize,
    /// Generalised force with the contact forces applied (MuJoCo layout). The base part
    /// (first six entries) is the residual wrench; the rest are joint torques in child axes.
    pub tau: Vec<f64>,
    pub contacts: Vec<ContactForce>,
    /// Required environment force `M(c̈ − g)` and moment about the COM, world.
    pub f_req: V3,
    pub n_req: V3,
    /// Residual force (world) and moment about the COM (world).
    pub res_force: V3,
    pub res_moment: V3,
    pub com: V3,
    pub com_vel: V3,
    pub com_acc: V3,
    /// Zero-moment point of the required wrench on the support plane, when defined.
    pub zmp: Option<V3>,
    /// Centre of pressure of the distributed contact forces, when defined.
    pub cop: Option<V3>,
    /// Mechanical power per body's joint `τ·ω̂`, W (0 for the base).
    pub power: Vec<f64>,
}

/// Everything the analysis reads besides the states.
pub struct Env<'a> {
    pub model: &'a Model,
    pub world: &'a World,
    pub ch: &'a Character,
    pub scene: &'a Scene,
    pub contacts: &'a Contacts,
    pub th: &'a Thresholds,
    /// Internal samples per clip frame (for `Contacts::active`).
    pub k: usize,
    /// Moment normaliser (standing COM height), m.
    pub h_com: f64,
    /// Imported motion (lint 2): contact points per limb. A loaded limb then supports on all
    /// of its sole points, each projected onto the surface it stands on, as in the lint's
    /// centroidal dynamics. `None` for planned motion (the points actually in contact).
    pub limbs: Option<&'a [Vec<usize>]>,
}

impl Env<'_> {
    pub fn bw(&self) -> f64 {
        let g = self.model.gravity.length();
        self.model.mass * if g < 1e-6 { 1.0 } else { g }
    }

    /// Analyse sample `s` at state `(q, v, a)`; contact activity follows sample `s`.
    pub fn sample(&self, s: usize, q: &[f64], v: &[f64], a: &[f64]) -> Sample {
        let model = self.model;
        let k = rnea::kinematics(model, q, v, a);
        let free = rnea::rnea_kin(model, &k, a, &[], true);
        let (com, com_vel, com_acc) = rnea::com(model, &k);
        let p0 = k.pose[0].translation;
        let f_req = V3::new(free[0], free[1], free[2]);
        let m_o = k.pose[0]
            .rotation
            .mul_vec3(V3::new(free[3], free[4], free[5]));
        let n_req = m_o - (com - p0).cross(f_req);

        let contacts = self.distribute(s, &k, com, f_req, n_req);
        let ext: Vec<ExtForce> = contacts
            .iter()
            .map(|c| ExtForce {
                body: c.body,
                point: c.pos,
                force: c.force,
            })
            .collect();
        let tau = rnea::rnea_kin(model, &k, a, &ext, true);
        let res_force = V3::new(tau[0], tau[1], tau[2]);
        let res_mo = k.pose[0].rotation.mul_vec3(V3::new(tau[3], tau[4], tau[5]));
        let res_moment = res_mo - (com - p0).cross(res_force);
        let mut power = vec![0.0; model.bodies.len()];
        for (b, body) in model.bodies.iter().enumerate().skip(1) {
            let d = body.dof_adr;
            power[b] = tau[d] * v[d] + tau[d + 1] * v[d + 1] + tau[d + 2] * v[d + 2];
        }
        let (zmp, cop) = self.zmp_cop(&contacts, com, f_req, n_req);
        Sample {
            s,
            tau,
            contacts,
            f_req,
            n_req,
            res_force,
            res_moment,
            com,
            com_vel,
            com_acc,
            zmp,
            cop,
            power,
        }
    }

    fn distribute(
        &self,
        s: usize,
        k: &BodyKin,
        com: V3,
        f_req: V3,
        n_req: V3,
    ) -> Vec<ContactForce> {
        let model = self.model;
        let sk = &self.ch.skeleton;
        let up = up_of(model.gravity);
        let mut out: Vec<ContactForce> = Vec::new();
        let mut active = self.contacts.active(s, self.k);
        if let Some(limbs) = self.limbs {
            let mut all: Vec<(usize, Option<usize>)> = Vec::new();
            for &(p, surf) in &active {
                let one = [p];
                let pts = limbs
                    .iter()
                    .find(|l| l.contains(&p))
                    .map_or(&one[..], |l| l.as_slice());
                for &q in pts {
                    if !all.iter().any(|x| x.0 == q) {
                        all.push((q, surf));
                    }
                }
            }
            all.sort_by_key(|x| x.0);
            active = all;
        }
        for (p, span_body) in active {
            let cp = &sk.contacts[p];
            let Some(body) = model.body_of_joint.get(cp.joint).copied().flatten() else {
                continue;
            };
            let mut pos = k.pose[body].transform_point(cp.local);
            let (normal, mu, surface) = match self.scene.query_on(span_body, pos) {
                Some(hit) => {
                    if self.limbs.is_some() {
                        pos = hit.point;
                    }
                    (
                        hit.normal,
                        self.world.bodies[hit.body].material.friction.max(0.0),
                        Some(hit.body),
                    )
                }
                None => (up, self.th.default_friction, None),
            };
            out.push(ContactForce {
                point: p,
                body,
                pos,
                normal,
                mu,
                force: V3::ZERO,
                surface,
            });
        }
        if out.is_empty() {
            return out;
        }
        let bw = self.bw();
        let h = self.h_com;
        let w = [
            f_req.x / bw,
            f_req.y / bw,
            f_req.z / bw,
            n_req.x / (bw * h),
            n_req.y / (bw * h),
            n_req.z / (bw * h),
        ];
        let fwd = k.pose[0].rotation.mul_vec3(model.bodies[0].anat.fwd);
        let sides = self.th.pyramid_sides.max(3);
        let mut cols: Vec<Col> = Vec::new();
        let mut gens: Vec<(usize, V3)> = Vec::new();
        for (ci, ct) in out.iter().enumerate() {
            let n = ct.normal;
            let arm = ct.pos - com;
            if ct.mu <= 0.0 {
                let m = arm.cross(n) / h;
                cols.push([n.x, n.y, n.z, m.x, m.y, m.z]);
                gens.push((ci, n));
                continue;
            }
            let ft = perp(f_req, n);
            let t1 = if ft.length() > 1e-6 * f_req.length() {
                ft.normalize()
            } else {
                perp(fwd, n)
                    .try_normalize()
                    .unwrap_or_else(|| n.any_orthonormal_vector())
            };
            let t2 = n.cross(t1);
            for i in 0..sides {
                let th_i = TAU * i as f64 / sides as f64;
                let g = (n + (t1 * th_i.cos() + t2 * th_i.sin()) * ct.mu).normalize();
                let m = arm.cross(g) / h;
                cols.push([g.x, g.y, g.z, m.x, m.y, m.z]);
                gens.push((ci, g));
            }
        }
        let lambda = match min_norm_nnls(&cols, &w, EPS) {
            Some(l) => l,
            // Not reached in practice (strongly convex, 6-D); keep the lint's solution.
            None => nnls::solve(&cols, &w, EPS).lambda,
        };
        for ((ci, g), l) in gens.iter().zip(&lambda) {
            out[*ci].force += *g * (l * bw);
        }
        out
    }

    fn zmp_cop(
        &self,
        contacts: &[ContactForce],
        com: V3,
        f_req: V3,
        n_req: V3,
    ) -> (Option<V3>, Option<V3>) {
        if contacts.is_empty() {
            return (None, None);
        }
        let up = up_of(self.model.gravity);
        let n_avg = contacts
            .iter()
            .fold(V3::ZERO, |a, c| a + c.normal)
            .normalize_or(up);
        let o = contacts.iter().fold(V3::ZERO, |a, c| a + c.pos) / contacts.len() as f64;
        let cos_tol = self.th.coplanar_deg.to_radians().cos();
        let coplanar = contacts.iter().all(|c| {
            c.normal.dot(n_avg) >= cos_tol && (c.pos - o).dot(n_avg).abs() <= self.th.coplanar_dist
        });
        if !coplanar {
            return (None, None);
        }
        let bw = self.bw();
        let f_n = f_req.dot(n_avg);
        let zmp = (f_n > ZMP_MIN_FN_BW * bw).then(|| {
            let dz = (o - com).dot(n_avg);
            com + n_avg * dz + (perp(f_req, n_avg) * dz + n_avg.cross(n_req)) / f_n
        });
        // Centre of pressure: the in-plane point `o + x` about which the contact forces have
        // no tangential moment, `x = n × m_o / F_n`.
        let ftot = contacts.iter().fold(V3::ZERO, |a, c| a + c.force);
        let fn_tot = ftot.dot(n_avg);
        let cop = (fn_tot > ZMP_MIN_FN_BW * bw).then(|| {
            let mo = contacts
                .iter()
                .fold(V3::ZERO, |a, c| a + (c.pos - o).cross(c.force));
            o + n_avg.cross(mo) / fn_tot
        });
        (zmp, cop)
    }
}

/// Exact minimiser of `‖Gλ − w‖² + ε‖λ‖²` over `λ ≥ 0` for 6-row `G` (columns `cols`).
///
/// Optimality gives `λ = (Gᵀy)₊` with `y = (w − Gλ)/ε`, i.e. `y` minimises the strongly
/// convex, piecewise-quadratic `φ(y) = ½ε‖y‖² + ½‖(Gᵀy)₊‖² − wᵀy`. Semismooth Newton on
/// `φ` (Hessian `εI + G_A G_Aᵀ`, 6×6) with Armijo backtracking. `None` if it does not
/// converge in 200 iterations.
pub fn min_norm_nnls(cols: &[Col], w: &[f64; 6], eps: f64) -> Option<Vec<f64>> {
    let k = cols.len();
    let dot = |a: &[f64; 6], b: &[f64; 6]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    let lam = |y: &[f64; 6]| -> Vec<f64> { cols.iter().map(|c| dot(c, y).max(0.0)).collect() };
    let phi = |y: &[f64; 6]| -> f64 {
        let l = lam(y);
        0.5 * eps * dot(y, y) + 0.5 * l.iter().map(|x| x * x).sum::<f64>() - dot(w, y)
    };
    let scale = 1.0 + dot(w, w).sqrt();
    let mut y = [0.0; 6];
    for _ in 0..200 {
        let l = lam(&y);
        let mut grad = [0.0; 6];
        for r in 0..6 {
            grad[r] = eps * y[r] - w[r];
        }
        for (c, li) in cols.iter().zip(&l) {
            if *li > 0.0 {
                for r in 0..6 {
                    grad[r] += c[r] * li;
                }
            }
        }
        let gn = dot(&grad, &grad).sqrt();
        if gn <= 1e-13 * scale {
            return Some(l);
        }
        let mut h = [0.0; 36];
        for r in 0..6 {
            h[r * 6 + r] = eps;
        }
        for col in cols.iter().take(k) {
            if dot(col, &y) > 0.0 {
                for r in 0..6 {
                    for c in 0..6 {
                        h[r * 6 + c] += col[r] * col[c];
                    }
                }
            }
        }
        let neg: Vec<f64> = grad.iter().map(|g| -g).collect();
        let d = crate::idyn::rnea::cholesky_solve(&h, &neg, 6)?;
        let slope: f64 = d.iter().zip(&grad).map(|(a, b)| a * b).sum();
        let f0 = phi(&y);
        let mut t = 1.0;
        let mut next = y;
        for _ in 0..60 {
            for r in 0..6 {
                next[r] = y[r] + t * d[r];
            }
            if phi(&next) <= f0 + 1e-4 * t * slope {
                break;
            }
            t *= 0.5;
        }
        if next == y {
            // No progress possible at machine precision: accept when nearly stationary.
            return (gn <= 1e-9 * scale).then_some(l);
        }
        y = next;
    }
    None
}

/// Project `v` onto the plane perpendicular to unit `n`.
pub fn perp(v: V3, n: V3) -> V3 {
    v - n * v.dot(n)
}

/// Analyse every state.
pub fn run(env: &Env, states: &States) -> Vec<Sample> {
    (0..states.len())
        .map(|s| env.sample(s, &states.q[s], &states.v[s], &states.a[s]))
        .collect()
}
