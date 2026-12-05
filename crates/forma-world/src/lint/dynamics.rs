//! Centroidal inverse dynamics (R3 §5.2) and contact-wrench feasibility (R3 §5.3), per
//! internal sample. Feeds M4–M8.
//!
//! Units inside the solver are normalised: forces in body weights (BW = m·|g| of the
//! declared gravity), moments in BW·h where h is the standing COM height. The residual of
//! the NNLS is therefore directly M7's "% BW" and "% BW·h_com".
//!
//! Required friction (M6): the smallest friction, all surfaces scaled together, for which the
//! *force* rows of the NNLS reach the residual that unlimited friction (μ = 3) would reach,
//! plus a small slack. Friction bounds the direction of each contact force, not where it acts:
//! whether the moment is producible is the ZMP's question (M5) and the residual's (M7). Solving
//! the full wrench here let friction stand in for a missing moment arm, so any ZMP estimate
//! outside the contact hull read as μ at the search cap (lint 2: 35 of 39 recorded human clips
//! at μ = 3 while their force ratio |F_t|/F_n stayed ≤ 0.44). On one flat surface the value is
//! exactly |F_t|/F_n. Every contact sample is classified exactly against 0.8·μ and μ; the
//! required value itself is found by bisection on flagged samples and, when nothing is
//! flagged, on the sample with the largest tangential-to-normal force ratio.

use std::f64::consts::TAU;

use crate::lint::nnls::{self, Col};
use crate::lint::poly::{hull, signed_distance};
use crate::lint::{perp, Ctx};
use crate::math::V3;
use crate::types::Severity;

/// Regulariser ε of R3 §5.3 in normalised units.
const EPS: f64 = 1e-6;
/// Residual slack (normalised) when searching the smallest feasible friction.
const MU_TOL: f64 = 1e-4;
/// Bisection steps for the required friction.
const MU_STEPS: usize = 16;
/// "Unlimited" friction used as the reference for M6.
const MU_MAX: f64 = 3.0;
/// Below this normal load (fraction of body weight) the ZMP is not judged: `p = c + N/F_n`
/// diverges as `F_n → 0` (the ZMP is defined only under a positive normal reaction,
/// Vukobratović & Borovac 2004, Int. J. Humanoid Robotics 1(1) §2), so a sample at a
/// take-off or landing edge would print metres. Such samples are still judged by M6/M7,
/// whose NNLS residual measures whether the required wrench is producible at all.
pub(crate) const ZMP_MIN_FN_BW: f64 = 0.10;

/// Dynamics of one internal sample that has at least one active contact.
#[derive(Clone, Debug)]
pub struct DynSample {
    pub s: usize,
    /// Active contact points (indices into `Skeleton::contacts`).
    pub points: Vec<usize>,
    /// Required environment force `M(c̈ − g)`, N.
    pub f_req: V3,
    /// Required moment about the COM `L̇_G`, N·m.
    pub n_req: V3,
    /// `F_req·û / BW`.
    pub fn_bw: f64,
    /// Residual force ‖r_f‖ / BW at the surfaces' own friction.
    pub res_force: f64,
    /// Residual moment ‖r_τ‖ / (BW·h).
    pub res_moment: f64,
    /// Residual of the force rows alone at the surfaces' own friction, / BW: what no contact
    /// force can supply wherever it acts (pull, or beyond friction).
    pub res_force_only: f64,
    /// Friction class of this sample: PASS (needs ≤ 0.8·μ), WARN (≤ μ), FAIL (> μ).
    pub mu_class: Severity,
    /// Required friction on the limiting surface, when it was computed (see module docs).
    pub mu_req: Option<f64>,
    /// `|F_t| / F_n` against the mean contact normal (a lower bound for one surface).
    pub mu_ratio: f64,
    /// Friction of the limiting (lowest-μ) surface in contact.
    pub mu_avail: f64,
    /// That surface's body index, when known.
    pub mu_body: Option<usize>,
    /// Signed ZMP distance to the support polygon, m (positive inside); `None` when the
    /// contacts are not coplanar or the normal force is not positive.
    pub zmp_margin: Option<f64>,
    /// True when contacts are not coplanar (ZMP undefined; M6 decides).
    pub multi_level: bool,
    /// The ground would have to pull: `F_req·û < −tol·BW`.
    pub unilateral: bool,
}

/// Per-sample dynamics; `None` entries are samples without contact (flight).
#[derive(Clone, Debug)]
pub struct Dynamics {
    pub samples: Vec<Option<DynSample>>,
}

struct Contact {
    pos: V3,
    normal: V3,
    mu: f64,
    body: Option<usize>,
}

/// Run the centroidal analysis over the whole track.
pub(crate) fn compute(ctx: &Ctx) -> Dynamics {
    let tr = &ctx.track;
    let mut samples: Vec<Option<DynSample>> = (0..tr.len())
        .map(|s| {
            let active = ctx.contacts.active(s, tr.k);
            (!active.is_empty()).then(|| sample(ctx, s, &active, false))
        })
        .collect();
    let flagged = samples
        .iter()
        .flatten()
        .any(|d| d.mu_class != Severity::Pass);
    if !flagged {
        // Report a value even when everything passes: the most demanding sample.
        let best = crate::lint::arg_max(
            samples
                .iter()
                .flatten()
                .filter(|d| d.mu_req.is_none())
                .map(|d| (d.s, d.mu_ratio / d.mu_avail.max(1e-9))),
        );
        if let Some((s, _)) = best {
            let active = ctx.contacts.active(s, tr.k);
            samples[s] = Some(sample(ctx, s, &active, true));
        }
    }
    Dynamics { samples }
}

fn sample(ctx: &Ctx, s: usize, active: &[(usize, Option<usize>)], exact_mu: bool) -> DynSample {
    let tr = &ctx.track;
    let th = &ctx.th;
    let c = tr.com[s];
    let f_req = (tr.com_acc[s] - ctx.g) * ctx.mass;
    let n_req = tr.ang_mom_rate[s];
    let bw = ctx.bw;
    let h = ctx.h_com;
    let fn_bw = f_req.dot(ctx.up) / bw;
    let t_ref = ctx.forward_at(s);

    // Imported motion: a loaded foot supports anywhere on its sole. Which sole points are
    // within the band at a given sample is not resolved by the filtered kinematics (heel and
    // toe rockers last 50–100 ms, under the 6 Hz bandwidth), so the support of a loaded limb is
    // the footprint of all its points projected onto the surface it stands on. Planned motion
    // keeps the points actually in contact.
    let expanded: Vec<(usize, Option<usize>)>;
    let active = if ctx.imported {
        let mut out: Vec<(usize, Option<usize>)> = Vec::new();
        for &(p, body) in active {
            for &q in &ctx.groups[ctx.group_of[p]].points {
                if !out.iter().any(|x| x.0 == q) {
                    out.push((q, body));
                }
            }
        }
        out.sort_by_key(|x| x.0);
        expanded = out;
        expanded.as_slice()
    } else {
        active
    };
    let contacts: Vec<Contact> = active
        .iter()
        .map(|&(p, body)| {
            let pos = tr.contact_pos[s][p];
            match ctx.scene.query_on(body, pos) {
                // Forces act where the sole meets the surface: the point's projection onto
                // its surface (it lies within the support band of it).
                Some(hit) => Contact {
                    pos: hit.point,
                    normal: hit.normal,
                    mu: ctx.world.bodies[hit.body].material.friction.max(0.0),
                    body: Some(hit.body),
                },
                None => Contact {
                    pos,
                    normal: ctx.up,
                    mu: th.default_friction,
                    body: None,
                },
            }
        })
        .collect();

    let w = [
        f_req.x / bw,
        f_req.y / bw,
        f_req.z / bw,
        n_req.x / (bw * h),
        n_req.y / (bw * h),
        n_req.z / (bw * h),
    ];
    let sides = th.pyramid_sides.max(3);
    let cols = |scale: f64, moments: bool| -> Vec<Col> {
        let mut out = Vec::with_capacity(contacts.len() * sides);
        for ct in &contacts {
            let n = ct.normal;
            let arm = ct.pos - c;
            let mu = ct.mu * scale;
            if mu <= 0.0 {
                // A frictionless contact has a single generator: its normal.
                let m = if moments { arm.cross(n) / h } else { V3::ZERO };
                out.push([n.x, n.y, n.z, m.x, m.y, m.z]);
                continue;
            }
            // Align one pyramid edge with the required tangential force so the polyhedral
            // cone is exact in the direction that matters; fall back to the body forward.
            let ft = perp(f_req, n);
            let t1 = if ft.length() > 1e-6 * f_req.length() {
                ft.normalize()
            } else {
                perp(t_ref, n)
                    .try_normalize()
                    .unwrap_or_else(|| n.any_orthonormal_vector())
            };
            let t2 = n.cross(t1);
            for i in 0..sides {
                let th_i = TAU * i as f64 / sides as f64;
                let g = (n + (t1 * th_i.cos() + t2 * th_i.sin()) * mu).normalize();
                let m = if moments { arm.cross(g) / h } else { V3::ZERO };
                out.push([g.x, g.y, g.z, m.x, m.y, m.z]);
            }
        }
        out
    };
    // Friction search on the force rows only (see module docs).
    let w_force = [w[0], w[1], w[2], 0.0, 0.0, 0.0];
    let res = |scale: f64| nnls::solve(&cols(scale, false), &w_force, EPS).residual_norm();
    let sol = nnls::solve(&cols(1.0, true), &w, EPS);
    let norm3 = |r: &[f64]| (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt();
    let res_force = norm3(&sol.residual[0..3]);
    let res_force_only = res(1.0);
    let res_moment = norm3(&sol.residual[3..6]);

    let (mu_avail, mu_body) = contacts
        .iter()
        .map(|ct| (ct.mu, ct.body))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .unwrap_or((th.default_friction, None));
    let unilateral = fn_bw < -th.unilateral_tol;

    let n_avg = contacts
        .iter()
        .fold(V3::ZERO, |a, ct| a + ct.normal)
        .normalize_or(ctx.up);
    let f_n = f_req.dot(n_avg);
    let mu_ratio = if f_n > 0.0 {
        perp(f_req, n_avg).length() / f_n
    } else {
        0.0
    };

    // Friction class and, where needed, the required friction.
    // Imported motion: under ZMP_MIN_FN_BW of normal load |F_t|/F_n is ill-conditioned
    // (touch-down and take-off edges, where filtered kinematics smear the impulse), and slip
    // studies read the required friction only above a vertical-load threshold for the same
    // reason (e.g. Redfern et al. 2001, Ergonomics 44(13)). Lint 2 recorded runs read μ 1.9–5
    // at those edges alone.
    let (mu_class, mu_req) = if fn_bw <= 0.0 || (ctx.imported && fn_bw < ZMP_MIN_FN_BW) {
        (Severity::Pass, None)
    } else {
        let s_max = MU_MAX / mu_avail.max(1e-3);
        let target = res(s_max) + MU_TOL;
        let bisect = |mut lo: f64, mut hi: f64| {
            for _ in 0..MU_STEPS {
                let mid = 0.5 * (lo + hi);
                if res(mid) <= target {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            hi * mu_avail
        };
        let pass = th.friction_pass_frac;
        if res(0.0) <= target {
            (Severity::Pass, Some(0.0))
        } else if res(pass) <= target {
            (Severity::Pass, exact_mu.then(|| bisect(0.0, pass)))
        } else if res_force_only <= target {
            (Severity::Warn, Some(bisect(pass, 1.0)))
        } else {
            (Severity::Fail, Some(bisect(1.0, s_max)))
        }
    };

    // ZMP for coplanar contacts (R3 §5.2, sign of the n × N term as in the flat-ground
    // reduction: p_x = c_x + ((z_g − c_z)F_x − N_y)/F_z).
    let o = contacts.iter().fold(V3::ZERO, |a, ct| a + ct.pos) / contacts.len() as f64;
    let cos_tol = th.coplanar_deg.to_radians().cos();
    let coplanar = contacts.iter().all(|ct| {
        ct.normal.dot(n_avg) >= cos_tol && (ct.pos - o).dot(n_avg).abs() <= th.coplanar_dist
    });
    let zmp_margin = if coplanar && f_n > ZMP_MIN_FN_BW * bw {
        let dz = (o - c).dot(n_avg);
        let p = c + n_avg * dz + (perp(f_req, n_avg) * dz + n_avg.cross(n_req)) / f_n;
        let e1 = perp(t_ref, n_avg)
            .try_normalize()
            .unwrap_or_else(|| n_avg.any_orthonormal_vector());
        let e2 = n_avg.cross(e1);
        let pts: Vec<[f64; 2]> = contacts
            .iter()
            .map(|ct| [(ct.pos - o).dot(e1), (ct.pos - o).dot(e2)])
            .collect();
        let p2 = [(p - o).dot(e1), (p - o).dot(e2)];
        Some(signed_distance(&hull(&pts), p2))
    } else {
        None
    };

    DynSample {
        s,
        points: active.iter().map(|a| a.0).collect(),
        f_req,
        n_req,
        fn_bw,
        res_force,
        res_moment,
        res_force_only,
        mu_class,
        mu_req,
        mu_ratio,
        mu_avail,
        mu_body,
        zmp_margin,
        multi_level: !coplanar,
        unilateral,
    }
}
