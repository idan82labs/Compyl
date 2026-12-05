//! Before/after measurements of a projection: torque usage and base residual by the
//! independent `idyn::analyze` path, lint counts, and how far the motion moved.

use std::sync::Arc;

use crate::idyn::analysis::Sample;
use crate::idyn::limits::LimitSource;
use crate::idyn::model::Model;
use crate::idyn::state::States;
use crate::idyn::{analyze, contact_names, dyn_how, rnea, ClipDynamics, IdynOptions};
use crate::lint::kin::KinPath;
use crate::lint::{lint_clip, LintOptions, M10Options, Thresholds};
use crate::math::V3;
use crate::skeleton::{Character, MotionClip};
use crate::types::{Report, Severity, World};
use crate::wbto::traj::{log3, Keys};
use crate::wbto::Projected;
use crate::Result;

/// Dynamics of a clip as `idyn::analyze` measures it (its own min-norm contact forces).
#[derive(Clone, Debug, Default)]
pub struct DynMetrics {
    /// Largest `|τ_comp| / limit` and where.
    pub max_torque_ratio: f64,
    pub worst: String,
    /// Base residual force / BW: max and RMS over samples; moment / (BW·h) max.
    pub res_force_max: f64,
    pub res_force_rms: f64,
    pub res_moment_max: f64,
}

/// Torque usage and base residual of samples on a model.
#[expect(
    clippy::too_many_arguments,
    reason = "plain inputs of one measurement; a struct would only rename them"
)]
pub fn dyn_metrics(
    model: &Model,
    q: &[Vec<f64>],
    samples: &[Sample],
    limits: &dyn LimitSource,
    mass: f64,
    height: f64,
    bw: f64,
    h: f64,
) -> DynMetrics {
    let lims = limits.limits(model, mass, height);
    let mut m = DynMetrics::default();
    let mut ss = 0.0;
    for (s, smp) in samples.iter().enumerate() {
        let poses = rnea::fk(model, &q[s]);
        for l in &lims {
            let c = l.component(model, &smp.tau, &poses);
            let u = l.usage(c);
            if u > m.max_torque_ratio {
                m.max_torque_ratio = u;
                let name = if c >= 0.0 { &l.pos_name } else { &l.neg_name };
                m.worst = format!("{} {} (sample {s})", l.joint, name);
            }
        }
        let rf = smp.res_force.length() / bw;
        let rm = smp.res_moment.length() / (bw * h);
        m.res_force_max = m.res_force_max.max(rf);
        m.res_moment_max = m.res_moment_max.max(rm);
        ss += rf * rf;
    }
    if !samples.is_empty() {
        m.res_force_rms = (ss / samples.len() as f64).sqrt();
    }
    m
}

/// `idyn::analyze` of a clip and its metrics.
pub fn analyze_metrics(
    world: &World,
    ch: &Character,
    clip: &MotionClip,
    limits: &dyn LimitSource,
) -> Result<(ClipDynamics, DynMetrics)> {
    let d = analyze(world, ch, clip, &IdynOptions::default())?;
    let m = dyn_metrics(
        &d.model,
        &d.states.q,
        &d.samples,
        limits,
        ch.skeleton.total_mass(),
        ch.height,
        d.bw,
        d.h_com,
    );
    Ok((d, m))
}

/// Lint counts (metric findings only: codes `M…`) and the report, with M10 on.
#[derive(Clone, Debug, Default)]
pub struct LintCounts {
    pub pass: usize,
    pub warn: usize,
    pub fail: usize,
    /// Codes of the failing findings.
    pub failing: Vec<String>,
    pub warning: Vec<String>,
}

pub fn lint_counts(
    world: &World,
    ch: &Character,
    clip: &MotionClip,
    limits: Arc<dyn LimitSource>,
) -> (LintCounts, Report) {
    let opts = LintOptions {
        m10: Some(M10Options {
            limits,
            ..M10Options::default()
        }),
        ..LintOptions::default()
    };
    let rep = lint_clip(world, ch, clip, &opts);
    let mut c = LintCounts::default();
    for f in rep.findings.iter().filter(|f| f.code.starts_with('M')) {
        match f.severity {
            Severity::Pass => c.pass += 1,
            Severity::Warn => {
                c.warn += 1;
                c.warning.push(f.code.clone());
            }
            Severity::Fail => {
                c.fail += 1;
                c.failing.push(f.code.clone());
            }
        }
    }
    (c, rep)
}

/// How far a clip moved from its reference (same frames).
#[derive(Clone, Debug, Default)]
pub struct Displacement {
    /// Joint rotation change, degrees: mean over keys and bodies, max.
    pub joint_mean_deg: f64,
    pub joint_max_deg: f64,
    /// End-effector (hands, head, feet points) displacement, m: mean and max.
    pub ee_mean_m: f64,
    pub ee_max_m: f64,
    /// Base (pelvis) translation change, m, max.
    pub base_max_m: f64,
    /// Where the largest joint change is (joint name and frame).
    pub joint_worst: String,
}

pub fn displacement(
    model: &Model,
    ch: &Character,
    a: &MotionClip,
    b: &MotionClip,
    hz: f64,
) -> Displacement {
    let sk = &ch.skeleton;
    let ka = Keys::from_clip(model, sk, a, hz);
    let kb = Keys::from_clip(model, sk, b, hz);
    let mut d = Displacement::default();
    let n = ka.len().min(kb.len());
    let (mut sj, mut nj, mut se, mut ne) = (0.0, 0usize, 0.0, 0usize);
    let mut pts: Vec<(usize, V3)> = Vec::new();
    for role in [
        crate::skeleton::Role::LeftHand,
        crate::skeleton::Role::RightHand,
        crate::skeleton::Role::Head,
    ] {
        if let Some(bi) = model.body_role(role) {
            pts.push((bi, V3::new(0.0, model.bodies[bi].length, 0.0)));
        }
    }
    for c in &sk.contacts {
        if let Some(bi) = model.body_of_joint.get(c.joint).copied().flatten() {
            pts.push((bi, c.local));
        }
    }
    for f in 0..n {
        for c in 1..ka.rot.len() {
            let ang = log3(ka.rot[c][f].inverse() * kb.rot[c][f])
                .length()
                .to_degrees();
            sj += ang;
            nj += 1;
            if ang > d.joint_max_deg {
                d.joint_max_deg = ang;
                let j = model.bodies[c].joint;
                d.joint_worst = format!("{} (frame {f})", sk.joints[j].name);
            }
        }
        d.base_max_m = d.base_max_m.max((ka.pos[f] - kb.pos[f]).length());
        let pa = rnea::fk(model, &ka.q(model, f));
        let pbs = rnea::fk(model, &kb.q(model, f));
        for &(bi, l) in &pts {
            let e = (pa[bi].transform_point(l) - pbs[bi].transform_point(l)).length();
            se += e;
            ne += 1;
            d.ee_max_m = d.ee_max_m.max(e);
        }
    }
    d.joint_mean_deg = if nj > 0 { sj / nj as f64 } else { 0.0 };
    d.ee_mean_m = if ne > 0 { se / ne as f64 } else { 0.0 };
    d
}

/// The projection's own dynamics as a [`ClipDynamics`] (states, torques and *its* contact
/// forces on the internal clip), for `idyn::labels::from_dynamics` and the MuJoCo referee.
pub fn projected_dynamics(p: &Projected, world: &World) -> ClipDynamics {
    let model = p.model.clone();
    let ch = &p.character;
    let th = Thresholds::default();
    let clip = &p.internal;
    // Contact labels exactly as the lint (and `idyn::analyze`) build them.
    let lopts = LintOptions {
        thresholds: th,
        ..LintOptions::default()
    };
    let cts = crate::lint::Ctx::new(world, ch, clip, &lopts).contacts;
    let g = world.rules.gravity.length();
    let bw = model.mass * if g < 1e-6 { 1.0 } else { g };
    let h_com = crate::idyn::standing_com_height(ch);
    let n = p.q.len();
    let dt = 1.0 / clip.fps;
    let mut samples = Vec::with_capacity(n);
    for s in 0..n {
        let k = rnea::kinematics(&model, &p.q[s], &p.v[s], &p.a[s]);
        let free = rnea::rnea_kin(&model, &k, &p.a[s], &[], true);
        let (com, com_vel, com_acc) = rnea::com(&model, &k);
        let p0 = k.pose[0].translation;
        let f_req = V3::new(free[0], free[1], free[2]);
        let m_o = k.pose[0]
            .rotation
            .mul_vec3(V3::new(free[3], free[4], free[5]));
        let n_req = m_o - (com - p0).cross(f_req);
        let tau = p.torques[s].clone();
        let res_force = V3::new(tau[0], tau[1], tau[2]);
        let res_mo = k.pose[0].rotation.mul_vec3(V3::new(tau[3], tau[4], tau[5]));
        let res_moment = res_mo - (com - p0).cross(res_force);
        let mut power = vec![0.0; model.bodies.len()];
        for (b, body) in model.bodies.iter().enumerate().skip(1) {
            let d = body.dof_adr;
            power[b] = tau[d] * p.v[s][d] + tau[d + 1] * p.v[s][d + 1] + tau[d + 2] * p.v[s][d + 2];
        }
        samples.push(Sample {
            s,
            tau,
            contacts: p.contact_forces[s].clone(),
            f_req,
            n_req,
            res_force,
            res_moment,
            com,
            com_vel,
            com_acc,
            zmp: None,
            cop: None,
            power,
        });
    }
    let states = States {
        rate: clip.fps,
        dt,
        k: 1,
        path: KinPath::Planned,
        q: p.q.clone(),
        v: p.v.clone(),
        a: p.a.clone(),
        loc_ignored: crate::idyn::loc_ignored(&model, clip),
    };
    let how = match dyn_how(&model, KinPath::Planned, false) {
        crate::types::Provenance::Estimated { reason } => crate::types::Provenance::Estimated {
            reason: reason.replace("MIN_NORM_FORCES", "WBTO_FORCES"),
        },
        other => other,
    };
    ClipDynamics {
        contact_names: contact_names(ch),
        model,
        states,
        samples,
        contacts: cts,
        bw,
        h_com,
        how,
        notes: p.report.notes.clone(),
    }
}
