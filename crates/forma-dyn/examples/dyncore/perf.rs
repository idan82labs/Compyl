//! `ctiming`: constrained forward dynamics and steps on a model with loop closures (its own
//! equality constraints, joint limits; no contact), for comparison with MuJoCo's
//! `mj_forward`/`mj_step` with contact disabled (`oracle.py ctiming`).

use forma_dyn::model::{ConstraintMode, Integrator};
use forma_dyn::{constraint, forward, smooth, Data, Model};

use super::{best_of, load, loadavg};

/// A reproducible mid-motion state: the first keyframe (or qpos0), seeded velocities and
/// controls, then `settle` hard Euler steps so that the loops are closed.
pub fn state(m: &Model, settle: usize) -> Data {
    let mut d = Data::new(m);
    if let Some(k) = m.keyframes.first() {
        d.qpos.copy_from_slice(&k.qpos);
    }
    for (i, v) in d.qvel.iter_mut().enumerate() {
        *v = ((i * 7919) % 13) as f64 * 0.05 - 0.3;
    }
    for (i, c) in d.ctrl.iter_mut().enumerate() {
        *c = ((i * 104_729) % 11) as f64 * 0.1 - 0.5;
    }
    let mut mh = m.clone();
    mh.opt.constraint_mode = ConstraintMode::Hard;
    mh.opt.integrator = Integrator::Euler;
    for _ in 0..settle {
        forward::step(&mh, &mut d);
    }
    d
}

pub fn ctiming(xml: &str) -> usize {
    let m0 = load(xml);
    let mut hard = m0;
    hard.opt.constraint_mode = ConstraintMode::Hard;
    hard.opt.integrator = Integrator::Euler;
    let mut free = hard.clone();
    free.opt.disable.constraint = true;
    let mut soft = hard.clone();
    soft.opt.constraint_mode = ConstraintMode::MujocoSoft;
    let mut rk4 = hard.clone();
    rk4.opt.integrator = Integrator::Rk4;
    let d0 = state(&hard, 50);
    let (reps, it) = (7, 4000);
    let la0 = loadavg();
    let mut d = d0.clone();
    forward::forward(&hard, &mut d);
    let nrows = d.con.rows.len();
    let neq = d.con.rows.iter().filter(|r| !r.unilateral).count();
    let t_free = best_of(reps, it, || forward::forward(&free, &mut d));
    let t_hard = best_of(reps, it, || forward::forward(&hard, &mut d));
    let t_soft = best_of(reps, it, || forward::forward(&soft, &mut d));
    forward::forward(&hard, &mut d);
    let t_con = best_of(reps, it, || constraint::fwd_constraint(&hard, &mut d));
    let t_kin = best_of(reps, it, || {
        smooth::kinematics(&hard, &mut d);
        smooth::com_pos(&hard, &mut d);
    });
    let run = |m: &Model| {
        let mut ds = d0.clone();
        best_of(reps, it / 4, || {
            ds.qpos.copy_from_slice(&d0.qpos);
            ds.qvel.copy_from_slice(&d0.qvel);
            forward::step(m, &mut ds);
        })
    };
    let s_free = run(&free);
    let s_hard = run(&hard);
    let s_soft = run(&soft);
    let s_rk4 = run(&rk4);
    let mut ds = d0.clone();
    forward::step(&hard, &mut ds);
    let (iters, before, after) = (
        ds.con.proj_iters,
        ds.con.residual_before,
        ds.con.residual_after,
    );
    let la1 = loadavg();
    println!(
        "constrained timing {xml} (nv {}, {} equality constraints, rows at the timed state {nrows}: {neq} equality), µs, best of {reps}×{it}; load {la0} → {la1}",
        hard.nv,
        hard.constraints.len()
    );
    for (k, v) in [
        ("forward, constraints off", t_free),
        ("forward, hard", t_hard),
        ("forward, soft (MuJoCo semantics)", t_soft),
        ("  fwd_constraint alone (hard)", t_con),
        ("  kinematics + com_pos", t_kin),
        ("step Euler, constraints off", s_free),
        ("step Euler, hard (SHAKE + projections)", s_hard),
        ("step Euler, soft", s_soft),
        ("step RK4, hard", s_rk4),
    ] {
        println!("  {k:<40} {v:8.3}");
    }
    println!("  hard step: {iters} projection iterations, residual {before:.2e} → {after:.2e}");
    0
}

/// `cprof XML WHAT N`: run one stage N times (for an external profiler).
pub fn cprof(xml: &str, what: &str, n: usize) -> usize {
    let mut m = load(xml);
    m.opt.constraint_mode = ConstraintMode::Hard;
    m.opt.integrator = Integrator::Euler;
    let d0 = state(&m, 50);
    let mut d = d0.clone();
    forward::forward(&m, &mut d);
    let qacc = d.qacc.clone();
    let mut out = vec![0.0; m.nv];
    for _ in 0..n {
        match what {
            "con" => constraint::fwd_constraint(&m, &mut d),
            "fwd" => forward::forward(&m, &mut d),
            "factor" => {
                smooth::factor_m(&m, &mut d);
            }
            "rne" => smooth::rne(&m, &mut d, Some(&qacc), &mut out),
            "id" => {
                smooth::kinematics(&m, &mut d);
                smooth::com_pos(&m, &mut d);
                smooth::com_vel(&m, &mut d);
                smooth::rne(&m, &mut d, Some(&qacc), &mut out);
            }
            _ => {
                d.qpos.copy_from_slice(&d0.qpos);
                d.qvel.copy_from_slice(&d0.qvel);
                forward::step(&m, &mut d);
            }
        }
    }
    0
}
