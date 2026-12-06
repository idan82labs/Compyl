//! Stage S3 measurements: holonomic constraints (loop residual, gear phase, velocity-level
//! drift, energy of a driven-then-free loop, MuJoCo soft-equality agreement, timing).

use std::f64::consts::PI;

use forma_dyn::constraint::{self, Constraint};
use forma_dyn::fixtures::{FourBar, SliderCrank};
use forma_dyn::model::{ConstraintMode, Integrator, Projection};
use forma_dyn::{energy, forward, smooth, Data, Model};

use super::{best_of, load, loadavg, maxabs, maxdiff, read_dyno, Gates};

/// SplitMix64: seeded, platform-independent controls.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^= z >> 31;
        (z >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Uniform controls over `amp` × the control range.
    fn ctrl(&mut self, m: &Model, amp: f64, out: &mut [f64]) {
        for (a, c) in m.actuators.iter().zip(out.iter_mut()) {
            let [lo, hi] = if a.ctrllimited {
                a.ctrlrange
            } else {
                [-1.0, 1.0]
            };
            *c = amp * (lo + (hi - lo) * self.next());
        }
    }
}

/// Total mechanical energy `T + V` at the current state (recomputes the position stage).
fn total_energy(m: &Model, d: &mut Data, scratch: &mut [f64]) -> f64 {
    smooth::kinematics(m, d);
    smooth::com_pos(m, d);
    smooth::tendon_transmission(m, d);
    smooth::crb(m, d);
    energy::kinetic(m, d, scratch) + energy::potential(m, d)
}

fn mode_name(mode: ConstraintMode, proj: Projection) -> &'static str {
    match (mode, proj) {
        (ConstraintMode::MujocoSoft, _) => "soft (MuJoCo semantics)",
        (_, Projection::Full) => "hard (ours)",
        (_, Projection::VelocityOnly) => "velocity-level baseline",
        (_, Projection::None) => "acceleration level only",
    }
}

// ------------------------------------------------------------------------------- gear phase

/// Gear pair from `ORACLE.xml` (a MuJoCo joint equality `q2 = k q1`), driven by
/// `load·(1 + sin t / 2)` on gear 1 against damping `damp·q̇2` on gear 2, exactly as the
/// oracle run. Phase `|q2 − k q1|` for ours (hard), the velocity-level baseline, the
/// acceleration-level-only solve and our soft mode, which is also compared with MuJoCo's log.
pub fn gear(oracle: &str, ratio: f64, omega: f64, load_t: f64, damp: f64) -> usize {
    let o = read_dyno(oracle);
    let base = load(&format!("{oracle}.xml"));
    let n = o["nstep"][0] as usize;
    let log = &o["log"];
    let rec = (n / 100).max(1);
    let k = -ratio;
    let mut g = Gates { fails: 0 };
    let mj_max = log.chunks(5).fold(0.0f64, |a, r| a.max(r[3].abs()));
    let mj_last = log[log.len() - 2];
    let revs = log[log.len() - 4] / (2.0 * PI);
    println!(
        "gear pair k = {k}, {n} steps of {} s, gear 1 turned {revs:.1} rev (MuJoCo run); load {load_t}, damping {damp}",
        base.opt.timestep
    );
    g.info(
        "MuJoCo soft equality: max |phase| (rad)",
        mj_max,
        &format!("solref as in the model; final {mj_last:.3e}"),
    );
    let runs = [
        (ConstraintMode::Hard, Projection::Full),
        (ConstraintMode::Hard, Projection::VelocityOnly),
        (ConstraintMode::Hard, Projection::None),
        (ConstraintMode::MujocoSoft, Projection::Full),
    ];
    for (mode, proj) in runs {
        let mut m = base.clone();
        m.opt.constraint_mode = mode;
        m.opt.projection = proj;
        let mut d = Data::new(&m);
        d.qvel[0] = omega;
        d.qvel[1] = k * omega;
        let (mut pmax, mut dg, mut dq) = (0.0f64, 0.0f64, 0.0f64);
        let mut row = 0;
        for i in 0..n {
            d.qfrc_applied[0] = load_t * (1.0 + 0.5 * d.time.sin());
            d.qfrc_applied[1] = -damp * d.qvel[1];
            forward::step(&m, &mut d);
            let ph = d.qpos[1] - k * d.qpos[0];
            pmax = pmax.max(ph.abs());
            if (i + 1) % rec == 0 || i == n - 1 {
                if row * 5 + 4 < log.len() {
                    let r = &log[row * 5..row * 5 + 5];
                    dg = dg.max((ph - r[3]).abs());
                    dq = dq.max((d.qpos[0] - r[1]).abs() / r[1].abs().max(1.0));
                }
                row += 1;
            }
        }
        let name = mode_name(mode, proj);
        let fin = d.qpos[1] - k * d.qpos[0];
        let note = format!(
            "final {fin:.3e}, gear 1 turned {:.1} rev",
            d.qpos[0] / (2.0 * PI)
        );
        match (mode, proj) {
            (ConstraintMode::Hard, Projection::Full) => {
                g.check(&format!("{name}: max |phase| (rad)"), pmax, 1e-9, &note)
            }
            (ConstraintMode::MujocoSoft, _) => {
                g.info(&format!("{name}: max |phase| (rad)"), pmax, &note);
                g.check(
                    "soft vs MuJoCo: max |Δphase| at log points",
                    dg,
                    1e-10,
                    &format!("rel |Δq1| {dq:.3e}"),
                );
            }
            _ => g.info(&format!("{name}: max |phase| (rad)"), pmax, &note),
        }
    }
    g.fails
}

// ----------------------------------------------------------------------------- loop model

/// Cassie (four connect loops) hung from the world by a weld at the pelvis (at its keyframe
/// pose), gravity on, seeded piecewise-constant controls (re-drawn every 50 ms) over the
/// full control range and over 30 % of it, `nstep` steps from the keyframe (whose loops
/// MuJoCo leaves open by its soft-constraint offset). Largest
/// equality residual after the projection for ours, the velocity-level baseline and the
/// acceleration-level-only solve; then constrained timing.
pub fn loop_model(xml: &str, nstep: usize) -> usize {
    let mut base = load(xml);
    let pelvis = base.body_id("cassie-pelvis").unwrap_or(1);
    // weld the pelvis where the keyframe puts it
    let mut at_key = base.clone();
    if let Some(kf) = base.keyframes.first() {
        at_key.qpos0.copy_from_slice(&kf.qpos);
    }
    let weld = Constraint::weld(&at_key, "hang", pelvis, 0);
    base.add_constraint(weld).expect("weld");
    base.opt.disable.contact = true;
    let mut g = Gates { fails: 0 };
    let h = base.opt.timestep;
    println!(
        "loop model {xml}: nv {}, {} equality constraints (+ pelvis weld), {} joint-limit rows possible, {nstep} steps of {h} s",
        base.nv,
        base.constraints.len() - 1,
        base.joints.iter().filter(|j| j.limited).count()
    );
    let hold = ((0.05 / h).round() as usize).max(1);
    for (amp, integ) in [
        (1.0, Integrator::Euler),
        (1.0, Integrator::Rk4),
        (0.3, Integrator::Euler),
        (0.3, Integrator::Rk4),
    ] {
        for proj in [Projection::Full, Projection::VelocityOnly, Projection::None] {
            let mut m = base.clone();
            m.opt.integrator = integ;
            m.opt.projection = proj;
            let mut d = Data::new(&m);
            if let Some(kf) = m.keyframes.first() {
                d.qpos.copy_from_slice(&kf.qpos);
            }
            let mut rng = Rng(0x5eed);
            let mut ctrl = vec![0.0; m.nu];
            let (mut rmax, mut itmax, mut bmax) = (0.0f64, 0usize, 0.0f64);
            let (mut nsplit, mut nsub) = (0usize, 0usize);
            let mut blew = None;
            for i in 0..nstep {
                if i % hold == 0 {
                    rng.ctrl(&m, amp, &mut ctrl);
                }
                d.ctrl.copy_from_slice(&ctrl);
                forward::step(&m, &mut d);
                nsub += d.substeps;
                nsplit += usize::from(d.substeps > 1);
                if proj == Projection::Full {
                    rmax = rmax.max(d.con.residual_after);
                    bmax = bmax.max(d.con.residual_before);
                    itmax = itmax.max(d.con.proj_iters);
                } else if i % 100 == 99 || i == nstep - 1 {
                    rmax = rmax.max(constraint::max_residual(&m, &mut d));
                }
                // diverged: non-finite state, or a hard projection that no longer closes
                let failed = proj == Projection::Full
                    && (d.con.residual_after.is_nan() || d.con.residual_after > 1e-3);
                if failed || !d.qpos.iter().all(|x| x.is_finite()) {
                    blew = Some(i);
                    break;
                }
            }
            let fin = constraint::max_residual(&m, &mut d);
            let name = format!(
                "ctrl ×{amp} {integ:?} {}",
                mode_name(ConstraintMode::Hard, proj)
            );
            if let Some(i) = blew {
                let what = format!("{name}: diverged at step");
                if proj == Projection::Full {
                    g.check(&what, i as f64, 0.0, &format!("t = {:.3} s", i as f64 * h));
                } else {
                    g.info(&what, i as f64, &format!("t = {:.3} s", i as f64 * h));
                }
                continue;
            }
            if proj == Projection::Full {
                g.check(
                    &format!("{name}: max loop residual (m)"),
                    rmax,
                    1e-10,
                    &format!("before projection ≤ {bmax:.2e}, ≤ {itmax} Newton iterations, final {fin:.2e}; {nsplit} steps subdivided ({nsub} substeps)"),
                );
            } else {
                g.info(
                    &format!("{name}: max loop residual (m)"),
                    rmax,
                    &format!("final {fin:.2e}"),
                );
            }
        }
    }
    // timing: one constrained step at a mid-trajectory state, best of several runs
    let la0 = loadavg();
    let mut rows = Vec::new();
    for (label, mode, off) in [
        ("step, constraints off", ConstraintMode::Hard, true),
        ("step, hard (Euler)", ConstraintMode::Hard, false),
        ("step, soft (Euler)", ConstraintMode::MujocoSoft, false),
    ] {
        let mut m = base.clone();
        m.opt.constraint_mode = mode;
        m.opt.disable.constraint = off;
        let mut d = Data::new(&m);
        if let Some(kf) = m.keyframes.first() {
            d.qpos.copy_from_slice(&kf.qpos);
        }
        let mut rng = Rng(7);
        let mut ctrl = vec![0.0; m.nu];
        rng.ctrl(&m, 0.3, &mut ctrl);
        d.ctrl.copy_from_slice(&ctrl);
        for _ in 0..200 {
            forward::step(&m, &mut d);
        }
        let start = d.clone();
        let mut d2 = start.clone();
        let mut k = 0;
        let t = best_of(7, 4000, || {
            k += 1;
            if k % 4000 == 0 {
                d2.clone_from(&start);
            }
            forward::step(&m, &mut d2);
        });
        rows.push((label, t));
    }
    let la1 = loadavg();
    println!("timing (µs per step, best of 7×4000, single thread); load {la0} → {la1}");
    for (l, t) in rows {
        println!("  {l:<34} {t:8.3}");
    }
    g.fails
}

// --------------------------------------------------------------- MuJoCo soft-equality agreement

/// Our soft mode against MuJoCo's equality constraints on a `trajeq` oracle (contact, limits
/// and friction loss off in both), and our hard mode on the same controls.
pub fn soft(xml: &str, oracle: &str) -> usize {
    let o = read_dyno(oracle);
    let mut base = load(xml);
    base.opt.disable.contact = true;
    base.opt.disable.limit = true;
    base.opt.disable.frictionloss = true;
    base.opt.integrator = match o["integrator"][0] as i64 {
        0 => Integrator::Euler,
        1 => Integrator::Rk4,
        3 => Integrator::ImplicitFast,
        other => panic!("integrator {other} not supported"),
    };
    let n = o["nstep"][0] as usize;
    let (nq, nv, nu) = (base.nq, base.nv, base.nu);
    let mut g = Gates { fails: 0 };
    let mj_res = maxabs(&o["eq_residual"]);
    let floor = maxabs(&o["pert_dq"]);
    println!(
        "{xml}: {n} steps, {:?}; MuJoCo's own 1-ulp qvel0 divergence {floor:.3e}",
        base.opt.integrator
    );
    g.info(
        "MuJoCo soft equality: max residual (m)",
        mj_res,
        "efc_pos of the equality rows",
    );
    for mode in [ConstraintMode::MujocoSoft, ConstraintMode::Hard] {
        let mut m = base.clone();
        m.opt.constraint_mode = mode;
        let mut d = Data::new(&m);
        d.qpos.copy_from_slice(&o["qpos0"]);
        d.qvel.copy_from_slice(&o["qvel0"]);
        d.act.copy_from_slice(&o["act0"]);
        let (mut eq, mut ev, mut sv, mut res, mut dres) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
        let mut first_1e10 = None;
        let mut eq_half = 0.0f64;
        for k in 0..n {
            d.ctrl.copy_from_slice(&o["ctrl"][k * nu..(k + 1) * nu]);
            if mode == ConstraintMode::MujocoSoft {
                // residual at the state the step starts from (where MuJoCo logs efc_pos)
                let r = constraint::max_residual(&m, &mut d);
                res = res.max(r);
                dres = dres.max((r - o["eq_residual"][k]).abs());
            }
            forward::step(&m, &mut d);
            if mode == ConstraintMode::Hard {
                // after the projection (the keyframe itself is 1.5e-3 off)
                res = res.max(d.con.residual_after);
            }
            let rq = &o["qpos"][k * nq..(k + 1) * nq];
            let rv = &o["qvel"][k * nv..(k + 1) * nv];
            let e = maxdiff(&d.qpos, rq);
            if e > 1e-10 && first_1e10.is_none() {
                first_1e10 = Some(k);
            }
            if k < n / 4 {
                eq_half = eq_half.max(e);
            }
            eq = eq.max(e);
            ev = ev.max(maxdiff(&d.qvel, rv));
            sv = sv.max(maxabs(rv));
        }
        if mode == ConstraintMode::MujocoSoft {
            g.check(
                "soft vs MuJoCo: trajectory qpos max |Δ|",
                eq,
                1e-10,
                &format!(
                    "qvel {:.2e} rel; first > 1e-10 at step {first_1e10:?}; first quarter {eq_half:.2e}",
                    ev / sv.max(1.0)
                ),
            );
            g.info(
                "soft: max equality residual (m)",
                res,
                &if m.opt.integrator == Integrator::Rk4 {
                    // after an RK4 step MuJoCo's efc_pos belongs to the last stage
                    "|Δ| vs MuJoCo's: n/a for RK4".to_string()
                } else {
                    format!("|Δ| vs MuJoCo's {dres:.2e}")
                },
            );
        } else {
            g.info(
                "hard on the same controls: max residual after projection (m)",
                res,
                &format!("trajectory differs from soft by {eq:.2e} (intended)"),
            );
        }
    }
    g.fails
}

// ------------------------------------------------------------------------- planar linkages

/// Four-bar and slider-crank: energy when driven for 1 s then left free for 100 s, for each
/// integrator; loop residual of ours, the velocity-level baseline and the acceleration-level
/// solve over 10⁵ steps; constrained step timing.
pub fn linkages() -> usize {
    let mut g = Gates { fails: 0 };
    let fb = FourBar::standard();
    let sc = SliderCrank::standard();
    for (name, is_fb) in [("four-bar", true), ("slider-crank", false)] {
        for (integ, h) in [
            ("Euler", 1e-3),
            ("Euler", 5e-4),
            ("implicitfast", 1e-3),
            ("RK4", 1e-3),
        ] {
            for proj in [Projection::Full, Projection::VelocityOnly, Projection::None] {
                let mut m = if is_fb {
                    fb.model(integ, h, 9.81)
                } else {
                    sc.model(integ, h, 9.81)
                }
                .expect("linkage model");
                m.opt.projection = proj;
                let mut d = Data::new(&m);
                if is_fb {
                    d.qpos.copy_from_slice(&fb.qpos(fb.phi1_0));
                }
                let mut scratch = vec![0.0; m.nv];
                let drive = (1.0 / h).round() as usize;
                let free = (100.0 / h).round() as usize;
                for i in 0..drive {
                    d.qfrc_applied[0] = 0.6 * (2.0 * PI * i as f64 * h).sin() + 0.3;
                    forward::step(&m, &mut d);
                }
                d.qfrc_applied[0] = 0.0;
                let e0 = total_energy(&m, &mut d, &mut scratch);
                let (mut emin, mut emax, mut rmax) = (e0, e0, 0.0f64);
                let mut blew = None;
                for i in 0..free {
                    forward::step(&m, &mut d);
                    if i % 50 == 49 || i == free - 1 {
                        let e = total_energy(&m, &mut d, &mut scratch);
                        if !e.is_finite() {
                            blew = Some(i);
                            break;
                        }
                        emin = emin.min(e);
                        emax = emax.max(e);
                        rmax = rmax.max(constraint::max_residual(&m, &mut d));
                    }
                }
                let e1 = total_energy(&m, &mut d, &mut scratch);
                let label = format!(
                    "{name} {integ} h={h} {}",
                    mode_name(ConstraintMode::Hard, proj)
                );
                if let Some(i) = blew {
                    g.info(&format!("{label}: diverged at free step"), i as f64, "");
                    continue;
                }
                let note = format!(
                    "E after drive {e0:.6}, free 100 s: final rel {:.2e}, range [{:.2e}, {:.2e}]",
                    (e1 - e0) / e0.abs(),
                    (emin - e0) / e0.abs(),
                    (emax - e0) / e0.abs()
                );
                if proj == Projection::Full {
                    g.check(&format!("{label}: max residual (m)"), rmax, 1e-10, &note);
                } else {
                    g.info(&format!("{label}: max residual (m)"), rmax, &note);
                }
            }
        }
    }
    // timing of one constrained step
    let la0 = loadavg();
    let mut rows = Vec::new();
    for integ in ["Euler", "implicitfast", "RK4"] {
        let m = fb.model(integ, 1e-3, 9.81).expect("four-bar");
        let mut d = Data::new(&m);
        d.qpos.copy_from_slice(&fb.qpos(fb.phi1_0));
        d.qvel[0] = 1.0;
        forward::forward(&m, &mut d);
        let start = d.clone();
        let mut k = 0;
        let t = best_of(7, 20000, || {
            k += 1;
            if k % 20000 == 0 {
                d.clone_from(&start);
            }
            forward::step(&m, &mut d);
        });
        rows.push((integ, t));
    }
    let la1 = loadavg();
    println!("four-bar constrained step (µs, best of 7×20000); load {la0} → {la1}");
    for (l, t) in rows {
        println!("  {l:<34} {t:8.3}");
    }
    g.fails
}

/// `s3diag MODEL N`: trace the full-control Euler run of [`loop_model`] (energy, speeds,
/// residuals, rows) for diagnosis.
pub fn loop_diag(xml: &str, nstep: usize, integ: &str) -> usize {
    let mut base = load(xml);
    let pelvis = base.body_id("cassie-pelvis").unwrap_or(1);
    let mut at_key = base.clone();
    if let Some(kf) = base.keyframes.first() {
        at_key.qpos0.copy_from_slice(&kf.qpos);
    }
    base.add_constraint(Constraint::weld(&at_key, "hang", pelvis, 0))
        .expect("weld");
    base.opt.disable.contact = true;
    let mut m = base;
    m.opt.integrator = match integ {
        "rk4" => Integrator::Rk4,
        _ => Integrator::Euler,
    };
    let mut d = Data::new(&m);
    if let Some(kf) = m.keyframes.first() {
        d.qpos.copy_from_slice(&kf.qpos);
    }
    let mut rng = Rng(0x5eed);
    let mut ctrl = vec![0.0; m.nu];
    let mut scratch = vec![0.0; m.nv];
    let every: usize = std::env::var("DIAG_EVERY")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(1000);
    let mut vmax_win = 0.0f64;
    let mut hist = [0usize; 16];
    let (mut nsub, mut nsplit, mut maxsub) = (0usize, 0usize, 0usize);
    let from: usize = std::env::var("DIAG_FROM")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(usize::MAX);
    if std::env::var_os("DIAG_NOLIMIT").is_some() {
        m.opt.disable.limit = true;
    }
    if std::env::var_os("DIAG_NOSPRING").is_some() {
        for j in &mut m.joints {
            j.stiffness = 0.0;
        }
    }
    if let Some(hh) = std::env::var("DIAG_H")
        .ok()
        .and_then(|s| s.parse::<f64>().ok())
    {
        m.opt.timestep = hh;
    }
    let h = m.opt.timestep;
    let hold = ((0.05 / h).round() as usize).max(1);
    if let Ok(path) = std::env::var("DIAG_DUMP") {
        // the control sequence of this run (one row per hold period), for the MuJoCo oracle
        let mut r = Rng(0x5eed);
        let mut c = vec![0.0; m.nu];
        let mut rows: Vec<f64> = Vec::new();
        for i in (0..nstep).step_by(hold) {
            let _ = i;
            r.ctrl(&m, 1.0, &mut c);
            rows.extend_from_slice(&c);
        }
        let mut out = format!("DYNO1 hold:1 ctrl:{}\n", rows.len()).into_bytes();
        out.extend_from_slice(&(hold as f64).to_le_bytes());
        for v in &rows {
            out.extend_from_slice(&v.to_le_bytes());
        }
        std::fs::write(&path, out).expect("write dump");
        return 0;
    }
    for i in 0..nstep {
        if i % hold == 0 {
            rng.ctrl(&m, 1.0, &mut ctrl);
        }
        d.ctrl.copy_from_slice(&ctrl);
        if std::env::var("DIAG_POWER")
            .ok()
            .and_then(|s| s.parse::<usize>().ok())
            == Some(i)
        {
            power_growth(&m, &d, 1);
            let mut m2 = m.clone();
            m2.opt.timestep = h / 2.0;
            power_growth(&m2, &d, 2);
        }
        if i >= from && std::env::var_os("DIAG_SPLIT").is_some() {
            split_trace(&m, &mut d, i);
        } else {
            forward::step(&m, &mut d);
        }
        vmax_win = vmax_win.max(maxabs(&d.qvel));
        nsub += d.substeps;
        nsplit += usize::from(d.substeps > 1);
        maxsub = maxsub.max(d.substeps);
        let sr = d.con.shake_rel;
        if sr > 0.0 {
            let b = (sr.log10().floor() as i32).clamp(-12, 3);
            hist[(b + 12) as usize] += 1;
        }
        let bad = d.con.residual_after.is_nan() || d.con.residual_after > 1e-3;
        if i % every == every - 1 || i >= from || bad || !d.qpos.iter().all(|x| x.is_finite()) {
            let mut dd = d.clone();
            let e = total_energy(&m, &mut dd, &mut scratch);
            let nlim = d.con.rows.iter().filter(|r| r.unilateral).count();
            let (iv, _) = d.qvel.iter().enumerate().fold((0, 0.0f64), |a, (k, v)| {
                if v.abs() > a.1 {
                    (k, v.abs())
                } else {
                    a
                }
            });
            println!(
                "step {i:7} t {:8.3}: E {e:12.5e} max|v| {:9.3e} (dof {iv}) window {vmax_win:9.3e} res {:.2e} → {:.2e} it {} vel-res {:.2e} limit rows {nlim} |qfrc_c| {:.2e}",
                d.time,
                maxabs(&d.qvel),
                d.con.residual_before,
                d.con.residual_after,
                d.con.proj_iters,
                d.con.vel_residual_before,
                maxabs(&d.qfrc_constraint)
            );
            vmax_win = 0.0;
            if bad || !d.qpos.iter().all(|x| x.is_finite()) {
                break;
            }
        }
    }
    let h: Vec<String> = hist
        .iter()
        .enumerate()
        .filter(|(_, n)| **n > 0)
        .map(|(b, n)| format!("1e{}:{n}", b as i32 - 12))
        .collect();
    println!(
        "SHAKE correction ‖Δq‖_M/‖hq̇‖_M of accepted (sub)steps, per decade: {}",
        h.join(" ")
    );
    println!("substeps: {nsub} for {nstep} steps; {nsplit} steps subdivided, at most {maxsub} substeps in one step");
    0
}

/// One step split into its stages, printing the right-leg dofs (19..32) after the integrator
/// and after the constraint post-step, and the unilateral rows of the step.
fn split_trace(m: &Model, d: &mut Data, i: usize) {
    let r = 19..32.min(m.nv);
    forward::forward(m, d);
    let lim: Vec<String> = d
        .con
        .rows
        .iter()
        .zip(&d.con.force)
        .filter(|(r, _)| r.unilateral)
        .map(|(r, f)| match r.src {
            constraint::RowSrc::JointLower(j) => {
                format!("L{}:{:.1e}/{:.1e}", m.joints[j].dofadr, r.pos, f)
            }
            constraint::RowSrc::JointUpper(j) => {
                format!("U{}:{:.1e}/{:.1e}", m.joints[j].dofadr, r.pos, f)
            }
            _ => "t".into(),
        })
        .collect();
    let v0 = d.qvel[r.clone()].to_vec();
    forward::euler(m, d);
    let v1 = d.qvel[r.clone()].to_vec();
    constraint::post_step(m, d);
    let v2 = d.qvel[r].to_vec();
    let f = |v: &[f64]| {
        v.iter()
            .map(|x| format!("{x:8.2}"))
            .collect::<Vec<_>>()
            .join("")
    };
    // transmission of the right heel spring through the achilles rod: rod̂ · (axis × r)/|r|
    let mut trans = f64::NAN;
    let mut qh = f64::NAN;
    if let Some(jh) = m.joints.iter().position(|j| j.name == "right-heel-spring") {
        qh = d.qpos[m.joints[jh].qposadr];
        if let Some(c) = m.constraints.iter().find(|c| c.name.contains("right-achilles") || matches!(c.kind, constraint::ConstraintKind::Connect { body2, .. } if body2 == m.joints[jh].body)) {
            if let constraint::ConstraintKind::Connect { body1, body2, anchor2, .. } = c.kind {
                use forma_dyn::math::{add3, cross, dot3, mat_vec, sub3};
                let p = add3(&d.xpos[body2], &mat_vec(&d.xmat[body2], &anchor2));
                let rod = sub3(&p, &d.xpos[body1]);
                let r = sub3(&p, &d.xanchor[jh]);
                let t = cross(&d.xaxis[jh], &r);
                let n = |v: &[f64; 3]| dot3(v, v).sqrt();
                trans = dot3(&rod, &t) / (n(&rod) * n(&r));
            }
        }
    }
    println!("  {i} limits {lim:?} shake-iters {} rel {:.2e} vres {:.2e} heel q {qh:.4} transmission {trans:.4}", d.con.proj_iters, d.con.shake_rel, d.con.vel_residual_before);
    println!("    v_n     {}", f(&v0));
    println!("    v_euler {}", f(&v1));
    println!("    v_post  {}", f(&v2));
}

/// Dominant growth factor per step of the linearised step map at `d` (finite-difference
/// Jacobian–vector products, power iteration on the raw (qpos, qvel) vector), with `k`
/// steps per application; prints the dofs that carry the mode.
fn power_growth(m: &Model, d0: &Data, k: usize) {
    let (nq, nv) = (m.nq, m.nv);
    let step = |x: &[f64]| -> Vec<f64> {
        let mut d = d0.clone();
        d.qpos.copy_from_slice(&x[..nq]);
        d.qvel.copy_from_slice(&x[nq..]);
        for _ in 0..k {
            forward::step(m, &mut d);
        }
        d.qpos.iter().chain(&d.qvel).copied().collect()
    };
    let x0: Vec<f64> = d0.qpos.iter().chain(&d0.qvel).copied().collect();
    let y0 = step(&x0);
    let mut dir: Vec<f64> = (0..nq + nv).map(|i| ((i * 37 % 11) as f64) - 5.0).collect();
    let mut g = 0.0;
    for _ in 0..60 {
        let n = maxabs(&dir);
        for v in &mut dir {
            *v /= n;
        }
        let eps = 1e-7;
        let x: Vec<f64> = x0.iter().zip(&dir).map(|(a, b)| a + eps * b).collect();
        let y = step(&x);
        dir = y.iter().zip(&y0).map(|(a, b)| (a - b) / eps).collect();
        g = maxabs(&dir);
    }
    let mut idx: Vec<usize> = (0..nv).collect();
    idx.sort_by(|a, b| dir[nq + b].abs().total_cmp(&dir[nq + a].abs()));
    println!(
        "  power iteration, {k} step(s) of {} s: growth per application {g:.4}, per second {:.3e}; mode on dofs {:?}",
        m.opt.timestep,
        g.powf(1.0 / (k as f64 * m.opt.timestep)),
        &idx[..5]
    );
}

// --------------------------------------------------------------- long-run energy behaviour

fn heavy_top(integ: Integrator) -> (Model, Data) {
    let xml = r#"<mujoco><option timestep="0.001" gravity="0 0 -9.81"/><worldbody>
        <body name="top"><joint type="ball"/><inertial pos="0 0 0.2" mass="1" diaginertia="0.01 0.01 0.02"/></body>
        </worldbody></mujoco>"#;
    let mut m = forma_dyn::mjcf::load_str(xml).expect("top");
    m.opt.integrator = integ;
    let mut d = Data::new(&m);
    let th: f64 = 0.4;
    d.qpos[..4].copy_from_slice(&[(th / 2.0).cos(), (th / 2.0).sin(), 0.0, 0.0]);
    d.qvel[..3].copy_from_slice(&[0.5, 0.0, 30.0]);
    (m, d)
}

fn four_bar(integ: Integrator, h: f64) -> (Model, Data) {
    let fb = FourBar::standard();
    let name = match integ {
        Integrator::Euler => "Euler",
        Integrator::ImplicitFast => "implicitfast",
        _ => "RK4",
    };
    let mut m = fb.model(name, h, 9.81).expect("four-bar");
    m.opt.integrator = integ;
    let mut d = Data::new(&m);
    d.qpos.copy_from_slice(&fb.qpos(fb.phi1_0));
    for i in 0..(1.0 / h).round() as usize {
        d.qfrc_applied[0] = 0.6 * (2.0 * PI * i as f64 * h).sin() + 0.3;
        forward::step(&m, &mut d);
    }
    d.qfrc_applied[0] = 0.0;
    (m, d)
}

/// `s3energy N DIR`: relative energy error over N steps of the heavy top (1 ms) and of the
/// four-bar after a 1 s drive (hard constraints, 1 ms), for the variational integrator, RK4
/// and semi-implicit Euler; curves (every 1,000 steps) to `DIR/energy_*.csv`. Then the
/// Euler four-bar's energy change split between the Euler update and the post-step
/// projections, at three step sizes.
pub fn energy_curves(nstep: usize, dir: &str) -> usize {
    let g = Gates { fails: 0 };
    for model in ["heavy-top", "four-bar"] {
        for integ in [Integrator::Variational, Integrator::Rk4, Integrator::Euler] {
            let (m, mut d) = if model == "heavy-top" {
                heavy_top(integ)
            } else {
                four_bar(integ, 1e-3)
            };
            let mut scratch = vec![0.0; m.nv];
            let e0 = total_energy(&m, &mut d.clone(), &mut scratch);
            let mut csv = String::from("step,time,rel_energy_error\n");
            let mut dec = [0.0f64; 7];
            let (mut worst, mut last, mut rmax) = (0.0f64, 0.0f64, 0.0f64);
            let t0 = std::time::Instant::now();
            let (mut itmax, mut rbefore) = (0usize, 0.0f64);
            for i in 1..=nstep {
                forward::step(&m, &mut d);
                itmax = itmax.max(d.var.iters);
                rbefore = rbefore.max(d.con.residual_before);
                if i % 1000 == 0 || i == nstep {
                    let mut dd = d.clone();
                    let e = total_energy(&m, &mut dd, &mut scratch);
                    let r = (e - e0) / e0.abs();
                    csv.push_str(&format!("{i},{:.6},{r:.6e}\n", d.time));
                    let k = (i as f64).log10().floor() as usize;
                    dec[k.min(6)] = dec[k.min(6)].max(r.abs());
                    worst = worst.max(r.abs());
                    last = r;
                    if !m.constraints.is_empty() {
                        rmax = rmax.max(constraint::max_residual(&m, &mut dd));
                    }
                    if !e.is_finite() {
                        break;
                    }
                }
            }
            let secs = t0.elapsed().as_secs_f64();
            let path = format!("{dir}/energy_{model}_{integ:?}.csv");
            std::fs::write(&path, csv).expect("write csv");
            g.info(
                &format!("{model} {integ:?}: max |ΔE|/|E0| over {nstep} steps"),
                worst,
                &format!(
                    "final {last:.2e}; max per decade of steps 1e3:{:.1e} 1e4:{:.1e} 1e5:{:.1e} 1e6:{:.1e}; loop residual ≤ {rmax:.1e} (before projection ≤ {rbefore:.1e}); ≤ {itmax} solver iterations; E0 {e0:.6}; {secs:.1} s wall; {path}",
                    dec[3], dec[4], dec[5], dec[6]
                ),
            );
        }
    }
    // where the Euler four-bar loses its energy: the Euler update against the post-step
    // projections, averaged over the first 2 s of free motion from one state (driven with RK4)
    for h in [1e-3, 5e-4, 2.5e-4, 1.25e-4] {
        let (mut m, mut d) = four_bar(Integrator::Rk4, h);
        m.opt.integrator = Integrator::Euler;
        let mut scratch = vec![0.0; m.nv];
        let n = (2.0 / h).round() as usize;
        let e_start = total_energy(&m, &mut d.clone(), &mut scratch);
        let (mut de_int, mut de_post) = (0.0f64, 0.0f64);
        for _ in 0..n {
            let ea = total_energy(&m, &mut d.clone(), &mut scratch);
            forward::forward(&m, &mut d);
            forward::euler(&m, &mut d);
            let eb = total_energy(&m, &mut d.clone(), &mut scratch);
            constraint::post_step(&m, &mut d);
            let ec = total_energy(&m, &mut d.clone(), &mut scratch);
            de_int += eb - ea;
            de_post += ec - eb;
        }
        let t = n as f64 * h;
        println!(
            "four-bar Euler h = {h}: over the first {t} s free, E {e_start:.6} → {:.6}; dE/dt from the Euler update {:+.4e}, from the projections {:+.4e} (J/s)",
            e_start + de_int + de_post,
            de_int / t,
            de_post / t
        );
    }
    g.fails
}
