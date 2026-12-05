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
            let mut blew = None;
            for i in 0..nstep {
                if i % hold == 0 {
                    rng.ctrl(&m, amp, &mut ctrl);
                }
                d.ctrl.copy_from_slice(&ctrl);
                forward::step(&m, &mut d);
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
                    &format!("before projection ≤ {bmax:.2e}, ≤ {itmax} Newton iterations, final {fin:.2e}"),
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
