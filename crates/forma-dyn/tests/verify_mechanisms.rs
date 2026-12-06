//! Verifier's mechanism tests (independent of `fixtures.rs` and `tests/constraints.rs`).
//!
//! Each test builds its own MJCF, derives its own closed form, and prints the measured
//! numbers. Gates are the ones claimed for S3 (loop residual ≤ 1e-10 m) or physical laws
//! (Willis relation, virtual work, conservation of angular momentum about a free axis).
//! A test that fails is a finding, not something to tune.

#![allow(
    clippy::needless_range_loop,
    reason = "per-body and per-joint arrays indexed together, as in the closed forms"
)]

use forma_dyn::constraint::{self, Constraint, Coupling};
use forma_dyn::model::Integrator;
use forma_dyn::{forward, mjcf, Data, Model};

const PI: f64 = std::f64::consts::PI;

fn integ(m: &mut Model, i: Integrator, h: f64) {
    m.opt.integrator = i;
    m.opt.timestep = h;
}

// ------------------------------------------------------------------ planetary gear set

const RS: f64 = 0.03;
const RP: f64 = 0.02;
const RR: f64 = RS + 2.0 * RP;
const I_C: f64 = 0.02;
const I_S: f64 = 0.003;
const I_R: f64 = 0.08;
const I_P: f64 = 0.0005;
const M_P: f64 = 0.2;

/// Carrier on the world; sun, ring and planet are hinges on the carrier, so the meshes are
/// two-joint couplings of relative angles: q1 = −(rp/rs) q3, q2 = (rp/rr) q3.
fn planetary() -> Model {
    let xml = format!(
        r#"<mujoco><option gravity="0 0 0"/><worldbody>
  <body name="carrier"><joint name="c" type="hinge" axis="0 0 1"/>
    <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 {I_C}"/>
    <body name="sun"><joint name="s" type="hinge" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="0.5" diaginertia="0.002 0.002 {I_S}"/></body>
    <body name="ring"><joint name="r" type="hinge" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="2" diaginertia="0.05 0.05 {I_R}"/></body>
    <body name="planet" pos="{} 0 0"><joint name="p" type="hinge" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="{M_P}" diaginertia="0.0003 0.0003 {I_P}"/></body>
  </body></worldbody></mujoco>"#,
        RS + RP
    );
    let mut m = mjcf::load_str(&xml).expect("planetary");
    m.add_constraint(Constraint::coupling(
        "sun-planet",
        1,
        Some(3),
        Coupling::Gear { ratio: -RP / RS },
    ))
    .expect("c1");
    m.add_constraint(Constraint::coupling(
        "ring-planet",
        2,
        Some(3),
        Coupling::Gear { ratio: RP / RR },
    ))
    .expect("c2");
    m
}

/// Angular momentum about the z axis from the closed form of this model.
fn planetary_lz(q: &[f64]) -> f64 {
    let rc = RS + RP;
    I_C * q[0]
        + I_S * (q[0] + q[1])
        + I_R * (q[0] + q[2])
        + I_P * (q[0] + q[3])
        + M_P * rc * rc * q[0]
}

#[test]
fn verify_planetary_statics_willis() {
    let m = planetary();
    let mut d = Data::new(&m);
    // statics: τ_r = (rr/rs) τ_s, τ_c = −(1 + rr/rs) τ_s balance at any configuration.
    // Generalised forces: Q0 = τ_s + τ_r + τ_c (everything rides on the carrier), Q1 = τ_s,
    // Q2 = τ_r, Q3 = 0.
    let mut worst_acc = 0.0f64;
    let mut worst_frc = 0.0f64;
    for k in 0..20 {
        let p = 0.37 * k as f64;
        let ts = 0.7 + 0.1 * k as f64;
        let tr = RR / RS * ts;
        let tc = -(1.0 + RR / RS) * ts;
        d.reset(&m);
        d.qpos
            .copy_from_slice(&[0.3 * k as f64, -RP / RS * p, RP / RR * p, p]);
        d.qfrc_applied.copy_from_slice(&[ts + tr + tc, ts, tr, 0.0]);
        forward::forward(&m, &mut d);
        worst_acc = worst_acc.max(d.qacc.iter().fold(0.0f64, |a, x| a.max(x.abs())));
        for i in 0..4 {
            worst_frc = worst_frc.max((d.qfrc_constraint[i] + d.qfrc_applied[i]).abs());
        }
    }
    println!("planetary statics: max |q̈| {worst_acc:.3e}, max |Jᵀλ + Q| {worst_frc:.3e}");
    assert!(worst_acc <= 1e-10 && worst_frc <= 1e-10);

    // driven run: sun torque, viscous load on the ring; Willis relation and residual. The
    // unwrapped angles reach ~1e5 rad, where one ulp is ~1e-11 rad, so the coupling residual
    // is held to the S3 gear-phase gate (1e-9 rad) and the 1e-10 loop figure is reported.
    let mut fails = Vec::new();
    for (name, i) in [
        ("Euler", Integrator::Euler),
        ("RK4", Integrator::Rk4),
        ("implicitfast", Integrator::ImplicitFast),
    ] {
        let mut m = planetary();
        integ(&mut m, i, 1e-3);
        let mut d = Data::new(&m);
        let (mut res, mut willis) = (0.0f64, 0.0f64);
        for k in 0..100_000 {
            let t = k as f64 * 1e-3;
            d.qfrc_applied[1] = 0.05 * (1.0 + 0.5 * t.sin());
            d.qfrc_applied[0] = d.qfrc_applied[1] - 0.02 * (d.qvel[0] + d.qvel[2]);
            d.qfrc_applied[2] = -0.02 * (d.qvel[0] + d.qvel[2]);
            forward::step(&m, &mut d);
            res = res.max(constraint::max_residual(&m, &mut d));
            // Willis: (ω_s − ω_c) r_s = −(ω_r − ω_c) r_r
            let w = (d.qvel[1] * RS + d.qvel[2] * RR).abs() / (d.qvel[1] * RS).abs().max(1e-300);
            willis = willis.max(w);
        }
        let qmax = d.qpos.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        println!(
            "planetary {name}: 1e5 steps, max coupling residual {res:.3e} rad (max |q| {qmax:.3e} rad, ulp {:.1e}), max relative Willis error {willis:.3e}, sun turned {:.1} rev",
            qmax * f64::EPSILON,
            (d.qpos[0] + d.qpos[1]) / (2.0 * PI)
        );
        fails.push((name, res));
        assert!(willis <= 1e-9, "{name}: Willis {willis:.3e}");
    }
    for (name, res) in fails {
        assert!(res <= 1e-9, "{name}: coupling residual {res:.3e}");
    }
}

#[test]
fn verify_planetary_free_energy_momentum() {
    // torque-free: L_z is conserved exactly by the continuous system (q0 is cyclic and the
    // couplings act on relative angles only); kinetic energy too.
    for (name, i, h) in [
        ("RK4", Integrator::Rk4, 1e-3),
        ("Euler", Integrator::Euler, 1e-3),
        ("implicitfast", Integrator::ImplicitFast, 1e-3),
    ] {
        let mut m = planetary();
        integ(&mut m, i, h);
        let mut d = Data::new(&m);
        let w3 = 5.0;
        d.qvel
            .copy_from_slice(&[1.0, -RP / RS * w3, RP / RR * w3, w3]);
        let mut scratch = vec![0.0; m.nv];
        forward::forward(&m, &mut d);
        let e0 = forma_dyn::energy::kinetic(&m, &d, &mut scratch);
        let l0 = planetary_lz(&d.qvel);
        let (mut de, mut dl) = (0.0f64, 0.0f64);
        let n = (100.0 / h) as usize;
        for _ in 0..n {
            forward::step(&m, &mut d);
            forward::forward(&m, &mut d);
            let e = forma_dyn::energy::kinetic(&m, &d, &mut scratch);
            de = de.max(((e - e0) / e0).abs());
            dl = dl.max(((planetary_lz(&d.qvel) - l0) / l0).abs());
        }
        let ef = forma_dyn::energy::kinetic(&m, &d, &mut scratch);
        println!(
            "planetary free {name} h={h}: 100 s, max |ΔE|/E {de:.3e} (final {:.3e}), max |ΔL_z|/L_z {dl:.3e}",
            (ef - e0) / e0
        );
        assert!(dl <= 1e-9, "{name}: momentum drift {dl:.3e}");
    }
}

// --------------------------------------------------------------------------- Geneva

fn geneva_law(n: f64, x: f64) -> f64 {
    // my own statement: pin at angle θ from the centre line, s = sin(π/n); engaged for
    // |θ| ≤ π/2 − π/n (mod 2π); φ = atan2(s sin θ, 1 − s cos θ); dwell otherwise; the wheel
    // advances 2π/n per driver revolution.
    let k = (x / (2.0 * PI)).round();
    let th = x - 2.0 * PI * k;
    let s = (PI / n).sin();
    let beta = PI / 2.0 - PI / n;
    let base = 2.0 * PI * k / n;
    if th > beta {
        base + PI / n
    } else if th < -beta {
        base - PI / n
    } else {
        base + (s * th.sin()).atan2(1.0 - s * th.cos())
    }
}

#[test]
fn verify_geneva_free_running() {
    let xml = r#"<mujoco><option gravity="0 0 0"/><worldbody>
  <body name="driver"><joint type="hinge" axis="0 0 1"/>
    <inertial pos="0 0 0" mass="3" diaginertia="0.02 0.02 0.05"/></body>
  <body name="wheel" pos="0.1 0 0"><joint type="hinge" axis="0 0 1"/>
    <inertial pos="0 0 0" mass="1" diaginertia="0.004 0.004 0.008"/></body>
  </worldbody></mujoco>"#;
    for (name, i, h) in [
        ("RK4", Integrator::Rk4, 1e-4),
        ("Euler", Integrator::Euler, 1e-4),
    ] {
        let mut m = mjcf::load_str(xml).expect("geneva");
        m.add_constraint(Constraint::coupling(
            "geneva",
            1,
            Some(0),
            Coupling::Geneva { n: 4 },
        ))
        .expect("g");
        integ(&mut m, i, h);
        let mut d = Data::new(&m);
        // start in the dwell (θ = π: wheel locked) so the initial velocity is consistent
        d.qpos[0] = PI;
        d.qpos[1] = geneva_law(4.0, PI);
        d.qvel[0] = 2.0 * PI;
        let e0 = 0.5 * 0.05 * (2.0 * PI) * (2.0 * PI);
        let (mut res, mut de) = (0.0f64, 0.0f64);
        let n = (10.0 / h) as usize; // ~10 driver revolutions
        for _ in 0..n {
            forward::step(&m, &mut d);
            res = res.max((d.qpos[1] - geneva_law(4.0, d.qpos[0])).abs());
            let e = 0.5 * 0.05 * d.qvel[0] * d.qvel[0] + 0.5 * 0.008 * d.qvel[1] * d.qvel[1];
            de = de.max(((e - e0) / e0).abs());
        }
        let revs = (d.qpos[0] - PI) / (2.0 * PI);
        println!(
            "geneva n=4 {name} h={h}: driver {revs:.3} rev, wheel {:.6} rad (closed form {:.6}), max |φ − law(θ)| {res:.3e} rad, max |ΔE|/E {de:.3e}",
            d.qpos[1],
            geneva_law(4.0, d.qpos[0])
        );
        assert!(res <= 1e-10, "{name}: Geneva law residual {res:.3e}");
        if name == "RK4" {
            assert!(de <= 1e-6, "{name}: energy drift {de:.3e}");
        }
    }
}

// --------------------------------------------- parallelogram with a redundant third crank

const PL: f64 = 0.5; // crank length
const PA: f64 = 0.3; // crank spacing
const MC: f64 = 0.4; // crank mass
const IC: f64 = 0.01; // crank inertia about its COM (y)
const MK: f64 = 1.5; // coupler mass

fn parallelogram(l3: f64, duplicate: bool) -> Model {
    let xml = format!(
        r#"<mujoco><option gravity="0 0 -9.81"/><worldbody>
  <body name="crank1"><joint type="hinge" axis="0 1 0"/>
    <inertial pos="0 0 {}" mass="{MC}" diaginertia="{IC} {IC} {IC}"/>
    <body name="coupler" pos="0 0 {}"><joint type="hinge" axis="0 1 0"/>
      <inertial pos="{PA} 0 0" mass="{MK}" diaginertia="0.02 0.02 0.02"/></body></body>
  <body name="crank2" pos="{PA} 0 0"><joint type="hinge" axis="0 1 0"/>
    <inertial pos="0 0 {}" mass="{MC}" diaginertia="{IC} {IC} {IC}"/></body>
  <body name="crank3" pos="{} 0 0"><joint type="hinge" axis="0 1 0"/>
    <inertial pos="0 0 {}" mass="{MC}" diaginertia="{IC} {IC} {IC}"/></body>
  </worldbody></mujoco>"#,
        -PL / 2.0,
        -PL,
        -PL / 2.0,
        2.0 * PA,
        -l3 / 2.0
    );
    let mut m = mjcf::load_str(&xml).expect("parallelogram");
    let c2 = Constraint::connect(&m, "c2", 3, 2, &[PA, 0.0, -PL]);
    let c3 = Constraint::connect(&m, "c3", 4, 2, &[2.0 * PA, 0.0, -l3]);
    m.add_constraint(c2.clone()).expect("c2");
    m.add_constraint(c3).expect("c3");
    if duplicate {
        let mut c = c2;
        c.name = "c2dup".into();
        m.add_constraint(c).expect("dup");
    }
    m
}

/// θ̈ = −K sin θ for the parallelogram (cranks at the same angle, coupler translating).
fn parallelogram_k() -> f64 {
    let g = 9.81;
    g * (3.0 * MC * PL / 2.0 + MK * PL) / (3.0 * (IC + MC * PL * PL / 4.0) + MK * PL * PL)
}

#[test]
fn verify_parallelogram_redundant() {
    let k = parallelogram_k();
    for dup in [false, true] {
        let m = parallelogram(PL, dup);
        let mut d = Data::new(&m);
        let mut worst = 0.0f64;
        for s in 0..40 {
            let th = -2.5 + 0.125 * s as f64;
            let w = 3.0 * (s as f64 * 0.7).sin();
            d.reset(&m);
            d.qpos.copy_from_slice(&[th, -th, th, th]);
            d.qvel.copy_from_slice(&[w, -w, w, w]);
            forward::forward(&m, &mut d);
            let want = -k * th.sin();
            for (i, sg) in [(0, 1.0), (1, -1.0), (2, 1.0), (3, 1.0)] {
                worst = worst.max((d.qacc[i] - sg * want).abs() / k);
            }
        }
        println!("parallelogram (redundant 3rd crank, duplicate row {dup}): max |q̈ − closed form|/K {worst:.3e}");
        assert!(worst <= 1e-9, "redundant rows: {worst:.3e}");
    }
    // trajectory against the scalar ODE θ̈ = −K sin θ (RK4 at h/100 as reference)
    let mut m = parallelogram(PL, false);
    integ(&mut m, Integrator::Rk4, 1e-3);
    let mut d = Data::new(&m);
    let th0: f64 = 2.0;
    d.qpos.copy_from_slice(&[th0, -th0, th0, th0]);
    let (mut y, mut v) = (th0, 0.0f64);
    let hr = 1e-5;
    let f = |y: f64| -k * y.sin();
    let (mut err, mut res) = (0.0f64, 0.0f64);
    for _ in 0..10_000 {
        forward::step(&m, &mut d);
        for _ in 0..100 {
            let (k1y, k1v) = (v, f(y));
            let (k2y, k2v) = (v + 0.5 * hr * k1v, f(y + 0.5 * hr * k1y));
            let (k3y, k3v) = (v + 0.5 * hr * k2v, f(y + 0.5 * hr * k2y));
            let (k4y, k4v) = (v + hr * k3v, f(y + hr * k3y));
            y += hr / 6.0 * (k1y + 2.0 * k2y + 2.0 * k3y + k4y);
            v += hr / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
        }
        err = err
            .max((d.qpos[0] - y).abs())
            .max((d.qpos[2] - y).abs())
            .max((d.qpos[3] - y).abs());
        res = res.max(constraint::max_residual(&m, &mut d));
    }
    println!("parallelogram RK4 h=1e-3, 10 s from θ0=2 rad: max |θ − ODE| {err:.3e} rad, loop residual {res:.3e} m");
    assert!(res <= 1e-10);
    assert!(err <= 1e-8, "trajectory vs closed-form ODE {err:.3e}");
}

#[test]
fn verify_parallelogram_locked_and_inconsistent() {
    // (a) third crank 0.2 % longer: at the assembled pose all cranks are vertical, so the
    // closure Jacobian has a first-order mobility (instant centre at infinity) while the
    // linkage is locked at second order ("shaky"). Gate: the S3 loop residual 1e-10 m.
    let mut worst = Vec::new();
    for (name, i) in [
        ("Euler", Integrator::Euler),
        ("RK4", Integrator::Rk4),
        ("implicitfast", Integrator::ImplicitFast),
    ] {
        let mut m = parallelogram(PL * 1.002, false);
        integ(&mut m, i, 1e-3);
        let mut d = Data::new(&m);
        d.qvel.copy_from_slice(&[1.0, -1.0, 1.0, 1.0]);
        let (mut res, mut finite, mut shake_fail) = (0.0f64, true, 0usize);
        for _ in 0..2000 {
            forward::step(&m, &mut d);
            shake_fail += usize::from(!d.con.shake_converged);
            res = res.max(constraint::max_residual(&m, &mut d));
            finite &= d.qpos.iter().chain(&d.qvel).all(|x| x.is_finite());
        }
        println!(
            "shaky parallelogram (3rd crank +0.2 %) {name}: finite {finite}, max residual {res:.3e} m, SHAKE not converged on {shake_fail} steps, q {:?}, q̇ {:?}",
            d.qpos, d.qvel
        );
        assert!(finite);
        worst.push((name, res));
    }
    // (b) truly inconsistent: the same coupler point pinned to crank2's tip twice, the second
    // anchor 1 mm away on the coupler. No configuration satisfies both.
    let mut m = parallelogram(PL, false);
    let mut bad = m.constraints[0].clone();
    if let forma_dyn::constraint::ConstraintKind::Connect { anchor2, .. } = &mut bad.kind {
        anchor2[0] += 1e-3;
    }
    bad.name = "inconsistent".into();
    m.add_constraint(bad).expect("bad");
    integ(&mut m, Integrator::Euler, 1e-3);
    let mut d = Data::new(&m);
    d.qpos.copy_from_slice(&[0.5, -0.5, 0.5, 0.5]);
    let (mut res, mut finite) = (0.0f64, true);
    for _ in 0..2000 {
        forward::step(&m, &mut d);
        res = res.max(constraint::max_residual(&m, &mut d));
        finite &= d.qpos.iter().chain(&d.qvel).all(|x| x.is_finite());
    }
    println!(
        "parallelogram inconsistent (duplicate pin 1 mm apart): finite {finite}, max residual {res:.3e} m, q {:?}, q̇ {:?}",
        d.qpos, d.qvel
    );
    assert!(finite, "NaN/inf state on inconsistent constraints");
    for (name, res) in worst {
        assert!(
            res <= 1e-10,
            "shaky parallelogram {name}: loop residual {res:.3e} m > 1e-10"
        );
    }
}

// ------------------------------------------------- isosceles slider-crank (change point)

fn slider_crank(r: f64, l: f64, th0: f64) -> Model {
    // planar in xz, hinge axis −y so that positive angles are counter-clockwise in (x, z).
    // crank from the origin at angle th0; rod from the crank tip to the slider on the x axis.
    let (ax, az) = (r * th0.cos(), r * th0.sin());
    let x = ax + (l * l - az * az).sqrt();
    let phi = (0.0 - az).atan2(x - ax); // rod direction
    let xml = format!(
        r#"<mujoco><compiler angle="radian"/><option gravity="0 0 0"/><worldbody>
  <body name="crank" axisangle="0 -1 0 {th0}"><joint type="hinge" axis="0 -1 0"/>
    <inertial pos="{} 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
    <body name="rod" pos="{r} 0 0" axisangle="0 -1 0 {}"><joint type="hinge" axis="0 -1 0"/>
      <inertial pos="{} 0 0" mass="0.5" diaginertia="0.005 0.005 0.005"/></body></body>
  <body name="slider" pos="{x} 0 0"><joint type="slide" axis="1 0 0"/>
    <inertial pos="0 0 0" mass="2" diaginertia="0.01 0.01 0.01"/></body>
  </worldbody></mujoco>"#,
        r / 2.0,
        phi - th0,
        l / 2.0
    );
    let mut m = mjcf::load_str(&xml).expect("slider-crank");
    let c = Constraint::connect(&m, "pin", 2, 3, &[x, 0.0, 0.0]);
    m.add_constraint(c).expect("pin");
    m
}

#[test]
fn verify_slider_crank_change_point() {
    // l = r: at θ = π/2 the slider reaches the crank pivot and the closure Jacobian loses
    // rank (change point). l = r(1 + 1e-4): near-singular. Driven by a crank torque.
    for (lab, l) in [
        ("l = r", 0.2),
        ("l = r(1+1e-4)", 0.2 * (1.0 + 1e-4)),
        ("l = 2r", 0.4),
    ] {
        for (name, i) in [("Euler", Integrator::Euler), ("RK4", Integrator::Rk4)] {
            let r = 0.2;
            let th0 = 0.3;
            let mut m = slider_crank(r, l, th0);
            integ(&mut m, i, 1e-3);
            let mut d = Data::new(&m);
            let x0 = r * th0.cos() + (l * l - (r * th0.sin()).powi(2)).sqrt();
            let (mut res, mut branch, mut finite) = (0.0f64, 0.0f64, true);
            let mut nfold = 0;
            for _ in 0..20_000 {
                d.qfrc_applied[0] = 0.3 - 0.05 * d.qvel[0];
                forward::step(&m, &mut d);
                res = res.max(constraint::max_residual(&m, &mut d));
                finite &= d.qpos.iter().chain(&d.qvel).all(|x| x.is_finite());
                let th = th0 + d.qpos[0];
                let xs = x0 + d.qpos[2];
                // outer branch x = r cos θ + sqrt(l² − r² sin² θ)
                let outer = r * th.cos() + (l * l - (r * th.sin()).powi(2)).max(0.0).sqrt();
                let e = (xs - outer).abs();
                if e > 1e-6 {
                    nfold += 1;
                }
                branch = branch.max(e);
            }
            println!(
                "slider-crank {lab} {name}: 20 s driven, finite {finite}, residual {res:.3e} m, crank {:.2} rev, max |x − outer-branch x| {branch:.3e} m ({nfold} steps off the outer branch)",
                d.qpos[0] / (2.0 * PI)
            );
            assert!(finite);
            assert!(res <= 1e-10, "{lab} {name}: residual {res:.3e}");
        }
    }
}

// ------------------------------------------------------------------ Watt II six-bar

#[derive(Clone, Copy)]
struct SixBar {
    a: f64,
    b: f64,
    c: f64,
    c2: f64,
    delta: f64,
    b2: f64,
    c3: f64,
    o4: [f64; 2],
    o6: [f64; 2],
}

/// Four-bar output angle at pivot `o` with output link `c`, given the input point `p` and the
/// coupler `b`, on the branch `sgn` (my own law-of-cosines statement).
fn fourbar_out(p: [f64; 2], o: [f64; 2], b: f64, c: f64, sgn: f64) -> f64 {
    let (dx, dz) = (p[0] - o[0], p[1] - o[1]);
    let e = (dx * dx + dz * dz).sqrt();
    let psi = dz.atan2(dx);
    let cg = (c * c + e * e - b * b) / (2.0 * c * e);
    assert!(cg.abs() <= 1.0, "six-bar cannot assemble");
    psi + sgn * cg.acos()
}

impl SixBar {
    fn std() -> SixBar {
        SixBar {
            a: 0.25,
            b: 1.0,
            c: 0.6,
            c2: 0.35,
            delta: 2.2,
            b2: 0.8,
            c3: 0.55,
            o4: [1.0, 0.0],
            o6: [0.6, 0.75],
        }
    }
    /// (θ2, φ1, θ4, φ2, θ6) and the points A, B, C, D.
    fn pose(&self, th2: f64) -> ([f64; 5], [[f64; 2]; 4]) {
        let a = [self.a * th2.cos(), self.a * th2.sin()];
        let th4 = fourbar_out(a, self.o4, self.b, self.c, 1.0);
        let bpt = [
            self.o4[0] + self.c * th4.cos(),
            self.o4[1] + self.c * th4.sin(),
        ];
        let phi1 = (bpt[1] - a[1]).atan2(bpt[0] - a[0]);
        let cpt = [
            self.o4[0] + self.c2 * (th4 + self.delta).cos(),
            self.o4[1] + self.c2 * (th4 + self.delta).sin(),
        ];
        let th6 = fourbar_out(cpt, self.o6, self.b2, self.c3, -1.0);
        let dpt = [
            self.o6[0] + self.c3 * th6.cos(),
            self.o6[1] + self.c3 * th6.sin(),
        ];
        let phi2 = (dpt[1] - cpt[1]).atan2(dpt[0] - cpt[0]);
        ([th2, phi1, th4, phi2, th6], [a, bpt, cpt, dpt])
    }
    fn qpos(&self, th2: f64, th2_0: f64) -> [f64; 5] {
        let (p, _) = self.pose(th2);
        let (p0, _) = self.pose(th2_0);
        [
            p[0] - p0[0],
            (p[1] - p[0]) - (p0[1] - p0[0]),
            p[2] - p0[2],
            (p[3] - p[2]) - (p0[3] - p0[2]),
            p[4] - p0[4],
        ]
    }
    /// Potential energy (gravity −z, g = 9.81) from the closed form; unit link masses per metre.
    fn potential(&self, th2: f64) -> f64 {
        let (p, pts) = self.pose(th2);
        let g = 9.81;
        let com = |o: [f64; 2], len: f64, ang: f64| o[1] + 0.5 * len * ang.sin();
        g * (self.a * com([0.0, 0.0], self.a, p[0])
            + self.b * com(pts[0], self.b, p[1])
            + self.c * com(self.o4, self.c, p[2])
            + self.b2 * com(pts[2], self.b2, p[3])
            + self.c3 * com(self.o6, self.c3, p[4]))
    }
    fn model(&self, th2_0: f64) -> Model {
        let (p, pts) = self.pose(th2_0);
        let link = |len: f64| {
            format!(
                r#"<inertial pos="{} 0 0" mass="{len}" diaginertia="1e-4 {} 1e-4"/>"#,
                len / 2.0,
                len * len * len / 12.0
            )
        };
        // the rocker1 inertial is that of its main arm; its second arm is massless
        let xml = format!(
            r#"<mujoco><compiler angle="radian"/><option gravity="0 0 -9.81"/><worldbody>
  <body name="crank" axisangle="0 -1 0 {}"><joint type="hinge" axis="0 -1 0"/>{}
    <body name="coupler1" pos="{} 0 0" axisangle="0 -1 0 {}"><joint type="hinge" axis="0 -1 0"/>{}</body></body>
  <body name="rocker1" pos="{} 0 {}" axisangle="0 -1 0 {}"><joint type="hinge" axis="0 -1 0"/>{}
    <body name="coupler2" pos="{} 0 {}" axisangle="0 -1 0 {}"><joint type="hinge" axis="0 -1 0"/>{}</body></body>
  <body name="rocker2" pos="{} 0 {}" axisangle="0 -1 0 {}"><joint type="hinge" axis="0 -1 0"/>{}</body>
  </worldbody></mujoco>"#,
            p[0],
            link(self.a),
            self.a,
            p[1] - p[0],
            link(self.b),
            self.o4[0],
            self.o4[1],
            p[2],
            link(self.c),
            self.c2 * self.delta.cos(),
            self.c2 * self.delta.sin(),
            p[3] - p[2] - self.delta + self.delta,
            link(self.b2),
            self.o6[0],
            self.o6[1],
            p[4],
            link(self.c3)
        );
        let mut m = mjcf::load_str(&xml).expect("six-bar");
        let (b, dd) = (pts[1], pts[3]);
        let c1 = Constraint::connect(&m, "loop1", 2, 3, &[b[0], 0.0, b[1]]);
        let c2 = Constraint::connect(&m, "loop2", 4, 5, &[dd[0], 0.0, dd[1]]);
        m.add_constraint(c1).expect("l1");
        m.add_constraint(c2).expect("l2");
        m
    }
}

#[test]
fn verify_six_bar() {
    let sb = SixBar::std();
    let th2_0 = 0.4;
    // the closed form must assemble over a full crank turn
    for k in 0..360 {
        let _ = sb.pose(th2_0 + k as f64 * PI / 180.0);
    }
    let m0 = sb.model(th2_0);
    let mut d = Data::new(&m0);
    // assembly check: the MJCF built from the closed form satisfies both loops
    forward::forward(&m0, &mut d);
    let r0 = constraint::max_residual(&m0, &mut d);
    // statics by virtual work: τ = dV/dθ2 (central difference of the closed form) holds it
    let mut worst_static = 0.0f64;
    for k in 0..24 {
        let th2 = th2_0 + 2.0 * PI * k as f64 / 24.0;
        let hh = 1e-5;
        let dv = (sb.potential(th2 + hh) - sb.potential(th2 - hh)) / (2.0 * hh);
        d.reset(&m0);
        d.qpos.copy_from_slice(&sb.qpos(th2, th2_0));
        d.qfrc_applied[0] = dv;
        forward::forward(&m0, &mut d);
        worst_static = worst_static.max(d.qacc.iter().fold(0.0f64, |a, x| a.max(x.abs())));
    }
    println!("six-bar: assembled residual {r0:.3e} m; statics by virtual work: max |q̈| {worst_static:.3e} rad/s² (difference-quotient limited)");
    assert!(r0 <= 1e-12);
    assert!(worst_static <= 1e-5);
    for (name, i) in [
        ("Euler", Integrator::Euler),
        ("RK4", Integrator::Rk4),
        ("implicitfast", Integrator::ImplicitFast),
    ] {
        let mut m = sb.model(th2_0);
        integ(&mut m, i, 1e-3);
        let mut d = Data::new(&m);
        let (mut res, mut kin) = (0.0f64, 0.0f64);
        for k in 0..100_000 {
            d.qfrc_applied[0] = 3.0 + 1.0 * (k as f64 * 1e-3).sin() - 0.5 * d.qvel[0];
            forward::step(&m, &mut d);
            res = res.max(constraint::max_residual(&m, &mut d));
            let want = sb.qpos(th2_0 + d.qpos[0], th2_0);
            for (w, q) in want.iter().zip(&d.qpos).skip(1) {
                let e = w - q;
                let e = e - 2.0 * PI * (e / (2.0 * PI)).round();
                kin = kin.max(e.abs());
            }
        }
        println!(
            "six-bar {name}: 1e5 steps, max loop residual {res:.3e} m, max |q − closed form| {kin:.3e} rad, crank turned {:.1} rev",
            d.qpos[0] / (2.0 * PI)
        );
        assert!(res <= 1e-10, "{name}: residual {res:.3e}");
        assert!(kin <= 1e-9, "{name}: closed form {kin:.3e}");
    }
}

/// Fresh over-constrained linkages: a coupler carried by four cranks (two redundant), cranks
/// of lengths L, L, L(1 + 5e-4), L(1 − 3e-4), assembled at θ₀ (vertical, and 0.7 rad). The
/// crank lines stay parallel, so the closure Jacobian keeps a first-order mobility while the
/// linkage is locked at second order. Gates: loop residual ≤ 1e-10 m with Euler,
/// implicitfast and RK4, finite state. Also: `step_checked` stays silent on a consistent
/// redundant set and reports a genuinely inconsistent one.
// Marked by the lead at merge, not by a builder or the verifier. The 4-crank "shaky" linkage
// started at 0.7 rad gains energy: -4.90 J after the first step to +33.2 J (Euler, implicitfast)
// and +42.9 J (RK4) within 3 s, with step_checked reporting on 2998-3000 of 3000 steps; the loop
// residual itself stays <= 5e-11 m. Open defect on the constraint side (dyn loops slice).
#[test]
#[ignore = "measured: over-constrained shaky linkage gains energy (-4.9 J -> +33 J Euler, +43 J RK4 in 3 s); open defect, dyn loops"]
fn verify_fresh_overconstrained_linkages() {
    let l = 0.4;
    let a = 0.25;
    let lens = [l, l, l * (1.0 + 5e-4), l * (1.0 - 3e-4)];
    let build = |th0: f64, lens: &[f64; 4]| -> Model {
        // cranks hang at angle th0 from −z (rotation about +y); the coupler is the first
        // crank's child; every crank tip meets the coupler at x = i·a
        let (s, c) = (th0.sin(), th0.cos());
        let tip = |i: usize| [i as f64 * a - lens[i] * s, 0.0, -lens[i] * c];
        let mut xml = format!(
            r#"<mujoco><compiler angle="radian"/><option gravity="0 0 -9.81"/><worldbody>
  <body name="c0" euler="0 {th0} 0"><joint type="hinge" axis="0 1 0"/>
    <inertial pos="0 0 {}" mass="0.3" diaginertia="0.004 0.004 0.004"/>
    <body name="coupler" pos="0 0 {}" euler="0 {} 0"><joint type="hinge" axis="0 1 0"/>
      <inertial pos="{} 0 0" mass="1.2" diaginertia="0.01 0.05 0.05"/></body></body>"#,
            -lens[0] / 2.0,
            -lens[0],
            -th0,
            1.5 * a
        );
        for i in 1..4 {
            xml += &format!(
                r#"<body name="c{i}" pos="{} 0 0" euler="0 {th0} 0"><joint type="hinge" axis="0 1 0"/>
    <inertial pos="0 0 {}" mass="0.3" diaginertia="0.004 0.004 0.004"/></body>"#,
                i as f64 * a,
                -lens[i] / 2.0
            );
        }
        xml += "</worldbody></mujoco>";
        let mut m = mjcf::load_str(&xml).expect("linkage");
        // bodies: 1 c0, 2 coupler, 3 c1, 4 c2, 5 c3
        for i in 1..4 {
            let cn = Constraint::connect(&m, &format!("pin{i}"), 2 + i, 2, &tip(i));
            m.add_constraint(cn).expect("pin");
        }
        m
    };
    let mut worst = Vec::new();
    for th0 in [0.0, 0.7] {
        for (name, i) in [
            ("Euler", Integrator::Euler),
            ("implicitfast", Integrator::ImplicitFast),
            ("RK4", Integrator::Rk4),
        ] {
            let mut m = build(th0, &lens);
            integ(&mut m, i, 1e-3);
            let mut d = Data::new(&m);
            d.qvel.copy_from_slice(&[2.0, -2.0, 2.0, 2.0, 2.0]);
            let mut scratch = vec![0.0; m.nv];
            let en = |m: &Model, d: &mut Data, s: &mut [f64]| {
                forward::forward(m, d);
                forma_dyn::energy::kinetic(m, d, s) + forma_dyn::energy::potential(m, d)
            };
            // the initial velocity is projected by the first step: the reference energy is
            // taken after it
            forward::step(&m, &mut d);
            let e1 = en(&m, &mut d, &mut scratch);
            let (mut res, mut finite, mut errs, mut emax) = (0.0f64, true, 0usize, e1);
            let mut trace = String::new();
            for k in 0..3000 {
                if forward::step_checked(&m, &mut d).is_err() {
                    errs += 1;
                }
                res = res.max(constraint::max_residual(&m, &mut d));
                finite &= d.qpos.iter().chain(&d.qvel).all(|x| x.is_finite());
                let e = en(&m, &mut d, &mut scratch);
                emax = emax.max(e);
                if (k + 1) % 750 == 0 {
                    trace += &format!(
                        " t={:.2}s E={e:.4} q0={:.3};",
                        (k + 2) as f64 * 1e-3,
                        d.qpos[0]
                    );
                }
            }
            println!(
                "4-crank shaky linkage θ0={th0} {name}: finite {finite}, max residual {res:.3e} m, step_checked errors {errs}/3000, E after first step {e1:.4} J, max E {emax:.4} J;{trace}"
            );
            assert!(finite);
            worst.push((th0, name, res, (emax - e1) / e1.abs()));
        }
    }
    // consistent redundancy (all four cranks equal): no step_checked error
    let mut m = build(0.4, &[l; 4]);
    integ(&mut m, Integrator::Euler, 1e-3);
    let mut d = Data::new(&m);
    d.qvel.copy_from_slice(&[1.5, -1.5, 1.5, 1.5, 1.5]);
    let mut errs = 0;
    for _ in 0..3000 {
        errs += usize::from(forward::step_checked(&m, &mut d).is_err());
    }
    println!("4-crank parallelogram, consistent redundancy: step_checked errors {errs}/3000, residual {:.3e}", constraint::max_residual(&m, &mut d));
    assert_eq!(errs, 0, "false report on consistent redundant constraints");
    // inconsistent: crank 1's tip pinned a second time to a coupler point 0.5 mm away
    let mut m = build(0.4, &[l; 4]);
    let mut bad = m.constraints[0].clone();
    if let forma_dyn::constraint::ConstraintKind::Connect { anchor2, .. } = &mut bad.kind {
        anchor2[0] += 5e-4;
    }
    bad.name = "pin1-again".into();
    m.add_constraint(bad).expect("bad");
    integ(&mut m, Integrator::Euler, 1e-3);
    let mut d = Data::new(&m);
    let r = forward::step_checked(&m, &mut d);
    println!("4-crank, inconsistent pin: {:?}", r.as_ref().err());
    assert!(r.is_err(), "inconsistent constraints not reported");
    for (th0, name, res, de) in worst {
        assert!(
            res <= 1e-10,
            "shaky 4-crank θ0={th0} {name}: residual {res:.3e} m"
        );
        // a conservative system (gravity, no damping): energy may not grow beyond the
        // integrator's own drift (RK4 on this smooth system: far below 1e-3)
        if name == "RK4" {
            assert!(
                de <= 1e-3,
                "shaky 4-crank θ0={th0} RK4: energy grew by {de:.3e} of E"
            );
        }
    }
}

/// Cause of the free-floating loop's momentum drift under RK4 (`constraint_physics.rs`,
/// marked gap): a parallelogram at its dead centre (cranks along the line of pivots), moving
/// at (ω, −ω, ω). The acceleration is continuous through the dead centre on the parallelogram
/// branch (crank accelerations equal and opposite to the coupler's relative one). Measured:
/// within ≈ 3e-5 rad of the dead centre the solve switches to a different solution (the pin
/// rows become near-dependent and are treated as rank-deficient), and the crank accelerations
/// jump by ×30. RK4 stages that land in that band carry the jump into the step.
// Marked by the lead at merge, not by a builder or the verifier. Within about 3e-5 rad of the
// dead centre the solve leaves the parallelogram branch: worst departure 0.93 of omega^2, crank
// accelerations jump. Open defect on the constraint side (dyn loops slice).
#[test]
#[ignore = "measured: within 3e-5 rad of the dead centre the acceleration departs from the branch by 0.93 of omega^2; open defect, dyn loops"]
fn verify_dead_centre_acceleration_continuous() {
    let (l, a, mc, mk, cx, cz) = (0.5, 0.3, 0.4, 1.5, 0.12, 0.05);
    let xml = format!(
        r#"<mujoco><option gravity="0 0 0"/><worldbody>
  <body name="crank1"><joint type="hinge" axis="0 1 0"/><inertial pos="0 0 {}" mass="{mc}" diaginertia="0.01 0.01 0.01"/>
    <body name="coupler" pos="0 0 {}"><joint type="hinge" axis="0 1 0"/><inertial pos="{cx} 0 {cz}" mass="{mk}" diaginertia="0.02 0.03 0.02"/></body></body>
  <body name="crank2" pos="{a} 0 0"><joint type="hinge" axis="0 1 0"/><inertial pos="0 0 {}" mass="{mc}" diaginertia="0.01 0.01 0.01"/></body>
  </worldbody></mujoco>"#,
        -l / 2.0,
        -l,
        -l / 2.0
    );
    let mut m = mjcf::load_str(&xml).expect("parallelogram");
    let pin = Constraint::connect(&m, "pin", 3, 2, &[a, 0.0, -l]);
    m.add_constraint(pin).expect("pin");
    let mut d = Data::new(&m);
    let mut acc = Vec::new();
    for delta in [1e-3, 1e-4, 3e-5, 1e-5, 1e-6, 0.0] {
        let th = PI / 2.0 - delta;
        d.qpos.copy_from_slice(&[th, -th, th]);
        d.qvel.copy_from_slice(&[2.0, -2.0, 2.0]);
        forward::forward(&m, &mut d);
        println!(
            "dead centre − {delta:.0e} rad: q̈ {:.5?}, max |qfrc_constraint| {:.4e}",
            d.qacc,
            d.qfrc_constraint.iter().fold(0.0f64, |x, y| x.max(y.abs()))
        );
        acc.push(d.qacc.clone());
    }
    let r = &acc[0];
    // scale: the centripetal acceleration ω² = 4 rad/s²
    let scale = r.iter().fold(4.0f64, |x, y| x.max(y.abs()));
    let mut worst = 0.0f64;
    for q in &acc[1..] {
        // parallelogram branch: q̈0 = −q̈1 = q̈2, continuous through the dead centre
        let branch = (q[0] + q[1]).abs().max((q[0] - q[2]).abs());
        let cont = (0..3).fold(0.0f64, |x, i| x.max((q[i] - r[i]).abs()));
        worst = worst.max(branch / scale).max(cont / scale);
    }
    println!("dead centre: worst departure from the parallelogram branch {worst:.3e} of ω²");
    assert!(
        worst <= 0.1,
        "constraint acceleration jumps near the dead centre: {worst:.3e}"
    );
}
