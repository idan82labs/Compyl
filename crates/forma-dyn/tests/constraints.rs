//! S3: holonomic constraints (R18 suite tests 26–29), limits, and determinism.

use forma_dyn::constraint::{Constraint, Coupling, RowSrc};
use forma_dyn::fixtures::{self, FourBar, SliderCrank};
use forma_dyn::{constraint, forward, mjcf, Data, Model};

fn maxabs(v: &[f64]) -> f64 {
    v.iter().fold(0.0f64, |a, x| a.max(x.abs()))
}

#[test]
fn t26_four_bar_under_load() {
    let fb = FourBar::standard();
    let m = fb.model("Euler", 1e-3, 9.81).unwrap();
    let mut d = Data::new(&m);
    // (1) statics: crank torque dV/dφ1 holds the loaded linkage at rest
    let mut worst_static = 0.0f64;
    for k in 0..24 {
        let phi1 = 2.0 * std::f64::consts::PI * k as f64 / 24.0;
        d.qpos.copy_from_slice(&fb.qpos(phi1));
        d.qvel.fill(0.0);
        d.qfrc_applied.fill(0.0);
        d.qfrc_applied[0] = fb.dpotential(phi1, 9.81);
        forward::forward(&m, &mut d);
        worst_static = worst_static.max(maxabs(&d.qacc));
    }
    // (2) driven motion: loop residual and closed-form kinematics over 10⁵ steps
    d.reset(&m);
    let (mut res, mut kin) = (0.0f64, 0.0f64);
    for k in 0..100_000 {
        d.qfrc_applied[0] = 0.4 + 0.3 * (k as f64 * 1e-3).sin();
        forward::step(&m, &mut d);
        res = res.max(constraint::max_residual(&m, &mut d));
        let q = fb.qpos(fb.phi1_0 + d.qpos[0]);
        kin = kin
            .max((q[1] - d.qpos[1]).abs())
            .max((q[2] - d.qpos[2]).abs());
    }
    println!(
        "t26 four-bar: static |q̈| with dV/dφ1 torque {worst_static:.3e} rad/s²; 10⁵ steps driven: loop residual {res:.3e} m, closed-form joint error {kin:.3e} rad, crank turned {:.1} rev",
        d.qpos[0] / (2.0 * std::f64::consts::PI)
    );
    assert!(worst_static <= 1e-9);
    assert!(res <= 1e-10 && kin <= 1e-9);
}

#[test]
fn t26_slider_crank_under_load() {
    let sc = SliderCrank::standard();
    let m = sc.model("Euler", 1e-3, 0.0).unwrap();
    let mut d = Data::new(&m);
    // statics: a force F on the slider is balanced by crank torque τ = −F dx/dφ
    let f = -15.0;
    let mut worst_static = 0.0f64;
    let x0 = sc.slider_x(sc.phi0);
    for k in 1..20 {
        let phi = sc.phi0 + 0.3 * k as f64;
        // place the mechanism: crank, rod (relative), slider from closed form
        let (bx, bs) = (sc.r * phi.cos(), sc.r * phi.sin());
        let x = sc.slider_x(phi);
        let rod = (-bs).atan2(x - bx);
        let (bx0, bs0) = (sc.r * sc.phi0.cos(), sc.r * sc.phi0.sin());
        let rod0 = (-bs0).atan2(x0 - bx0);
        d.qpos
            .copy_from_slice(&[phi - sc.phi0, (rod - phi) - (rod0 - sc.phi0), x - x0]);
        d.qvel.fill(0.0);
        d.qfrc_applied
            .copy_from_slice(&[-f * sc.dx_dphi(phi), 0.0, f]);
        forward::forward(&m, &mut d);
        worst_static = worst_static.max(maxabs(&d.qacc));
    }
    d.reset(&m);
    let (mut res, mut kin) = (0.0f64, 0.0f64);
    for _ in 0..100_000 {
        d.qfrc_applied[0] = 0.5;
        d.qfrc_applied[2] = -2.0 * d.qvel[2]; // viscous load on the slider
        forward::step(&m, &mut d);
        res = res.max(constraint::max_residual(&m, &mut d));
        kin = kin.max((sc.slider_x(sc.phi0 + d.qpos[0]) - x0 - d.qpos[2]).abs());
    }
    println!(
        "t26 slider-crank: static |q̈| {worst_static:.3e}; 10⁵ steps driven against a viscous load: loop residual {res:.3e} m, slider vs closed form {kin:.3e} m"
    );
    assert!(worst_static <= 1e-9);
    assert!(res <= 1e-10 && kin <= 1e-10);
}

fn coupled_acc(a_slide: bool, law: Coupling, ia: f64, ib: f64, ratio: f64) -> (f64, f64) {
    let mut m = fixtures::pair_model(a_slide, ia, ib, "Euler", 1e-3).expect("pair model");
    m.add_constraint(Constraint::coupling("c", 0, Some(1), law))
        .expect("coupling");
    let mut d = Data::new(&m);
    let tau = 2.5;
    d.qfrc_applied[1] = tau;
    forward::forward(&m, &mut d);
    // θ_a = k θ_b ⇒ θ̈_b = τ / (I_b + k² I_a)
    let exact = tau / (ib + ratio * ratio * ia);
    let e = (d.qacc[1] - exact).abs() / exact;
    let e2 = (d.qacc[0] - ratio * exact).abs() / (ratio * exact).abs();
    (e.max(e2), d.con.force[0])
}

#[test]
fn t27_gear_rack_belt_screw() {
    let (ia, ib) = (0.02, 0.05);
    let (eg, _) = coupled_acc(false, Coupling::Gear { ratio: -2.5 }, ia, ib, -2.5);
    let (er, _) = coupled_acc(true, Coupling::Rack { radius: 0.04 }, 3.0, ib, 0.04);
    let (eb, _) = coupled_acc(
        false,
        Coupling::Belt {
            r_a: 0.05,
            r_b: 0.12,
        },
        ia,
        ib,
        0.12 / 0.05,
    );
    let lead = 0.005;
    let (es, _) = coupled_acc(
        true,
        Coupling::Screw { lead },
        8.0,
        ib,
        lead / (2.0 * std::f64::consts::PI),
    );
    println!("t27 coupled accelerations vs closed form: gear {eg:.3e}, rack {er:.3e}, belt {eb:.3e}, screw {es:.3e}");
    assert!(eg <= 1e-12 && er <= 1e-12 && eb <= 1e-12 && es <= 1e-12);

    // phase of a loaded gear pair after 100 revolutions (10⁴ in the gate harness)
    let mut m = fixtures::pair_model(false, ia, ib, "Euler", 1e-3).unwrap();
    let k = -2.5;
    m.add_constraint(Constraint::coupling(
        "gear",
        0,
        Some(1),
        Coupling::Gear { ratio: k },
    ))
    .unwrap();
    let mut d = Data::new(&m);
    d.qvel[1] = 2.0 * std::f64::consts::PI * 4.0;
    d.qvel[0] = k * d.qvel[1];
    let mut phase = 0.0f64;
    while d.qpos[1] < 2.0 * std::f64::consts::PI * 100.0 {
        d.qfrc_applied[1] = 0.3 + 0.2 * d.time.sin();
        d.qfrc_applied[0] = -0.05 * d.qvel[0];
        forward::step(&m, &mut d);
        phase = phase.max((d.qpos[0] - k * d.qpos[1]).abs());
    }
    println!("t27 gear pair, 100 rev under load: max phase |θa − kθb| {phase:.3e} rad");
    assert!(phase <= 1e-9);
}

#[test]
fn t28_cam_with_follower() {
    let table = fixtures::cam_table(0.02, 72).unwrap();
    let (icam, mf) = (0.01, 0.5);
    let m = fixtures::cam_model(table.clone(), icam, mf, "Euler", 1e-3).unwrap();
    let mut d = Data::new(&m);
    // reduced dynamics (I + m f'²) θ̈ + m f' f'' θ̇² = τ − m g f'
    let mut worst = 0.0f64;
    for s in 0..50 {
        let th = 0.37 * s as f64;
        let (f, fp, fpp) = table.eval(th);
        let w = 3.0 * (s as f64 * 0.7).cos();
        d.qpos.copy_from_slice(&[th, f]);
        d.qvel.copy_from_slice(&[w, fp * w]);
        d.qfrc_applied.copy_from_slice(&[0.2, 0.0]);
        forward::forward(&m, &mut d);
        let exact = (0.2 - mf * 9.81 * fp - mf * fp * fpp * w * w) / (icam + mf * fp * fp);
        worst = worst.max((d.qacc[0] - exact).abs() / exact.abs().max(1.0));
    }
    // run: lift vs table and follower force sign
    d.reset(&m);
    d.qvel[0] = 6.0;
    let (mut lift, mut fmin) = (0.0f64, f64::INFINITY);
    for _ in 0..20_000 {
        forward::step(&m, &mut d);
        let (f, _, _) = table.eval(d.qpos[0]);
        lift = lift.max((d.qpos[1] - f).abs());
        // the row's multiplier is the force pushing the follower along +z
        fmin = fmin.min(d.con.force[0]);
    }
    println!(
        "t28 cam: reduced-dynamics q̈ rel err {worst:.3e}; 20 s run lift error {lift:.3e} m; min follower force {fmin:.3} N ({} for a gravity-closed follower)",
        if fmin >= 0.0 { "stays in contact" } else { "would lift off" }
    );
    assert!(worst <= 1e-10 && lift <= 1e-9);
}

#[test]
fn t29_hooke_joint() {
    let beta = 0.5f64;
    let m = fixtures::hooke_model(beta, "Euler", 1e-3).unwrap();
    let mut d = Data::new(&m);
    let (mut eang, mut erat, mut res) = (0.0f64, 0.0f64, 0.0f64);
    for _ in 0..20_000 {
        d.qfrc_applied[0] = 0.05;
        d.qfrc_applied[2] = -0.01 * d.qvel[2];
        forward::step(&m, &mut d);
        let (t1, t2) = (d.qpos[0], d.qpos[2]);
        eang = eang.max((fixtures::hooke_output(beta, t1) - t2).abs());
        let w1 = d.qvel[0];
        if w1.abs() > 1.0 {
            let ratio = beta.cos() / (1.0 - beta.sin().powi(2) * t1.sin().powi(2));
            erat = erat.max((d.qvel[2] / w1 - ratio).abs() / ratio);
        }
        res = res.max(constraint::max_residual(&m, &mut d));
    }
    println!(
        "t29 Hooke β = {beta}: output angle vs tan θ2 = cos β tan θ1: {eang:.3e} rad; ω2/ω1 vs cos β/(1 − sin²β sin²θ1): {erat:.3e}; residual {res:.3e}; input turned {:.1} rev",
        d.qpos[0] / (2.0 * std::f64::consts::PI)
    );
    assert!(eang <= 1e-9 && erat <= 1e-9);
}

#[test]
fn joint_limits_stop_and_hold() {
    let xml = r#"<mujoco><compiler angle="radian"/><option timestep="0.001" gravity="0 0 -9.81"/>
      <worldbody><body name="p"><joint name="h" type="hinge" axis="0 1 0" range="-0.5 0.5"/>
      <inertial pos="0.3 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody></mujoco>"#;
    let m = mjcf::load_str(xml).unwrap();
    let mut d = Data::new(&m);
    // gravity swings the bar (+y hinge, COM on +x) towards positive angles
    let mut over = 0.0f64;
    for _ in 0..3000 {
        forward::step(&m, &mut d);
        over = over.max(d.qpos[0] - 0.5);
    }
    let at = (d.qpos[0] - 0.5).abs();
    let hold = d
        .con
        .rows
        .iter()
        .position(|r| r.src == RowSrc::JointUpper(0))
        .map(|i| d.con.force[i]);
    // holding torque = m g L cos(0.5)
    let exact = 1.0 * 9.81 * 0.3 * 0.5f64.cos();
    println!("limits: max overshoot {over:.3e} rad, rest offset {at:.3e}, holding torque {hold:?} (statics {exact:.12})");
    assert!(over <= 1e-12 && at <= 1e-12);
    let h = hold.expect("upper limit row active at rest");
    assert!((h - exact).abs() <= 1e-9 * exact);
}

fn fnv1a(bytes: &[u8], mut h: u64) -> u64 {
    for b in bytes {
        h ^= u64::from(*b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

fn trajectory_hash() -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    let fb = FourBar::standard();
    for integ in ["Euler", "RK4", "implicitfast"] {
        let m: Model = fb.model(integ, 1e-3, 9.81).expect("four-bar");
        let mut d = Data::new(&m);
        for k in 0..2000 {
            d.qfrc_applied[0] = 0.4 * (k as f64 * 0.01).sin();
            forward::step(&m, &mut d);
        }
        h = fnv1a(&d.state_bytes(), h);
    }
    let m = fixtures::hooke_model(0.4, "RK4", 1e-3).expect("hooke");
    let mut d = Data::new(&m);
    for _ in 0..2000 {
        d.qfrc_applied[0] = 0.03;
        forward::step(&m, &mut d);
    }
    fnv1a(&d.state_bytes(), h)
}

/// Bitwise determinism: the same hash in every run and in debug and release builds (the
/// constant is checked by `cargo test` in both profiles).
#[test]
fn determinism_hash() {
    let a = trajectory_hash();
    let b = trajectory_hash();
    println!("determinism: state hash {a:#018x}");
    assert_eq!(a, b);
    assert_eq!(
        a, EXPECTED_HASH,
        "state hash differs from the recorded value"
    );
}

const EXPECTED_HASH: u64 = 0xce0d_7e58_4b40_17ed;
