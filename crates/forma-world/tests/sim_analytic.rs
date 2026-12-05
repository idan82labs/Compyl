//! T1 evidence: the analytic validation suite of R4 §3 (tolerances from its table).
//!
//! Every experiment prints a `VALIDATION | …` row with measured, analytic and tolerance.
//! Run with `cargo test -p forma-world --test sim_analytic -- --nocapture` to see them.
//! Profile for all experiments: `accurate` (dt 1/240, 4 substeps, h = 1/960) unless stated;
//! sleeping is disabled where a slow body must not be frozen by the engine.

mod sim_common;

use std::f64::consts::PI;

use forma_world::math::{up_of, Pose, Quat, V3};
use forma_world::sim::engine::{Engine, SimProfile};
use forma_world::sim::queries::{drop, settle, vec_angle, SettleOptions, Verdict};
use forma_world::sim::run::{simulate, InitialVelocity, SimOptions};
use forma_world::types::{Trajectory, World};
use rapier3d_f64::prelude::{RevoluteJointBuilder, RigidBodyBuilder};
use sim_common::{
    bowl_mesh, dyn_box, dyn_sphere, fixed_box, fixed_mesh, g_earth, incline, kin_box, mesh_volume,
    perp, row, world, G,
};

fn accurate_ns() -> SimProfile {
    SimProfile::accurate().without_sleep()
}

fn engine(w: &World, p: &SimProfile) -> Engine {
    Engine::new(w, p).expect("engine builds")
}

fn run_for(e: &mut Engine, seconds: f64) {
    let n = (seconds / e.profile().dt).round() as usize;
    for _ in 0..n {
        e.step(&[]);
    }
}

// ------------------------------------------------------------------ 1. free fall

fn free_fall_case(label: &str, g: V3) -> bool {
    let p0 = V3::new(0.3, -0.2, 100.0);
    let w = world(
        g,
        vec![dyn_sphere(
            "ball",
            0.1,
            1.0,
            Pose::from_translation(p0),
            0.5,
            0.0,
        )],
    );
    let prof = accurate_ns();
    let opts = SimOptions {
        duration: 1.0,
        fps: 240.0,
        profile: prof.clone(),
        ..SimOptions::default()
    };
    let traj = simulate(&w, &opts).expect("simulate");
    let p1 = traj.frames.last().expect("frames")[0].translation;
    let gn = g.length();
    let ghat = g / gn;
    let fell = (p1 - p0).dot(ghat);
    let lateral = ((p1 - p0) - ghat * fell).length();
    let t = 1.0;
    let analytic = 0.5 * gn * t * t;
    let err = fell - analytic;
    let bias = gn * t * prof.h() / 2.0;
    let ok_bias = (err - bias).abs() < 1e-9;
    let ok_abs = err.abs() <= 2.1e-2;
    let ok_lat = lateral < 1e-9;
    row(
        &format!("free fall {label}: err - g t h/2 (m)"),
        err - bias,
        0.0,
        "< 1e-9",
        ok_bias,
    );
    row(
        &format!("free fall {label}: |err| at 1 s (m)"),
        err,
        0.0,
        "<= 2.1e-2",
        ok_abs,
    );
    row(
        &format!("free fall {label}: drift across g (m)"),
        lateral,
        0.0,
        "< 1e-9",
        ok_lat,
    );
    ok_bias && ok_abs && ok_lat
}

#[test]
fn free_fall_matches_symplectic_bias_exactly() {
    assert!(free_fall_case("earth -Z", g_earth()));
}

// ------------------------------------------------------------------ 2. projectile

#[test]
fn projectile_range_apex_and_flight_time() {
    let (v, alpha) = (10.0, 40f64.to_radians());
    let w = world(
        g_earth(),
        vec![dyn_sphere("ball", 0.05, 1.0, Pose::IDENTITY, 0.5, 0.0)],
    );
    let opts = SimOptions {
        duration: 2.0,
        fps: 240.0, // = step rate: frames are exact engine states
        profile: accurate_ns(),
        initial: vec![InitialVelocity {
            body: "ball".into(),
            linvel: V3::new(v * alpha.cos(), 0.0, v * alpha.sin()),
            angvel: V3::ZERO,
        }],
        ..SimOptions::default()
    };
    let traj = simulate(&w, &opts).expect("simulate");
    let zs: Vec<V3> = traj.frames.iter().map(|f| f[0].translation).collect();
    let apex = zs.iter().map(|p| p.z).fold(f64::MIN, f64::max);
    let mut tof = f64::NAN;
    let mut range = f64::NAN;
    for k in 1..zs.len() {
        if zs[k - 1].z > 0.0 && zs[k].z <= 0.0 && k > 10 {
            let a = zs[k - 1].z / (zs[k - 1].z - zs[k].z);
            tof = (k as f64 - 1.0 + a) / traj.fps;
            range = zs[k - 1].x + a * (zs[k].x - zs[k - 1].x);
            break;
        }
    }
    let an_r = v * v * (2.0 * alpha).sin() / G;
    let an_h = v * v * alpha.sin().powi(2) / (2.0 * G);
    let an_t = 2.0 * v * alpha.sin() / G;
    let mut ok = true;
    for (name, m, a) in [
        ("projectile range (m)", range, an_r),
        ("projectile apex (m)", apex, an_h),
        ("projectile time of flight (s)", tof, an_t),
    ] {
        let rel = ((m - a) / a).abs();
        let pass = rel <= 0.005;
        row(name, m, a, "<= 0.5 %", pass);
        ok &= pass;
    }
    assert!(ok);
}

// ------------------------------------------------------------------ 3/4. incline slide & stick

/// Box (1 m cube, 1 kg) on a fixed incline; returns (acceleration along downhill, displacement
/// over the 2 s measurement window). Contact establishes for 0.25 s first (R4 spike method).
fn incline_run(g: V3, theta: f64, mu: f64) -> (f64, f64) {
    let (q, n, down) = incline(g, theta);
    let plane = fixed_box(
        "plane",
        V3::new(40.0, 5.0, 0.5),
        Pose::from_parts(V3::ZERO, q),
        mu,
        0.0,
    );
    let p0 = n * 1.0;
    let b = dyn_box("box", V3::splat(0.5), 1.0, Pose::from_parts(p0, q), mu, 0.0);
    let mut e = engine(&world(g, vec![plane, b]), &accurate_ns());
    run_for(&mut e, 0.25);
    let s0 = (e.com_world(1) - p0).dot(down);
    let v0 = e.linvel(1).dot(down);
    let t = 2.0;
    run_for(&mut e, t);
    let s1 = (e.com_world(1) - p0).dot(down);
    (2.0 * ((s1 - s0) - v0 * t) / (t * t), s1 - s0)
}

fn incline_suite(label: &str, g: V3) -> bool {
    let theta = PI / 6.0;
    let gn = g.length();
    let mut ok = true;
    for k in [0.5, 0.9, 0.95, 0.98, 1.02, 1.05, 1.1] {
        let mu = k * theta.tan();
        let (a, disp) = incline_run(g, theta, mu);
        if k < 1.0 {
            let an = gn * (theta.sin() - mu * theta.cos());
            let pass = (a - an).abs() <= 0.01 && disp > 1e-3;
            row(
                &format!("incline {label} 30deg mu={k:.2}tan: slide accel (m/s^2)"),
                a,
                an,
                "<= 0.01 abs, must slide",
                pass,
            );
            ok &= pass;
        } else {
            let pass = disp.abs() < 1e-3;
            row(
                &format!("incline {label} 30deg mu={k:.2}tan: stick creep over 2 s (m)"),
                disp,
                0.0,
                "< 1e-3, must stick",
                pass,
            );
            ok &= pass;
        }
    }
    ok
}

#[test]
fn incline_slide_acceleration_and_stick_threshold() {
    assert!(incline_suite("earth", g_earth()));
}

// ------------------------------------------------------------------ 5. rolling sphere

fn rolling_case(label: &str, g: V3) -> bool {
    let theta = 20f64.to_radians();
    let (q, n, down) = incline(g, theta);
    let r = 0.25;
    let plane = fixed_box(
        "plane",
        V3::new(40.0, 5.0, 0.5),
        Pose::from_parts(V3::ZERO, q),
        0.8,
        0.0,
    );
    let p0 = n * (0.5 + r);
    let ball = dyn_sphere("ball", r, 2.0, Pose::from_translation(p0), 0.8, 0.0);
    let mut e = engine(&world(g, vec![plane, ball]), &accurate_ns());
    run_for(&mut e, 0.1);
    let s0 = (e.com_world(1) - p0).dot(down);
    let v0 = e.linvel(1).dot(down);
    let t = 2.0;
    run_for(&mut e, t);
    let s1 = (e.com_world(1) - p0).dot(down);
    let a = 2.0 * ((s1 - s0) - v0 * t) / (t * t);
    let an = 5.0 / 7.0 * g.length() * theta.sin();
    let pass = ((a - an) / an).abs() <= 0.01;
    row(
        &format!("rolling sphere {label} 20deg: accel (m/s^2)"),
        a,
        an,
        "<= 1 %",
        pass,
    );
    pass
}

#[test]
fn rolling_sphere_five_sevenths() {
    assert!(rolling_case("earth", g_earth()));
}

// ------------------------------------------------------------------ 6. restitution

#[test]
fn restitution_height_ratio_is_e_squared() {
    let (r, e_coef) = (0.1, 0.5);
    let ground = fixed_box(
        "ground",
        V3::new(50.0, 50.0, 0.5),
        Pose::from_translation(V3::new(0.0, 0.0, -0.5)),
        0.5,
        e_coef,
    );
    let ball = dyn_sphere(
        "ball",
        r,
        1.0,
        Pose::from_translation(V3::new(0.0, 0.0, 1.0 + r)),
        0.5,
        e_coef,
    );
    let mut eng = engine(&world(g_earth(), vec![ground, ball]), &accurate_ns());
    let mut peaks = Vec::new();
    let mut prev_vz = 0.0;
    let mut was_down = false;
    let mut cand: f64 = 0.0;
    let n = (4.0 / eng.profile().dt) as usize;
    for _ in 0..n {
        eng.step(&[]);
        let p = eng.com_world(1);
        let vz = eng.linvel(1).z;
        let h = p.z - r;
        if vz < 0.0 {
            was_down = true;
        }
        if vz > 0.0 {
            // Ballistic apex estimate from the current state (exact for free flight).
            cand = cand.max(h + vz * vz / (2.0 * G));
        }
        if was_down && prev_vz > 0.0 && vz <= 0.0 {
            peaks.push(cand.max(h));
            cand = 0.0;
        }
        prev_vz = vz;
    }
    assert!(peaks.len() >= 2, "need two bounces, got {peaks:?}");
    let r1 = peaks[0] / 1.0;
    let r2 = peaks[1] / peaks[0];
    let an = e_coef * e_coef;
    let p1 = (r1 - an).abs() <= 0.02;
    let p2 = (r2 - an).abs() <= 0.02;
    row("restitution e=0.5: h1/h0", r1, an, "+-0.02 abs", p1);
    row("restitution e=0.5: h2/h1", r2, an, "+-0.02 abs", p2);
    assert!(p1 && p2);
}

// ------------------------------------------------------------------ 7/8. pendulum (multibody)

/// Complete elliptic integral of the first kind by the arithmetic-geometric mean.
fn ellip_k(k: f64) -> f64 {
    let (mut a, mut b) = (1.0f64, (1.0 - k * k).sqrt());
    for _ in 0..60 {
        let an = 0.5 * (a + b);
        b = (a * b).sqrt();
        a = an;
    }
    PI / (2.0 * a)
}

/// Physical pendulum on a multibody revolute joint (damping zeroed), built on the engine.
/// Returns (period rel. error, energy drift as a fraction of the swing energy, amplitude ratio).
fn pendulum(theta0: f64) -> (f64, f64, f64) {
    let (l, r) = (1.0, 0.05);
    let m = 1000.0 * 4.0 / 3.0 * PI * r * r * r;
    let bob_pos = V3::new(l * libm::sin(theta0), 0.0, -l * libm::cos(theta0));
    let w = world(
        g_earth(),
        vec![dyn_sphere(
            "bob",
            r,
            m,
            Pose::from_translation(bob_pos),
            0.0,
            0.0,
        )],
    );
    let mut e = engine(&w, &accurate_ns());
    let bob = e.bodies()[0].handle;
    {
        let phys = e.physics_mut();
        let pivot = phys.insert_body(RigidBodyBuilder::fixed());
        let h = phys
            .insert_multibody_joint(
                pivot,
                bob,
                RevoluteJointBuilder::new(V3::Y)
                    .local_anchor1(V3::ZERO)
                    .local_anchor2(-bob_pos),
            )
            .expect("multibody joint");
        let (mb, _) = phys.multibody_joints.get_mut(h).expect("multibody");
        mb.damping_mut().fill(0.0);
    }
    let ip_over_m = 0.4 * r * r + l * l;
    let t0 = 2.0 * PI * (ip_over_m / (G * l)).sqrt();
    let t_an = t0 * (2.0 / PI) * ellip_k(libm::sin(theta0 / 2.0));
    let dt = e.profile().dt;
    let n = (10.0 * t_an / dt).round() as usize;
    let swing = m * G * l * (1.0 - libm::cos(theta0));
    let mut prev = theta0;
    let mut crossings = Vec::new();
    let (mut e_first, mut n_first, mut e_last, mut n_last) = (0.0, 0usize, 0.0, 0usize);
    let mut last_amp: f64 = 0.0;
    for i in 0..n {
        e.step(&[]);
        let p = e.com_world(0);
        let th = libm::atan2(p.x, -p.z);
        let t = (i + 1) as f64 * dt;
        if prev < 0.0 && th >= 0.0 {
            crossings.push(t - dt + (-prev / (th - prev)) * dt);
        }
        let en = e.energy(0);
        if t <= t_an {
            e_first += en;
            n_first += 1;
        }
        if t > 9.0 * t_an {
            e_last += en;
            n_last += 1;
            last_amp = last_amp.max(th.abs());
        }
        prev = th;
    }
    let per = (crossings[crossings.len() - 1] - crossings[0]) / (crossings.len() - 1) as f64;
    let drift = ((e_last / n_last as f64) - (e_first / n_first as f64)).abs() / swing;
    ((per - t_an) / t_an, drift, last_amp / theta0)
}

#[test]
fn pendulum_period_and_energy_multibody() {
    let mut ok = true;
    for deg in [10.0f64, 45.0, 90.0] {
        let (err, drift, amp) = pendulum(deg.to_radians());
        let p1 = err.abs() <= 1e-4;
        let p2 = drift <= 1e-3;
        row(
            &format!("pendulum {deg:.0}deg multibody: period rel. err"),
            err,
            0.0,
            "<= 1e-4",
            p1,
        );
        row(
            &format!("pendulum {deg:.0}deg multibody: energy drift / swing energy (10 T)"),
            drift,
            0.0,
            "<= 1e-3 (0.1 %)",
            p2,
        );
        println!("INFO | pendulum {deg:.0}deg amplitude ratio after 10 T = {amp:.6}");
        ok &= p1 && p2;
    }
    assert!(ok);
}

// ------------------------------------------------------------------ 10/11. tipping threshold

/// Box w = 0.2 (downhill) × 0.2 × h = 0.4 on a fixed incline with μ = 1.5 (no sliding below
/// 56°); returns the settle verdict.
fn tip_case(theta: f64, mu: f64) -> (Verdict, f64) {
    let g = g_earth();
    let (q, n, _) = incline(g, theta);
    let half = V3::new(0.1, 0.1, 0.2);
    let plane = fixed_box(
        "plane",
        V3::new(40.0, 5.0, 0.5),
        Pose::from_parts(V3::ZERO, q),
        mu,
        0.0,
    );
    let b = dyn_box(
        "block",
        half,
        2.0,
        Pose::from_parts(n * (0.5 + 0.2), q),
        mu,
        0.0,
    );
    let w = world(g, vec![plane, b]);
    let rep = settle(
        &w,
        &SettleOptions {
            max_time: 4.0,
            ..SettleOptions::default()
        },
    )
    .expect("settle");
    let b = rep.body("block").expect("block");
    (b.verdict, b.tilt)
}

#[test]
fn box_tipping_threshold_static_inclines() {
    let thc = (0.2f64 / 0.4).atan();
    let mut ok = true;
    for (off, want_topple) in [(-5.0, false), (-2.0, false), (2.0, true), (5.0, true)] {
        let th = thc + f64::to_radians(off);
        let (v, tilt) = tip_case(th, 1.5);
        let pass = (v == Verdict::Topples) == want_topple && (want_topple || v == Verdict::Rests);
        row(
            &format!(
                "tipping static incline {:.2}deg (thr {:.2}deg): verdict {} tilt (rad)",
                th.to_degrees(),
                thc.to_degrees(),
                v.tag()
            ),
            tilt,
            if want_topple { 1.0 } else { 0.0 },
            "outcome correct outside +-2deg",
            pass,
        );
        ok &= pass;
    }
    assert!(ok);
}

#[test]
fn slide_beats_topple_when_friction_threshold_is_lower() {
    // μ = 0.3: slides above 16.7°; tips above 26.6°. At 20° it must slide, not tip.
    let g = g_earth();
    let theta = 20f64.to_radians();
    let (q, n, down) = incline(g, theta);
    let plane = fixed_box(
        "plane",
        V3::new(40.0, 5.0, 0.5),
        Pose::from_parts(V3::ZERO, q),
        0.3,
        0.0,
    );
    let p0 = n * 0.7;
    let b = dyn_box(
        "block",
        V3::new(0.1, 0.1, 0.2),
        2.0,
        Pose::from_parts(p0, q),
        0.3,
        0.0,
    );
    let mut e = engine(&world(g, vec![plane, b]), &accurate_ns());
    run_for(&mut e, 2.0);
    let s = (e.com_world(1) - p0).dot(down);
    let tilt = vec_angle(e.pose(1).rotation * V3::Z, n);
    let pass = s > 0.01 && tilt < 0.1;
    row(
        "slide-vs-topple 20deg mu=0.3: slides (m), tilt stays < 0.1 rad",
        s,
        0.5 * G * (theta.sin() - 0.3 * theta.cos()) * 4.0,
        "slides, no topple",
        pass,
    );
    assert!(pass);
}

#[test]
fn box_tipping_on_a_slowly_tilting_kinematic_plane() {
    // Plane tilts at 1 deg/s about +Y (driven kinematic body). The block (μ = 1.5) must tip
    // at atan(w/h) = 26.57° within R4's ±2°.
    let g = g_earth();
    let thc = (0.2f64 / 0.4).atan();
    let half = V3::new(0.1, 0.1, 0.2);
    let rate = 1f64.to_radians();
    let plane_pose = |t: f64| {
        Pose::from_rotation(Quat::from_xyzw(
            0.0,
            libm::sin(0.5 * rate * t),
            0.0,
            libm::cos(0.5 * rate * t),
        ))
    };
    let plane = kin_box("plane", V3::new(2.0, 2.0, 0.05), plane_pose(0.0), 1.5);
    let b = dyn_box(
        "block",
        half,
        2.0,
        Pose::from_translation(V3::new(0.0, 0.0, 0.05 + 0.2)),
        1.5,
        0.0,
    );
    let w = world(g, vec![plane, b]);
    let fps = 24.0;
    let dur = 40.0;
    let drives = Trajectory {
        fps,
        names: vec!["plane".into()],
        frames: (0..=(dur * fps) as usize)
            .map(|f| vec![plane_pose(f as f64 / fps)])
            .collect(),
        events: vec![],
        how: None,
    };
    let traj = simulate(
        &w,
        &SimOptions {
            duration: dur,
            fps,
            profile: accurate_ns(),
            drives: Some(drives),
            contact_events: false,
            ..SimOptions::default()
        },
    )
    .expect("simulate");
    // Plane rotation +Y tilts its +Z normal toward +X: downhill is -X... either way the
    // relative tilt between block and plane measures tipping.
    let mut tip_angle = f64::NAN;
    for (f, poses) in traj.frames.iter().enumerate() {
        let rel = poses[0].rotation.inverse() * poses[1].rotation;
        let tilt = vec_angle(rel * V3::Z, V3::Z);
        if tilt > 1f64.to_radians() {
            tip_angle = rate * f as f64 / fps;
            break;
        }
    }
    let pass = (tip_angle - thc).abs() <= 2f64.to_radians();
    row(
        "tilting plane 1deg/s: tipping angle (deg)",
        tip_angle.to_degrees(),
        thc.to_degrees(),
        "+-2 deg",
        pass,
    );
    assert!(pass);
}

// ------------------------------------------------------------------ 9. 10-box stack

fn stack(prof: &SimProfile) -> (f64, f64, f64, usize) {
    let mut bodies = vec![fixed_box(
        "ground",
        V3::new(50.0, 50.0, 0.5),
        Pose::from_translation(V3::new(0.0, 0.0, -0.5)),
        0.5,
        0.0,
    )];
    for i in 0..10 {
        bodies.push(dyn_box(
            &format!("box{i}"),
            V3::splat(0.5),
            1.0,
            Pose::from_translation(V3::new(0.0, 0.0, 0.5 + i as f64)),
            0.5,
            0.0,
        ));
    }
    let mut e = engine(&world(g_earth(), bodies), prof);
    run_for(&mut e, 5.0);
    let mut drift: f64 = 0.0;
    let mut tilt: f64 = 0.0;
    let mut asleep = 0;
    for i in 1..=10 {
        let p = e.pose(i);
        drift = drift.max(V3::new(p.translation.x, p.translation.y, 0.0).length());
        tilt = tilt.max(vec_angle(p.rotation * V3::Z, V3::Z));
        if e.is_sleeping(i) {
            asleep += 1;
        }
    }
    let sag = 9.5 - e.pose(10).translation.z;
    (drift, sag, tilt, asleep)
}

#[test]
fn ten_box_stack_drift_sag_and_sleep() {
    let (drift, sag, tilt, asleep) = stack(&SimProfile::accurate());
    let p1 = drift <= 5e-3;
    let p2 = sag <= 7e-3;
    let p3 = asleep == 10;
    row(
        "10-box stack accurate (60 Hz): drift (m)",
        drift,
        0.0,
        "<= 5e-3",
        p1,
    );
    row(
        "10-box stack accurate (60 Hz): top sag (m)",
        sag,
        0.0,
        "<= 7e-3",
        p2,
    );
    row(
        "10-box stack accurate: asleep of 10",
        asleep as f64,
        10.0,
        "all",
        p3,
    );
    println!("INFO | 10-box stack accurate: max tilt {:.3e} rad", tilt);
    for prof in [SimProfile::fast(), SimProfile::stiff_stack()] {
        let (d, s, t, a) = stack(&prof);
        println!(
            "INFO | 10-box stack {} (not gated): drift {:.3e} m, sag {:.3e} m, tilt {:.2e} rad, asleep {}/10",
            prof.name, d, s, t, a
        );
    }
    assert!(p1 && p2 && p3);
}

// ------------------------------------------------------------------ 12. momentum

fn collision(m2: f64, e_coef: f64) -> (f64, f64, f64, f64) {
    let v0 = 2.0;
    let a = dyn_sphere(
        "a",
        0.1,
        1.0,
        Pose::from_translation(V3::new(-1.0, 0.0, 0.0)),
        0.0,
        e_coef,
    );
    let b = dyn_sphere("b", 0.1, m2, Pose::IDENTITY, 0.0, e_coef);
    let w = world(V3::ZERO, vec![a, b]);
    let traj_opts = SimOptions {
        duration: 1.5,
        fps: 240.0,
        profile: accurate_ns(),
        initial: vec![InitialVelocity {
            body: "a".into(),
            linvel: V3::new(v0, 0.0, 0.0),
            angvel: V3::ZERO,
        }],
        ..SimOptions::default()
    };
    // Velocities read from the engine after the same run.
    let mut e = engine(&w, &traj_opts.profile);
    e.set_velocity(0, V3::new(v0, 0.0, 0.0), V3::ZERO);
    run_for(&mut e, 1.5);
    let (va, vb) = (e.linvel(0), e.linvel(1));
    let p0 = 1.0 * v0;
    let p1 = va * 1.0 + vb * m2;
    let mom_rel = (p1 - V3::new(p0, 0.0, 0.0)).length() / p0;
    let _ = simulate(&w, &traj_opts).expect("simulate path also runs");
    let (ea, eb) = if e_coef > 0.5 {
        ((1.0 - m2) / (1.0 + m2) * v0, 2.0 / (1.0 + m2) * v0)
    } else {
        (v0 / (1.0 + m2), v0 / (1.0 + m2))
    };
    (
        mom_rel,
        (va.x - ea).abs() / v0,
        (vb.x - eb).abs() / v0,
        va.x,
    )
}

#[test]
fn momentum_conserved_in_head_on_collisions() {
    let mut ok = true;
    for (m2, e) in [(1.0, 1.0), (1.0, 0.0), (3.0, 1.0), (3.0, 0.0)] {
        let (mom, da, db, _) = collision(m2, e);
        let p1 = mom <= 1e-9;
        let p2 = da <= 0.02 && db <= 0.02;
        row(
            &format!("collision m2={m2} e={e}: momentum rel. err"),
            mom,
            0.0,
            "<= 1e-9",
            p1,
        );
        row(
            &format!("collision m2={m2} e={e}: max velocity err / v0"),
            da.max(db),
            0.0,
            "<= 2 %",
            p2,
        );
        ok &= p1 && p2;
    }
    assert!(ok);
}

// ------------------------------------------------------------------ energy drift, frictionless slide

#[test]
fn frictionless_slide_energy_drift() {
    let g = g_earth();
    let theta = PI / 6.0;
    let (q, n, _) = incline(g, theta);
    let plane = fixed_box(
        "plane",
        V3::new(40.0, 5.0, 0.5),
        Pose::from_parts(V3::ZERO, q),
        0.0,
        0.0,
    );
    let b = dyn_box(
        "box",
        V3::splat(0.5),
        1.0,
        Pose::from_parts(n * 1.0, q),
        0.0,
        0.0,
    );
    let mut e = engine(&world(g, vec![plane, b]), &accurate_ns());
    run_for(&mut e, 0.1);
    let e0 = e.energy(1);
    let ke0 = 0.5 * e.linvel(1).length_squared();
    let mut worst: f64 = 0.0;
    for _ in 0..(2.0 / e.profile().dt) as usize {
        e.step(&[]);
        worst = worst.max((e.energy(1) - e0).abs());
    }
    let ke = 0.5 * e.linvel(1).length_squared() - ke0;
    let rel = worst / ke;
    let pass = rel <= 1e-3;
    row(
        "frictionless 30deg slide, 2 s: max |dE| / KE gained",
        rel,
        0.0,
        "<= 1e-3 (0.1 %)",
        pass,
    );
    assert!(pass);
}

// ------------------------------------------------------------------ gravity scaling

fn tilted_g() -> V3 {
    V3::new(0.3, -0.4, -0.866).normalize() * G
}

#[test]
fn gravity_scaling_lunar_and_tilted_free_fall() {
    let a = free_fall_case("lunar 1.62 -Z", V3::new(0.0, 0.0, -1.62));
    let b = free_fall_case("tilted 9.81", tilted_g());
    assert!(a && b);
}

#[test]
fn gravity_scaling_lunar_incline() {
    assert!(incline_suite("lunar", V3::new(0.0, 0.0, -1.62)));
}

#[test]
fn gravity_scaling_tilted_incline_and_rolling() {
    let a = incline_suite("tilted-g", tilted_g());
    let b = rolling_case("tilted-g", tilted_g());
    assert!(a && b);
    // Sanity: nothing assumes -Z.
    assert!((up_of(tilted_g()) - V3::new(0.3, -0.4, -0.866).normalize() * -1.0).length() < 1e-12);
    let _ = perp(up_of(tilted_g()));
}

// ------------------------------------------------------------------ 16. kinematic pusher

#[test]
fn kinematic_pusher_moves_box_at_paddle_speed() {
    let speed = 1.0;
    let paddle_at = |t: f64| Pose::from_translation(V3::new(-1.0 + speed * t, 0.0, 0.5));
    let ground = fixed_box(
        "ground",
        V3::new(50.0, 50.0, 0.5),
        Pose::from_translation(V3::new(0.0, 0.0, -0.5)),
        0.0,
        0.0,
    );
    let paddle = kin_box("paddle", V3::new(0.1, 0.5, 0.5), paddle_at(0.0), 0.0);
    let b = dyn_box(
        "box",
        V3::splat(0.25),
        1.0,
        Pose::from_translation(V3::new(0.0, 0.0, 0.25)),
        0.0,
        0.0,
    );
    let w = world(g_earth(), vec![ground, paddle, b]);
    let fps = 24.0;
    let drives = Trajectory {
        fps,
        names: vec!["paddle".into()],
        frames: (0..=(4.0 * fps) as usize)
            .map(|f| vec![paddle_at(f as f64 / fps)])
            .collect(),
        events: vec![],
        how: None,
    };
    let traj = simulate(
        &w,
        &SimOptions {
            duration: 3.0,
            fps: 240.0,
            profile: accurate_ns(),
            drives: Some(drives),
            ..SimOptions::default()
        },
    )
    .expect("simulate");
    let n = traj.frames.len();
    let x_end = traj.frames[n - 1][2].translation.x;
    let x_mid = traj.frames[n - 1 - 120][2].translation.x;
    let v = (x_end - x_mid) / 0.5;
    let pass = ((v - speed) / speed).abs() <= 0.05;
    row(
        "kinematic pusher 1 m/s: box speed over last 0.5 s (m/s)",
        v,
        speed,
        "<= 5 %",
        pass,
    );
    let touched = traj.events.iter().any(|e| {
        e.began && ((e.a == "paddle" && e.b == "box") || (e.a == "box" && e.b == "paddle"))
    });
    assert!(touched, "paddle-box contact event expected");
    assert!(pass);
}

// ------------------------------------------------------------------ 15. concave bowl

fn bowl_world(ball_at: V3) -> World {
    let mesh = bowl_mesh(1.0, 0.9, 32, 64);
    assert!(mesh_volume(&mesh) > 0.0, "bowl mesh must be wound outward");
    let bowl = fixed_mesh("bowl", mesh, Pose::IDENTITY, 0.3, 0.0);
    let r = 0.1;
    let m = 1000.0 * 4.0 / 3.0 * PI * r * r * r;
    let ball = dyn_sphere("ball", r, m, Pose::from_translation(ball_at), 0.3, 0.0);
    world(g_earth(), vec![bowl, ball])
}

/// Worst chordal (sagitta) error of the 32×64 inner surface, radius 0.9.
fn bowl_chordal() -> f64 {
    let dphi = (PI / 2.0) / 32.0;
    let dth = 2.0 * PI / 64.0;
    let half_diag = ((dphi / 2.0).powi(2) + (dth / 2.0).powi(2)).sqrt();
    0.9 * (1.0 - libm::cos(half_diag))
}

#[test]
fn ball_contained_in_concave_static_bowl() {
    let w = bowl_world(V3::new(0.4, 0.2, 0.5));
    let mut e = engine(&w, &SimProfile::accurate().without_sleep());
    let dt = e.profile().dt;
    let (mut rmin, mut rmax) = (f64::MAX, 0.0f64);
    let mut inside = 0usize;
    let mut total = 0usize;
    for i in 0..(20.0 / dt) as usize {
        e.step(&[]);
        let p = e.com_world(1);
        let t = (i + 1) as f64 * dt;
        if t >= 2.0 {
            total += 1;
            if p.z < 0.0 && V3::new(p.x, p.y, 0.0).length() < 0.9 {
                inside += 1;
            }
        }
        if t >= 15.0 {
            rmin = rmin.min(p.length());
            rmax = rmax.max(p.length());
        }
    }
    let tol = bowl_chordal() + 5e-3;
    let err = (rmin - 0.8).abs().max((rmax - 0.8).abs());
    let p1 = inside == total;
    let p2 = err <= tol;
    row(
        "bowl: fraction of samples inside after entry",
        inside as f64 / total as f64,
        1.0,
        "100 %",
        p1,
    );
    row(
        &format!("bowl: contact radius err over last 5 s (|p| in [{rmin:.4},{rmax:.4}]) (m)"),
        err,
        0.0,
        &format!("<= chordal {:.2e} + 5e-3", bowl_chordal()),
        p2,
    );
    assert!(p1 && p2);
}

#[test]
fn ball_dropped_into_bowl_comes_to_rest_on_the_inner_surface() {
    // R4 #15: inside 100 %; contact radius err <= chordal err + 5 mm. The ball is placed at
    // the analytic bottom and dropped from 1.3 m above it.
    let bottom = V3::new(0.0, 0.0, -0.8);
    let w = bowl_world(bottom);
    let rep = drop(&w, "ball", 1.3, &SettleOptions::default()).expect("drop");
    let b = rep.settle.body("ball").expect("ball");
    let p = b.final_pose.translation;
    let tol = bowl_chordal() + 5e-3;
    let radius_err = (p.length() - 0.8).abs();
    let inside = p.z < 0.0 && V3::new(p.x, p.y, 0.0).length() < 0.9;
    let pass = radius_err <= tol && inside && b.asleep;
    row(
        "bowl: centred drop, contact radius err at rest (m)",
        radius_err,
        0.0,
        &format!("<= chordal {:.2e} + 5e-3, inside, asleep", bowl_chordal()),
        pass,
    );
    println!(
        "INFO | bowl drop: rests {:.4} m from the bottom point, {:.2e} m above it; verdict vs placement: {}; asleep {} at t={:.2}s",
        (p - bottom).length(),
        p.z - bottom.z,
        b.verdict.tag(),
        b.asleep,
        rep.settle.t_end
    );
    if let Some(c) = &rep.first_contact {
        println!(
            "INFO | bowl drop first contact t={:.4}s (free fall {:.4}s) impulse {:.3} N s",
            c.t,
            rep.free_fall_time.unwrap_or(f64::NAN),
            c.impulse
        );
    }
    assert!(pass);
}
