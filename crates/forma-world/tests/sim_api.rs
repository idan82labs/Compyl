//! Behaviour of the public sim API: world-rule forces, contact events, settle verdicts and
//! findings, drop, predict, capsules, ensembles, the dynamic oracle, CSV export, errors.
//! Tolerances here are this file's own (stated per test); the R4 suite is `sim_analytic.rs`.

mod sim_common;

use std::f64::consts::PI;
use std::sync::Arc;

use forma_world::math::{Pose, V3};
use forma_world::sim::dynamic::{stable, stable_with, StableOptions};
use forma_world::sim::engine::{Engine, SimProfile};
use forma_world::sim::ensemble::{ensemble, wilson, EnsembleOptions};
use forma_world::sim::forces::{FnField, ForceField, Wrench};
use forma_world::sim::queries::{drop, predict, settle, PredictedKind, SettleOptions, Verdict};
use forma_world::sim::run::{
    simulate, CapsuleTrack, CharacterCapsule, InitialVelocity, SimOptions,
};
use forma_world::sim::trace::{events_to_csv, to_csv};
use forma_world::types::{BodyKind, Provenance, Severity, Trajectory, World};
use sim_common::{dyn_box, dyn_sphere, fixed_box, g_earth, incline, world, G};

fn floor() -> forma_world::types::Body {
    fixed_box(
        "floor",
        V3::new(20.0, 20.0, 0.5),
        Pose::from_translation(V3::new(0.0, 0.0, -0.5)),
        0.6,
        0.0,
    )
}

fn table() -> forma_world::types::Body {
    // Top surface at z = 0.75, x in [-0.5, 0.5].
    fixed_box(
        "table",
        V3::new(0.5, 0.5, 0.375),
        Pose::from_translation(V3::new(0.0, 0.0, 0.375)),
        0.6,
        0.0,
    )
}

// ------------------------------------------------------------------ forces

#[test]
fn quadratic_drag_reaches_analytic_terminal_velocity() {
    // Own tolerance: 0.5 % on v(t) = v_t tanh(g t / v_t) at t = 2 s, 0.1 % on v_t at 25 s.
    let (r, m, rho) = (0.1, 0.5, 1.2);
    let mut w = world(
        g_earth(),
        vec![dyn_sphere(
            "ball",
            r,
            m,
            Pose::from_translation(V3::new(0.0, 0.0, 1e4)),
            0.5,
            0.0,
        )],
    );
    w.rules.air_density = rho;
    let vt = (2.0 * m * G / (rho * 0.47 * PI * r * r)).sqrt();
    let mut e = Engine::new(&w, &SimProfile::accurate().without_sleep()).expect("engine");
    let dt = e.profile().dt;
    for _ in 0..(2.0 / dt).round() as usize {
        e.step(&[]);
    }
    let v2 = -e.linvel(0).z;
    let an2 = vt * (G * 2.0 / vt).tanh();
    for _ in 0..(23.0 / dt).round() as usize {
        e.step(&[]);
    }
    let v25 = -e.linvel(0).z;
    println!("drag: v(2s) {v2:.5} vs {an2:.5}; v(25s) {v25:.5} vs v_t {vt:.5}");
    assert!(((v2 - an2) / an2).abs() < 5e-3);
    assert!(((v25 - vt) / vt).abs() < 1e-3);
}

#[test]
fn wind_drags_a_free_body_toward_wind_speed() {
    // Zero gravity, wind 5 m/s along +X: v(t) = w − 1/(1/w + k t), k = ρ C_d A / 2m.
    // Own tolerance: 1 % at t = 3 s.
    let (r, m, rho, wind) = (0.1, 0.2, 1.2, 5.0);
    let mut w = world(
        V3::ZERO,
        vec![dyn_sphere("ball", r, m, Pose::IDENTITY, 0.5, 0.0)],
    );
    w.rules.air_density = rho;
    w.rules.wind = V3::new(wind, 0.0, 0.0);
    let k = rho * 0.47 * PI * r * r / (2.0 * m);
    let mut e = Engine::new(&w, &SimProfile::accurate().without_sleep()).expect("engine");
    for _ in 0..(3.0 / e.profile().dt).round() as usize {
        e.step(&[]);
    }
    let v = e.linvel(0).x;
    let an = wind - 1.0 / (1.0 / wind + k * 3.0);
    println!("wind: v(3s) {v:.5} vs {an:.5}");
    assert!(((v - an) / an).abs() < 1e-2);
    assert!(e.linvel(0).y.abs() < 1e-12 && e.linvel(0).z.abs() < 1e-12);
}

#[test]
fn custom_force_field_accelerates_body() {
    // Constant 2 N on 0.5 kg in zero gravity for 1 s: x = ½ a t² (+ a t h/2 integrator bias).
    let w = world(
        V3::ZERO,
        vec![dyn_box(
            "puck",
            V3::splat(0.1),
            0.5,
            Pose::IDENTITY,
            0.5,
            0.0,
        )],
    );
    let field: Arc<dyn ForceField> =
        Arc::new(FnField(|_t: f64, b: &forma_world::sim::BodyView<'_>| {
            (b.name == "puck").then_some(Wrench {
                force: V3::new(2.0, 0.0, 0.0),
                torque: V3::ZERO,
            })
        }));
    let prof = SimProfile::accurate().without_sleep();
    let traj = simulate(
        &w,
        &SimOptions {
            duration: 1.0,
            fps: 240.0,
            profile: prof.clone(),
            fields: vec![field],
            ..SimOptions::default()
        },
    )
    .expect("simulate");
    let x = traj.frames.last().expect("frames")[0].translation.x;
    let a = 4.0;
    let an = 0.5 * a + a * prof.h() / 2.0;
    println!("custom field: x(1s) {x:.9} vs {an:.9}");
    assert!((x - an).abs() < 1e-9);
}

// ------------------------------------------------------------------ contact events

#[test]
fn bounce_event_reports_impact_impulse() {
    // Ball 1 kg dropped 1 m onto e = 0.5: impulse m·v·(1+e) = 6.644 N·s, first contact at
    // √(2h/g) = 0.4516 s. Own tolerance: 2 % on the impulse, one step on the time.
    let r = 0.1;
    let ground = fixed_box(
        "ground",
        V3::new(5.0, 5.0, 0.5),
        Pose::from_translation(V3::new(0.0, 0.0, -0.5)),
        0.5,
        0.5,
    );
    let ball = dyn_sphere(
        "ball",
        r,
        1.0,
        Pose::from_translation(V3::new(0.0, 0.0, 1.0 + r)),
        0.5,
        0.5,
    );
    let w = world(g_earth(), vec![ground, ball]);
    let opts = SimOptions {
        duration: 1.0,
        fps: 60.0,
        impact_window: 0.0,
        ..SimOptions::default()
    };
    let traj = simulate(&w, &opts).expect("simulate");
    let first = traj
        .events
        .iter()
        .find(|e| e.began)
        .expect("contact begins");
    let an = (2.0 * G).sqrt() * 1.5;
    let t_an = (2.0 / G).sqrt();
    println!(
        "bounce event: t {:.4} (free fall {:.4}) impulse {:.4} (analytic {:.4}) normal {:?}",
        first.t, t_an, first.impulse, an, first.normal
    );
    assert_eq!((first.a.as_str(), first.b.as_str()), ("ground", "ball"));
    assert!(((first.impulse - an) / an).abs() < 0.02);
    assert!((first.t - t_an).abs() <= opts.profile.dt + 1e-9);
    assert!(first.normal.z > 0.99, "normal points from ground to ball");
    assert!(
        (first.point.z).abs() < 0.01,
        "contact point on the ground surface"
    );
    let ended = traj.events.iter().any(|e| !e.began && e.t > first.t);
    assert!(ended, "the ball leaves the ground after the bounce");
    assert_eq!(
        traj.how,
        Some(Provenance::Simulated {
            seed: 0,
            dt: 1.0 / 240.0
        })
    );
}

// ------------------------------------------------------------------ settle verdicts

#[test]
fn settle_box_on_floor_rests_silently() {
    let w = world(
        g_earth(),
        vec![
            floor(),
            dyn_box(
                "crate",
                V3::splat(0.2),
                5.0,
                Pose::from_translation(V3::new(0.0, 0.0, 0.2)),
                0.6,
                0.0,
            ),
        ],
    );
    let rep = settle(&w, &SettleOptions::default()).expect("settle");
    let b = rep.body("crate").expect("crate");
    println!(
        "rest: disp {:.2e} tilt {:.2e} t_end {:.2}",
        b.disp, b.tilt, rep.t_end
    );
    assert_eq!(b.verdict, Verdict::Rests);
    assert!(rep.all_asleep && rep.findings.is_empty());
    assert!(rep.t_end < 2.0);
}

#[test]
fn settle_overhanging_box_falls_with_located_finding() {
    // COM 0.1 m beyond the table edge.
    let w = world(
        g_earth(),
        vec![
            floor(),
            table(),
            dyn_box(
                "book",
                V3::new(0.15, 0.1, 0.03),
                1.0,
                Pose::from_translation(V3::new(0.6, 0.0, 0.78)),
                0.6,
                0.0,
            ),
        ],
    );
    let rep = settle(&w, &SettleOptions::default()).expect("settle");
    let b = rep.body("book").expect("book");
    assert_eq!(b.verdict, Verdict::Falls, "{b:?}");
    let f = &rep.findings[0];
    println!(
        "{}: {} frames {:?} value {:.3} limit {:.3} {}",
        f.code, f.message, f.frames, f.value, f.limit, f.unit
    );
    assert_eq!(f.code, "SIM_FALLS");
    assert_eq!(f.severity, Severity::Fail);
    assert!(f.frames.is_some_and(|(a, z)| a >= w.frame_start && z >= a));
    assert!(f.value > f.limit && f.message.contains("[simulated]") && f.message.len() <= 102);
    assert!(matches!(f.how, Provenance::Simulated { .. }));
}

#[test]
fn settle_tall_box_on_steep_incline_topples() {
    let g = g_earth();
    let theta = 35f64.to_radians(); // above atan(0.5) = 26.6°, below atan(1.5) = 56°
    let (q, n, _) = incline(g, theta);
    let w = world(
        g,
        vec![
            fixed_box(
                "ramp",
                V3::new(3.0, 3.0, 0.5),
                Pose::from_parts(V3::ZERO, q),
                1.5,
                0.0,
            ),
            dyn_box(
                "vase",
                V3::new(0.1, 0.1, 0.2),
                2.0,
                Pose::from_parts(n * 0.7, q),
                1.5,
                0.0,
            ),
        ],
    );
    let rep = settle(
        &w,
        &SettleOptions {
            max_time: 3.0,
            ..SettleOptions::default()
        },
    )
    .expect("settle");
    let b = rep.body("vase").expect("vase");
    assert!(
        matches!(
            b.verdict,
            Verdict::Topples | Verdict::Falls | Verdict::StillMoving
        ),
        "{b:?}"
    );
    assert!(b.tilt > 0.1);
}

#[test]
fn settle_pushed_box_slides_then_stops() {
    let w = world(
        g_earth(),
        vec![
            floor(),
            dyn_box(
                "crate",
                V3::splat(0.2),
                5.0,
                Pose::from_translation(V3::new(0.0, 0.0, 0.2)),
                0.6,
                0.0,
            ),
        ],
    );
    let rep = settle(
        &w,
        &SettleOptions {
            initial: vec![InitialVelocity {
                body: "crate".into(),
                linvel: V3::new(1.0, 0.0, 0.0),
                angvel: V3::ZERO,
            }],
            ..SettleOptions::default()
        },
    )
    .expect("settle");
    let b = rep.body("crate").expect("crate");
    // Coulomb slide distance v²/(2μg) = 1/(2·0.6·9.807) = 0.085 m.
    println!(
        "slide: disp {:.4} (Coulomb {:.4})",
        b.disp,
        1.0 / (2.0 * 0.6 * G)
    );
    assert_eq!(b.verdict, Verdict::Slides);
    assert_eq!(rep.findings[0].code, "SIM_SLIDES");
    assert_eq!(rep.findings[0].severity, Severity::Warn);
}

#[test]
fn settle_reports_still_moving_at_time_cap() {
    let g = g_earth();
    let (q, n, _) = incline(g, 30f64.to_radians());
    let w = world(
        g,
        vec![
            fixed_box(
                "ramp",
                V3::new(40.0, 3.0, 0.5),
                Pose::from_parts(V3::ZERO, q),
                0.1,
                0.0,
            ),
            dyn_box(
                "sled",
                V3::splat(0.2),
                2.0,
                Pose::from_parts(n * 0.7, q),
                0.1,
                0.0,
            ),
        ],
    );
    let rep = settle(
        &w,
        &SettleOptions {
            max_time: 1.0,
            ..SettleOptions::default()
        },
    )
    .expect("settle");
    let b = rep.body("sled").expect("sled");
    assert_eq!(b.verdict, Verdict::StillMoving);
    assert_eq!(rep.findings[0].code, "SIM_UNSETTLED");
    assert!(!rep.all_asleep);
}

// ------------------------------------------------------------------ drop / predict

#[test]
fn drop_onto_table_lands_upright_and_rests() {
    let w = world(
        g_earth(),
        vec![
            floor(),
            table(),
            dyn_box(
                "mug",
                V3::new(0.04, 0.04, 0.05),
                0.3,
                Pose::from_translation(V3::new(0.0, 0.0, 0.8)),
                0.6,
                0.0,
            ),
        ],
    );
    let rep = drop(&w, "mug", 0.1, &SettleOptions::default()).expect("drop");
    let b = rep.settle.body("mug").expect("mug");
    let c = rep.first_contact.as_ref().expect("lands");
    println!(
        "drop: verdict {} disp {:.4} first contact {}-{} at {:.4}s (free fall {:.4}s) impulse {:.3}",
        b.verdict.tag(), b.disp, c.a, c.b, c.t, rep.free_fall_time.unwrap_or(0.0), c.impulse
    );
    assert_eq!(b.verdict, Verdict::Rests);
    assert_eq!((c.a.as_str(), c.b.as_str()), ("table", "mug"));
    let t_ff = rep.free_fall_time.expect("gravity");
    assert!((c.t - t_ff).abs() < 0.01);
    assert!(drop(&w, "table", 0.1, &SettleOptions::default()).is_err());
}

#[test]
fn predict_lists_events_in_time_order() {
    let w = world(
        g_earth(),
        vec![
            floor(),
            table(),
            dyn_box(
                "book",
                V3::new(0.15, 0.1, 0.03),
                1.0,
                Pose::from_translation(V3::new(0.6, 0.0, 0.78)),
                0.6,
                0.0,
            ),
        ],
    );
    let ev = predict(&w, 3.0, &SettleOptions::default()).expect("predict");
    for e in &ev {
        println!("{:.3}s f{} {} {:?}", e.t, e.frame, e.body, e.kind);
    }
    assert!(ev.windows(2).all(|p| p[0].t <= p[1].t));
    let pos = |pred: &dyn Fn(&PredictedKind) -> bool| ev.iter().position(|e| pred(&e.kind));
    let moving = pos(&|k| *k == PredictedKind::StartsMoving).expect("starts moving");
    let falls = pos(&|k| *k == PredictedKind::Falls).expect("falls");
    let floor_hit =
        pos(&|k| matches!(k, PredictedKind::ContactBegins { other, .. } if other == "book"))
            .and_then(|_| {
                ev.iter().position(|e| {
            e.body == "floor"
                && matches!(&e.kind, PredictedKind::ContactBegins { other, .. } if other == "book")
        })
            })
            .expect("hits floor");
    assert!(moving < falls && moving < floor_hit);
}

// ------------------------------------------------------------------ capsules and drives

#[test]
fn character_capsule_pushes_a_box_and_reports_contact() {
    let w = world(
        g_earth(),
        vec![
            floor(),
            dyn_box(
                "box",
                V3::splat(0.15),
                2.0,
                Pose::from_translation(V3::new(0.0, 0.0, 0.15)),
                0.4,
                0.0,
            ),
        ],
    );
    let fps = 24.0;
    let shin_at = |t: f64| Pose::from_translation(V3::new(-0.6 + 0.8 * t, 0.0, 0.3));
    let track = CapsuleTrack {
        fps,
        capsules: vec![CharacterCapsule {
            name: "hero/shin.L".into(),
            radius: 0.06,
            half_height: 0.2,
            axis: V3::Z,
            friction: 0.8,
        }],
        frames: (0..=48).map(|f| vec![shin_at(f as f64 / fps)]).collect(),
    };
    let traj = simulate(
        &w,
        &SimOptions {
            duration: 2.0,
            capsules: Some(track),
            ..SimOptions::default()
        },
    )
    .expect("simulate");
    assert_eq!(
        traj.names,
        vec!["floor".to_string(), "box".to_string()],
        "capsules are not in the output"
    );
    let dx = traj.frames.last().expect("frames")[1].translation.x;
    println!("capsule pushed the box {dx:.3} m");
    assert!(dx > 0.3);
    assert!(traj
        .events
        .iter()
        .any(|e| e.began && (e.a == "hero/shin.L" || e.b == "hero/shin.L")));
}

#[test]
fn drives_interpolate_between_frames() {
    let mut paddle = fixed_box("paddle", V3::splat(0.1), Pose::IDENTITY, 0.5, 0.0);
    paddle.kind = BodyKind::Kinematic;
    let w = world(g_earth(), vec![paddle]);
    let drives = Trajectory {
        fps: 2.0,
        names: vec!["paddle".into()],
        frames: vec![
            vec![Pose::IDENTITY],
            vec![Pose::from_translation(V3::new(1.0, 0.0, 0.0))],
        ],
        events: vec![],
        how: None,
    };
    let traj = simulate(
        &w,
        &SimOptions {
            duration: 1.0,
            fps: 8.0,
            drives: Some(drives),
            ..SimOptions::default()
        },
    )
    .expect("simulate");
    let xs: Vec<f64> = traj.frames.iter().map(|f| f[0].translation.x).collect();
    println!("driven x: {xs:?}");
    for (f, x) in xs.iter().enumerate() {
        let t = f as f64 / 8.0;
        let want = (2.0 * t).min(1.0);
        assert!((x - want).abs() < 1e-9, "frame {f}: {x} vs {want}");
    }
}

// ------------------------------------------------------------------ ensembles and oracle

#[test]
fn wilson_interval_known_values() {
    let (lo, hi) = wilson(64, 64);
    assert!((lo - 0.943_37).abs() < 1e-4 && hi == 1.0, "{lo} {hi}");
    let (lo, hi) = wilson(0, 64);
    assert!(lo == 0.0 && (hi - 0.056_63).abs() < 1e-4, "{lo} {hi}");
    let (lo, hi) = wilson(32, 64);
    assert!(
        (lo - 0.381_02).abs() < 1e-4 && (hi - 0.618_98).abs() < 1e-4,
        "{lo} {hi}"
    );
}

fn unstable_scene() -> World {
    world(
        g_earth(),
        vec![
            floor(),
            table(),
            dyn_box(
                "vase",
                V3::new(0.05, 0.05, 0.15),
                0.8,
                Pose::from_translation(V3::new(0.54, 0.0, 0.9)),
                0.6,
                0.0,
            ),
            dyn_box(
                "crate",
                V3::splat(0.1),
                2.0,
                Pose::from_translation(V3::new(-0.2, 0.0, 0.85)),
                0.6,
                0.0,
            ),
        ],
    )
}

#[test]
fn ensemble_counts_and_intervals() {
    let rep = ensemble(&unstable_scene(), &EnsembleOptions::default()).expect("ensemble");
    let vase = rep.body("vase").expect("vase");
    let crate_ = rep.body("crate").expect("crate");
    println!(
        "vase {:?} p {:?}; crate {:?}",
        vase.counts, vase.p, crate_.counts
    );
    assert_eq!(rep.n, 64);
    assert_eq!(vase.counts.iter().sum::<usize>(), 64);
    assert_ne!(vase.majority, Verdict::Rests);
    assert_eq!(crate_.count(Verdict::Rests), 64);
    assert!(!crate_.mixed);
    let (lo, hi) = vase.ci[vase.majority.index()];
    assert!(lo <= vase.prob(vase.majority) && vase.prob(vase.majority) <= hi);
}

#[test]
fn dynamic_oracle_reports_unstable_vase_and_is_silent_when_stable() {
    let rep = stable(&unstable_scene());
    for f in &rep.findings {
        println!("{:?} {} {}", f.severity, f.code, f.message);
    }
    let vase = rep
        .findings
        .iter()
        .find(|f| f.subject == "vase" && f.code.starts_with("SIM_") && f.code != "SIM_CHAOTIC")
        .expect("vase finding");
    assert_eq!(vase.severity, Severity::Fail);
    assert!(vase.message.contains("/64 seeds") && vase.message.ends_with("[simulated]"));
    assert!(rep.findings.iter().all(|f| f.subject != "crate"));

    let calm = world(
        g_earth(),
        vec![
            floor(),
            table(),
            dyn_box(
                "crate",
                V3::splat(0.1),
                2.0,
                Pose::from_translation(V3::new(0.0, 0.0, 0.85)),
                0.6,
                0.0,
            ),
        ],
    );
    assert!(stable(&calm).findings.is_empty());
    let full = stable_with(&calm, &StableOptions::for_world(&calm)).expect("stable");
    assert_eq!(full.ensemble.n, 64);
    assert!(full.nominal.all_asleep);
}

// ------------------------------------------------------------------ export and errors

#[test]
fn csv_export_round_trips_poses() {
    let w = world(
        g_earth(),
        vec![
            floor(),
            dyn_sphere(
                "ball,1",
                0.1,
                1.0,
                Pose::from_translation(V3::new(0.0, 0.0, 1.0)),
                0.5,
                0.3,
            ),
        ],
    );
    let traj = simulate(
        &w,
        &SimOptions {
            duration: 1.0,
            fps: 10.0,
            ..SimOptions::default()
        },
    )
    .expect("simulate");
    let csv = to_csv(&traj);
    let lines: Vec<&str> = csv.lines().collect();
    assert_eq!(lines[0], "frame,t,body,x,y,z,qx,qy,qz,qw");
    assert_eq!(lines.len(), 1 + traj.frames.len() * 2);
    let last = lines[lines.len() - 1];
    assert!(last.contains("\"ball,1\""));
    let z: f64 = last.rsplit(',').nth(4).expect("z").parse().expect("number");
    assert_eq!(
        z.to_bits(),
        traj.frames.last().expect("f")[1].translation.z.to_bits()
    );
    assert!(events_to_csv(&traj).lines().count() > 1);
}

#[test]
fn invalid_inputs_are_errors() {
    let mut bad = dyn_box("ghost", V3::splat(0.1), 1.0, Pose::IDENTITY, 0.5, 0.0);
    bad.mass.mass = 0.0;
    assert!(Engine::new(&world(g_earth(), vec![bad]), &SimProfile::accurate()).is_err());
    let w = world(g_earth(), vec![floor()]);
    let drive = |name: &str| Trajectory {
        fps: 24.0,
        names: vec![name.into()],
        frames: vec![vec![Pose::IDENTITY]],
        events: vec![],
        how: None,
    };
    let with = |d: Trajectory| SimOptions {
        drives: Some(d),
        ..SimOptions::default()
    };
    assert!(
        simulate(&w, &with(drive("floor"))).is_err(),
        "static bodies cannot be driven"
    );
    assert!(simulate(&w, &with(drive("nobody"))).is_err());
    assert!(simulate(
        &w,
        &SimOptions {
            fps: 0.0,
            ..SimOptions::default()
        }
    )
    .is_err());
    assert!(settle(
        &w,
        &SettleOptions {
            max_time: 0.0,
            ..SettleOptions::default()
        }
    )
    .is_err());
}
