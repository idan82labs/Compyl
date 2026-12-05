//! M10 joint-torque lint and the label files.

mod idyn_common;
mod motion_support;

use forma_world::idyn::labels;
use forma_world::lint::{format_report, lint_clip, score, Header, LintOptions, M10Options};
use forma_world::math::{Pose, Quat, G_EARTH, V3};
use forma_world::skeleton::{Character, MotionClip};
use forma_world::types::{Finding, Report, Severity, World};
use idyn_common::*;
use motion_support::*;

fn m10(rep: &Report) -> Vec<&Finding> {
    rep.findings
        .iter()
        .filter(|f| f.code.starts_with("M10"))
        .collect()
}

fn with_m10() -> LintOptions {
    LintOptions {
        m10: Some(M10Options::default()),
        ..LintOptions::default()
    }
}

fn squat_clip(ch: &Character, n: usize) -> MotionClip {
    clip_of(ch, 30.0, n, |_| squat_frame(ch, 0.6, 1.2, 0.0))
}

#[test]
fn m10_is_off_by_default() {
    let w = world(vec![floor()], G_EARTH);
    let ch = man_at(0.0, 0.0, 0.0);
    let clip = squat_clip(&ch, 20);
    let plain = lint_clip(&w, &ch, &clip, &LintOptions::default());
    assert!(m10(&plain).is_empty());
    let on = lint_clip(&w, &ch, &clip, &with_m10());
    let f = m10(&on);
    assert_eq!(f.len(), 1, "{f:?}");
    assert_eq!(f[0].severity, Severity::Pass);
    assert!(f[0].message.contains("knee extension"), "{}", f[0].message);
    // Everything else is unchanged.
    let rest: Vec<String> = on
        .findings
        .iter()
        .filter(|f| !f.code.starts_with("M10"))
        .map(|f| format!("{f:?}"))
        .collect();
    let base: Vec<String> = plain.findings.iter().map(|f| format!("{f:?}")).collect();
    assert_eq!(rest, base);
    let text = format_report(&on, &Header::for_clip("squat", &w, &clip, &with_m10()));
    println!("{text}");
    // A passing M10 does not change the score.
    assert_eq!(score(&on), score(&plain));
}

#[test]
fn m10_fails_a_squat_under_six_gravities_and_says_slowing_cannot_help() {
    // Strength does not scale with the world's gravity; the moments do.
    let w = world(vec![floor()], 6.0 * G_EARTH);
    let ch = man_at(0.0, 0.0, 0.0);
    let rep = lint_clip(&w, &ch, &squat_clip(&ch, 20), &with_m10());
    let f = m10(&rep);
    for x in &f {
        println!("{:?} {} {} | {:?}", x.severity, x.subject, x.message, x.fix);
    }
    let knee = f
        .iter()
        .find(|x| x.subject == "left knee" && x.severity == Severity::Fail)
        .expect("left knee FAIL");
    assert!(knee.value > 1.2 * knee.limit);
    assert!(knee
        .fix
        .as_deref()
        .is_some_and(|s| s.contains("slowing will not help")));
    assert!(matches!(
        knee.how,
        forma_world::types::Provenance::Estimated { .. }
    ));
}

#[test]
fn m10_hint_slows_a_violent_squat() {
    // Drop into a deep squat and back up in 0.4 s: the knee extensors exceed the limit
    // because of the motion, not the pose; the hint asks for more time.
    let w = world(vec![floor()], G_EARTH);
    let ch = man_at(0.0, 0.0, 0.0);
    let fps = 60.0;
    let clip = clip_of(&ch, fps, 37, |f| {
        let t = f as f64 / fps;
        let x = if (0.1..=0.5).contains(&t) {
            let u = (t - 0.1) / 0.4;
            0.5 - 0.5 * (std::f64::consts::TAU * u).cos()
        } else {
            0.0
        };
        squat_frame(&ch, 0.55 * x, 1.1 * x, 0.0)
    });
    let rep = lint_clip(&w, &ch, &clip, &with_m10());
    let f = m10(&rep);
    for x in &f {
        println!(
            "{:?} {} {:?} {} | {:?}",
            x.severity, x.subject, x.frames, x.message, x.fix
        );
    }
    let flagged: Vec<&&Finding> = f
        .iter()
        .filter(|x| x.severity != Severity::Pass && x.subject.contains("knee"))
        .collect();
    assert!(!flagged.is_empty(), "violent squat not flagged");
    assert!(flagged
        .iter()
        .any(|x| x.fix.as_deref().is_some_and(|s| s.starts_with("slow f"))));
}

#[test]
fn labels_write_npz_and_manifest() {
    let w = world(vec![floor()], G_EARTH);
    let ch = man_at(0.0, 0.0, 0.0);
    let clip = squat_clip(&ch, 10);
    let lab = labels::labels(&clip, &w, &ch).expect("labels");
    let dir = std::path::PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("idyn_labels");
    lab.write(&dir, "squat").expect("write");
    let bytes = std::fs::read(dir.join("squat.npz")).expect("npz");
    assert_eq!(&bytes[0..4], b"PK\x03\x04");
    let man: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("squat.json")).expect("json"))
            .expect("parse");
    assert_eq!(man["schema"], "forma.labels/1");
    let rows = lab.rows();
    assert_eq!(rows, (10 - 1) * 4 + 1);
    for a in man["arrays"].as_array().expect("arrays") {
        let name = a["name"].as_str().expect("name");
        let shape: Vec<u64> = a["shape"]
            .as_array()
            .expect("shape")
            .iter()
            .map(|x| x.as_u64().expect("dim"))
            .collect();
        assert_eq!(shape[0] as usize, rows, "{name}");
        assert!(a["provenance"]["tag"].is_string(), "{name}");
        assert!(a["unit"].is_string(), "{name}");
        // The npz holds an entry for each array.
        let entry = format!("{name}.npy");
        assert!(
            bytes.windows(entry.len()).any(|w| w == entry.as_bytes()),
            "{entry}"
        );
    }
    // Torque labels agree with the generalised force; contact forces carry the body.
    let fz: f64 = {
        let cf = lab.f64s("contact_force").expect("cf");
        let nc = ch.skeleton.contacts.len();
        (0..nc).map(|c| cf[c * 3 + 2]).sum()
    };
    let bw = ch.skeleton.total_mass() * G_EARTH;
    assert!((fz - bw).abs() < 0.01 * bw, "{fz} vs {bw}");
}

/// The scenario set of `integration_motion_lint.rs` (copied: that file is not a module).
fn scenarios(
    kind_b: bool,
) -> Vec<(
    &'static str,
    World,
    Character,
    Vec<forma_world::motion::Action>,
)> {
    use forma_world::motion::{Action, Hand, Speed, Target};
    let at = |x: f64, y: f64, z: f64, yaw: f64| {
        if kind_b {
            rig_b(
                "b",
                Pose::from_parts(V3::new(x, y, z), Quat::from_rotation_z(yaw)),
            )
        } else {
            man_yaw(x, y, z, yaw)
        }
    };
    let walk = |to: V3| Action::Walk {
        to: Target::Point(to),
        speed: Speed::Auto,
    };
    let reach = |hand: Hand, p: V3| Action::Reach {
        hand,
        target: Target::Point(p),
    };
    let table = || {
        world(
            vec![
                floor(),
                stat("table", V3::new(0.45, -0.6, 0.0), V3::new(1.25, 0.6, 0.75)),
            ],
            G_EARTH,
        )
    };
    let tilt = Quat::from_axis_angle(V3::new(1.0, 1.0, 0.0).normalize(), 30f64.to_radians());
    let mut tilted = world(vec![], G_EARTH);
    let mut fl = floor();
    fl.rest = Pose::from_parts(V3::ZERO, tilt);
    tilted.bodies.push(fl);
    tilted.rules.gravity = tilt * V3::new(0.0, 0.0, -G_EARTH);
    let mut tch = at(0.0, 0.0, 0.0, 0.0);
    tch.root_rest = Pose::from_parts(V3::ZERO, tilt) * tch.root_rest;
    vec![
        (
            "stand_still",
            world(vec![floor()], G_EARTH),
            at(0.0, 0.0, 0.0, 0.0),
            vec![Action::Wait { seconds: 1.0 }],
        ),
        (
            "flat_walk",
            world(vec![floor()], G_EARTH),
            at(0.0, 0.0, 0.0, 0.0),
            vec![walk(V3::new(6.0, 0.0, 0.0))],
        ),
        (
            "turn_90",
            world(vec![floor()], G_EARTH),
            at(0.0, 0.0, 0.0, 0.0),
            vec![Action::Turn {
                to: None,
                angle: Some(90f64.to_radians()),
            }],
        ),
        (
            "stairs_up",
            stairs_world(G_EARTH),
            at(0.0, 0.0, 0.0, 0.0),
            vec![walk(V3::new(
                STAIR_X0 + 4.0 * TREAD + 0.8,
                0.0,
                5.0 * RISER,
            ))],
        ),
        (
            "stairs_down",
            stairs_world(G_EARTH),
            at(
                STAIR_X0 + 4.0 * TREAD + 0.8,
                0.0,
                5.0 * RISER,
                std::f64::consts::PI,
            ),
            vec![walk(V3::new(0.0, 0.0, 0.0))],
        ),
        (
            "sit_stand",
            world(
                vec![
                    floor(),
                    stat("stool", V3::new(1.3, -0.22, 0.0), V3::new(1.75, 0.22, 0.45)),
                ],
                G_EARTH,
            ),
            at(0.0, 0.0, 0.0, 0.0),
            vec![
                Action::Sit { on: "stool".into() },
                Action::Wait { seconds: 1.0 },
                Action::Stand,
            ],
        ),
        (
            "reach_in_place",
            table(),
            at(0.0, 0.0, 0.0, 0.0),
            vec![reach(Hand::Right, V3::new(0.55, -0.15, 0.80))],
        ),
        (
            "jump_down_earth",
            world(
                vec![
                    floor(),
                    stat("box", V3::new(-0.4, -0.4, 0.0), V3::new(0.4, 0.4, 0.6)),
                ],
                G_EARTH,
            ),
            at(0.0, 0.0, 0.6, 0.0),
            vec![Action::Jump {
                to: Target::Point(V3::new(0.9, 0.0, 0.0)),
            }],
        ),
        (
            "lunar_walk",
            world(vec![floor()], G_MOON),
            at(0.0, 0.0, 0.0, 0.0),
            vec![walk(V3::new(6.0, 0.0, 0.0))],
        ),
        (
            "tilted_walk",
            tilted,
            tch,
            vec![walk(tilt * V3::new(5.0, 0.0, 0.0))],
        ),
    ]
}

/// M10 on the planner's scenario clips (both rigs), printed; no assertion.
/// `cargo test -p forma-world --test idyn_lint probe_m10 -- --ignored --nocapture`
#[test]
#[ignore = "diagnostic probe: prints M10 on the scenario clips"]
fn probe_m10_scenarios() {
    use forma_world::motion::{plan, PlanOptions};
    for kind_b in [false, true] {
        for (name, w, ch, acts) in scenarios(kind_b) {
            let rig = if kind_b { "rig_b" } else { "mannequin" };
            let p = match plan(&w, &ch, &acts, &PlanOptions::default()) {
                Ok(p) => p,
                Err(e) => {
                    println!("{name}/{rig}: plan failed: {e}");
                    continue;
                }
            };
            let rep = lint_clip(&w, &ch, &p.clip, &with_m10());
            let f = m10(&rep);
            let worst = f.iter().map(|x| x.severity).max().unwrap_or(Severity::Pass);
            let lint_fails = rep
                .findings
                .iter()
                .filter(|x| !x.code.starts_with("M10") && x.severity == Severity::Fail)
                .count();
            println!("{name}/{rig}: M10 {worst:?} (other lint FAILs: {lint_fails})");
            for x in f {
                println!(
                    "    {:?} {:<16} {:?} {:.0}/{:.0} N·m {} | {}",
                    x.severity,
                    x.subject,
                    x.frames,
                    x.value,
                    x.limit,
                    x.message,
                    x.fix.clone().unwrap_or_default()
                );
            }
        }
    }
}
