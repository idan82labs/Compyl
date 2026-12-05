//! Standing still, tilted worlds, determinism and the text format.

mod lint_common;

use forma_world::lint::{format_report, score, summary_values, Header, LintOptions};
use forma_world::math::{Pose, Quat, V3};
use forma_world::skeleton::Character;
use forma_world::types::{Finding, Provenance, Report, Severity, World};
use lint_common::*;

/// Independent ZMP margin for a static pose: COM projected straight down onto the floor,
/// signed distance to the brute-force hull of the contact points.
fn static_margin(ch: &Character, frame: &forma_world::skeleton::PoseFrame) -> f64 {
    let (pts, com) = contacts_and_com(ch, frame);
    let p2: Vec<[f64; 2]> = pts.iter().map(|p| [p.x, p.y]).collect();
    hull_margin_bruteforce(&p2, [com.x, com.y])
}

fn standing_is_clean(ch: &Character) {
    let world = world_with(earth(), 0.7, ch);
    let c = standing_clip(ch, 61);
    let r = lint(&world, ch, &c);
    let bad: Vec<&Finding> = r
        .findings
        .iter()
        .filter(|f| f.severity != Severity::Pass)
        .collect();
    assert!(bad.is_empty(), "{}: findings\n{}", ch.name, dump(&r));
    let force = one(&r, "M7_FORCE").value;
    let moment = one(&r, "M7_MOMENT").value;
    assert!(
        force < 0.01 && moment < 0.01,
        "residual {force} %BW, {moment} %BW*h"
    );
    let zmp = one(&r, "M5_ZMP").value;
    let indep = static_margin(ch, &c.frames[0]) * 100.0;
    assert_near("ZMP margin cm", zmp, indep, 0.1);
    assert_eq!(score(&r), 1.0);
    println!(
        "{}: residual force {force:.2e} %BW, moment {moment:.2e} %BW*h; ZMP margin {zmp:.3} cm \
         (independent {indep:.3} cm); skate {:.3} mm/f",
        ch.name,
        one(&r, "M1_SKATE_MEAN").value
    );
}

#[test]
fn standing_still_is_clean_standard() {
    standing_is_clean(&standard());
}

#[test]
fn standing_still_is_clean_long_legged() {
    standing_is_clean(&long_legged());
}

/// Rotate the floor, the character root and gravity by the same rotation.
fn tilted(world: &World, rot: Quat) -> World {
    let mut w = world.clone();
    w.rules.gravity = rot.mul_vec3(world.rules.gravity);
    for b in &mut w.bodies {
        b.rest = Pose::from_rotation(rot) * b.rest;
    }
    w
}

fn tilt_clip(
    c: &forma_world::skeleton::MotionClip,
    rot: Quat,
) -> forma_world::skeleton::MotionClip {
    let mut c = c.clone();
    for f in &mut c.frames {
        f.root = Pose::from_rotation(rot) * f.root;
    }
    c
}

/// Same codes, severities, subjects, frames and messages; values equal to 1e-3 of their
/// reported unit (the NNLS regulariser ε = 1e-6 leaves a residual of that order, so M7
/// values near zero differ in the fourth decimal of %BW). Returns the largest difference.
fn same_findings(a: &Report, b: &Report) -> f64 {
    assert_eq!(
        a.findings.len(),
        b.findings.len(),
        "\n{}\n---\n{}",
        dump(a),
        dump(b)
    );
    let mut worst: f64 = 0.0;
    for (x, y) in a.findings.iter().zip(&b.findings) {
        assert_eq!(x.code, y.code);
        assert_eq!(x.severity, y.severity, "{}", x.code);
        assert_eq!(x.subject, y.subject, "{}", x.code);
        assert_eq!(x.frames, y.frames, "{}", x.code);
        let d = (x.value - y.value).abs();
        assert!(d <= 1e-3, "{} value {} vs {}", x.code, x.value, y.value);
        worst = worst.max(d);
    }
    worst
}

#[test]
fn tilted_gravity_world_gives_identical_findings() {
    let rot = Quat::from_axis_angle(V3::new(1.0, 2.0, 0.5).normalize(), 0.6);
    for ch in [standard(), long_legged()] {
        let world = world_with(earth(), 0.7, &ch);
        // Clean standing, and a forward lean that fails M5/M7, so non-trivial values compare.
        let stand = standing_clip(&ch, 31);
        let mut lean = stand.clone();
        let base = stand_root(&ch);
        for f in &mut lean.frames {
            *f = lean_pose(&ch, base, 0.2);
        }
        for c in [stand, lean] {
            let a = lint(&world, &ch, &c);
            let b = lint(&tilted(&world, rot), &ch, &tilt_clip(&c, rot));
            let d = same_findings(&a, &b);
            println!(
                "{}: {} findings identical under a 34.4 deg tilt (max value diff {d:.1e}); \
                 worst {:?}, M5 {:.4} cm",
                ch.name,
                a.findings.len(),
                a.worst(),
                one(&a, "M5_ZMP").value
            );
        }
    }
}

#[test]
fn lint_is_deterministic() {
    let ch = standard();
    let world = world_with(earth(), 0.7, &ch);
    let base = stand_root(&ch);
    let mut c = standing_clip(&ch, 45);
    // Something non-trivial: an eased hop.
    for (f, fr) in c.frames.iter_mut().enumerate() {
        let u = (f as f64 - 15.0) / 15.0;
        let z = if (0.0..=1.0).contains(&u) {
            0.3 * if u < 0.5 {
                smoothstep(2.0 * u)
            } else {
                smoothstep(2.0 - 2.0 * u)
            }
        } else {
            0.0
        };
        fr.root = Pose::from_translation(V3::new(0.0, 0.0, z)) * base;
    }
    c.contacts = [spans_all(&ch, 0, 15), spans_all(&ch, 30, 44)].concat();
    let header = Header::for_clip("hop", &world, &c, &LintOptions::default());
    let a = lint(&world, &ch, &c);
    let b = lint(&world, &ch, &c);
    assert_eq!(format_report(&a, &header), format_report(&b, &header));
    for (x, y) in a.findings.iter().zip(&b.findings) {
        assert_eq!(x.value.to_bits(), y.value.to_bits(), "{}", x.code);
        assert_eq!(x.message, y.message);
    }
    let text = format_report(&a, &header);
    for line in text.lines() {
        assert!(line.chars().count() <= 100, "line too long: {line}");
    }
    println!("{text}");
}

fn f(
    code: &str,
    sev: Severity,
    frames: Option<(i32, i32)>,
    value: f64,
    unit: &'static str,
    msg: &str,
    fix: Option<&str>,
) -> Finding {
    Finding {
        code: code.into(),
        severity: sev,
        subject: "hero".into(),
        frames,
        value,
        limit: 0.0,
        unit,
        message: msg.into(),
        fix: fix.map(Into::into),
        how: Provenance::Exact,
    }
}

#[test]
fn format_report_golden() {
    let report = Report {
        findings: vec![
            f(
                "LINT_KIN",
                Severity::Pass,
                None,
                120.0,
                "Hz",
                "kinematics cubic at 120 Hz (planned path)",
                None,
            ),
            f(
                "M1_SKATE_MEAN",
                Severity::Pass,
                None,
                0.2,
                "mm/frame",
                "mean skate",
                None,
            ),
            f(
                "M2_PENETRATION",
                Severity::Pass,
                Some((3, 3)),
                0.3,
                "cm",
                "pen",
                None,
            ),
            f(
                "M5_ZMP",
                Severity::Warn,
                Some((58, 63)),
                -1.6,
                "cm",
                "ZMP 1.6 cm outside the support polygon (would tip over)",
                Some("shift COM forward / step back"),
            ),
            f(
                "M8_GRF",
                Severity::Fail,
                Some((53, 55)),
                7.9,
                "BW",
                "peak ground reaction 7.9 BW in landing (bound 4.5); left knee nearly straight",
                Some("absorb >= 0.28 m (knee >= 55 deg)"),
            ),
            f(
                "M4_BALLISTIC",
                Severity::Fail,
                Some((41, 52)),
                38.0,
                "%BW",
                "COM accelerates 38%BW off gravity with no contact (jet-pack)",
                Some("use a gravity arc from f41: v0=(1.10,0.00,0.40)m/s"),
            ),
            f(
                "M13_TASK",
                Severity::Pass,
                Some((60, 60)),
                1.1,
                "cm",
                "task",
                None,
            ),
        ],
    };
    let header = Header {
        clip: "jump_down_box".into(),
        fps: 30.0,
        internal_hz: 120.0,
        gravity: V3::new(0.0, 0.0, -9.81),
        seed: 42,
    };
    let want = "\
MOTION LINT v2  clip=jump_down_box  120Hz->30fps  g=(0,0,-9.81)  seed=42  kin=cubic
FAIL M4 ballistic    f41-f52   COM accelerates 38%BW off gravity with no contact (jet-pack)
     -> use a gravity arc from f41: v0=(1.10,0.00,0.40)m/s
FAIL M8 grf          f53-f55   peak ground reaction 7.9 BW in landing (bound 4.5); left knee nearly
     straight
     -> absorb >= 0.28 m (knee >= 55 deg)
WARN M5 zmp          f58-f63   ZMP 1.6 cm outside the support polygon (would tip over)
     -> shift COM forward / step back
PASS M1 skate 0.2mm/f  M2 pen 3mm  M13 task 1.1cm
SCORE 0.23 (2 FAIL, 1 WARN)
";
    let got = format_report(&report, &header);
    println!("{got}");
    assert_eq!(got, want);
    let sv = summary_values(&report);
    assert_eq!(sv.skate_mm_per_frame, Some(0.2));
    assert_near(
        "penetration mm",
        sv.max_penetration_mm.unwrap_or(f64::NAN),
        3.0,
        1e-12,
    );
    assert_eq!(sv.min_zmp_margin_cm, Some(-1.6));
}
