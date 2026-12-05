//! M1 skate, M2 penetration, M3 float, and auto-labelled contacts on an imported clip.

mod lint_common;

use forma_world::lint::contacts::auto_label;
use forma_world::lint::kin::{build, KinPath};
use forma_world::lint::scene::Scene;
use forma_world::lint::Thresholds;
use forma_world::math::{Pose, Quat, V3};
use forma_world::skeleton::{Character, PhaseKind, Role};
use forma_world::types::Severity;
use lint_common::*;

/// Standing clip whose planted left foot slides `d` metres (smoothstep) along +X.
fn skate_clip(ch: &Character, d: f64) -> forma_world::skeleton::MotionClip {
    let mut c = standing_clip(ch, 61);
    let foot = joint(ch, Role::LeftFoot);
    let a = rest_arm(ch)[foot].rotation;
    for (f, fr) in c.frames.iter_mut().enumerate() {
        let world = V3::new(d * smoothstep(f as f64 / 60.0), 0.0, 0.0);
        fr.loc[foot] = a.inverse().mul_vec3(world);
    }
    c
}

fn skate(ch: &Character) {
    let world = world_with(earth(), 0.7, ch);
    let r = lint(&world, ch, &skate_clip(ch, 0.05));
    let drift = with_code(&r, "M1_DRIFT")
        .into_iter()
        .find(|f| f.subject == "left foot")
        .unwrap_or_else(|| panic!("no left-foot drift\n{}", dump(&r)));
    assert_eq!(drift.severity, Severity::Fail);
    assert_near("drift cm", drift.value, 5.0, 0.1);
    let mean = one(&r, "M1_SKATE_MEAN").value;

    // The same defect on an imported clip (no contact annotations): auto-labelling keeps the
    // slowly sliding foot planted, so the drift and the verdict are unchanged.
    let mut bare = skate_clip(ch, 0.05);
    bare.contacts.clear();
    bare.phases.clear();
    let ri = lint(&world, ch, &bare);
    let di = with_code(&ri, "M1_DRIFT")
        .into_iter()
        .find(|f| f.subject == "left foot")
        .unwrap_or_else(|| panic!("no left-foot drift (imported)\n{}", dump(&ri)));
    assert_eq!(di.severity, Severity::Fail);
    assert_near("imported drift cm", di.value, 5.0, 0.1);

    let r2 = lint(&world, ch, &skate_clip(ch, 0.005));
    let d2 = one(&r2, "M1_DRIFT");
    assert_eq!(family(&r2, "M1"), Some(Severity::Pass), "\n{}", dump(&r2));
    assert_near("drift cm", d2.value, 0.5, 0.1);
    println!(
        "{}: 5 cm slide -> M1 drift {:.4} cm {:?} (imported {:.4} cm {:?}), mean {mean:.3} mm/f; \
         0.5 cm -> drift {:.4} cm {:?}, mean {:.3} mm/f",
        ch.name,
        drift.value,
        drift.severity,
        di.value,
        di.severity,
        d2.value,
        d2.severity,
        one(&r2, "M1_SKATE_MEAN").value
    );
}

#[test]
fn planted_foot_slide_is_measured_standard() {
    skate(&standard());
}

#[test]
fn planted_foot_slide_is_measured_long_legged() {
    skate(&long_legged());
}

/// Quintic ease: zero velocity and acceleration at both ends.
fn smootherstep(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    u * u * u * (u * (6.0 * u - 15.0) + 10.0)
}

fn shifted(ch: &Character, dz: f64) -> forma_world::skeleton::MotionClip {
    let mut c = standing_clip(ch, 31);
    for fr in &mut c.frames {
        fr.root = Pose::from_translation(V3::new(0.0, 0.0, dz)) * fr.root;
    }
    c
}

fn sink_and_float(ch: &Character) {
    let world = world_with(earth(), 0.7, ch);
    let r = lint(&world, ch, &shifted(ch, -0.03));
    let pen = one(&r, "M2_PENETRATION");
    assert_eq!(pen.severity, Severity::Fail);
    assert_near("penetration cm", pen.value, 3.0, 0.1);

    let r = lint(&world, ch, &shifted(ch, 0.04));
    let gap = one(&r, "M3_FLOAT");
    assert_eq!(gap.severity, Severity::Fail);
    assert_near("float cm", gap.value, 4.0, 0.1);
    let body = one(&r, "M3_BODY_FLOAT");
    assert_eq!(body.severity, Severity::Fail);
    assert_near("body float cm", body.value, 4.0, 0.1);
    println!(
        "{}: lowered 3 cm -> M2 {:.4} cm ({}); raised 4 cm -> M3 contact gap {:.4} cm, \
         whole-body float {:.4} cm",
        ch.name, pen.value, pen.message, gap.value, body.value
    );
}

#[test]
fn sinking_and_floating_are_measured_standard() {
    sink_and_float(&standard());
}

#[test]
fn sinking_and_floating_are_measured_long_legged() {
    sink_and_float(&long_legged());
}

/// A clean weight shift and right-foot lift, built from rigid leg rotations:
/// sway over the left foot (2.5 s, quintic), lift the right foot 3 cm (0.8 s, hip angle on a
/// smoothstep), hold, lower (0.8 s), sway back. The declared right-foot spans end/start at
/// the last/first frame whose sole clearance is within 5 mm (the R3 §4 contact height).
fn sway_lift(ch: &Character) -> forma_world::skeleton::MotionClip {
    let rest = rest_arm(ch);
    let base = stand_root(ch);
    let (lul, rul) = (
        joint(ch, Role::LeftUpperLeg),
        joint(ch, Role::RightUpperLeg),
    );
    let (lll, rll) = (
        joint(ch, Role::LeftLowerLeg),
        joint(ch, Role::RightLowerLeg),
    );
    let (lf, rf) = (joint(ch, Role::LeftFoot), joint(ch, Role::RightFoot));
    let hip = rest[lul].translation;
    let knee = rest[lll].translation;
    let ankle = rest[lf].translation;
    let (l1, l2) = ((knee - hip).length(), (ankle - knee).length());

    // Shank tilt that keeps the ankle under the hip for hip flexion `th`: L1 sin th = L2 sin phi.
    let phi_of = |th: f64| (l1 / l2 * th.sin()).clamp(-1.0, 1.0).asin();
    // Legs tilted by D, feet flat, the right leg flexed by `th` with a purely vertical lift.
    let frame = |d: Quat, th: f64| {
        let shift = (ankle - hip) - d.mul_vec3(ankle - hip);
        let root = Pose::from_translation(shift) * base;
        pose_with(
            ch,
            root,
            &[
                (lul, d),
                (rul, d * Quat::from_rotation_x(-th)),
                (rll, d * Quat::from_rotation_x(phi_of(th))),
                (lf, Quat::IDENTITY),
                (rf, Quat::IDENTITY),
            ],
        )
    };
    // Solve D so the COM sits over the left foot: sideways on its contact centroid, fore-aft
    // 5 cm ahead of the ankle (about 2.5 cm inside the narrow heel-to-ball kite of the sole,
    // with a small ankle lean that leaves room for the lift's dorsiflexion).
    let lpts: Vec<V3> = {
        let w = ch.skeleton.fk(&pose_with(ch, base, &[]));
        let all = ch.skeleton.contact_positions(&w);
        ch.skeleton
            .contacts
            .iter()
            .zip(all)
            .filter(|(c, _)| c.joint == lf || ch.skeleton.joints[c.joint].parent == Some(lf))
            .map(|(_, p)| p)
            .collect()
    };
    let com_of = |r: V3| contacts_and_com(ch, &frame(Quat::from_scaled_axis(r), 0.0)).1;
    let mut target = lpts.iter().fold(V3::ZERO, |a, p| a + *p) / lpts.len() as f64;
    target.y = ankle.y - 0.05;
    let mut r = V3::ZERO;
    for _ in 0..12 {
        let c = com_of(r);
        let e = [c.x - target.x, c.y - target.y];
        let h = 1e-5;
        let cx = com_of(r + V3::new(h, 0.0, 0.0));
        let cy = com_of(r + V3::new(0.0, h, 0.0));
        let j = [
            [(cx.x - c.x) / h, (cy.x - c.x) / h],
            [(cx.y - c.y) / h, (cy.y - c.y) / h],
        ];
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        let dx = (j[1][1] * e[0] - j[0][1] * e[1]) / det;
        let dy = (-j[1][0] * e[0] + j[0][0] * e[1]) / det;
        r -= V3::new(dx, dy, 0.0);
    }
    let d_star = Quat::from_scaled_axis(r);
    let lift_h = 0.03;
    let rise = |t: f64| l1 * (1.0 - t.cos()) + l2 * (1.0 - phi_of(t).cos());
    let th_max = bisect(0.0, 1.0, |t| rise(t) - lift_h);
    let theta = |f: f64| match f as usize {
        106..=129 => th_max * smoothstep((f - 105.0) / 24.0),
        130..=144 => th_max,
        145..=168 => th_max * (1.0 - smoothstep((f - 144.0) / 24.0)),
        _ => 0.0,
    };
    let lift = |f: f64| rise(theta(f));
    let off = (106..130)
        .find(|&f| lift(f as f64) > 0.005)
        .expect("lift crosses 5 mm")
        - 1;
    let on = (145..169)
        .find(|&f| lift(f as f64) <= 0.005)
        .expect("lower crosses 5 mm");
    let n = 274;
    let frames: Vec<_> = (0..n)
        .map(|f| {
            let f = f as f64;
            let sway = |u: f64| Quat::IDENTITY.slerp(d_star, smootherstep(u));
            match f as usize {
                0..=15 => frame(Quat::IDENTITY, 0.0),
                16..=90 => frame(sway((f - 15.0) / 75.0), 0.0),
                91..=105 => frame(d_star, 0.0),
                106..=168 => frame(d_star, theta(f)),
                169..=183 => frame(d_star, 0.0),
                184..=258 => frame(sway(1.0 - (f - 183.0) / 75.0), 0.0),
                _ => frame(Quat::IDENTITY, 0.0),
            }
        })
        .collect();
    let contacts = [
        spans_foot(ch, Role::LeftFoot, 0, n - 1),
        spans_foot(ch, Role::RightFoot, 0, off),
        spans_foot(ch, Role::RightFoot, on, n - 1),
    ]
    .concat();
    clip(
        ch,
        frames,
        FPS,
        contacts,
        vec![phase(PhaseKind::Stand, 0, n - 1)],
    )
}

fn imported_matches(ch: &Character) {
    let world = world_with(earth(), 0.7, ch);
    let annotated = sway_lift(ch);
    let ra = lint(&world, ch, &annotated);
    let mut stripped = annotated.clone();
    stripped.contacts.clear();
    stripped.phases.clear();
    let rs = lint(&world, ch, &stripped);
    assert!(rs.findings.iter().any(|f| f.code == "LINT_CONTACTS"));
    assert!(rs
        .findings
        .iter()
        .any(|f| f.code == "LINT_KIN" && f.message.contains("imported")));

    // Span boundaries.
    let np = ch.skeleton.contacts.len();
    let nf = stripped.frames.len();
    let track = build(&ch.skeleton, &stripped, 120.0, KinPath::Imported);
    let spans = auto_label(
        &track,
        &Scene::statics(&world),
        &Thresholds::default(),
        nf,
        np,
    );
    assert_eq!(spans.len(), annotated.contacts.len(), "{spans:?}");
    let mut worst = 0usize;
    for d in &annotated.contacts {
        let m = spans
            .iter()
            .filter(|s| s.point == d.point)
            .min_by_key(|s| s.f0.abs_diff(d.f0) + s.f1.abs_diff(d.f1))
            .unwrap_or_else(|| panic!("no auto span for point {}", d.point));
        let e = m.f0.abs_diff(d.f0).max(m.f1.abs_diff(d.f1));
        assert!(
            e <= 2,
            "point {}: declared {}-{}, auto {}-{}",
            d.point,
            d.f0,
            d.f1,
            m.f0,
            m.f1
        );
        worst = worst.max(e);
    }

    // Verdicts per metric family.
    let fams = [
        "M1", "M2", "M3", "M4", "M5", "M6", "M7", "M8", "M9", "M11", "M14",
    ];
    let va: Vec<_> = fams.iter().map(|f| family(&ra, f)).collect();
    let vs: Vec<_> = fams.iter().map(|f| family(&rs, f)).collect();
    assert_eq!(
        va,
        vs,
        "annotated\n{}\n---\nstripped\n{}",
        dump(&ra),
        dump(&rs)
    );
    assert!(
        ra.worst() == Severity::Pass,
        "the clean clip is not clean:\n{}",
        dump(&ra)
    );
    println!(
        "{}: {} auto spans, worst boundary error {worst} frames; verdicts {:?}; \
         ZMP min {:.2}/{:.2} cm, residual peak {:.2}/{:.2} %BW (annotated/auto)",
        ch.name,
        spans.len(),
        va,
        one(&ra, "M5_ZMP").value,
        one(&rs, "M5_ZMP").value,
        one(&ra, "M7_FORCE").value,
        one(&rs, "M7_FORCE").value,
    );
}

#[test]
fn imported_clip_auto_contacts_match_annotations_standard() {
    imported_matches(&standard());
}

#[test]
fn imported_clip_auto_contacts_match_annotations_long_legged() {
    imported_matches(&long_legged());
}
