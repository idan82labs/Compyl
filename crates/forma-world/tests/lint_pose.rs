//! M9 joint limits, M11 pops, M13 task targets and M14 gravity/scale consistency.

mod lint_common;

use forma_world::lint::{lint_clip, LintOptions, TargetGoal, TargetPoint, TaskTarget};
use forma_world::math::{Pose, Quat, V3};
use forma_world::skeleton::{Character, MotionClip, PhaseKind, PoseFrame, Role};
use forma_world::types::Severity;
use lint_common::*;

// ---------------------------------------------------------------- M9 joint limits

/// Static stance on the right leg; the free left leg takes `left` (armature-space deltas).
/// The right leg is tilted about its ankle so the COM sits over the right sole
/// (sideways on its contact centroid, 5 cm ahead of the ankle).
fn right_leg_stance(ch: &Character, left: &[(usize, Quat)]) -> PoseFrame {
    let rest = rest_arm(ch);
    let base = stand_root(ch);
    let (rul, rf) = (joint(ch, Role::RightUpperLeg), joint(ch, Role::RightFoot));
    let lul = joint(ch, Role::LeftUpperLeg);
    let (hip, ankle) = (rest[rul].translation, rest[rf].translation);
    let frame = |d: Quat| {
        let shift = (ankle - hip) - d.mul_vec3(ankle - hip);
        let mut deltas = vec![(rul, d), (rf, Quat::IDENTITY), (lul, Quat::IDENTITY)];
        deltas.extend_from_slice(left);
        pose_with(ch, Pose::from_translation(shift) * base, &deltas)
    };
    let pts: Vec<V3> = {
        let w = ch.skeleton.fk(&frame(Quat::IDENTITY));
        let all = ch.skeleton.contact_positions(&w);
        ch.skeleton
            .contacts
            .iter()
            .zip(all)
            .filter(|(c, _)| c.joint == rf || ch.skeleton.joints[c.joint].parent == Some(rf))
            .map(|(_, p)| p)
            .collect()
    };
    let mut target = pts.iter().fold(V3::ZERO, |a, p| a + *p) / pts.len() as f64;
    target.y = ankle.y - 0.05;
    let com_of = |r: V3| contacts_and_com(ch, &frame(Quat::from_scaled_axis(r))).1;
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
        r -= V3::new(
            (j[1][1] * e[0] - j[0][1] * e[1]) / det,
            (-j[1][0] * e[0] + j[0][0] * e[1]) / det,
            0.0,
        );
    }
    frame(Quat::from_scaled_axis(r))
}

fn one_leg_clip(ch: &Character, frame: PoseFrame) -> MotionClip {
    let n = 31;
    clip(
        ch,
        vec![frame; n],
        FPS,
        spans_foot(ch, Role::RightFoot, 0, n - 1),
        vec![phase(PhaseKind::Stand, 0, n - 1)],
    )
}

#[test]
fn knee_past_its_limit() {
    for ch in [standard(), long_legged()] {
        let world = world_with(earth(), 0.7, &ch);
        let lll = joint(&ch, Role::LeftLowerLeg);
        let lf = joint(&ch, Role::LeftFoot);

        // Control: the same stance with the free knee flexed 90°, within range.
        let ok = right_leg_stance(&ch, &[(lll, Quat::from_rotation_x(90f64.to_radians()))]);
        let r0 = lint(&world, &ch, &one_leg_clip(&ch, ok));
        assert_eq!(r0.worst(), Severity::Pass, "control stance\n{}", dump(&r0));

        let bad = right_leg_stance(
            &ch,
            &[
                (lll, Quat::from_rotation_x(165f64.to_radians())),
                (lf, Quat::from_rotation_x(165f64.to_radians())),
            ],
        );
        let r = lint(&world, &ch, &one_leg_clip(&ch, bad));
        let m9 = with_code(&r, "M9_JOINT")
            .into_iter()
            .find(|f| f.severity == Severity::Fail)
            .unwrap_or_else(|| panic!("no M9 FAIL\n{}", dump(&r)));
        assert_eq!(m9.subject, "left knee");
        assert_near("knee deg", m9.value, 165.0, 0.5);
        assert_near("knee limit", m9.limit, 135.0, 1e-9);
        assert!(m9.message.contains("by 30 deg"), "{}", m9.message);
        let others: Vec<_> = r
            .findings
            .iter()
            .filter(|f| f.severity != Severity::Pass && !std::ptr::eq(*f, m9))
            .map(|f| format!("{} {:?} {:.2}", f.code, f.severity, f.value))
            .collect();
        assert!(
            others.is_empty(),
            "other findings: {others:?}\n{}",
            dump(&r)
        );
        println!(
            "{}: knee 165 deg -> {:?} {} {:.3} deg (limit {:.0}): {}",
            ch.name, m9.severity, m9.subject, m9.value, m9.limit, m9.message
        );
    }
}

#[test]
fn missing_role_is_reported_not_guessed() {
    let mut ch = standard();
    ch.skeleton.roles.remove(&Role::LeftFoot);
    let world = world_with(earth(), 0.7, &ch);
    let r = lint(&world, &ch, &standing_clip(&ch, 31));
    let note = one(&r, "M9_ROLE_ABSENT");
    assert_eq!(note.severity, Severity::Pass);
    assert!(
        note.message.contains("left ankle (LeftFoot)"),
        "{}",
        note.message
    );
    println!("role removed -> {}: {}", note.code, note.message);
}

// ---------------------------------------------------------------- M11 pops

#[test]
fn single_frame_elbow_pop() {
    for ch in [standard(), long_legged()] {
        let world = world_with(earth(), 0.7, &ch);
        let mut c = standing_clip(&ch, 61);
        let fa = joint(&ch, Role::LeftLowerArm);
        c.frames[30] = pose_with(
            &ch,
            stand_root(&ch),
            &[(fa, Quat::from_rotation_x(-40f64.to_radians()))],
        );
        let r = lint(&world, &ch, &c);
        let pop = with_code(&r, "M11_POP")
            .into_iter()
            .find(|f| f.severity == Severity::Fail)
            .unwrap_or_else(|| panic!("no M11 FAIL\n{}", dump(&r)));
        // Clip frame 30 is host frame 31.
        assert_eq!(pop.frames, Some((31, 31)), "{}", pop.message);
        // Lint 2 measures a pop as the key's deviation from its neighbours' cubic
        // prediction (deg): a one-key glitch of θ reads θ at any frame rate. (Lint 1 read
        // the angular speed, θ·fps rad/s, which tied the metric to the sampling rate.)
        let want = 40.0;
        assert_near("pop deg", pop.value, want, 0.05);
        println!(
            "{}: 40 deg pop at clip f30 -> {} [{}] {:?} {:.3} deg (want {:.3}): {}",
            ch.name, pop.code, pop.subject, pop.frames, pop.value, want, pop.message
        );
    }
}

// ---------------------------------------------------------------- M13 task

#[test]
fn hand_misses_its_target() {
    for ch in [standard(), long_legged()] {
        let world = world_with(earth(), 0.7, &ch);
        let c = standing_clip(&ch, 31);
        let hand = joint(&ch, Role::LeftHand);
        let w = ch.skeleton.fk(&c.frames[30]);
        let at = w[hand].translation;
        let miss = V3::new(0.02, -0.04, 0.04);
        let miss = miss * (0.06 / miss.length());
        let opts = LintOptions {
            targets: vec![
                TaskTarget::hand(
                    "grab cup",
                    TargetPoint::Role {
                        role: Role::LeftHand,
                        local: V3::ZERO,
                    },
                    TargetGoal::Point(at + miss),
                    None,
                ),
                TaskTarget::hand(
                    "rest hand",
                    TargetPoint::Joint {
                        joint: hand,
                        local: V3::ZERO,
                    },
                    TargetGoal::Point(at),
                    None,
                ),
            ],
            ..LintOptions::default()
        };
        let r = lint_clip(&world, &ch, &c, &opts);
        let f = with_code(&r, "M13_TASK");
        let grab = f
            .iter()
            .find(|x| x.subject == "grab cup")
            .expect("grab cup");
        assert_eq!(grab.severity, Severity::Fail);
        assert_near("miss cm", grab.value, 6.0, 1e-6);
        let rest = f
            .iter()
            .find(|x| x.subject == "rest hand")
            .expect("rest hand");
        assert_eq!(rest.severity, Severity::Pass);
        println!(
            "{}: hand 6 cm off -> M13 {:.4} cm {:?}; on target -> {:.4} cm {:?}",
            ch.name, grab.value, grab.severity, rest.value, rest.severity
        );
    }
}

// ---------------------------------------------------------------- M14 scale

/// Rigid glide at `v` m/s along −Y for 2 s with a declared Walk phase and planted-foot
/// declarations. Only the COM speed matters to M14; the feet slide (M1 sees that).
fn glide(ch: &Character, v: f64) -> MotionClip {
    let n = 61;
    let base = stand_root(ch);
    let frames = (0..n)
        .map(|f| {
            let y = -v * f as f64 / FPS;
            pose_with(ch, Pose::from_translation(V3::new(0.0, y, 0.0)) * base, &[])
        })
        .collect();
    clip(
        ch,
        frames,
        FPS,
        spans_all(ch, 0, n - 1),
        vec![phase(PhaseKind::Walk, 0, n - 1)],
    )
}

#[test]
fn walking_speed_against_gravity() {
    for ch in [standard(), long_legged()] {
        let c = glide(&ch, 1.4);
        let fr = |g: V3| 1.4f64.powi(2) / (g.length() * ch.leg_length);
        let r_moon = lint(&world_with(moon(), 0.7, &ch), &ch, &c);
        let m = one(&r_moon, "M14_FROUDE");
        assert_eq!(m.severity, Severity::Fail, "\n{}", dump(&r_moon));
        assert_near("Fr moon", m.value, fr(moon()), 1e-3);
        let r_earth = lint(&world_with(earth(), 0.7, &ch), &ch, &c);
        let e = one(&r_earth, "M14_FROUDE");
        assert_eq!(e.severity, Severity::Pass, "\n{}", dump(&r_earth));
        assert_near("Fr earth", e.value, fr(earth()), 1e-3);
        println!(
            "{}: 1.4 m/s, L {:.4} m -> moon Fr {:.4} {:?} (expected {:.4}); earth Fr {:.4} {:?} \
             (expected {:.4}); M1 on the glide: {:?}",
            ch.name,
            ch.leg_length,
            m.value,
            m.severity,
            fr(moon()),
            e.value,
            e.severity,
            fr(earth()),
            family(&r_earth, "M1")
        );
    }
}
