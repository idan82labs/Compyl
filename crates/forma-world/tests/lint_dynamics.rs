//! M4 ballistic, M5 ZMP, M6 friction and M7 unilateral contact on hand-built motion.

mod lint_common;

use forma_world::math::{Pose, Quat, V3};
use forma_world::skeleton::{Character, MotionClip, PhaseKind, Role};
use forma_world::types::{Severity, World};
use lint_common::*;

// ---------------------------------------------------------------- M4 ballistic

/// Stand 0–15, flight 15–30 (T = 0.5 s) with apex `h`, stand 30–45. The body is rigid, so
/// the COM follows the root exactly. `eased` replaces the parabola with a smoothstep arc of
/// the same apex and duration.
fn jump(ch: &Character, h: f64, eased: bool) -> MotionClip {
    let base = stand_root(ch);
    let frames = (0..=45)
        .map(|f| {
            let z = if (15..=30).contains(&f) {
                let u = (f - 15) as f64 / 15.0;
                if eased {
                    if u <= 0.5 {
                        h * smoothstep(2.0 * u)
                    } else {
                        h * smoothstep(2.0 - 2.0 * u)
                    }
                } else {
                    4.0 * h * u * (1.0 - u)
                }
            } else {
                0.0
            };
            pose_with(ch, Pose::from_translation(V3::new(0.0, 0.0, z)) * base, &[])
        })
        .collect();
    let contacts = [spans_all(ch, 0, 15), spans_all(ch, 30, 45)].concat();
    let phases = vec![
        phase(PhaseKind::Stand, 0, 14),
        phase(PhaseKind::Flight, 15, 30),
        phase(PhaseKind::Stand, 31, 45),
    ];
    clip(ch, frames, FPS, contacts, phases)
}

/// Apex of a ballistic flight of 0.5 s under gravity `g`: H = |g|T²/8.
fn apex(g: V3) -> f64 {
    g.length() * 0.25 / 8.0
}

#[test]
fn ballistic_flight_earth_and_moon() {
    for ch in [standard(), long_legged()] {
        let w_earth = world_with(earth(), 0.7, &ch);
        let w_moon = world_with(moon(), 0.7, &ch);
        let cases = [
            (
                "earth parabola on earth",
                &w_earth,
                apex(earth()),
                false,
                Severity::Pass,
            ),
            (
                "eased arc on earth",
                &w_earth,
                apex(earth()),
                true,
                Severity::Fail,
            ),
            (
                "moon parabola on moon",
                &w_moon,
                apex(moon()),
                false,
                Severity::Pass,
            ),
            (
                "earth parabola on moon",
                &w_moon,
                apex(earth()),
                false,
                Severity::Fail,
            ),
            (
                "eased arc on moon",
                &w_moon,
                apex(moon()),
                true,
                Severity::Fail,
            ),
        ];
        for (name, world, h, eased, want) in cases {
            let r = lint(world, &ch, &jump(&ch, h, eased));
            let m4 = one(&r, "M4_BALLISTIC");
            assert_eq!(m4.severity, want, "{name}\n{}", dump(&r));
            if want == Severity::Pass {
                assert!(m4.value <= 5.0, "{name}: {}", m4.value);
            }
            println!(
                "{}: {name} (H {:.3} m) -> M4 {:.4} {} {:?}",
                ch.name, h, m4.value, m4.unit, m4.severity
            );
        }
    }
}

// ---------------------------------------------------------------- M5 ZMP

#[test]
fn lean_beyond_the_toes() {
    for ch in [standard(), long_legged()] {
        let world = world_with(earth(), 0.7, &ch);
        let base = stand_root(&ch);
        let (pts, _) = contacts_and_com(&ch, &pose_with(&ch, base, &[]));
        // Forward is −Y: the toe line is the smallest y of any contact point.
        let toe_y = pts.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
        let target = toe_y - 0.06;
        let phi = bisect(0.0, 0.8, |p| {
            contacts_and_com(&ch, &lean_pose(&ch, base, p)).1.y - target
        });
        let pose = lean_pose(&ch, base, phi);
        let (pts, com) = contacts_and_com(&ch, &pose);
        let hull: Vec<[f64; 2]> = pts.iter().map(|p| [p.x, p.y]).collect();
        let independent = hull_margin_bruteforce(&hull, [com.x, com.y]);
        let mut c = standing_clip(&ch, 31);
        c.frames = vec![pose; 31];
        let r = lint(&world, &ch, &c);
        let m5 = one(&r, "M5_ZMP");
        assert_eq!(m5.severity, Severity::Fail, "\n{}", dump(&r));
        assert_near("M5 cm", m5.value, -6.0, 0.1);
        assert_near("M5 vs independent", m5.value, independent * 100.0, 0.01);
        println!(
            "{}: lean {:.2} deg puts the COM 6 cm past the toes -> M5 {:.4} cm \
             (independent {:.4} cm) {:?}",
            ch.name,
            phi.to_degrees(),
            m5.value,
            independent * 100.0,
            m5.severity
        );
    }
}

// ---------------------------------------------------------------- M6 friction

/// Standing still facing down a slope with tan α = 0.5: static equilibrium needs μ = 0.5.
/// The body stays upright; the feet are plantarflexed by α to lie flat on the slope.
fn slope_case(ch: &Character, mu: f64) -> (World, MotionClip) {
    let alpha = 0.5f64.atan();
    let tilt = Quat::from_rotation_x(alpha);
    let mut world = world_with(earth(), mu, ch);
    world.bodies = vec![floor(mu, Pose::from_rotation(tilt))];
    let n = tilt.mul_vec3(V3::Z);
    let (lf, rf) = (joint(ch, Role::LeftFoot), joint(ch, Role::RightFoot));
    let feet = |root: Pose| pose_with(ch, root, &[(lf, tilt), (rf, tilt)]);
    let base = stand_root(ch);
    let (pts, _) = contacts_and_com(ch, &feet(base));
    let off = pts.iter().map(|p| n.dot(*p)).sum::<f64>() / pts.len() as f64;
    let root = Pose::from_translation(V3::new(0.0, 0.0, -off / n.z)) * base;
    let frame = feet(root);
    let mut c = standing_clip(ch, 31);
    c.frames = vec![frame; 31];
    (world, c)
}

#[test]
fn friction_on_a_slope() {
    for ch in [standard(), long_legged()] {
        let (world, c) = slope_case(&ch, 0.05);
        let (pts, _) = contacts_and_com(&ch, &c.frames[0]);
        let n = world.bodies[0].rest.rotation.mul_vec3(V3::Z);
        let flat = pts.iter().map(|p| n.dot(*p).abs()).fold(0.0, f64::max);
        assert!(flat < 1e-9, "feet not on the slope: {flat}");
        let r = lint(&world, &ch, &c);
        let lo = one(&r, "M6_FRICTION");
        assert_eq!(lo.severity, Severity::Fail, "\n{}", dump(&r));
        assert_near("required mu", lo.value, 0.5, 0.01);

        let (world, c) = slope_case(&ch, 0.8);
        let r = lint(&world, &ch, &c);
        let hi = one(&r, "M6_FRICTION");
        assert_eq!(hi.severity, Severity::Pass, "\n{}", dump(&r));
        assert_eq!(family(&r, "M5"), Some(Severity::Pass), "\n{}", dump(&r));
        assert_eq!(family(&r, "M7"), Some(Severity::Pass), "\n{}", dump(&r));
        println!(
            "{}: slope tan 0.5 -> mu 0.05: M6 needs {:.4} {:?}; mu 0.8: needs {:.4} {:?}, \
             ZMP {:.2} cm",
            ch.name,
            lo.value,
            lo.severity,
            hi.value,
            hi.severity,
            one(&r, "M5_ZMP").value
        );
    }
}

// ---------------------------------------------------------------- M7 unilateral

/// 120 fps crouch from a 10° knee-bent stance: the hips accelerate downward at 2g for
/// 3 frames (the ground would have to pull), then decelerate at 0.5g to rest.
fn fast_crouch(ch: &Character) -> MotionClip {
    let fps = 120.0;
    let g = earth().length();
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
    // Thigh forward by b, shank back by b (knee 2b, ankle b), feet flat and fixed.
    let leg = |b: f64| {
        let (t, s) = (Quat::from_rotation_x(-b), Quat::from_rotation_x(b));
        let ankle_moved = hip + t.mul_vec3(knee - hip) + s.mul_vec3(ankle - knee);
        (t, s, ankle - ankle_moved)
    };
    let frame = |b: f64| {
        let (t, s, shift) = leg(b);
        let root = Pose::from_translation(shift) * base;
        pose_with(
            ch,
            root,
            &[
                (lul, t),
                (rul, t),
                (lll, s),
                (rll, s),
                (lf, Quat::IDENTITY),
                (rf, Quat::IDENTITY),
            ],
        )
    };
    let b0 = 10f64.to_radians();
    let z0 = leg(b0).2.z;
    let bend_for = |d: f64| bisect(b0, 0.8, |b| (z0 - leg(b).2.z) - d);
    let tau = 3.0 / fps;
    let v0 = 2.0 * g * tau;
    let a_dec = 0.5 * g;
    let t_dec = v0 / a_dec;
    let drop = |t: f64| {
        if t <= 0.0 {
            0.0
        } else if t <= tau {
            g * t * t
        } else {
            let u = (t - tau).min(t_dec);
            g * tau * tau + v0 * u - 0.5 * a_dec * u * u
        }
    };
    let n = 60 + 3 + 12 + 30;
    let frames = (0..n)
        .map(|f| {
            let t = (f as f64 - 60.0) / fps;
            let d = drop(t);
            frame(if d > 0.0 { bend_for(d) } else { b0 })
        })
        .collect();
    clip(
        ch,
        frames,
        fps,
        spans_all(ch, 0, n - 1),
        vec![phase(PhaseKind::Stand, 0, n - 1)],
    )
}

#[test]
fn falling_faster_than_gravity_in_contact() {
    for ch in [standard(), long_legged()] {
        let world = world_with(earth(), 0.7, &ch);
        let c = fast_crouch(&ch);
        let r = lint(&world, &ch, &c);
        let u = one(&r, "M7_UNILATERAL");
        assert_eq!(u.severity, Severity::Fail, "\n{}", dump(&r));
        assert!(u.value > 50.0, "pull {}", u.value);
        // Frames of the 2g phase are clip frames 60–63 (host 61–64).
        let (f0, f1) = u.frames.expect("frames");
        assert!(f0 >= 60 && f1 <= 65, "frames {f0}-{f1}");
        println!(
            "{}: 2g crouch -> M7 unilateral pull {:.1} %BW {:?} at f{}-f{}; other non-pass: {}",
            ch.name,
            u.value,
            u.severity,
            f0,
            f1,
            r.findings
                .iter()
                .filter(|f| f.severity != Severity::Pass && f.code != "M7_UNILATERAL")
                .map(|f| format!("{} {:?} {:.2}", f.code, f.severity, f.value))
                .collect::<Vec<_>>()
                .join(", ")
        );
    }
}
