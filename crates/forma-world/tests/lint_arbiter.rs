//! First-principles arbiter for the motion lint: identities that any correct centroidal
//! check must reproduce, with every expected value computed here from the contract skeleton
//! (`Skeleton::fk`, `Skeleton::com`) — never from the lint or the planner.
//!
//! * standing still ⇒ ground reaction = weight, ZMP = COM projection, no friction needed;
//! * a COM just past the toes needs no friction (no horizontal force) even though the ZMP is
//!   outside the feet — friction cannot move the centre of pressure of coplanar contacts;
//! * free flight ⇒ a = g, also when take-off and landing fall between 24 fps frames;
//! * a constant-velocity glide of a rigid body ⇒ zero net force (and it must still be
//!   flagged as skating);
//! * known-bad motion keeps failing (see `lint_dynamics.rs`, `lint_contact.rs`,
//!   `lint_pose.rs`).

mod lint_common;

use forma_world::math::{Pose, V3};
use forma_world::skeleton::PhaseKind;
use forma_world::types::Severity;
use lint_common::*;

#[test]
fn standing_still_reacts_with_the_weight_at_the_com_projection() {
    for ch in [standard(), long_legged()] {
        let world = world_with(earth(), 0.7, &ch);
        let c = standing_clip(&ch, 31);
        let r = lint(&world, &ch, &c);
        let (pts, com) = contacts_and_com(&ch, &c.frames[0]);
        let hull: Vec<[f64; 2]> = pts.iter().map(|p| [p.x, p.y]).collect();
        // Static: F = m·(0 − g) ⇒ |F| = 1 BW; ZMP = COM projection.
        let margin = hull_margin_bruteforce(&hull, [com.x, com.y]) * 100.0;
        let m5 = one(&r, "M5_ZMP");
        assert_near(
            "M5 margin = COM projection margin (cm)",
            m5.value,
            margin,
            0.01,
        );
        let m8 = one(&r, "M8_GRF");
        assert_near("M8 peak GRF (BW)", m8.value, 1.0, 1e-6);
        for code in ["M6_FRICTION", "M7_FORCE", "M7_MOMENT"] {
            for f in with_code(&r, code) {
                assert_eq!(f.severity, Severity::Pass, "{code}\n{}", dump(&r));
            }
        }
        if let Some(m6) = with_code(&r, "M6_FRICTION").first() {
            assert!(m6.value <= 1e-3, "standing needs no friction: {}", m6.value);
        }
        println!(
            "{}: standing GRF {:.6} BW, ZMP margin {:.3} cm (COM projection {:.3} cm)",
            ch.name, m8.value, m5.value, margin
        );
    }
}

#[test]
fn a_com_just_past_the_toes_needs_no_friction() {
    // Leaning statically so the COM is `d` past the toe line: the required wrench is the
    // weight alone (no horizontal force), so the required friction is exactly 0 — the ZMP is
    // outside the feet (M5), and no friction coefficient can change that for coplanar
    // contacts (tangential forces in the plane have no in-plane moment once force balance
    // holds).
    for ch in [standard(), long_legged()] {
        let world = world_with(earth(), 0.6, &ch);
        let base = stand_root(&ch);
        let (pts, _) = contacts_and_com(&ch, &pose_with(&ch, base, &[]));
        let toe_y = pts.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
        for d in [0.01, 0.03] {
            let target = toe_y - d;
            let phi = bisect(0.0, 0.8, |p| {
                contacts_and_com(&ch, &lean_pose(&ch, base, p)).1.y - target
            });
            let pose = lean_pose(&ch, base, phi);
            let mut c = standing_clip(&ch, 31);
            c.frames = vec![pose; 31];
            let r = lint(&world, &ch, &c);
            let m5 = one(&r, "M5_ZMP");
            assert_near("M5 cm", m5.value, -d * 100.0, 0.1);
            let worst_mu = with_code(&r, "M6_FRICTION")
                .iter()
                .map(|f| f.value)
                .fold(0.0, f64::max);
            let m6 = family(&r, "M6").unwrap_or(Severity::Pass);
            println!(
                "{}: COM {:.0} cm past the toes -> M5 {:.2} cm {:?}, M6 {:?} (mu_req {:.3})",
                ch.name,
                d * 100.0,
                m5.value,
                m5.severity,
                m6,
                worst_mu
            );
            assert_eq!(
                m6,
                Severity::Pass,
                "no horizontal force, no friction\n{}",
                dump(&r)
            );
            assert!(worst_mu <= 0.05, "required friction {worst_mu}");
        }
    }
}

/// Rigid body gliding at constant velocity `v` (m/s, world −Y = forward) with both feet
/// declared planted: zero acceleration ⇒ the required force is exactly the weight; the feet
/// slide, which M1 must flag.
#[test]
fn constant_velocity_glide_needs_no_net_force_but_skates() {
    let ch = standard();
    let world = world_with(earth(), 0.7, &ch);
    let base = stand_root(&ch);
    let n = 31;
    let v = 0.5;
    let frames = (0..n)
        .map(|f| {
            let y = -v * f as f64 / FPS;
            pose_with(
                &ch,
                Pose::from_translation(V3::new(0.0, y, 0.0)) * base,
                &[],
            )
        })
        .collect();
    let c = clip(
        &ch,
        frames,
        FPS,
        spans_all(&ch, 0, n - 1),
        vec![phase(PhaseKind::Stand, 0, n - 1)],
    );
    let r = lint(&world, &ch, &c);
    let m8 = one(&r, "M8_GRF");
    assert_near("glide GRF (BW)", m8.value, 1.0, 1e-6);
    for code in ["M5_ZMP", "M6_FRICTION", "M7_FORCE", "M7_MOMENT"] {
        for f in with_code(&r, code) {
            assert_eq!(f.severity, Severity::Pass, "{code}\n{}", dump(&r));
        }
    }
    assert_eq!(family(&r, "M1"), Some(Severity::Fail), "\n{}", dump(&r));
}

/// A rigid ballistic hop sampled at 24 fps whose take-off and landing fall *between* frames
/// (the clip's contact spans end/start at the frames bracketing them): the flight frames are
/// an exact parabola under g, so the ballistic check must pass on the clip, while an eased
/// (jet-pack) arc and an Earth parabola under lunar gravity must fail.
#[test]
fn flight_between_frames_at_24_fps() {
    let fps: f64 = 24.0;
    for ch in [standard(), long_legged()] {
        for (g, name) in [(earth(), "earth"), (moon(), "moon")] {
            let world = world_with(g, 0.7, &ch);
            let gl = g.length();
            let base = stand_root(&ch);
            // Take-off at t0 = 10.4 frames, landing at t1 = t0 + T (between frames).
            let t0 = 10.4 / fps;
            let tf: f64 = if name == "earth" { 0.42 } else { 1.05 };
            let t1 = t0 + tf;
            let n = ((t1 + 0.4) * fps).ceil() as usize;
            let shape = |t: f64, kind: u8| -> f64 {
                if t <= t0 || t >= t1 {
                    return 0.0;
                }
                let u = (t - t0) / tf;
                match kind {
                    0 => 0.5 * gl * (t - t0) * (t1 - t),
                    1 => {
                        let h = gl * tf * tf / 8.0;
                        if u < 0.5 {
                            h * smoothstep(2.0 * u)
                        } else {
                            h * smoothstep(2.0 - 2.0 * u)
                        }
                    }
                    _ => 0.5 * 9.80665 * (t - t0) * (t1 - t),
                }
            };
            let f_lo = (t0 * fps).floor() as usize;
            let f_ld = (t1 * fps).ceil() as usize;
            for (kind, label, want) in [
                (0u8, "parabola", Severity::Pass),
                (1, "eased arc", Severity::Fail),
                (
                    2,
                    "earth parabola",
                    if name == "earth" {
                        Severity::Pass
                    } else {
                        Severity::Fail
                    },
                ),
            ] {
                let frames = (0..n)
                    .map(|f| {
                        let z = shape(f as f64 / fps, kind);
                        pose_with(
                            &ch,
                            Pose::from_translation(V3::new(0.0, 0.0, z)) * base,
                            &[],
                        )
                    })
                    .collect();
                let c = clip(
                    &ch,
                    frames,
                    fps,
                    [spans_all(&ch, 0, f_lo), spans_all(&ch, f_ld, n - 1)].concat(),
                    vec![
                        phase(PhaseKind::Stand, 0, f_lo),
                        phase(PhaseKind::Flight, f_lo + 1, f_ld - 1),
                        phase(PhaseKind::Stand, f_ld, n - 1),
                    ],
                );
                let r = lint(&world, &ch, &c);
                let m4 = one(&r, "M4_BALLISTIC");
                println!(
                    "{} {name} {label}: M4 {:.2} {} {:?}",
                    ch.name, m4.value, m4.unit, m4.severity
                );
                assert_eq!(m4.severity, want, "{name} {label}\n{}", dump(&r));
            }
        }
    }
}
