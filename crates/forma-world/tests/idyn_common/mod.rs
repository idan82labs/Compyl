//! Hand-built static and dynamic clips for the idyn tests (shared contracts only).
#![allow(
    dead_code,
    reason = "each test binary uses a different subset of the helpers"
)]

use forma_world::idyn::{Model, ModelOptions};
use forma_world::math::{Pose, Quat, V3};
use forma_world::skeleton::{Character, MotionClip, PoseFrame, Role};

/// Pose with symmetric hip flexion `h`, knee flexion `k` and ankle angle `h − k` (feet
/// flat) and a forward trunk lean `trunk`, radians; the root is placed so the soles stay
/// where they are at rest.
pub fn squat_frame(ch: &Character, h: f64, k: f64, trunk: f64) -> PoseFrame {
    let model = Model::build(ch, &ModelOptions::new(V3::new(0.0, 0.0, -9.8))).expect("model");
    let sk = &ch.skeleton;
    let mut fr = sk.rest_frame(ch.root_rest);
    let rot = |role: Role, ang: f64, fr: &mut PoseFrame| {
        if let Some(b) = model.body_role(role) {
            let ax = model.bodies[b].anat.left;
            fr.rot[model.bodies[b].joint] = Quat::from_axis_angle(ax.normalize(), ang);
        }
    };
    // Hip flexion is a rotation about −left; knee flexion about +left; the ankle restores a
    // flat foot. A forward trunk lean is a rotation of the spine about +left.
    for (ul, ll, ft) in [
        (Role::LeftUpperLeg, Role::LeftLowerLeg, Role::LeftFoot),
        (Role::RightUpperLeg, Role::RightLowerLeg, Role::RightFoot),
    ] {
        rot(ul, -h, &mut fr);
        rot(ll, k, &mut fr);
        rot(ft, h - k, &mut fr);
    }
    rot(Role::Spine, trunk, &mut fr);
    // Keep the soles on the ground where they were at rest.
    let rest = sk.fk(&sk.rest_frame(ch.root_rest));
    let now = sk.fk(&fr);
    let heel = |w: &[Pose]| {
        let ps = sk.contact_positions(w);
        ps.iter().fold(V3::ZERO, |a, p| a + *p) / ps.len() as f64
    };
    let d = heel(&rest) - heel(&now);
    fr.root = Pose::from_parts(fr.root.translation + d, fr.root.rotation);
    fr
}

/// A clip of `n` frames at `fps` from a per-frame generator.
pub fn clip_of(ch: &Character, fps: f64, n: usize, f: impl Fn(usize) -> PoseFrame) -> MotionClip {
    MotionClip {
        character: ch.name.clone(),
        fps,
        frame_start: 1,
        frames: (0..n).map(f).collect(),
        contacts: vec![],
        phases: vec![],
        props: None,
        seed: 0,
    }
}

/// The `motion_support` boxes put a `ColliderShape::Box` (centred at the body origin by
/// contract) on a mesh that spans `lo..hi` in body coordinates, so the collider and the mesh
/// disagree unless the box is centred on the origin. Wrap the box in a `Compound` offset to
/// the mesh's AABB centre, which is what `world::colliders` produces for an off-centre mesh,
/// so a physics engine sees the same surface as the lint (which queries the mesh).
pub fn centred(mut b: forma_world::types::Body) -> forma_world::types::Body {
    use forma_world::types::ColliderShape;
    if let ColliderShape::Box { half } = b.collider {
        let (lo, hi) = b
            .mesh
            .verts
            .iter()
            .fold((V3::splat(f64::MAX), V3::splat(f64::MIN)), |(lo, hi), v| {
                (lo.min(*v), hi.max(*v))
            });
        let c = (lo + hi) * 0.5;
        if c.length() > 1e-12 {
            b.collider = ColliderShape::Compound(vec![(
                Pose::from_parts(c, Quat::IDENTITY),
                ColliderShape::Box { half },
            )]);
        }
    }
    b
}
