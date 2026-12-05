//! Hand-built worlds, characters and clips for the lint tests. Everything here uses only
//! the shared contracts (`mannequin`, `Skeleton::fk`, `Skeleton::com`) — never the planner
//! and never the lint itself — so expected values are computed independently.
#![allow(
    dead_code,
    reason = "each test binary uses a different subset of the helpers"
)]

use std::collections::BTreeMap;
use std::sync::Arc;

use forma_world::lint::{lint_clip, LintOptions};
use forma_world::mannequin::mannequin;
use forma_world::math::{Pose, Quat, M3, V3};
use forma_world::skeleton::{
    Character, ContactSpan, MotionClip, Phase, PhaseKind, PoseFrame, Role,
};
use forma_world::types::{
    Body, BodyKind, ColliderShape, Finding, MassProps, PhysMaterial, Provenance, Report, Severity,
    TriMeshData, World, WorldRules,
};

pub const FPS: f64 = 30.0;
pub const FRAME_START: i32 = 1;

/// Closed box mesh with outward-facing triangles, centred at the local origin.
pub fn box_mesh(half: V3) -> TriMeshData {
    let mut verts = Vec::new();
    for i in 0..8u32 {
        let x = if i & 1 != 0 { half.x } else { -half.x };
        let y = if i & 2 != 0 { half.y } else { -half.y };
        let z = if i & 4 != 0 { half.z } else { -half.z };
        verts.push(V3::new(x, y, z));
    }
    let tris = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    TriMeshData {
        verts,
        tris,
        watertight: true,
    }
}

pub fn box_body(name: &str, kind: BodyKind, half: V3, rest: Pose, mu: f64, mass: f64) -> Body {
    Body {
        name: name.to_string(),
        kind,
        mesh: Arc::new(box_mesh(half)),
        rest,
        collider: ColliderShape::Box { half },
        mass: MassProps {
            mass,
            volume: 8.0 * half.x * half.y * half.z,
            com_local: V3::ZERO,
            inertia_local: M3::IDENTITY,
            how: Provenance::Exact,
        },
        material: PhysMaterial {
            name: format!("mu{mu}"),
            density: 1000.0,
            friction: mu,
            restitution: 0.1,
            how: Provenance::Exact,
        },
        notes: vec![],
    }
}

/// A 20 m × 20 m × 1 m floor whose top face is the plane z = 0 (before `tilt`).
pub fn floor(mu: f64, tilt: Pose) -> Body {
    box_body(
        "floor",
        BodyKind::Static,
        V3::new(10.0, 10.0, 0.5),
        tilt * Pose::from_translation(V3::new(0.0, 0.0, -0.5)),
        mu,
        0.0,
    )
}

pub fn world_with(gravity: V3, mu: f64, ch: &Character) -> World {
    World {
        rules: WorldRules {
            gravity,
            ..Default::default()
        },
        bodies: vec![floor(mu, Pose::IDENTITY)],
        characters: vec![ch.clone()],
        fps: FPS,
        frame_start: FRAME_START,
    }
}

pub fn earth() -> V3 {
    V3::new(0.0, 0.0, -9.806_65)
}

pub fn moon() -> V3 {
    V3::new(0.0, 0.0, -1.62)
}

/// The standard test character: 1.75 m, 70 kg mannequin.
pub fn standard() -> Character {
    mannequin("std", 1.75, 70.0, Pose::IDENTITY)
}

/// A second character with different proportions: 1.80 m base, 85 kg, thighs ×1.15,
/// shanks ×1.10, upper arms ×0.90. Height, leg length and standing root are re-measured.
pub fn long_legged() -> Character {
    let mut ch = mannequin("long", 1.80, 85.0, Pose::IDENTITY);
    let sk = &mut ch.skeleton;
    let mut stretch = |seg: Role, child: Role, k: f64| {
        let (s, c) = (sk.roles[&seg], sk.roles[&child]);
        sk.joints[s].length *= k;
        sk.joints[s].com_local *= k;
        sk.joints[c].rest_local.translation *= k;
    };
    stretch(Role::LeftUpperLeg, Role::LeftLowerLeg, 1.15);
    stretch(Role::RightUpperLeg, Role::RightLowerLeg, 1.15);
    stretch(Role::LeftLowerLeg, Role::LeftFoot, 1.10);
    stretch(Role::RightLowerLeg, Role::RightFoot, 1.10);
    stretch(Role::LeftUpperArm, Role::LeftLowerArm, 0.90);
    stretch(Role::RightUpperArm, Role::RightLowerArm, 0.90);
    let rest = ch.skeleton.fk(&ch.skeleton.rest_frame(Pose::IDENTITY));
    let sole = sole_z(&ch, &rest);
    let head = ch.skeleton.roles[&Role::Head];
    let head_top = rest[head]
        .transform_point(V3::new(0.0, ch.skeleton.joints[head].length, 0.0))
        .z;
    let hip = rest[ch.skeleton.roles[&Role::LeftUpperLeg]].translation.z;
    ch.height = head_top - sole;
    ch.leg_length = hip - sole;
    ch
}

pub fn sole_z(ch: &Character, poses: &[Pose]) -> f64 {
    ch.skeleton
        .contact_positions(poses)
        .iter()
        .map(|p| p.z)
        .fold(f64::INFINITY, f64::min)
}

/// Rest poses in armature space.
pub fn rest_arm(ch: &Character) -> Vec<Pose> {
    ch.skeleton.fk(&ch.skeleton.rest_frame(Pose::IDENTITY))
}

/// Root that stands the character's soles on z = 0.
pub fn stand_root(ch: &Character) -> Pose {
    Pose::from_translation(V3::new(0.0, 0.0, -sole_z(ch, &rest_arm(ch))))
}

pub fn joint(ch: &Character, r: Role) -> usize {
    ch.skeleton.roles[&r]
}

/// Pose from armature-space rotation deltas: joint j ends with armature orientation
/// `E_j · A_j(rest)`. Joints without an explicit delta inherit their parent's delta, so
/// rotating a thigh carries the shank and foot unless they are given their own.
pub fn pose_with(ch: &Character, root: Pose, deltas: &[(usize, Quat)]) -> PoseFrame {
    let sk = &ch.skeleton;
    let rest = rest_arm(ch);
    let n = sk.joints.len();
    let explicit: BTreeMap<usize, Quat> = deltas.iter().copied().collect();
    let mut e = vec![Quat::IDENTITY; n];
    let mut frame = sk.rest_frame(root);
    for j in 0..n {
        let parent_e = sk.joints[j].parent.map_or(Quat::IDENTITY, |p| e[p]);
        e[j] = explicit.get(&j).copied().unwrap_or(parent_e);
        let a = rest[j].rotation;
        frame.rot[j] = (a.inverse() * parent_e.inverse() * e[j] * a).normalize();
    }
    frame
}

/// Contact spans for every contact point over `[f0, f1]`.
pub fn spans_all(ch: &Character, f0: usize, f1: usize) -> Vec<ContactSpan> {
    (0..ch.skeleton.contacts.len())
        .map(|p| ContactSpan {
            point: p,
            f0,
            f1,
            anchor: V3::ZERO,
            surface: Some("floor".into()),
        })
        .collect()
}

/// Contact spans for the points of one foot (`role` = LeftFoot / RightFoot, toes included).
pub fn spans_foot(ch: &Character, foot: Role, f0: usize, f1: usize) -> Vec<ContactSpan> {
    let sk = &ch.skeleton;
    let fj = sk.roles[&foot];
    (0..sk.contacts.len())
        .filter(|&p| {
            let j = sk.contacts[p].joint;
            j == fj || sk.joints[j].parent == Some(fj)
        })
        .map(|p| ContactSpan {
            point: p,
            f0,
            f1,
            anchor: V3::ZERO,
            surface: Some("floor".into()),
        })
        .collect()
}

pub fn clip(
    ch: &Character,
    frames: Vec<PoseFrame>,
    fps: f64,
    contacts: Vec<ContactSpan>,
    phases: Vec<Phase>,
) -> MotionClip {
    MotionClip {
        character: ch.name.clone(),
        fps,
        frame_start: FRAME_START,
        frames,
        contacts,
        phases,
        props: None,
        seed: 7,
    }
}

pub fn phase(kind: PhaseKind, f0: usize, f1: usize) -> Phase {
    Phase { kind, f0, f1 }
}

/// Standing still for `n` frames with both feet declared planted.
pub fn standing_clip(ch: &Character, n: usize) -> MotionClip {
    let root = stand_root(ch);
    let frames = vec![pose_with(ch, root, &[]); n];
    clip(
        ch,
        frames,
        FPS,
        spans_all(ch, 0, n - 1),
        vec![phase(PhaseKind::Stand, 0, n - 1)],
    )
}

pub fn lint(world: &World, ch: &Character, c: &MotionClip) -> Report {
    lint_clip(world, ch, c, &LintOptions::default())
}

pub fn with_code<'a>(r: &'a Report, code: &str) -> Vec<&'a Finding> {
    r.findings.iter().filter(|f| f.code == code).collect()
}

pub fn one<'a>(r: &'a Report, code: &str) -> &'a Finding {
    let v = with_code(r, code);
    assert!(!v.is_empty(), "no {code} finding in\n{}", dump(r));
    v.into_iter()
        .max_by(|a, b| a.severity.cmp(&b.severity))
        .expect("non-empty")
}

/// Worst severity of a metric family (`"M4"`), `None` when the family is absent.
pub fn family(r: &Report, fam: &str) -> Option<Severity> {
    r.findings
        .iter()
        .filter(|f| f.code.split('_').next() == Some(fam))
        .map(|f| f.severity)
        .max()
}

pub fn dump(r: &Report) -> String {
    r.findings
        .iter()
        .map(|f| {
            format!(
                "{:?} {} [{}] {:?} {:.4} {} (limit {:.3}) {}",
                f.severity, f.code, f.subject, f.frames, f.value, f.unit, f.limit, f.message
            )
        })
        .collect::<Vec<_>>()
        .join("\n")
}

/// Independent signed distance from `p` to the convex hull of `pts` (2-D), positive inside:
/// brute force over all point pairs whose line has every point on one side.
pub fn hull_margin_bruteforce(pts: &[[f64; 2]], p: [f64; 2]) -> f64 {
    let n = pts.len();
    let mut inside = true;
    let mut best = f64::INFINITY;
    for i in 0..n {
        for j in 0..n {
            if i == j {
                continue;
            }
            let (a, b) = (pts[i], pts[j]);
            let side = |q: [f64; 2]| (b[0] - a[0]) * (q[1] - a[1]) - (b[1] - a[1]) * (q[0] - a[0]);
            // Hull edge a→b (counter-clockwise): every point on the left or on the line.
            if pts.iter().all(|&q| side(q) >= -1e-12) {
                let ab = [b[0] - a[0], b[1] - a[1]];
                let l2 = ab[0] * ab[0] + ab[1] * ab[1];
                if l2 < 1e-18 {
                    continue;
                }
                let t = (((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / l2).clamp(0.0, 1.0);
                let d =
                    ((p[0] - a[0] - t * ab[0]).powi(2) + (p[1] - a[1] - t * ab[1]).powi(2)).sqrt();
                best = best.min(d);
                if side(p) < 0.0 {
                    inside = false;
                }
            }
        }
    }
    if inside {
        best
    } else {
        -best
    }
}

pub fn smoothstep(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// Bisection for a monotone scalar function on [lo, hi].
pub fn bisect(mut lo: f64, mut hi: f64, f: impl Fn(f64) -> f64) -> f64 {
    let flo = f(lo);
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if (f(mid) > 0.0) == (flo > 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// Pose leaning the rigid body forward by `phi` about the ankle line, feet kept flat.
pub fn lean_pose(ch: &Character, base: Pose, phi: f64) -> PoseFrame {
    let rest = rest_arm(ch);
    let ankle = base.transform_point(rest[joint(ch, Role::LeftFoot)].translation);
    let pivot = V3::new(0.0, ankle.y, ankle.z);
    let r = Quat::from_rotation_x(phi);
    let root = Pose::from_translation(pivot)
        * Pose::from_rotation(r)
        * Pose::from_translation(-pivot)
        * base;
    let inv = r.inverse();
    pose_with(
        ch,
        root,
        &[
            (joint(ch, Role::LeftFoot), inv),
            (joint(ch, Role::RightFoot), inv),
        ],
    )
}

/// World positions of the contact points and the COM of a frame.
pub fn contacts_and_com(ch: &Character, f: &PoseFrame) -> (Vec<V3>, V3) {
    let w = ch.skeleton.fk(f);
    (ch.skeleton.contact_positions(&w), ch.skeleton.com(&w))
}

pub fn assert_near(what: &str, got: f64, want: f64, tol: f64) {
    assert!(
        (got - want).abs() <= tol,
        "{what}: got {got:.6}, want {want:.6} ± {tol}"
    );
}
