//! Shared builders and FK measurements for the motion tests. Everything here measures the
//! output clip through `Skeleton::fk` only.
#![allow(dead_code, reason = "each motion test binary uses a different subset")]

use std::collections::BTreeMap;
use std::sync::Arc;

use forma_world::geom::SceneGeom;
use forma_world::mannequin::{bone_frame, mannequin};
use forma_world::math::{Pose, Quat, M3, V3};
use forma_world::motion::{plan, Action, Plan, PlanOptions, Speed, Target};
use forma_world::skeleton::{
    Character, ContactKind, ContactPoint, Joint, MotionClip, PhaseKind, Role, Skeleton,
};
use forma_world::types::{
    Body, BodyKind, ColliderShape, MassProps, PhysMaterial, Provenance, TriMeshData, World,
    WorldRules,
};

pub const G_MOON: f64 = 1.62;

/// Axis-aligned box spanning `lo..hi` (placed by `pose`), with its body origin at the box
/// centre so the mesh and its `Box` collider coincide.
pub fn box_body(name: &str, lo: V3, hi: V3, kind: BodyKind, pose: Pose) -> Body {
    // The body origin sits at the box centre so the mesh and the `Box` collider (centred on
    // the body origin by contract) coincide; `pose` still places the `lo..hi` box as before.
    let c = (lo + hi) * 0.5;
    let v = |i: usize| {
        V3::new(
            if i & 1 == 0 { lo.x } else { hi.x },
            if i & 2 == 0 { lo.y } else { hi.y },
            if i & 4 == 0 { lo.z } else { hi.z },
        ) - c
    };
    let verts: Vec<V3> = (0..8).map(v).collect();
    // Outward-wound faces.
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
    let half = (hi - lo) * 0.5;
    Body {
        name: name.to_string(),
        kind,
        mesh: Arc::new(TriMeshData {
            verts,
            tris,
            watertight: true,
        }),
        rest: pose * Pose::from_parts(c, Quat::IDENTITY),
        collider: ColliderShape::Box { half },
        mass: MassProps {
            mass: 0.0,
            volume: 8.0 * half.x * half.y * half.z,
            com_local: V3::ZERO,
            inertia_local: M3::IDENTITY,
            how: Provenance::Estimated {
                reason: "TEST".into(),
            },
        },
        material: PhysMaterial {
            name: "wood".into(),
            density: 600.0,
            friction: 0.6,
            restitution: 0.2,
            how: Provenance::Estimated {
                reason: "TEST".into(),
            },
        },
        notes: vec![],
    }
}

/// One static body made of several axis-aligned boxes `(lo, hi)` (like the verifier's
/// multi-box chairs and staircases).
pub fn multi_box(name: &str, boxes: &[(V3, V3)]) -> Body {
    let mut verts = Vec::new();
    let mut tris = Vec::new();
    for (lo, hi) in boxes {
        let one = box_body(name, *lo, *hi, BodyKind::Static, Pose::IDENTITY);
        let base = verts.len() as u32;
        verts.extend(one.mesh.verts.iter().copied());
        tris.extend(
            one.mesh
                .tris
                .iter()
                .map(|t| [t[0] + base, t[1] + base, t[2] + base]),
        );
    }
    let (lo, hi) = boxes.iter().fold(
        (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
        |(a, b), (l, h)| (a.min(*l), b.max(*h)),
    );
    let mut b = box_body(name, lo, hi, BodyKind::Static, Pose::IDENTITY);
    b.mesh = Arc::new(TriMeshData {
        verts,
        tris,
        watertight: true,
    });
    b
}

pub fn stat(name: &str, lo: V3, hi: V3) -> Body {
    box_body(name, lo, hi, BodyKind::Static, Pose::IDENTITY)
}

pub fn floor() -> Body {
    stat(
        "floor",
        V3::new(-10.0, -10.0, -0.2),
        V3::new(10.0, 10.0, 0.0),
    )
}

pub fn world(bodies: Vec<Body>, g: f64) -> World {
    World {
        rules: WorldRules {
            gravity: V3::new(0.0, 0.0, -g),
            ..Default::default()
        },
        bodies,
        characters: vec![],
        fps: 24.0,
        frame_start: 1,
    }
}

/// Mannequin standing at `(x, y, z)` facing +X (armature −Y rotated onto world +X).
pub fn man_at(x: f64, y: f64, z: f64) -> Character {
    mannequin(
        "man",
        1.75,
        70.0,
        Pose::from_parts(
            V3::new(x, y, z),
            Quat::from_rotation_z(std::f64::consts::FRAC_PI_2),
        ),
    )
}

/// A differently proportioned A-pose rig: extra root bone, no chest, arms 40° down,
/// arbitrary bone rolls, armature facing +X with Z up, toes as a separate joint.
pub fn rig_b(name: &str, root: Pose) -> Character {
    let h = 1.62;
    let mass = 55.0;
    struct S {
        name: &'static str,
        role: Option<Role>,
        parent: Option<usize>,
        head: V3,
        tail: V3,
        mf: f64,
        cf: f64,
        r: f64,
        roll: f64,
    }
    let v = |x: f64, y: f64, z: f64| V3::new(x * h, y * h, z * h);
    let (z_hip, z_knee, z_ankle) = (0.545, 0.300, 0.042);
    let z_sho = 0.815;
    let (ua, la, hand) = (0.180, 0.150, 0.100);
    let a = 40f64.to_radians();
    let mut s: Vec<S> = vec![
        S {
            name: "root",
            role: None,
            parent: None,
            head: v(0.0, 0.0, 0.0),
            tail: v(0.0, 0.1, 0.0),
            mf: 0.0,
            cf: 0.5,
            r: 0.0,
            roll: 0.0,
        },
        S {
            name: "pelvis",
            role: Some(Role::Hips),
            parent: Some(0),
            head: v(0.0, 0.0, z_hip),
            tail: v(0.0, 0.0, 0.63),
            mf: 0.142,
            cf: 0.5,
            r: 0.075,
            roll: 0.7,
        },
        S {
            name: "spine_01",
            role: Some(Role::Spine),
            parent: Some(1),
            head: v(0.0, 0.0, 0.63),
            tail: v(0.01, 0.0, z_sho),
            mf: 0.29,
            cf: 0.5,
            r: 0.08,
            roll: -1.1,
        },
        S {
            name: "neck_01",
            role: Some(Role::Neck),
            parent: Some(2),
            head: v(0.01, 0.0, z_sho),
            tail: v(0.015, 0.0, 0.875),
            mf: 0.0,
            cf: 0.5,
            r: 0.03,
            roll: 2.0,
        },
        S {
            name: "head",
            role: Some(Role::Head),
            parent: Some(3),
            head: v(0.015, 0.0, 0.875),
            tail: v(0.015, 0.0, 1.0),
            mf: 0.075,
            cf: 0.5,
            r: 0.055,
            roll: 0.3,
        },
    ];
    for (sy, l) in [(1.0, true), (-1.0, false)] {
        let base = s.len();
        let y0 = sy * 0.115;
        let dir = V3::new(0.0, sy * a.cos(), -a.sin());
        let sh = v(0.0, y0, z_sho - 0.01);
        let el = sh + dir * ua * h;
        let wr = el + dir * la * h;
        let tip = wr + dir * hand * h;
        let rl = |lr: Role, rr: Role| Some(if l { lr } else { rr });
        s.push(S {
            name: if l { "upperarm_l" } else { "upperarm_r" },
            role: rl(Role::LeftUpperArm, Role::RightUpperArm),
            parent: Some(2),
            head: sh,
            tail: el,
            mf: 0.028,
            cf: 0.577,
            r: 0.026,
            roll: 0.4 * sy,
        });
        s.push(S {
            name: if l { "lowerarm_l" } else { "lowerarm_r" },
            role: rl(Role::LeftLowerArm, Role::RightLowerArm),
            parent: Some(base),
            head: el,
            tail: wr,
            mf: 0.016,
            cf: 0.457,
            r: 0.021,
            roll: -0.9 * sy,
        });
        s.push(S {
            name: if l { "hand_l" } else { "hand_r" },
            role: rl(Role::LeftHand, Role::RightHand),
            parent: Some(base + 1),
            head: wr,
            tail: tip,
            mf: 0.006,
            cf: 0.5,
            r: 0.018,
            roll: 1.3,
        });
    }
    let mut feet = Vec::new();
    for (sy, l) in [(1.0, true), (-1.0, false)] {
        let base = s.len();
        let y = sy * 0.09;
        let rl = |lr: Role, rr: Role| Some(if l { lr } else { rr });
        s.push(S {
            name: if l { "thigh_l" } else { "thigh_r" },
            role: rl(Role::LeftUpperLeg, Role::RightUpperLeg),
            parent: Some(1),
            head: v(0.0, y, z_hip),
            tail: v(0.005, y, z_knee),
            mf: 0.145,
            cf: 0.41,
            r: 0.045,
            roll: -0.5 * sy,
        });
        s.push(S {
            name: if l { "calf_l" } else { "calf_r" },
            role: rl(Role::LeftLowerLeg, Role::RightLowerLeg),
            parent: Some(base),
            head: v(0.005, y, z_knee),
            tail: v(0.0, y, z_ankle),
            mf: 0.045,
            cf: 0.446,
            r: 0.03,
            roll: 0.8,
        });
        s.push(S {
            name: if l { "foot_l" } else { "foot_r" },
            role: rl(Role::LeftFoot, Role::RightFoot),
            parent: Some(base + 1),
            head: v(0.0, y, z_ankle),
            tail: v(0.085, y, 0.006),
            mf: 0.014,
            cf: 0.5,
            r: 0.02,
            roll: -2.2,
        });
        s.push(S {
            name: if l { "ball_l" } else { "ball_r" },
            role: rl(Role::LeftToes, Role::RightToes),
            parent: Some(base + 2),
            head: v(0.085, y, 0.006),
            tail: v(0.12, y, 0.006),
            mf: 0.0,
            cf: 0.5,
            r: 0.012,
            roll: 0.0,
        });
        feet.push((base + 2, base + 3, y));
    }
    let rest_world: Vec<Pose> = s
        .iter()
        .map(|b| bone_frame(b.head, b.tail) * Pose::from_rotation(Quat::from_rotation_y(b.roll)))
        .collect();
    let mut joints = Vec::new();
    let mut roles = BTreeMap::new();
    for (i, b) in s.iter().enumerate() {
        let rest_local = match b.parent {
            Some(p) => rest_world[p].inverse() * rest_world[i],
            None => rest_world[i],
        };
        let length = (b.tail - b.head).length();
        joints.push(Joint {
            name: b.name.into(),
            role: b.role,
            parent: b.parent,
            rest_local,
            length,
            mass: mass * b.mf,
            com_local: V3::new(0.0, length * b.cf, 0.0),
            radius: b.r * h,
        });
        if let Some(r) = b.role {
            roles.insert(r, i);
        }
    }
    let mut contacts = Vec::new();
    for (fj, tj, y) in feet {
        let mut add = |j: usize, p: V3, kind: ContactKind| {
            contacts.push(ContactPoint {
                joint: j,
                local: rest_world[j].inverse_transform_point(p),
                kind,
            });
        };
        add(fj, v(-0.035, y / h, 0.0), ContactKind::Heel);
        add(fj, v(0.085, y / h + 0.02, 0.0), ContactKind::Ball);
        add(fj, v(0.085, y / h - 0.02, 0.0), ContactKind::Ball);
        add(tj, v(0.125, y / h, 0.0), ContactKind::Toe);
    }
    let total: f64 = joints.iter().map(|j| j.mass).sum();
    for j in joints.iter_mut() {
        j.mass *= mass / total;
    }
    Character {
        name: name.into(),
        skeleton: Skeleton {
            joints,
            roles,
            contacts,
        },
        root_rest: root,
        height: h,
        leg_length: z_hip * h,
        forward: V3::X,
        mass_how: Provenance::Estimated {
            reason: "TEST".into(),
        },
        map_confidence: 1.0,
        notes: vec![],
    }
}

/// Up direction of a world (opposite gravity).
pub fn up(w: &World) -> V3 {
    (-w.rules.gravity).normalize()
}

pub fn fk_all(ch: &Character, clip: &MotionClip) -> Vec<Vec<Pose>> {
    clip.frames.iter().map(|f| ch.skeleton.fk(f)).collect()
}

/// Signed height of `p` above the highest surface under it (along −up), searching from
/// `reach` above it.
pub fn height_above(geom: &SceneGeom, up: V3, p: V3, reach: f64) -> Option<f64> {
    geom.raycast(p + up * reach, -up, 10.0).map(|h| h.t - reach)
}

#[derive(Debug, Default)]
pub struct ContactStats {
    /// Max distance of a planted point from its span anchor, m.
    pub drift: f64,
    /// Deepest contact point below a surface, any frame (positive = penetration), m.
    pub penetration: f64,
    /// Max |height| of a span anchor above its surface, m.
    pub anchor_gap: f64,
    pub spans: usize,
}

pub fn contact_stats(w: &World, ch: &Character, clip: &MotionClip) -> ContactStats {
    let geom = SceneGeom::statics(w);
    let u = up(w);
    let fk = fk_all(ch, clip);
    let mut st = ContactStats {
        spans: clip.contacts.len(),
        ..Default::default()
    };
    for sp in &clip.contacts {
        let c = &ch.skeleton.contacts[sp.point];
        for wf in &fk[sp.f0..=sp.f1] {
            let p = wf[c.joint].transform_point(c.local);
            st.drift = st.drift.max((p - sp.anchor).length());
        }
        if let Some(hh) = height_above(&geom, u, sp.anchor, 0.05) {
            st.anchor_gap = st.anchor_gap.max(hh.abs());
        }
    }
    for wf in &fk {
        for p in ch.skeleton.contact_positions(wf) {
            if let Some(hh) = height_above(&geom, u, p, 0.3) {
                st.penetration = st.penetration.max(-hh);
            }
        }
    }
    st
}

/// Largest per-frame change of any joint rotation channel, degrees, skipping frames whose
/// transition touches `skip`.
pub fn max_joint_jump(clip: &MotionClip, skip: &dyn Fn(usize) -> bool) -> (f64, usize, usize) {
    let mut worst = (0.0, 0, 0);
    for f in 1..clip.frames.len() {
        if skip(f) || skip(f - 1) {
            continue;
        }
        for j in 0..clip.frames[f].rot.len() {
            let d = clip.frames[f].rot[j]
                .dot(clip.frames[f - 1].rot[j])
                .abs()
                .min(1.0);
            let a = (2.0 * d.acos()).to_degrees();
            if a > worst.0 {
                worst = (a, f, j);
            }
        }
    }
    worst
}

/// Touchdown frames: the first frame of every contact span.
pub fn impact_frames(clip: &MotionClip) -> Vec<usize> {
    let mut v: Vec<usize> = clip.contacts.iter().map(|s| s.f0).collect();
    v.sort_unstable();
    v.dedup();
    v
}

pub fn coms(ch: &Character, clip: &MotionClip) -> Vec<V3> {
    fk_all(ch, clip)
        .iter()
        .map(|w| ch.skeleton.com(w))
        .collect()
}

pub fn phase_range(clip: &MotionClip, k: PhaseKind) -> Vec<(usize, usize)> {
    clip.phases
        .iter()
        .filter(|p| p.kind == k)
        .map(|p| (p.f0, p.f1))
        .collect()
}

/// Joints carrying a contact point of `kind` (heel/ball/toe → foot side).
pub fn side_of(ch: &Character, point: usize) -> usize {
    let j = ch.skeleton.contacts[point].joint;
    let lf = [Role::LeftFoot, Role::LeftToes].map(|r| ch.skeleton.joint(r));
    usize::from(!lf.contains(&Some(j)))
}

/// Footholds: distinct (side, surface, anchor cluster) plantings of a foot's heel/ball.
pub fn footholds(ch: &Character, clip: &MotionClip) -> Vec<(usize, String, usize, usize, V3)> {
    let mut out: Vec<(usize, String, usize, usize, V3)> = Vec::new();
    let mut spans: Vec<_> = clip
        .contacts
        .iter()
        .filter(|s| ch.skeleton.contacts[s.point].kind == ContactKind::Ball)
        .collect();
    spans.sort_by_key(|s| s.f0);
    for s in spans {
        let side = side_of(ch, s.point);
        let surf = s.surface.clone().unwrap_or_default();
        if let Some(o) = out.iter_mut().find(|o| {
            o.0 == side && o.1 == surf && (o.4 - s.anchor).length() < 0.15 && s.f0 <= o.3 + 1
        }) {
            o.3 = o.3.max(s.f1);
            continue;
        }
        out.push((side, surf, s.f0, s.f1, s.anchor));
    }
    out
}

/// Exact angle between two rotations, degrees.
pub fn qang(a: Quat, b: Quat) -> f64 {
    (2.0 * a.dot(b).abs().min(1.0).acos()).to_degrees()
}

pub fn print_notes(p: &Plan) {
    for n in &p.notes {
        println!("  note: {n}");
    }
    for f in &p.findings {
        println!(
            "  finding: {} {:?} {} {:.2}",
            f.code, f.severity, f.subject, f.value
        );
    }
}

/// Mannequin at `(x, y, z)` facing world yaw `yaw` (0 = +X).
pub fn man_yaw(x: f64, y: f64, z: f64, yaw: f64) -> Character {
    mannequin(
        "man",
        1.75,
        70.0,
        Pose::from_parts(
            V3::new(x, y, z),
            Quat::from_rotation_z(std::f64::consts::FRAC_PI_2 + yaw),
        ),
    )
}

pub const RISER: f64 = 0.17;
pub const TREAD: f64 = 0.28;
pub const STAIR_X0: f64 = 1.0;

/// Floor plus a 5-riser stair along +X: treads `stair_1..stair_4`, then the `landing`.
pub fn stairs_world(g: f64) -> World {
    let mut b = vec![floor()];
    for k in 1..=4 {
        let x0 = STAIR_X0 + (k - 1) as f64 * TREAD;
        b.push(stat(
            &format!("stair_{k}"),
            V3::new(x0, -0.7, -0.1),
            V3::new(x0 + TREAD, 0.7, k as f64 * RISER),
        ));
    }
    let x0 = STAIR_X0 + 4.0 * TREAD;
    b.push(stat(
        "landing",
        V3::new(x0, -0.7, -0.1),
        V3::new(x0 + 1.6, 0.7, 5.0 * RISER),
    ));
    world(b, g)
}

/// Convex hull (counter-clockwise) of 2D points.
pub fn hull2(mut p: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    p.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    p.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-12 && (a.1 - b.1).abs() < 1e-12);
    if p.len() < 3 {
        return p;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut h: Vec<(f64, f64)> = Vec::new();
    for pass in 0..2 {
        let start = h.len();
        let it: Vec<(f64, f64)> = if pass == 0 {
            p.clone()
        } else {
            p.iter().rev().cloned().collect()
        };
        for q in it {
            while h.len() >= start + 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
    }
    h
}

/// Signed distance of `q` inside a counter-clockwise convex polygon (positive = inside), m.
pub fn inside_margin(poly: &[(f64, f64)], q: (f64, f64)) -> f64 {
    if poly.len() < 3 {
        return f64::NEG_INFINITY;
    }
    let mut m = f64::INFINITY;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        let (ex, ey) = (b.0 - a.0, b.1 - a.1);
        let l = (ex * ex + ey * ey).sqrt().max(1e-12);
        m = m.min((ex * (q.1 - a.1) - ey * (q.0 - a.0)) / l);
    }
    m
}

/// Plane coordinates perpendicular to `up` (an orthonormal pair).
pub fn plane_axes(up: V3) -> (V3, V3) {
    let a = up.any_orthonormal_vector();
    (a, up.cross(a))
}

/// Per frame: the margin of the centre-of-mass projection inside the support polygon of every
/// active contact (skeleton spans plus the plan's derived spans), m; `None` when fewer than three
/// distinct support points (no polygon).
pub fn support_margins(w: &World, ch: &Character, p: &Plan) -> Vec<Option<f64>> {
    let u = up(w);
    let (ax, ay) = plane_axes(u);
    let fk = fk_all(ch, &p.clip);
    let mut out = Vec::new();
    for (f, wf) in fk.iter().enumerate() {
        let mut pts = Vec::new();
        for sp in p.clip.contacts.iter().filter(|s| s.f0 <= f && f <= s.f1) {
            let c = &ch.skeleton.contacts[sp.point];
            let q = wf[c.joint].transform_point(c.local);
            pts.push((q.dot(ax), q.dot(ay)));
        }
        for sp in p.derived_spans.iter().filter(|s| s.f0 <= f && f <= s.f1) {
            let c = &p.derived_points[sp.point];
            let q = wf[c.joint].transform_point(c.local);
            pts.push((q.dot(ax), q.dot(ay)));
        }
        let h = hull2(pts);
        let com = ch.skeleton.com(wf);
        out.push(if h.len() >= 3 {
            Some(inside_margin(&h, (com.dot(ax), com.dot(ay))))
        } else {
            None
        });
    }
    out
}

/// Measured outcome of a straight walk.
pub struct WalkOut {
    pub plan: Plan,
    pub speed: f64,
    pub cadence: f64,
}

/// Walk to `dest` and check every contact / speed / smoothness target, measured through FK.
pub fn walk_check(w: &World, ch: &Character, dest: V3, opts: &PlanOptions, label: &str) -> WalkOut {
    let acts = [Action::Walk {
        to: Target::Point(dest),
        speed: Speed::Auto,
    }];
    let p = plan(w, ch, &acts, opts).expect("plan");
    print_notes(&p);
    let st = contact_stats(w, ch, &p.clip);
    println!("{label}: {st:?}");
    assert!(st.drift <= 1e-3, "{label}: drift {:.3} mm", st.drift * 1e3);
    assert!(
        st.penetration <= 2e-3,
        "{label}: penetration {:.3} mm",
        st.penetration * 1e3
    );
    assert!(
        st.anchor_gap <= 2e-3,
        "{label}: anchor gap {:.3} mm",
        st.anchor_gap * 1e3
    );
    // Arrived: the centre of mass ends over the destination (measured in the ground plane).
    let u = up(w);
    let c = coms(ch, &p.clip);
    let end = *c.last().expect("non-empty");
    let off = end - dest;
    let miss = (off - u * off.dot(u)).length();
    println!("{label}: end com {end:?}, {miss:.3} m from the destination in the ground plane");
    assert!(
        miss < 0.15,
        "{label}: ended {miss:.3} m from the destination"
    );
    // Steady-state speed and cadence: middle half of the walk phase.
    let walk = phase_range(&p.clip, PhaseKind::Walk);
    let (f0, f1) = (walk[0].0, walk.last().expect("non-empty").1);
    let (a, b) = (f0 + (f1 - f0) / 4, f1 - (f1 - f0) / 4);
    let dt = (b - a) as f64 / p.clip.fps;
    let d = c[b] - c[a];
    let speed = (d - u * d.dot(u)).length() / dt;
    // One strike per foot and touchdown frame (a heel line can carry several points).
    let mut strikes: Vec<(usize, usize)> = p
        .clip
        .contacts
        .iter()
        .filter(|s| {
            ch.skeleton.contacts[s.point].kind == ContactKind::Heel
                && s.f0 > f0
                && s.f0 >= a
                && s.f0 < b
        })
        .map(|s| (side_of(ch, s.point), s.f0))
        .collect();
    strikes.sort_unstable();
    strikes.dedup();
    let heel_strikes = strikes.len();
    let cadence = heel_strikes as f64 / dt * 60.0;
    let g = p.gait.as_ref().expect("walk gait");
    println!("{label}: mean speed {speed:.3} m/s vs gait {:.3} m/s; cadence {cadence:.0}/min vs gait {:.0}/min", g.speed, g.cadence);
    assert!(
        (speed / g.speed - 1.0).abs() <= 0.10,
        "{label}: speed {speed:.3} vs {:.3}",
        g.speed
    );
    // Joint jumps outside impacts: frame pairs touching a touchdown frame are excluded.
    let impacts = impact_frames(&p.clip);
    let (jump, f, j) = max_joint_jump(&p.clip, &|f| impacts.contains(&f));
    let (raw, rf, rj) = max_joint_jump(&p.clip, &|_| false);
    println!("{label}: max joint jump {jump:.2} deg at frame {f} joint {j} (outside impacts); {raw:.2} at frame {rf} joint {rj} including impacts");
    assert!(jump <= 15.0, "{label}: joint jump {jump:.2} deg");
    // Heel and ball contacts present.
    let kinds: Vec<ContactKind> = p
        .clip
        .contacts
        .iter()
        .map(|s| ch.skeleton.contacts[s.point].kind)
        .collect();
    assert!(kinds.contains(&ContactKind::Heel) && kinds.contains(&ContactKind::Ball));
    WalkOut {
        plan: p,
        speed,
        cadence,
    }
}
