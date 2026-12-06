//! Deformation quality at standard poses (elbow and knee flexion 0–140°, shoulder abduction
//! 0–150°, hip flexion 0–110°, wrist twist ±80°): local volume change, self-intersection
//! depth, and candy-wrapper twist loss, for linear-blend and dual-quaternion skinning.
//!
//! Gates (stated before measuring, see `docs/world/figures.md` §5):
//! - volume change at the joint ≤ 10 % of the two adjacent segments' volume;
//! - self-intersection depth ≤ 25 mm at elbow/knee flexion ≥ 120° (soft-tissue contact zone,
//!   skinning has no collision response), ≤ 10 mm elsewhere;
//! - twist: forearm/wrist cross-section area retained ≥ 85 % at ±80°.

use crate::contact;
use crate::figure::Figure;
use crate::math::{Quat, V3};
use crate::measure;
use crate::rig;
use crate::segments::Segment;
use crate::skin::{self, Pose};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    Lbs,
    Dqs,
    /// Dual quaternion followed by the contact pass ([`crate::contact`]).
    Contact,
}

impl Method {
    pub fn code(self) -> &'static str {
        match self {
            Method::Lbs => "lbs",
            Method::Dqs => "dqs",
            Method::Contact => "contact",
        }
    }
    pub const ALL: [Method; 3] = [Method::Lbs, Method::Dqs, Method::Contact];
}

/// Per-figure data shared by every pose: triangles, neighbours, rest creases.
pub struct Deformer<'a> {
    pub f: &'a Figure,
    pub tris: Vec<[u32; 3]>,
    pub nb: Vec<Vec<u32>>,
    pub crease: Vec<bool>,
    /// Body segment of each vertex (dominant weight), for the contact pass.
    pub label: Vec<u8>,
    pub options: contact::ContactOptions,
}

impl<'a> Deformer<'a> {
    pub fn new(f: &'a Figure) -> Deformer<'a> {
        let tris = f.tris();
        Deformer {
            nb: contact::neighbours(f.positions.len(), &tris),
            crease: contact::rest_creases(&f.positions, &tris),
            label: (0..f.positions.len())
                .map(|v| {
                    let seg = f
                        .weights
                        .of(v)
                        .next()
                        .map(|(b, _)| f.skeleton.bones[b].segment)
                        .unwrap_or(Segment::Trunk);
                    crate::segments::ALL
                        .iter()
                        .position(|s| *s == seg)
                        .unwrap_or(1) as u8
                })
                .collect(),
            tris,
            f,
            options: contact::ContactOptions {
                preserve_volume: std::env::var_os("FORMA_FIGURE_NO_BULGE").is_none(),
                ..contact::ContactOptions::default()
            },
        }
    }

    /// Posed skin for a pose; `centre` is the moved joint (rest), used by the contact pass.
    pub fn deform(&self, pose: &Pose, method: Method, centre: V3) -> Vec<V3> {
        let mats = skin::matrices(&self.f.skeleton, pose);
        match method {
            Method::Lbs => skin::lbs(&self.f.positions, &self.f.weights, &mats),
            Method::Dqs => skin::dqs(&self.f.positions, &self.f.weights, &mats),
            Method::Contact => {
                let p = skin::dqs(&self.f.positions, &self.f.weights, &mats);
                // Bones moved by the pose (and their descendants) and the skin they own.
                let sk = &self.f.skeleton;
                let mut mv = vec![false; sk.bones.len()];
                for (i, b) in sk.bones.iter().enumerate() {
                    let own = pose.delta.get(i).is_some_and(|q| q.angle() > 1e-9);
                    mv[i] = own || b.parent.is_some_and(|p| mv[p]);
                }
                let moving: Vec<bool> = (0..self.f.positions.len())
                    .map(|v| self.f.weights.of(v).next().is_some_and(|(b, _)| mv[b]))
                    .collect();
                let mut out = contact::resolve(
                    &self.f.positions,
                    &p,
                    &self.tris,
                    &self.nb,
                    &self.crease,
                    &self.label,
                    &moving,
                    centre,
                    &self.options,
                )
                .pos;
                // The contact surface: skin the contact pass moved away from the blend.
                let frozen: Vec<bool> = out
                    .iter()
                    .zip(&p)
                    .map(|(a, b)| (*a - *b).length() > 5e-4)
                    .collect();
                // Folds repaired, local volume restored, contact settled, folds repaired again:
                // the repair keeps orientation, the volume step keeps the tissue.
                self.repair_inversions(&mut out, &mats);
                if self.options.preserve_volume {
                    for round in 0..1 {
                        self.restore_volumes(&mut out, &frozen, pose, &mats);
                        if round == 0 {
                            out = contact::resolve(
                                &self.f.positions,
                                &out,
                                &self.tris,
                                &self.nb,
                                &self.crease,
                                &self.label,
                                &moving,
                                centre,
                                &contact::ContactOptions {
                                    preserve_volume: false,
                                    ..self.options
                                },
                            )
                            .pos;
                        }
                        self.repair_inversions(&mut out, &mats);
                    }
                }
                out
            }
        }
    }

    /// Local volume at every bent joint (R = 0.6 × the longer adjacent segment): skin moved
    /// along its normals by `contact::restore_local_volume`; the contact surface (skin the
    /// contact pass moved away from the blend `p`) stays.
    fn restore_volumes(
        &self,
        out: &mut [V3],
        frozen: &[bool],
        pose: &Pose,
        mats: &[crate::math::Xform],
    ) {
        let sk = &self.f.skeleton;
        for (i, b) in sk.bones.iter().enumerate() {
            if pose.delta.get(i).is_none_or(|q| q.angle() < 1e-3) {
                continue;
            }
            // Segment lengths (joint to the next joint: the asset splits limbs
            // into two bones), this bone's segment and the one it hangs from.
            let seg_len = |j: usize| -> f64 {
                let seg = sk.bones[j].segment;
                let mut k = j;
                while let Some(c) = sk
                    .bones
                    .iter()
                    .position(|c| c.parent == Some(k) && c.segment == seg)
                {
                    k = c;
                }
                (sk.bones[k].tail - sk.bones[j].head).length()
            };
            let first_of = |j: usize| -> usize {
                let mut k = j;
                while let Some(p) = sk.bones[k].parent {
                    if sk.bones[p].segment != sk.bones[j].segment {
                        break;
                    }
                    k = p;
                }
                k
            };
            let up = b.parent.map_or(0.0, |pp| seg_len(first_of(pp)));
            let r = 0.6 * seg_len(i).max(up).max(0.2);
            let c1 = mats[i].apply(b.head);
            contact::restore_local_volume(
                &self.f.positions,
                out,
                &self.tris,
                b.head,
                c1,
                r,
                frozen,
            );
        }
    }

    /// Inverted skin, repaired by local shape matching: every corner triangle of a quad whose
    /// posed normal has turned more than 90° from its rest normal under the rigid rotation of
    /// the dominant bone (of its first vertex by weight order and by largest weight) is pulled
    /// toward its rest shape rotated by that bone and placed at its current centroid —
    /// orientation and size come back, the centroid (and so the local volume) stays. Half
    /// steps, at most 100 passes; returns how many triangles remain inverted.
    pub fn repair_inversions(&self, pos: &mut [V3], mats: &[crate::math::Xform]) -> usize {
        let rest = &self.f.positions;
        let w = &self.f.weights;
        let first: Vec<usize> = (0..rest.len())
            .map(|v| w.of(v).next().map_or(0, |x| x.0))
            .collect();
        let most: Vec<usize> = (0..rest.len())
            .map(|v| {
                w.of(v)
                    .max_by(|a, b| a.1.total_cmp(&b.1))
                    .map_or(0, |x| x.0)
            })
            .collect();
        let corners = |q: &[u32; 4]| -> [[usize; 3]; 6] {
            let q = q.map(|k| k as usize);
            [
                [q[0], q[1], q[2]],
                [q[0], q[2], q[3]],
                [q[0], q[1], q[3]],
                [q[1], q[2], q[3]],
                [q[1], q[2], q[0]],
                [q[2], q[3], q[0]],
            ]
        };
        let bad = |pos: &[V3], t: &[usize; 3]| -> Option<usize> {
            let n0 = (rest[t[1]] - rest[t[0]]).cross(rest[t[2]] - rest[t[0]]);
            let n1 = (pos[t[1]] - pos[t[0]]).cross(pos[t[2]] - pos[t[0]]);
            [first[t[0]], most[t[0]]]
                .into_iter()
                .find(|&b| mats[b].apply_vec(n0).dot(n1) < 0.0)
        };
        let mut left = 0;
        for _ in 0..100 {
            let mut sum = vec![V3::ZERO; pos.len()];
            let mut cnt = vec![0u32; pos.len()];
            left = 0;
            for q in &self.f.quads {
                for t in corners(q) {
                    let Some(b) = bad(pos, &t) else { continue };
                    left += 1;
                    let cr = (rest[t[0]] + rest[t[1]] + rest[t[2]]) / 3.0;
                    let cp = (pos[t[0]] + pos[t[1]] + pos[t[2]]) / 3.0;
                    for &v in &t {
                        sum[v] += cp + mats[b].apply_vec(rest[v] - cr);
                        cnt[v] += 1;
                    }
                }
            }
            if left == 0 {
                break;
            }
            for v in 0..pos.len() {
                if cnt[v] > 0 {
                    pos[v] = pos[v] * 0.5 + sum[v] / f64::from(cnt[v]) * 0.5;
                }
            }
        }
        left
    }

    /// Inverted triangles: a triangle whose posed normal has turned more than 90° from its
    /// rest normal carried by the rigid rotation of its first vertex's dominant bone (folded
    /// skin at a deep bend). Their vertices move to the mean of their one-ring, a few
    /// passes, until none is left (at most 30 passes); returns how many remain.
    pub fn untangle(&self, pos: &mut [V3], mats: &[crate::math::Xform]) -> usize {
        let rest = &self.f.positions;
        let dom: Vec<usize> = (0..rest.len())
            .map(|v| {
                self.f
                    .weights
                    .of(v)
                    .max_by(|a, b| a.1.total_cmp(&b.1))
                    .map_or(0, |(b, _)| b)
            })
            .collect();
        // Every corner triangle of every quad (both diagonals), against the rigid rotation of
        // the first vertex's and the corner's dominant bones.
        let quads = &self.f.quads;
        let flipped = |pos: &[V3]| -> Vec<[usize; 3]> {
            let mut out = Vec::new();
            for q in quads {
                let q = q.map(|k| k as usize);
                for c in 0..4 {
                    let (a, b, d) = (q[c], q[(c + 1) % 4], q[(c + 3) % 4]);
                    let n0 = (rest[b] - rest[a]).cross(rest[d] - rest[a]);
                    let n1 = (pos[b] - pos[a]).cross(pos[d] - pos[a]);
                    if mats[dom[a]].apply_vec(n0).dot(n1) < 0.0
                        || mats[dom[q[0]]].apply_vec(n0).dot(n1) < 0.0
                    {
                        out.push([a, b, d]);
                    }
                }
            }
            out
        };
        let mut bad = flipped(pos);
        for _ in 0..30 {
            if bad.is_empty() {
                break;
            }
            let mut verts: Vec<usize> = bad.iter().flatten().copied().collect();
            verts.sort_unstable();
            verts.dedup();
            let snapshot = pos.to_vec();
            for v in verts {
                let nb = &self.nb[v];
                if nb.is_empty() {
                    continue;
                }
                let m =
                    nb.iter().fold(V3::ZERO, |s, &k| s + snapshot[k as usize]) / nb.len() as f64;
                pos[v] = snapshot[v] * 0.3 + m * 0.7;
            }
            bad = flipped(pos);
        }
        bad.len()
    }

    /// Deepest self-penetration near `centre`, rest creases excluded.
    pub fn depth(&self, posed: &[V3], centre: V3) -> f64 {
        contact::depth(
            &self.f.positions,
            posed,
            &self.tris,
            &self.crease,
            &self.label,
            centre,
            0.15,
        )
    }
}

/// Rest-pose centre of the joint a motion moves.
pub fn centre_of(f: &Figure, m: Motion) -> V3 {
    setup(f, m).centre
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Motion {
    ElbowFlexion,
    KneeFlexion,
    ShoulderAbduction,
    HipFlexion,
    WristTwist,
}

impl Motion {
    pub fn code(self) -> &'static str {
        match self {
            Motion::ElbowFlexion => "elbow_flex",
            Motion::KneeFlexion => "knee_flex",
            Motion::ShoulderAbduction => "shoulder_abd",
            Motion::HipFlexion => "hip_flex",
            Motion::WristTwist => "wrist_twist",
        }
    }
    /// The standard angles, degrees.
    pub fn angles(self) -> &'static [f64] {
        match self {
            Motion::ElbowFlexion | Motion::KneeFlexion => &[0.0, 35.0, 70.0, 105.0, 140.0],
            Motion::ShoulderAbduction => &[0.0, 50.0, 100.0, 150.0],
            Motion::HipFlexion => &[0.0, 55.0, 110.0],
            Motion::WristTwist => &[-80.0, -40.0, 0.0, 40.0, 80.0],
        }
    }
    pub const ALL: [Motion; 5] = [
        Motion::ElbowFlexion,
        Motion::KneeFlexion,
        Motion::ShoulderAbduction,
        Motion::HipFlexion,
        Motion::WristTwist,
    ];
}

/// One measured pose.
#[derive(Clone, Debug)]
pub struct Sample {
    pub motion: Motion,
    pub method: Method,
    /// Anatomical angle, degrees.
    pub angle: f64,
    /// Volume change, % of the adjacent segments' volume.
    pub dvol_pct: f64,
    /// Deepest skin vertex inside the body, metres (0 = none).
    pub penetration: f64,
    /// Smallest cross-section area ratio posed/rest along the twisted segment (twist only).
    pub twist_area: Option<f64>,
    /// Posed bounds finite and every normal finite and non-degenerate.
    pub valid: bool,
}

impl Sample {
    /// Gate check (see module docs).
    pub fn passes(&self) -> bool {
        let pen_limit = match self.motion {
            Motion::ElbowFlexion | Motion::KneeFlexion if self.angle >= 120.0 => 0.025,
            _ => 0.010,
        };
        self.valid
            && self.dvol_pct.abs() <= 10.0
            && self.penetration <= pen_limit
            && self.twist_area.is_none_or(|a| a >= 0.85)
    }
}

struct Setup {
    bone: usize,
    axis: V3,
    /// Rotation for anatomical angle `a` is `a − rest_angle` about `axis`.
    rest_angle: f64,
    centre: V3,
    adjacent: [Segment; 2],
}

fn bone(f: &Figure, name: &str) -> usize {
    f.skeleton.index(name).unwrap_or(0)
}

fn setup(f: &Figure, m: Motion) -> Setup {
    let b = |n: &str| &f.skeleton.bones[bone(f, n)];
    let fwd = V3::new(0.0, -1.0, 0.0);
    match m {
        Motion::ElbowFlexion => {
            let h = (b("lowerarm01.L").head - b("upperarm01.L").head).normalize_or(-V3::Z);
            let fa = (b("wrist.L").head - b("lowerarm01.L").head).normalize_or(-V3::Z);
            Setup {
                bone: bone(f, "lowerarm01.L"),
                axis: h.cross(fwd).normalize_or(V3::X),
                rest_angle: h.dot(fa).clamp(-1.0, 1.0).acos().to_degrees(),
                centre: b("lowerarm01.L").head,
                adjacent: [Segment::UpperArmL, Segment::ForearmL],
            }
        }
        Motion::KneeFlexion => {
            let t = (b("lowerleg01.L").head - b("upperleg01.L").head).normalize_or(-V3::Z);
            let s = (b("foot.L").head - b("lowerleg01.L").head).normalize_or(-V3::Z);
            Setup {
                bone: bone(f, "lowerleg01.L"),
                axis: t.cross(-fwd).normalize_or(V3::X),
                rest_angle: t.dot(s).clamp(-1.0, 1.0).acos().to_degrees(),
                centre: b("lowerleg01.L").head,
                adjacent: [Segment::ThighL, Segment::ShankL],
            }
        }
        Motion::ShoulderAbduction => {
            let h = (b("lowerarm01.L").head - b("upperarm01.L").head).normalize_or(-V3::Z);
            // Abduction in the coronal plane from hanging (−Z) toward lateral (+X).
            let rest = h.x.atan2(-h.z).to_degrees();
            Setup {
                bone: bone(f, "upperarm01.L"),
                axis: -V3::Y,
                rest_angle: rest,
                centre: b("upperarm01.L").head,
                adjacent: [Segment::UpperArmL, Segment::Trunk],
            }
        }
        Motion::HipFlexion => {
            let d = (b("lowerleg01.L").head - b("upperleg01.L").head).normalize_or(-V3::Z);
            Setup {
                bone: bone(f, "upperleg01.L"),
                axis: d.cross(fwd).normalize_or(V3::X),
                rest_angle: (-d.y).atan2(-d.z).to_degrees(),
                centre: b("upperleg01.L").head,
                adjacent: [Segment::ThighL, Segment::Trunk],
            }
        }
        Motion::WristTwist => {
            let fa = (b("wrist.L").head - b("lowerarm01.L").head).normalize_or(-V3::Z);
            Setup {
                bone: bone(f, "wrist.L"),
                axis: fa,
                rest_angle: 0.0,
                centre: b("wrist.L").head,
                adjacent: [Segment::ForearmL, Segment::HandL],
            }
        }
    }
}

/// The pose for an anatomical angle.
pub fn pose_for(f: &Figure, m: Motion, angle: f64) -> Pose {
    let s = setup(f, m);
    let mut p = Pose::rest(f.skeleton.bones.len());
    p.delta[s.bone] = Quat::from_axis_angle(s.axis, (angle - s.rest_angle).to_radians());
    p
}

/// Rest anatomical angle of a motion (to report what the rest pose is).
pub fn rest_angle(f: &Figure, m: Motion) -> f64 {
    setup(f, m).rest_angle
}

/// Distance from a point to a triangle.
pub fn point_tri_dist(p: V3, a: V3, b: V3, c: V3) -> f64 {
    // Ericson, Real-Time Collision Detection §5.1.5.
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.length();
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return bp.length();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (p - (a + ab * v)).length();
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return cp.length();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (p - (a + ac * w)).length();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (p - (b + (c - b) * w)).length();
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    (p - (a + ab * v + ac * w)).length()
}

/// Deepest penetration of skin vertices within `radius` of `centre` into the posed body.
/// Vertices already in contact at rest (asset creases) are excluded; the rest count is
/// reported separately by [`rest_contacts`].
pub fn penetration(rest: &[V3], posed: &[V3], tris: &[[u32; 3]], centre: V3, radius: f64) -> f64 {
    let normals = skin::normals(posed, tris);
    let rest_n = skin::normals(rest, tris);
    let near: Vec<usize> = (0..tris.len())
        .filter(|&t| {
            tris[t]
                .iter()
                .any(|&v| (rest[v as usize] - centre).length() < radius * 1.5)
        })
        .collect();
    let mut worst = 0.0f64;
    for (v, p) in posed.iter().enumerate() {
        if (rest[v] - centre).length() > radius {
            continue;
        }
        let q = *p + normals[v] * 1e-3;
        if !rig::inside_fast(q, posed, tris) {
            continue;
        }
        if rig::inside(rest[v] + rest_n[v] * 1e-3, rest, tris) {
            continue;
        }
        // Depth: distance to the nearest triangle far from this vertex at rest (the surface
        // it went through).
        let mut d = f64::INFINITY;
        for &t in &near {
            let tri = tris[t];
            if tri
                .iter()
                .any(|&u| (rest[u as usize] - rest[v]).length() < 0.03)
            {
                continue;
            }
            d = d.min(point_tri_dist(
                *p,
                posed[tri[0] as usize],
                posed[tri[1] as usize],
                posed[tri[2] as usize],
            ));
        }
        if d.is_finite() {
            worst = worst.max(d);
        }
    }
    worst
}

/// Skin vertices whose outward offset (1 mm) is inside the body at rest: asset creases.
pub fn rest_contacts(pos: &[V3], tris: &[[u32; 3]]) -> usize {
    let n = skin::normals(pos, tris);
    (0..pos.len())
        .filter(|&v| rig::inside_fast(pos[v] + n[v] * 1e-3, pos, tris))
        .count()
}

/// Smallest ratio of posed/rest cross-section area over planes normal to `axis` through
/// `centre + axis·s`, `s` in `[s0, s1]`, using triangles of the given segments.
fn twist_area(
    f: &Figure,
    posed: &[V3],
    centre: V3,
    axis: V3,
    s0: f64,
    s1: f64,
    segs: &[Segment],
) -> f64 {
    let seg = |v: u32| {
        f.weights
            .of(v as usize)
            .next()
            .map(|(b, _)| f.skeleton.bones[b].segment)
            .unwrap_or(Segment::Trunk)
    };
    let tris: Vec<[u32; 3]> = f
        .tris()
        .into_iter()
        .filter(|t| t.iter().all(|&v| segs.contains(&seg(v))))
        .collect();
    let (u, w) = {
        let a = if axis.x.abs() < 0.9 { V3::X } else { V3::Y };
        let u = (a - axis * a.dot(axis)).normalize_or(V3::X);
        (u, axis.cross(u))
    };
    let area = |pos: &[V3], s: f64| -> f64 {
        let c = centre + axis * s;
        let mut pts = Vec::new();
        for t in &tris {
            for k in 0..3 {
                let a = pos[t[k] as usize] - c;
                let b = pos[t[(k + 1) % 3] as usize] - c;
                let (da, db) = (a.dot(axis), b.dot(axis));
                if da * db < 0.0 {
                    let x = a + (b - a) * (da / (da - db));
                    // Keep only the ring around the axis (within 8 cm).
                    if x.length() < 0.08 {
                        pts.push((x.dot(u), x.dot(w)));
                    }
                }
            }
        }
        hull_area(&pts)
    };
    let mut worst = f64::INFINITY;
    let n = 12;
    for i in 0..=n {
        let s = s0 + (s1 - s0) * i as f64 / n as f64;
        let a0 = area(&f.positions, s);
        let a1 = area(posed, s);
        if a0 > 1e-6 {
            worst = worst.min(a1 / a0);
        }
    }
    if worst.is_finite() {
        worst
    } else {
        1.0
    }
}

fn hull_area(pts: &[(f64, f64)]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut p = pts.to_vec();
    p.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut h: Vec<(f64, f64)> = Vec::new();
    for &q in &p {
        while h.len() >= 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    let lower = h.len() + 1;
    for &q in p.iter().rev().skip(1) {
        while h.len() >= lower && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    h.pop();
    let mut a = 0.0;
    for i in 0..h.len() {
        let (x0, y0) = h[i];
        let (x1, y1) = h[(i + 1) % h.len()];
        a += x0 * y1 - x1 * y0;
    }
    a.abs() * 0.5
}

/// Measure one motion at all its standard angles with one method.
pub fn measure_motion(f: &Figure, m: Motion, method: Method) -> Vec<Sample> {
    measure_motion_with(&Deformer::new(f), m, method)
}

/// [`measure_motion`] with shared per-figure data.
pub fn measure_motion_with(dfm: &Deformer, m: Motion, method: Method) -> Vec<Sample> {
    let f = dfm.f;
    let s = setup(f, m);
    let tris = &dfm.tris;
    let v0 = measure::volume(&f.positions, tris);
    let adj: f64 = f
        .mass
        .segments
        .iter()
        .filter(|x| s.adjacent.contains(&x.segment))
        .map(|x| x.volume)
        .sum();
    let mut out = Vec::new();
    for &a in m.angles() {
        let pose = pose_for(f, m, a);
        let posed = dfm.deform(&pose, method, s.centre);
        let v1 = measure::volume(&posed, tris);
        let normals = skin::normals(&posed, tris);
        let valid = posed.iter().all(|p| p.is_finite())
            && normals
                .iter()
                .all(|n| n.is_finite() && (n.length() - 1.0).abs() < 1e-6);
        let penetration = dfm.depth(&posed, s.centre);
        let twist = (m == Motion::WristTwist).then(|| {
            let el = f.skeleton.bones[bone(f, "lowerarm01.L")].head;
            let len = (s.centre - el).length();
            // From mid-forearm to 3 cm past the wrist centre.
            twist_area(
                f,
                &posed,
                el,
                s.axis,
                0.5 * len,
                len + 0.03,
                &[Segment::ForearmL, Segment::HandL],
            )
        });
        out.push(Sample {
            motion: m,
            method,
            angle: a,
            dvol_pct: if adj > 0.0 {
                100.0 * (v1 - v0) / adj
            } else {
                0.0
            },
            penetration,
            twist_area: twist,
            valid,
        });
    }
    out
}

/// All motions, both methods.
pub fn measure_all(f: &Figure) -> Vec<Sample> {
    let dfm = Deformer::new(f);
    let mut out = Vec::new();
    for m in Motion::ALL {
        for method in Method::ALL {
            out.extend(measure_motion_with(&dfm, m, method));
        }
    }
    out
}

/// Posed vertex positions (for pictures and exports).
pub fn posed(f: &Figure, m: Motion, angle: f64, method: Method) -> Vec<V3> {
    Deformer::new(f).deform(&pose_for(f, m, angle), method, centre_of(f, m))
}
