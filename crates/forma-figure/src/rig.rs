//! Skeleton from the morphed mesh, normalised skin weights, joint limits, and the rig
//! validity checks (every vertex weighted, weights normalised, bounded influences, joint
//! centres inside the body, finger and toe bones present).

use std::collections::BTreeMap;

use crate::assets::Assets;
use crate::math::{Quat, Xform, M3, V3};
use crate::segments::{bone_segment, Segment};

/// Maximum influences per vertex kept (the asset's own maximum is 8; nothing is truncated).
pub const MAX_INFLUENCES: usize = 8;

#[derive(Clone, Debug)]
pub struct Bone {
    pub name: String,
    pub parent: Option<usize>,
    /// Rest head and tail, armature space, metres.
    pub head: V3,
    pub tail: V3,
    /// Rest `armature_from_bone`: origin at the head, +Y head→tail, +X the bone's main
    /// rotation axis (from the asset's rotation plane), +Z = X × Y.
    pub rest: Xform,
    pub segment: Segment,
    /// The asset marks this bone as deforming (has weights).
    pub deform: bool,
}

impl Bone {
    pub fn length(&self) -> f64 {
        (self.tail - self.head).length()
    }
}

#[derive(Clone, Debug, Default)]
pub struct Skeleton {
    /// Parents first.
    pub bones: Vec<Bone>,
}

impl Skeleton {
    pub fn index(&self, name: &str) -> Option<usize> {
        self.bones.iter().position(|b| b.name == name)
    }
    pub fn bone(&self, name: &str) -> Option<&Bone> {
        self.bones.iter().find(|b| b.name == name)
    }
}

/// Per-vertex skin weights: `(bone index, weight)` sorted by weight descending, normalised.
#[derive(Clone, Debug, Default)]
pub struct SkinWeights {
    pub start: Vec<u32>,
    pub bone: Vec<u16>,
    pub weight: Vec<f64>,
}

impl SkinWeights {
    pub fn of(&self, v: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        let (a, b) = (self.start[v] as usize, self.start[v + 1] as usize);
        (a..b).map(move |k| (self.bone[k] as usize, self.weight[k]))
    }
    pub fn count(&self, v: usize) -> usize {
        (self.start[v + 1] - self.start[v]) as usize
    }
    pub fn vertices(&self) -> usize {
        self.start.len().saturating_sub(1)
    }
}

fn joint_pos(assets: &Assets, pos: &[V3], name: &str) -> Option<V3> {
    let ids = assets.skel.joints.get(name)?;
    if ids.is_empty() {
        return None;
    }
    let mut s = V3::ZERO;
    for &i in ids {
        s += *pos.get(i as usize)?;
    }
    Some(s / ids.len() as f64)
}

/// Rest frame from head, tail and a rotation-plane normal.
pub fn bone_frame(head: V3, tail: V3, normal: V3) -> Quat {
    let y = (tail - head).normalize_or(V3::Y);
    let mut x = normal - y * normal.dot(y);
    if x.length() < 1e-9 {
        // Degenerate plane: any axis perpendicular to Y.
        let a = if y.x.abs() < 0.9 { V3::X } else { V3::Z };
        x = a - y * a.dot(y);
    }
    let x = x.normalize_or(V3::X);
    let z = x.cross(y);
    Quat::from_mat3(&M3 { cols: [x, y, z] })
}

/// Build the skeleton for morphed base-mesh positions.
pub fn build_skeleton(assets: &Assets, pos: &[V3]) -> Skeleton {
    let defs = &assets.skel.bones;
    let by_name: BTreeMap<&str, usize> = defs
        .iter()
        .enumerate()
        .map(|(i, b)| (b.name.as_str(), i))
        .collect();
    // Parents-first order: depth, then name.
    let depth = |mut i: usize| {
        let mut d = 0usize;
        while let Some(p) = defs[i].parent.as_deref().and_then(|p| by_name.get(p)) {
            d += 1;
            i = *p;
            if d > defs.len() {
                break;
            }
        }
        d
    };
    let mut order: Vec<usize> = (0..defs.len()).collect();
    order.sort_by(|&a, &b| {
        depth(a)
            .cmp(&depth(b))
            .then(defs[a].name.cmp(&defs[b].name))
    });
    let new_index: BTreeMap<&str, usize> = order
        .iter()
        .enumerate()
        .map(|(k, &i)| (defs[i].name.as_str(), k))
        .collect();
    let mut bones = Vec::with_capacity(defs.len());
    for &i in &order {
        let d = &defs[i];
        let mut head = joint_pos(assets, pos, &d.head).unwrap_or(V3::ZERO);
        if d.name == "root" {
            // The asset puts the hips joint on one skin vertex; the engine needs the pelvis
            // centre: the midpoint of the two hip-joint centres.
            if let (Some(l), Some(r)) = (
                joint_pos(assets, pos, "upperleg01.L____head"),
                joint_pos(assets, pos, "upperleg01.R____head"),
            ) {
                head = (l + r) * 0.5;
            }
        }
        let tail = joint_pos(assets, pos, &d.tail).unwrap_or(head + V3::Z * 0.01);
        let normal = assets
            .skel
            .planes
            .get(&d.plane)
            .and_then(|[a, b, c]| {
                let p1 = joint_pos(assets, pos, a)?;
                let p2 = joint_pos(assets, pos, b)?;
                let p3 = joint_pos(assets, pos, c)?;
                let pv = (p2 - p1).normalize_or(V3::X);
                let yv = (p3 - p2).normalize_or(V3::Y);
                Some(yv.cross(pv).normalize_or(V3::X))
            })
            .unwrap_or(V3::Y);
        bones.push(Bone {
            name: d.name.clone(),
            parent: d.parent.as_deref().and_then(|p| new_index.get(p).copied()),
            head,
            tail,
            rest: Xform::new(bone_frame(head, tail, normal), head),
            segment: bone_segment(&d.name),
            deform: assets.weights.contains_key(&d.name),
        });
    }
    Skeleton { bones }
}

/// Normalised weights for the vertices `verts` (base-mesh indices), in that order.
pub fn skin_weights(assets: &Assets, skel: &Skeleton, verts: &[u32]) -> SkinWeights {
    let nbase = assets.base.positions.len();
    let mut per: Vec<Vec<(u16, f64)>> = vec![Vec::new(); nbase];
    for (bone, list) in &assets.weights {
        let Some(b) = skel.index(bone) else { continue };
        for &(v, w) in list {
            if (v as usize) < nbase && w > 0.0 {
                per[v as usize].push((b as u16, w));
            }
        }
    }
    let mut out = SkinWeights {
        start: Vec::with_capacity(verts.len() + 1),
        bone: Vec::new(),
        weight: Vec::new(),
    };
    out.start.push(0);
    for &v in verts {
        let mut l = per[v as usize].clone();
        l.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        l.truncate(MAX_INFLUENCES);
        let s: f64 = l.iter().map(|x| x.1).sum();
        for (b, w) in l {
            out.bone.push(b);
            out.weight.push(w / s);
        }
        out.start.push(out.bone.len() as u32);
    }
    out
}

/// One published range of motion, degrees, attached to a bone.
#[derive(Clone, Debug)]
pub struct JointLimit {
    pub bone: String,
    pub motion: &'static str,
    pub min_deg: f64,
    pub max_deg: f64,
}

/// Source of [`joint_limits`].
pub const LIMIT_SOURCE: &str = "AAOS normal ROM (Greene & Heckman 1994) for large joints; \
    fingers and toes from the same table; spine and neck per segment as in the engine's \
    motion lint (R3 §3.2)";

/// Published active ranges of motion (anatomical, degrees) for both sides.
pub fn joint_limits() -> Vec<JointLimit> {
    let mut v = Vec::new();
    let both: [(&str, &str, f64, f64); 21] = [
        ("upperarm01", "shoulder_flexion_extension", -60.0, 180.0),
        ("upperarm01", "shoulder_abduction", -30.0, 180.0),
        ("upperarm01", "shoulder_rotation", -70.0, 90.0),
        ("lowerarm01", "elbow_flexion", 0.0, 150.0),
        ("lowerarm02", "forearm_pronation_supination", -80.0, 80.0),
        ("wrist", "wrist_flexion_extension", -70.0, 80.0),
        ("wrist", "wrist_deviation", -20.0, 30.0),
        ("finger1-1", "thumb_cmc_flexion", 0.0, 15.0),
        ("finger1-2", "thumb_mcp_flexion", 0.0, 50.0),
        ("finger1-3", "thumb_ip_flexion", 0.0, 80.0),
        ("finger2-1", "finger_mcp_flexion", -45.0, 90.0),
        ("finger2-2", "finger_pip_flexion", 0.0, 100.0),
        ("finger2-3", "finger_dip_flexion", 0.0, 90.0),
        ("upperleg01", "hip_flexion_extension", -30.0, 120.0),
        ("upperleg01", "hip_abduction", -30.0, 45.0),
        ("upperleg01", "hip_rotation", -45.0, 45.0),
        ("lowerleg01", "knee_flexion", 0.0, 135.0),
        ("foot", "ankle_dorsi_plantar", -50.0, 20.0),
        ("foot", "subtalar_inversion_eversion", -15.0, 35.0),
        ("toe1-1", "hallux_mtp_flexion_extension", -70.0, 45.0),
        ("toe2-1", "toe_mtp_flexion_extension", -40.0, 40.0),
    ];
    for s in ["L", "R"] {
        for (b, m, lo, hi) in both {
            v.push(JointLimit {
                bone: format!("{b}.{s}"),
                motion: m,
                min_deg: lo,
                max_deg: hi,
            });
        }
        for f in 3..=5 {
            for (k, m, lo, hi) in [
                (1, "finger_mcp_flexion", -45.0, 90.0),
                (2, "finger_pip_flexion", 0.0, 100.0),
                (3, "finger_dip_flexion", 0.0, 90.0),
            ] {
                v.push(JointLimit {
                    bone: format!("finger{f}-{k}.{s}"),
                    motion: m,
                    min_deg: lo,
                    max_deg: hi,
                });
            }
        }
        for t in 3..=5 {
            v.push(JointLimit {
                bone: format!("toe{t}-1.{s}"),
                motion: "toe_mtp_flexion_extension",
                min_deg: -40.0,
                max_deg: 40.0,
            });
        }
    }
    for (b, m, lo, hi) in [
        ("spine05", "spine_flexion_extension", -25.0, 80.0),
        ("neck01", "neck_flexion_extension", -45.0, 45.0),
        ("neck01", "neck_rotation", -60.0, 60.0),
        ("head", "head_lateral_flexion", -45.0, 45.0),
    ] {
        v.push(JointLimit {
            bone: b.to_string(),
            motion: m,
            min_deg: lo,
            max_deg: hi,
        });
    }
    v
}

/// A rig defect: stable code, numeric value, limit, and a one-line message.
#[derive(Clone, Debug, PartialEq)]
pub struct Defect {
    pub code: &'static str,
    pub value: f64,
    pub limit: f64,
    pub message: String,
}

/// Inputs of [`check_rig`]: the render mesh and its rig.
pub struct RigView<'a> {
    pub positions: &'a [V3],
    pub tris: &'a [[u32; 3]],
    pub skeleton: &'a Skeleton,
    pub weights: &'a SkinWeights,
    pub limits: &'a [JointLimit],
}

/// Generalised winding number of a closed triangle mesh at `p` (1 inside, 0 outside; robust
/// to the ray degeneracies of parity tests). Van Oosterom & Strackee solid angles.
pub fn winding(p: V3, pos: &[V3], tris: &[[u32; 3]]) -> f64 {
    let mut s = 0.0;
    for t in tris {
        let a = pos[t[0] as usize] - p;
        let b = pos[t[1] as usize] - p;
        let c = pos[t[2] as usize] - p;
        let (la, lb, lc) = (a.length(), b.length(), c.length());
        let num = a.dot(b.cross(c));
        let den = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
        s += 2.0 * num.atan2(den);
    }
    s / (4.0 * std::f64::consts::PI)
}

/// Point-in-closed-mesh test (winding number > 0.5).
pub fn inside(p: V3, pos: &[V3], tris: &[[u32; 3]]) -> bool {
    winding(p, pos, tris) > 0.5
}

/// Fast inside test: ray parity along two generic directions (no axis-aligned degeneracy on
/// the symmetric mesh), confirmed by the winding number when either ray says inside.
pub fn inside_fast(p: V3, pos: &[V3], tris: &[[u32; 3]]) -> bool {
    let dirs = [
        V3::new(0.267_261, 0.534_522, 0.801_784),
        V3::new(-0.639_602, 0.426_401, -0.639_602),
    ];
    let mut any = false;
    for d in dirs {
        let mut n = 0u32;
        for t in tris {
            let a = pos[t[0] as usize];
            let b = pos[t[1] as usize];
            let c = pos[t[2] as usize];
            if ray_tri(p, d, a, b, c).is_some() {
                n += 1;
            }
        }
        if n % 2 == 1 {
            any = true;
            break;
        }
    }
    any && inside(p, pos, tris)
}

/// Möller–Trumbore; distance along the ray when hit with `t > 0`.
pub fn ray_tri(o: V3, d: V3, a: V3, b: V3, c: V3) -> Option<f64> {
    let e1 = b - a;
    let e2 = c - a;
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-14 {
        return None;
    }
    let inv = 1.0 / det;
    let s = o - a;
    let u = s.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = d.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(q) * inv;
    (t > 1e-12).then_some(t)
}

/// Minimum depth of a joint centre under the skin, metres (digits: 1.5 mm — the depth the
/// build moves shallow digit joints to, `figure::DIGIT_DEPTH`).
pub const MIN_DEPTH: f64 = 0.005;
pub const MIN_DEPTH_DIGIT: f64 = 0.0015;

/// Unsigned distance from `p` to the nearest triangle.
pub fn surface_distance(p: V3, pos: &[V3], tris: &[[u32; 3]]) -> f64 {
    let mut best = f64::INFINITY;
    for t in tris {
        let a = pos[t[0] as usize];
        let b = pos[t[1] as usize];
        let c = pos[t[2] as usize];
        // Cheap bound: skip triangles whose vertices are all farther than the best.
        let near = (a - p)
            .length_sq()
            .min((b - p).length_sq())
            .min((c - p).length_sq());
        let edge = (b - a).length_sq().max((c - a).length_sq());
        if near > (best + edge.sqrt()).powi(2) {
            continue;
        }
        best = best.min(crate::quality::point_tri_dist(p, a, b, c));
    }
    best
}

/// Bones whose head must lie inside the body (the major deforming joints; facial, tongue
/// and breast helpers sit at or near the surface by design and are excluded).
pub fn interior_joint(name: &str) -> bool {
    let b = name.trim_end_matches(".L").trim_end_matches(".R");
    [
        "spine",
        "neck",
        "head",
        "clavicle",
        "shoulder01",
        "upperarm",
        "lowerarm",
        "wrist",
        "metacarpal",
        "finger",
        "pelvis",
        "upperleg",
        "lowerleg",
        "foot",
        "toe",
    ]
    .iter()
    .any(|p| b.starts_with(p))
        && b != "head"
}

/// Check the rig. Returns every defect found (empty = valid).
pub fn check_rig(r: &RigView) -> Vec<Defect> {
    let mut out = Vec::new();
    let nv = r.positions.len();
    if r.weights.vertices() != nv {
        out.push(Defect {
            code: "WEIGHT_COUNT",
            value: r.weights.vertices() as f64,
            limit: nv as f64,
            message: format!("{} weight rows for {nv} vertices", r.weights.vertices()),
        });
        return out;
    }
    let mut unweighted = 0usize;
    let mut worst_sum = 0.0f64;
    let mut most = 0usize;
    let mut bad_bone = 0usize;
    for v in 0..nv {
        let c = r.weights.count(v);
        most = most.max(c);
        if c == 0 {
            unweighted += 1;
            continue;
        }
        let s: f64 = r.weights.of(v).map(|x| x.1).sum();
        worst_sum = worst_sum.max((s - 1.0).abs());
        if r.weights
            .of(v)
            .any(|(b, w)| b >= r.skeleton.bones.len() || !w.is_finite() || w < 0.0)
        {
            bad_bone += 1;
        }
    }
    if unweighted > 0 {
        out.push(Defect {
            code: "UNWEIGHTED",
            value: unweighted as f64,
            limit: 0.0,
            message: format!("{unweighted} vertices have no bone weight"),
        });
    }
    if worst_sum > 1e-9 {
        out.push(Defect {
            code: "WEIGHTS_NOT_NORMALISED",
            value: worst_sum,
            limit: 1e-9,
            message: format!("weight sums differ from 1 by up to {worst_sum:.3e}"),
        });
    }
    if most > MAX_INFLUENCES {
        out.push(Defect {
            code: "TOO_MANY_INFLUENCES",
            value: most as f64,
            limit: MAX_INFLUENCES as f64,
            message: format!("a vertex has {most} influences"),
        });
    }
    if bad_bone > 0 {
        out.push(Defect {
            code: "BAD_WEIGHT",
            value: bad_bone as f64,
            limit: 0.0,
            message: format!(
                "{bad_bone} vertices have negative, non-finite or out-of-range weights"
            ),
        });
    }
    for (i, b) in r.skeleton.bones.iter().enumerate() {
        if let Some(p) = b.parent {
            if p >= i {
                out.push(Defect {
                    code: "PARENT_ORDER",
                    value: p as f64,
                    limit: i as f64,
                    message: format!("bone {} listed before its parent", b.name),
                });
            }
        }
        if b.length() < 1e-4 || !b.head.is_finite() || !b.tail.is_finite() {
            out.push(Defect {
                code: "ZERO_BONE",
                value: b.length(),
                limit: 1e-4,
                message: format!("bone {} has length {:.2e} m", b.name, b.length()),
            });
        }
        if interior_joint(&b.name) {
            let depth = if inside(b.head, r.positions, r.tris) {
                surface_distance(b.head, r.positions, r.tris)
            } else {
                -surface_distance(b.head, r.positions, r.tris)
            };
            let min = if b.name.starts_with("finger") || b.name.starts_with("toe") {
                MIN_DEPTH_DIGIT
            } else {
                MIN_DEPTH
            };
            if depth < min {
                out.push(Defect {
                    code: "JOINT_OUTSIDE_BODY",
                    value: depth,
                    limit: min,
                    message: format!(
                        "joint centre of {} is {:.1} mm inside the skin (needs {:.1} mm)",
                        b.name,
                        depth * 1e3,
                        min * 1e3
                    ),
                });
            }
        }
    }
    let roots = r
        .skeleton
        .bones
        .iter()
        .filter(|b| b.parent.is_none())
        .count();
    if roots != 1 {
        out.push(Defect {
            code: "ROOTS",
            value: roots as f64,
            limit: 1.0,
            message: format!("{roots} root bones"),
        });
    }
    for s in ["L", "R"] {
        let fingers = (1..=5)
            .filter(|f| (1..=3).all(|k| r.skeleton.index(&format!("finger{f}-{k}.{s}")).is_some()))
            .count();
        if fingers != 5 {
            out.push(Defect {
                code: "FINGERS_MISSING",
                value: fingers as f64,
                limit: 5.0,
                message: format!("side {s}: {fingers} of 5 fingers have 3 phalanx bones"),
            });
        }
        let toes = (1..=5)
            .filter(|t| r.skeleton.index(&format!("toe{t}-1.{s}")).is_some())
            .count();
        if toes != 5 {
            out.push(Defect {
                code: "TOES_MISSING",
                value: toes as f64,
                limit: 5.0,
                message: format!("side {s}: {toes} of 5 toes have bones"),
            });
        }
    }
    let unlimited: Vec<&str> = [
        "upperarm01",
        "lowerarm01",
        "wrist",
        "upperleg01",
        "lowerleg01",
        "foot",
    ]
    .into_iter()
    .filter(|b| {
        !["L", "R"]
            .iter()
            .all(|s| r.limits.iter().any(|l| l.bone == format!("{b}.{s}")))
    })
    .collect();
    if !unlimited.is_empty() {
        out.push(Defect {
            code: "NO_JOINT_LIMITS",
            value: unlimited.len() as f64,
            limit: 0.0,
            message: format!("no joint limits on {}", unlimited.join(", ")),
        });
    }
    out
}
