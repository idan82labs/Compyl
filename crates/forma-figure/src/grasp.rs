//! Grasp: the hand closes on a cylinder, box or sphere held against the palm, each finger
//! curling until its skin meets the object; the result is data for a motion planner (object
//! pose relative to the wrist bone, finger bone rotations, contacts, penetration).
//!
//! Method:
//! 1. Hand frame from the rig: palm centre (wrist and the index and little-finger bases),
//!    across-palm axis (little → index base), and the palm normal — the side the middle finger
//!    flexes toward (each chain's flexion sign is found by curling both ways: flexion brings
//!    a finger tip toward the thumb base, the thumb tip toward the little-finger base).
//! 2. The object is placed with its surface 2 mm off the palm skin along the palm normal; a
//!    cylinder's axis lies across the palm (power grasp).
//!    If the open hand (the asset's rest fingers are slightly curled) touches the object, the
//!    object is lifted along the normal until every hand vertex is ≥ 0.3 mm outside.
//! 3. Each finger closes along one path — coupled joints (MCP : PIP : DIP = 1 : 1 : 0.7;
//!    Kamper et al. 2003 report PIP/MCP ≈ 1 in power grasps [estimated coupling]) up to the
//!    MCP limit, then the distal joints alone up to theirs (AAOS normal flexion: MCP 90°,
//!    PIP 100°, DIP 80°; thumb 50°, 50°, 80°) — as far as its skin stays ≥ 0.3 mm outside
//!    the object (bisection; the skin dual-quaternion skinned, as it is measured).
//! 4. Penetration is measured on the dual-quaternion-skinned hand against the exact shape.

use crate::figure::Figure;
use crate::math::{Quat, V3};
use crate::skin::{self, Pose};
use crate::{FigError, Result};

/// A graspable shape, in its own frame (centre at origin; a cylinder's axis is local X).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    Cylinder { radius: f64, length: f64 },
    Box { half: [f64; 3] },
    Sphere { radius: f64 },
}

impl Shape {
    /// Signed distance of a local point (negative inside).
    pub fn sdf(&self, p: V3) -> f64 {
        match *self {
            Shape::Sphere { radius } => p.length() - radius,
            Shape::Cylinder { radius, length } => {
                let r = (p.y * p.y + p.z * p.z).sqrt() - radius;
                let a = p.x.abs() - 0.5 * length;
                let out = V3::new(r.max(0.0), a.max(0.0), 0.0).length();
                out + r.max(a).min(0.0)
            }
            Shape::Box { half } => {
                let q = V3::new(
                    p.x.abs() - half[0],
                    p.y.abs() - half[1],
                    p.z.abs() - half[2],
                );
                V3::new(q.x.max(0.0), q.y.max(0.0), q.z.max(0.0)).length()
                    + q.x.max(q.y).max(q.z).min(0.0)
            }
        }
    }
    /// Half thickness along the palm normal (local Z).
    fn depth(&self) -> f64 {
        match *self {
            Shape::Sphere { radius } | Shape::Cylinder { radius, .. } => radius,
            Shape::Box { half } => half[2],
        }
    }
    pub fn word(&self) -> &'static str {
        match self {
            Shape::Cylinder { .. } => "cylinder",
            Shape::Box { .. } => "box",
            Shape::Sphere { .. } => "sphere",
        }
    }
}

/// One contact of the closed hand.
#[derive(Clone, Debug, PartialEq)]
pub struct Contact {
    pub bone: String,
    /// Armature space, metres.
    pub point: V3,
    /// Object surface normal at the contact (outward).
    pub normal: V3,
    /// Skin-to-surface signed distance, metres (negative = penetration).
    pub gap: f64,
}

/// A grasp: what a motion planner needs to reach and hold the object.
#[derive(Clone, Debug)]
pub struct Grasp {
    pub shape: Shape,
    /// "L" or "R".
    pub side: &'static str,
    /// Object frame in armature space at the rest pose (rotation, origin).
    pub object_rot: Quat,
    pub object_pos: V3,
    /// Object frame relative to the wrist bone's rest frame (attach it to the wrist).
    pub object_in_wrist: (Quat, V3),
    /// Finger bone rotations (armature-space deltas, as `skin::Pose`), by bone name.
    pub fingers: Vec<(String, Quat)>,
    pub contacts: Vec<Contact>,
    /// Deepest skin point inside the object, metres (0 = none).
    pub penetration: f64,
    /// Chains (thumb, index, middle, ring, little) whose skin touches (within 2 mm).
    pub touching: [bool; 5],
}

impl Grasp {
    /// The pose of the hand (all other bones at rest).
    pub fn pose(&self, f: &Figure) -> Pose {
        let mut p = Pose::rest(f.skeleton.bones.len());
        for (name, q) in &self.fingers {
            if let Some(i) = f.skeleton.index(name) {
                p.delta[i] = *q;
            }
        }
        p
    }
}

struct Chain {
    bones: [usize; 3],
    axis: [V3; 3],
    sign: f64,
    /// Hand vertices whose dominant bone is in this chain.
    verts: Vec<usize>,
}

const COUPLE: [f64; 3] = [1.0, 1.0, 0.7];
/// Extension of the opened hand from the asset's rest (MCP, PIP, DIP), degrees.
const OPEN: [f64; 3] = [20.0, 10.0, 5.0];
/// The thumb (lying across the palm at rest) opens further: CMC, MCP, IP, degrees.
const OPEN_THUMB: [f64; 3] = [60.0, 30.0, 20.0];

fn chain_pose(f: &Figure, chains: &[Chain], curl: &[[f64; 3]]) -> Pose {
    let mut p = Pose::rest(f.skeleton.bones.len());
    for (c, a) in chains.iter().zip(curl) {
        // Deltas act in the rest frame before the parent's transform (see `skin::matrices`),
        // so each joint turns about its own rest axis.
        for ((&b, &axis), &ang) in c.bones.iter().zip(&c.axis).zip(a) {
            p.delta[b] = Quat::from_axis_angle(axis, c.sign * ang);
        }
    }
    p
}

fn lbs_at(f: &Figure, m: &[crate::math::Xform], v: usize) -> V3 {
    f.weights
        .of(v)
        .fold(V3::ZERO, |s, (b, w)| s + m[b].apply(f.positions[v]) * w)
}

/// Close the `side` ("L"/"R") hand on `shape`.
pub fn grasp(f: &Figure, shape: Shape, side: &'static str) -> Result<Grasp> {
    let sk = &f.skeleton;
    let need = |n: String| {
        sk.index(&n)
            .ok_or_else(|| FigError::Spec(format!("rig has no bone {n}")))
    };
    let wrist = need(format!("wrist.{side}"))?;
    let head = |i: usize| sk.bones[i].head;
    let base = |k: usize| -> Result<usize> { need(format!("finger{k}-1.{side}")) };
    let (idx, mid, lit) = (base(2)?, base(3)?, base(5)?);
    // Hand vertices by dominant bone.
    let dominant: Vec<usize> = (0..f.positions.len())
        .map(|v| {
            f.weights
                .of(v)
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .map(|x| x.0)
                .unwrap_or(0)
        })
        .collect();
    let mut chains = Vec::new();
    for k in 1..=5 {
        let bones = [
            need(format!("finger{k}-1.{side}"))?,
            need(format!("finger{k}-2.{side}"))?,
            need(format!("finger{k}-3.{side}"))?,
        ];
        let axis = bones.map(|b| sk.bones[b].rest.rot.rotate(V3::X));
        let verts: Vec<usize> = (0..f.positions.len())
            .filter(|&v| bones.contains(&dominant[v]))
            .collect();
        chains.push(Chain {
            bones,
            axis,
            sign: 1.0,
            verts,
        });
    }
    // Hand frame: palm centre, across-palm axis (little → index base) and the palm normal
    // from the hand's chirality (fingers × across, reversed for the right hand).
    let palm_c = (head(wrist) + head(idx) + head(lit) + head(mid)) / 4.0;
    let across = (head(idx) - head(lit)).normalize_or(V3::Y);
    let fd = (head(mid) - head(wrist)).normalize_or(-V3::Z);
    let sign = if side == "L" { 1.0 } else { -1.0 };
    let normal = {
        let n = fd.cross(across) * sign;
        (n - across * n.dot(across)).normalize_or(V3::Z)
    };
    // Fingers flex about the axis perpendicular to the bone and the palm normal (the asset's
    // own rotation axes are not flexion axes for every finger); the thumb keeps its own.
    for c in chains.iter_mut().skip(1) {
        for k in 0..3 {
            let b = &sk.bones[c.bones[k]];
            let d = (b.tail - b.head).normalize_or(fd);
            c.axis[k] = d.cross(normal).normalize_or(c.axis[k]);
        }
    }
    // Flexion sign per chain: the curl that moves the tip toward the palm side.
    for c in chains.iter_mut() {
        let tip = |s: f64| {
            let one = [Chain {
                bones: c.bones,
                axis: c.axis,
                sign: s,
                verts: Vec::new(),
            }];
            let p = chain_pose(f, &one, &[[60f64.to_radians(); 3]]);
            let m = skin::matrices(sk, &p);
            m[c.bones[2]].apply(sk.bones[c.bones[2]].tail)
        };
        c.sign = if (tip(1.0) - palm_c).dot(normal) > (tip(-1.0) - palm_c).dot(normal) {
            1.0
        } else {
            -1.0
        };
    }
    // Right-handed: across × along = normal.
    let along = normal.cross(across).normalize_or(V3::Z);
    // Object frame: local X across the palm, local Z along the palm normal.
    let rot = Quat::from_mat3(&crate::math::M3 {
        cols: [across, along, normal],
    });
    // Palm skin height along the normal: the highest hand-palm vertex near the centre.
    let palm_verts: Vec<usize> = (0..f.positions.len())
        .filter(|&v| dominant[v] == wrist || sk.bones[dominant[v]].name.starts_with("metacarpal"))
        .filter(|&v| sk.bones[dominant[v]].name.ends_with(side))
        .collect();
    // Palm skin height: palm-side hand vertices within 3 cm of the centre, in the plane.
    let palm_h = palm_verts
        .iter()
        .map(|&v| f.positions[v] - palm_c)
        .filter(|d| (*d - normal * d.dot(normal)).length() < 0.03)
        .map(|d| d.dot(normal))
        .fold(0.0, f64::max);
    let origin = palm_c + normal * (palm_h + shape.depth() + 0.002);
    // The open hand (the asset's rest fingers are slightly curled) must be clear of the
    // object: lift it along the palm normal until every hand vertex is ≥ 0.3 mm outside.
    let mut origin = origin;
    // (The thumb counts in its opened position: it opens out of the way first.)
    let hand_all: Vec<usize> = chains
        .iter()
        .flat_map(|c| c.verts.iter().copied())
        .chain(palm_verts.iter().copied())
        .collect();
    // Opened hand: every finger extended (MCP 20°, PIP 10°, DIP 5°) from the asset's rest.
    let mut open = vec![OPEN.map(|x| -x.to_radians()); 5];
    open[0] = OPEN_THUMB.map(|x| -x.to_radians());
    let open_pos = {
        let m = skin::matrices(sk, &chain_pose(f, &chains, &open));
        let mut p = f.positions.clone();
        for &v in &hand_all {
            p[v] = lbs_at(f, &m, v);
        }
        p
    };
    for _ in 0..8 {
        let worst = hand_all
            .iter()
            .map(|&v| shape.sdf(rot.conj().rotate(open_pos[v] - origin)))
            .fold(f64::INFINITY, f64::min);
        if worst >= 3e-4 {
            break;
        }
        origin += normal * (3e-4 - worst + 1e-4);
    }
    let local = |p: V3| rot.conj().rotate(p - origin);
    let sd = |p: V3| shape.sdf(local(p));
    // Close each chain: largest coupled curl with the skin ≥ 0.3 mm outside, then the
    // distal joints alone.
    let mut curl = open.clone();
    let clear = |curl: &[[f64; 3]], k: usize| -> f64 {
        let m = skin::matrices(sk, &chain_pose(f, &chains, curl));
        skin::dqs_subset(&f.positions, &f.weights, &m, &chains[k].verts)
            .into_iter()
            .map(sd)
            .fold(f64::INFINITY, f64::min)
    };
    // Joint limits, degrees (MCP, PIP, DIP; thumb CMC, MCP, IP): AAOS normal flexion.
    let limit = |k: usize| -> [f64; 3] {
        if k == 0 {
            [50.0, 50.0, 80.0]
        } else {
            [90.0, 100.0, 80.0]
        }
    };
    for k in 0..5 {
        let lim = limit(k);
        // Curl parameter t ∈ [0, 1] along a path: the coupled curl to the MCP limit, then the
        // distal joints alone to theirs.
        let at = |t: f64| -> [f64; 3] {
            if t < 0.0 {
                // Opening: t = −1 is the open hand.
                let o = if k == 0 { OPEN_THUMB } else { OPEN };
                return o.map(|x| (t * x).to_radians());
            }
            let a = (t * 2.0).min(1.0);
            let b = (t * 2.0 - 1.0).max(0.0);
            let base = COUPLE.map(|c| c * a * lim[0]);
            [
                base[0].min(lim[0]).to_radians(),
                (base[1] + b * lim[1]).min(lim[1]).to_radians(),
                (base[2] + b * lim[2]).min(lim[2]).to_radians(),
            ]
        };
        let mut c = open.clone();
        c[..k].copy_from_slice(&curl[..k]);
        c[k] = at(1.0);
        let t = if clear(&c, k) >= 3e-4 {
            1.0
        } else {
            let (mut lo, mut hi) = (-1.0f64, 1.0f64);
            for _ in 0..22 {
                let m = 0.5 * (lo + hi);
                c[k] = at(m);
                if clear(&c, k) >= 3e-4 {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            lo
        };
        curl[k] = at(t);
    }
    let pose = chain_pose(f, &chains, &curl);
    let m = skin::matrices(sk, &pose);
    let posed = skin::dqs(&f.positions, &f.weights, &m);
    let hand: Vec<usize> = chains
        .iter()
        .flat_map(|c| c.verts.iter().copied())
        .chain(palm_verts.iter().copied())
        .collect();
    let mut penetration = 0.0f64;
    let mut contacts = Vec::new();
    let mut touching = [false; 5];
    for &v in &hand {
        let d = sd(posed[v]);
        penetration = penetration.max(-d);
        if d < 0.002 {
            if let Some(k) = chains.iter().position(|c| c.verts.contains(&v)) {
                touching[k] = true;
            }
        }
    }
    // One contact per touching bone: its skin point nearest the surface.
    for c in &chains {
        for &b in &c.bones {
            let best = c
                .verts
                .iter()
                .filter(|&&v| dominant[v] == b)
                .map(|&v| (v, sd(posed[v])))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((v, d)) = best {
                if d < 0.002 {
                    let e = 1e-5;
                    let pl = local(posed[v]);
                    let g = V3::new(
                        shape.sdf(pl + V3::X * e) - shape.sdf(pl - V3::X * e),
                        shape.sdf(pl + V3::Y * e) - shape.sdf(pl - V3::Y * e),
                        shape.sdf(pl + V3::Z * e) - shape.sdf(pl - V3::Z * e),
                    );
                    contacts.push(Contact {
                        bone: sk.bones[b].name.clone(),
                        point: posed[v],
                        normal: rot.rotate(g.normalize_or(V3::Z)),
                        gap: d,
                    });
                }
            }
        }
    }
    let wr = sk.bones[wrist].rest;
    let object_in_wrist = (wr.rot.conj() * rot, wr.rot.conj().rotate(origin - wr.trans));
    let fingers = chains
        .iter()
        .flat_map(|c| {
            c.bones
                .iter()
                .map(|&b| (sk.bones[b].name.clone(), pose.delta[b]))
        })
        .collect();
    Ok(Grasp {
        shape,
        side,
        object_rot: rot,
        object_pos: origin,
        object_in_wrist,
        fingers,
        contacts,
        penetration,
        touching,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signed_distances() {
        let s = Shape::Sphere { radius: 0.05 };
        assert!((s.sdf(V3::new(0.1, 0.0, 0.0)) - 0.05).abs() < 1e-12);
        let c = Shape::Cylinder {
            radius: 0.02,
            length: 0.2,
        };
        assert!((c.sdf(V3::new(0.0, 0.0, 0.03)) - 0.01).abs() < 1e-12);
        assert!((c.sdf(V3::new(0.0, 0.0, 0.0)) + 0.02).abs() < 1e-12);
        assert!((c.sdf(V3::new(0.15, 0.0, 0.0)) - 0.05).abs() < 1e-12);
        let b = Shape::Box {
            half: [0.1, 0.05, 0.02],
        };
        assert!((b.sdf(V3::new(0.0, 0.0, 0.05)) - 0.03).abs() < 1e-12);
        assert!((b.sdf(V3::ZERO) + 0.02).abs() < 1e-12);
    }
}
