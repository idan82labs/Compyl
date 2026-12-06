//! A non-human biped built by the same pipeline's rules: a ratite (ostrich-like) — long neck,
//! digitigrade legs (femur, tibiotarsus, tarsometatarsus, toes), folded wings in the arm
//! roles, a tail stub. Procedural and asset-free: a skeleton by construction, skin as
//! capsules and an ellipsoid trunk with rigid weights blended at the joints, mass from the
//! voxel union of the parts (1 cm) × densities, solved to the stated mass by the parts'
//! radius; the stated height scales the whole.
//!
//! Proportions [estimated from ostrich anatomy, height 2.2 m, about 110 kg]: hip height
//! 1.15 m, tarsometatarsus 0.47 m, tibiotarsus 0.49 m, femur 0.25 m, neck 0.9 m. Densities:
//! trunk and neck 900 kg/m³ (air sacs), legs, wings and head 1050 kg/m³ [estimated].

use crate::math::{Quat, Xform, M3, V3};
use crate::rig::{Bone, Skeleton, SkinWeights};
use crate::segments::Segment;
use crate::{FigError, Result};

/// A part of the skin: a capsule along a bone or the trunk ellipsoid.
#[derive(Clone, Copy, Debug)]
enum Shape {
    Capsule { a: V3, b: V3, ra: f64, rb: f64 },
    Ellipsoid { c: V3, r: V3 },
}

impl Shape {
    /// Normalised distance (≤ 1 inside).
    fn inside(&self, p: V3) -> f64 {
        match *self {
            Shape::Capsule { a, b, ra, rb } => {
                let ab = b - a;
                let t = ((p - a).dot(ab) / ab.length_sq().max(1e-12)).clamp(0.0, 1.0);
                let r = ra + (rb - ra) * t;
                (p - (a + ab * t)).length() / r.max(1e-9)
            }
            Shape::Ellipsoid { c, r } => {
                let d = p - c;
                ((d.x / r.x).powi(2) + (d.y / r.y).powi(2) + (d.z / r.z).powi(2)).sqrt()
            }
        }
    }
}

/// The built creature.
#[derive(Clone, Debug)]
pub struct Creature {
    pub skeleton: Skeleton,
    pub positions: Vec<V3>,
    pub quads: Vec<[u32; 4]>,
    pub weights: SkinWeights,
    pub height: f64,
    pub mass: f64,
    /// Mass per bone (kg), from the voxel union.
    pub bone_mass: Vec<f64>,
    /// Radius scale the mass solve found (1 = the base proportions).
    pub girth: f64,
    /// Engine roles by construction: (role name, bone name).
    pub roles: Vec<(&'static str, String)>,
}

/// (name, parent, head, tail, base radius at head, at tail, segment, density).
type PlanBone = (String, Option<usize>, V3, V3, f64, f64, Segment, f64);

struct Plan {
    /// (name, parent, head, tail, base radius at head, at tail, segment, density).
    bones: Vec<PlanBone>,
    trunk: (V3, V3),
}

fn plan(s: f64) -> Plan {
    let mut bones: Vec<PlanBone> = Vec::new();
    let v = |x: f64, y: f64, z: f64| V3::new(x, y, z) * s;
    let hip = v(0.0, 0.0, 1.15);
    let mut add =
        |n: &str, p: Option<usize>, h: V3, t: V3, ra: f64, rb: f64, sg: Segment, d: f64| {
            bones.push((n.to_string(), p, h, t, ra * s, rb * s, sg, d));
            bones.len() - 1
        };
    let root = add(
        "root",
        None,
        hip,
        hip + v(0.0, -0.10, 0.08),
        0.0,
        0.0,
        Segment::Trunk,
        900.0,
    );
    let spine = add(
        "spine",
        Some(root),
        hip + v(0.0, -0.10, 0.08),
        hip + v(0.0, -0.28, 0.16),
        0.0,
        0.0,
        Segment::Trunk,
        900.0,
    );
    let chest = add(
        "chest",
        Some(spine),
        hip + v(0.0, -0.28, 0.16),
        hip + v(0.0, -0.40, 0.30),
        0.0,
        0.0,
        Segment::Trunk,
        900.0,
    );
    let n1 = add(
        "neck01",
        Some(chest),
        hip + v(0.0, -0.40, 0.30),
        hip + v(0.0, -0.46, 0.60),
        0.075,
        0.055,
        Segment::HeadNeck,
        900.0,
    );
    let n2 = add(
        "neck02",
        Some(n1),
        hip + v(0.0, -0.46, 0.60),
        hip + v(0.0, -0.48, 0.88),
        0.055,
        0.042,
        Segment::HeadNeck,
        900.0,
    );
    let n3 = add(
        "neck03",
        Some(n2),
        hip + v(0.0, -0.48, 0.88),
        hip + v(0.0, -0.50, 0.98),
        0.042,
        0.040,
        Segment::HeadNeck,
        900.0,
    );
    add(
        "head",
        Some(n3),
        hip + v(0.0, -0.50, 0.98),
        hip + v(0.0, -0.66, 0.99),
        0.065,
        0.03,
        Segment::HeadNeck,
        1050.0,
    );
    add(
        "tail",
        Some(root),
        hip + v(0.0, 0.30, 0.10),
        hip + v(0.0, 0.50, 0.20),
        0.07,
        0.03,
        Segment::Trunk,
        900.0,
    );
    for (side, sx) in [("L", 1.0), ("R", -1.0)] {
        let x = 0.12 * sx;
        // Wing folded along the flank: humerus back, forearm forward, hand back.
        let sh = hip + v(0.24 * sx, -0.22, 0.22);
        let el = sh + v(0.03 * sx, 0.22, -0.04);
        let wr = el + v(0.02 * sx, -0.18, 0.0);
        let ua = add(
            &format!("upperarm.{side}"),
            Some(chest),
            sh,
            el,
            0.045,
            0.035,
            if sx > 0.0 {
                Segment::UpperArmL
            } else {
                Segment::UpperArmR
            },
            1050.0,
        );
        let la = add(
            &format!("lowerarm.{side}"),
            Some(ua),
            el,
            wr,
            0.035,
            0.028,
            if sx > 0.0 {
                Segment::ForearmL
            } else {
                Segment::ForearmR
            },
            1050.0,
        );
        add(
            &format!("hand.{side}"),
            Some(la),
            wr,
            wr + v(0.0, 0.20, -0.02),
            0.028,
            0.012,
            if sx > 0.0 {
                Segment::HandL
            } else {
                Segment::HandR
            },
            1050.0,
        );
        // Leg from the hip joint: femur down-forward, tibiotarsus down-back, tarsometatarsus
        // down-forward, toes on the ground.
        let hj = v(x, 0.0, 1.15);
        let knee = hj + v(0.0, -0.15, -0.20);
        let ankle = knee + v(0.0, 0.20, -0.45);
        let toe = ankle + v(0.0, -0.08, -0.465);
        let ul = add(
            &format!("upperleg.{side}"),
            Some(root),
            hj,
            knee,
            0.10,
            0.085,
            if sx > 0.0 {
                Segment::ThighL
            } else {
                Segment::ThighR
            },
            1050.0,
        );
        let ll = add(
            &format!("lowerleg.{side}"),
            Some(ul),
            knee,
            ankle,
            0.075,
            0.035,
            if sx > 0.0 {
                Segment::ShankL
            } else {
                Segment::ShankR
            },
            1050.0,
        );
        let ft = add(
            &format!("foot.{side}"),
            Some(ll),
            ankle,
            toe,
            0.03,
            0.025,
            if sx > 0.0 {
                Segment::FootL
            } else {
                Segment::FootR
            },
            1050.0,
        );
        add(
            &format!("toe.{side}"),
            Some(ft),
            toe,
            toe + v(0.0, -0.16, -0.005),
            0.025,
            0.015,
            if sx > 0.0 {
                Segment::FootL
            } else {
                Segment::FootR
            },
            1050.0,
        );
    }
    Plan {
        bones,
        trunk: (hip + v(0.0, -0.12, 0.14), v(0.25, 0.45, 0.30)),
    }
}

fn rest_frame(head: V3, tail: V3) -> Xform {
    let y = (tail - head).normalize_or(V3::Z);
    let pref = if y.x.abs() < 0.9 { V3::X } else { V3::Y };
    let x = (pref - y * y.dot(pref)).normalize_or(V3::X);
    let z = x.cross(y);
    Xform::new(Quat::from_mat3(&M3 { cols: [x, y, z] }), head)
}

/// Shapes of the skin at radius scale `k`, with each shape's bone index.
fn shapes(p: &Plan, k: f64) -> Vec<(Shape, usize)> {
    let mut out = vec![(
        Shape::Ellipsoid {
            c: p.trunk.0,
            r: p.trunk.1 * k.sqrt(),
        },
        1,
    )];
    for (i, b) in p.bones.iter().enumerate() {
        if b.4 > 0.0 {
            out.push((
                Shape::Capsule {
                    a: b.2,
                    b: b.3,
                    ra: b.4 * k,
                    rb: b.5 * k,
                },
                i,
            ));
        }
    }
    out
}

/// Voxel union (1 cm): mass per bone.
fn masses(p: &Plan, k: f64) -> Vec<f64> {
    let sh = shapes(p, k);
    let mut lo = V3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = -lo;
    for b in &p.bones {
        let r = b.4.max(b.5) * k + 0.01;
        lo = lo.min(b.2.min(b.3) - V3::new(r, r, r));
        hi = hi.max(b.2.max(b.3) + V3::new(r, r, r));
    }
    lo = lo.min(p.trunk.0 - p.trunk.1 * 1.2);
    hi = hi.max(p.trunk.0 + p.trunk.1 * 1.2);
    let h = 0.01;
    let mut m = vec![0.0; p.bones.len()];
    let n = ((hi - lo) / h).max(V3::ZERO);
    for iz in 0..n.z as usize {
        for iy in 0..n.y as usize {
            for ix in 0..n.x as usize {
                let q = lo + V3::new(ix as f64 + 0.5, iy as f64 + 0.5, iz as f64 + 0.5) * h;
                // The part it is deepest inside owns the voxel.
                if let Some((_, b)) = sh
                    .iter()
                    .map(|(s, b)| (s.inside(q), *b))
                    .filter(|x| x.0 <= 1.0)
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                {
                    m[b] += h * h * h * p.bones[b].7;
                }
            }
        }
    }
    m
}

/// Build a ratite of `height` (head top, metres) and `mass` (kg).
pub fn ratite(height: f64, mass: f64) -> Result<Creature> {
    if !(0.8..=3.0).contains(&height) || !(5.0..=250.0).contains(&mass) {
        return Err(FigError::Spec(
            "ratite: height 0.8–3.0 m, mass 5–250 kg -> height=2.1m mass=105kg".into(),
        ));
    }
    // Height (head top to the lowest skin) and mass together: scale for height, part radius
    // for mass (secant on the voxel mass), twice.
    let extent = |p: &Plan, k: f64| {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for (sh, _) in shapes(p, k) {
            match sh {
                Shape::Capsule { a, b, ra, rb } => {
                    lo = lo.min((a.z - ra).min(b.z - rb));
                    hi = hi.max((a.z + ra).max(b.z + rb));
                }
                Shape::Ellipsoid { c, r } => {
                    lo = lo.min(c.z - r.z);
                    hi = hi.max(c.z + r.z);
                }
            }
        }
        (lo, hi)
    };
    let mut s = 1.0;
    let mut k = 1.0;
    let mut p = plan(s);
    for _ in 0..3 {
        let (lo, hi) = extent(&p, k);
        s *= height / (hi - lo);
        p = plan(s);
        let total = |k: f64| masses(&p, k).iter().sum::<f64>();
        let (mut k0, mut k1) = (k, k * 1.1);
        let (mut m0, mut m1) = (total(k0), total(k1));
        for _ in 0..8 {
            if (m1 - mass).abs() / mass < 0.005 || (m1 - m0).abs() < 1e-9 {
                break;
            }
            let k2 = (k1 + (mass - m1) * (k1 - k0) / (m1 - m0)).clamp(0.3, 3.0);
            k0 = k1;
            m0 = m1;
            k1 = k2;
            m1 = total(k1);
        }
        k = k1;
    }
    // Soles on z = 0.
    let (lo, _) = extent(&p, k);
    for b in &mut p.bones {
        b.2.z -= lo;
        b.3.z -= lo;
    }
    p.trunk.0.z -= lo;
    let bone_mass = masses(&p, k);
    // Skeleton.
    let bones: Vec<Bone> = p
        .bones
        .iter()
        .map(|b| Bone {
            name: b.0.clone(),
            parent: b.1,
            head: b.2,
            tail: b.3,
            rest: rest_frame(b.2, b.3),
            segment: b.6,
            deform: true,
        })
        .collect();
    // Skin: one closed lat-long mesh per shape, rigid to its bone, blended 50/50 with the
    // parent over the first radius of a capsule.
    let mut positions = Vec::new();
    let mut quads = Vec::new();
    let mut weights = SkinWeights {
        start: vec![0],
        bone: Vec::new(),
        weight: Vec::new(),
    };
    let (nu, nv) = (16u32, 12u32);
    for (shape, bi) in shapes(&p, k) {
        let base_i = positions.len() as u32;
        for j in 0..=nv {
            let th = std::f64::consts::PI * j as f64 / nv as f64;
            for i in 0..nu {
                let ph = std::f64::consts::TAU * i as f64 / nu as f64;
                let (pt, blend) = match shape {
                    Shape::Ellipsoid { c, r } => (
                        c + V3::new(
                            r.x * th.sin() * ph.cos(),
                            r.y * th.cos(),
                            r.z * th.sin() * ph.sin(),
                        ),
                        0.0,
                    ),
                    Shape::Capsule { a, b, ra, rb } => {
                        let y = (b - a).normalize_or(V3::Z);
                        let fr = rest_frame(a, b);
                        let (x, z) = (fr.rot.rotate(V3::X), fr.rot.rotate(V3::Z));
                        // Hemisphere at a (j < nv/2) and at b (j ≥ nv/2), joined by the side.
                        let (end, r, tt) = if j <= nv / 2 {
                            (a, ra, th)
                        } else {
                            (b, rb, th)
                        };
                        let ring = x * (r * tt.sin() * ph.cos()) + z * (r * tt.sin() * ph.sin());
                        let along = y * (-r * tt.cos());
                        (end + ring + along, if j <= nv / 2 { 0.5 } else { 0.0 })
                    }
                };
                positions.push(pt);
                match (blend > 0.0, p.bones[bi].1) {
                    (true, Some(par)) => {
                        weights.bone.extend([bi as u16, par as u16]);
                        weights.weight.extend([0.5, 0.5]);
                    }
                    _ => {
                        weights.bone.push(bi as u16);
                        weights.weight.push(1.0);
                    }
                }
                weights.start.push(weights.bone.len() as u32);
            }
        }
        for j in 0..nv {
            for i in 0..nu {
                let a = base_i + j * nu + i;
                let b = base_i + j * nu + (i + 1) % nu;
                quads.push([a, b, b + nu, a + nu]);
            }
        }
    }
    let skeleton = Skeleton { bones };
    let height_real = positions
        .iter()
        .map(|q| q.z)
        .fold(f64::NEG_INFINITY, f64::max)
        - positions.iter().map(|q| q.z).fold(f64::INFINITY, f64::min);
    let roles = vec![
        ("Hips", "root".to_string()),
        ("Spine", "spine".to_string()),
        ("Chest", "chest".to_string()),
        ("Neck", "neck01".to_string()),
        ("Head", "head".to_string()),
        ("LeftUpperArm", "upperarm.L".to_string()),
        ("LeftLowerArm", "lowerarm.L".to_string()),
        ("LeftHand", "hand.L".to_string()),
        ("RightUpperArm", "upperarm.R".to_string()),
        ("RightLowerArm", "lowerarm.R".to_string()),
        ("RightHand", "hand.R".to_string()),
        ("LeftUpperLeg", "upperleg.L".to_string()),
        ("LeftLowerLeg", "lowerleg.L".to_string()),
        ("LeftFoot", "foot.L".to_string()),
        ("LeftToes", "toe.L".to_string()),
        ("RightUpperLeg", "upperleg.R".to_string()),
        ("RightLowerLeg", "lowerleg.R".to_string()),
        ("RightFoot", "foot.R".to_string()),
        ("RightToes", "toe.R".to_string()),
    ];
    Ok(Creature {
        skeleton,
        positions,
        quads,
        weights,
        height: height_real,
        mass: bone_mass.iter().sum(),
        bone_mass,
        girth: k,
        roles,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ratite_meets_height_and_mass() {
        let c = ratite(2.1, 105.0).expect("ratite");
        assert!((c.height - 2.1).abs() < 0.03, "height {}", c.height);
        assert!((c.mass - 105.0).abs() / 105.0 < 0.01, "mass {}", c.mass);
        // Digitigrade: the ankle is behind the knee and well above the ground.
        let b = |n: &str| c.skeleton.bone(n).expect("bone").clone();
        let (knee, ankle) = (b("lowerleg.L").head, b("foot.L").head);
        assert!(ankle.y > knee.y && ankle.z > 0.3);
        assert_eq!(c.weights.vertices(), c.positions.len());
    }
}
