//! Collider choice for a body, in its local (centre-of-mass) frame.
//!
//! - `Static` and `Kinematic` → [`ColliderShape::TriMesh`] (exact triangles).
//! - `Dynamic` →
//!   1. a primitive when the mesh *is* one within [`ColliderParams::primitive_tol`]:
//!      box (oriented by the largest face normals; mesh volume within 0.2% of the box),
//!      sphere or capsule (vertex distances to the centre/segment within 0.2%, mesh volume
//!      ≥ 90% of the primitive's, which admits ordinary tessellations);
//!   2. else the convex hull when `hull volume ≤ hull_ratio × mesh volume` (default 1.15);
//!   3. else a `Compound` of VHACD convex parts with a `COLLIDER_DECOMP` note stating the
//!      volume inflation;
//!   4. else (decomposition failed) the hull with a `CONCAVE_AS_HULL` note.
//!
//! A primitive whose centre or axes differ from the local frame is wrapped in a
//! one-element `Compound` carrying that offset pose.

use rapier3d_f64::parry::transformation::vhacd::{VHACDParameters, VHACD};

use crate::math::{Pose, Quat, M3, V3};
use crate::types::{BodyKind, ColliderShape, TriMeshData};
use crate::world::mass::{hull_integrals, integrals, principal_axes};

#[derive(Clone, Copy, Debug)]
pub struct ColliderParams {
    /// Relative tolerance for primitive detection: box volume vs mesh volume, and the
    /// spread of vertex distances for spheres and capsules.
    pub primitive_tol: f64,
    /// Smallest mesh/primitive volume ratio accepted for a tessellated sphere or capsule.
    pub curved_fill: f64,
    /// Largest hull/mesh volume ratio for which the hull is used directly.
    pub hull_ratio: f64,
    /// VHACD voxel resolution.
    pub vhacd_resolution: u32,
}

impl Default for ColliderParams {
    fn default() -> Self {
        Self {
            primitive_tol: 0.002,
            curved_fill: 0.9,
            hull_ratio: 1.15,
            vhacd_resolution: 64,
        }
    }
}

#[derive(Clone, Debug)]
pub struct ColliderChoice {
    pub shape: ColliderShape,
    pub notes: Vec<String>,
}

fn tri_normal_area(m: &TriMeshData, t: &[u32; 3]) -> (V3, f64) {
    let a = m.verts[t[0] as usize];
    let b = m.verts[t[1] as usize];
    let c = m.verts[t[2] as usize];
    let n = (b - a).cross(c - a);
    let l = n.length();
    if l > 0.0 {
        (n / l, 0.5 * l)
    } else {
        (V3::ZERO, 0.0)
    }
}

/// Oriented-box fit from the dominant face normals. Returns `(centre, rotation, half)`.
pub fn box_from_faces(m: &TriMeshData) -> Option<(V3, Quat, V3)> {
    // Accumulate area per normal direction (folded to one hemisphere), greedy clustering.
    let mut clusters: Vec<(V3, f64)> = Vec::new();
    for t in &m.tris {
        let (n, a) = tri_normal_area(m, t);
        if a <= 0.0 {
            continue;
        }
        if let Some(c) = clusters.iter_mut().find(|c| c.0.dot(n).abs() > 0.9995) {
            c.1 += a;
        } else {
            clusters.push((n, a));
        }
    }
    clusters.sort_by(|a, b| b.1.total_cmp(&a.1));
    let ax = clusters.first()?.0;
    let ay = clusters
        .iter()
        .skip(1)
        .find(|c| c.0.dot(ax).abs() < 0.02)
        .map(|c| (c.0 - ax * c.0.dot(ax)).normalize_or_zero())
        .filter(|v| v.length() > 0.5)
        .unwrap_or_else(|| ax.any_orthonormal_vector());
    let az = ax.cross(ay);
    // Keep the local frame when the face axes are just a signed permutation of it.
    let snapped = [ax, ay, az].iter().all(|a| {
        let a = a.abs();
        a.max_element() > 1.0 - 1e-9
    });
    let rot = if snapped {
        Quat::IDENTITY
    } else {
        Quat::from_mat3(&M3::from_cols(ax, ay, az)).normalize()
    };
    obb_in_frame(&m.verts, rot)
}

/// Tight box around `verts` in the frame `rot`: `(centre, rot, half extents)`.
pub fn obb_in_frame(verts: &[V3], rot: Quat) -> Option<(V3, Quat, V3)> {
    let inv = rot.inverse();
    let first = inv * *verts.first()?;
    let (lo, hi) = verts.iter().fold((first, first), |(lo, hi), v| {
        let p = inv * *v;
        (lo.min(p), hi.max(p))
    });
    Some((rot * ((lo + hi) * 0.5), rot, (hi - lo) * 0.5))
}

fn wrap(centre: V3, rot: Quat, shape: ColliderShape) -> ColliderShape {
    let ident = centre.length() < 1e-9 && rot.angle_between(Quat::IDENTITY) < 1e-9;
    if ident {
        shape
    } else {
        ColliderShape::Compound(vec![(Pose::from_parts(centre, rot), shape)])
    }
}

/// Detects a box, sphere or capsule. `volume` is the exact mesh volume.
pub fn detect_primitive(
    m: &TriMeshData,
    volume: f64,
    tol: f64,
    fill: f64,
) -> Option<(ColliderShape, &'static str)> {
    if volume <= 0.0 || m.verts.len() < 4 {
        return None;
    }
    // Box: the mesh lies inside its face-aligned box and fills it.
    if let Some((c, rot, half)) = box_from_faces(m) {
        let bv = 8.0 * half.x * half.y * half.z;
        if bv > 0.0 && (bv - volume).abs() <= tol * bv {
            return Some((wrap(c, rot, ColliderShape::Box { half }), "box"));
        }
    }
    let i = integrals(&m.verts, &m.tris)?;
    let com = i.com;
    // Sphere: vertices equidistant from the COM and the volume close to the ball's.
    let (rmin, rmax) = m.verts.iter().fold((f64::MAX, 0.0f64), |(lo, hi), v| {
        let d = (*v - com).length();
        (lo.min(d), hi.max(d))
    });
    if rmax > 0.0 && (rmax - rmin) <= tol * rmax {
        let sv = 4.0 / 3.0 * std::f64::consts::PI * rmax.powi(3);
        if volume >= fill * sv {
            return Some((
                wrap(com, Quat::IDENTITY, ColliderShape::Sphere { r: rmax }),
                "sphere",
            ));
        }
    }
    // Capsule: axis = principal axis with the smallest moment (the long one).
    let (_, rot) = principal_axes(i.inertia_unit * volume.signum());
    let axis = rot * V3::X;
    let (tmin, tmax, rad) = m.verts.iter().fold((f64::MAX, f64::MIN, 0.0f64), |acc, v| {
        let d = *v - com;
        let t = d.dot(axis);
        let r = (d - axis * t).length();
        (acc.0.min(t), acc.1.max(t), acc.2.max(r))
    });
    let half_height = 0.5 * (tmax - tmin) - rad;
    if rad > 0.0 && half_height > tol * rad {
        let mid = com + axis * (0.5 * (tmax + tmin));
        let seg_ok = m.verts.iter().all(|v| {
            let d = *v - mid;
            let t = d.dot(axis).clamp(-half_height, half_height);
            let dist = (d - axis * t).length();
            (dist - rad).abs() <= tol * rad
        });
        let cv = std::f64::consts::PI * rad * rad * (2.0 * half_height + 4.0 / 3.0 * rad);
        if seg_ok && volume >= fill * cv {
            return Some((
                wrap(
                    mid,
                    Quat::IDENTITY,
                    ColliderShape::Capsule {
                        half_height,
                        r: rad,
                        axis,
                    },
                ),
                "capsule",
            ));
        }
    }
    None
}

fn decompose(m: &TriMeshData, resolution: u32) -> Option<Vec<Vec<V3>>> {
    let params = VHACDParameters {
        resolution,
        ..VHACDParameters::default()
    };
    let verts = m.verts.clone();
    let tris = m.tris.clone();
    // VHACD can panic on degenerate input; a panic here means "decomposition failed".
    let parts = std::panic::catch_unwind(move || {
        let d = VHACD::decompose(&params, &verts, &tris, false);
        d.compute_convex_hulls(4)
    })
    .ok()?;
    let parts: Vec<Vec<V3>> = parts
        .into_iter()
        .map(|(p, _)| p)
        .filter(|p| p.len() >= 4)
        .collect();
    if parts.is_empty() {
        None
    } else {
        Some(parts)
    }
}

/// Chooses the collider. `volume` is the body's (possibly estimated) volume.
pub fn choose(
    m: &TriMeshData,
    kind: BodyKind,
    volume: f64,
    params: &ColliderParams,
) -> ColliderChoice {
    let mut notes = Vec::new();
    if kind != BodyKind::Dynamic {
        return ColliderChoice {
            shape: ColliderShape::TriMesh,
            notes,
        };
    }
    if let Some((shape, what)) =
        detect_primitive(m, volume, params.primitive_tol, params.curved_fill)
    {
        notes.push(format!("COLLIDER_PRIMITIVE {what}"));
        return ColliderChoice { shape, notes };
    }
    let Some((hull, hull_pts, _)) = hull_integrals(&m.verts) else {
        notes.push("COLLIDER_DEGENERATE trimesh (flat or empty mesh)".into());
        return ColliderChoice {
            shape: ColliderShape::TriMesh,
            notes,
        };
    };
    let ratio = if volume > 0.0 {
        hull.volume / volume
    } else {
        1.0
    };
    if ratio <= params.hull_ratio {
        if ratio > 1.0 + 1e-6 {
            notes.push(format!(
                "COLLIDER_HULL inflation {:.1}%",
                (ratio - 1.0) * 100.0
            ));
        }
        return ColliderChoice {
            shape: ColliderShape::Convex { points: hull_pts },
            notes,
        };
    }
    if let Some(parts) = decompose(m, params.vhacd_resolution) {
        let pv: f64 = parts
            .iter()
            .filter_map(|p| hull_integrals(p).map(|h| h.0.volume))
            .sum();
        notes.push(format!(
            "COLLIDER_DECOMP {} parts, volume {:+.1}% vs mesh",
            parts.len(),
            (pv / volume - 1.0) * 100.0
        ));
        let shapes = parts
            .into_iter()
            .map(|points| (Pose::IDENTITY, ColliderShape::Convex { points }))
            .collect();
        return ColliderChoice {
            shape: ColliderShape::Compound(shapes),
            notes,
        };
    }
    notes.push(format!(
        "CONCAVE_AS_HULL hull volume {:.0}% of mesh, decomposition failed",
        ratio * 100.0
    ));
    ColliderChoice {
        shape: ColliderShape::Convex { points: hull_pts },
        notes,
    }
}
