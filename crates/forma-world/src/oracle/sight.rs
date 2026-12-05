//! Line of sight and fit tests.
//!
//! - [`line_of_sight`]: triangle-exact ray from `from` to `to` through
//!   [`crate::geom::SceneGeom::raycast`], skipping named bodies; `Exact`.
//! - [`fits`]: whether a body's oriented bounding box passes through an aperture or fits in
//!   a box. The OBB contains the body, so "fits" is a sufficient condition and labelled
//!   `Exact`; "does not fit" may be wrong for a body that would pass in a cleverer
//!   orientation than its OBB allows, so it is `Estimated { OBB_CONSERVATIVE }`. The OBB is
//!   the smallest of three candidate frames (the body's own axes, its principal axes of
//!   inertia, and its dominant face normals), not the global minimum. Motion along the path
//!   (turning a sofa through a door) is not considered.

use crate::geom::SceneGeom;
use crate::math::{Quat, M3, V3};
use crate::oracle::body_index;
use crate::types::{Provenance, World};
use crate::world::colliders::{box_from_faces, obb_in_frame};
use crate::world::mass::principal_axes;
use crate::world::posed_vertices;
use crate::{Result, WorldError};

#[derive(Clone, Debug)]
pub struct Sight {
    pub clear: bool,
    /// First body hit between the two points (not ignored).
    pub blocker: Option<String>,
    pub hit: Option<V3>,
    /// Distance from `from` to the hit, or to `to` when clear.
    pub distance: f64,
    pub how: Provenance,
}

/// Line of sight between two points, ignoring the named bodies.
pub fn line_of_sight(world: &World, from: V3, to: V3, ignore: &[&str]) -> Sight {
    let geom = SceneGeom::from_world(world);
    line_of_sight_in(&geom, world, from, to, ignore)
}

/// As [`line_of_sight`], reusing prebuilt scene geometry.
pub fn line_of_sight_in(
    geom: &SceneGeom,
    world: &World,
    from: V3,
    to: V3,
    ignore: &[&str],
) -> Sight {
    let d = to - from;
    let len = d.length();
    let clear = Sight {
        clear: true,
        blocker: None,
        hit: None,
        distance: len,
        how: Provenance::Exact,
    };
    if len <= 0.0 {
        return clear;
    }
    let dir = d / len;
    let end = len * (1.0 - 1e-9);
    let mut t0 = 0.0;
    // Skip ignored bodies by restarting just past each of their hits.
    for _ in 0..1024 {
        let Some(h) = geom.raycast(from + dir * t0, dir, end - t0) else {
            return clear;
        };
        let name = world.bodies[h.body].name.as_str();
        let t = t0 + h.t;
        if ignore.contains(&name) {
            t0 = t + 1e-7;
            if t0 >= end {
                return clear;
            }
            continue;
        }
        return Sight {
            clear: false,
            blocker: Some(name.to_string()),
            hit: Some(from + dir * t),
            distance: t,
            how: Provenance::Exact,
        };
    }
    Sight {
        clear: false,
        blocker: None,
        hit: None,
        distance: t0,
        how: Provenance::Estimated {
            reason: "RAY_STEP_LIMIT".into(),
        },
    }
}

/// An opening to pass through, or a volume to fit inside.
#[derive(Clone, Debug)]
pub enum Opening {
    /// Rectangular hole: `width` along `width_axis`, `height` along `normal × width_axis`.
    Aperture {
        center: V3,
        normal: V3,
        width_axis: V3,
        width: f64,
        height: f64,
    },
    /// Axis-aligned box.
    Box { min: V3, max: V3 },
}

#[derive(Clone, Debug)]
pub struct Fit {
    pub fits: bool,
    /// Smallest slack, metres; negative when it does not fit.
    pub clearance: f64,
    /// OBB dimensions, longest first.
    pub body_dims: [f64; 3],
    /// Rotation of the OBB axes (columns = longest, middle, shortest) in world.
    pub obb_rotation: Quat,
    pub how: Provenance,
}

/// Smallest of the candidate oriented boxes: `(dims sorted desc, rotation)`.
pub fn body_obb(world: &World, name: &str) -> Result<([f64; 3], Quat)> {
    let b = &world.bodies[body_index(world, name)?];
    let verts = posed_vertices(&b.mesh, &b.rest);
    let mut cands = vec![b.rest.rotation];
    let (_, pr) = principal_axes(b.mass.inertia_local);
    cands.push(b.rest.rotation * pr);
    if let Some((_, r, _)) = box_from_faces(&b.mesh) {
        cands.push(b.rest.rotation * r);
    }
    let mut best: Option<(f64, [f64; 3], Quat)> = None;
    for r in cands {
        if let Some((_, rot, half)) = obb_in_frame(&verts, r) {
            let v = 8.0 * half.x * half.y * half.z;
            if best.is_none_or(|b| v < b.0) {
                let mut dims = [
                    (2.0 * half.x, V3::X),
                    (2.0 * half.y, V3::Y),
                    (2.0 * half.z, V3::Z),
                ];
                dims.sort_by(|a, b| b.0.total_cmp(&a.0));
                let m = M3::from_cols(rot * dims[0].1, rot * dims[1].1, rot * dims[2].1);
                let m = if m.determinant() < 0.0 {
                    M3::from_cols(m.x_axis, m.y_axis, -m.z_axis)
                } else {
                    m
                };
                best = Some((
                    v,
                    [dims[0].0, dims[1].0, dims[2].0],
                    Quat::from_mat3(&m).normalize(),
                ));
            }
        }
    }
    best.map(|b| (b.1, b.2))
        .ok_or_else(|| WorldError::Invalid(format!("body '{name}' has no vertices")))
}

/// Does `body` pass through / fit in `opening`?
pub fn fits(world: &World, body: &str, opening: &Opening) -> Result<Fit> {
    let (d, rot) = body_obb(world, body)?;
    let clearance = match opening {
        Opening::Aperture { width, height, .. } => {
            // Pass along the longest axis; the two short dims must fit the hole either way.
            let a = (width - d[1]).min(height - d[2]);
            let b = (height - d[1]).min(width - d[2]);
            a.max(b)
        }
        Opening::Box { min, max } => {
            let mut s = [max.x - min.x, max.y - min.y, max.z - min.z];
            s.sort_by(|a, b| b.total_cmp(a));
            (0..3).map(|i| s[i] - d[i]).fold(f64::MAX, f64::min)
        }
    };
    let ok = clearance >= 0.0;
    Ok(Fit {
        fits: ok,
        clearance,
        body_dims: d,
        obb_rotation: rot,
        how: if ok {
            Provenance::Exact
        } else {
            Provenance::Estimated {
                reason: "OBB_CONSERVATIVE".into(),
            }
        },
    })
}
