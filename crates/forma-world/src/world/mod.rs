//! The world model: bodies with mass properties, materials, roles and colliders, every
//! value carrying its provenance.
//!
//! - [`mass`]: exact polyhedral mass properties and labelled fallbacks.
//! - [`materials`]: physical material table and fuzzy lookup.
//! - [`roles`]: static vs dynamic when not declared.
//! - [`colliders`]: collider choice per role and shape.
//! - [`from_forma`]: [`finalize_body`] and [`world_from_scene`].

pub mod colliders;
pub mod from_forma;
pub mod mass;
pub mod materials;
pub mod roles;
pub mod soft;
pub mod soft_materials;

pub use from_forma::{finalize_body, world_from_scene, BodySpec, BuildParams, FromFormaOptions};

use crate::math::{Pose, V3};
use crate::types::{Body, TriMeshData};

/// Unit normal and area of a triangle (zero normal for degenerate ones).
pub fn tri_normal_area(a: V3, b: V3, c: V3) -> (V3, f64) {
    let n = (b - a).cross(c - a);
    let l = n.length();
    if l > 0.0 {
        (n / l, 0.5 * l)
    } else {
        (V3::ZERO, 0.0)
    }
}

/// Triangles of `mesh` transformed by `pose`.
pub fn posed_triangles(mesh: &TriMeshData, pose: &Pose) -> Vec<[V3; 3]> {
    let w: Vec<V3> = mesh
        .verts
        .iter()
        .map(|v| pose.transform_point(*v))
        .collect();
    mesh.tris
        .iter()
        .filter(|t| t.iter().all(|&i| (i as usize) < w.len()))
        .map(|t| [w[t[0] as usize], w[t[1] as usize], w[t[2] as usize]])
        .collect()
}

/// World-space triangles of a body at its rest pose.
pub fn world_triangles(b: &Body) -> Vec<[V3; 3]> {
    posed_triangles(&b.mesh, &b.rest)
}

/// World-space vertices of a body at `pose`.
pub fn posed_vertices(mesh: &TriMeshData, pose: &Pose) -> Vec<V3> {
    mesh.verts
        .iter()
        .map(|v| pose.transform_point(*v))
        .collect()
}

/// Axis-aligned bounds `(min, max)` of points; `None` when empty.
pub fn aabb(points: &[V3]) -> Option<(V3, V3)> {
    let first = *points.first()?;
    Some(
        points
            .iter()
            .fold((first, first), |(lo, hi), p| (lo.min(*p), hi.max(*p))),
    )
}

/// World-axis bounds of a body at its rest pose.
pub fn world_aabb(b: &Body) -> Option<(V3, V3)> {
    aabb(&posed_vertices(&b.mesh, &b.rest))
}

/// World-space centre of mass of a body at its rest pose.
pub fn world_com(b: &Body) -> V3 {
    b.rest.transform_point(b.mass.com_local)
}

/// Closed, outward-wound box with the given half extents, centred at the origin.
pub fn box_mesh(half: V3) -> TriMeshData {
    box_mesh_between(-half, half)
}

/// Closed, outward-wound axis-aligned box spanning `lo..hi`.
pub fn box_mesh_between(lo: V3, hi: V3) -> TriMeshData {
    let v = |x: bool, y: bool, z: bool| {
        V3::new(
            if x { hi.x } else { lo.x },
            if y { hi.y } else { lo.y },
            if z { hi.z } else { lo.z },
        )
    };
    let verts = vec![
        v(false, false, false),
        v(true, false, false),
        v(true, true, false),
        v(false, true, false),
        v(false, false, true),
        v(true, false, true),
        v(true, true, true),
        v(false, true, true),
    ];
    let tris = vec![
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
    ];
    TriMeshData {
        verts,
        tris,
        watertight: true,
    }
}

/// Concatenates meshes (no welding).
pub fn merge_meshes(parts: &[TriMeshData]) -> TriMeshData {
    let mut out = TriMeshData::default();
    for p in parts {
        let base = out.verts.len() as u32;
        out.verts.extend_from_slice(&p.verts);
        out.tris.extend(
            p.tris
                .iter()
                .map(|t| [t[0] + base, t[1] + base, t[2] + base]),
        );
    }
    out.watertight = parts.iter().all(|p| p.watertight);
    out
}
