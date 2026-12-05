//! Signed-distance queries against world bodies.
//!
//! Meshes are built with oriented pseudo-normals, so a point is "inside" when it lies behind
//! the outward face/edge/vertex pseudo-normal of its closest feature. For a closed mesh that
//! is the true inside; for an open floor quad it means "below the walkable side", which is
//! what a ground plane stands for.

use rapier3d_f64::parry::query::PointQueryWithLocation;
use rapier3d_f64::parry::shape::{TriMesh, TriMeshFlags, TrianglePointLocation};

use crate::math::{Pose, V3};
use crate::types::{Body, BodyKind, World};

/// Closest-surface answer for one point.
#[derive(Clone, Copy, Debug)]
pub struct Surf {
    /// Index into `World::bodies`.
    pub body: usize,
    /// Signed distance, m: positive outside, negative inside.
    pub sdf: f64,
    /// Closest surface point.
    pub point: V3,
    /// Outward unit normal at the closest point.
    pub normal: V3,
}

/// A body mesh ready for queries.
pub struct BodyMesh {
    pub body: usize,
    pub mesh: TriMesh,
}

impl BodyMesh {
    pub fn new(index: usize, body: &Body) -> Option<Self> {
        if body.mesh.tris.is_empty() {
            return None;
        }
        TriMesh::with_flags(
            body.mesh.verts.clone(),
            body.mesh.tris.clone(),
            TriMeshFlags::ORIENTED | TriMeshFlags::MERGE_DUPLICATE_VERTICES,
        )
        .ok()
        .map(|mesh| Self { body: index, mesh })
    }

    /// Signed distance from `p` to this mesh placed at `pose`.
    pub fn signed(&self, pose: &Pose, p: V3) -> Surf {
        let (proj, (tri, loc)) = self.mesh.project_point_and_get_location(pose, p, false);
        let d = p - proj.point;
        let dist = d.length();
        let face_n = || {
            let t = self.mesh.triangle(tri);
            let n = (t.b - t.a).cross(t.c - t.a).normalize_or(V3::Z);
            pose.rotation.mul_vec3(n)
        };
        let sdf = if proj.is_inside { -dist } else { dist };
        let normal = match loc {
            TrianglePointLocation::OnFace(..) | TrianglePointLocation::OnSolid => face_n(),
            _ if dist > 1e-9 => {
                if proj.is_inside {
                    -d / dist
                } else {
                    d / dist
                }
            }
            _ => face_n(),
        };
        Surf {
            body: self.body,
            sdf,
            point: proj.point,
            normal,
        }
    }
}

/// Bodies at fixed poses.
pub struct Scene {
    entries: Vec<(BodyMesh, Pose)>,
}

impl Scene {
    /// Static bodies at their rest poses: the stage a character stands on.
    pub fn statics(world: &World) -> Self {
        Self::filtered(world, |_, b| b.kind == BodyKind::Static)
    }

    /// Bodies selected by `keep`, at their rest poses.
    pub fn filtered(world: &World, keep: impl Fn(usize, &Body) -> bool) -> Self {
        let entries = world
            .bodies
            .iter()
            .enumerate()
            .filter(|(i, b)| keep(*i, b))
            .filter_map(|(i, b)| BodyMesh::new(i, b).map(|m| (m, b.rest)))
            .collect();
        Self { entries }
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Signed distance to the union of all bodies (the minimum over bodies).
    pub fn query(&self, p: V3) -> Option<Surf> {
        let mut best: Option<Surf> = None;
        for (m, pose) in &self.entries {
            let s = m.signed(pose, p);
            if best.as_ref().is_none_or(|b| s.sdf < b.sdf - 1e-12) {
                best = Some(s);
            }
        }
        best
    }

    /// Signed distance to one body (by `World::bodies` index), if it is in this scene.
    pub fn query_body(&self, body: usize, p: V3) -> Option<Surf> {
        self.entries
            .iter()
            .find(|(m, _)| m.body == body)
            .map(|(m, pose)| m.signed(pose, p))
    }

    /// `query_body` when a body is given, `query` otherwise.
    pub fn query_on(&self, body: Option<usize>, p: V3) -> Option<Surf> {
        match body {
            Some(b) => self.query_body(b, p).or_else(|| self.query(p)),
            None => self.query(p),
        }
    }
}
