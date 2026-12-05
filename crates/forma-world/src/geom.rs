//! Scene geometry queries shared by motion, lint, oracle and render.
//! Minimal by design; the world track extends it (signed distance, sweeps).

use rapier3d_f64::parry::query::{PointQuery, Ray, RayCast};
use rapier3d_f64::parry::shape::TriMesh;

use crate::math::{Pose, V3};
use crate::types::{BodyKind, World};

#[derive(Clone, Debug)]
pub struct Hit {
    /// Index into `World::bodies`.
    pub body: usize,
    pub t: f64,
    pub point: V3,
    /// Unit normal at the hit, facing the ray origin.
    pub normal: V3,
}

struct Entry {
    body: usize,
    pose: Pose,
    mesh: TriMesh,
}

/// Triangle-exact queries against bodies at fixed poses.
pub struct SceneGeom {
    entries: Vec<Entry>,
}

impl SceneGeom {
    /// All bodies at their rest poses. Bodies with empty or degenerate meshes are skipped.
    pub fn from_world(world: &World) -> Self {
        Self::build(world, |_| true)
    }

    /// Only static bodies (floors, stairs, furniture): the stage a character walks on.
    pub fn statics(world: &World) -> Self {
        Self::build(world, |k| k == BodyKind::Static)
    }

    fn build(world: &World, keep: impl Fn(BodyKind) -> bool) -> Self {
        let mut entries = Vec::new();
        for (i, b) in world.bodies.iter().enumerate() {
            if !keep(b.kind) || b.mesh.tris.is_empty() {
                continue;
            }
            if let Ok(mesh) = TriMesh::new(b.mesh.verts.clone(), b.mesh.tris.clone()) {
                entries.push(Entry {
                    body: i,
                    pose: b.rest,
                    mesh,
                });
            }
        }
        Self { entries }
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Nearest hit along `origin + t·dir` for `t` in `[0, max_t]`. `dir` need not be unit.
    pub fn raycast(&self, origin: V3, dir: V3, max_t: f64) -> Option<Hit> {
        let ray = Ray::new(origin, dir);
        let mut best: Option<Hit> = None;
        for e in &self.entries {
            let limit = best.as_ref().map_or(max_t, |h| h.t);
            if let Some(ri) = e.mesh.cast_ray_and_get_normal(&e.pose, &ray, limit, false) {
                let mut n = ri.normal;
                if n.dot(dir) > 0.0 {
                    n = -n;
                }
                best = Some(Hit {
                    body: e.body,
                    t: ri.time_of_impact,
                    point: origin + dir * ri.time_of_impact,
                    normal: n,
                });
            }
        }
        best
    }

    /// Closest surface point to `p` over all bodies: `(body index, point, distance)`.
    pub fn closest(&self, p: V3) -> Option<(usize, V3, f64)> {
        let mut best: Option<(usize, V3, f64)> = None;
        for e in &self.entries {
            let proj = e.mesh.project_point(&e.pose, p, false);
            let d = (proj.point - p).length();
            if best.as_ref().is_none_or(|b| d < b.2) {
                best = Some((e.body, proj.point, d));
            }
        }
        best
    }

    /// Height of the highest surface under `(x, y)` at or below `z_from`, along -Z.
    pub fn ground_height(&self, x: f64, y: f64, z_from: f64) -> Option<(usize, f64)> {
        self.raycast(V3::new(x, y, z_from), V3::new(0.0, 0.0, -1.0), 1.0e4)
            .map(|h| (h.body, h.point.z))
    }
}
