//! The ground frame and stage queries.
//!
//! All planning happens in a *ground frame*: `+Z` is the world's "up" (opposite to the declared
//! gravity), `+X` is the character's rest facing projected onto the ground plane, and the origin
//! is the character's armature origin at rest. Joint `loc`/`rot` channels are relative to the
//! parent joint, so a pose solved in this frame is the same pose in the world; only points
//! (anchors, centres of mass, capsules) are converted back.

use crate::geom::SceneGeom;
use crate::math::{up_of, Pose, Quat, M3, V3};
use crate::types::{BodyKind, World};
use crate::{Result, WorldError};

/// `world_from_ground` plus the gravity magnitude.
#[derive(Clone, Copy, Debug)]
pub struct Ground {
    pub pose: Pose,
    /// Gravity magnitude, m/s².
    pub g: f64,
}

impl Ground {
    /// Frame with `+Z = up_of(gravity)`, `+X` = `forward_world` projected onto the ground plane.
    pub fn new(gravity: V3, origin: V3, forward_world: V3) -> Result<Self> {
        let g = gravity.length();
        if !g.is_finite() || g < 1e-6 {
            return Err(WorldError::Invalid(
                "gravity is zero: walking needs a declared gravity (WorldRules::gravity)".into(),
            ));
        }
        let up = up_of(gravity);
        let mut e1 = forward_world - up * forward_world.dot(up);
        if e1.length() < 1e-6 {
            e1 = up.any_orthonormal_vector();
        }
        let e1 = e1.normalize();
        let e2 = up.cross(e1);
        let rot = Quat::from_mat3(&M3::from_cols(e1, e2, up)).normalize();
        Ok(Self {
            pose: Pose::from_parts(origin, rot),
            g,
        })
    }

    pub fn to_world(self, p: V3) -> V3 {
        self.pose.transform_point(p)
    }
    pub fn to_ground(self, p: V3) -> V3 {
        self.pose.inverse_transform_point(p)
    }
    pub fn vec_to_world(&self, v: V3) -> V3 {
        self.pose.transform_vector(v)
    }
    pub fn vec_to_ground(&self, v: V3) -> V3 {
        self.pose.inverse_transform_vector(v)
    }
    /// Gravity in ground coordinates: always `(0, 0, -g)`.
    pub fn gravity(&self) -> V3 {
        V3::new(0.0, 0.0, -self.g)
    }
}

/// A surface hit below a query point, in ground coordinates.
#[derive(Clone, Copy, Debug)]
pub struct SurfaceHit {
    /// Height of the surface (ground `z`).
    pub h: f64,
    /// Unit surface normal (ground frame), facing up.
    pub n: V3,
    /// Index into `World::bodies`.
    pub body: usize,
}

/// The static stage seen from the ground frame.
pub struct Stage {
    geom: SceneGeom,
    pub ground: Ground,
    /// Highest static point (ground `z`).
    pub top: f64,
    /// Ground-plane bounds of all static geometry.
    pub lo: (f64, f64),
    pub hi: (f64, f64),
    names: Vec<String>,
    friction: Vec<f64>,
}

impl Stage {
    pub fn new(world: &World, ground: Ground) -> Self {
        let geom = SceneGeom::statics(world);
        let mut top = f64::NEG_INFINITY;
        let mut lo = (f64::INFINITY, f64::INFINITY);
        let mut hi = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for b in &world.bodies {
            if b.kind != BodyKind::Static {
                continue;
            }
            for v in &b.mesh.verts {
                let p = ground.to_ground(b.rest.transform_point(*v));
                top = top.max(p.z);
                lo = (lo.0.min(p.x), lo.1.min(p.y));
                hi = (hi.0.max(p.x), hi.1.max(p.y));
            }
        }
        if !top.is_finite() {
            top = 0.0;
            lo = (0.0, 0.0);
            hi = (0.0, 0.0);
        }
        Self {
            geom,
            ground,
            top,
            lo,
            hi,
            names: world.bodies.iter().map(|b| b.name.clone()).collect(),
            friction: world.bodies.iter().map(|b| b.material.friction).collect(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.geom.is_empty()
    }

    pub fn body_name(&self, i: usize) -> &str {
        self.names.get(i).map_or("?", |s| s.as_str())
    }

    pub fn friction(&self, i: usize) -> f64 {
        self.friction.get(i).copied().unwrap_or(0.6)
    }

    /// Highest surface under ground point `(x, y)` at or below height `from_h`.
    pub fn down(&self, x: f64, y: f64, from_h: f64) -> Option<SurfaceHit> {
        let o = self.ground.to_world(V3::new(x, y, from_h));
        let d = self.ground.vec_to_world(V3::NEG_Z);
        let hit = self.geom.raycast(o, d, from_h - self.lowest() + 10.0)?;
        let p = self.ground.to_ground(hit.point);
        let mut n = self.ground.vec_to_ground(hit.normal);
        if n.z < 0.0 {
            n = -n;
        }
        Some(SurfaceHit {
            h: p.z,
            n,
            body: hit.body,
        })
    }

    /// Highest surface under `(x, y)` overall.
    pub fn surface(&self, x: f64, y: f64) -> Option<SurfaceHit> {
        self.down(x, y, self.top + 0.5)
    }

    /// First hit along a ground-frame segment `a → b`, as the fraction of the segment.
    pub fn segment_hit(&self, a: V3, b: V3) -> Option<f64> {
        let d = b - a;
        let len = d.length();
        if len < 1e-9 {
            return None;
        }
        let o = self.ground.to_world(a);
        let dw = self.ground.vec_to_world(d / len);
        self.geom.raycast(o, dw, len).map(|h| h.t / len)
    }

    fn lowest(&self) -> f64 {
        -1.0e3
    }
}
