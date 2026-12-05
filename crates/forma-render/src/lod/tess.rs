//! Tessellation on demand (interface; no producer implements it yet).
//!
//! The modelling kernel keeps exact forms; dense triangles should be a rendering decision made
//! per shot and per part, not data that is stored and edited. The contract below lets a
//! producer hand the renderer a part that can be tessellated to a stated tolerance; the LOD
//! selector then asks for the tolerance that projects under its pixel budget instead of
//! simplifying a fixed mesh. Nothing in `forma-world` exposes parametric surfaces cheaply
//! today (its frame contract carries triangles), so this is specified and left open.
//!
//! Contract:
//! * `tessellate(tol)` returns a watertight mesh whose two-sided Hausdorff distance to the
//!   exact surface is at most `tol` (local units), deterministically for equal `tol`;
//! * `bounds()` is exact (or conservative) without tessellating;
//! * results may be cached by `(key(), tol quantised to powers of two)`, so a part re-uses its
//!   tessellation across frames and instances.

use crate::accel::bvh::Aabb;
use crate::scene::instances::MeshData;

/// A part that can be tessellated to a tolerance.
pub trait Tessellate: Send + Sync {
    /// Stable content key (equal keys → equal surfaces).
    fn key(&self) -> u64;
    /// Local bounds of the exact surface.
    fn bounds(&self) -> Aabb;
    /// Mesh within `tol` (local units) of the exact surface.
    fn tessellate(&self, tol: f32) -> MeshData;
}

/// The tolerance (local units) that projects to `pixel_error` pixels for an instance whose
/// largest scale is `s_max` at distance `dist` with `pixel_angle` radians per pixel — the same
/// rule the LOD selector applies to simplification errors.
pub fn tolerance_for(pixel_error: f32, dist: f32, pixel_angle: f32, s_max: f32) -> f32 {
    (pixel_error * dist * pixel_angle / s_max.max(1e-30)).max(0.0)
}
