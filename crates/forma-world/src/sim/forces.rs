//! World rules applied as forces, plus a hook for per-step custom forces.
//!
//! # What is modelled
//!
//! * **Gravity**: `WorldRules::gravity`, any vector, handed to the engine as its uniform
//!   gravity. Exact up to the integrator (symplectic Euler, bias `g·t·h/2` in position).
//! * **Quadratic air drag**: `F = −½ ρ C_d A(v̂) |v_rel| v_rel` with `v_rel = v_com − wind`,
//!   applied at the centre of mass (no drag torque, no lift, no Magnus effect).
//!   * `ρ` = `WorldRules::air_density` (0 disables drag and therefore also wind).
//!   * `A(v̂)` = area of the body's **local collider bounding box projected along v̂**,
//!     `4(h_y h_z |v̂_x| + h_x h_z |v̂_y| + h_x h_y |v̂_z|)` in body axes. Spheres use the exact
//!     `π r²`. Everything else is a bounding-box over-estimate for non-box shapes.
//!   * `C_d` by collider class ([`drag_coefficient`]): sphere 0.47 (smooth sphere,
//!     subcritical Reynolds number), box 1.05 (cube, face-on), capsule 0.82 (long cylinder
//!     end-on), convex / mesh / compound 1.0 (generic bluff body). Textbook values (Hoerner,
//!     *Fluid-Dynamic Drag*, 1965); no Reynolds-number dependence is modelled.
//!   * The force is evaluated once per step and held over the substeps, an O(dt)
//!     approximation. Its impulse per step is clamped to `m |v_rel|` so a light body cannot
//!     overshoot past the wind speed in one step.
//! * **Wind**: `WorldRules::wind`, uniform in space and time; acts only through drag.
//! * **Custom forces**: any number of [`ForceField`]s, evaluated once per step per dynamic
//!   body, returning a force at the centre of mass and a torque.
//!
//! Not modelled: buoyancy, lift, rolling resistance, air drag on static/kinematic bodies,
//! spatially varying wind.

use std::fmt;

use crate::math::{Pose, V3};
use crate::types::{BodyKind, ColliderShape};

/// Force at the centre of mass and torque about it, world frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wrench {
    pub force: V3,
    pub torque: V3,
}

/// Read-only view of one body handed to a [`ForceField`].
#[derive(Clone, Copy, Debug)]
pub struct BodyView<'a> {
    /// Index into `World::bodies`.
    pub index: usize,
    pub name: &'a str,
    pub kind: BodyKind,
    pub pose: Pose,
    pub com_world: V3,
    pub linvel: V3,
    pub angvel: V3,
    pub mass: f64,
}

/// A user-supplied force applied every step (e.g. a thruster, a magnet, a spring to a point).
pub trait ForceField: Send + Sync {
    /// Wrench on `body` at time `t` (seconds from the start of the run). `None` = no force.
    fn wrench(&self, t: f64, body: &BodyView<'_>) -> Option<Wrench>;
    /// Short label for reports.
    fn label(&self) -> &str {
        "custom"
    }
}

impl fmt::Debug for dyn ForceField {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "ForceField({})", self.label())
    }
}

/// Any `Fn(t, &BodyView) -> Option<Wrench>` closure is a force field.
pub struct FnField<F>(pub F);

impl<F> ForceField for FnField<F>
where
    F: Fn(f64, &BodyView<'_>) -> Option<Wrench> + Send + Sync,
{
    fn wrench(&self, t: f64, body: &BodyView<'_>) -> Option<Wrench> {
        (self.0)(t, body)
    }
}

/// Drag description of one body, precomputed at build time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DragShape {
    pub cd: f64,
    /// Half extents of the local collider bounding box.
    pub half: V3,
    /// `Some(r)` for spheres: exact projected area `π r²`.
    pub sphere_r: Option<f64>,
}

/// Drag coefficient by collider class (see module docs).
pub fn drag_coefficient(shape: &ColliderShape) -> f64 {
    match shape {
        ColliderShape::Sphere { .. } => 0.47,
        ColliderShape::Box { .. } => 1.05,
        ColliderShape::Capsule { .. } => 0.82,
        ColliderShape::Convex { .. } | ColliderShape::TriMesh | ColliderShape::Compound(_) => 1.0,
    }
}

impl DragShape {
    /// Projected area along unit direction `dir_world` for a body at `pose`.
    pub fn projected_area(&self, pose: &Pose, dir_world: V3) -> f64 {
        if let Some(r) = self.sphere_r {
            return std::f64::consts::PI * r * r;
        }
        let d = pose.rotation.inverse() * dir_world;
        let h = self.half;
        4.0 * (h.y * h.z * d.x.abs() + h.x * h.z * d.y.abs() + h.x * h.y * d.z.abs())
    }

    /// Quadratic drag force for a body moving at `v` through air of density `rho` and wind
    /// `wind`, clamped so its impulse over `dt` never exceeds `mass·|v_rel|`.
    pub fn force(&self, pose: &Pose, v: V3, wind: V3, rho: f64, mass: f64, dt: f64) -> V3 {
        if rho <= 0.0 {
            return V3::ZERO;
        }
        let vrel = v - wind;
        let s = vrel.length();
        if s <= 1e-12 {
            return V3::ZERO;
        }
        let dir = vrel / s;
        let a = self.projected_area(pose, dir);
        let mut f = 0.5 * rho * self.cd * a * s * s;
        if mass > 0.0 && dt > 0.0 {
            f = f.min(mass * s / dt);
        }
        -dir * f
    }
}
