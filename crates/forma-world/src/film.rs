//! Shared contract between scene producers and renderers: one frame, ready to draw.
//!
//! A [`FrameScene`] is a renderer-agnostic snapshot of a single frame: world-space triangle
//! meshes (rigid bodies already posed, characters already skinned), a small physically based
//! material set, lights, and a camera that uses Blender's model. `forma-render` consumes it;
//! producers live in this crate (`film_build`). Neither side may change this file.
//!
//! Conventions: right-handed, Z up, metres. Colours are linear Rec.709 (Blender's scene
//! linear). Positions are `f32` world coordinates. Pixel `(0, 0)` is the top-left corner of
//! the image; pixel centres are at half-integers; `x` grows right and `y` grows down.

use std::sync::Arc;

use crate::math::{Pose, V3};
use crate::types::Provenance;

/// One triangle mesh in world space at this frame.
#[derive(Clone, Debug)]
pub struct FrameMesh {
    pub name: String,
    /// Stable per-object ID written to the ID pass (`0` is reserved for "no hit").
    pub object_id: u32,
    pub positions: Arc<Vec<[f32; 3]>>,
    pub tris: Arc<Vec<[u32; 3]>>,
    /// Per-vertex shading normals for smooth-shaded meshes; `None` means flat shading.
    pub normals: Option<Arc<Vec<[f32; 3]>>>,
    /// Index into [`FrameScene::materials`]: one per triangle, or a single entry for all.
    pub tri_material: Arc<Vec<u32>>,
    /// Equal keys on two frames promise identical `tris` and vertex count, so a renderer may
    /// refit its acceleration structure instead of rebuilding it.
    pub topology_key: u64,
    /// `true` when positions change between frames (skinned or simulated).
    pub deforming: bool,
}

/// The material subset every backend supports (the part of Principled BSDF that glTF keeps).
#[derive(Clone, Debug)]
pub struct SurfaceMaterial {
    pub name: String,
    pub base_color: [f32; 3],
    pub metallic: f32,
    /// Perceptual roughness as in Blender (`alpha = roughness²`).
    pub roughness: f32,
    /// Emitted radiance, W·sr⁻¹·m⁻², linear RGB. Zero for non-emitters.
    pub emission: [f32; 3],
    /// `Exact` when the source material is fully described by these fields; `Estimated` with
    /// the reason (for example "node graph approximated by viewport colour") otherwise.
    pub how: Provenance,
}

impl SurfaceMaterial {
    /// Neutral 80% grey, roughness 0.5: the stand-in for objects with no material.
    pub fn default_grey(name: &str) -> Self {
        Self {
            name: name.to_string(),
            base_color: [0.8, 0.8, 0.8],
            metallic: 0.0,
            roughness: 0.5,
            emission: [0.0; 3],
            how: Provenance::Estimated {
                reason: "no material assigned".to_string(),
            },
        }
    }
}

/// A light, in Blender's units.
#[derive(Clone, Debug)]
pub enum Light {
    /// Distant light. `direction` points from the scene toward the light.
    Sun {
        direction: [f32; 3],
        /// Irradiance on a surface facing the light, W·m⁻², linear RGB (Blender "strength"
        /// times colour).
        irradiance: [f32; 3],
        /// Angular diameter, radians.
        angle: f32,
    },
    /// Point or sphere light. `power` is Blender's watts times colour.
    Point {
        position: [f32; 3],
        power: [f32; 3],
        radius: f32,
    },
    /// Spot light: a point light restricted to a cone around the pose's local -Z.
    Spot {
        pose: Pose,
        power: [f32; 3],
        radius: f32,
        /// Full cone angle, radians.
        cone: f32,
        /// Blender's blend factor, 0..1.
        blend: f32,
    },
    /// Rectangular or elliptical area light in the pose's local XY plane, emitting along -Z.
    Area {
        pose: Pose,
        size: [f32; 2],
        ellipse: bool,
        power: [f32; 3],
    },
}

/// Uniform environment radiance (Blender world colour × strength), linear RGB.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldLight {
    pub radiance: [f32; 3],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorFit {
    Auto,
    Horizontal,
    Vertical,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Projection {
    Perspective,
    /// Orthographic; the value is Blender's `ortho_scale` in metres.
    Orthographic(f64),
}

/// Blender's camera model. The camera looks down its local -Z with +Y up.
#[derive(Clone, Debug)]
pub struct FilmCamera {
    pub world_from_camera: Pose,
    pub projection: Projection,
    pub lens_mm: f64,
    pub sensor_width_mm: f64,
    pub sensor_height_mm: f64,
    pub sensor_fit: SensorFit,
    /// Lens shift in Blender's convention (fraction of the fit axis).
    pub shift: [f64; 2],
    /// Near and far clip distances, metres.
    pub clip: [f64; 2],
    /// Output size in pixels.
    pub resolution: [u32; 2],
    /// Pixel aspect ratio `x / y`.
    pub pixel_aspect: f64,
}

/// The view plane at unit distance in front of the camera, following Blender's
/// `BKE_camera_params_compute_viewplane`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewPlane {
    /// Plane units per pixel along x and along y.
    pub per_pixel: [f64; 2],
    /// Plane-space offset of the image centre (from lens shift).
    pub centre: [f64; 2],
}

impl FilmCamera {
    /// A 50 mm, 36×24 mm camera at `eye` looking at `target` with world +Z up.
    pub fn look_at(eye: V3, target: V3, resolution: [u32; 2]) -> Self {
        let fwd = (target - eye).normalize_or(V3::new(0.0, 1.0, 0.0));
        let mut right = fwd.cross(V3::Z);
        if right.length_squared() < 1e-12 {
            right = V3::X;
        }
        let right = right.normalize();
        let up = right.cross(fwd);
        let m = crate::math::M3::from_cols(right, up, -fwd);
        Self {
            world_from_camera: crate::math::pose(eye, crate::math::Quat::from_mat3(&m)),
            projection: Projection::Perspective,
            lens_mm: 50.0,
            sensor_width_mm: 36.0,
            sensor_height_mm: 24.0,
            sensor_fit: SensorFit::Auto,
            shift: [0.0, 0.0],
            clip: [0.01, 1000.0],
            resolution,
            pixel_aspect: 1.0,
        }
    }

    /// View plane for this camera at its own resolution.
    pub fn view_plane(&self) -> ViewPlane {
        let w = f64::from(self.resolution[0]);
        let h = f64::from(self.resolution[1]);
        let aspect_x = self.pixel_aspect.max(1e-9);
        // Blender compares the aspect-corrected sizes to pick the fit axis.
        let horizontal = match self.sensor_fit {
            SensorFit::Auto => w * aspect_x >= h,
            SensorFit::Horizontal => true,
            SensorFit::Vertical => false,
        };
        let sensor = match self.sensor_fit {
            SensorFit::Vertical => self.sensor_height_mm,
            _ => self.sensor_width_mm,
        };
        // Full extent of the fit axis on the unit-distance plane (or in metres when ortho).
        let extent = match self.projection {
            Projection::Perspective => sensor / self.lens_mm,
            Projection::Orthographic(scale) => scale,
        };
        let view_fac = if horizontal { w * aspect_x } else { h };
        let unit = extent / view_fac;
        ViewPlane {
            per_pixel: [unit * aspect_x, unit],
            centre: [self.shift[0] * extent, self.shift[1] * extent],
        }
    }

    /// World-space ray `(origin, unit direction)` through image point `(px, py)` in pixels.
    pub fn ray(&self, px: f64, py: f64) -> (V3, V3) {
        let vp = self.view_plane();
        let x = (px - 0.5 * f64::from(self.resolution[0])) * vp.per_pixel[0] + vp.centre[0];
        let y = (0.5 * f64::from(self.resolution[1]) - py) * vp.per_pixel[1] + vp.centre[1];
        let q = self.world_from_camera.rotation;
        let o = self.world_from_camera.translation;
        match self.projection {
            Projection::Perspective => (o, (q * V3::new(x, y, -1.0)).normalize()),
            Projection::Orthographic(_) => {
                (o + q * V3::new(x, y, 0.0), q * V3::new(0.0, 0.0, -1.0))
            }
        }
    }

    /// Image point in pixels and camera-space depth (metres along the view axis) of a world
    /// point. `None` when a perspective camera has the point at or behind the eye.
    pub fn project(&self, p: V3) -> Option<([f64; 2], f64)> {
        let vp = self.view_plane();
        let c =
            self.world_from_camera.rotation.inverse() * (p - self.world_from_camera.translation);
        let depth = -c.z;
        let (x, y) = match self.projection {
            Projection::Perspective => {
                if depth <= 1e-9 {
                    return None;
                }
                (c.x / depth, c.y / depth)
            }
            Projection::Orthographic(_) => (c.x, c.y),
        };
        let px = (x - vp.centre[0]) / vp.per_pixel[0] + 0.5 * f64::from(self.resolution[0]);
        let py = 0.5 * f64::from(self.resolution[1]) - (y - vp.centre[1]) / vp.per_pixel[1];
        Some(([px, py], depth))
    }
}

/// Everything a renderer needs for one frame.
#[derive(Clone, Debug)]
pub struct FrameScene {
    pub frame: i32,
    pub meshes: Vec<FrameMesh>,
    pub materials: Vec<SurfaceMaterial>,
    pub lights: Vec<Light>,
    pub world: WorldLight,
    pub camera: FilmCamera,
    /// What the producer had to approximate (unsupported shader nodes, missing lights, …).
    pub notes: Vec<String>,
}

impl FrameScene {
    pub fn triangle_count(&self) -> usize {
        self.meshes.iter().map(|m| m.tris.len()).sum()
    }
}
