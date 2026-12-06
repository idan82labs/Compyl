//! Shared contract between scene producers and renderers: one frame, ready to draw.
//!
//! A [`FrameScene`] is a renderer-agnostic snapshot of a single frame: world-space triangle
//! meshes (rigid bodies already posed, characters already skinned), a small physically based
//! material set, lights, and a camera that uses Blender's model. `forma-render` consumes it;
//! producers live in this crate (`film_build`). Neither side may change this file.
//!
//! **film/2** (CONTRACT CHANGE (materials)): additive. A v1 producer leaves every film/2
//! field at its default (`surface: None`, `inputs: None`, empty `images`, `environment:
//! None`, `render_hints: None`) and gets exactly the v1 picture; a v1 consumer ignores them.
//! film/2 adds per-corner UVs, MikkTSpace tangents and vertex colours ([`MeshSurface`]), an
//! image list ([`Image`]), per-material inputs that are a constant or a texture reference
//! named after OpenPBR 1.1 ([`MaterialInputs`]), an equirectangular HDRI world
//! ([`Environment`]) and the source renderer's integrator settings ([`RenderHints`]), so a
//! renderer can reproduce Cycles' conventions instead of its own. See
//! `docs/world/materials.md` for the Principled v2 → OpenPBR mapping table.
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
    /// CONTRACT CHANGE (materials): film/2 per-corner surface attributes; `None` for v1.
    pub surface: Option<Arc<MeshSurface>>,
}

/// film/2 per-corner attributes of a [`FrameMesh`]. Every array has `3 · tris.len()`
/// entries: corner `c` of triangle `t` is element `3 t + c` (Blender loop-triangle corners),
/// so vertices are never split for UV seams.
#[derive(Clone, Debug, Default)]
pub struct MeshSurface {
    /// UV maps; index 0 is the map Blender renders with (the active render UV map). UVs are
    /// Blender's: `(0, 0)` is the bottom-left corner of an image.
    pub uv_sets: Vec<UvSet>,
    /// MikkTSpace tangent per corner for `uv_sets[0]`, world space: `xyz` unit tangent,
    /// `w` = bitangent sign (`B = w · cross(N, T)`), as Blender's `calc_tangents`.
    pub tangents: Option<Arc<Vec<[f32; 4]>>>,
    /// Vertex colour per corner (Blender's active colour attribute), linear RGBA.
    pub colors: Option<Arc<Vec<[f32; 4]>>>,
}

/// One UV map, per corner.
#[derive(Clone, Debug)]
pub struct UvSet {
    pub name: String,
    pub uv: Arc<Vec<[f32; 2]>>,
}

/// How texel values are to be interpreted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ColorSpace {
    /// 8-bit sRGB-encoded colour: decoded to linear after interpolation (as Cycles does).
    Srgb,
    /// Scene-linear colour.
    Linear,
    /// Data (normal maps, roughness, metalness): never colour-converted.
    NonColor,
}

/// Texel storage, row 0 = the **bottom** row (Blender's `Image.pixels` order, `v = 0`).
#[derive(Clone, Debug, PartialEq)]
pub enum ImageData {
    U8(Vec<u8>),
    F32(Vec<f32>),
}

/// One image. Shared by every material that references it (by index into
/// [`FrameScene::images`]).
#[derive(Clone, Debug)]
pub struct Image {
    /// Stable name (Blender image name).
    pub id: String,
    pub width: u32,
    pub height: u32,
    /// 1 (grey), 3 (RGB) or 4 (RGBA) interleaved channels.
    pub channels: u8,
    pub color_space: ColorSpace,
    /// Alpha is premultiplied (Blender `alpha_mode = PREMUL`); straight otherwise.
    pub alpha_premultiplied: bool,
    pub data: Arc<ImageData>,
    /// SHA-256 of the texel bytes and the header fields above (cache key).
    pub content_hash: [u8; 32],
}

/// Blender Image Texture `extension`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Extension {
    #[default]
    Repeat,
    Extend,
    Clip,
    Mirror,
}

/// Blender Image Texture `interpolation`. `Cubic` and `Smart` are rendered as `Linear`
/// (noted by the producer).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Interpolation {
    #[default]
    Linear,
    Closest,
}

/// Which channel(s) of a texture feed an input (Separate Color / Color→float conversions).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Channel {
    /// RGB (colour inputs); for a float input Blender's colour→float conversion
    /// (`0.2126 R + 0.7152 G + 0.0722 B`).
    #[default]
    Rgb,
    R,
    G,
    B,
    /// The image's alpha (Image Texture "Alpha" output).
    A,
}

/// A texture lookup: image, UV map, Blender Mapping node (Point type, Z rotation only).
#[derive(Clone, Debug, PartialEq)]
pub struct TexRef {
    /// Index into [`FrameScene::images`].
    pub image: u32,
    /// Index into [`MeshSurface::uv_sets`].
    pub uv_set: u32,
    /// `uv' = R(rotation) · (scale ⊙ uv) + offset` (Blender Mapping, type Point).
    pub offset: [f32; 2],
    pub scale: [f32; 2],
    pub rotation: f32,
    pub channel: Channel,
    pub extension: Extension,
    pub interpolation: Interpolation,
    /// Per-component affine remap applied after the lookup: `value · mul + add` (Math /
    /// Mix nodes that pass-through import recognises; identity `1, 0` otherwise).
    pub mul: f32,
    pub add: f32,
}

impl TexRef {
    /// A plain lookup of `image` on UV map 0.
    pub fn plain(image: u32) -> Self {
        Self {
            image,
            uv_set: 0,
            offset: [0.0; 2],
            scale: [1.0; 2],
            rotation: 0.0,
            channel: Channel::Rgb,
            extension: Extension::Repeat,
            interpolation: Interpolation::Linear,
            mul: 1.0,
            add: 0.0,
        }
    }
}

/// A material input: a constant or a texture (the constant is then the texture's mean, kept
/// for v1 consumers and as a fallback).
#[derive(Clone, Debug, PartialEq)]
pub enum Input<T> {
    Const(T),
    Tex { tex: TexRef, fallback: T },
}

impl<T: Copy> Input<T> {
    /// The constant, or the texture's fallback value.
    pub fn value(&self) -> T {
        match self {
            Input::Const(v) => *v,
            Input::Tex { fallback, .. } => *fallback,
        }
    }
    pub fn tex(&self) -> Option<&TexRef> {
        match self {
            Input::Const(_) => None,
            Input::Tex { tex, .. } => Some(tex),
        }
    }
}

/// Tangent-space normal map (Blender Normal Map node, space Tangent, on `uv_set` of the tex).
#[derive(Clone, Debug, PartialEq)]
pub struct NormalMap {
    pub tex: TexRef,
    pub strength: f32,
}

/// Where a material's film/2 inputs came from.
#[derive(Clone, Debug, PartialEq)]
pub enum MaterialSource {
    /// Constants and image textures read from the node graph as they are.
    PassThrough,
    /// Inputs baked to textures in Blender by `materials.bake`.
    Baked { bake_id: String, resolution: u32 },
}

/// film/2 material inputs, named after OpenPBR Surface 1.1 (`docs/world/materials.md` maps
/// Principled v2 sockets onto them). Lobes with zero weight are absent from the picture.
#[derive(Clone, Debug, PartialEq)]
pub struct MaterialInputs {
    pub base_color: Input<[f32; 3]>,
    /// `base_metalness`.
    pub base_metalness: Input<f32>,
    /// Perceptual roughness (`alpha = r²`), `specular_roughness`.
    pub specular_roughness: Input<f32>,
    /// OpenPBR `specular_weight` = 2 × Principled `Specular IOR Level`.
    pub specular_weight: f32,
    /// `specular_color` = Principled `Specular Tint` (also the F82 tint of metals).
    pub specular_color: Input<[f32; 3]>,
    pub specular_ior: f32,
    pub coat_weight: f32,
    pub coat_roughness: f32,
    pub coat_ior: f32,
    pub coat_color: [f32; 3],
    /// `fuzz_*` = Principled sheen.
    pub fuzz_weight: f32,
    pub fuzz_color: [f32; 3],
    pub fuzz_roughness: f32,
    /// Emitted radiance (colour × strength).
    pub emission: Input<[f32; 3]>,
    /// `geometry_opacity` (Principled Alpha): cut-out / stochastic transparency.
    pub opacity: Input<f32>,
    /// `geometry_normal`.
    pub normal: Option<NormalMap>,
    /// `geometry_thin_walled` (Principled Thin Wall).
    pub thin_walled: bool,
    pub source: MaterialSource,
}

impl MaterialInputs {
    /// Inputs equal to a v1 material (no textures, Principled defaults elsewhere).
    pub fn from_constants(m: &SurfaceMaterial) -> Self {
        Self {
            base_color: Input::Const(m.base_color),
            base_metalness: Input::Const(m.metallic),
            specular_roughness: Input::Const(m.roughness),
            specular_weight: 1.0,
            specular_color: Input::Const([1.0; 3]),
            specular_ior: 1.5,
            coat_weight: 0.0,
            coat_roughness: 0.03,
            coat_ior: 1.5,
            coat_color: [1.0; 3],
            fuzz_weight: 0.0,
            fuzz_color: [1.0; 3],
            fuzz_roughness: 0.5,
            emission: Input::Const(m.emission),
            opacity: Input::Const(1.0),
            normal: None,
            thin_walled: false,
            source: MaterialSource::PassThrough,
        }
    }
    /// `true` when some input reads a texture.
    pub fn is_textured(&self) -> bool {
        self.base_color.tex().is_some()
            || self.base_metalness.tex().is_some()
            || self.specular_roughness.tex().is_some()
            || self.specular_color.tex().is_some()
            || self.emission.tex().is_some()
            || self.opacity.tex().is_some()
            || self.normal.is_some()
    }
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
    /// CONTRACT CHANGE (materials): film/2 inputs; `None` = the v1 constants above are the
    /// whole material (the renderer's v1 model). When present, the v1 fields hold the
    /// constants / texture means for v1 consumers.
    pub inputs: Option<Arc<MaterialInputs>>,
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
            inputs: None,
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

/// film/2 world: an equirectangular image (Blender Environment Texture → Background).
/// Radiance in direction `d` (world space) = `strength ⊙ image(uv(R d))` with Cycles'
/// `direction_to_equirectangular`: `u = 0.5 − atan2(y, x) / 2π`, `v = 1 − acos(z) / π`, and
/// `R = Rz · Ry · Rx` the Mapping node's rotation (Euler XYZ, radians; type Point on the
/// Generated coordinate) applied to the lookup vector.
/// [`WorldLight::radiance`] then holds the mean radiance for v1 consumers.
#[derive(Clone, Debug, PartialEq)]
pub struct Environment {
    /// Index into [`FrameScene::images`].
    pub image: u32,
    /// Background Color multiplier × Strength (white × strength when the colour is the image).
    pub strength: [f32; 3],
    /// Mapping rotation (Euler XYZ) applied to the direction before the lookup.
    pub rotation: [f32; 3],
    pub interpolation: Interpolation,
}

/// Pixel filter of the source renderer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PixelFilter {
    /// Box of `width` pixels.
    Box,
    /// Cycles' Gaussian (`width` × 3 support).
    Gaussian,
    /// Cycles' Blackman-Harris (`width` × 2 support).
    BlackmanHarris,
}

/// The source renderer's integrator settings (Cycles "Light Paths", "Film" and clamping),
/// so the engine converges to the same image. `None` = the engine's own conventions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RenderHints {
    pub max_bounces: u32,
    pub diffuse_bounces: u32,
    pub glossy_bounces: u32,
    pub transmission_bounces: u32,
    pub transparent_bounces: u32,
    /// Per-contribution clamp on the sum of RGB, 0 = off (Cycles `sample_clamp_*`).
    pub clamp_direct: f32,
    pub clamp_indirect: f32,
    /// Cycles "Filter Glossy" (`blur_glossy`), 0 = off.
    pub filter_glossy: f32,
    pub pixel_filter: PixelFilter,
    /// Cycles `filter_width`, pixels.
    pub filter_width: f32,
    pub caustics_reflective: bool,
    pub caustics_refractive: bool,
}

impl RenderHints {
    /// Blender 5.x factory defaults for Cycles.
    pub fn cycles_defaults() -> Self {
        Self {
            max_bounces: 12,
            diffuse_bounces: 4,
            glossy_bounces: 4,
            transmission_bounces: 12,
            transparent_bounces: 8,
            clamp_direct: 0.0,
            clamp_indirect: 10.0,
            filter_glossy: 1.0,
            pixel_filter: PixelFilter::BlackmanHarris,
            filter_width: 1.5,
            caustics_reflective: true,
            caustics_refractive: true,
        }
    }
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
    /// CONTRACT CHANGE (materials): film/2 images referenced by materials and the world.
    pub images: Vec<Image>,
    /// CONTRACT CHANGE (materials): film/2 HDRI world; `None` = uniform [`Self::world`].
    pub environment: Option<Environment>,
    /// CONTRACT CHANGE (materials): the source renderer's integrator settings.
    pub render_hints: Option<RenderHints>,
}

impl FrameScene {
    pub fn triangle_count(&self) -> usize {
        self.meshes.iter().map(|m| m.tris.len()).sum()
    }
}
