//! The flat buffers shared by every backend. These layouts are the CPU↔GPU contract: the WGSL
//! structs in `shaders/pt_common.wgsl` mirror them byte for byte.

use crate::math::V3;

/// Marks a smooth-shaded triangle in [`TriRec::flags`] (low 31 bits hold the primitive id).
pub const SMOOTH_BIT: u32 = 1 << 31;
/// "No light" / "no hit" sentinel.
pub const NONE: u32 = u32::MAX;

/// One triangle, 64 bytes: vertex 0, two edges, ids, three octahedral shading normals.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "gpu", derive(bytemuck::Pod, bytemuck::Zeroable))]
#[repr(C)]
pub struct TriRec {
    pub v0: V3,
    /// Index into the material table.
    pub mat: u32,
    pub e1: V3,
    /// `FrameMesh::object_id`.
    pub obj: u32,
    pub e2: V3,
    /// Index into the emissive-triangle table, or [`NONE`].
    pub light: u32,
    /// Octahedral-encoded vertex normals (`pack2x16snorm`), valid when [`SMOOTH_BIT`] is set.
    pub n: [u32; 3],
    /// Original primitive id (tie-break for equal hit distances) | [`SMOOTH_BIT`].
    pub flags: u32,
}

/// Material record, 32 bytes (see `shading::bsdf` for the model).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "gpu", derive(bytemuck::Pod, bytemuck::Zeroable))]
#[repr(C)]
pub struct MatRec {
    pub base: V3,
    pub metallic: f32,
    pub emission: V3,
    pub roughness: f32,
}

/// Analytic light kinds stored in [`LightRec::kind`].
pub mod kind {
    pub const SUN: u32 = 0;
    pub const SPHERE: u32 = 1;
    pub const RECT: u32 = 2;
    pub const ELLIPSE: u32 = 3;
}

/// Analytic light, 64 bytes. Field meaning depends on `kind`:
///
/// | kind | `p`, `p_w` | `q`, `q_w` | `r`, `r_w` | `rad` |
/// |---|---|---|---|---|
/// | SUN | direction to the light, `1 - cos(half angle)` | –, solid angle (0 = delta) | – | radiance (irradiance if delta) |
/// | SPHERE | centre, radius | spot axis (emission direction), `cos(half cone)` (< -1 = no cone) | `x` = spot smoothing factor | surface radiance (intensity if radius 0) |
/// | RECT / ELLIPSE | centre, length along u | axis u, length along v | axis v, area | radiance |
///
/// Area lights emit along `cross(axis_u, axis_v)`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "gpu", derive(bytemuck::Pod, bytemuck::Zeroable))]
#[repr(C)]
pub struct LightRec {
    pub p: V3,
    pub p_w: f32,
    pub q: V3,
    pub q_w: f32,
    pub r: V3,
    pub r_w: f32,
    pub rad: V3,
    pub kind: u32,
}

/// Emissive triangle entry for power-proportional selection, 16 bytes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "gpu", derive(bytemuck::Pod, bytemuck::Zeroable))]
#[repr(C)]
pub struct LightTri {
    /// Index into the (BVH-ordered) triangle array.
    pub tri: u32,
    /// Inclusive CDF of the selection weight.
    pub cdf: f32,
    /// Probability of selecting this triangle among emissive triangles.
    pub pdf_sel: f32,
    pub area: f32,
}

/// Camera in renderer form (`f32`), following `FilmCamera::ray` exactly.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "gpu", derive(bytemuck::Pod, bytemuck::Zeroable))]
#[repr(C)]
pub struct CamPack {
    /// Camera position, near clip distance.
    pub o: V3,
    pub near: f32,
    /// World-space camera axes (columns of the rotation): right, up, back (+Z).
    pub x: V3,
    pub far: f32,
    pub y: V3,
    /// Plane units per pixel along x.
    pub ppx: f32,
    pub z: V3,
    /// Plane units per pixel along y.
    pub ppy: f32,
    /// Plane-space image centre (lens shift).
    pub cx: f32,
    pub cy: f32,
    /// 1 for orthographic.
    pub ortho: u32,
    pub _pad: u32,
}

/// Per-dispatch constants (uniform buffer). Layout mirrors WGSL `struct Params`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "gpu", derive(bytemuck::Pod, bytemuck::Zeroable))]
#[repr(C)]
pub struct Params {
    pub w: u32,
    pub h: u32,
    pub sample_index: u32,
    pub seed: u32,
    pub max_depth: u32,
    pub n_ltris: u32,
    pub n_lights: u32,
    /// Analytic-light shadow rays per vertex: `n_lights` when small, else 1 (random pick).
    pub lights_per_vertex: u32,
    pub mat_off: u32,
    pub light_off: u32,
    pub ltri_off: u32,
    /// Sample index of the first sample in this render (depth/ID come from it).
    pub first_sample: u32,
    pub cam: CamPack,
    /// World radiance, `p_env` (1 when the world is lit, else 0).
    pub env: V3,
    pub p_env: f32,
    /// Selection probability of one analytic light, of the triangle-light category, -, -.
    pub p_sel: f32,
    pub p_tri: f32,
    /// Triangle count (0 = empty scene: every ray misses).
    pub n_tris: u32,
    pub _pad1: u32,
    // ---- render hints (film/2; `crate::scene::hints`). Neutral values reproduce v1. ----
    /// Offset (in floats) of the pixel-filter importance table in the table buffer, and its
    /// size; size 0 = box filter of one pixel (the jitter is used as it is).
    pub filter_off: u32,
    pub filter_n: u32,
    /// Cycles' per-type limits **plus one** (a path whose diffuse / glossy bounce count
    /// reaches it collects emission at the next surface and stops); `u32::MAX` = no limit.
    pub max_diffuse: u32,
    pub max_glossy: u32,
    /// Per-contribution clamp on `|r| + |g| + |b|` (Cycles: 3 × the UI value); `f32::MAX` = off.
    pub clamp_direct: f32,
    pub clamp_indirect: f32,
    /// Cycles `filter_glossy` = 1 / "Filter Glossy"; 0 = off.
    pub filter_glossy: f32,
    pub _pad2: u32,
    // ---- textures and HDRI (film/2, materials; `crate::scene::textures`). 0 = off. ----
    /// Bit 0: per-triangle texture records present; bit 1: some material has opacity < 1;
    /// bit 2: Principled v2 materials (records and `ggx_tab` present).
    pub tex_flags: u32,
    /// Word offsets of the material and image tables in the texture buffer.
    pub tex_mat_tab: u32,
    pub tex_img_tab: u32,
    /// Added to the ray-cone level of detail (−1 = half the footprint).
    pub tex_lod_bias: f32,
    /// Image header and CDF offsets of the HDRI (`env_hdr == u32::MAX`: constant world).
    pub env_hdr: u32,
    pub env_cdf: u32,
    pub env_w: u32,
    pub env_h: u32,
    /// Rows of the world → lookup rotation; `.w` of each row = strength (r, g, b).
    pub env_r0: V3,
    pub env_s0: f32,
    pub env_r1: V3,
    pub env_s1: f32,
    pub env_r2: V3,
    pub env_s2: f32,
    /// Word offset of the Principled v2 tables (`crate::shading::principled`) in the
    /// texture buffer; `u32::MAX` when no film/2 material is present.
    pub ggx_tab: u32,
    pub _pad3: [u32; 3],
}

/// Maximum analytic lights sampled one by one at every vertex; above this one is picked.
pub const MAX_LIGHTS_PER_VERTEX: u32 = 16;

// Compile-time layout checks: the WGSL side relies on these sizes.
const _: () = assert!(std::mem::size_of::<TriRec>() == 64);
const _: () = assert!(std::mem::size_of::<MatRec>() == 32);
const _: () = assert!(std::mem::size_of::<LightRec>() == 64);
const _: () = assert!(std::mem::size_of::<LightTri>() == 16);
const _: () = assert!(std::mem::size_of::<CamPack>() == 80);
const _: () = assert!(std::mem::size_of::<Params>() == 288);
