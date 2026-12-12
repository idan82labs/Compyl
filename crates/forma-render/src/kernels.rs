//! The WGSL kernels. One integrator (`pt_common.wgsl`) plus a traversal back end:
//! `bvh_sw.wgsl` (software BVH, any compute-capable adapter) or `bvh_rq.wgsl` (hardware ray
//! queries). Exposed so tests and tools can validate the exact source the GPU backend compiles.

/// Integrator, BSDF, lights, camera, RNG and the `main` / debug entry points.
pub const PT_COMMON: &str = include_str!("../shaders/pt_common.wgsl");
/// film/2 textures and HDRI (materials track).
pub const TEX: &str = include_str!("../shaders/tex.wgsl");
/// Software BVH2 traversal.
pub const BVH_SW: &str = include_str!("../shaders/bvh_sw.wgsl");
/// Hardware ray-query traversal (needs `EXPERIMENTAL_RAY_QUERY`).
pub const BVH_RQ: &str = include_str!("../shaders/bvh_rq.wgsl");

/// The complete WGSL module for the software (`false`) or ray-query (`true`) kernel.
pub fn source(ray_query: bool) -> String {
    if ray_query {
        format!("enable wgpu_ray_query;\n{PT_COMMON}\n{TEX}\n{BVH_RQ}")
    } else {
        format!("{PT_COMMON}\n{TEX}\n{BVH_SW}")
    }
}
