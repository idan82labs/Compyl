//! WGSL sources of the two-level kernels: the shared integrator (`shaders/pt_common.wgsl`)
//! plus `tlas_common.wgsl` (instances, BLAS chunks, hit reconstruction) and a traversal back
//! end, `tlas_sw.wgsl` (software TLAS + BLAS) or `tlas_rq.wgsl` (hardware ray queries against
//! one BLAS per mesh and a TLAS of instances).

/// Instance resolution shared by both two-level kernels.
pub const TLAS_COMMON: &str = include_str!("../../shaders/tlas_common.wgsl");
/// Software two-level traversal.
pub const TLAS_SW: &str = include_str!("../../shaders/tlas_sw.wgsl");
/// Hardware ray-query two-level traversal.
pub const TLAS_RQ: &str = include_str!("../../shaders/tlas_rq.wgsl");
/// Number of BLAS triangle chunks (storage bindings `tris`, `tris1` … `tris7`).
pub const CHUNKS: usize = 8;

/// The complete two-level WGSL module, software (`false`) or ray query (`true`).
pub fn source(ray_query: bool) -> String {
    let pt = crate::kernels::PT_COMMON;
    if ray_query {
        format!("enable wgpu_ray_query;\n{pt}\n{TLAS_COMMON}\n{TLAS_RQ}")
    } else {
        format!("{pt}\n{TLAS_COMMON}\n{TLAS_SW}")
    }
}
