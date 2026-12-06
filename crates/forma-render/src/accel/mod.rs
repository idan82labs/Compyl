//! Acceleration structures: binned-SAH BVH2 with refit (flat, the reference), its parallel
//! builder, and the two-level structure (one BVH per unique mesh + a top level over instances).

pub mod build;
pub mod bvh;
pub mod bvh4;
pub mod kernels;
pub mod tlas;
pub mod trace;
pub mod xform;
