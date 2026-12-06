//! `forma-soft`: cloth, rope and soft-body solver for Forma World.
//!
//! Small-step XPBD with graph-coloured Gauss–Seidel passes (method choice and measurements in
//! `docs/world/soft2.md`). Generic over [`Real`]: the f64 instantiation is the CPU reference and
//! the f32 instantiation is the shadow the GPU kernels are checked against. Deterministic:
//! results do not depend on the number of threads (each colour holds constraints that share no
//! degree of freedom; all reductions run in index order).
#![forbid(unsafe_code)]

pub mod collide;
pub mod coupling;
pub mod garment;
pub mod material;
pub mod mesh;
pub mod metrics;
pub mod model;
pub mod newton;
pub mod real;
pub mod scenes;
pub mod selfcol;
pub mod vbd;
pub mod world;
pub mod xpbd;

#[cfg(feature = "gpu")]
pub mod gpu;

pub use real::{Real, V3};
pub use world::{Params, SoftWorld};
