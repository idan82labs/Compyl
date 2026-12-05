//! # forma-render
//!
//! A path tracer for [`forma_world::film::FrameScene`] frames. One integrator, written twice in
//! lock-step over the same flat buffers, RNG and random-draw order:
//!
//! * **CPU** (Rust + rayon) — always available; the fallback and the test oracle.
//! * **GPU compute** (WGSL through `wgpu`, feature `gpu`) — software BVH traversal in a compute
//!   shader, so it runs on *any* Vulkan / Metal / DX12 / GL adapter. No RT cores needed.
//! * **GPU ray query** (feature `hw-rt`) — the same shader with the traversal swapped for
//!   hardware ray queries; used only as an accelerator when the adapter exposes it.
//!
//! ```no_run
//! use forma_render::{Backend, Renderer, RenderSettings, Tier};
//! # fn demo(scene: &forma_world::film::FrameScene) -> Result<(), forma_render::RenderError> {
//! let renderer = Renderer::new(Backend::Auto)?; // never fails for lack of a GPU
//! let prepared = renderer.prepare(scene)?;       // pack + BVH build
//! let out = renderer.render(&prepared, &RenderSettings::tier(Tier::Preview))?;
//! out.save_png("frame.png")?;
//! println!("{}", out.diagnostics.to_json());
//! # Ok(()) }
//! ```

pub mod accel;
pub mod denoise;
pub mod diag;
pub mod export;
#[cfg(feature = "gpu")]
pub mod gpu;
pub mod integrator;
pub mod kernels;
pub mod lod;
pub mod math;
pub mod metrics;
pub mod output;
mod renderer;
pub mod rng;
pub mod scene;
pub mod scenes;
pub mod shading;

pub use diag::Diagnostics;
pub use renderer::{
    Backend, BackendInfo, Denoise, RenderOutput, RenderSettings, Renderer, RendererConfig, Tier,
};
pub use scene::{AccelStats, Prepared};

/// Errors from the renderer.
#[derive(Debug)]
pub enum RenderError {
    /// The frame cannot be packed (bad indices, non-finite positions, …).
    InvalidScene(String),
    /// The requested backend is not available (not compiled in, or no suitable adapter).
    Unavailable(String),
    /// A GPU operation failed.
    Gpu(String),
    Io(std::io::Error),
}

impl std::fmt::Display for RenderError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            RenderError::InvalidScene(s) => write!(f, "invalid scene: {s}"),
            RenderError::Unavailable(s) => write!(f, "backend unavailable: {s}"),
            RenderError::Gpu(s) => write!(f, "gpu: {s}"),
            RenderError::Io(e) => write!(f, "io: {e}"),
        }
    }
}

impl std::error::Error for RenderError {}

impl From<std::io::Error> for RenderError {
    fn from(e: std::io::Error) -> Self {
        RenderError::Io(e)
    }
}

/// Result alias.
pub type Result<T> = std::result::Result<T, RenderError>;
