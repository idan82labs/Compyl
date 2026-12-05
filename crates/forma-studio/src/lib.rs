//! `forma-studio`: the `forma-world` CLI and MCP server with the engine renderer
//! (`forma-render`) registered for `shot`.
//!
//! Everything but rendering is `forma-world` itself ([`forma_world::cli::run`]); this crate
//! adds [`engine::EngineRenderer`] (proofs, previews and finals on the path tracer, posed from
//! the session through the frame builder), the `auto` renderer choice's evidence
//! ([`fidelity`]), background engine finals ([`job`]) and `doctor` ([`doctor`]).

pub mod display;
pub mod doctor;
pub mod engine;
pub mod fidelity;
pub mod job;
pub mod labels;
pub mod scene;

/// Registers the engine renderer for `shot` in this process (idempotent).
pub fn register() {
    if !forma_world::surface::shot::engine_registered() {
        let _ = forma_world::surface::shot::set_engine_renderer(Box::new(engine::EngineRenderer));
    }
}
