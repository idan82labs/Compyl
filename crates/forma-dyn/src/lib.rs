//! `forma-dyn`: an articulated rigid-body dynamics core in generalised coordinates.
#![forbid(unsafe_code)]
#![allow(
    clippy::needless_range_loop,
    reason = "dense and banded kernels index several arrays with one loop variable, as in the \
              published algorithms they transcribe"
)]

pub mod aba;
pub mod compile;
pub mod constraint;
pub mod contact;
pub mod data;
pub mod energy;
pub mod fixtures;
pub mod forward;
pub mod geom;
pub mod jac;
pub mod math;
pub mod mjcf;
pub mod model;
pub mod smooth;
pub mod solver;
pub mod spatial;
pub mod urdf;
pub mod variational;
pub mod xml;

pub use data::Data;
pub use model::Model;

/// Errors of the loaders and the API.
#[derive(Debug, Clone, PartialEq)]
pub enum DynError {
    /// Malformed XML.
    Parse(String),
    /// Valid input that this slice does not support (fails loudly).
    Unsupported(String),
    /// File access.
    Io(String),
    /// Inconsistent model or arguments.
    Invalid(String),
}

impl std::fmt::Display for DynError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            DynError::Parse(s) => write!(f, "parse error: {s}"),
            DynError::Unsupported(s) => write!(f, "unsupported: {s}"),
            DynError::Io(s) => write!(f, "io: {s}"),
            DynError::Invalid(s) => write!(f, "invalid: {s}"),
        }
    }
}

impl std::error::Error for DynError {}

pub type Result<T> = std::result::Result<T, DynError>;
