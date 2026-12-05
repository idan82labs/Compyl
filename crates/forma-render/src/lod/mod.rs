//! Level of detail: per-mesh simplification chains and per-instance selection.

use crate::accel::xform::Affine;
use crate::scene::pack::CamPack;

/// Per-scene LOD selection state (levels per mesh, previous choice per instance).
#[derive(Clone, Debug, Default)]
pub struct LodState {}

impl LodState {
    /// Choose the BLAS of every instance for this camera.
    pub fn select(
        &mut self,
        _blas_of: &mut [u32],
        _mesh_of: &[u32],
        _fwd: &[Affine],
        _cam: &CamPack,
        _w: u32,
        _h: u32,
    ) {
    }
}
