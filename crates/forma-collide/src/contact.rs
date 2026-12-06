//! Contacts in MuJoCo's conventions (`mjContact`), and the raw per-collider output.

use crate::math::V3;

/// Raw output of a pair collider before parameters are attached (MuJoCo's `mjPreContact`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PreContact {
    /// Signed distance between the surfaces along the normal (negative: penetrating).
    pub dist: f64,
    /// Contact point: midway between the two surfaces along the normal.
    pub pos: V3,
    /// Unit normal pointing from geom 1 towards geom 2.
    pub normal: V3,
    /// First tangent hint (zero: chosen by [`crate::math::make_frame`]).
    pub tangent: V3,
}

/// MuJoCo's `mjContact` and its warm-start key, owned by the dynamics core (its consumer)
/// and re-exported here.
pub use forma_dyn::contact::{Contact, ContactKey};
