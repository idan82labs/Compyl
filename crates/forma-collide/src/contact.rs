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

/// One contact, field for field MuJoCo's `mjContact` (the fields a collision layer fills).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    /// Geom indices, ordered as MuJoCo orders them: the geom with the smaller type first
    /// (plane < sphere < capsule < ellipsoid < cylinder < box < mesh); for equal types the
    /// order of the pair as generated. The normal points from `geom[0]` to `geom[1]`.
    pub geom: [usize; 2],
    /// Contact point (world).
    pub pos: V3,
    /// Rows: normal, tangent 1, tangent 2 (MuJoCo's `frame`).
    pub frame: [f64; 9],
    /// Signed distance (negative when penetrating).
    pub dist: f64,
    /// Margin of the pair: the contact is active when `dist < includemargin`.
    pub includemargin: f64,
    /// Contact dimensionality (1, 3, 4 or 6).
    pub dim: usize,
    /// `[tangent1, tangent2, spin, roll1, roll2]`, each at least MuJoCo's `mjMINMU`.
    pub friction: [f64; 5],
    pub solref: [f64; 2],
    /// `[0, 0]` unless an explicit pair sets it.
    pub solreffriction: [f64; 2],
    pub solimp: [f64; 5],
    /// MuJoCo's `exclude`: 1 when `dist >= includemargin` (in the gap band: generated, inactive).
    pub exclude: bool,
    /// Index into `Model::contact_pairs` for explicit pairs.
    pub pair: Option<usize>,
    /// Stable identity for warm starts: geom pair and slot within the pair's manifold.
    pub key: ContactKey,
}

/// Identity of a contact across steps: the geom pair and the slot of the point in that pair's
/// manifold (`0` is always the deepest or first point the collider produces).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ContactKey {
    pub geom1: u32,
    pub geom2: u32,
    pub slot: u16,
}

impl Contact {
    /// The contact normal (first row of the frame), pointing from `geom[0]` to `geom[1]`.
    pub fn normal(&self) -> V3 {
        [self.frame[0], self.frame[1], self.frame[2]]
    }
}
