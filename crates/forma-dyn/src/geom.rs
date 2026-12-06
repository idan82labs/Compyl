//! Collision geometry of a [`crate::Model`]: the contract between the loaders and a collision
//! layer.
//!
//! The dynamics never reads these items except for inertia from primitive shapes when a body
//! has no `<inertial>`. A collision layer (built separately) consumes them to produce contacts.
//! Every field below has MuJoCo's meaning and default. The S0 harness compares every field
//! against MuJoCo's compiled model (`dyncore s0geom`), so a collision layer written against
//! MuJoCo's documentation can rely on them.
//!
//! # Stability
//!
//! Fields are only ever added. A change of meaning, unit or frame of an existing field is a
//! breaking change, and must be recorded in `docs/world/dyn_slice*.md`.
//!
//! # Layout
//!
//! * [`crate::Model::geoms`] is ordered as MuJoCo orders `geom_*`: grouped by body, bodies in
//!   depth-first order (world first), and within a body in document order. So
//!   `Model::geoms[i]` is MuJoCo's geom `i`. [`crate::Model::body_geoms`] gives each body's
//!   contiguous range.
//! * Poses are in the frame of [`Geom::body`]. `pos` and `quat` (`[w x y z]`) are applied after
//!   any `<frame>` in the document, as MuJoCo does.
//! * **Mesh geoms**: `pos`/`quat` is the frame in which the mesh file's vertices, multiplied by
//!   [`MeshAsset::scale`], are expressed. This is the pose as written in MJCF. MuJoCo instead
//!   re-centres every mesh at its volume centroid and principal axes, and moves `geom_pos` and
//!   `geom_quat` by that offset. A collision layer that loads the file itself must use our
//!   pose. One that compares with MuJoCo's `geom_pos` must apply MuJoCo's re-centring first.
//!   For mesh geoms, `size` is what the document says (normally zero). MuJoCo's compiled
//!   `geom_size` for a mesh is a derived bounding size and is not reproduced.
//!
//! # Parsed and fails loudly
//!
//! * Geom types: plane, sphere, capsule, ellipsoid, cylinder, box, mesh. `hfield` and `sdf`
//!   fail.
//! * Geom attributes: all of the contact attributes below are parsed. The following fail
//!   loudly:
//!   * `fitscale`, or a primitive type with a `mesh` attribute (fitting a primitive to a
//!     mesh);
//!   * a non-`none` `fluidshape`;
//!   * `hfield`;
//!   * non-zero `adhesion` or `surfacevel` (MuJoCo 4.x adhesion and conveyor surfaces).
//!
//!   Appearance (`rgba`, `material`) and `user` are accepted and dropped.
//! * Assets: `<mesh>` with `name`, `class`, `file`, `scale`, and the visual-only
//!   `content_type`, `smoothnormal`, `maxhullvert` (stored), `inertia` (stored). Any of the
//!   following fails: inline `vertex`/`face`/`normal`/`texcoord`, `refpos`, `refquat`,
//!   `builtin`, plugins. `<texture>` and `<material>` are recorded as ignored. `<hfield>` and
//!   `<skin>` fail.
//! * `<contact>`: `<pair>` and `<exclude>` are parsed into [`ContactPair`] and
//!   [`ContactExclude`]. Anything else fails.
//! * The `override` flag of `<option>` (global contact parameter override) fails when enabled.
//! * Options for the collision layer, carried as plain data: `opt.solmix` and `opt.fricmix`
//!   ([`crate::model::Options::solmix`], [`crate::model::Options::fricmix`]; other values
//!   fail), and the `filterparent` and `multiccd` flags
//!   ([`crate::model::Disable::filterparent`], [`crate::model::Disable::multiccd`]).
//! * Contacts reach the constraint layer through [`crate::contact::ContactSource`], as
//!   [`crate::contact::Contact`] (MuJoCo's `mjContact`).

use crate::math::{Quat, V3};
use std::path::PathBuf;

/// Shape of a geom (MuJoCo `mjtGeom`; the discriminants are MuJoCo's).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeomType {
    /// Infinite plane through the geom origin, normal `+z` of the geom frame. `size[0..2]` are
    /// the half-extents used for rendering only (0 means infinite).
    Plane = 0,
    /// `size[0]` = radius.
    Sphere = 2,
    /// Cylinder with hemispherical caps along the geom `z` axis: `size[0]` = radius,
    /// `size[1]` = half-length of the cylindrical part.
    Capsule = 3,
    /// Semi-axes `size[0..3]` along the geom axes.
    Ellipsoid = 4,
    /// Along the geom `z` axis: `size[0]` = radius, `size[1]` = half-length.
    Cylinder = 5,
    /// Half-sizes `size[0..3]` along the geom axes.
    Box = 6,
    /// Triangle mesh from [`Geom::mesh`]. MuJoCo collides with its convex hull.
    Mesh = 7,
}

impl GeomType {
    /// Parse an MJCF `type` value.
    pub fn from_mjcf(s: &str) -> Option<GeomType> {
        Some(match s {
            "plane" => GeomType::Plane,
            "sphere" => GeomType::Sphere,
            "capsule" => GeomType::Capsule,
            "ellipsoid" => GeomType::Ellipsoid,
            "cylinder" => GeomType::Cylinder,
            "box" => GeomType::Box,
            "mesh" => GeomType::Mesh,
            _ => return None,
        })
    }
    /// The MJCF name.
    pub fn name(self) -> &'static str {
        match self {
            GeomType::Plane => "plane",
            GeomType::Sphere => "sphere",
            GeomType::Capsule => "capsule",
            GeomType::Ellipsoid => "ellipsoid",
            GeomType::Cylinder => "cylinder",
            GeomType::Box => "box",
            GeomType::Mesh => "mesh",
        }
    }
}

/// One collision geometry, rigidly attached to a body.
#[derive(Clone, Debug, PartialEq)]
pub struct Geom {
    /// Name from the document; empty when unnamed.
    pub name: String,
    /// Body index (0 = world: static geometry).
    pub body: usize,
    pub gtype: GeomType,
    /// Shape parameters, as documented per [`GeomType`] (after `fromto` conversion).
    pub size: [f64; 3],
    /// Position in the body frame (m).
    pub pos: V3,
    /// Orientation in the body frame, `[w x y z]`, unit.
    pub quat: Quat,
    /// Visual or user group (MuJoCo `group`, default 0).
    pub group: i32,
    /// Collision filter (default 1). Two geoms can collide if
    /// `(contype₁ & conaffinity₂) | (contype₂ & conaffinity₁) ≠ 0`, they are on different
    /// bodies, and neither body is the other's parent (MuJoCo's `filterparent`, on by
    /// default), unless a [`ContactExclude`] names the body pair.
    pub contype: i32,
    /// See [`Geom::contype`] (default 1).
    pub conaffinity: i32,
    /// Contact dimensionality: 1 (frictionless), 3 (sliding friction), 4 (plus torsional),
    /// 6 (plus rolling). Default 3.
    pub condim: usize,
    /// Mixing priority: in a contact, the geom with the higher priority supplies `condim`,
    /// `friction`, `solref` and `solimp` (default 0). MuJoCo 4.x has no `solmix`; the
    /// attribute fails loudly, as it does in MuJoCo 4.1.
    pub priority: i32,
    /// `[sliding, torsional, rolling]` friction coefficients (default `[1, 0.005, 0.0001]`).
    pub friction: [f64; 3],
    /// Contact softness `[timeconst, dampratio]`, or `[-stiffness, -damping]` when negative
    /// (default `[0.02, 1]`).
    pub solref: [f64; 2],
    /// Impedance `[d0, dwidth, width, midpoint, power]` (default `[0.9, 0.95, 0.001, 0.5, 2]`).
    pub solimp: [f64; 5],
    /// Distance below which a contact is generated (m, default 0).
    pub margin: f64,
    /// Contacts with distance in `(margin − gap, margin]` are generated but inactive (m,
    /// default 0).
    pub gap: f64,
    /// Index into [`crate::Model::meshes`] when `gtype == Mesh`.
    pub mesh: Option<usize>,
}

/// A mesh asset: where its vertices come from and how they are scaled.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshAsset {
    /// Asset name (MuJoCo's default: the file name without directory and extension).
    pub name: String,
    /// Resolved path: `compiler meshdir` (or `assetdir`), relative to the directory of the
    /// top-level model file, joined with `file`, with `strippath` applied. The loader checks
    /// that the file exists but does not read it.
    pub file: PathBuf,
    /// Per-axis scale applied to the vertices (default `[1, 1, 1]`).
    pub scale: [f64; 3],
    /// MuJoCo's `maxhullvert` (−1: no limit) for the convex hull.
    pub maxhullvert: i32,
    /// MuJoCo's `inertia` attribute (`legacy`, `convex`, `exact`, `shell`). Mesh inertia is
    /// not computed by this crate.
    pub inertia: String,
}

/// An explicit contact pair (`<contact><pair>`). Explicit pairs bypass the `contype` /
/// `conaffinity` filter. [`crate::Model::contact_pairs`] is sorted as MuJoCo sorts it: stably
/// by the body signature `(body(geom1) << 16) + body(geom2)`.
///
/// Every parameter is `Some` when the document (or its default class) gives it, and `None`
/// otherwise. For `None`, MuJoCo uses the `<pair>` defaults, not the geoms' values:
/// `condim` 3, `friction` `[1, 1, 0.005, 0.0001, 0.0001]`, `solref` `[0.02, 1]`,
/// `solreffriction` `[0, 0]`, `solimp` as for geoms, `margin` and `gap` 0. These defaults are
/// checked by `dyncore s0geom` against MuJoCo's compiled `pair_*` arrays.
#[derive(Clone, Debug, PartialEq)]
pub struct ContactPair {
    pub name: String,
    /// The two geoms, ordered as MuJoCo orders them: swapped when `geom1`'s body index is
    /// greater than `geom2`'s, kept as written when both are on one body.
    pub geom1: usize,
    pub geom2: usize,
    pub condim: Option<usize>,
    /// `[tangent1, tangent2, spin, roll1, roll2]`.
    pub friction: Option<[f64; 5]>,
    pub solref: Option<[f64; 2]>,
    pub solreffriction: Option<[f64; 2]>,
    pub solimp: Option<[f64; 5]>,
    pub margin: Option<f64>,
    pub gap: Option<f64>,
}

impl ContactPair {
    /// Resolved parameters with MuJoCo's `<pair>` defaults:
    /// `(condim, friction, solref, solreffriction, solimp, margin, gap)`.
    #[expect(
        clippy::type_complexity,
        reason = "a flat tuple of MuJoCo's pair_* arrays"
    )]
    pub fn resolved(&self) -> (usize, [f64; 5], [f64; 2], [f64; 2], [f64; 5], f64, f64) {
        (
            self.condim.unwrap_or(3),
            self.friction.unwrap_or([1.0, 1.0, 0.005, 0.0001, 0.0001]),
            self.solref.unwrap_or([0.02, 1.0]),
            self.solreffriction.unwrap_or([0.0, 0.0]),
            self.solimp.unwrap_or(DEFAULT_SOLIMP),
            self.margin.unwrap_or(0.0),
            self.gap.unwrap_or(0.0),
        )
    }
}

/// A body pair excluded from automatic contact generation (`<contact><exclude>`), stored with
/// `body1 ≤ body2` and sorted by `(body1 << 16) + body2`, as MuJoCo stores it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ContactExclude {
    pub name: String,
    pub body1: usize,
    pub body2: usize,
}

/// MuJoCo's default `solimp`.
pub const DEFAULT_SOLIMP: [f64; 5] = [0.9, 0.95, 0.001, 0.5, 2.0];
/// MuJoCo's default `solref`.
pub const DEFAULT_SOLREF: [f64; 2] = [0.02, 1.0];
/// MuJoCo's default geom `friction`.
pub const DEFAULT_FRICTION: [f64; 3] = [1.0, 0.005, 0.0001];
