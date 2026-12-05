//! Static vs dynamic role for a body when the user did not declare one.
//!
//! Order of rules (first match wins):
//! 1. An explicit declaration always wins (no note).
//! 2. Name: any token in [`STATIC_NAMES`] (`floor`, `ground`, `wall`, `room`, `stairs`,
//!    `terrain`, large furniture…) → `Static`.
//! 3. Size: a horizontal extent above [`RoleParams::static_extent`] (default 4 m) → `Static`.
//! 4. Mass: above [`RoleParams::static_mass`] (default 300 kg, more than two adults can lift)
//!    → `Static`.
//! 5. Flat: a mesh with no enclosed volume and a thickness under 1% of its extent (a ground
//!    plane) → `Static`.
//! 6. Otherwise `Dynamic`.
//!
//! Rules 2–6 add a `ROLE_GUESSED <kind> (<rule>)` note so the agent can see and override it.

use crate::math::V3;
use crate::types::BodyKind;
use crate::world::materials::tokens;

/// Name tokens that make a body static when no role is declared.
pub const STATIC_NAMES: &[&str] = &[
    "floor",
    "ground",
    "wall",
    "walls",
    "room",
    "stairs",
    "stair",
    "staircase",
    "steps",
    "step",
    "terrain",
    "landscape",
    "ceiling",
    "roof",
    "ramp",
    "platform",
    "building",
    "house",
    "road",
    "street",
    "pavement",
    "sidewalk",
    "plane",
    "grid",
    "column",
    "pillar",
    "fence",
    "counter",
    "worktop",
    "table",
    "desk",
    "shelf",
    "shelves",
    "bookcase",
    "cabinet",
    "wardrobe",
    "sofa",
    "couch",
    "bed",
    "fridge",
    "bench",
    "stage",
    "deck",
    "dock",
    "bridge",
    "rock",
    "boulder",
    "cliff",
    "hill",
    "mountain",
];

#[derive(Clone, Copy, Debug)]
pub struct RoleParams {
    /// Horizontal extent above which an undeclared body is static, metres.
    pub static_extent: f64,
    /// Mass above which an undeclared body is static, kg.
    pub static_mass: f64,
}

impl Default for RoleParams {
    fn default() -> Self {
        Self {
            static_extent: 4.0,
            static_mass: 300.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RoleDecision {
    pub kind: BodyKind,
    /// `None` when declared; otherwise the `ROLE_GUESSED …` note.
    pub note: Option<String>,
}

fn kind_tag(k: BodyKind) -> &'static str {
    match k {
        BodyKind::Static => "static",
        BodyKind::Dynamic => "dynamic",
        BodyKind::Kinematic => "kinematic",
    }
}

fn guessed(kind: BodyKind, why: String) -> RoleDecision {
    RoleDecision {
        kind,
        note: Some(format!("ROLE_GUESSED {} ({why})", kind_tag(kind))),
    }
}

/// Decides the role. `size` is the world-axis bounding-box size, `up` the unit up vector,
/// `volume` the enclosed (possibly estimated) volume.
pub fn decide(
    name: &str,
    declared: Option<BodyKind>,
    size: V3,
    up: V3,
    mass: f64,
    volume: f64,
    params: &RoleParams,
) -> RoleDecision {
    if let Some(kind) = declared {
        return RoleDecision { kind, note: None };
    }
    for t in tokens(name) {
        if STATIC_NAMES.contains(&t.as_str()) {
            return guessed(BodyKind::Static, format!("name '{t}'"));
        }
    }
    // Extent perpendicular to up, measured on the bounding box.
    let vertical = size.dot(up.abs());
    let horiz = [size.x, size.y, size.z]
        .iter()
        .zip([up.x.abs(), up.y.abs(), up.z.abs()])
        .filter(|(_, u)| *u < 0.9)
        .map(|(s, _)| *s)
        .fold(0.0f64, f64::max);
    if horiz > params.static_extent {
        return guessed(
            BodyKind::Static,
            format!("extent {horiz:.2} m > {:.2} m", params.static_extent),
        );
    }
    if mass > params.static_mass {
        return guessed(
            BodyKind::Static,
            format!("mass {mass:.0} kg > {:.0} kg", params.static_mass),
        );
    }
    let extent = size.max_element();
    if volume <= 0.0 && extent > 0.0 && size.min_element() < 0.01 * extent {
        return guessed(
            BodyKind::Static,
            format!("flat, thickness {:.4} m", size.min_element().min(vertical)),
        );
    }
    guessed(BodyKind::Dynamic, "default".into())
}
