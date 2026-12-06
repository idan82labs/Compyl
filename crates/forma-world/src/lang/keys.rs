//! Parameter keys: what each `key=value` means, its dimension and a typical value (used to
//! pick the unit an agent most likely meant when it dropped one).

use super::units::Dim;

/// What a key takes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Takes {
    /// A number of this dimension (unit mandatory unless dimensionless).
    Scalar(Dim),
    /// A 3-vector of this dimension.
    Vector(Dim),
    /// A word from a closed list.
    OneOf(&'static [&'static str]),
    /// Any word (material, finish, label).
    Word,
    /// A positive integer.
    Count,
}

/// One key.
#[derive(Clone, Copy, Debug)]
pub struct Key {
    pub name: &'static str,
    pub takes: Takes,
    /// Typical SI value (unit guessing, examples).
    pub typical: f64,
    /// Example value text.
    pub example: &'static str,
    /// Where it applies: `set` (node parameters), `rule`, `arg` (statement arguments).
    pub on: &'static str,
}

const fn k(
    name: &'static str,
    takes: Takes,
    typical: f64,
    example: &'static str,
    on: &'static str,
) -> Key {
    Key {
        name,
        takes,
        typical,
        example,
        on,
    }
}

pub const ROLES: &[&str] = &["static", "dynamic", "kinematic"];
pub const YES_NO: &[&str] = &["yes", "no"];

pub const KEYS: &[Key] = &[
    // node parameters
    k("material", Takes::Word, 0.0, "oak", "set"),
    k("mass", Takes::Scalar(Dim::MASS), 5.0, "2kg", "set"),
    k("role", Takes::OneOf(ROLES), 0.0, "static", "set"),
    k("scale", Takes::Scalar(Dim::NONE), 1.0, "1.2", "set"),
    k("width", Takes::Scalar(Dim::LENGTH), 1.0, "80cm", "set"),
    k("depth", Takes::Scalar(Dim::LENGTH), 0.6, "60cm", "set"),
    k("height", Takes::Scalar(Dim::LENGTH), 0.9, "75cm", "set"),
    // `carry=no`: pos/height changes move the thing alone (the old `set pos`).
    k("carry", Takes::OneOf(YES_NO), 0.0, "no", "set"),
    // `part=chair`: the use instantiates another part, standing where it stood.
    k("part", Takes::Word, 0.0, "chair", "set"),
    k(
        "size",
        Takes::Vector(Dim::LENGTH),
        1.0,
        "(80cm,60cm,75cm)",
        "set",
    ),
    k("pos", Takes::Vector(Dim::LENGTH), 2.0, "(1m,2m,0m)", "set"),
    k("x", Takes::Scalar(Dim::LENGTH), 2.0, "1.5m", "set"),
    k("y", Takes::Scalar(Dim::LENGTH), 2.0, "1.5m", "set"),
    k("z", Takes::Scalar(Dim::LENGTH), 0.5, "75cm", "set"),
    k("yaw", Takes::Scalar(Dim::ANGLE), 1.57, "90deg", "set"),
    k(
        "density",
        Takes::Scalar(Dim::DENSITY),
        700.0,
        "700kg/m3",
        "set",
    ),
    k("friction", Takes::Scalar(Dim::NONE), 0.5, "0.6", "set"),
    k("restitution", Takes::Scalar(Dim::NONE), 0.3, "0.3", "set"),
    k("color", Takes::Word, 0.0, "red", "set"),
    k("finish", Takes::Word, 0.0, "matte", "set"),
    k("floor", Takes::Word, 0.0, "tile", "set"),
    k("label", Takes::Word, 0.0, "\"exit\"", "set"),
    k("kind", Takes::Word, 0.0, "kitchen", "set"),
    k("note", Takes::Word, 0.0, "\"check\"", "set"),
    k("hour", Takes::Scalar(Dim::TIME), 43_200.0, "14h", "set"),
    k("name", Takes::Word, 0.0, "chair_9", "set"),
    // rules
    k(
        "gravity",
        Takes::Scalar(Dim::ACCEL),
        9.81,
        "9.81m/s2",
        "rule",
    ),
    k("seed", Takes::Count, 7.0, "7", "rule"),
    k("fps", Takes::Count, 24.0, "24", "rule"),
    k("reach", Takes::Scalar(Dim::LENGTH), 2.1, "2.1m", "rule"),
    k(
        "door_clear",
        Takes::Scalar(Dim::LENGTH),
        0.9,
        "90cm",
        "rule",
    ),
    k(
        "contact_tol",
        Takes::Scalar(Dim::LENGTH),
        0.002,
        "2mm",
        "rule",
    ),
    k("air", Takes::Scalar(Dim::DENSITY), 1.2, "1.2kg/m3", "rule"),
    // statement arguments
    k("count", Takes::Count, 6.0, "6", "arg"),
    k("gap", Takes::Scalar(Dim::LENGTH), 0.05, "5cm", "arg"),
    k("r", Takes::Scalar(Dim::LENGTH), 0.9, "90cm", "arg"),
    k("step", Takes::Scalar(Dim::LENGTH), 0.5, "50cm", "arg"),
    k("length", Takes::Scalar(Dim::LENGTH), 2.0, "2m", "arg"),
    k("at", Takes::Vector(Dim::LENGTH), 2.0, "(1m,2m,0m)", "arg"),
    k("varied", Takes::Word, 0.0, "yes", "arg"),
    k("angle", Takes::Scalar(Dim::ANGLE), 1.57, "90deg", "arg"),
];

pub fn get(name: &str) -> Option<&'static Key> {
    KEYS.iter().find(|k| k.name == name)
}

pub fn is_key(name: &str) -> bool {
    get(name).is_some()
}

/// Key names usable on `on` (`set`, `rule`, `arg`).
pub fn names(on: &str) -> Vec<&'static str> {
    KEYS.iter().filter(|k| k.on == on).map(|k| k.name).collect()
}

/// An example value text for a key (`75cm`), or `<value>`.
pub fn example(name: &str) -> String {
    get(name).map_or_else(|| "<value>".to_string(), |k| k.example.to_string())
}
