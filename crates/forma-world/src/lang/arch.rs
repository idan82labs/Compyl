//! Archetypes: what `make <path> : <word>` builds when nothing else is said, with the
//! defaults the engine picks (reported once on creation, queryable with `ask defaults`).
//!
//! A word resolves, in order, to: a library part already in the world with that name (a new
//! `use` of it), a built-in archetype below (a library part is created once, then used), a
//! container word (`group`, `place`, `room`), or a question: an unknown thing needs its size
//! and material, which change its physics and are never guessed.

/// What an archetype needs to become a thing.
#[derive(Clone, Copy, Debug)]
pub struct Arch {
    pub name: &'static str,
    /// Width (x), depth (y), height (z), metres. Zero = must be stated (a question).
    pub size: [f64; 3],
    pub material: &'static str,
    /// Static things are part of the building; dynamic things rest and can fall.
    pub dynamic: bool,
    /// What the size means when one or two numbers are given (`wall 4m` = length).
    pub one: &'static str,
}

const fn a(
    name: &'static str,
    size: [f64; 3],
    material: &'static str,
    dynamic: bool,
    one: &'static str,
) -> Arch {
    Arch {
        name,
        size,
        material,
        dynamic,
        one,
    }
}

/// Built-in archetypes. Sizes are typical furniture and building dimensions.
pub const ARCHES: &[Arch] = &[
    a("table", [1.6, 0.9, 0.75], "oak", true, "width"),
    a("desk", [1.4, 0.7, 0.75], "oak", true, "width"),
    a("chair", [0.45, 0.45, 0.9], "oak", true, "height"),
    a("stool", [0.35, 0.35, 0.65], "oak", true, "height"),
    a("sofa", [2.0, 0.9, 0.8], "fabric", true, "width"),
    a("bed", [1.6, 2.0, 0.5], "wood", true, "width"),
    a("shelf", [0.9, 0.3, 1.8], "oak", false, "width"),
    a("bookcase", [0.9, 0.35, 2.3], "wood", false, "width"),
    a("cabinet", [0.8, 0.5, 0.9], "oak", true, "width"),
    a("counter", [2.0, 0.6, 0.9], "wood", false, "width"),
    a("island", [1.8, 0.9, 0.9], "oak", false, "width"),
    a("fridge", [0.7, 0.7, 1.8], "steel", true, "height"),
    a("wardrobe", [1.2, 0.6, 2.2], "wood", false, "width"),
    a("nightstand", [0.45, 0.4, 0.55], "wood", true, "height"),
    a("lamp", [0.15, 0.15, 0.4], "brass", true, "height"),
    a("vase", [0.15, 0.15, 0.3], "ceramic", true, "height"),
    a("cup", [0.08, 0.08, 0.1], "ceramic", true, "height"),
    a("mug", [0.09, 0.09, 0.1], "ceramic", true, "height"),
    a("jar", [0.12, 0.12, 0.18], "glass", true, "height"),
    a("book", [0.2, 0.04, 0.25], "paper", true, "height"),
    a("crate", [0.6, 0.4, 0.4], "wood", true, "width"),
    a("rug", [2.0, 1.4, 0.01], "fabric", true, "width"),
    a("door", [1.0, 0.05, 2.1], "wood", false, "width"),
    a("plant", [0.4, 0.4, 0.8], "ceramic", true, "height"),
    a("bench", [1.5, 0.4, 0.45], "oak", true, "width"),
    // Building elements: the length must be said.
    a("wall", [0.0, 0.1, 2.75], "brick", false, "width"),
    a("slab", [0.0, 0.0, 0.25], "concrete", false, "width"),
    a("box", [0.0, 0.0, 0.0], "cardboard", true, "width"),
    a("beam", [0.0, 0.1, 0.2], "steel", false, "width"),
];

/// Typical mass of a furnishing archetype at its default size, kg (estimates of common
/// household items: furniture is a frame or a shell, not a solid block of its material).
/// A `make` without `mass=` takes it, scaled by volume when a size is given, and says it.
/// Building elements (wall, slab, box, beam) are solid: no entry, mass from material.
pub fn typical_mass(name: &str) -> Option<f64> {
    Some(match name {
        "table" => 40.0,
        "desk" => 35.0,
        "chair" => 6.0,
        "stool" => 4.0,
        "sofa" => 45.0,
        "bed" => 60.0,
        "shelf" => 20.0,
        "bookcase" => 50.0,
        "cabinet" => 35.0,
        "counter" => 120.0,
        "island" => 150.0,
        "fridge" => 75.0,
        "wardrobe" => 80.0,
        "nightstand" => 12.0,
        "lamp" => 2.0,
        "vase" => 1.0,
        "cup" => 0.3,
        "mug" => 0.35,
        "jar" => 0.4,
        "book" => 0.6,
        "crate" => 8.0,
        "rug" => 8.0,
        "door" => 25.0,
        "plant" => 6.0,
        "bench" => 20.0,
        _ => return None,
    })
}

/// Container words.
pub const CONTAINERS: [&str; 5] = ["group", "place", "room", "zone", "building"];

/// Metric fasteners `M3`..`M24`: diameter d, length 3d (a box d×d×3d stands in for the
/// cylinder; marked estimated in the doc).
pub fn fastener(word: &str) -> Option<[f64; 3]> {
    let d: f64 = word
        .strip_prefix('M')
        .or(word.strip_prefix('m'))?
        .parse()
        .ok()?;
    (3.0..=24.0)
        .contains(&d)
        .then_some([d / 1000.0, d / 1000.0, 3.0 * d / 1000.0])
}

pub fn get(name: &str) -> Option<&'static Arch> {
    ARCHES.iter().find(|a| a.name == name)
}

/// `books` → `book`, `chairs` → `chair`, `shelves` → `shelf`.
pub fn singular(word: &str) -> Option<&'static Arch> {
    if let Some(s) = word.strip_suffix("ves") {
        if let Some(a) = get(&format!("{s}f")) {
            return Some(a);
        }
    }
    if let Some(s) = word.strip_suffix("es") {
        if let Some(a) = get(s) {
            return Some(a);
        }
    }
    word.strip_suffix('s').and_then(get)
}

/// Every word `make` knows (suggestions).
pub fn words() -> Vec<&'static str> {
    let mut v: Vec<&str> = ARCHES.iter().map(|a| a.name).collect();
    v.extend(CONTAINERS);
    v.push("like");
    v
}
