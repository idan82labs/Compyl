//! Physical materials: density, friction, restitution, and a forgiving name lookup.
//!
//! # Sources
//! Values are typical room-temperature figures transcribed from these references; they
//! were not re-measured or re-checked against the printed tables in this build, so every
//! value carries [`Provenance::Estimated`]:
//! - **[CRC]** CRC Handbook of Chemistry and Physics, 97th ed., "Density of solids" and
//!   "Properties of water/ice" tables (metals, water, ice, glass, minerals).
//! - **[ETB-D]** The Engineering ToolBox, "Densities of Solids", "Wood Species - Densities"
//!   (woods, concrete, brick, foams, paper, leather, textiles).
//! - **[ETB-F]** The Engineering ToolBox, "Friction and Friction Coefficients for Various
//!   Materials" (dry static coefficients).
//! - **[MARKS]** Marks' Standard Handbook for Mechanical Engineers, 11th ed., Table 3.2.1
//!   "Coefficients of static and sliding friction".
//! - **[e]** Restitution: representative values for a drop onto a hard rigid surface
//!   (Serway & Jewett, Physics for Scientists and Engineers, worked values; ball-sport
//!   regulations for rubber). Restitution depends strongly on speed and shape; treat as ±0.15.
//!
//! `friction` is the dry *static* coefficient of the material against itself or an ordinary
//! hard counter-surface (oxidised, not vacuum-clean, metal). Densities are for the solid
//! material; a hollow object modelled as a closed solid (a cardboard box, a bottle) will be
//! over-estimated unless a mass is declared.
//!
//! # Pair combination rule
//! - friction of a contact pair = `sqrt(μa · μb)` (geometric mean; Rapier
//!   `CoefficientCombineRule::GeometricMean`, also the Bullet/PhysX convention). Like-on-like
//!   reproduces the tabulated value; ice or water against anything stays slippery.
//! - restitution of a pair = `(ea + eb) / 2` (arithmetic mean; Rapier
//!   `CoefficientCombineRule::Average`, its default).
//!
//! The simulation track must configure its colliders with the same two rules so that the
//! static oracle and the simulator agree.

use crate::types::{PhysMaterial, Provenance};

/// Reason codes used in [`PhysMaterial::how`].
pub const REASON_TABLE: &str = "MATERIAL_TABLE";
pub const REASON_FROM_OBJECT: &str = "MATERIAL_FROM_OBJECT_NAME";
pub const REASON_DEFAULT: &str = "ASSUMED_DEFAULT";

struct Entry {
    name: &'static str,
    /// Lower-case aliases matched as whole tokens (or as substrings when ≥ 5 characters).
    aliases: &'static [&'static str],
    density: f64,
    friction: f64,
    restitution: f64,
}

const fn e(
    name: &'static str,
    aliases: &'static [&'static str],
    density: f64,
    friction: f64,
    restitution: f64,
) -> Entry {
    Entry {
        name,
        aliases,
        density,
        friction,
        restitution,
    }
}

/// Specific entries come before generic ones (`oak` before `wood`) so they win ties.
#[rustfmt::skip]
static TABLE: &[Entry] = &[
    // Metals. Density [CRC]; μ against steel [MARKS]/[ETB-F]; e [e].
    e("stainless_steel", &["stainless", "inox"],                  8000.0, 0.60, 0.60),
    e("steel",     &["steel", "iron", "metal", "chrome", "chromed"], 7850.0, 0.60, 0.60), // mild steel on steel, dry static 0.74 clean; 0.6 typical
    e("aluminium", &["aluminium", "aluminum", "alu", "alloy"],   2700.0, 0.61, 0.50), // Al on steel 0.61 [MARKS]
    e("brass",     &["brass", "bronze"],                         8500.0, 0.51, 0.50), // brass on steel 0.51 [MARKS]
    e("copper",    &["copper"],                                  8960.0, 0.53, 0.40), // Cu on steel 0.53 [MARKS]
    e("gold",      &["gold"],                         19320.0, 0.49, 0.30), // soft; μ on steel ~0.5 [ETB-F]
    e("lead",      &["lead"],                                   11340.0, 0.95, 0.10), // lead on steel 0.95 [MARKS]
    // Woods. Density at ~12% moisture [ETB-D]; wood on wood 0.25–0.5 dry [ETB-F]; e [e].
    e("oak",       &["oak"],                                      750.0, 0.50, 0.50), // red oak 660-750; oak on oak 0.54 [MARKS]
    e("pine",      &["pine", "fir", "spruce"],            500.0, 0.40, 0.50), // white/yellow pine 350-670
    e("walnut",    &["walnut", "maple", "beech", "cherry", "mahogany", "teak", "birch"], 680.0, 0.45, 0.50),
    e("plywood",   &["plywood", "mdf", "chipboard", "particleboard"], 600.0, 0.45, 0.45),
    e("wood",      &["wood", "wooden", "timber", "lumber", "bamboo"], 600.0, 0.45, 0.50), // generic, between pine and oak
    // Silicates and masonry.
    e("glass",     &["glass", "crystal", "window", "pane"],      2500.0, 0.90, 0.70), // soda-lime 2400-2800 [CRC]; glass on glass 0.9-1.0 [MARKS]
    e("ceramic",   &["ceramic", "porcelain", "china", "pottery", "stoneware", "earthenware", "tile", "terracotta"], 2400.0, 0.50, 0.50), // porcelain 2300-2500 [ETB-D]
    e("concrete",  &["concrete", "cement", "asphalt", "tarmac", "pavement"], 2400.0, 0.62, 0.20), // [ETB-D]; concrete on concrete ~0.6 [ETB-F]
    e("marble",    &["marble"],                                  2700.0, 0.50, 0.50), // 2560-2710 [ETB-D]
    e("granite",   &["granite", "stone", "rock", "slate", "basalt", "cobble", "pebble"], 2700.0, 0.60, 0.40), // granite 2650-2750 [ETB-D]
    e("brick",     &["brick", "masonry"],                        1900.0, 0.60, 0.40), // common brick 1800-2000 [ETB-D]; brick-brick 0.6-0.7
    // Polymers.
    e("abs",       &["abs", "lego"],                             1050.0, 0.50, 0.60), // ABS 1020-1080 [ETB-D]
    e("rubber",    &["rubber", "tyre", "tire", "silicone", "latex"], 1100.0, 1.00, 0.80), // compounded rubber 1100-1200; rubber on concrete ~1.0 [ETB-F]
    e("foam",      &["foam", "sponge", "styrofoam", "polystyrene", "cushion", "pillow", "mattress"], 30.0, 0.80, 0.10), // flexible PU foam 20-40 [ETB-D]
    e("plastic",   &["plastic", "polyethylene", "polypropylene", "pvc", "nylon", "acrylic", "vinyl", "pla"], 950.0, 0.40, 0.60), // HDPE 940-970 [ETB-D]; PE on steel 0.2-0.4
    // Fibres and organics.
    e("cardboard", &["cardboard", "carton", "corrugated", "paperboard"], 120.0, 0.50, 0.20), // corrugated board, bulk [ETB-D]
    e("paper",     &["paper", "book", "notebook", "magazine", "newspaper"], 800.0, 0.40, 0.20), // office paper 700-1150 [ETB-D]
    e("leather",   &["leather", "suede"],                         860.0, 0.60, 0.30), // 860-1020 [ETB-D]; leather on wood 0.3-0.4, on metal 0.6 [ETB-F]
    e("fabric",    &["fabric", "cloth", "cotton", "textile", "wool", "linen", "denim", "velvet", "felt", "carpet", "rug"], 500.0, 0.50, 0.10), // folded textile bulk; cotton fibre 1540
    e("skin",      &["skin", "flesh", "human"],          1060.0, 0.60, 0.20), // soft tissue 1000-1070; skin on surfaces 0.5-0.8
    // Phases of water.
    e("ice",       &["ice", "frozen", "snow"],                    917.0, 0.10, 0.30), // ice Ih at 0 °C [CRC]; ice on ice 0.05-0.1 [ETB-F]
    e("water",     &["water", "liquid", "sea", "ocean", "lake"],  997.0, 0.00, 0.00), // 25 °C [CRC]; a liquid has no static friction
];

/// Object nouns that imply a material when no material name matched (lower confidence).
#[rustfmt::skip]
static OBJECT_HINTS: &[(&str, &str)] = &[
    ("mug", "ceramic"), ("cup", "ceramic"), ("plate", "ceramic"), ("bowl", "ceramic"), ("vase", "ceramic"),
    ("bottle", "glass"), ("jar", "glass"), ("mirror", "glass"),
    ("table", "wood"), ("desk", "wood"), ("chair", "wood"), ("stool", "wood"), ("shelf", "wood"),
    ("bookcase", "wood"), ("cabinet", "wood"), ("door", "wood"), ("crate", "wood"), ("plank", "wood"),
    ("bench", "wood"), ("bed", "wood"),
    ("box", "cardboard"), ("parcel", "cardboard"), ("package", "cardboard"),
    ("ball", "rubber"), ("wheel", "rubber"),
    ("floor", "concrete"), ("ground", "concrete"), ("road", "concrete"), ("street", "concrete"),
    ("stairs", "concrete"), ("stair", "concrete"), ("steps", "concrete"), ("ramp", "concrete"),
    ("wall", "brick"), ("building", "brick"), ("house", "brick"),
    ("sofa", "fabric"), ("couch", "fabric"), ("curtain", "fabric"), ("towel", "fabric"), ("shirt", "fabric"),
    ("can", "aluminium"), ("knife", "steel"), ("fork", "steel"), ("spoon", "steel"), ("pan", "steel"),
    ("pot", "steel"), ("hammer", "steel"), ("wrench", "steel"), ("pipe", "steel"), ("rail", "steel"),
    ("bucket", "plastic"), ("toy", "plastic"), ("phone", "plastic"), ("keyboard", "plastic"),
    ("shoe", "leather"), ("boot", "leather"), ("bag", "leather"), ("wallet", "leather"),
    ("boulder", "granite"), ("coin", "brass"),
];

/// Fallback when nothing matched: water-like density, middling friction and bounce.
pub fn assumed_default() -> PhysMaterial {
    PhysMaterial {
        name: "assumed_default".into(),
        density: 1000.0,
        friction: 0.5,
        restitution: 0.3,
        how: Provenance::Estimated {
            reason: REASON_DEFAULT.into(),
        },
    }
}

fn to_material(en: &Entry, reason: &str) -> PhysMaterial {
    PhysMaterial {
        name: en.name.to_string(),
        density: en.density,
        friction: en.friction,
        restitution: en.restitution,
        how: Provenance::Estimated {
            reason: reason.to_string(),
        },
    }
}

/// Canonical names of every material in the table.
pub fn names() -> Vec<&'static str> {
    TABLE.iter().map(|e| e.name).collect()
}

/// Splits a Blender/Forma name into lower-case alphabetic tokens: strips `.001`-style
/// suffixes, splits on non-letters and on camelCase boundaries.
pub fn tokens(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut prev_lower = false;
    for ch in s.chars() {
        if ch.is_alphabetic() {
            if ch.is_uppercase() && prev_lower && !cur.is_empty() {
                out.push(std::mem::take(&mut cur));
            }
            prev_lower = ch.is_lowercase();
            cur.extend(ch.to_lowercase());
        } else {
            prev_lower = false;
            if !cur.is_empty() {
                out.push(std::mem::take(&mut cur));
            }
        }
    }
    if !cur.is_empty() {
        out.push(cur);
    }
    out
}

fn singular(t: &str) -> &str {
    if t.len() > 3 && t.ends_with('s') && !t.ends_with("ss") {
        &t[..t.len() - 1]
    } else {
        t
    }
}

fn find_entry(name: &str) -> Option<&'static Entry> {
    let toks = tokens(name);
    if toks.is_empty() {
        return None;
    }
    let joined = toks.join("_");
    // 1. Whole canonical name.
    if let Some(en) = TABLE.iter().find(|e| e.name == joined) {
        return Some(en);
    }
    // 2. Any token equal to a name or alias; the first table entry wins (specific first).
    for en in TABLE {
        for t in &toks {
            let t = t.as_str();
            if en.name == t || en.aliases.contains(&t) || en.aliases.contains(&singular(t)) {
                return Some(en);
            }
        }
    }
    // 3. Long aliases as substrings of the squashed name ("brushedsteelframe").
    let squashed: String = toks.concat();
    TABLE.iter().find(|en| {
        en.aliases
            .iter()
            .any(|a| a.len() >= 5 && squashed.contains(a))
    })
}

/// Looks up a material by a material name only (`"brushed_steel"`, `"Wood.001"`,
/// `"OakVeneer"`). Labelled `Estimated { MATERIAL_TABLE }`.
pub fn find(name: &str) -> Option<PhysMaterial> {
    find_entry(name).map(|en| to_material(en, REASON_TABLE))
}

/// Looks up by material name first, then by object nouns (`"coffee mug"` → ceramic,
/// labelled `MATERIAL_FROM_OBJECT_NAME`).
pub fn find_with_hints(name: &str) -> Option<PhysMaterial> {
    if let Some(m) = find(name) {
        return Some(m);
    }
    for t in tokens(name) {
        let t = singular(&t).to_string();
        if let Some((_, mat)) = OBJECT_HINTS.iter().find(|(noun, _)| *noun == t) {
            if let Some(en) = TABLE.iter().find(|en| en.name == *mat) {
                return Some(to_material(en, REASON_FROM_OBJECT));
            }
        }
    }
    None
}

/// Resolves a body's material: the material name if it matches, else hints from the material
/// name and then the object name, else [`assumed_default`]. Never fails.
pub fn lookup(material_name: Option<&str>, object_name: &str) -> PhysMaterial {
    if let Some(m) = material_name.and_then(find) {
        return m;
    }
    if let Some(m) = find(object_name) {
        return m;
    }
    if let Some(m) = material_name.and_then(find_with_hints) {
        return m;
    }
    find_with_hints(object_name).unwrap_or_else(assumed_default)
}

/// Friction of a contact pair: geometric mean `sqrt(μa · μb)`.
pub fn pair_friction(a: &PhysMaterial, b: &PhysMaterial) -> f64 {
    (a.friction.max(0.0) * b.friction.max(0.0)).sqrt()
}

/// Restitution of a contact pair: arithmetic mean `(ea + eb) / 2`.
pub fn pair_restitution(a: &PhysMaterial, b: &PhysMaterial) -> f64 {
    0.5 * (a.restitution + b.restitution)
}
