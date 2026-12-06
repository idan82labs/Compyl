//! Category priors: plausible size ranges (for the scale verdict), effective densities (for
//! mass) and load notes (for support surfaces).
//!
//! Sources (ranges are deliberately generous: they flag unit errors, not style):
//! - **[NEU]** Neufert, *Architects' Data*, 4th ed. (Wiley-Blackwell 2012): furniture and
//!   room-element heights (table 0.72–0.76 m, chair seat 0.42–0.46 m, beds 1.90–2.10 m long,
//!   doors 1.98–2.13 m clear height).
//! - **[PZ]** Panero & Zelnik, *Human Dimension & Interior Space* (Whitney 1979):
//!   anthropometric furniture clearances and heights.
//! - **[BIFMA]** ANSI/BIFMA X5.1 (general-purpose office chairs), X5.5 (desk products),
//!   X5.9 (storage units): test geometries and the static loads quoted in the load notes.
//! - **[RET]** typical retail product ranges for small household objects: an engineering
//!   estimate made for this table, not a published standard.
//!
//! **Mass model.** `mass = ρ · min(V_solid, A/2 · t)`: `V_solid` the measured solid volume,
//! `A` the mesh surface area, `t` the category's wall thickness and `ρ` its material
//! density. The cap makes board furniture, vessels and casings modelled as closed boxes
//! weigh what their walls weigh (a bookcase is boards, not a block of wood); `t = 0` means
//! the object is treated as solid (food, upholstery blocks, filled bottles) and `ρ` is then
//! an effective density. Every mass is `Estimated { DENSITY_PRIOR }`; the ABO product
//! weights in `bench/world/assets` measure how wrong it is.

/// Which dimension the size range applies to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Dim {
    /// Height along up in the default (as-authored) pose.
    Height,
    /// Largest of the three bounding-box extents.
    Max,
}

#[derive(Clone, Copy, Debug)]
pub struct Prior {
    pub category: &'static str,
    pub dim: Dim,
    pub lo: f64,
    pub hi: f64,
    /// Wall thickness for the shell cap, metres (0 = treat as solid, no cap).
    pub wall: f64,
    /// Material density (or effective density when `wall` is 0), kg/m³.
    pub density: f64,
    /// What the effective density assumes.
    pub density_basis: &'static str,
    pub source: &'static str,
    /// Load note for support surfaces of this category.
    pub load: &'static str,
    /// Words that also name this category in search.
    pub synonyms: &'static str,
}

macro_rules! p {
    ($c:expr, $wall:expr, $d:ident, $lo:expr, $hi:expr, $rho:expr, $basis:expr, $src:expr, $load:expr, $syn:expr) => {
        Prior {
            category: $c,
            wall: $wall,
            dim: Dim::$d,
            lo: $lo,
            hi: $hi,
            density: $rho,
            density_basis: $basis,
            source: $src,
            load: $load,
            synonyms: $syn,
        }
    };
}

/// One row per engine category (the taxonomy `fetch.py` assigns).
pub const PRIORS: &[Prior] = &[
    p!(
        "chair",
        0.025,
        Height,
        0.70,
        1.25,
        600.0,
        "wood/MDF parts 25 mm",
        "NEU,BIFMA",
        "seat: BIFMA X5.1 static test 2225 N (227 kg); design for 1 adult",
        "seat seating armchair office dining"
    ),
    p!(
        "sofa",
        0.0,
        Height,
        0.60,
        1.10,
        120.0,
        "foam over frame, closed block",
        "NEU,PZ",
        "seat: 1 adult per 0.6 m width",
        "couch settee loveseat seating"
    ),
    p!(
        "stool",
        0.025,
        Height,
        0.40,
        0.95,
        600.0,
        "wood/MDF parts 25 mm",
        "NEU",
        "seat: 1 adult",
        "seat bar seating"
    ),
    p!(
        "bench",
        0.03,
        Height,
        0.35,
        1.00,
        600.0,
        "wood boards 30 mm",
        "NEU",
        "seat: 1 adult per 0.6 m",
        "seat seating"
    ),
    p!(
        "ottoman",
        0.0,
        Height,
        0.25,
        0.55,
        100.0,
        "foam/upholstered block",
        "PZ",
        "seat or footrest: 1 adult",
        "footstool pouf beanbag seat"
    ),
    p!(
        "bed",
        0.0,
        Max,
        1.85,
        2.40,
        150.0,
        "mattress foam over frame",
        "NEU",
        "1-2 adults",
        "mattress bedframe"
    ),
    p!(
        "coffee_table",
        0.018,
        Height,
        0.25,
        0.60,
        650.0,
        "18 mm particleboard/MDF (EN 312)",
        "NEU,PZ",
        "top: ~25 kg distributed [estimated]",
        "table low"
    ),
    p!(
        "side_table",
        0.018,
        Height,
        0.40,
        0.90,
        650.0,
        "18 mm particleboard/MDF (EN 312)",
        "NEU",
        "top: ~15 kg distributed [estimated]",
        "table end nightstand console"
    ),
    p!(
        "desk",
        0.018,
        Height,
        0.62,
        1.60,
        650.0,
        "18 mm particleboard/MDF (EN 312)",
        "BIFMA X5.5,NEU",
        "top: BIFMA X5.5 functional load ~ 90 kg distributed",
        "table workstation writing"
    ),
    p!(
        "dining_table",
        0.02,
        Height,
        0.60,
        1.10,
        650.0,
        "20 mm particleboard/solid wood",
        "NEU",
        "top: ~50 kg distributed [estimated]",
        "table kitchen"
    ),
    p!(
        "shelving",
        0.018,
        Height,
        0.40,
        2.50,
        650.0,
        "18 mm particleboard/MDF (EN 312)",
        "BIFMA X5.9,NEU",
        "per shelf: BIFMA X5.9 ~ 0.7 kg per 25 mm width (~ 25 kg per 0.9 m board)",
        "shelf bookcase bookshelf rack"
    ),
    p!(
        "cabinet",
        0.018,
        Height,
        0.40,
        2.40,
        650.0,
        "18 mm particleboard/MDF (EN 312)",
        "BIFMA X5.9,NEU",
        "top: ~25 kg [estimated]",
        "cupboard dresser drawers sideboard wardrobe storage"
    ),
    p!(
        "cart",
        0.01,
        Height,
        0.50,
        1.20,
        1000.0,
        "tube frame + boards",
        "RET",
        "per shelf: ~15 kg [estimated]",
        "trolley"
    ),
    p!(
        "rack",
        0.002,
        Height,
        1.00,
        2.00,
        7850.0,
        "steel tube 2 mm",
        "RET",
        "rail: ~20 kg [estimated]",
        "clothes hanger stand"
    ),
    p!(
        "lamp",
        0.004,
        Height,
        0.25,
        2.00,
        1500.0,
        "metal/plastic 4 mm",
        "RET",
        "not a support",
        "light floor desk table lamp"
    ),
    p!(
        "ceiling_light",
        0.003,
        Max,
        0.15,
        1.50,
        2000.0,
        "metal/glass 3 mm",
        "RET",
        "not a support",
        "pendant chandelier light"
    ),
    p!(
        "wall_light",
        0.003,
        Max,
        0.10,
        0.80,
        2000.0,
        "metal/glass 3 mm",
        "RET",
        "not a support",
        "sconce light"
    ),
    p!(
        "street_light",
        0.006,
        Height,
        2.50,
        12.0,
        7850.0,
        "steel 6 mm",
        "RET",
        "not a support",
        "lamp post lamppost floodlight"
    ),
    p!(
        "small_light",
        0.003,
        Max,
        0.03,
        0.60,
        2000.0,
        "metal/glass 3 mm",
        "RET",
        "not a support",
        "lantern torch flashlight candle bulb"
    ),
    p!(
        "cookware",
        0.003,
        Max,
        0.12,
        0.60,
        7800.0,
        "steel/brass 3 mm",
        "RET",
        "contents only",
        "pot pan saucepan skillet kitchen"
    ),
    p!(
        "tableware",
        0.005,
        Max,
        0.05,
        0.45,
        2400.0,
        "ceramic/glass 5 mm",
        "RET",
        "contents only",
        "mug cup bowl plate dish kitchen"
    ),
    p!(
        "utensil",
        0.0,
        Max,
        0.10,
        0.60,
        700.0,
        "wood",
        "RET",
        "not a support",
        "spoon board kitchen tool"
    ),
    p!(
        "bottle",
        0.0,
        Height,
        0.10,
        0.45,
        1100.0,
        "filled with liquid",
        "RET",
        "not a support",
        "wine flask thermos drink"
    ),
    p!(
        "produce",
        0.0,
        Max,
        0.02,
        0.40,
        950.0,
        "fruit/vegetable tissue",
        "RET",
        "not a support",
        "fruit vegetable food"
    ),
    p!(
        "baked_food",
        0.0,
        Max,
        0.04,
        0.50,
        300.0,
        "bread/cake crumb",
        "RET",
        "not a support",
        "bread cake pastry food"
    ),
    p!(
        "packaged_food",
        0.0,
        Max,
        0.05,
        0.45,
        400.0,
        "box/tin contents",
        "RET",
        "not a support",
        "food box can snack cereal"
    ),
    p!(
        "appliance",
        0.003,
        Max,
        0.15,
        2.00,
        2500.0,
        "sheet metal + internals, 3 mm equivalent",
        "RET",
        "top: ~10 kg [estimated]",
        "kettle stove heater fan fridge"
    ),
    p!(
        "electronics",
        0.006,
        Max,
        0.05,
        1.60,
        1800.0,
        "plastic case + boards, 6 mm equivalent",
        "RET",
        "not a support",
        "tv radio camera computer projector device"
    ),
    p!(
        "floor_clock",
        0.015,
        Height,
        1.60,
        2.50,
        650.0,
        "15 mm wood case",
        "RET",
        "not a support",
        "clock grandfather"
    ),
    p!(
        "clock",
        0.004,
        Max,
        0.08,
        0.60,
        1200.0,
        "4 mm case",
        "RET",
        "not a support",
        "alarm mantel wall"
    ),
    p!(
        "hand_tool",
        0.0,
        Max,
        0.08,
        1.20,
        3000.0,
        "steel head + wooden handle",
        "RET",
        "not a support",
        "hammer wrench saw screwdriver axe pliers"
    ),
    p!(
        "power_tool",
        0.0,
        Max,
        0.15,
        2.00,
        1200.0,
        "motor + plastic/metal case",
        "RET",
        "not a support",
        "drill machine grinder"
    ),
    p!(
        "ladder",
        0.002,
        Height,
        0.50,
        4.00,
        2700.0,
        "aluminium 2 mm",
        "RET",
        "steps: 1 adult",
        "stepladder steps"
    ),
    p!(
        "workshop",
        0.003,
        Max,
        0.10,
        2.00,
        7850.0,
        "steel 3 mm",
        "RET",
        "top: ~30 kg [estimated]",
        "vice clamp toolbox chest pump torch welding"
    ),
    p!(
        "planter",
        0.01,
        Max,
        0.10,
        1.20,
        1800.0,
        "terracotta/ceramic 10 mm (empty)",
        "RET",
        "contents only",
        "pot flowerpot plant"
    ),
    p!(
        "garden_tool",
        0.0,
        Max,
        0.20,
        1.90,
        1500.0,
        "steel head + wooden handle",
        "RET",
        "not a support",
        "shovel rake broom watering can"
    ),
    p!(
        "box",
        0.012,
        Max,
        0.10,
        1.50,
        500.0,
        "wood/plastic boards 12 mm",
        "RET",
        "top: ~20 kg [estimated]",
        "crate chest trunk container storage"
    ),
    p!(
        "barrel",
        0.01,
        Height,
        0.30,
        1.20,
        900.0,
        "staves/drum wall 10 mm equivalent",
        "RET",
        "top: ~30 kg [estimated]",
        "drum keg container"
    ),
    p!(
        "basket",
        0.005,
        Max,
        0.15,
        0.80,
        500.0,
        "woven/plastic 5 mm",
        "RET",
        "contents only",
        "bucket container"
    ),
    p!(
        "bag",
        0.0,
        Max,
        0.20,
        1.20,
        300.0,
        "filled sack",
        "RET",
        "not a support",
        "sack"
    ),
    p!(
        "bin",
        0.003,
        Height,
        0.30,
        1.40,
        1000.0,
        "plastic/metal 3 mm",
        "RET",
        "contents only",
        "trash can waste garbage"
    ),
    p!(
        "can_bottle",
        0.0,
        Height,
        0.10,
        0.80,
        600.0,
        "partly filled can/canister",
        "RET",
        "not a support",
        "jerrycan spray aerosol tin canister cylinder"
    ),
    p!(
        "vase",
        0.008,
        Height,
        0.08,
        1.20,
        2200.0,
        "ceramic 8 mm",
        "RET",
        "not a support",
        "vessel urn"
    ),
    p!(
        "wall_decor",
        0.02,
        Max,
        0.10,
        2.00,
        600.0,
        "framed panel 20 mm",
        "RET",
        "not a support",
        "picture frame mirror art painting"
    ),
    p!(
        "figurine",
        0.0,
        Max,
        0.05,
        1.20,
        1500.0,
        "resin/stone/ceramic",
        "RET",
        "not a support",
        "statue sculpture ornament"
    ),
    p!(
        "pillow",
        0.0,
        Max,
        0.30,
        0.90,
        40.0,
        "fibre fill",
        "RET",
        "not a support",
        "cushion"
    ),
    p!(
        "screen",
        0.02,
        Height,
        1.20,
        2.20,
        500.0,
        "framed panels 20 mm",
        "RET",
        "not a support",
        "divider partition"
    ),
    p!(
        "book",
        0.0,
        Max,
        0.12,
        0.45,
        700.0,
        "paper",
        "RET",
        "top: ~5 kg [estimated]",
        "books novel"
    ),
    p!(
        "stationery",
        0.0,
        Max,
        0.05,
        0.50,
        700.0,
        "paper/plastic",
        "RET",
        "not a support",
        "pen notebook clipboard supplies"
    ),
    p!(
        "toy",
        0.003,
        Max,
        0.03,
        0.80,
        1100.0,
        "hollow plastic 3 mm",
        "RET",
        "not a support",
        "game lego figure doll board"
    ),
    p!(
        "sports",
        0.003,
        Max,
        0.04,
        1.00,
        1100.0,
        "hollow ball/shell 3 mm",
        "RET",
        "not a support",
        "ball bat racket"
    ),
    p!(
        "instrument",
        0.004,
        Max,
        0.30,
        2.00,
        600.0,
        "thin wooden body 4 mm",
        "RET",
        "not a support",
        "guitar music"
    ),
    p!(
        "shoe",
        0.008,
        Max,
        0.12,
        0.40,
        900.0,
        "leather/rubber 8 mm",
        "RET",
        "not a support",
        "boot sneaker footwear"
    ),
    p!(
        "personal_item",
        0.0,
        Max,
        0.03,
        1.20,
        800.0,
        "mixed",
        "RET",
        "not a support",
        "watch glasses bag helmet"
    ),
    p!(
        "potted_plant",
        0.0,
        Height,
        0.10,
        2.50,
        600.0,
        "pot with soil and foliage",
        "RET",
        "not a support",
        "plant houseplant succulent cactus"
    ),
    p!(
        "plant",
        0.0,
        Height,
        0.05,
        5.00,
        400.0,
        "foliage and stems",
        "RET",
        "not a support",
        "shrub bush flower fern"
    ),
    p!(
        "door",
        0.04,
        Height,
        1.90,
        2.60,
        500.0,
        "40 mm door leaf",
        "NEU",
        "not a support",
        "gate"
    ),
    p!(
        "window",
        0.03,
        Max,
        0.40,
        3.00,
        1500.0,
        "frame and glazing 30 mm",
        "NEU",
        "not a support",
        "shutter"
    ),
    p!(
        "fence",
        0.02,
        Max,
        0.50,
        5.00,
        600.0,
        "20 mm boards",
        "RET",
        "not a support",
        "barrier gate"
    ),
    p!(
        "outdoor_prop",
        0.004,
        Max,
        0.20,
        4.00,
        7850.0,
        "steel 4 mm",
        "RET",
        "top: ~30 kg [estimated]",
        "hydrant barrier sign aircon box pipe"
    ),
    p!(
        "vehicle",
        0.0,
        Max,
        2.50,
        6.00,
        250.0,
        "car body modelled closed",
        "RET",
        "not a support",
        "car truck"
    ),
    p!(
        "wheel",
        0.0,
        Max,
        0.30,
        1.20,
        900.0,
        "rim + tyre",
        "RET",
        "not a support",
        "tyre tire rim"
    ),
    p!(
        "rug",
        0.0,
        Max,
        0.60,
        4.00,
        300.0,
        "pile textile",
        "RET",
        "floor covering",
        "carpet mat"
    ),
];

/// Prior for a category, if known.
pub fn prior(category: &str) -> Option<&'static Prior> {
    PRIORS.iter().find(|p| p.category == category)
}

/// Unit factors tried when a size is out of its range: (factor, likely cause).
pub const UNIT_FACTORS: &[(f64, &str)] = &[
    (0.001, "authored in mm"),
    (0.01, "authored in cm"),
    (0.0254, "authored in inches"),
    (0.1, "authored in dm or 10x"),
    (0.3048, "authored in feet"),
    (10.0, "0.1x"),
    (100.0, "authored in hm or 0.01x"),
    (1000.0, "authored in km or 0.001x"),
];

/// Scale verdict for one asset.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ScaleVerdict {
    /// `ok`, `borderline`, `wrong_scale`, `out_of_prior` or `no_prior`.
    pub verdict: String,
    pub dim: Option<Dim>,
    pub measured_m: f64,
    pub lo: f64,
    pub hi: f64,
    /// Factor that would bring the measurement into range, with its likely cause.
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub likely_factor: Option<(f64, String)>,
    pub source: String,
}

/// Judges `height` / `max_dim` (metres, as authored) against the category prior. Never
/// changes the asset.
pub fn scale_verdict(category: &str, height: f64, max_dim: f64) -> ScaleVerdict {
    let Some(p) = prior(category) else {
        return ScaleVerdict {
            verdict: "no_prior".into(),
            dim: None,
            measured_m: max_dim,
            lo: 0.0,
            hi: 0.0,
            likely_factor: None,
            source: String::new(),
        };
    };
    let d = match p.dim {
        Dim::Height => height,
        Dim::Max => max_dim,
    };
    let inside = |x: f64| x >= p.lo && x <= p.hi;
    let (verdict, likely) = if inside(d) {
        ("ok", None)
    } else if d >= p.lo / 1.5 && d <= p.hi * 1.5 {
        ("borderline", None)
    } else {
        // Of the unit factors that land inside the range, the one closest (in log) to the
        // range's geometric centre.
        let centre = (p.lo * p.hi).sqrt().ln();
        match UNIT_FACTORS
            .iter()
            .filter(|(f, _)| inside(d * f))
            .min_by(|a, b| {
                ((d * a.0).ln() - centre)
                    .abs()
                    .total_cmp(&((d * b.0).ln() - centre).abs())
            }) {
            Some((f, why)) => ("wrong_scale", Some((*f, (*why).to_string()))),
            None => ("out_of_prior", None),
        }
    };
    ScaleVerdict {
        verdict: verdict.into(),
        dim: Some(p.dim),
        measured_m: d,
        lo: p.lo,
        hi: p.hi,
        likely_factor: likely,
        source: p.source.into(),
    }
}

// ---------------------------------------------------------------------------------------
// Knowledge for world checks: `priors.json` (built by `bench/world/assets/priors_build.py`
// from the measured library, published listings and cited sources; every number carries
// its basis and n).

/// A 90 % range with its sample size.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Range {
    pub lo: f64,
    pub hi: f64,
    pub median: f64,
    pub n: usize,
}

impl Range {
    pub fn contains(&self, v: f64) -> bool {
        (self.lo..=self.hi).contains(&v)
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct UpPrior {
    pub axis: String,
    pub default_rests: usize,
    pub n: usize,
    pub basis: String,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FrontPrior {
    pub mode: String,
    pub share: f64,
    pub counts: std::collections::BTreeMap<String, usize>,
    pub n: usize,
    pub basis: String,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LoadPrior {
    pub test_load_n: Option<f64>,
    pub what: String,
    pub source: String,
    /// Whether the figure was found in the cited source when the file was built.
    pub checked: bool,
}

/// Knowledge about one category.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CategoryPrior {
    pub n: usize,
    /// `length` (longer horizontal side), `width`, `height`, metres.
    pub dims_m: std::collections::BTreeMap<String, Range>,
    pub dims_basis: String,
    pub mass_kg: Option<Range>,
    pub bulk_density_kg_m3: Option<Range>,
    pub mass_basis: String,
    pub up: UpPrior,
    pub front: FrontPrior,
    /// `floor`, `on_table`, `on_wall`, `hangs` or `inside`.
    pub support: String,
    pub support_basis: String,
    pub rooms: Vec<String>,
    pub rooms_basis: String,
    pub load: Option<LoadPrior>,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MassPrior {
    pub value: f64,
    pub lo: f64,
    pub hi: f64,
    pub basis: String,
}

/// Knowledge about one asset.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AssetPrior {
    pub category: String,
    /// Length, width, height, metres (measured).
    pub dims_m: [f64; 3],
    pub mass_kg: MassPrior,
    pub front: Option<String>,
    pub rests_as_authored: bool,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Knowledge {
    pub schema: String,
    pub categories: std::collections::BTreeMap<String, CategoryPrior>,
    pub assets: std::collections::BTreeMap<String, AssetPrior>,
}

/// The built-in knowledge file.
pub fn knowledge() -> &'static Knowledge {
    static K: std::sync::OnceLock<Knowledge> = std::sync::OnceLock::new();
    K.get_or_init(|| {
        serde_json::from_str(include_str!("priors.json")).unwrap_or(Knowledge {
            schema: String::new(),
            categories: Default::default(),
            assets: Default::default(),
        })
    })
}

/// Category knowledge, if any.
pub fn category_prior(category: &str) -> Option<&'static CategoryPrior> {
    knowledge().categories.get(category)
}

/// Asset knowledge, if any.
pub fn asset_prior(id: &str) -> Option<&'static AssetPrior> {
    knowledge().assets.get(id)
}

/// Dimensions (length, width, height) outside the category's 90 % ranges, as
/// `(name, value, range)`. Empty when all are inside or the category has no ranges.
pub fn dims_outside(category: &str, lwh: [f64; 3]) -> Vec<(&'static str, f64, &'static Range)> {
    let Some(c) = category_prior(category) else {
        return Vec::new();
    };
    ["length", "width", "height"]
        .into_iter()
        .zip(lwh)
        .filter_map(|(k, v)| {
            let r = c.dims_m.get(k)?;
            (!r.contains(v)).then_some((k, v, r))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_category_once_and_sane() {
        for (i, p) in PRIORS.iter().enumerate() {
            assert!(
                p.lo > 0.0 && p.hi > p.lo && p.density > 0.0,
                "{}",
                p.category
            );
            assert!(
                PRIORS[..i].iter().all(|q| q.category != p.category),
                "{} twice",
                p.category
            );
        }
    }

    #[test]
    fn cm_chair_is_wrong_scale() {
        let v = scale_verdict("chair", 90.0, 90.0);
        assert_eq!(v.verdict, "wrong_scale");
        assert_eq!(v.likely_factor.map(|f| f.0), Some(0.01));
        assert_eq!(scale_verdict("chair", 0.9, 0.9).verdict, "ok");
    }

    #[test]
    fn knowledge_file_parses_with_bases() {
        let k = knowledge();
        assert_eq!(k.schema, "forma.priors/1");
        assert!(k.categories.len() >= 25, "{}", k.categories.len());
        assert!(k.assets.len() >= 300, "{}", k.assets.len());
        let c = category_prior("chair").expect("chair");
        let h = &c.dims_m["height"];
        assert!(h.n >= 3 && h.lo < h.median && h.median < h.hi);
        assert!(dims_outside("chair", [0.6, 0.55, 0.9]).is_empty());
        assert_eq!(dims_outside("chair", [60.0, 55.0, 90.0]).len(), 3);
        for a in k.assets.values() {
            assert!(!a.mass_kg.basis.is_empty());
            assert!(a.mass_kg.lo <= a.mass_kg.value && a.mass_kg.value <= a.mass_kg.hi);
        }
    }
}
