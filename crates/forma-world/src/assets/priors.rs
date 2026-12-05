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
//! Effective density = mass ÷ the volume the engine measures for the mesh (solid proxy). It
//! folds in hollowness: an upholstered sofa modelled as a closed block is ≈ 120 kg/m³ even
//! though wood is ≈ 600. Every mass derived from it is `Estimated { DENSITY_PRIOR }`; the
//! ABO product weights in `bench/world/assets` measure how wrong it is.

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
    /// Effective density, kg/m³ (see module docs).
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
    ($c:expr, $d:ident, $lo:expr, $hi:expr, $rho:expr, $basis:expr, $src:expr, $load:expr, $syn:expr) => {
        Prior {
            category: $c,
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
    p!("chair", Height, 0.70, 1.25, 450.0, "wood/metal frame, thin upholstery", "NEU,BIFMA", "seat: BIFMA X5.1 static test 2225 N (227 kg); design for 1 adult", "seat seating armchair office dining"),
    p!("sofa", Height, 0.60, 1.10, 120.0, "foam over frame, closed block", "NEU,PZ", "seat: 1 adult per 0.6 m width", "couch settee loveseat seating"),
    p!("stool", Height, 0.40, 0.95, 500.0, "wood/metal", "NEU", "seat: 1 adult", "seat bar seating"),
    p!("bench", Height, 0.35, 1.00, 550.0, "wood/metal", "NEU", "seat: 1 adult per 0.6 m", "seat seating"),
    p!("ottoman", Height, 0.25, 0.55, 100.0, "foam/upholstered block", "PZ", "seat or footrest: 1 adult", "footstool pouf beanbag seat"),
    p!("bed", Max, 1.85, 2.40, 150.0, "mattress foam over frame", "NEU", "1-2 adults", "mattress bedframe"),
    p!("coffee_table", Height, 0.25, 0.60, 600.0, "solid wood/MDF", "NEU,PZ", "top: ~25 kg distributed [estimated]", "table low"),
    p!("side_table", Height, 0.40, 0.90, 600.0, "solid wood/MDF", "NEU", "top: ~15 kg distributed [estimated]", "table end nightstand console"),
    p!("desk", Height, 0.62, 1.60, 550.0, "MDF/wood, hutch included", "BIFMA X5.5,NEU", "top: BIFMA X5.5 functional load ~ 90 kg distributed", "table workstation writing"),
    p!("dining_table", Height, 0.60, 1.10, 600.0, "solid wood/MDF", "NEU", "top: ~50 kg distributed [estimated]", "table kitchen"),
    p!("shelving", Height, 0.40, 2.50, 600.0, "wood/MDF boards", "BIFMA X5.9,NEU", "per shelf: BIFMA X5.9 ~ 0.7 kg per 25 mm width (~ 25 kg per 0.9 m board)", "shelf bookcase bookshelf rack"),
    p!("cabinet", Height, 0.40, 2.40, 350.0, "hollow carcass modelled closed", "BIFMA X5.9,NEU", "top: ~25 kg [estimated]", "cupboard dresser drawers sideboard wardrobe storage"),
    p!("cart", Height, 0.50, 1.20, 400.0, "metal/wood frame", "RET", "per shelf: ~15 kg [estimated]", "trolley"),
    p!("rack", Height, 1.00, 2.00, 400.0, "metal tube", "RET", "rail: ~20 kg [estimated]", "clothes hanger stand"),
    p!("lamp", Height, 0.25, 2.00, 500.0, "metal stand + shade", "RET", "not a support", "light floor desk table lamp"),
    p!("ceiling_light", Max, 0.15, 1.50, 500.0, "metal/glass fitting", "RET", "not a support", "pendant chandelier light"),
    p!("wall_light", Max, 0.10, 0.80, 600.0, "metal/glass fitting", "RET", "not a support", "sconce light"),
    p!("street_light", Height, 2.50, 12.0, 800.0, "steel pole", "RET", "not a support", "lamp post lamppost floodlight"),
    p!("small_light", Max, 0.03, 0.60, 800.0, "metal/glass, small", "RET", "not a support", "lantern torch flashlight candle bulb"),
    p!("cookware", Max, 0.12, 0.60, 4000.0, "steel/iron walls modelled with thickness", "RET", "contents only", "pot pan saucepan skillet kitchen"),
    p!("tableware", Max, 0.05, 0.45, 2300.0, "ceramic/glass walls modelled with thickness", "RET", "contents only", "mug cup bowl plate dish kitchen"),
    p!("utensil", Max, 0.10, 0.60, 700.0, "wood", "RET", "not a support", "spoon board kitchen tool"),
    p!("bottle", Height, 0.10, 0.45, 1100.0, "filled with liquid", "RET", "not a support", "wine flask thermos drink"),
    p!("produce", Max, 0.02, 0.40, 950.0, "fruit/vegetable tissue", "RET", "not a support", "fruit vegetable food"),
    p!("baked_food", Max, 0.04, 0.50, 300.0, "bread/cake crumb", "RET", "not a support", "bread cake pastry food"),
    p!("packaged_food", Max, 0.05, 0.45, 400.0, "box/tin contents", "RET", "not a support", "food box can snack cereal"),
    p!("appliance", Max, 0.15, 2.00, 300.0, "hollow sheet-metal/plastic body", "RET", "top: ~10 kg [estimated]", "kettle stove heater fan fridge"),
    p!("electronics", Max, 0.05, 1.60, 600.0, "plastic case + boards", "RET", "not a support", "tv radio camera computer projector device"),
    p!("floor_clock", Height, 1.60, 2.50, 300.0, "hollow wooden case", "RET", "not a support", "clock grandfather"),
    p!("clock", Max, 0.08, 0.60, 500.0, "case + movement", "RET", "not a support", "alarm mantel wall"),
    p!("hand_tool", Max, 0.08, 1.20, 3000.0, "steel head + wooden handle", "RET", "not a support", "hammer wrench saw screwdriver axe pliers"),
    p!("power_tool", Max, 0.15, 2.00, 1200.0, "motor + plastic/metal case", "RET", "not a support", "drill machine grinder"),
    p!("ladder", Height, 0.50, 4.00, 1000.0, "aluminium/wood rails", "RET", "steps: 1 adult", "stepladder steps"),
    p!("workshop", Max, 0.10, 2.00, 1500.0, "steel equipment", "RET", "top: ~30 kg [estimated]", "vice clamp toolbox chest pump torch welding"),
    p!("planter", Max, 0.10, 1.20, 1300.0, "terracotta/ceramic or soil-filled", "RET", "contents only", "pot flowerpot plant"),
    p!("garden_tool", Max, 0.20, 1.90, 1500.0, "steel head + wooden handle", "RET", "not a support", "shovel rake broom watering can"),
    p!("box", Max, 0.10, 1.50, 300.0, "crate/box, walls or closed", "RET", "top: ~20 kg [estimated]", "crate chest trunk container storage"),
    p!("barrel", Height, 0.30, 1.20, 400.0, "empty drum/barrel modelled closed", "RET", "top: ~30 kg [estimated]", "drum keg container"),
    p!("basket", Max, 0.15, 0.80, 300.0, "woven/plastic walls", "RET", "contents only", "bucket container"),
    p!("bag", Max, 0.20, 1.20, 300.0, "filled sack", "RET", "not a support", "sack"),
    p!("bin", Height, 0.30, 1.40, 200.0, "hollow plastic/metal", "RET", "contents only", "trash can waste garbage"),
    p!("can_bottle", Height, 0.10, 0.80, 600.0, "partly filled can/canister", "RET", "not a support", "jerrycan spray aerosol tin canister cylinder"),
    p!("vase", Height, 0.08, 1.20, 2000.0, "ceramic/metal walls", "RET", "not a support", "vessel urn"),
    p!("wall_decor", Max, 0.10, 2.00, 600.0, "framed panel", "RET", "not a support", "picture frame mirror art painting"),
    p!("figurine", Max, 0.05, 1.20, 1500.0, "resin/stone/ceramic", "RET", "not a support", "statue sculpture ornament"),
    p!("pillow", Max, 0.30, 0.90, 40.0, "fibre fill", "RET", "not a support", "cushion"),
    p!("screen", Height, 1.20, 2.20, 400.0, "framed panels", "RET", "not a support", "divider partition"),
    p!("book", Max, 0.12, 0.45, 700.0, "paper", "RET", "top: ~5 kg [estimated]", "books novel"),
    p!("stationery", Max, 0.05, 0.50, 700.0, "paper/plastic", "RET", "not a support", "pen notebook clipboard office supplies"),
    p!("toy", Max, 0.03, 0.80, 500.0, "plastic/wood", "RET", "not a support", "game lego figure doll board"),
    p!("sports", Max, 0.04, 1.00, 150.0, "air-filled balls, bats", "RET", "not a support", "ball bat racket"),
    p!("instrument", Max, 0.30, 2.00, 400.0, "hollow wooden body", "RET", "not a support", "guitar music"),
    p!("shoe", Max, 0.12, 0.40, 350.0, "leather/rubber with cavity", "RET", "not a support", "boot sneaker footwear"),
    p!("personal_item", Max, 0.03, 1.20, 800.0, "mixed", "RET", "not a support", "watch glasses bag helmet"),
    p!("potted_plant", Height, 0.10, 2.50, 600.0, "pot with soil and foliage", "RET", "not a support", "plant houseplant succulent cactus"),
    p!("plant", Height, 0.05, 5.00, 400.0, "foliage and stems", "RET", "not a support", "shrub bush flower fern"),
    p!("door", Height, 1.90, 2.60, 500.0, "wood door leaf", "NEU", "not a support", "gate"),
    p!("window", Max, 0.40, 3.00, 500.0, "frame and glazing", "NEU", "not a support", "shutter"),
    p!("fence", Max, 0.50, 5.00, 600.0, "wood/metal panel", "RET", "not a support", "barrier gate"),
    p!("outdoor_prop", Max, 0.20, 4.00, 800.0, "mixed outdoor equipment", "RET", "top: ~30 kg [estimated]", "hydrant barrier sign aircon box pipe"),
    p!("vehicle", Max, 2.50, 6.00, 250.0, "car body modelled closed", "RET", "not a support", "car truck"),
    p!("wheel", Max, 0.30, 1.20, 900.0, "rim + tyre", "RET", "not a support", "tyre tire rim"),
    p!("rug", Max, 0.60, 4.00, 300.0, "pile textile", "RET", "floor covering", "carpet mat"),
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
        match UNIT_FACTORS.iter().find(|(f, _)| inside(d * f)) {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_category_once_and_sane() {
        for (i, p) in PRIORS.iter().enumerate() {
            assert!(p.lo > 0.0 && p.hi > p.lo && p.density > 0.0, "{}", p.category);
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
}
