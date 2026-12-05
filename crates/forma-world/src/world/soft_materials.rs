//! Named fabrics, ropes and elastomers for soft objects, every value with its source.
//!
//! An agent names a material ("cotton", "hemp rope", "foam"); the engine reads the physical
//! parameters here and maps them onto solver settings itself (`sim::soft`). Nothing in this
//! table is a solver knob.
//!
//! # Units
//! | quantity | fabric | rope | elastomer |
//! |---|---|---|---|
//! | `density` | kg/m² (areal) | kg/m (linear) | kg/m³ |
//! | `stretch` | N/m, tensile rigidity per unit width (secant) | N, axial rigidity EA | Pa, Young's modulus |
//! | `bending` | N·m, bending rigidity per unit width B | N·m², EI | — (0) |
//! | `thickness` | m, sheet thickness | m, rope diameter | — (0) |
//!
//! Kawabata (KES-FB) bending rigidity is quoted in gf·cm²/cm; 1 gf·cm²/cm =
//! 9.80665e-5 N·m (exact unit conversion, [`GF_CM2_PER_CM`]).
//!
//! # Sources (short keys used per value)
//! - **[VT]** N. Varghese, G. Thilagavathi, "Handle and comfort characteristics of cotton core
//!   spun lycra and polyester/lycra fabrics", JTATM (NC State): plain cotton T1 129.6 g/m²,
//!   B 0.038 gf·cm²/cm (warp 0.056), EMT warp 4.47 % at 500 gf/cm, MIU 0.19.
//! - **[F2F]** "Comparative analysis of low stress mechanical properties of woven and knitted
//!   apparel fabrics", fibre2fashion article 5963: woven cotton shirting B 0.027, W 12.5
//!   mg/cm²; cotton suiting B 0.125 gf·cm²/cm, W 24.6 mg/cm².
//! - **[SINGH]** M. K. Singh (2021), J. Fashion Technol. Textile Eng. 9:4: wool plain 150 g/m²
//!   B 0.053 cN·cm²/cm; mulberry silk twill 180 g/m² B 0.042; PET filament plain 120 g/m²
//!   B 0.074 cN·cm²/cm.
//! - **[ER]** S. H. Eryürük et al. (2015), Tekstil ve Mühendis 22(98) 24–32: wool fabrics
//!   139–232 g/m², drape coefficient 0.405 ± 0.095 (100 % wool, n = 2664 readings).
//! - **[ZL]** D. Žunič Lojen, S. Jevšnik (2007), Fibres & Textiles in Eastern Europe 15(4):
//!   Cusick drape coefficient (30 cm specimen, 18 cm disc) of cotton fabrics 0.34–0.63 and
//!   wool 0.34–0.60 depending on fabric and relaxation time.
//! - **[AJER]** review "Drapeability of natural fibre-made fabrics", AJER 3(3), quoting Fathy &
//!   Ebrahim (2011): 100 % cotton outerwear fabrics drape coefficient 29.8–56.9 %.
//! - **[OZ]** E. Taştan Özkan et al. (2025), Sci. Rep. 15:16713: stretch denims 408–429 g/m²,
//!   drape 89.8–91.5 %.
//! - **[ETB]** The Engineering ToolBox, densities and friction coefficients (rubber, foam).
//! - **[ROPE]** rope makers' catalogue figures for 10 mm three-strand rope (nylon ≈ 6.4 kg/100 m,
//!   breaking load ≈ 20 kN at 30–40 % elongation; manila/hemp ≈ 7.5 kg/100 m, ≈ 8 kN at
//!   ≈ 10–12 %). Typical catalogue values, not one checked datasheet.
//! - **[KES-T]** KES thickness and friction (MIU) of the fabrics above; MIU is measured against
//!   a steel-wire probe, so fabric-on-surface friction is taken from the rigid table's `fabric`
//!   entry instead ([`crate::world::materials`]).
//!
//! Every value is labelled [`Provenance::Estimated`]: a measurement of one fabric stands for
//! the whole class, or a catalogue/handbook figure was transcribed without re-checking. The
//! reason codes say which: `KES_SAMPLE`, `KES_RANGE`, `CATALOGUE`, `HANDBOOK`, `ASSUMED`.

use crate::types::Provenance;

/// 1 gf·cm²/cm in N·m (exact unit conversion).
pub const GF_CM2_PER_CM: f64 = 9.806_65e-5;

/// What kind of soft object a material is meant for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SoftClass {
    Fabric,
    Rope,
    Elastomer,
}

/// One labelled value.
#[derive(Clone, Debug, PartialEq)]
pub struct SoftParam {
    pub value: f64,
    pub unit: &'static str,
    pub how: Provenance,
    /// Short source key (see the module docs).
    pub source: &'static str,
}

/// A named soft material (see the module docs for units).
#[derive(Clone, Debug, PartialEq)]
pub struct SoftMaterial {
    pub name: String,
    pub class: SoftClass,
    pub density: SoftParam,
    pub stretch: SoftParam,
    pub bending: SoftParam,
    /// Poisson's ratio (elastomers; 0 for fabrics and ropes).
    pub poisson: SoftParam,
    /// Coulomb friction against an ordinary hard surface (combined by geometric mean).
    pub friction: SoftParam,
    /// Damping ratio of the material's deformation modes (fraction of critical).
    pub damping: SoftParam,
    /// Internal friction as a rate, 1/s: the part of the particle velocities that is not a
    /// rigid motion decays by `e` per `1/rate` seconds (fabrics and ropes; elastomers use
    /// `damping`).
    pub internal_damping: SoftParam,
    pub thickness: SoftParam,
    /// Largest strain reached in ordinary use; beyond it the result is flagged
    /// (`SOFT_OVERSTRETCH`).
    pub max_strain: SoftParam,
    /// Strain at break: an edge strained past it would tear.
    pub break_strain: SoftParam,
    /// Published Cusick drape-coefficient range (30 cm specimen on an 18 cm disc), fabrics only.
    pub drape: Option<(f64, f64, &'static str)>,
}

struct Row {
    name: &'static str,
    aliases: &'static [&'static str],
    class: SoftClass,
    // (value, reason code, source key)
    density: (f64, &'static str, &'static str),
    stretch: (f64, &'static str, &'static str),
    bending: (f64, &'static str, &'static str),
    poisson: (f64, &'static str, &'static str),
    friction: (f64, &'static str, &'static str),
    damping: (f64, &'static str, &'static str),
    internal_damping: (f64, &'static str, &'static str),
    thickness: (f64, &'static str, &'static str),
    max_strain: (f64, &'static str, &'static str),
    break_strain: (f64, &'static str, &'static str),
    drape: Option<(f64, f64, &'static str)>,
}

const NA: (f64, &str, &str) = (0.0, "NOT_APPLICABLE", "-");
const GF: f64 = GF_CM2_PER_CM;

/// The table. Fabric friction 0.5 is the rigid table's `fabric` entry ([ETB-F]); fabric damping
/// ratios are assumed (KES gives bending hysteresis 2HB, not a viscous ratio).
#[rustfmt::skip]
static TABLE: &[Row] = &[
    Row { name: "cotton", aliases: &["cotton", "tablecloth", "shirting", "linen", "calico", "muslin"], class: SoftClass::Fabric,
        density: (0.13, "KES_SAMPLE", "VT T1 129.6 g/m2; F2F shirting 125 g/m2"),
        stretch: (1.1e4, "KES_SAMPLE", "VT T1 warp: 490 N/m (500 gf/cm) at EMT 4.47 % (secant)"),
        bending: (0.04 * GF, "KES_SAMPLE", "VT T1 B 0.038 gf.cm2/cm; F2F shirting 0.027"),
        poisson: NA,
        friction: (0.5, "HANDBOOK", "rigid table 'fabric' [ETB-F]"),
        damping: (0.5, "ASSUMED", "-"),
        internal_damping: (1.0, "ASSUMED", "residual sway decays e-fold per second; not measured"),
        thickness: (0.6e-3, "KES_SAMPLE", "F2F shirting 0.61 mm"),
        max_strain: (0.045, "KES_SAMPLE", "VT T1 warp EMT 4.47 % at 500 gf/cm"),
        break_strain: (0.15, "ASSUMED", "woven cotton breaks at 10-20 % (typical)"),
        drape: Some((0.30, 0.63, "AJER 29.8-56.9 %; ZL cotton 0.34-0.63")) },
    Row { name: "denim", aliases: &["denim", "jeans", "canvas", "twill"], class: SoftClass::Fabric,
        density: (0.42, "KES_SAMPLE", "OZ 408-429 g/m2"),
        stretch: (2.0e4, "ASSUMED", "heavier twill, about twice cotton shirting"),
        bending: (0.6 * GF, "ASSUMED", "no KES B found; scaled from cotton suiting 0.125 (F2F) by weight"),
        poisson: NA,
        friction: (0.5, "HANDBOOK", "rigid table 'fabric' [ETB-F]"),
        damping: (0.5, "ASSUMED", "-"),
        internal_damping: (1.0, "ASSUMED", "residual sway decays e-fold per second; not measured"),
        thickness: (1.0e-3, "ASSUMED", "12-14 oz denim about 0.8-1.2 mm"),
        max_strain: (0.04, "ASSUMED", "-"),
        break_strain: (0.15, "ASSUMED", "-"),
        drape: Some((0.85, 0.95, "OZ stretch denim 89.8-91.5 %")) },
    Row { name: "silk", aliases: &["silk", "satin", "chiffon", "habotai"], class: SoftClass::Fabric,
        density: (0.06, "KES_RANGE", "habotai/crepe 40-80 g/m2"),
        stretch: (6.0e3, "ASSUMED", "-"),
        bending: (0.015 * GF, "KES_RANGE", "light silks 0.01-0.04 gf.cm2/cm; SINGH twill 0.042 at 180 g/m2"),
        poisson: NA,
        friction: (0.35, "ASSUMED", "smoother than cotton"),
        damping: (0.3, "ASSUMED", "-"),
        internal_damping: (1.0, "ASSUMED", "residual sway decays e-fold per second; not measured"),
        thickness: (0.15e-3, "ASSUMED", "-"),
        max_strain: (0.05, "ASSUMED", "-"),
        break_strain: (0.2, "ASSUMED", "-"),
        drape: Some((0.20, 0.45, "ASSUMED: lighter and softer than cotton")) },
    Row { name: "wool", aliases: &["wool", "suiting", "flannel", "tweed", "felt", "blanket"], class: SoftClass::Fabric,
        density: (0.20, "KES_RANGE", "ER 139-232 g/m2; SINGH 150 g/m2"),
        stretch: (8.0e3, "ASSUMED", "-"),
        bending: (0.08 * GF, "KES_RANGE", "SINGH wool 0.053 cN.cm2/cm; F2F suiting 0.125"),
        poisson: NA,
        friction: (0.5, "HANDBOOK", "rigid table 'fabric' [ETB-F]"),
        damping: (0.5, "ASSUMED", "-"),
        internal_damping: (1.0, "ASSUMED", "residual sway decays e-fold per second; not measured"),
        thickness: (0.9e-3, "ASSUMED", "-"),
        max_strain: (0.06, "ASSUMED", "-"),
        break_strain: (0.25, "ASSUMED", "-"),
        drape: Some((0.31, 0.50, "ER 0.405 +/- 0.095; ZL wool 0.34-0.60")) },
    Row { name: "polyester", aliases: &["polyester", "pet", "flag", "nylon_fabric", "ripstop", "banner"], class: SoftClass::Fabric,
        density: (0.12, "KES_SAMPLE", "SINGH PET filament plain 120 g/m2"),
        stretch: (1.5e4, "ASSUMED", "-"),
        bending: (0.075 * GF, "KES_SAMPLE", "SINGH PET filament B 0.074 cN.cm2/cm"),
        poisson: NA,
        friction: (0.4, "ASSUMED", "-"),
        damping: (0.3, "ASSUMED", "-"),
        internal_damping: (1.0, "ASSUMED", "residual sway decays e-fold per second; not measured"),
        thickness: (0.3e-3, "ASSUMED", "-"),
        max_strain: (0.03, "ASSUMED", "-"),
        break_strain: (0.2, "ASSUMED", "-"),
        drape: Some((0.30, 0.60, "ASSUMED: woven PET similar to cotton")) },
    Row { name: "nylon_rope", aliases: &["nylon", "rope", "cord", "line"], class: SoftClass::Rope,
        density: (0.064, "CATALOGUE", "ROPE 10 mm 3-strand nylon 6.4 kg/100 m"),
        stretch: (6.0e4, "CATALOGUE", "ROPE about 20 kN at 30-40 % elongation (secant EA)"),
        bending: (2.0e-4, "ASSUMED", "not simulated (see sim::soft)"),
        poisson: NA,
        friction: (0.3, "ASSUMED", "nylon on wood/steel 0.2-0.4"),
        damping: (0.5, "ASSUMED", "-"),
        internal_damping: (1.0, "ASSUMED", "residual sway decays e-fold per second; not measured"),
        thickness: (0.010, "CATALOGUE", "10 mm diameter"),
        max_strain: (0.10, "CATALOGUE", "working load about 1/10 of break"),
        break_strain: (0.35, "CATALOGUE", "ROPE 30-40 %"),
        drape: None },
    Row { name: "hemp_rope", aliases: &["hemp", "manila", "jute", "sisal"], class: SoftClass::Rope,
        density: (0.075, "CATALOGUE", "ROPE 10 mm manila/hemp 7.5 kg/100 m"),
        stretch: (7.0e4, "CATALOGUE", "ROPE about 8 kN at 10-12 % elongation (secant EA)"),
        bending: (5.0e-4, "ASSUMED", "not simulated (see sim::soft)"),
        poisson: NA,
        friction: (0.5, "ASSUMED", "natural fibre on wood 0.4-0.6"),
        damping: (0.5, "ASSUMED", "-"),
        internal_damping: (1.0, "ASSUMED", "residual sway decays e-fold per second; not measured"),
        thickness: (0.010, "CATALOGUE", "10 mm diameter"),
        max_strain: (0.04, "CATALOGUE", "working load about 1/5 of break"),
        break_strain: (0.11, "CATALOGUE", "ROPE 10-12 %"),
        drape: None },
    Row { name: "rubber", aliases: &["rubber", "silicone", "latex", "elastomer", "gel"], class: SoftClass::Elastomer,
        density: (1100.0, "HANDBOOK", "ETB compounded rubber 1100-1200 kg/m3"),
        stretch: (1.5e6, "HANDBOOK", "soft rubber (Shore 40A) Young's modulus about 1-2 MPa"),
        bending: NA,
        poisson: (0.45, "HANDBOOK", "rubber 0.49; 0.45 keeps the solver's volume term conditioned"),
        friction: (1.0, "HANDBOOK", "rigid table 'rubber' [ETB-F]"),
        damping: (0.3, "ASSUMED", "-"),
        internal_damping: NA,
        thickness: NA,
        max_strain: (1.0, "HANDBOOK", "-"),
        break_strain: (4.0, "HANDBOOK", "natural rubber 300-700 %"),
        drape: None },
    Row { name: "foam", aliases: &["foam", "sponge", "cushion", "pillow", "mattress"], class: SoftClass::Elastomer,
        density: (30.0, "HANDBOOK", "ETB flexible PU foam 20-40 kg/m3"),
        stretch: (5.0e4, "HANDBOOK", "flexible PU foam 20-100 kPa"),
        bending: NA,
        poisson: (0.3, "HANDBOOK", "open-cell foam 0.2-0.35"),
        friction: (0.8, "HANDBOOK", "rigid table 'foam'"),
        damping: (0.8, "ASSUMED", "foams are strongly damped"),
        internal_damping: NA,
        thickness: NA,
        max_strain: (0.6, "HANDBOOK", "-"),
        break_strain: (1.5, "HANDBOOK", "-"),
        drape: None },
];

fn param(v: (f64, &'static str, &'static str), unit: &'static str) -> SoftParam {
    SoftParam {
        value: v.0,
        unit,
        how: Provenance::Estimated {
            reason: v.1.to_string(),
        },
        source: v.2,
    }
}

fn to_material(r: &Row) -> SoftMaterial {
    let (du, su, bu, tu) = match r.class {
        SoftClass::Fabric => ("kg/m2", "N/m", "N*m", "m"),
        SoftClass::Rope => ("kg/m", "N", "N*m2", "m"),
        SoftClass::Elastomer => ("kg/m3", "Pa", "-", "-"),
    };
    SoftMaterial {
        name: r.name.to_string(),
        class: r.class,
        density: param(r.density, du),
        stretch: param(r.stretch, su),
        bending: param(r.bending, bu),
        poisson: param(r.poisson, "-"),
        friction: param(r.friction, "-"),
        damping: param(r.damping, "-"),
        internal_damping: param(r.internal_damping, "1/s"),
        thickness: param(r.thickness, tu),
        max_strain: param(r.max_strain, "-"),
        break_strain: param(r.break_strain, "-"),
        drape: r.drape,
    }
}

/// Canonical names of every soft material.
pub fn names() -> Vec<&'static str> {
    TABLE.iter().map(|r| r.name).collect()
}

/// Looks a soft material up by name or alias (`"cotton"`, `"Hemp rope"`, `"foam"`), optionally
/// restricted to one class (a rope named "cotton" is not a fabric).
pub fn find(name: &str, class: Option<SoftClass>) -> Option<SoftMaterial> {
    let toks = crate::world::materials::tokens(name);
    let joined = toks.join("_");
    let ok = |r: &&Row| class.is_none_or(|c| c == r.class);
    if let Some(r) = TABLE.iter().filter(ok).find(|r| r.name == joined) {
        return Some(to_material(r));
    }
    for r in TABLE.iter().filter(ok) {
        if toks
            .iter()
            .any(|t| r.name == t || r.aliases.contains(&t.as_str()))
        {
            return Some(to_material(r));
        }
    }
    None
}
