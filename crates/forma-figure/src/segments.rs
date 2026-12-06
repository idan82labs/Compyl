//! Body segments: which bone belongs to which segment, segment densities, and the published
//! inertial tables the measured segments are checked against.

/// Segments in the de Leva (1996) 14-segment model (trunk undivided).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Segment {
    HeadNeck,
    Trunk,
    UpperArmL,
    ForearmL,
    HandL,
    UpperArmR,
    ForearmR,
    HandR,
    ThighL,
    ShankL,
    FootL,
    ThighR,
    ShankR,
    FootR,
}

pub const ALL: [Segment; 14] = [
    Segment::HeadNeck,
    Segment::Trunk,
    Segment::UpperArmL,
    Segment::ForearmL,
    Segment::HandL,
    Segment::UpperArmR,
    Segment::ForearmR,
    Segment::HandR,
    Segment::ThighL,
    Segment::ShankL,
    Segment::FootL,
    Segment::ThighR,
    Segment::ShankR,
    Segment::FootR,
];

/// Body-fat fraction the Dempster densities stand for: the Siri (1961) inverse of their
/// volume-weighted whole-body mean, about 1055 kg/m³ (`4.95/1.055 − 4.50`).
pub const REF_FAT: f64 = 0.19;

impl Segment {
    pub fn code(self) -> &'static str {
        match self {
            Segment::HeadNeck => "head",
            Segment::Trunk => "trunk",
            Segment::UpperArmL => "uarm_l",
            Segment::ForearmL => "farm_l",
            Segment::HandL => "hand_l",
            Segment::UpperArmR => "uarm_r",
            Segment::ForearmR => "farm_r",
            Segment::HandR => "hand_r",
            Segment::ThighL => "thigh_l",
            Segment::ShankL => "shank_l",
            Segment::FootL => "foot_l",
            Segment::ThighR => "thigh_r",
            Segment::ShankR => "shank_r",
            Segment::FootR => "foot_r",
        }
    }

    /// Tissue density at body-fat fraction `fat`, kg/m³: the Dempster density shifted by
    /// the two-compartment (Siri 1961) specific volume of the fat above or below the
    /// reference fraction [`REF_FAT`]: `1/ρ = 1/ρ_D + (fat − REF_FAT)(1/900 − 1/1100)`.
    /// Cadaver densities are one body composition; a person with 40 % fat is lighter per
    /// litre than one with 12 %, everywhere.
    pub fn density_at(self, fat: f64) -> f64 {
        1.0 / (1.0 / self.density() + (fat - REF_FAT) * (1.0 / 900.0 - 1.0 / 1100.0))
    }

    /// Tissue density, kg/m³: Dempster (1955) cadaver densities as tabulated by Winter
    /// (2009, Table 4.1). Lung gas is handled separately (see `measure`).
    pub fn density(self) -> f64 {
        match self {
            Segment::HeadNeck => 1110.0,
            Segment::Trunk => 1030.0,
            Segment::UpperArmL | Segment::UpperArmR => 1070.0,
            Segment::ForearmL | Segment::ForearmR => 1130.0,
            Segment::HandL | Segment::HandR => 1160.0,
            Segment::ThighL | Segment::ThighR => 1050.0,
            Segment::ShankL | Segment::ShankR => 1090.0,
            Segment::FootL | Segment::FootR => 1100.0,
        }
    }

    /// de Leva (1996, J Biomech 29:1223, Table 4) mass fraction of body mass, for the
    /// given sex (`male` true) — the published reference the measured masses are checked
    /// against (not used to compute them).
    pub fn de_leva_mass_fraction(self, male: bool) -> f64 {
        let (m, f) = match self {
            Segment::HeadNeck => (0.0694, 0.0668),
            Segment::Trunk => (0.4346, 0.4257),
            Segment::UpperArmL | Segment::UpperArmR => (0.0271, 0.0255),
            Segment::ForearmL | Segment::ForearmR => (0.0162, 0.0138),
            Segment::HandL | Segment::HandR => (0.0061, 0.0056),
            Segment::ThighL | Segment::ThighR => (0.1416, 0.1478),
            Segment::ShankL | Segment::ShankR => (0.0433, 0.0481),
            Segment::FootL | Segment::FootR => (0.0137, 0.0129),
        };
        if male {
            m
        } else {
            f
        }
    }
}

/// Segment of a skeleton bone (default MakeHuman skeleton names).
pub fn bone_segment(bone: &str) -> Segment {
    let side_l = bone.ends_with(".L");
    let pick = |l: Segment, r: Segment| if side_l { l } else { r };
    let b = bone.trim_end_matches(".L").trim_end_matches(".R");
    if b.starts_with("upperarm") || b.starts_with("shoulder") {
        pick(Segment::UpperArmL, Segment::UpperArmR)
    } else if b.starts_with("lowerarm") {
        pick(Segment::ForearmL, Segment::ForearmR)
    } else if b.starts_with("wrist") || b.starts_with("metacarpal") || b.starts_with("finger") {
        pick(Segment::HandL, Segment::HandR)
    } else if b.starts_with("upperleg") {
        pick(Segment::ThighL, Segment::ThighR)
    } else if b.starts_with("lowerleg") {
        pick(Segment::ShankL, Segment::ShankR)
    } else if b.starts_with("foot") || b.starts_with("toe") {
        pick(Segment::FootL, Segment::FootR)
    } else if b.starts_with("root")
        || b.starts_with("spine")
        || b.starts_with("pelvis")
        || b.starts_with("clavicle")
        || b.starts_with("breast")
    {
        Segment::Trunk
    } else {
        // neck, head, jaw, eyes, tongue and the facial bones.
        Segment::HeadNeck
    }
}
