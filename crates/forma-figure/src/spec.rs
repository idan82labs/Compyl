//! What an agent asks for: measurable targets or distributions of them, never raw slider
//! values. Unstated dimensions follow the survey: their conditional mean given sex, stature
//! and mass (ANSUR II linear regressions, fitted 2026-12-05 on the public male n=4,082 and
//! female n=1,986 files), plus a seeded residual when `vary=1`.

use crate::rng::Rng;
use crate::{FigError, Result};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sex {
    Female,
    Male,
}

impl Sex {
    pub fn word(self) -> &'static str {
        match self {
            Sex::Female => "female",
            Sex::Male => "male",
        }
    }
    pub fn gender(self) -> f64 {
        match self {
            Sex::Female => 0.0,
            Sex::Male => 1.0,
        }
    }
}

/// A parameter that is a number or a distribution (sampled with the spec's seed).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Dist {
    Fixed(f64),
    Normal { mean: f64, sd: f64 },
    Uniform { lo: f64, hi: f64 },
}

impl Dist {
    pub fn sample(&self, rng: &mut Rng) -> f64 {
        match *self {
            Dist::Fixed(x) => x,
            Dist::Normal { mean, sd } => mean + sd * rng.normal(),
            Dist::Uniform { lo, hi } => lo + (hi - lo) * rng.uniform(),
        }
    }
    pub fn is_fixed(&self) -> bool {
        matches!(self, Dist::Fixed(_))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Build {
    Slim,
    Average,
    Athletic,
    Heavy,
}

impl Build {
    pub fn word(self) -> &'static str {
        match self {
            Build::Slim => "slim",
            Build::Average => "average",
            Build::Athletic => "athletic",
            Build::Heavy => "heavy",
        }
    }
    /// Muscle macro prior.
    pub fn muscle(self) -> f64 {
        match self {
            Build::Slim => 0.4,
            Build::Average => 0.5,
            Build::Athletic => 0.8,
            Build::Heavy => 0.45,
        }
    }
    /// Offset of ln(mass) from the survey's conditional mean given stature.
    pub fn log_mass_offset(self) -> f64 {
        match self {
            Build::Slim => -0.13,
            Build::Average => 0.0,
            Build::Athletic => 0.05,
            Build::Heavy => 0.22,
        }
    }
    /// For children: offset of the weight-for-age z-score.
    pub fn child_z(self) -> f64 {
        match self {
            Build::Slim => -1.0,
            Build::Average | Build::Athletic => 0.0,
            Build::Heavy => 1.5,
        }
    }
}

/// A figure request. Lengths in metres, mass in kg, age in years.
#[derive(Clone, Debug, PartialEq)]
pub struct FigureSpec {
    pub sex: Sex,
    pub age: Dist,
    pub stature: Option<Dist>,
    pub mass: Option<Dist>,
    pub build: Build,
    /// Biacromial breadth.
    pub shoulders: Option<Dist>,
    /// Hip breadth (standing).
    pub hips: Option<Dist>,
    /// Crotch height (inside leg).
    pub legs: Option<Dist>,
    /// Acromion–radiale length (upper arm).
    pub arms: Option<Dist>,
    /// Foot length.
    pub feet: Option<Dist>,
    /// Garments by word (`None` = the default outfit; `Some(empty)` = none, an explicit
    /// opt-in for anatomy or medical use).
    pub wearing: Option<Vec<String>>,
    /// Hair style word (`None` = a default chosen from sex and seed).
    pub hair: Option<String>,
    /// Skin tone word or epidermal melanin volume fraction (`None` = sampled from the seed).
    pub skin: Option<String>,
    /// Iris colour word (`None` = sampled from skin tone and seed).
    pub eyes: Option<String>,
    /// Limb difference (`below_elbow_left`, …; `None` = none).
    pub limb: Option<String>,
    /// 0 = unstated dimensions at their conditional mean; 1 = plus a survey residual.
    pub vary: f64,
    pub seed: u64,
}

impl Default for FigureSpec {
    fn default() -> Self {
        FigureSpec {
            sex: Sex::Female,
            age: Dist::Fixed(30.0),
            stature: None,
            mass: None,
            build: Build::Average,
            shoulders: None,
            hips: None,
            legs: None,
            arms: None,
            feet: None,
            wearing: None,
            hair: None,
            skin: None,
            eyes: None,
            limb: None,
            vary: 0.0,
            seed: 0,
        }
    }
}

/// Resolved numeric targets for one figure.
#[derive(Clone, Debug, PartialEq)]
pub struct Targets {
    pub sex: Sex,
    pub age: f64,
    pub build: Build,
    pub stature: f64,
    pub mass: f64,
    pub shoulders: f64,
    pub hips: f64,
    pub legs: f64,
    pub arms: f64,
    pub feet: f64,
    /// Which targets were stated (true) or followed the survey (false), in the order
    /// stature, mass, shoulders, hips, legs, arms, feet.
    pub stated: [bool; 7],
    /// Fixed extra target weights morphed with the body (the face; see `face::weights`).
    pub face: Vec<(String, f64)>,
    /// Chest, waist (at the navel) and buttock girths, metres (survey regression on
    /// stature and mass; solved softly so fat sits where the population carries it).
    pub girths: [f64; 3],
    /// Targets not solved (children: the adult survey's dimensions), in the solver's order:
    /// stature, mass, shoulders, hips, legs, arms, feet, chest, waist, buttock girths.
    pub free: [bool; 10],
}

/// ANSUR II summary (2012 survey, public 2017): stature mean and SD (m); ln(mass) | stature
/// intercept, slope, residual SD; and for biacromial, hip breadth, crotch height,
/// acromion–radiale, foot length: intercept, stature slope, mass slope (per kg), residual
/// SD (m).
pub struct Survey {
    pub stature: (f64, f64),
    pub ln_mass: (f64, f64, f64),
    pub dims: [(f64, f64, f64, f64); 5],
    /// Chest (nipple height), waist (omphalion) and buttock circumference: intercept,
    /// stature slope, mass slope (per kg), residual SD (m) — fitted on the public files.
    pub girths: [(f64, f64, f64, f64); 3],
}

pub const SURVEY_MALE: Survey = Survey {
    stature: (1.7562, 0.0686),
    ln_mass: (2.44088, 1.13554, 0.14595),
    dims: [
        (0.20459, 0.09168, 0.00059, 0.01447),
        (0.23257, -0.00647, 0.00146, 0.01279),
        (-0.20957, 0.61999, -0.00039, 0.02337),
        (-0.01456, 0.19553, 0.00007, 0.01056),
        (0.04493, 0.12038, 0.00017, 0.00886),
    ],
    girths: [
        (1.036434, -0.290944, 0.006235, 0.0323),
        (1.024906, -0.435768, 0.007962, 0.0440),
        (0.808411, -0.140143, 0.005346, 0.0263),
    ],
};

pub const SURVEY_FEMALE: Survey = Survey {
    stature: (1.6285, 0.0642),
    ln_mass: (2.00997, 1.34671, 0.13523),
    dims: [
        (0.13199, 0.12829, 0.00036, 0.01472),
        (0.26242, -0.03156, 0.00211, 0.01488),
        (-0.20528, 0.61992, -0.00032, 0.02340),
        (-0.01853, 0.19451, 0.00019, 0.01031),
        (0.03785, 0.11804, 0.00024, 0.00831),
    ],
    girths: [
        (0.990341, -0.329162, 0.007269, 0.0426),
        (1.014124, -0.471719, 0.009076, 0.0485),
        (0.846892, -0.178405, 0.006861, 0.0295),
    ],
};

/// Garments worn when the statement says nothing (people are clothed by default).
pub const DEFAULT_OUTFIT: [crate::garment::Kind; 5] = [
    crate::garment::Kind::Underwear,
    crate::garment::Kind::Socks,
    crate::garment::Kind::TShirt,
    crate::garment::Kind::Trousers,
    crate::garment::Kind::Sneakers,
];

impl FigureSpec {
    /// The garments this spec asks for (the default outfit when unstated; underwear is
    /// always added under other clothes).
    pub fn outfit(&self) -> Vec<crate::garment::Kind> {
        use crate::garment::Kind;
        match &self.wearing {
            None => DEFAULT_OUTFIT.to_vec(),
            Some(w) if w.is_empty() => Vec::new(),
            Some(w) => {
                let mut k: Vec<Kind> = w.iter().filter_map(|x| Kind::parse(x)).collect();
                if !k.contains(&Kind::Underwear) {
                    k.push(Kind::Underwear);
                }
                k.sort();
                k.dedup();
                k
            }
        }
    }

    fn resolve_child(&self, age: f64, growth: Option<&crate::growth::Growth>) -> Result<Targets> {
        let g = growth.ok_or_else(|| {
            FigError::Assets(
                "children need the growth charts: run bench/world/figures/fetch_assets.sh".into(),
            )
        })?;
        let male = self.sex == Sex::Male;
        // Own stream: adults' draws are untouched.
        let mut rng = Rng::stream(self.seed, 41);
        let vary = self.vary.clamp(0.0, 1.0);
        // Height and weight z-scores correlated (r = 0.6 [estimated]).
        let zh = vary * rng.normal().clamp(-2.5, 2.5);
        let zw = 0.6 * zh + 0.8 * vary * rng.normal().clamp(-2.5, 2.5) + self.build.child_z();
        let stature = match &self.stature {
            Some(d) => d.sample(&mut rng),
            None => g
                .stature(male, age, zh)
                .ok_or_else(|| FigError::Assets("growth chart: no stature row".into()))?,
        };
        let mass = match &self.mass {
            Some(d) => d.sample(&mut rng),
            None => g
                .weight(male, age, zw)
                .ok_or_else(|| FigError::Assets("growth chart: no weight row".into()))?,
        };
        let mut dim = |d: &Option<Dist>| d.as_ref().map(|d| d.sample(&mut rng)).unwrap_or(0.0);
        let (shoulders, hips, legs, arms, feet) = (
            dim(&self.shoulders),
            dim(&self.hips),
            dim(&self.legs),
            dim(&self.arms),
            dim(&self.feet),
        );
        let stated = [
            self.stature.is_some(),
            self.mass.is_some(),
            self.shoulders.is_some(),
            self.hips.is_some(),
            self.legs.is_some(),
            self.arms.is_some(),
            self.feet.is_some(),
        ];
        let mut free = [true; 10];
        for k in 0..7 {
            free[k] = !stated[k] && k >= 2;
        }
        let t = Targets {
            sex: self.sex,
            age,
            build: self.build,
            stature,
            mass,
            shoulders,
            hips,
            legs,
            arms,
            feet,
            stated,
            face: Vec::new(),
            girths: [0.0; 3],
            free,
        };
        if !(0.6..=2.1).contains(&t.stature) {
            return Err(FigError::Spec(format!(
                "height {:.2} m outside 0.60–2.10 m for age {age:.0}",
                t.stature
            )));
        }
        let bmi = t.mass / (t.stature * t.stature);
        if !(11.0..=40.0).contains(&bmi) {
            return Err(FigError::Spec(format!(
                "mass {:.1} kg at {:.2} m is BMI {bmi:.1}, outside 11–40 for a child",
                t.mass, t.stature
            )));
        }
        Ok(t)
    }

    pub fn survey(&self) -> &'static Survey {
        match self.sex {
            Sex::Male => &SURVEY_MALE,
            Sex::Female => &SURVEY_FEMALE,
        }
    }

    /// Resolve every target for this spec's seed (adults; children need [`Self::resolve_with`]).
    pub fn resolve(&self) -> Result<Targets> {
        self.resolve_with(None)
    }

    /// Resolve every target; under 18 years stature and mass come from the growth charts
    /// (median, or a correlated z-score pair with `vary`), and the adult survey's other
    /// dimensions are left free (not solved) unless stated.
    pub fn resolve_with(&self, growth: Option<&crate::growth::Growth>) -> Result<Targets> {
        let sv = self.survey();
        let mut rng = Rng::stream(self.seed, 1);
        let vary = self.vary.clamp(0.0, 1.0);
        let age = self.age.sample(&mut rng);
        if age < 18.0 {
            return self.resolve_child(age, growth);
        }
        let stature = match &self.stature {
            Some(d) => d.sample(&mut rng),
            None => sv.stature.0 + vary * sv.stature.1 * rng.normal(),
        };
        let mass = match &self.mass {
            Some(d) => d.sample(&mut rng),
            None => (sv.ln_mass.0
                + sv.ln_mass.1 * stature
                + self.build.log_mass_offset()
                + vary * sv.ln_mass.2 * rng.normal())
            .exp(),
        };
        let mut dim = |k: usize, d: &Option<Dist>| match d {
            Some(d) => d.sample(&mut rng),
            None => {
                let (a, b, c, s) = sv.dims[k];
                a + b * stature + c * mass + vary * s * rng.normal()
            }
        };
        let shoulders = dim(0, &self.shoulders);
        let hips = dim(1, &self.hips);
        let legs = dim(2, &self.legs);
        let arms = dim(3, &self.arms);
        let feet = dim(4, &self.feet);
        let t = Targets {
            sex: self.sex,
            age,
            build: self.build,
            stature,
            mass,
            shoulders,
            hips,
            legs,
            arms,
            feet,
            stated: [
                self.stature.is_some(),
                self.mass.is_some(),
                self.shoulders.is_some(),
                self.hips.is_some(),
                self.legs.is_some(),
                self.arms.is_some(),
                self.feet.is_some(),
            ],
            face: Vec::new(),
            // Conditional mean on the (possibly sampled) stature and mass: an independent
            // girth draw would contradict the mass.
            girths: std::array::from_fn(|k| {
                let (a, b, c, _) = sv.girths[k];
                a + b * stature + c * mass
            }),
            // Girths act only outside the typical build (BMI < 18.5 or ≥ 30), where mass
            // alone leaves the shape to the asset's extrapolated weight targets; inside it the
            // asset's own blend is already within about 1 survey SD (silhouette evidence).
            free: {
                let bmi = mass / (stature * stature);
                let soft = !(18.5..30.0).contains(&bmi);
                [
                    false, false, false, false, false, false, false, !soft, !soft, !soft,
                ]
            },
        };
        if !(1.2..=2.3).contains(&t.stature) {
            return Err(FigError::Spec(format!(
                "height {:.2} m outside 1.20–2.30 m -> height=1.70m",
                t.stature
            )));
        }
        if !(crate::model::MIN_AGE_Y..=crate::model::MAX_AGE_Y).contains(&t.age) {
            return Err(FigError::Spec(format!(
                "age {:.0} outside 1–90 -> age=30",
                t.age
            )));
        }
        let bmi = t.mass / (t.stature * t.stature);
        if !(13.0..=50.0).contains(&bmi) {
            return Err(FigError::Spec(format!(
                "mass {:.1} kg at {:.2} m is BMI {bmi:.1}, outside 13–50",
                t.mass, t.stature
            )));
        }
        Ok(t)
    }

    /// Parse the statement form, e.g.
    /// `female age=34 height=1.68m mass=62kg build=athletic seed=3`,
    /// `male height=normal(1.76m,7cm) vary=1 seed=12`.
    pub fn parse(text: &str) -> Result<FigureSpec> {
        let mut s = FigureSpec::default();
        let mut sex_set = false;
        // `wearing "jeans, t-shirt"` and `hair short_curly` read as `key=value`.
        let mut toks: Vec<String> = Vec::new();
        let raw = split_top(text);
        let mut i = 0;
        while i < raw.len() {
            let t = raw[i].trim();
            if ["wearing", "hair", "skin", "eyes"].contains(&t) && i + 1 < raw.len() {
                toks.push(format!("{t}={}", raw[i + 1].trim()));
                i += 2;
                continue;
            }
            toks.push(t.to_string());
            i += 1;
        }
        for tok in toks {
            let t = tok.trim();
            if t.is_empty() || t == "person" || t == ":" {
                continue;
            }
            match t {
                "female" | "woman" | "f" => {
                    s.sex = Sex::Female;
                    sex_set = true;
                    continue;
                }
                "male" | "man" | "m" => {
                    s.sex = Sex::Male;
                    sex_set = true;
                    continue;
                }
                "slim" | "average" | "athletic" | "heavy" => {
                    s.build = parse_build(t)?;
                    continue;
                }
                _ => {}
            }
            let Some((k, v)) = t.split_once('=') else {
                return Err(FigError::Spec(format!(
                    "unknown word '{t}' -> female age=30 height=1.65m mass=60kg build=average"
                )));
            };
            match k {
                "sex" => {
                    s.sex = match v {
                        "female" | "f" => Sex::Female,
                        "male" | "m" => Sex::Male,
                        _ => return Err(FigError::Spec(format!("sex={v} -> sex=female|male"))),
                    };
                    sex_set = true;
                }
                "age" => s.age = parse_dist(v, Unit::Years)?,
                "height" | "stature" => s.stature = Some(parse_dist(v, Unit::Length)?),
                "mass" | "weight" => s.mass = Some(parse_dist(v, Unit::Mass)?),
                "build" => s.build = parse_build(v)?,
                "shoulders" => s.shoulders = Some(parse_dist(v, Unit::Length)?),
                "hips" => s.hips = Some(parse_dist(v, Unit::Length)?),
                "legs" | "inseam" => s.legs = Some(parse_dist(v, Unit::Length)?),
                "arms" | "upperarm" => s.arms = Some(parse_dist(v, Unit::Length)?),
                "feet" | "foot" => s.feet = Some(parse_dist(v, Unit::Length)?),
                "wearing" => {
                    let v = v.trim_matches('"');
                    s.wearing = Some(if v == "none" {
                        Vec::new()
                    } else {
                        let mut items = Vec::new();
                        for w in v.split(',').map(str::trim).filter(|w| !w.is_empty()) {
                            if crate::garment::Kind::parse(w).is_none() {
                                return Err(FigError::Spec(format!(
                                    "garment '{w}' unknown; garments: underwear socks t-shirt shirt trousers jeans shorts skirt dress jacket shoes sneakers, or none"
                                )));
                            }
                            items.push(w.to_ascii_lowercase());
                        }
                        items
                    })
                }
                "hair" => s.hair = Some(v.trim_matches('"').to_ascii_lowercase()),
                "skin" => {
                    let w = v.trim_matches('"').to_ascii_lowercase();
                    if crate::dermis::melanin_of(&w).is_none() {
                        return Err(FigError::Spec(format!(
                            "skin '{w}' unknown; skin: {} or a melanin fraction 0.01-0.45",
                            crate::dermis::TONES.map(|t| t.0).join(" ")
                        )));
                    }
                    s.skin = Some(w);
                }
                "limb" => {
                    let w = v.trim_matches('"').to_ascii_lowercase();
                    if crate::limb::Limb::parse(&w).is_none() {
                        return Err(FigError::Spec(format!(
                            "limb '{w}' unknown; limb: {}",
                            crate::limb::WORDS.join(" ")
                        )));
                    }
                    s.limb = Some(w);
                }
                "eyes" => {
                    let w = v.trim_matches('"').to_ascii_lowercase();
                    if crate::features::iris(Some(&w), 0.0, 0).is_none() {
                        return Err(FigError::Spec(format!(
                            "eyes '{w}' unknown; eyes: {}",
                            crate::features::IRIS.map(|t| t.0).join(" ")
                        )));
                    }
                    s.eyes = Some(w);
                }
                "vary" => {
                    s.vary = v
                        .parse::<f64>()
                        .map_err(|_| FigError::Spec(format!("vary={v} -> vary=1")))?
                }
                "seed" => {
                    s.seed = v
                        .parse::<u64>()
                        .map_err(|_| FigError::Spec(format!("seed={v} -> seed=7")))?
                }
                _ => {
                    return Err(FigError::Spec(format!(
                        "unknown key '{k}'; keys: age height mass build shoulders hips legs arms feet wearing hair skin eyes limb vary seed"
                    )))
                }
            }
        }
        if !sex_set {
            return Err(FigError::Spec(
                "sex not stated -> female ... or male ...".into(),
            ));
        }
        Ok(s)
    }

    /// The canonical statement for this spec (round-trips through [`FigureSpec::parse`]).
    pub fn statement(&self) -> String {
        let mut out = vec![self.sex.word().to_string()];
        out.push(format!("age={}", fmt_dist(&self.age, Unit::Years)));
        let opt = |k: &str, d: &Option<Dist>, u: Unit, out: &mut Vec<String>| {
            if let Some(d) = d {
                out.push(format!("{k}={}", fmt_dist(d, u)));
            }
        };
        opt("height", &self.stature, Unit::Length, &mut out);
        opt("mass", &self.mass, Unit::Mass, &mut out);
        if self.build != Build::Average {
            out.push(format!("build={}", self.build.word()));
        }
        opt("shoulders", &self.shoulders, Unit::Length, &mut out);
        opt("hips", &self.hips, Unit::Length, &mut out);
        opt("legs", &self.legs, Unit::Length, &mut out);
        opt("arms", &self.arms, Unit::Length, &mut out);
        opt("feet", &self.feet, Unit::Length, &mut out);
        if let Some(w) = &self.wearing {
            out.push(if w.is_empty() {
                "wearing=none".to_string()
            } else {
                format!("wearing=\"{}\"", w.join(", "))
            });
        }
        if let Some(h) = &self.hair {
            if h.contains([' ', ',']) {
                out.push(format!("hair=\"{h}\""));
            } else {
                out.push(format!("hair={h}"));
            }
        }
        if let Some(k) = &self.skin {
            out.push(format!("skin={k}"));
        }
        if let Some(e) = &self.eyes {
            out.push(format!("eyes={e}"));
        }
        if let Some(l) = &self.limb {
            out.push(format!("limb={l}"));
        }
        if self.vary != 0.0 {
            out.push(format!("vary={}", self.vary));
        }
        out.push(format!("seed={}", self.seed));
        out.join(" ")
    }
}

fn parse_build(v: &str) -> Result<Build> {
    Ok(match v {
        "slim" => Build::Slim,
        "average" => Build::Average,
        "athletic" | "muscular" => Build::Athletic,
        "heavy" => Build::Heavy,
        _ => {
            return Err(FigError::Spec(format!(
                "build={v} -> build=slim|average|athletic|heavy"
            )))
        }
    })
}

/// Split on whitespace outside parentheses.
fn split_top(text: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut depth = 0i32;
    let mut quoted = false;
    for ch in text.chars() {
        if ch == '"' {
            quoted = !quoted;
            cur.push(ch);
            continue;
        }
        if quoted {
            cur.push(ch);
            continue;
        }
        match ch {
            '(' => {
                depth += 1;
                cur.push(ch);
            }
            ')' => {
                depth -= 1;
                cur.push(ch);
            }
            c if c.is_whitespace() && depth == 0 => {
                if !cur.is_empty() {
                    out.push(std::mem::take(&mut cur));
                }
            }
            c => cur.push(c),
        }
    }
    if !cur.is_empty() {
        out.push(cur);
    }
    out
}

#[derive(Clone, Copy)]
enum Unit {
    Length,
    Mass,
    Years,
}

fn parse_num(v: &str, u: Unit) -> Result<f64> {
    let v = v.trim();
    let (num, scale) = match u {
        Unit::Length => {
            if let Some(n) = v.strip_suffix("mm") {
                (n, 1e-3)
            } else if let Some(n) = v.strip_suffix("cm") {
                (n, 1e-2)
            } else if let Some(n) = v.strip_suffix('m') {
                (n, 1.0)
            } else {
                return Err(FigError::Spec(format!(
                    "'{v}' needs a unit -> {v}m or {v}cm"
                )));
            }
        }
        Unit::Mass => {
            if let Some(n) = v.strip_suffix("kg") {
                (n, 1.0)
            } else if let Some(n) = v.strip_suffix('g') {
                (n, 1e-3)
            } else {
                return Err(FigError::Spec(format!("'{v}' needs a unit -> {v}kg")));
            }
        }
        Unit::Years => (v.strip_suffix('y').unwrap_or(v), 1.0),
    };
    num.parse::<f64>()
        .map(|x| x * scale)
        .map_err(|_| FigError::Spec(format!("'{v}' is not a number")))
}

fn parse_dist(v: &str, u: Unit) -> Result<Dist> {
    let args = |s: &str| -> Result<(f64, f64)> {
        let inner = s
            .split_once('(')
            .and_then(|(_, r)| r.strip_suffix(')'))
            .ok_or_else(|| FigError::Spec(format!("'{s}' -> normal(1.70m,7cm)")))?;
        let (a, b) = inner
            .split_once(',')
            .ok_or_else(|| FigError::Spec(format!("'{s}' needs two arguments")))?;
        Ok((parse_num(a, u)?, parse_num(b, u)?))
    };
    if v.starts_with("normal(") {
        let (mean, sd) = args(v)?;
        Ok(Dist::Normal { mean, sd })
    } else if v.starts_with("uniform(") {
        let (lo, hi) = args(v)?;
        Ok(Dist::Uniform { lo, hi })
    } else {
        Ok(Dist::Fixed(parse_num(v, u)?))
    }
}

fn fmt_num(x: f64, u: Unit) -> String {
    match u {
        Unit::Length => format!("{}m", trim(x, 4)),
        Unit::Mass => format!("{}kg", trim(x, 2)),
        Unit::Years => trim(x, 1),
    }
}

fn trim(x: f64, d: usize) -> String {
    let s = format!("{x:.d$}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    s.to_string()
}

fn fmt_dist(d: &Dist, u: Unit) -> String {
    match *d {
        Dist::Fixed(x) => fmt_num(x, u),
        Dist::Normal { mean, sd } => format!("normal({},{})", fmt_num(mean, u), fmt_num(sd, u)),
        Dist::Uniform { lo, hi } => format!("uniform({},{})", fmt_num(lo, u), fmt_num(hi, u)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_round_trip() {
        let s = FigureSpec::parse(
            "female age=34 height=normal(1.68m,6cm) mass=62kg build=athletic seed=3",
        )
        .expect("parse");
        assert_eq!(s.sex, Sex::Female);
        assert_eq!(s.build, Build::Athletic);
        let again = FigureSpec::parse(&s.statement()).expect("reparse");
        assert_eq!(s, again);
    }

    #[test]
    fn wearing_and_hair_parse_and_round_trip() {
        let s = FigureSpec::parse(
            "female wearing=\"jeans, t-shirt, sneakers\" hair=short_curly seed=2",
        )
        .expect("parse");
        assert_eq!(s.outfit().len(), 4);
        assert_eq!(s.hair.as_deref(), Some("short_curly"));
        let bare = FigureSpec::parse(
            "female wearing \"jeans, t-shirt, sneakers\" hair short_curly seed=2",
        )
        .expect("bare keys");
        assert_eq!(bare, s);
        assert_eq!(FigureSpec::parse(&s.statement()).expect("again"), s);
        assert!(FigureSpec::parse("male wearing=none")
            .expect("none")
            .outfit()
            .is_empty());
        assert_eq!(
            FigureSpec::parse("male").expect("default").outfit().len(),
            5
        );
        assert!(FigureSpec::parse("male wearing=toga").is_err());
    }

    #[test]
    fn errors_name_the_fix() {
        let e = FigureSpec::parse("female height=170").expect_err("unitless");
        assert!(e.to_string().contains("170m or 170cm"), "{e}");
        let e = FigureSpec::parse("height=1.7m").expect_err("no sex");
        assert!(e.to_string().contains("female"), "{e}");
    }

    #[test]
    fn same_seed_same_targets() {
        let s = FigureSpec::parse("male height=normal(1.76m,7cm) vary=1 seed=9").expect("parse");
        assert_eq!(s.resolve().expect("a"), s.resolve().expect("b"));
    }
}
