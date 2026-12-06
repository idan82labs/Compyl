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
    /// Whether `build=` was stated; if not and the mass is, the build follows the BMI
    /// (slim below 18.5, heavy from 30): it sets how much of the mass is muscle.
    pub build_stated: bool,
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
            build_stated: false,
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
    pub girths: [f64; 5],
    /// Acromial height (floor to the skin over the acromion), metres; 0 = not solved.
    pub acromial_height: f64,
    /// Targets not solved (children: the adult survey's dimensions), in the solver's order:
    /// stature, mass, shoulders, hips, legs, arms, feet, chest, waist, buttock, thigh, calf
    /// girths.
    pub free: [bool; 13],
}

/// ANSUR II summary (2012 survey, public 2017), fitted on the TRAINING half only (even
/// subject ids; `bench/world/figures/fit_survey.py` — the odd half is the held-out test set):
/// stature mean and SD (m); ln(mass) | stature intercept, slope, residual SD; and for
/// biacromial, hip breadth, crotch height, acromion–radiale, foot length: intercept, stature
/// slope, mass slope (per kg), residual SD (m), with the residuals' Cholesky factor (they are
/// correlated, up to +0.44 crotch–arm).
pub struct Survey {
    pub stature: (f64, f64),
    pub ln_mass: (f64, f64, f64),
    pub dims: [(f64, f64, f64, f64); 5],
    /// Lower Cholesky factor of the five dimensions' residual covariance (m).
    pub dims_chol: [[f64; 5]; 5],
    /// Chest (nipple height), waist (omphalion) and buttock circumference: intercept,
    /// stature slope, mass slope (per kg), residual SD (m) — fitted on the training half.
    pub girths: [(f64, f64, f64, f64); 3],
    /// The plausibility referee's circumferences (chest, waist, buttock, thigh, calf, neck),
    /// log-log: `ln g = a + b ln S + c ln M` (g, S in m, M in kg), and the overall residual
    /// SD (log units). Log-log holds at the survey's BMI extremes, where a linear fit puts
    /// real people more than 4 SD out.
    pub plaus: [(f64, f64, f64, f64); 6],
    /// Their residual SD (log units) as a function of BMI, `s0 + s1·BMI`: the survey's
    /// spread changes with BMI (fitted on the training half, `bench/world/figures/fit_survey.py`).
    pub plaus_sd: [(f64, f64); 6],
    /// Acromial height: intercept, stature, mass (per kg), crotch height and biacromial
    /// breadth slopes, residual SD (m) — training half.
    pub acromial: (f64, f64, f64, f64, f64, f64),
}

impl Survey {
    /// The survey's median of plausibility circumference `k` (m) at this stature (m) and
    /// mass (kg).
    pub fn plaus_median(&self, k: usize, stature: f64, mass: f64) -> f64 {
        let (a, b, c, _) = self.plaus[k];
        (a + b * stature.ln() + c * mass.ln()).exp()
    }

    /// Residual SD (log units) of plausibility circumference `k` at this stature and mass,
    /// floored at 0.5 %.
    pub fn plaus_sd_at(&self, k: usize, stature: f64, mass: f64) -> f64 {
        let (s0, s1) = self.plaus_sd[k];
        (s0 + s1 * mass / (stature * stature)).max(0.005)
    }

    /// z-score of circumference `g` (m) against the survey at this stature and mass.
    pub fn plaus_z(&self, k: usize, g: f64, stature: f64, mass: f64) -> f64 {
        (g / self.plaus_median(k, stature, mass)).ln() / self.plaus_sd_at(k, stature, mass)
    }
}

pub const SURVEY_MALE: Survey = Survey {
    stature: (1.7557, 0.0686),
    ln_mass: (2.44484, 1.13304, 0.14587),
    dims: [
        (0.20712, 0.09084, 0.00057, 0.01464),
        (0.23098, -0.00553, 0.00146, 0.01286),
        (-0.22208, 0.62865, -0.00042, 0.02350),
        (-0.02200, 0.20049, 0.00006, 0.01055),
        (0.04884, 0.11792, 0.00018, 0.00878),
    ],
    dims_chol: [
        [0.014631, 0.000000, 0.000000, 0.000000, 0.000000],
        [-0.000671, 0.012834, 0.000000, 0.000000, 0.000000],
        [0.000406, -0.003637, 0.023202, 0.000000, 0.000000],
        [0.000450, -0.000279, 0.004046, 0.009721, 0.000000],
        [0.001355, -0.000420, 0.001993, -0.000009, 0.008429],
    ],
    girths: [
        (1.023197, -0.283838, 0.006235, 0.0325),
        (1.021905, -0.436242, 0.007994, 0.0434),
        (0.806046, -0.139075, 0.005357, 0.0269),
    ],
    plaus: [
        (-1.920484, -0.481956, 0.506066, 0.02988),
        (-2.828888, -0.827837, 0.727137, 0.04605),
        (-1.844917, -0.250402, 0.451536, 0.02544),
        (-2.703051, -0.558394, 0.573569, 0.03577),
        (-2.580417, -0.315455, 0.410290, 0.04041),
        (-2.274826, -0.368298, 0.351109, 0.03685),
    ],
    plaus_sd: [
        (0.022626, 0.0002519),
        (0.056305, -0.0003652),
        (0.006310, 0.0006708),
        (0.010301, 0.0009178),
        (0.031964, 0.0003073),
        (0.005070, 0.0011309),
    ],
    acromial: (-0.012420, 0.764600, 0.000630, 0.189150, -0.248500, 0.0138),
};

pub const SURVEY_FEMALE: Survey = Survey {
    stature: (1.6279, 0.0641),
    ln_mass: (1.91310, 1.40729, 0.13442),
    dims: [
        (0.13598, 0.12575, 0.00036, 0.01463),
        (0.26426, -0.03295, 0.00210, 0.01490),
        (-0.17639, 0.59980, -0.00025, 0.02338),
        (-0.02280, 0.19533, 0.00024, 0.01013),
        (0.04307, 0.11520, 0.00023, 0.00838),
    ],
    dims_chol: [
        [0.014616, 0.000000, 0.000000, 0.000000, 0.000000],
        [-0.002121, 0.014731, 0.000000, 0.000000, 0.000000],
        [0.000829, -0.004927, 0.022818, 0.000000, 0.000000],
        [0.000164, -0.000228, 0.004814, 0.008896, 0.000000],
        [0.001353, -0.001197, 0.002456, -0.000073, 0.007796],
    ],
    girths: [
        (0.990014, -0.328923, 0.007264, 0.0420),
        (0.990438, -0.454716, 0.009010, 0.0483),
        (0.832797, -0.168573, 0.006813, 0.0296),
    ],
    plaus: [
        (-1.983258, -0.570440, 0.524007, 0.04344),
        (-2.738411, -0.871803, 0.715211, 0.05513),
        (-1.780947, -0.285105, 0.460802, 0.02811),
        (-2.649046, -0.522461, 0.574269, 0.03587),
        (-2.597308, -0.259798, 0.412990, 0.04443),
        (-2.263136, -0.242143, 0.302594, 0.03647),
    ],
    plaus_sd: [
        (0.025699, 0.0006970),
        (0.033821, 0.0008174),
        (0.011002, 0.0006675),
        (0.018149, 0.0006712),
        (0.026367, 0.0007030),
        (0.005131, 0.0011978),
    ],
    acromial: (-0.000250, 0.778930, 0.000500, 0.169490, -0.272360, 0.0122),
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
        let mut free = [true; 13];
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
            girths: [0.0; 5],
            acromial_height: 0.0,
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
        // Correlated residuals for the unstated dimensions (one draw of five, own stream).
        let resid: [f64; 5] = {
            let mut g = Rng::stream(self.seed, 47);
            let z: [f64; 5] = std::array::from_fn(|_| g.normal().clamp(-3.0, 3.0));
            std::array::from_fn(|i| (0..5).map(|k| sv.dims_chol[i][k] * z[k]).sum::<f64>())
        };
        let mut dim = |k: usize, d: &Option<Dist>| match d {
            Some(d) => d.sample(&mut rng),
            None => {
                let (a, b, c, _) = sv.dims[k];
                a + b * stature + c * mass + vary * resid[k]
            }
        };
        let shoulders = dim(0, &self.shoulders);
        let hips = dim(1, &self.hips);
        let legs = dim(2, &self.legs);
        let arms = dim(3, &self.arms);
        let feet = dim(4, &self.feet);
        // Stated lengths and breadths are judged jointly against the survey, conditional on
        // stature and mass: the Mahalanobis distance of their residuals under the survey's
        // residual covariance. Refused beyond the survey's own envelope: a χ² tail of 1e-4
        // with as many degrees of freedom as dimensions stated (one dimension: 3.9 SD). None of
        // ANSUR II's 6,068 people is beyond it; at the 3-SD tail (0.27 %) 0.4–0.7 % of them
        // would be refused, the survey's lightest man among them.
        {
            const NAMES: [&str; 5] = ["shoulders", "hips", "legs", "arms", "feet"];
            let vals = [shoulders, hips, legs, arms, feet];
            let stated: Vec<usize> = [
                self.shoulders.is_some(),
                self.hips.is_some(),
                self.legs.is_some(),
                self.arms.is_some(),
                self.feet.is_some(),
            ]
            .iter()
            .enumerate()
            .filter(|x| *x.1)
            .map(|x| x.0)
            .collect();
            if !stated.is_empty() {
                let l = &sv.dims_chol;
                let cov = |i: usize, j: usize| (0..5).map(|k| l[i][k] * l[j][k]).sum::<f64>();
                let r: Vec<f64> = stated
                    .iter()
                    .map(|&k| {
                        let (a, b, c, _) = sv.dims[k];
                        vals[k] - (a + b * stature + c * mass)
                    })
                    .collect();
                let n = stated.len();
                let mut m: Vec<Vec<f64>> = (0..n)
                    .map(|i| {
                        let mut row: Vec<f64> = (0..n).map(|j| cov(stated[i], stated[j])).collect();
                        row.push(r[i]);
                        row
                    })
                    .collect();
                // Gaussian elimination on [Σ_S | r] (Σ_S is small and positive definite).
                for c in 0..n {
                    let pivot_row = m[c].clone();
                    for row in m.iter_mut().skip(c + 1) {
                        let f = row[c] / pivot_row[c];
                        for (x, p) in row.iter_mut().zip(&pivot_row).skip(c) {
                            *x -= f * p;
                        }
                    }
                }
                let mut x = vec![0.0; n];
                for i in (0..n).rev() {
                    let s: f64 = (i + 1..n).map(|k| m[i][k] * x[k]).sum();
                    x[i] = (m[i][n] - s) / m[i][i];
                }
                let md2: f64 = r.iter().zip(&x).map(|(a, b)| a * b).sum();
                // χ² quantiles at p = 1e-4 for 1…5 degrees of freedom.
                const CHI: [f64; 5] = [15.14, 18.42, 21.11, 23.51, 25.74];
                if md2 > CHI[n - 1] {
                    let (k, z) = stated
                        .iter()
                        .zip(&r)
                        .map(|(&k, ri)| (k, ri / cov(k, k).sqrt()))
                        .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
                        .expect("stated");
                    let (a, b, c, _) = sv.dims[k];
                    return Err(FigError::Spec(format!(
                        "ERR IMPLAUSIBLE stated {} {:.3} m is {z:+.1} SD from the survey ({:.3} ± {:.3} m) for a {} of {stature:.2} m and {mass:.0} kg; the {} stated dimension(s) together are {:.1} SD out, beyond every real person in the survey -> check the statement",
                        NAMES[k],
                        vals[k],
                        a + b * stature + c * mass,
                        cov(k, k).sqrt(),
                        self.sex.word(),
                        n,
                        md2.sqrt()
                    )));
                }
            }
        }
        // An unstated build follows the stated mass: a BMI 17 person is not of average muscle.
        let build = if !self.build_stated && self.mass.is_some() {
            let bmi = mass / (stature * stature);
            if bmi < 18.5 {
                Build::Slim
            } else if bmi >= 30.0 {
                Build::Heavy
            } else {
                Build::Average
            }
        } else {
            self.build
        };
        let t = Targets {
            sex: self.sex,
            age,
            build,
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
            girths: std::array::from_fn(|k| sv.plaus_median(k, stature, mass)),
            // The survey's acromial height for this stature, mass, crotch height and biacromial
            // breadth (residual SD 1.2–1.4 cm).
            acromial_height: {
                let (a, b, c, d, e, _) = sv.acromial;
                a + b * stature + c * mass + d * legs + e * shoulders
            },
            // Girths (chest, waist, buttock, thigh, calf) are soft targets for every adult:
            // on held-out real people the asset's own blend put the chest +6 % and buttock
            // and thigh −5…−7 % off the person's own girths.
            free: {
                let soft = true;
                let mut f = [!soft; 13];
                f[..7].fill(false);
                f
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
                "build" => {
                    s.build = parse_build(v)?;
                    s.build_stated = true;
                }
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
