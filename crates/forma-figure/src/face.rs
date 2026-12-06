//! Face shape: five head and face dimensions solved to the survey, the rest sampled, so no two
//! faces are the same; and expressions through the face bones.
//!
//! **Solved** (ANSUR II definitions, survey in metres): head breadth (widest above the ears),
//! head length (glabella → opisthocranion), bizygomatic breadth, interpupillary breadth,
//! menton–sellion length — by the asset family's head-scale-horiz, head-scale-depth,
//! cheek-bones, eye-trans and chin-height targets, Levenberg–Marquardt as for the body.
//! Targets are the survey's conditional mean on stature plus a residual drawn from the
//! survey's own residual covariance (Cholesky factors below, fitted on the training half: 2,040 men and 990
//! women, even subject ids): a face is a sample of the population, correlated as the population is.
//! **Sampled** (seeded, not solved — the survey has no such measures): nose width, height,
//! hump, tip and nostrils; mouth width and lip volumes; chin projection and width; brow
//! height; eye and ear size; and one of three head shapes (oval, round, square).
//!
//! Under 18 years the survey (adults) does not apply: the child head of the asset is kept and
//! only the sampled shape variety is added.

use crate::figure::Prep;
use crate::math::V3;
use crate::rng::Rng;
use crate::segments::Segment;

/// Solved dimensions.
pub const DIMS: [&str; 5] = [
    "head breadth",
    "head length",
    "bizygomatic breadth",
    "interpupillary breadth",
    "menton-sellion length",
];

/// Bipolar modifiers: (target path without the side suffix, low suffix, high suffix).
type Bipolar = (&'static str, &'static str, &'static str);

/// The targets each solved dimension moves.
const SOLVED: [&[Bipolar]; 5] = [
    &[("head/head-scale-horiz", "decr", "incr")],
    &[("head/head-scale-depth", "decr", "incr")],
    &[
        ("cheek/l-cheek-bones", "decr", "incr"),
        ("cheek/r-cheek-bones", "decr", "incr"),
    ],
    &[
        ("eyes/l-eye-trans", "in", "out"),
        ("eyes/r-eye-trans", "in", "out"),
    ],
    &[("chin/chin-height", "decr", "incr")],
];

/// Sampled variety: (targets, standard deviation of the weight).
const VARIED: [(&[Bipolar], f64); 14] = [
    (&[("nose/nose-scale-horiz", "decr", "incr")], 0.35),
    (&[("nose/nose-scale-vert", "decr", "incr")], 0.3),
    (&[("nose/nose-hump", "decr", "incr")], 0.3),
    (&[("nose/nose-point-width", "decr", "incr")], 0.3),
    (&[("nose/nose-nostrils-width", "decr", "incr")], 0.3),
    (&[("mouth/mouth-scale-horiz", "decr", "incr")], 0.3),
    (&[("mouth/mouth-upperlip-volume", "decr", "incr")], 0.35),
    (&[("mouth/mouth-lowerlip-volume", "decr", "incr")], 0.35),
    (&[("chin/chin-prominent", "decr", "incr")], 0.35),
    (&[("chin/chin-width", "decr", "incr")], 0.35),
    (&[("eyebrows/eyebrows-trans", "down", "up")], 0.3),
    (
        &[
            ("eyes/l-eye-scale", "decr", "incr"),
            ("eyes/r-eye-scale", "decr", "incr"),
        ],
        0.25,
    ),
    (
        &[
            ("ears/l-ear-scale", "decr", "incr"),
            ("ears/r-ear-scale", "decr", "incr"),
        ],
        0.3,
    ),
    (&[], 0.0),
];

const SHAPES: [&str; 3] = ["head/head-oval", "head/head-round", "head/head-square"];

/// Survey regressions on stature (a + b·stature, metres) and residual Cholesky factors.
struct FaceSurvey {
    coef: [(f64, f64); 5],
    chol: [[f64; 5]; 5],
}

const MALE: FaceSurvey = FaceSurvey {
    coef: [
        (0.142430, 0.006832),
        (0.135713, 0.036434),
        (0.118566, 0.013741),
        (0.047986, 0.009147),
        (0.068502, 0.030941),
    ],
    chol: [
        [0.014631, 0.000000, 0.000000, 0.000000, 0.000000],
        [-0.000671, 0.012834, 0.000000, 0.000000, 0.000000],
        [0.000406, -0.003637, 0.023202, 0.000000, 0.000000],
        [0.000450, -0.000279, 0.004046, 0.009721, 0.000000],
        [0.001355, -0.000420, 0.001993, -0.000009, 0.008429],
    ],
};

const FEMALE: FaceSurvey = FaceSurvey {
    coef: [
        (0.125382, 0.013797),
        (0.125224, 0.039671),
        (0.104143, 0.018249),
        (0.043458, 0.011267),
        (0.067239, 0.028162),
    ],
    chol: [
        [0.014616, 0.000000, 0.000000, 0.000000, 0.000000],
        [-0.002121, 0.014731, 0.000000, 0.000000, 0.000000],
        [0.000829, -0.004927, 0.022818, 0.000000, 0.000000],
        [0.000164, -0.000228, 0.004814, 0.008896, 0.000000],
        [0.001353, -0.001197, 0.002456, -0.000073, 0.007796],
    ],
};

/// Every target file the face uses (for loading).
pub fn target_names() -> Vec<String> {
    let mut v = Vec::new();
    let mut add = |list: &[Bipolar]| {
        for (p, lo, hi) in list {
            v.push(format!("{p}-{lo}"));
            v.push(format!("{p}-{hi}"));
        }
    };
    for s in SOLVED {
        add(s);
    }
    for (s, _) in VARIED {
        add(s);
    }
    v.extend(SHAPES.iter().map(|s| s.to_string()));
    v
}

fn weights_of(list: &[Bipolar], x: f64, out: &mut Vec<(String, f64)>) {
    for (p, lo, hi) in list {
        if x >= 0.0 {
            out.push((format!("{p}-{hi}"), x));
        } else {
            out.push((format!("{p}-{lo}"), -x));
        }
    }
}

/// Face measurements on the full morphed mesh (ANSUR II definitions as above), metres.
pub fn measure(prep: &Prep, all: &[V3]) -> [f64; 5] {
    let j = |n: &str| crate::measure::joint_at(&prep.assets, all, n);
    let (el, er) = (j("eye.L____head"), j("eye.R____head"));
    let eye_z = 0.5 * (el.z + er.z);
    let eye_y = 0.5 * (el.y + er.y);
    let body = prep.body_positions(all);
    let head: Vec<usize> = (0..prep.body.len())
        .filter(|&v| prep.seg[v] == Segment::HeadNeck)
        .collect();
    let p = |v: usize| body[v];
    let breadth = head
        .iter()
        .map(|&v| p(v))
        .filter(|q| q.z > eye_z + 0.03)
        .map(|q| q.x.abs())
        .fold(0.0, f64::max)
        * 2.0;
    let front = head
        .iter()
        .map(|&v| p(v))
        .filter(|q| q.x.abs() < 0.012 && q.z > eye_z && q.z < eye_z + 0.05)
        .map(|q| q.y)
        .fold(f64::INFINITY, f64::min);
    let back = head
        .iter()
        .map(|&v| p(v))
        .filter(|q| q.x.abs() < 0.012 && q.z > eye_z - 0.02)
        .map(|q| q.y)
        .fold(f64::NEG_INFINITY, f64::max);
    let zyg = head
        .iter()
        .map(|&v| p(v))
        .filter(|q| q.z > eye_z - 0.035 && q.z < eye_z - 0.01 && q.y < eye_y + 0.03)
        .map(|q| q.x.abs())
        .fold(0.0, f64::max)
        * 2.0;
    let ipd = (el - er).length();
    // Sellion: the deepest midline point of the nasal root; menton: the lowest midline
    // point of the jaw.
    let sellion = head
        .iter()
        .map(|&v| p(v))
        .filter(|q| q.x.abs() < 0.006 && q.z > eye_z - 0.005 && q.z < eye_z + 0.02 && q.y < eye_y)
        .max_by(|a, b| a.y.total_cmp(&b.y));
    let jaw_chain = ["jaw", "special04", "oris01", "oris02"];
    let menton = head
        .iter()
        .filter(|&&v| {
            let b = prep
                .weights
                .of(v)
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .map(|x| x.0)
                .unwrap_or(0);
            jaw_chain.contains(&prep.bone_names[b].as_str())
        })
        .map(|&v| p(v))
        .filter(|q| q.x.abs() < 0.008 && q.y < eye_y)
        .min_by(|a, b| a.z.total_cmp(&b.z));
    let ms = match (sellion, menton) {
        (Some(s), Some(m)) => (s - m).length(),
        _ => 0.0,
    };
    [breadth, back - front, zyg, ipd, ms]
}

/// Report of the face solve.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FaceReport {
    pub target: [f64; 5],
    pub got: [f64; 5],
    /// Solved modifier values.
    pub solved: [f64; 5],
    /// The sampled variety weights (for the record).
    pub varied: Vec<(String, f64)>,
    pub solved_by_survey: bool,
    /// The Jacobian of the five measures on the five solved levers (mm per unit), kept so a
    /// later solve on a changed body can start warm.
    pub jac: [[f64; 5]; 5],
}

/// Target dimensions for a sex, stature and seed.
pub fn targets(male: bool, stature: f64, seed: u64) -> [f64; 5] {
    let s = if male { &MALE } else { &FEMALE };
    let mut rng = Rng::stream(seed, 23);
    let z: [f64; 5] = std::array::from_fn(|_| rng.normal().clamp(-2.5, 2.5));
    std::array::from_fn(|i| {
        let mean = s.coef[i].0 + s.coef[i].1 * stature;
        mean + (0..5).map(|k| s.chol[i][k] * z[k]).sum::<f64>()
    })
}

/// The face report of a finished figure: its targets, the measured dimensions and the
/// weights it was built with.
pub fn report_of(prep: &Prep, all: &[V3], t: &crate::spec::Targets, seed: u64) -> FaceReport {
    let male = t.sex == crate::spec::Sex::Male;
    let mut solved = [0.0; 5];
    for (k, list) in SOLVED.iter().enumerate() {
        let (p, lo, hi) = list[0];
        for (name, w) in &t.face {
            if *name == format!("{p}-{hi}") {
                solved[k] = *w;
            } else if *name == format!("{p}-{lo}") {
                solved[k] = -*w;
            }
        }
    }
    let solved_names: Vec<String> = SOLVED
        .iter()
        .flat_map(|l| {
            l.iter()
                .flat_map(|(p, lo, hi)| [format!("{p}-{lo}"), format!("{p}-{hi}")])
        })
        .collect();
    FaceReport {
        target: targets(male, t.stature, seed),
        got: measure(prep, all),
        solved,
        varied: t
            .face
            .iter()
            .filter(|(n, _)| !solved_names.contains(n))
            .cloned()
            .collect(),
        solved_by_survey: t.age >= 18.0,
        jac: [[0.0; 5]; 5],
    }
}

/// The face's target weights for a full morphed mesh: the sampled variety and the five
/// solved dimensions. The caller adds them to the body's targets (so the body solve sees the
/// head's volume) and measures the result with [`measure`].
pub fn weights(
    prep: &Prep,
    all: &[V3],
    male: bool,
    age: f64,
    stature: f64,
    seed: u64,
) -> (Vec<(String, f64)>, FaceReport) {
    weights_warm(prep, all, male, age, stature, seed, None)
}

/// [`weights`], starting from an earlier solve of the same face (its levers and Jacobian) on
/// a body that has changed since: no new Jacobian, a few Gauss–Newton steps.
pub fn weights_warm(
    prep: &Prep,
    all: &[V3],
    male: bool,
    age: f64,
    stature: f64,
    seed: u64,
    warm: Option<&FaceReport>,
) -> (Vec<(String, f64)>, FaceReport) {
    let mut p = all.to_vec();
    let r = apply_warm(prep, &mut p, male, age, stature, seed, warm);
    let mut w = r.varied.clone();
    for (k, list) in SOLVED.iter().enumerate() {
        weights_of(list, r.solved[k], &mut w);
    }
    (w, r)
}

/// Morph the face of a full mesh in place: sample the variety, solve the five dimensions.
pub fn apply(
    prep: &Prep,
    all: &mut [V3],
    male: bool,
    age: f64,
    stature: f64,
    seed: u64,
) -> FaceReport {
    apply_warm(prep, all, male, age, stature, seed, None)
}

/// [`apply`] with an optional warm start (see [`weights_warm`]).
pub fn apply_warm(
    prep: &Prep,
    all: &mut [V3],
    male: bool,
    age: f64,
    stature: f64,
    seed: u64,
    warm: Option<&FaceReport>,
) -> FaceReport {
    let mut rng = Rng::stream(seed, 29);
    let mut varied = Vec::new();
    for (list, sd) in VARIED {
        if list.is_empty() {
            continue;
        }
        let x = (sd * rng.normal()).clamp(-1.0, 1.0);
        weights_of(list, x, &mut varied);
    }
    let shape = SHAPES[((rng.uniform() * 3.0) as usize).min(2)];
    varied.push((shape.to_string(), 0.6 * rng.uniform()));
    let add = |p: &mut [V3], w: &[(String, f64)], sign: f64| {
        for (name, x) in w {
            if let Some(t) = prep.assets.target(name) {
                for (i, d) in t.index.iter().zip(&t.delta) {
                    p[*i as usize] += *d * (*x * sign);
                }
            }
        }
    };
    add(all, &varied, 1.0);
    let target = targets(male, stature, seed);
    if age < 18.0 {
        let got = measure(prep, all);
        return FaceReport {
            target,
            got,
            solved: [0.0; 5],
            varied,
            solved_by_survey: false,
            jac: [[0.0; 5]; 5],
        };
    }
    let solved_w = |x: &[f64; 5]| {
        let mut w = Vec::new();
        for k in 0..5 {
            weights_of(SOLVED[k], x[k], &mut w);
        }
        w
    };
    let eval = |x: &[f64; 5], base: &[V3]| {
        let mut p = base.to_vec();
        add(&mut p, &solved_w(x), 1.0);
        measure(prep, &p)
    };
    let base = all.to_vec();
    let warm = warm.filter(|w| w.solved_by_survey);
    let mut x = warm.map_or([0.0f64; 5], |w| w.solved);
    let mut got = eval(&x, &base);
    // The targets act linearly; the measures are nearly linear in them: one forward-
    // difference Jacobian at the start, then damped Gauss–Newton steps (each one evaluation),
    // halving a step that does not lower the cost.
    let cost = |g: &[f64; 5], x: &[f64; 5]| -> f64 {
        (0..5)
            .map(|i| ((g[i] - target[i]) / 0.001).powi(2))
            .sum::<f64>()
            + x.iter().map(|v| 0.01 * v * v).sum::<f64>()
    };
    let mut jac = warm.map_or([[0.0f64; 5]; 5], |w| w.jac);
    if warm.is_none() {
        for k in 0..5 {
            let mut xk = x;
            xk[k] += 0.1;
            let gk = eval(&xk, &base);
            for i in 0..5 {
                jac[i][k] = (gk[i] - got[i]) / 0.001 / 0.1;
            }
        }
    }
    let mut a = [[0.0f64; 5]; 5];
    for row_j in &jac {
        for k in 0..5 {
            for m in 0..5 {
                a[k][m] += row_j[k] * row_j[m];
            }
        }
    }
    for (k, row) in a.iter_mut().enumerate() {
        row[k] += 1e-3 * row[k].max(1e-6) + 0.01;
    }
    for _ in 0..6 {
        let r: [f64; 5] = std::array::from_fn(|i| (got[i] - target[i]) / 0.001);
        if r.iter().all(|v| v.abs() < 0.2) {
            break;
        }
        let g: [f64; 5] =
            std::array::from_fn(|k| -((0..5).map(|i| jac[i][k] * r[i]).sum::<f64>() + 0.01 * x[k]));
        let Some(step) = solve5(a, g) else { break };
        let c0 = cost(&got, &x);
        let mut scale = 1.0;
        let mut moved = false;
        for _ in 0..4 {
            let xn: [f64; 5] = std::array::from_fn(|k| (x[k] + scale * step[k]).clamp(-1.0, 1.0));
            let gn = eval(&xn, &base);
            if cost(&gn, &xn) < c0 {
                x = xn;
                got = gn;
                moved = true;
                break;
            }
            scale *= 0.5;
        }
        if !moved {
            break;
        }
    }
    add(all, &solved_w(&x), 1.0);
    FaceReport {
        target,
        got,
        solved: x,
        varied,
        solved_by_survey: true,
        jac,
    }
}

fn solve5(mut a: [[f64; 5]; 5], mut b: [f64; 5]) -> Option<[f64; 5]> {
    for c in 0..5 {
        let p = (c..5).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() < 1e-12 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..5 {
            let f = a[r][c] / a[c][c];
            let pivot = a[c];
            for (x, p) in a[r].iter_mut().zip(pivot).skip(c) {
                *x -= f * p;
            }
            b[r] -= f * b[c];
        }
    }
    let mut x = [0.0; 5];
    for c in (0..5).rev() {
        let s: f64 = (c + 1..5).map(|k| a[c][k] * x[k]).sum();
        x[c] = (b[c] - s) / a[c][c];
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn survey_targets_are_plausible_and_vary() {
        let a = targets(true, 1.76, 1);
        let b = targets(true, 1.76, 2);
        assert_ne!(a, b);
        // Means at 1.76 m: about 154, 200, 143, 64, 123 mm.
        let m = targets(true, 1.76, 0);
        for (x, lo, hi) in [
            (m[0], 0.13, 0.18),
            (m[1], 0.17, 0.23),
            (m[2], 0.12, 0.17),
            (m[3], 0.05, 0.08),
            (m[4], 0.10, 0.15),
        ] {
            assert!((lo..hi).contains(&x), "{m:?}");
        }
    }

    #[test]
    fn solve5_matches() {
        let a = [
            [4.0, 1.0, 0.0, 0.0, 0.0],
            [1.0, 3.0, 0.5, 0.0, 0.0],
            [0.0, 0.5, 2.0, 0.1, 0.0],
            [0.0, 0.0, 0.1, 5.0, 1.0],
            [0.0, 0.0, 0.0, 1.0, 2.0],
        ];
        let x = [1.0, -2.0, 0.5, 0.25, 3.0];
        let b: [f64; 5] = std::array::from_fn(|i| (0..5).map(|k| a[i][k] * x[k]).sum());
        let y = solve5(a, b).expect("solve");
        for k in 0..5 {
            assert!((y[k] - x[k]).abs() < 1e-12);
        }
    }
}

/// Facial expressions through the face bones.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Expression {
    Neutral,
    Smile,
    Frown,
    Surprise,
    Blink,
    JawOpen,
}

impl Expression {
    pub const ALL: [Expression; 6] = [
        Expression::Neutral,
        Expression::Smile,
        Expression::Frown,
        Expression::Surprise,
        Expression::Blink,
        Expression::JawOpen,
    ];
    pub fn word(self) -> &'static str {
        match self {
            Expression::Neutral => "neutral",
            Expression::Smile => "smile",
            Expression::Frown => "frown",
            Expression::Surprise => "surprise",
            Expression::Blink => "blink",
            Expression::JawOpen => "jaw_open",
        }
    }
    pub fn parse(w: &str) -> Option<Expression> {
        Expression::ALL.into_iter().find(|e| e.word() == w)
    }
    /// Bone tip displacements at full intensity, millimetres in (outward, forward, up) for
    /// the figure's left side (mirrored on the right; midline bones use x = 0), and the jaw
    /// angle in degrees. Amplitudes follow facial-action measurements: smile mouth-corner
    /// excursion about 7–10 mm up and out; brow raise about 7 mm; full lid closure
    /// (Ekman & Friesen FACS units AU12, AU4, AU1+2, AU45, AU26) [estimated amplitudes].
    fn targets(self) -> (&'static [(&'static str, [f64; 3])], f64) {
        match self {
            Expression::Neutral => (&[], 0.0),
            Expression::Smile => (
                &[
                    ("levator05", [5.0, -3.0, 7.0]),
                    ("risorius03", [2.0, 1.0, 5.0]),
                    ("oris03", [3.0, 0.0, 2.5]),
                    ("oris07", [3.0, 0.0, 3.0]),
                    ("orbicularis04", [0.0, 0.0, 1.5]),
                ],
                0.0,
            ),
            Expression::Frown => (
                &[
                    ("oculi02", [0.0, 0.0, -3.0]),
                    ("oculi01", [-3.0, 0.0, -2.0]),
                    ("levator05", [0.0, 0.0, -4.0]),
                    ("oris07", [0.0, 0.0, -2.0]),
                    ("oris01", [0.0, 2.0, 1.0]),
                ],
                0.0,
            ),
            Expression::Surprise => (
                &[
                    ("oculi02", [0.0, 0.0, 6.0]),
                    ("oculi01", [0.0, 0.0, 2.0]),
                    ("orbicularis03", [0.0, 0.0, 3.0]),
                ],
                10.0,
            ),
            // The upper lid's closing angle is solved per face (see `expression_pose`).
            Expression::Blink => (&[("orbicularis04", [0.0, 0.0, 1.5])], 0.0),
            Expression::JawOpen => (&[], 25.0),
        }
    }
}

/// Limits: intensities 0 … 1, jaw ≤ 28° (mouth opening ≈ 45 mm, inside the normal 40–60 mm
/// maximal opening), gaze yaw ±35°, pitch ±25° [estimated comfortable range].
pub const JAW_MAX_DEG: f64 = 28.0;
pub const GAZE_YAW_MAX: f64 = 35.0;
pub const GAZE_PITCH_MAX: f64 = 25.0;

fn arc(a: V3, b: V3) -> crate::math::Quat {
    let (a, b) = (a.normalize_or(V3::Y), b.normalize_or(V3::Y));
    let axis = a.cross(b);
    let s = axis.length();
    if s < 1e-12 {
        return crate::math::Quat::IDENTITY;
    }
    crate::math::Quat::from_axis_angle(axis / s, s.atan2(a.dot(b)))
}

/// A pose of the face: expressions with intensities (summed, clamped) and gaze (yaw + to the
/// figure's left, pitch + up, degrees). Bodies stay at rest.
pub fn expression_pose(
    f: &crate::figure::Figure,
    mix: &[(Expression, f64)],
    gaze: (f64, f64),
) -> crate::skin::Pose {
    use crate::math::{Quat, Xform};
    let sk = &f.skeleton;
    let n = sk.bones.len();
    let mut pose = crate::skin::Pose::rest(n);
    // Sum the displacements per bone (metres, armature space) and the jaw angle.
    let mut disp = vec![V3::ZERO; n];
    let mut jaw = 0.0;
    for &(e, w) in mix {
        let w = w.clamp(0.0, 1.0);
        let (list, j) = e.targets();
        jaw += j * w;
        for (base, d) in list {
            for (side, sx) in [(".L", 1.0), (".R", -1.0), ("", 0.0)] {
                let Some(i) = sk.index(&format!("{base}{side}")) else {
                    continue;
                };
                let x = if side.is_empty() { 0.0 } else { d[0] * sx };
                // (outward, forward, up) → engine (x, −y, z).
                disp[i] += V3::new(x, -d[1], d[2]) * (0.001 * w);
            }
        }
    }
    let jaw = jaw.clamp(0.0, JAW_MAX_DEG);
    // The targets are for the skin: a bone moves its most-weighted vertex by about its own
    // motion × that weight, so the bone's motion is divided by the weight.
    let peak = |i: usize| -> f64 {
        (0..f.positions.len())
            .filter_map(|v| f.weights.of(v).find(|x| x.0 == i).map(|x| x.1))
            .fold(0.0, f64::max)
    };
    for (i, d) in disp.iter_mut().enumerate() {
        let w = peak(i);
        // Bones without skin of their own (chain links such as the brow's parent) move
        // their children as they are.
        if d.length() > 0.0 && w > 0.0 {
            *d = *d / w.max(0.2);
        }
    }
    let blink: f64 = mix
        .iter()
        .filter(|m| m.0 == Expression::Blink)
        .map(|m| m.1.clamp(0.0, 1.0))
        .sum::<f64>()
        .min(1.0);
    // Upper lids: turn about the lateral axis through the eye until the skinned margin
    // meets the lower lid's margin; the angle starts from the margins' geometry divided by
    // the margin's weight and is refined on the skinned positions.
    type Margin = Option<(usize, f64)>;
    let margins: Vec<(String, Margin, Margin)> = [".L", ".R"]
        .iter()
        .map(|side| {
            (
                format!("orbicularis03{side}"),
                lid_margin(f, &format!("orbicularis03{side}"), side),
                lid_margin(f, &format!("orbicularis04{side}"), side),
            )
        })
        .collect();
    let mut lid_angle = [0.0f64; 2];
    let build = |lid_angle: &[f64; 2], pose: &mut crate::skin::Pose| -> Vec<Xform> {
        let mut mats: Vec<Xform> = Vec::with_capacity(n);
        for (i, b) in sk.bones.iter().enumerate() {
            let parent = b.parent.map(|p| mats[p]).unwrap_or(Xform::IDENTITY);
            let mut r = Quat::IDENTITY;
            if b.name == "jaw" && jaw > 0.0 {
                // About the lateral axis through the joint: chin down and back.
                r = Quat::from_axis_angle(V3::X, jaw.to_radians());
            } else if b.name.starts_with("eye.") {
                let yaw = gaze.0.clamp(-GAZE_YAW_MAX, GAZE_YAW_MAX).to_radians();
                let pitch = gaze.1.clamp(-GAZE_PITCH_MAX, GAZE_PITCH_MAX).to_radians();
                // Yaw about +Z turns −Y (forward) toward +X (the figure's left); pitch up is
                // a negative turn about +X.
                r = Quat::from_axis_angle(V3::Z, yaw) * Quat::from_axis_angle(V3::X, -pitch);
            } else if let Some(k) = margins.iter().position(|m| m.0 == b.name) {
                if lid_angle[k] != 0.0 {
                    r = Quat::from_axis_angle(V3::X, lid_angle[k]);
                } else if disp[i].length() > 0.0 {
                    let h = parent.apply(b.head);
                    let w = arc(parent.apply(b.tail) - h, parent.apply(b.tail) + disp[i] - h);
                    r = parent.rot.conj() * w * parent.rot;
                }
            } else if disp[i].length() > 0.0 {
                let h = parent.apply(b.head);
                let t = parent.apply(b.tail);
                let want = t + disp[i];
                let w = arc(t - h, want - h);
                r = parent.rot.conj() * w * parent.rot;
            }
            pose.delta[i] = r;
            mats.push(parent * Xform::new(r, b.head - r.rotate(b.head)));
        }
        mats
    };
    let mut mats = build(&lid_angle, &mut pose);
    if blink > 0.0 {
        let skinned = |m: &[Xform], v: usize| {
            f.weights
                .of(v)
                .fold(V3::ZERO, |s, (b, w)| s + m[b].apply(f.positions[v]) * w)
        };
        for _ in 0..5 {
            for (k, (name, up, low)) in margins.iter().enumerate() {
                let (Some((u, wu)), Some((l, _)), Some(b)) = (up, low, sk.bone(name)) else {
                    continue;
                };
                let c = b.head;
                let flat = |p: V3| V3::new(0.0, p.y - c.y, p.z - c.z);
                let a = flat(skinned(&mats, *u));
                // Close to the lower margin (blink 1) or part of the way.
                let target = flat(f.positions[*u]).lerp(flat(skinned(&mats, *l)), blink);
                let ang = a.cross(target).x.atan2(a.dot(target));
                lid_angle[k] = (lid_angle[k] + ang / wu.max(0.2))
                    .clamp(-70f64.to_radians(), 70f64.to_radians());
            }
            mats = build(&lid_angle, &mut pose);
        }
    }
    let _ = mats;
    pose
}

/// The lid margin vertex of a lid bone (the vertex of weight > 0.5 nearest the front of the
/// eye) and its weight.
fn lid_margin(f: &crate::figure::Figure, bone: &str, side: &str) -> Option<(usize, f64)> {
    let b = f.skeleton.index(bone)?;
    let eye = f.skeleton.bone(&format!("eye{side}"))?;
    let fwd = eye.head + (eye.tail - eye.head).normalize_or(-V3::Y) * 0.012;
    (0..f.positions.len())
        .filter_map(|v| {
            f.weights
                .of(v)
                .find(|x| x.0 == b && x.1 > 0.5)
                .map(|x| (v, x.1))
        })
        .min_by(|a, c| {
            (f.positions[a.0] - fwd)
                .length()
                .total_cmp(&(f.positions[c.0] - fwd).length())
        })
}

/// Measured effect of an expression: (mouth-corner displacement, lip landmark distance, left
/// lid gap (vertical, margin to margin; negative = overlap), brow lift), millimetres; landmarks are the vertices most weighted to the
/// mouth-corner, lip-centre, lid and brow bones.
pub fn expression_metrics(f: &crate::figure::Figure, posed: &[V3]) -> [f64; 4] {
    let top = |name: &str| -> Option<usize> {
        let b = f.skeleton.index(name)?;
        (0..f.positions.len())
            .filter_map(|v| f.weights.of(v).find(|x| x.0 == b).map(|x| (v, x.1)))
            .max_by(|a, b| a.1.total_cmp(&b.1).then(b.0.cmp(&a.0)))
            .map(|x| x.0)
    };
    let mm = |a: Option<usize>, b: Option<usize>, p: &[V3]| match (a, b) {
        (Some(a), Some(b)) => (p[a] - p[b]).length() * 1e3,
        _ => 0.0,
    };
    let corner = top("levator05.L");
    let corner_move = corner
        .map(|v| (posed[v] - f.positions[v]).length() * 1e3)
        .unwrap_or(0.0);
    // Lid margin: the lid vertices nearest the eye's front.
    let eye = f
        .skeleton
        .bone("eye.L")
        .map(|b| (b.head, b.tail))
        .unwrap_or_default();
    let lid = |name: &str| -> Option<usize> {
        let b = f.skeleton.index(name)?;
        let fwd = eye.0 + (eye.1 - eye.0).normalize_or(-V3::Y) * 0.012;
        (0..f.positions.len())
            .filter(|&v| f.weights.of(v).any(|x| x.0 == b && x.1 > 0.5))
            .min_by(|&a, &c| {
                (f.positions[a] - fwd)
                    .length()
                    .total_cmp(&(f.positions[c] - fwd).length())
            })
    };
    let (up, low) = (lid("orbicularis03.L"), lid("orbicularis04.L"));
    let lips = (top("oris05"), top("oris01"));
    // Lid aperture: the vertical gap between the margins (the palpebral fissure height).
    let lid_gap = match (up, low) {
        (Some(a), Some(b)) => (posed[a].z - posed[b].z) * 1e3,
        _ => 0.0,
    };
    let brow = top("oculi01.L")
        .map(|v| (posed[v].z - f.positions[v].z) * 1e3)
        .unwrap_or(0.0);
    [corner_move, mm(lips.0, lips.1, posed), lid_gap, brow]
}
