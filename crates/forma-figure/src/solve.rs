//! Solve morph parameters that meet measurable targets: damped Gauss–Newton
//! (Levenberg–Marquardt) on our own measurements of the morphed mesh, bounded parameters, a
//! weak prior toward the build's defaults, and the residual reported per target.

use crate::figure::Prep;
use crate::measure::{self, Core, MassModel};
use crate::model::{self, Macro, MODIFIERS, NMOD};
use crate::spec::Targets;

/// Unknowns: macro height, weight, muscle; measure modifiers shoulder distance, hip girth,
/// leg length (upper and lower leg together), upper-arm length.
pub const N: usize = 15;
pub const NAMES: [&str; N] = [
    "height",
    "weight",
    "muscle",
    "shoulder",
    "hips",
    "legs",
    "arms",
    "girth",
    "belly",
    "feet",
    "chest",
    "thigh fat",
    "calf fat",
    "buttocks",
    "neck",
];
/// Bounds: the asset's range, except weight (−0.15 to 1.15), the skeletal levers (shoulder to −2.5,
/// , arms and legs to ±2, feet to ±1.6 — real survey rows need them) and hips, girth, belly, chest
/// (to ±1.3), which may extrapolate linearly (flagged `EXTRAPOLATED` in the report).
pub const LO: [f64; N] = [
    0.0, -0.15, 0.0, -2.5, -1.3, -2.0, -2.0, -1.0, 0.0, -1.6, -1.3, -2.0, -2.0, -2.0, -1.3,
];
pub const HI: [f64; N] = [
    1.0, 1.15, 1.0, 2.0, 1.3, 2.0, 2.0, 1.3, 1.3, 1.6, 1.3, 1.3, 2.0, 2.0, 1.3,
];
/// The asset's own range, for the extrapolation flag.
const ASSET_LO: [f64; N] = [
    0.0, 0.0, 0.0, -1.0, -1.0, -1.0, -1.0, -1.0, 0.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0,
];
const ASSET_HI: [f64; N] = [1.0; N];

/// Targets driven, with the tolerance one residual unit stands for.
pub const NT: usize = 13;
/// The first `NHARD` targets are gated; the rest (girths) are soft.
pub const NHARD: usize = 7;
pub const TARGETS: [(&str, f64); NT] = [
    ("stature", 0.001),
    ("mass", 0.2),
    ("shoulders", 0.002),
    ("hips", 0.002),
    ("legs", 0.002),
    ("arms", 0.002),
    ("feet", 0.002),
    // Soft: one unit = the girth's own residual SD in the survey at a given stature and mass
    // (training half: chest 3.3, waist 4.3, buttock 2.7, thigh 2.3, calf 1.6 cm, men).
    ("chest girth", 0.033),
    ("waist girth", 0.043),
    ("buttock girth", 0.027),
    ("thigh girth", 0.023),
    ("calf girth", 0.016),
    // Soft: the acromial height (skin top at the acromion), 5 mm per unit — the survey
    // predicts it within 1.2–1.4 cm from stature, mass, crotch height and biacromial breadth.
    ("acromial height", 0.005),
];

#[derive(Clone, Debug)]
pub struct Residual {
    pub name: &'static str,
    pub target: f64,
    pub got: f64,
}

impl Residual {
    pub fn rel(&self) -> f64 {
        (self.got - self.target) / self.target
    }
}

#[derive(Clone, Debug)]
pub struct SolveReport {
    pub iterations: usize,
    pub evaluations: usize,
    pub params: [f64; N],
    pub residuals: Vec<Residual>,
    /// Soft targets (chest, waist, buttock girths from the survey), not gated.
    pub soft: Vec<Residual>,
    /// Parameters that ended on a bound (a target may be out of the model's range).
    pub at_bound: Vec<&'static str>,
    /// Parameters beyond the asset's own range (targets extrapolated linearly).
    pub extrapolated: Vec<&'static str>,
}

pub fn index_of(name: &str) -> Option<usize> {
    MODIFIERS.iter().position(|m| {
        m.rsplit('/')
            .next()
            .is_some_and(|t| t.trim_start_matches("measure-") == name || t == name)
    })
}

/// Model inputs for a parameter vector.
pub fn to_model(theta: &[f64; N], t: &Targets) -> (Macro, [f64; NMOD]) {
    let mac = Macro {
        gender: t.sex.gender(),
        age: model::age_var(t.age),
        height: theta[0],
        weight: theta[1],
        muscle: theta[2],
        ..Macro::default()
    };
    let mut m = [0.0; NMOD];
    let set = |m: &mut [f64; NMOD], k: &str, v: f64| {
        if let Some(i) = index_of(k) {
            m[i] = v;
        }
    };
    set(&mut m, "shoulder-dist", theta[3]);
    set(&mut m, "hips-circ", theta[4]);
    set(&mut m, "hip-scale-horiz", theta[4]);
    set(&mut m, "upperleg-height", theta[5]);
    set(&mut m, "lowerleg-height", theta[5]);
    set(&mut m, "upperarm-length", theta[6]);
    // Fat by region, so heavy bodies gain where the survey's girths say (no balloon calves
    // with a big waist): central fat — waist (and neck); peripheral — thigh (fat and depth),
    // calf; buttocks (volume and pelvis depth). The arms follow the weight lever only.
    set(&mut m, "waist-circ", theta[7]);
    set(&mut m, "neck-circ", theta[7]);
    for k in ["l-upperleg-fat", "r-upperleg-fat"] {
        set(&mut m, k, theta[11]);
    }
    for k in ["l-lowerleg-fat", "r-lowerleg-fat"] {
        set(&mut m, k, theta[12]);
    }
    set(&mut m, "buttocks-volume", theta[13]);
    set(&mut m, "hip-scale-depth", theta[13]);
    // Neck height: with stature held, a longer neck lowers the shoulders under the head
    // (the acromial-height target).
    set(&mut m, "neck-height", theta[14]);
    set(&mut m, "bust-circ", theta[10]);
    set(&mut m, "underbust-circ", theta[10]);
    // Belly: abdominal depth (the torso's depth; the asset's `stomach-pregnant` target is a
    // pregnancy shape, not adipose tissue, and is not used).
    set(&mut m, "torso-scale-depth", theta[8]);
    set(&mut m, "l-foot-scale", theta[9]);
    set(&mut m, "r-foot-scale", theta[9]);
    (mac, m)
}

/// Morph the whole base mesh for a parameter vector.
pub fn morph_all(prep: &Prep, theta: &[f64; N], t: &Targets) -> Vec<crate::math::V3> {
    let (mac, m) = to_model(theta, t);
    let mut w = model::target_weights(&mac, &m);
    w.extend(t.face.iter().cloned());
    model::morph(&prep.assets, &w)
}

/// Morph the body and measure.
pub fn evaluate(prep: &Prep, theta: &[f64; N], t: &Targets) -> (Vec<crate::math::V3>, Core) {
    let (mac, m) = to_model(theta, t);
    let mut w = model::target_weights(&mac, &m);
    w.extend(t.face.iter().cloned());
    let body = prep.morph_body(&w);
    let c = measure::core(&prep.view(&body));
    (body, c)
}

fn residuals(c: &Core, mm: &MassModel, t: &Targets) -> [f64; NT] {
    let got = [
        c.stature,
        mm.mass(c.volume),
        c.biacromial,
        c.hip_breadth,
        c.crotch_height,
        c.acromion_radiale,
        c.foot_length,
        c.chest_girth,
        c.waist_girth,
        c.buttock_girth,
        c.thigh_girth,
        c.calf_girth,
        c.acromial_height,
    ];
    let want = [
        t.stature,
        t.mass,
        t.shoulders,
        t.hips,
        t.legs,
        t.arms,
        t.feet,
        t.girths[0],
        t.girths[1],
        t.girths[2],
        t.girths[3],
        t.girths[4],
        t.acromial_height,
    ];
    let mut r = [0.0; NT];
    for k in 0..NT {
        r[k] = if t.free[k] {
            0.0
        } else {
            (got[k] - want[k]) / TARGETS[k].1
        };
    }
    r
}

/// Solve `A x = b` for a small symmetric positive-definite system (Cholesky).
#[expect(
    clippy::needless_range_loop,
    reason = "triangular index ranges over the same small matrices"
)]
fn chol_solve(a: &[[f64; N]; N], b: &[f64; N]) -> Option<[f64; N]> {
    let mut l = [[0.0f64; N]; N];
    for i in 0..N {
        for j in 0..=i {
            let mut s = a[i][j];
            for k in 0..j {
                s -= l[i][k] * l[j][k];
            }
            if i == j {
                if s <= 0.0 {
                    return None;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    let mut y = [0.0; N];
    for i in 0..N {
        let mut s = b[i];
        for k in 0..i {
            s -= l[i][k] * y[k];
        }
        y[i] = s / l[i][i];
    }
    let mut x = [0.0; N];
    for i in (0..N).rev() {
        let mut s = y[i];
        for k in i + 1..N {
            s -= l[k][i] * x[k];
        }
        x[i] = s / l[i][i];
    }
    Some(x)
}

/// Prior centre and scale per parameter (residual units per unit of parameter).
fn prior(t: &Targets) -> ([f64; N], [f64; N]) {
    let c = [
        0.5,
        0.5,
        t.build.muscle(),
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
    ];
    // Weight 1/σ: muscle is held near the build (σ = 0.15); the measure modifiers are mildly
    // held at zero (σ = 0.6, regional fat σ = 1); height and weight are free (σ = 10).
    let w = [
        0.1,
        0.1,
        1.0 / 0.15,
        1.0 / 0.6,
        1.0 / 0.6,
        1.0 / 0.6,
        1.0 / 0.6,
        1.0 / 0.5,
        1.0 / 0.4,
        1.0 / 0.6,
        1.0 / 0.5,
        // Regional fat (thigh with arms, calf, buttocks): the survey's spread of these girths
        // at a given stature and mass needs the full lever range, so they are held loosely.
        1.0,
        1.0,
        1.0,
        // Neck height (σ = 0.6, like the other measure levers).
        1.0 / 0.6,
    ];
    (c, w)
}

/// Run the solver from `start`.
pub fn solve(
    prep: &Prep,
    t: &Targets,
    mm: &MassModel,
    start: [f64; N],
) -> (SolveReport, Vec<crate::math::V3>, Core) {
    let (pc, pw) = prior(t);
    // Fat is laid down smoothly along the leg: the thigh and calf fat levers are held
    // together (σ = 0.75 on their difference, thigh fat bounded at 1.3), or a full thigh
    // ends in a ledge at the knee.
    let (kt, kc) = (11usize, 12usize);
    let kl = 1.0 / (0.75f64 * 0.75);
    let cost = |r: &[f64; NT], th: &[f64; N]| -> f64 {
        let mut s: f64 = r.iter().map(|x| x * x).sum();
        for i in 0..N {
            s += (pw[i] * (th[i] - pc[i])).powi(2);
        }
        s + kl * (th[kt] - th[kc]).powi(2)
    };
    let mut theta = start;
    let mut evals = 0usize;
    let (mut all, mut c) = evaluate(prep, &theta, t);
    evals += 1;
    let mut r = residuals(&c, mm, t);
    let mut f = cost(&r, &theta);
    let mut lambda = 1e-3;
    let mut iters = 0usize;
    // Jacobian: forward differences every few iterations (and after a rejected step), Broyden
    // rank-one updates in between (fewer mesh evaluations; same converged answer).
    let mut jac = [[0.0f64; N]; NT];
    let mut fresh_in = 0usize;
    for _ in 0..30 {
        iters += 1;
        if fresh_in == 0 {
            fresh_in = 4;
            // Forward differences, the columns evaluated in parallel (each is an independent,
            // deterministic mesh evaluation: same result on any number of threads).
            let threads = std::thread::available_parallelism()
                .map_or(1, |x| x.get())
                .min(N);
            let cols: Vec<(usize, f64, [f64; NT])> = std::thread::scope(|sc| {
                let hs: Vec<_> = (0..threads)
                    .map(|k| {
                        let theta = &theta;
                        sc.spawn(move || {
                            let mut out = Vec::new();
                            for i in (k..N).step_by(threads) {
                                let h = 1e-3;
                                let mut tp = *theta;
                                // Muscle: a backward difference. The asset blends its
                                // min/average/max-muscle targets piecewise-linearly, so volume
                                // has a kink at each; seen from above, more muscle "adds mass"
                                // and heavy bodies turn muscular instead of fat.
                                let step = if i == 2 || tp[i] + h > HI[i] { -h } else { h };
                                tp[i] += step;
                                let (_, cp) = evaluate(prep, &tp, t);
                                out.push((i, step, residuals(&cp, mm, t)));
                            }
                            out
                        })
                    })
                    .collect();
                hs.into_iter()
                    .flat_map(|h| h.join().expect("jacobian thread"))
                    .collect()
            });
            for (i, step, rp) in cols {
                evals += 1;
                for k in 0..NT {
                    jac[k][i] = (rp[k] - r[k]) / step;
                }
            }
        }
        fresh_in -= 1;
        let mut a = [[0.0f64; N]; N];
        let mut g = [0.0f64; N];
        for i in 0..N {
            for j in 0..N {
                let mut s = 0.0;
                for row in &jac {
                    s += row[i] * row[j];
                }
                a[i][j] = s;
            }
            let mut s = 0.0;
            for k in 0..NT {
                s += jac[k][i] * r[k];
            }
            a[i][i] += pw[i] * pw[i];
            g[i] = s + pw[i] * pw[i] * (theta[i] - pc[i]);
        }
        let dl = theta[kt] - theta[kc];
        a[kt][kt] += kl;
        a[kc][kc] += kl;
        a[kt][kc] -= kl;
        a[kc][kt] -= kl;
        g[kt] += kl * dl;
        g[kc] -= kl * dl;
        let mut improved = false;
        for _ in 0..8 {
            let mut al = a;
            for (i, row) in al.iter_mut().enumerate() {
                row[i] += lambda * (a[i][i] + 1e-9);
            }
            let neg: [f64; N] = std::array::from_fn(|i| -g[i]);
            let Some(d) = chol_solve(&al, &neg) else {
                lambda *= 10.0;
                continue;
            };
            let mut tn = theta;
            for i in 0..N {
                tn[i] = (tn[i] + d[i]).clamp(LO[i], HI[i]);
            }
            let (alln, cn) = evaluate(prep, &tn, t);
            evals += 1;
            let rn = residuals(&cn, mm, t);
            let fnew = cost(&rn, &tn);
            if fnew < f {
                let gain = f - fnew;
                // Broyden update with the step actually taken (after bounds).
                let dth: [f64; N] = std::array::from_fn(|i| tn[i] - theta[i]);
                let dd: f64 = dth.iter().map(|x| x * x).sum();
                if dd > 1e-18 {
                    for k in 0..NT {
                        let pred: f64 = (0..N).map(|i| jac[k][i] * dth[i]).sum();
                        let e = (rn[k] - r[k]) - pred;
                        for i in 0..N {
                            jac[k][i] += e * dth[i] / dd;
                        }
                    }
                }
                theta = tn;
                all = alln;
                c = cn;
                r = rn;
                f = fnew;
                lambda = (lambda * 0.3).max(1e-7);
                improved = true;
                // Converged: every gated target within one unit (1 mm stature, 0.2 kg,
                // 2 mm breadths and lengths — well inside the 1 % / 3 % gates) and the last
                // step gained under 2 % of the cost; or everything within a quarter unit.
                let hard = r[..NHARD].iter().all(|x| x.abs() < 1.0);
                let within = r.iter().all(|x| x.abs() < 0.25);
                if within || (hard && gain < 2e-2 * (1.0 + f)) {
                    lambda = -1.0;
                } else if gain < 2e-3 * (1.0 + f) {
                    // A small gain stops the solve only on a fresh Jacobian; on a Broyden
                    // estimate it first refreshes the Jacobian (a stale one stalls early).
                    if fresh_in == 3 {
                        lambda = -1.0;
                    } else {
                        fresh_in = 0;
                    }
                }
                break;
            }
            lambda *= 10.0;
            fresh_in = 0;
        }
        if !improved || lambda < 0.0 {
            break;
        }
    }
    let got = [
        c.stature,
        mm.mass(c.volume),
        c.biacromial,
        c.hip_breadth,
        c.crotch_height,
        c.acromion_radiale,
        c.foot_length,
        c.chest_girth,
        c.waist_girth,
        c.buttock_girth,
        c.thigh_girth,
        c.calf_girth,
        c.acromial_height,
    ];
    let want = [
        t.stature,
        t.mass,
        t.shoulders,
        t.hips,
        t.legs,
        t.arms,
        t.feet,
        t.girths[0],
        t.girths[1],
        t.girths[2],
        t.girths[3],
        t.girths[4],
        t.acromial_height,
    ];
    // Free targets (children: the adult survey's dimensions) are not reported as misses;
    // the girths are soft targets (where the fat sits), reported apart from the gated ones.
    let mk = |k: usize| Residual {
        name: TARGETS[k].0,
        target: want[k],
        got: got[k],
    };
    let residuals = (0..NHARD).filter(|&k| !t.free[k]).map(mk).collect();
    let soft = (NHARD..NT).filter(|&k| !t.free[k]).map(mk).collect();
    let at_bound = (0..N)
        .filter(|&i| theta[i] <= LO[i] + 1e-9 || theta[i] >= HI[i] - 1e-9)
        .map(|i| NAMES[i])
        .collect();
    (
        SolveReport {
            iterations: iters,
            evaluations: evals,
            params: theta,
            residuals,
            soft,
            at_bound,
            extrapolated: (0..N)
                .filter(|&i| theta[i] < ASSET_LO[i] - 1e-9 || theta[i] > ASSET_HI[i] + 1e-9)
                .map(|i| NAMES[i])
                .collect(),
        },
        all,
        c,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[expect(clippy::needless_range_loop, reason = "matrix indices")]
    fn cholesky_solves_spd_system() {
        let mut a = [[0.0; N]; N];
        let mut x = [0.0; N];
        for i in 0..N {
            x[i] = i as f64 - 3.0;
            for j in 0..N {
                a[i][j] =
                    1.0 / (1.0 + (i as f64 - j as f64).abs()) + if i == j { N as f64 } else { 0.0 };
            }
        }
        let b: [f64; N] = std::array::from_fn(|i| (0..N).map(|j| a[i][j] * x[j]).sum());
        let y = chol_solve(&a, &b).expect("spd");
        for i in 0..N {
            assert!((y[i] - x[i]).abs() < 1e-10);
        }
        let mut bad = a;
        bad[0][0] = -1.0;
        assert!(chol_solve(&bad, &b).is_none());
    }
}
