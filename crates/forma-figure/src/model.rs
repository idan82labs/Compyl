//! The morph model: macro variables and measure modifiers → target weights → vertex
//! positions. Semantics of the asset family's macro variables (piecewise-linear corner
//! weights) are re-implemented here from their documented behaviour; the targets are linear
//! offsets, so a mesh is `base + Σ wₜ Δₜ`.

use crate::assets::Assets;
use crate::math::V3;

/// Shape modifiers supported, as target paths without the `-decr` / `-incr` suffix: the 20
/// measure modifiers plus torso depth, abdomen, hip width and foot scale.
pub const NMOD: usize = 33;
pub const MODIFIERS: [&str; NMOD] = [
    "measure/measure-ankle-circ",
    "measure/measure-bust-circ",
    "measure/measure-calf-circ",
    "measure/measure-frontchest-dist",
    "measure/measure-hips-circ",
    "measure/measure-knee-circ",
    "measure/measure-lowerarm-length",
    "measure/measure-lowerleg-height",
    "measure/measure-napetowaist-dist",
    "measure/measure-neck-circ",
    "measure/measure-neck-height",
    "measure/measure-shoulder-dist",
    "measure/measure-thigh-circ",
    "measure/measure-underbust-circ",
    "measure/measure-upperarm-circ",
    "measure/measure-upperarm-length",
    "measure/measure-upperleg-height",
    "measure/measure-waist-circ",
    "measure/measure-waisttohip-dist",
    "measure/measure-wrist-circ",
    "torso/torso-scale-depth",
    "hip/hip-scale-horiz",
    "armslegs/l-foot-scale",
    "armslegs/r-foot-scale",
    // Regional fat (sex-specific through the macro blend they are added to).
    "buttocks/buttocks-volume",
    "armslegs/l-upperleg-fat",
    "armslegs/r-upperleg-fat",
    "armslegs/l-lowerleg-fat",
    "armslegs/r-lowerleg-fat",
    // Thigh depth: thigh fat lies front and inside more than to the side, so the thigh lever
    // deepens the thigh as well (hip breadth stays the stated one).
    "armslegs/l-upperleg-scale-depth",
    "armslegs/r-upperleg-scale-depth",
    // Pelvis depth: the buttocks lever deepens the pelvis too, so buttock girth can grow at
    // the stated hip breadth.
    "hip/hip-scale-depth",
    "measure/measure-neck-height",
];

/// Youngest and oldest age the model represents, years. Below 11 years the asset family
/// blends "baby" targets that are not fetched; slice 1 covers 11–90 y.
pub const MIN_AGE_Y: f64 = 1.0;
pub const MAX_AGE_Y: f64 = 90.0;

/// Asset-family macro variables, each in `[0, 1]`.
#[derive(Clone, Debug, PartialEq)]
pub struct Macro {
    /// 0 female … 1 male.
    pub gender: f64,
    /// Age variable: 0 ↔ 1 y, 0.1875 ↔ 11 y, 0.5 ↔ 25 y, 1 ↔ 90 y.
    pub age: f64,
    pub muscle: f64,
    pub weight: f64,
    pub height: f64,
    pub proportions: f64,
    /// African, Asian, Caucasian blend (sums to 1).
    pub ethnic: [f64; 3],
}

impl Default for Macro {
    fn default() -> Self {
        Macro {
            gender: 0.5,
            age: 0.5,
            muscle: 0.5,
            weight: 0.5,
            height: 0.5,
            proportions: 0.5,
            ethnic: [1.0 / 3.0; 3],
        }
    }
}

/// Years → age variable.
pub fn age_var(years: f64) -> f64 {
    let y = years.clamp(1.0, MAX_AGE_Y);
    if y < 25.0 {
        (y - 1.0) / 48.0
    } else {
        0.5 + (y - 25.0) / 130.0
    }
}

/// Age variable → years.
pub fn age_years(a: f64) -> f64 {
    if a < 0.5 {
        1.0 + 48.0 * a
    } else {
        25.0 + 130.0 * (a - 0.5)
    }
}

/// Largest magnitude a modifier or macro may take: 1 is the asset's range; beyond it the
/// targets are extrapolated linearly (reported as `EXTRAPOLATED`).
pub const EXTRAPOLATE: f64 = 2.5;

fn tri(v: f64) -> [f64; 3] {
    let lo = (1.0 - 2.0 * v).max(0.0);
    let hi = (2.0 * v - 1.0).max(0.0);
    [lo, 1.0 - lo - hi, hi]
}

/// (child, young, old) weights. Ages below 11 y would need "baby" targets and are clamped.
/// Weights of the baby (1 y), child (11 y), young (25 y) and old (90 y) targets — the asset
/// family's own blend.
fn age_weights(a: f64) -> [f64; 4] {
    let a = a.clamp(age_var(MIN_AGE_Y), 1.0);
    if a < 0.5 {
        let baby = (1.0 - 5.333 * a).max(0.0);
        let young = ((a - 0.1875) * 3.2).max(0.0);
        let child = ((5.333 * a).min(1.0) - young).max(0.0);
        [baby, child, young, 0.0]
    } else {
        let old = (a * 2.0 - 1.0).max(0.0);
        [0.0, 0.0, 1.0 - old, old]
    }
}

/// Non-zero target weights for a macro setting and measure values (`-1..1`, indexed like
/// [`MODIFIERS`]). Deterministic order (by target name).
pub fn target_weights(m: &Macro, measures: &[f64; NMOD]) -> Vec<(String, f64)> {
    let g = m.gender.clamp(0.0, 1.0);
    let gw = [("female", 1.0 - g), ("male", g)];
    let aw = age_weights(m.age);
    let ages = ["baby", "child", "young", "old"];
    let mw = tri(m.muscle.clamp(0.0, 1.0));
    // Weight may go past the maximum (linear continuation of the average→max direction).
    let ww = tri(m.weight.clamp(0.0, 0.5 + 0.5 * EXTRAPOLATE));
    let mn = ["minmuscle", "averagemuscle", "maxmuscle"];
    let wn = ["minweight", "averageweight", "maxweight"];
    let h = m.height.clamp(0.0, 1.0);
    let hw = [
        ("minheight", (1.0 - 2.0 * h).max(0.0)),
        ("maxheight", (2.0 * h - 1.0).max(0.0)),
    ];
    let p = m.proportions.clamp(0.0, 1.0);
    let pw = [
        ("idealproportions", (2.0 * p - 1.0).max(0.0)),
        ("uncommonproportions", (1.0 - 2.0 * p).max(0.0)),
    ];
    let es = m.ethnic.iter().map(|x| x.max(0.0)).sum::<f64>().max(1e-12);
    let mut out = Vec::new();
    let mut push = |name: String, w: f64| {
        if w > 1e-12 {
            out.push((name, w));
        }
    };
    for (gn, gv) in gw {
        for (ai, an) in ages.iter().enumerate() {
            let ga = gv * aw[ai];
            if ga <= 1e-12 {
                continue;
            }
            for (ei, en) in ["african", "asian", "caucasian"].iter().enumerate() {
                push(
                    format!("macrodetails/{en}-{gn}-{an}"),
                    ga * m.ethnic[ei].max(0.0) / es,
                );
            }
            for (mi, mname) in mn.iter().enumerate() {
                for (wi, wname) in wn.iter().enumerate() {
                    let c = ga * mw[mi] * ww[wi];
                    if c <= 1e-12 {
                        continue;
                    }
                    push(
                        format!("macrodetails/universal-{gn}-{an}-{mname}-{wname}"),
                        c,
                    );
                    for (hn, hv) in hw {
                        push(
                            format!("macrodetails/height/{gn}-{an}-{mname}-{wname}-{hn}"),
                            c * hv,
                        );
                    }
                    // The asset has no proportion targets for babies.
                    for (pn, pv) in pw.iter().filter(|_| *an != "baby").copied() {
                        push(
                            format!("macrodetails/proportions/{gn}-{an}-{mname}-{wname}-{pn}"),
                            c * pv,
                        );
                    }
                }
            }
        }
    }
    for (i, name) in MODIFIERS.iter().enumerate() {
        let v = measures[i].clamp(-EXTRAPOLATE, EXTRAPOLATE);
        if v < 0.0 {
            push(format!("{name}-decr"), -v);
        } else if v > 0.0 {
            push(format!("{name}-incr"), v);
        }
    }
    out.sort_by(|a, b| a.0.cmp(&b.0));
    out
}

/// Morphed positions of every base-mesh vertex (body, helpers and joint cubes).
pub fn morph(assets: &Assets, weights: &[(String, f64)]) -> Vec<V3> {
    let mut p = assets.base.positions.clone();
    for (name, w) in weights {
        if let Some(t) = assets.target(name) {
            for (i, d) in t.index.iter().zip(&t.delta) {
                p[*i as usize] += *d * *w;
            }
        }
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn age_mapping_round_trips() {
        for y in [11.0, 18.0, 25.0, 40.0, 90.0] {
            assert!((age_years(age_var(y)) - y).abs() < 1e-9);
        }
    }

    #[test]
    fn corner_weights_sum_to_one() {
        let m = Macro {
            gender: 0.3,
            age: age_var(40.0),
            muscle: 0.7,
            weight: 0.2,
            ..Macro::default()
        };
        let w = target_weights(&m, &[0.0; NMOD]);
        let uni: f64 = w
            .iter()
            .filter(|(n, _)| n.starts_with("macrodetails/universal"))
            .map(|x| x.1)
            .sum();
        assert!((uni - 1.0).abs() < 1e-12, "{uni}");
        let eth: f64 = w
            .iter()
            .filter(|(n, _)| n.matches('/').count() == 1 && !n.contains("universal"))
            .map(|x| x.1)
            .sum();
        assert!((eth - 1.0).abs() < 1e-12, "{eth}");
    }
}
