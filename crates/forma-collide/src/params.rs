//! Contact parameter mixing, as MuJoCo 4.1's `mj_contactParam` and `mj_setContact`.
//!
//! Different priorities: the geom with the higher `priority` supplies `condim`, `solref`,
//! `solimp` and `friction`. Equal priorities: `condim` is the maximum; `solref` and `solimp`
//! are mixed by the model's `solmix` rule (default *average*: arithmetic mean of both
//! vectors when both `solref` are in standard form, element-wise minimum otherwise); friction
//! by `fricmix` (default *max*: element-wise maximum). Friction is then expanded to five
//! coefficients `[s, s, t, r, r]` and clamped below at `mjMINMU = 1e-5`. Dynamic margins and
//! gaps are the **sums** of the two geoms' values.

use crate::math::sqrt;

/// MuJoCo's `mjMINMU`.
pub const MINMU: f64 = 1e-5;

/// `opt.solmix` (MuJoCo 4.1 `mjtSolMix`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum SolMix {
    #[default]
    Average,
    Series,
}

/// `opt.fricmix` (MuJoCo 4.1 `mjtFricMix`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum FricMix {
    #[default]
    Max,
    Geometric,
    Min,
}

/// Per-geom contact parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeomParams {
    pub priority: i32,
    pub condim: usize,
    pub friction: [f64; 3],
    pub solref: [f64; 2],
    pub solimp: [f64; 5],
}

/// Mixed parameters of a dynamic contact: `(condim, friction5, solref, solimp)`.
pub fn mix(
    p1: &GeomParams,
    p2: &GeomParams,
    solmix: SolMix,
    fricmix: FricMix,
) -> (usize, [f64; 5], [f64; 2], [f64; 5]) {
    let (condim, solref, solimp, fri) = if p1.priority > p2.priority {
        (p1.condim, p1.solref, p1.solimp, p1.friction)
    } else if p1.priority < p2.priority {
        (p2.condim, p2.solref, p2.solimp, p2.friction)
    } else {
        (
            p1.condim.max(p2.condim),
            mix_solref(&p1.solref, &p2.solref, solmix),
            mix_solimp(&p1.solimp, &p2.solimp, solmix),
            mix_friction(&p1.friction, &p2.friction, fricmix),
        )
    };
    (
        condim,
        clamp_friction(&[fri[0], fri[0], fri[1], fri[2], fri[2]]),
        solref,
        solimp,
    )
}

/// `max(MINMU, f)` per coefficient (`mj_assignFriction`).
pub fn clamp_friction(f: &[f64; 5]) -> [f64; 5] {
    let mut r = *f;
    for x in &mut r {
        *x = x.max(MINMU);
    }
    r
}

fn mix_friction(f1: &[f64; 3], f2: &[f64; 3], m: FricMix) -> [f64; 3] {
    let mut r = [0.0; 3];
    for i in 0..3 {
        r[i] = match m {
            FricMix::Max => f1[i].max(f2[i]),
            FricMix::Geometric => {
                let a = if f1[i] > 0.0 { f1[i] } else { 0.0 };
                let b = if f2[i] > 0.0 { f2[i] } else { 0.0 };
                sqrt(a * b)
            }
            FricMix::Min => f1[i].min(f2[i]),
        };
    }
    r
}

/// `mj_mixSolRef`.
pub fn mix_solref(s1: &[f64; 2], s2: &[f64; 2], m: SolMix) -> [f64; 2] {
    let (r10, r11, r20, r21) = (s1[0], s1[1], s2[0], s2[1]);
    if m == SolMix::Series {
        let std1 = r10 > 0.0 && r11 > 0.0;
        let std2 = r20 > 0.0 && r21 > 0.0;
        let dir1 = r10 <= 0.0 && r11 <= 0.0;
        let dir2 = r20 <= 0.0 && r21 <= 0.0;
        if (std1 || dir1) && (std2 || dir2) {
            let k1_zero = dir1 && r10 == 0.0;
            let k2_zero = dir2 && r20 == 0.0;
            if k1_zero || k2_zero {
                let b = if k1_zero && k2_zero {
                    let (b1, b2) = (-r11, -r21);
                    if b1 > 0.0 && b2 > 0.0 {
                        let lo = b1.min(b2);
                        let hi = b1.max(b2);
                        lo / (0.5 * (1.0 + lo / hi))
                    } else {
                        0.0
                    }
                } else if k1_zero {
                    -r11
                } else {
                    -r21
                };
                return [0.0, if b > 0.0 { -b } else { 0.0 }];
            }
            let s1v = if std1 { r10 * r11 } else { 1.0 / sqrt(-r10) };
            let s2v = if std2 { r20 * r21 } else { 1.0 / sqrt(-r20) };
            let z1 = if std1 { r11 } else { 0.5 * (-r11) * s1v };
            let z2 = if std2 { r21 } else { 0.5 * (-r21) * s2v };
            let smax = s1v.max(s2v);
            if smax > 0.0 {
                let u1 = s1v / smax;
                let u2 = s2v / smax;
                let c1 = u1 * u1;
                let c2 = u2 * u2;
                let csum = c1 + c2;
                let zeta = (c1 * z1 + c2 * z2) / csum;
                let s = smax * sqrt(0.5 * csum);
                if std1 && std2 {
                    return [s / zeta, zeta];
                }
                let inv_s = 1.0 / s;
                let b = 2.0 * inv_s * zeta;
                return [-(inv_s * inv_s), if b > 0.0 { -b } else { 0.0 }];
            }
        }
    }
    if r10 > 0.0 && r20 > 0.0 {
        [0.5 * (r10 + r20), 0.5 * (r11 + r21)]
    } else {
        [r10.min(r20), r11.min(r21)]
    }
}

/// `mj_mixSolImp`.
pub fn mix_solimp(s1: &[f64; 5], s2: &[f64; 5], m: SolMix) -> [f64; 5] {
    let mut r = [0.0; 5];
    match m {
        SolMix::Series => {
            for i in 0..2 {
                let (d1, d2) = (s1[i], s2[i]);
                r[i] = if d1 > 0.0 && d2 > 0.0 {
                    let lo = d1.min(d2);
                    let hi = d1.max(d2);
                    lo / (0.5 * (1.0 + lo / hi))
                } else {
                    0.0
                };
            }
            for i in 2..5 {
                r[i] = 0.5 * (s1[i] + s2[i]);
            }
        }
        SolMix::Average => {
            for i in 0..5 {
                r[i] = 0.5 * (s1[i] + s2[i]);
            }
        }
    }
    r
}
