//! Anthropometry measured on the morphed mesh, following ANSUR II definitions where the
//! survey has them (Gordon et al. 2014 measurer's handbook): stature, crotch height,
//! biacromial and hip breadth, acromion–radiale and radiale–stylion lengths, chest and waist
//! girths, foot and hand length. Landmarks are base-mesh vertices chosen once by stated
//! geometric rules on the neutral mesh, so they follow every morph continuously.
//!
//! Mass is not a mesh property: it is Σ segment volume × Dempster density (shifted for the
//! person's body fat, [`body_fat`]), minus the lung gas (functional residual capacity, ERS
//! 1993 reference equations); see [`mass_model`].

use crate::assets::Assets;
use crate::math::{M3, V3};
use crate::segments::{self, Segment};

/// Precomputed landmark vertices and face sets on the body mesh (body-local indices).
#[derive(Clone, Debug)]
pub struct Landmarks {
    /// Number of body vertices; positions beyond are joint-cube vertices (see `gh`, `hipj`).
    pub nb: usize,
    /// Joint-cube vertices of the glenohumeral (shoulder) joint centres, extended indices.
    pub gh: [Vec<u32>; 2],
    /// Joint-cube vertices of the hip joint centres, extended indices.
    pub hipj: [Vec<u32>; 2],
    /// Joint-cube vertices (extended indices) of elbow, wrist, knee and ankle centres, per
    /// side, in that order — the segment cut planes of the mass distribution.
    pub limb: [[Vec<u32>; 4]; 2],
    /// Skin vertex on the shoulder shelf (used only for shoulder height).
    pub acromion: [u32; 2],
    /// Armpit apex: the highest trunk skin vertex under the shoulder joint, near its coronal
    /// plane (the acromion–axilla segment boundary of the upper arm).
    pub axilla: [u32; 2],
    pub radiale: [u32; 2],
    pub stylion: [u32; 2],
    /// Body vertices on the sagittal midline (x = 0 in the asset).
    pub midline: Vec<u32>,
    /// Triangles (body-local) whose three vertices belong to trunk or thighs.
    pub torso_tris: Vec<[u32; 3]>,
    /// Triangles of the trunk only.
    pub trunk_tris: Vec<[u32; 3]>,
    /// Vertices dominated by the upper-arm segments (for bideltoid breadth).
    pub deltoid: Vec<u32>,
    /// Foot vertices per side.
    pub foot: [Vec<u32>; 2],
    /// Hand vertices per side.
    pub hand: [Vec<u32>; 2],
}

fn centroid(pos: &[V3], ids: &[u32]) -> V3 {
    if ids.is_empty() {
        return V3::ZERO;
    }
    ids.iter().fold(V3::ZERO, |s, &i| s + pos[i as usize]) / ids.len() as f64
}

/// Humeral-head radius as a fraction of stature: 24 mm at 1.75 m (Iannotti et al. 1992,
/// J Bone Joint Surg 74-A: mean radius of curvature 24 ± 2.1 mm) [estimated scaling].
pub const HUMERAL_HEAD_FRAC: f64 = 0.024 / 1.75;

impl Landmarks {
    pub fn gh_centre(&self, pos: &[V3], k: usize) -> V3 {
        centroid(pos, &self.gh[k])
    }
    pub fn hip_centre(&self, pos: &[V3], k: usize) -> V3 {
        centroid(pos, &self.hipj[k])
    }
    pub fn hip_joint_z(&self, pos: &[V3]) -> f64 {
        0.5 * (self.hip_centre(pos, 0).z + self.hip_centre(pos, 1).z)
    }
    /// Bony acromion estimate: the glenohumeral centre moved one humeral-head radius `r`
    /// laterally (the acromion's lateral border overhangs the head) and `r + 18 mm`
    /// superiorly (head radius, acromiohumeral interval ≈ 10 mm — Petersson & Redlund-
    /// Johnell 1984: 7–14 mm — and acromion thickness ≈ 8 mm [estimated]).
    pub fn acromion_point(&self, pos: &[V3], k: usize, stature: f64) -> V3 {
        let r = HUMERAL_HEAD_FRAC * stature;
        let s = stature / 1.75;
        let lat = if k == 0 { V3::X } else { -V3::X };
        self.gh_centre(pos, k) + lat * r + V3::Z * (r + 0.018 * s)
    }

    /// The acromion landmark on the skin, as the survey's measurer palpates it: the skin point
    /// straight above the bony estimate ([`Self::acromion_point`]) — the highest skin vertex
    /// within 12 mm horizontally of it. Stated error of the bony estimate [estimated]:
    /// humeral-head radius ±2 mm, acromiohumeral interval 7–14 mm, lateral overhang ±5 mm, so
    /// about ±5 mm per side, ±7 mm on a breadth.
    pub fn skin_acromion(&self, pos: &[V3], k: usize, stature: f64) -> V3 {
        let b = self.acromion_point(pos, k, stature);
        pos[..self.nb]
            .iter()
            .filter(|p| {
                let (dx, dy) = (p.x - b.x, p.y - b.y);
                dx * dx + dy * dy < 0.012 * 0.012 && p.z > b.z - 0.01
            })
            .max_by(|a, c| a.z.total_cmp(&c.z))
            .copied()
            .unwrap_or(b + V3::Z * 0.005)
    }
}

/// Inputs shared by all measurements.
pub struct BodyView<'a> {
    /// Body-local positions.
    pub pos: &'a [V3],
    pub tris: &'a [[u32; 3]],
    pub seg: &'a [Segment],
    pub lm: &'a Landmarks,
}

fn is_arm(s: Segment) -> bool {
    matches!(
        s,
        Segment::UpperArmL
            | Segment::UpperArmR
            | Segment::ForearmL
            | Segment::ForearmR
            | Segment::HandL
            | Segment::HandR
    )
}

/// Choose landmarks on the neutral (base) mesh. `joint` gives base-mesh joint centres by
/// name (already morphed to the neutral body).
#[expect(
    clippy::too_many_arguments,
    reason = "landmark inputs are distinct arrays"
)]
pub fn choose_landmarks(
    pos: &[V3],
    nb: usize,
    gh: [Vec<u32>; 2],
    hipj: [Vec<u32>; 2],
    limb: [[Vec<u32>; 4]; 2],
    tris: &[[u32; 3]],
    seg: &[Segment],
    joint: &dyn Fn(&str) -> V3,
) -> Landmarks {
    let n = nb;
    let pos = &pos[..nb];
    let mut acromion = [0u32; 2];
    let mut axilla = [0u32; 2];
    let mut radiale = [0u32; 2];
    let mut stylion = [0u32; 2];
    for (k, s) in ["L", "R"].iter().enumerate() {
        let sign = if k == 0 { 1.0 } else { -1.0 };
        let gh = joint(&format!("upperarm01.{s}____head"));
        let el = joint(&format!("lowerarm01.{s}____head"));
        let wr = joint(&format!("wrist.{s}____head"));
        // Acromion: the most lateral skin point of the shoulder shelf, ≥ 4 cm above the
        // glenohumeral centre, within 2 cm of its coronal plane.
        let mut best = (f64::NEG_INFINITY, 0u32);
        for (i, p) in pos.iter().enumerate() {
            if (p.y - gh.y).abs() < 0.02 && p.z > gh.z + 0.04 && p.x * sign > 0.0 {
                let lat = p.x * sign;
                if lat > best.0 {
                    best = (lat, i as u32);
                }
            }
        }
        acromion[k] = best.1;
        let mut best = (f64::NEG_INFINITY, 0u32);
        for (i, p) in pos.iter().enumerate() {
            if seg[i] == Segment::Trunk
                && (p.y - gh.y).abs() < 0.04
                && p.x * sign > (gh.x * sign - 0.07)
                && p.z < gh.z - 0.02
                && p.z > best.0
            {
                best = (p.z, i as u32);
            }
        }
        axilla[k] = best.1;
        // Radiale: the most lateral point of the ring within 1.5 cm of the elbow centre's
        // plane normal to the upper arm.
        let a = (el - gh).normalize_or(-V3::Z);
        let mut lat = V3::Y.cross(a);
        if lat.x * sign < 0.0 {
            lat = -lat;
        }
        let mut best = (f64::NEG_INFINITY, 0u32);
        for (i, p) in pos.iter().enumerate() {
            let d = *p - el;
            if d.dot(a).abs() < 0.015 && d.length() < 0.08 && d.dot(lat) > best.0 {
                best = (d.dot(lat), i as u32);
            }
        }
        radiale[k] = best.1;
        // Stylion: the most anterior (thumb-side, −Y in rest) point of the ring within 1 cm
        // of the wrist centre's plane normal to the forearm.
        let f = (wr - el).normalize_or(-V3::Z);
        let mut best = (f64::NEG_INFINITY, 0u32);
        for (i, p) in pos.iter().enumerate() {
            let d = *p - wr;
            if d.dot(f).abs() < 0.01 && d.length() < 0.06 && -d.y > best.0 {
                best = (-d.y, i as u32);
            }
        }
        stylion[k] = best.1;
    }
    let midline = (0..n)
        .filter(|&i| pos[i].x.abs() < 1e-7)
        .map(|i| i as u32)
        .collect();
    let torso_tris = tris
        .iter()
        .copied()
        .filter(|t| {
            t.iter()
                .all(|&v| !is_arm(seg[v as usize]) && seg[v as usize] != Segment::HeadNeck)
        })
        .collect();
    let trunk_tris = tris
        .iter()
        .copied()
        .filter(|t| t.iter().all(|&v| seg[v as usize] == Segment::Trunk))
        .collect();
    let deltoid = (0..n)
        .filter(|&i| matches!(seg[i], Segment::UpperArmL | Segment::UpperArmR))
        .map(|i| i as u32)
        .collect();
    let pick = |a: Segment| {
        (0..n)
            .filter(|&i| seg[i] == a)
            .map(|i| i as u32)
            .collect::<Vec<_>>()
    };
    Landmarks {
        acromion,
        axilla,
        radiale,
        stylion,
        midline,
        torso_tris,
        trunk_tris,
        deltoid,
        foot: [pick(Segment::FootL), pick(Segment::FootR)],
        hand: [pick(Segment::HandL), pick(Segment::HandR)],
        nb,
        gh,
        hipj,
        limb,
    }
}

/// Closed-surface volume (divergence theorem), m³.
pub fn volume(pos: &[V3], tris: &[[u32; 3]]) -> f64 {
    let mut v = 0.0;
    for t in tris {
        let a = pos[t[0] as usize];
        let b = pos[t[1] as usize];
        let c = pos[t[2] as usize];
        v += a.dot(b.cross(c));
    }
    v / 6.0
}

/// Points where triangle edges cross the horizontal plane `z`.
pub fn slice(pos: &[V3], tris: &[[u32; 3]], z: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for t in tris {
        for k in 0..3 {
            let a = pos[t[k] as usize];
            let b = pos[t[(k + 1) % 3] as usize];
            if (a.z - z) * (b.z - z) < 0.0 {
                let s = (z - a.z) / (b.z - a.z);
                out.push((a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s));
            }
        }
    }
    out
}

/// Highest skin point above `(x, y0 ± dy)`: the top of the surface along vertical lines at
/// `y0 − dy, y0 − dy/2, …, y0 + dy` (triangle intersections, so a coarse mesh cannot miss it
/// the way a vertex window can). `None` when no line meets the surface.
pub fn skin_top(pos: &[V3], tris: &[[u32; 3]], x: f64, y0: f64, dy: f64) -> Option<f64> {
    let mut best = f64::NEG_INFINITY;
    for t in tris {
        let [a, b, c] = t.map(|i| pos[i as usize]);
        if a.x.max(b.x).max(c.x) < x || a.x.min(b.x).min(c.x) > x {
            continue;
        }
        for k in -2..=2 {
            let y = y0 + dy * k as f64 / 2.0;
            let d = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
            if d.abs() < 1e-14 {
                continue;
            }
            let u = ((x - a.x) * (c.y - a.y) - (c.x - a.x) * (y - a.y)) / d;
            let v = ((b.x - a.x) * (y - a.y) - (x - a.x) * (b.y - a.y)) / d;
            if u >= 0.0 && v >= 0.0 && u + v <= 1.0 {
                best = best.max(a.z + u * (b.z - a.z) + v * (c.z - a.z));
            }
        }
    }
    best.is_finite().then_some(best)
}

/// Perimeter of the 2-D convex hull (a tape measure around the section), metres.
pub fn hull_perimeter(pts: &[(f64, f64)]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut p = pts.to_vec();
    p.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut h: Vec<(f64, f64)> = Vec::new();
    for &q in &p {
        while h.len() >= 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    let lower = h.len() + 1;
    for &q in p.iter().rev().skip(1) {
        while h.len() >= lower && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    h.pop();
    let mut per = 0.0;
    for i in 0..h.len() {
        let a = h[i];
        let b = h[(i + 1) % h.len()];
        per += ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt();
    }
    per
}

/// The six quantities the solver drives, in metres and m³.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Core {
    pub stature: f64,
    pub volume: f64,
    pub crotch_height: f64,
    pub biacromial: f64,
    /// Floor to the top of the skin at the acromion's x (half the biacromial breadth) in the
    /// coronal slab through the shoulder joints (|Δy| < 1.5 cm, |Δx| < 3 mm), mean of both
    /// sides — the survey's acromial height read on the mesh.
    pub acromial_height: f64,
    pub hip_breadth: f64,
    /// Mean of both sides.
    pub acromion_radiale: f64,
    /// Mean of both sides.
    pub foot_length: f64,
    pub sole_z: f64,
    /// Girths (convex-hull perimeter, as a tape): chest at the survey's nipple height
    /// (0.727 × stature), waist at its omphalion height (0.6015 × stature), buttock the widest
    /// section of the hip band.
    pub chest_girth: f64,
    pub waist_girth: f64,
    pub buttock_girth: f64,
    /// Left thigh just below the gluteal fold (crotch − 2 cm), largest left calf section,
    /// narrowest neck section 3–12 cm above the shoulder joints — the survey's sites.
    pub thigh_girth: f64,
    pub calf_girth: f64,
    pub neck_girth: f64,
}

/// Measure the core quantities.
pub fn core(b: &BodyView) -> Core {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for p in &b.pos[..b.lm.nb] {
        lo = lo.min(p.z);
        hi = hi.max(p.z);
    }
    let stature = hi - lo;
    let crotch =
        b.lm.midline
            .iter()
            .map(|&i| b.pos[i as usize].z)
            .filter(|&z| z > lo + 0.3 * stature && z < lo + 0.6 * stature)
            .fold(f64::INFINITY, f64::min);
    let crotch = if crotch.is_finite() {
        crotch
    } else {
        lo + 0.47 * stature
    };
    let ac = |k: usize| b.lm.skin_acromion(b.pos, k, stature);
    let ra = |k: usize| b.pos[b.lm.radiale[k] as usize];
    let biacromial = (ac(0) - ac(1)).length();
    let acromial_height = {
        let half = 0.5 * biacromial;
        let mut sum = 0.0;
        let mut n = 0;
        for (k, sign) in [(0usize, 1.0f64), (1, -1.0)] {
            let gh = b.lm.gh_centre(b.pos, k);
            if let Some(top) = skin_top(b.pos, b.tris, sign * half, gh.y, 0.015) {
                sum += top - lo;
                n += 1;
            }
        }
        if n > 0 {
            sum / n as f64
        } else {
            0.0
        }
    };
    let acromion_radiale = 0.5 * ((ac(0) - ra(0)).length() + (ac(1) - ra(1)).length());
    // Hip breadth, as the referee of record measures it (`verify/measure_indep.py`): the widest
    // x-extent of the body section that encloses the midline (pelvis and buttocks; a section
    // through the legs alone does not), from crotch height to crotch + 20 cm, arms excluded.
    // Buttock girth as the survey takes it: the convex perimeter of the section at the level
    // of the buttocks' maximum posterior protrusion (the figure faces −Y, so the largest y).
    let hip_z = b.lm.hip_joint_z(b.pos);
    let (z0, z1) = (crotch, crotch + 0.20);
    let band: Vec<[u32; 3]> =
        b.lm.torso_tris
            .iter()
            .copied()
            .filter(|t| {
                let zs = t.map(|v| b.pos[v as usize].z);
                zs.iter().copied().fold(f64::INFINITY, f64::min) <= z1
                    && zs.iter().copied().fold(f64::NEG_INFINITY, f64::max) >= z0
            })
            .collect();
    let mut hip = 0.0f64;
    let mut buttock = 0.0f64;
    let mut back = f64::NEG_INFINITY;
    let steps = 40;
    for s in 0..=steps {
        let z = z0 + (z1 - z0) * s as f64 / steps as f64;
        let pts = slice(b.pos, &band, z);
        if !pts.iter().any(|p| p.0.abs() < 0.01) {
            continue;
        }
        if s % 2 == 0 {
            let y = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            if y > back {
                back = y;
                buttock = hull_perimeter(&pts);
            }
        }
        if let (Some(mn), Some(mx)) = (
            pts.iter().map(|p| p.0).min_by(f64::total_cmp),
            pts.iter().map(|p| p.0).max_by(f64::total_cmp),
        ) {
            hip = hip.max(mx - mn);
        }
    }
    let _ = hip_z;
    // Thigh, calf (left side) and neck circumferences.
    let left = |z: f64| -> f64 {
        let pts: Vec<(f64, f64)> = slice(b.pos, &b.lm.torso_tris, z)
            .into_iter()
            .filter(|p| p.0 > 0.003)
            .collect();
        hull_perimeter(&pts)
    };
    let thigh_girth = left(crotch - 0.02);
    let mean_z = |ids: &[u32]| {
        ids.iter().map(|&i| b.pos[i as usize].z).sum::<f64>() / ids.len().max(1) as f64
    };
    let (kz, az) = (mean_z(&b.lm.limb[0][2]), mean_z(&b.lm.limb[0][3]));
    let calf_girth = (0..8)
        .map(|k| left(kz - (kz - az) * (0.12 + 0.05 * k as f64)))
        .fold(0.0, f64::max);
    let neck_tris: Vec<[u32; 3]> = b
        .tris
        .iter()
        .copied()
        .filter(|t| {
            t.iter()
                .all(|&v| (v as usize) < b.seg.len() && b.seg[v as usize] == Segment::HeadNeck)
        })
        .collect();
    // Neck: the narrowest closed neck section between 3 and 12 cm above the shoulder joints
    // (below the larynx), sections that span less than 6 cm across skipped.
    let ghz = 0.5 * (b.lm.gh_centre(b.pos, 0).z + b.lm.gh_centre(b.pos, 1).z);
    let s175 = stature / 1.75;
    let neck_girth = (0..10)
        .filter_map(|k| {
            let pts = slice(b.pos, &neck_tris, ghz + (0.03 + 0.01 * k as f64) * s175);
            let w = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max)
                - pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            (pts.len() > 12 && w > 0.06).then(|| hull_perimeter(&pts))
        })
        .fold(f64::INFINITY, f64::min);
    let neck_girth = if neck_girth.is_finite() {
        neck_girth
    } else {
        0.0
    };
    // Foot length: heel to longest toe along the foot's horizontal axis, over every skin
    // vertex of that side within 6 cm of the floor.
    let foot_length = 0.5
        * (0..2)
            .map(|k| {
                let sign = if k == 0 { 1.0 } else { -1.0 };
                let toe = b.lm.foot[k]
                    .iter()
                    .map(|&i| b.pos[i as usize])
                    .min_by(|p, q| p.y.total_cmp(&q.y))
                    .unwrap_or(V3::ZERO);
                let heel = b.lm.foot[k]
                    .iter()
                    .map(|&i| b.pos[i as usize])
                    .max_by(|p, q| p.y.total_cmp(&q.y))
                    .unwrap_or(V3::ZERO);
                let ax = V3::new(toe.x - heel.x, toe.y - heel.y, 0.0).normalize_or(-V3::Y);
                let pts = b.pos[..b.lm.nb]
                    .iter()
                    .filter(|p| p.z < lo + 0.06 && p.x * sign > 0.0);
                let (mut mn, mut mx) = (f64::INFINITY, f64::NEG_INFINITY);
                for p in pts {
                    let s = p.dot(ax);
                    mn = mn.min(s);
                    mx = mx.max(s);
                }
                if mn.is_finite() {
                    mx - mn
                } else {
                    0.0
                }
            })
            .sum::<f64>();
    Core {
        foot_length,
        stature,
        volume: volume(b.pos, b.tris),
        crotch_height: crotch - lo,
        biacromial,
        acromial_height,
        hip_breadth: hip,
        acromion_radiale,
        sole_z: lo,
        chest_girth: hull_perimeter(&slice(b.pos, &b.lm.trunk_tris, lo + 0.727 * stature)),
        waist_girth: hull_perimeter(&slice(b.pos, &b.lm.trunk_tris, lo + 0.6015 * stature)),
        buttock_girth: buttock,
        thigh_girth,
        calf_girth,
        neck_girth,
    }
}

/// Lung gas volume at functional residual capacity, m³ (ERS 1993, Quanjer et al.,
/// Eur Respir J 6 Suppl 16: male `2.34 H + 0.01 A − 1.09`, female `2.24 H + 0.001 A − 1.00`
/// litres, H in m, A in years), interpolated by the gender variable.
pub fn lung_gas(stature: f64, age_years: f64, gender: f64) -> f64 {
    let a = age_years.max(18.0);
    let m = 2.34 * stature + 0.01 * a - 1.09;
    let f = 2.24 * stature + 0.001 * a - 1.00;
    ((gender * m + (1.0 - gender) * f).max(0.5)) * 1e-3
}

/// Body-fat fraction from BMI, age and sex: Deurenberg, Weststrate & Seidell (1991, Br J
/// Nutr 65:105) — adults `1.20 BMI + 0.23 A − 10.8 S − 5.4` %, children (A ≤ 15)
/// `1.51 BMI − 0.70 A − 3.6 S + 1.4` %, S = 1 male; the gender variable interpolates S.
/// Clamped to 3–60 %. Its stated standard error is about 4 % body fat.
pub fn body_fat(stature: f64, mass: f64, age_years: f64, gender: f64) -> f64 {
    let bmi = mass / (stature * stature);
    let pct = if age_years <= 15.0 {
        1.51 * bmi - 0.70 * age_years - 3.6 * gender + 1.4
    } else {
        1.20 * bmi + 0.23 * age_years - 10.8 * gender - 5.4
    };
    (pct / 100.0).clamp(0.03, 0.60)
}

/// Mass model: `mass = ρ_eff · V − ρ_trunk · V_lung`, with `ρ_eff = Σ fₛ ρₛ` from segment
/// volume fractions `fₛ`.
#[derive(Clone, Debug)]
pub struct MassModel {
    pub rho_eff: f64,
    pub lung: f64,
    /// Body-fat fraction the densities are shifted to ([`body_fat`]).
    pub fat: f64,
}

impl MassModel {
    pub fn mass(&self, volume: f64) -> f64 {
        self.rho_eff * volume - Segment::Trunk.density_at(self.fat) * self.lung
    }
    pub fn volume_for(&self, mass: f64) -> f64 {
        (mass + Segment::Trunk.density_at(self.fat) * self.lung) / self.rho_eff
    }
}

/// Mass model from segment volumes.
pub fn mass_model(seg_volume: &[(Segment, f64)], lung: f64, fat: f64) -> MassModel {
    let v: f64 = seg_volume.iter().map(|x| x.1).sum();
    let m: f64 = seg_volume.iter().map(|(s, x)| s.density_at(fat) * x).sum();
    MassModel {
        rho_eff: if v > 0.0 { m / v } else { 1050.0 },
        lung,
        fat,
    }
}

/// Inertial properties of one segment measured from voxels.
#[derive(Clone, Debug)]
pub struct SegmentMass {
    pub segment: Segment,
    pub volume: f64,
    pub mass: f64,
    /// Centre of mass, armature space.
    pub com: V3,
    /// Inertia about the COM, armature axes, kg·m².
    pub inertia: M3,
}

/// Voxelised mass distribution: segment volumes, masses, centres and inertias.
#[derive(Clone, Debug)]
pub struct MassReport {
    pub voxel: f64,
    pub voxel_volume: f64,
    pub segments: Vec<SegmentMass>,
    pub mass: f64,
    pub com: V3,
}

/// Voxelise the closed body (cell size `h`), label each inside voxel with the segment of
/// the nearest skin vertex (breadth-first flood from the skin, 6-connected), integrate
/// volume, mass, centre and inertia per segment. Lung gas is removed from the trunk as a
/// uniform density reduction over the trunk voxels above the trunk's centroid.
pub fn mass_report(b: &BodyView, h: f64, lung: f64, fat: f64) -> MassReport {
    let mut lo = V3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = -lo;
    for p in &b.pos[..b.lm.nb] {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    let nx = ((hi.x - lo.x) / h).ceil() as usize + 2;
    let ny = ((hi.y - lo.y) / h).ceil() as usize + 2;
    let nz = ((hi.z - lo.z) / h).ceil() as usize + 2;
    let o = lo - V3::new(h, h, h) * 0.5;
    let cx = |i: usize| o.x + (i as f64 + 0.5) * h;
    let cy = |j: usize| o.y + (j as f64 + 0.5) * h;
    let cz = |k: usize| o.z + (k as f64 + 0.5) * h;
    // Bin triangles per (i, j) column.
    let mut bins: Vec<Vec<u32>> = vec![Vec::new(); nx * ny];
    for (t, tri) in b.tris.iter().enumerate() {
        let ps = [
            b.pos[tri[0] as usize],
            b.pos[tri[1] as usize],
            b.pos[tri[2] as usize],
        ];
        let mn = ps[0].min(ps[1]).min(ps[2]);
        let mx = ps[0].max(ps[1]).max(ps[2]);
        let i0 = (((mn.x - o.x) / h - 0.5).floor().max(0.0)) as usize;
        let i1 = (((mx.x - o.x) / h - 0.5).ceil() as usize).min(nx - 1);
        let j0 = (((mn.y - o.y) / h - 0.5).floor().max(0.0)) as usize;
        let j1 = (((mx.y - o.y) / h - 0.5).ceil() as usize).min(ny - 1);
        for i in i0..=i1 {
            for j in j0..=j1 {
                bins[i * ny + j].push(t as u32);
            }
        }
    }
    // Inside flags by z-ray parity per column.
    let mut inside = vec![false; nx * ny * nz];
    let idx = |i: usize, j: usize, k: usize| (i * ny + j) * nz + k;
    let mut zs: Vec<f64> = Vec::new();
    for i in 0..nx {
        for j in 0..ny {
            zs.clear();
            let (x, y) = (cx(i), cy(j));
            for &t in &bins[i * ny + j] {
                let tri = b.tris[t as usize];
                let a = b.pos[tri[0] as usize];
                let bb = b.pos[tri[1] as usize];
                let c = b.pos[tri[2] as usize];
                // Barycentric in xy.
                let d = (bb.y - c.y) * (a.x - c.x) + (c.x - bb.x) * (a.y - c.y);
                if d.abs() < 1e-18 {
                    continue;
                }
                let l1 = ((bb.y - c.y) * (x - c.x) + (c.x - bb.x) * (y - c.y)) / d;
                let l2 = ((c.y - a.y) * (x - c.x) + (a.x - c.x) * (y - c.y)) / d;
                let l3 = 1.0 - l1 - l2;
                if l1 >= 0.0 && l2 >= 0.0 && l3 >= 0.0 {
                    zs.push(l1 * a.z + l2 * bb.z + l3 * c.z);
                }
            }
            if zs.len() < 2 {
                continue;
            }
            zs.sort_by(f64::total_cmp);
            for pair in zs.chunks(2) {
                if pair.len() < 2 {
                    break;
                }
                let k0 = ((pair[0] - o.z) / h - 0.5).ceil().max(0.0) as usize;
                let k1 = ((pair[1] - o.z) / h - 0.5).floor();
                if k1 < 0.0 {
                    continue;
                }
                let k1 = (k1 as usize).min(nz - 1);
                for k in k0..=k1 {
                    inside[idx(i, j, k)] = true;
                }
            }
        }
    }
    // Labels: flood from skin vertices.
    const NONE: u8 = u8::MAX;
    let mut label = vec![NONE; nx * ny * nz];
    let seg_index = |s: Segment| segments::ALL.iter().position(|x| *x == s).unwrap_or(1) as u8;
    let mut queue: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
    for (v, p) in b.pos[..b.lm.nb].iter().enumerate() {
        let i = (((p.x - o.x) / h) as usize).min(nx - 1);
        let j = (((p.y - o.y) / h) as usize).min(ny - 1);
        let k = (((p.z - o.z) / h) as usize).min(nz - 1);
        // The voxel containing the vertex, or an inside neighbour.
        'search: for di in [0i64, -1, 1] {
            for dj in [0i64, -1, 1] {
                for dk in [0i64, -1, 1] {
                    let (a, bq, c) = (i as i64 + di, j as i64 + dj, k as i64 + dk);
                    if a < 0
                        || bq < 0
                        || c < 0
                        || a >= nx as i64
                        || bq >= ny as i64
                        || c >= nz as i64
                    {
                        continue;
                    }
                    let q = idx(a as usize, bq as usize, c as usize);
                    if inside[q] {
                        if label[q] == NONE {
                            label[q] = seg_index(b.seg[v]);
                            queue.push_back(q);
                        }
                        break 'search;
                    }
                }
            }
        }
    }
    while let Some(q) = queue.pop_front() {
        let k = q % nz;
        let j = (q / nz) % ny;
        let i = q / (nz * ny);
        let nb = [
            (i.wrapping_sub(1), j, k),
            (i + 1, j, k),
            (i, j.wrapping_sub(1), k),
            (i, j + 1, k),
            (i, j, k.wrapping_sub(1)),
            (i, j, k + 1),
        ];
        for (a, bq, c) in nb {
            if a >= nx || bq >= ny || c >= nz {
                continue;
            }
            let r = idx(a, bq, c);
            if inside[r] && label[r] == NONE {
                label[r] = label[q];
                queue.push_back(r);
            }
        }
    }
    // Segment boundaries at joint centres (de Leva's segments run joint centre to joint
    // centre): a voxel labelled with a limb segment that lies proximal to the plane through
    // its proximal joint, normal to the segment axis, belongs to the parent segment.
    let mut cuts: Vec<(usize, V3, V3, usize)> = Vec::new();
    let si = |s: Segment| segments::ALL.iter().position(|x| *x == s).unwrap_or(1);
    for k in 0..2 {
        let c = |ids: &[u32]| centroid(b.pos, ids);
        let hip = b.lm.hip_centre(b.pos, k);
        let [el, wr, kn, an] = [
            c(&b.lm.limb[k][0]),
            c(&b.lm.limb[k][1]),
            c(&b.lm.limb[k][2]),
            c(&b.lm.limb[k][3]),
        ];
        let (ua, fa, ha, th, sh, ft) = if k == 0 {
            (
                Segment::UpperArmL,
                Segment::ForearmL,
                Segment::HandL,
                Segment::ThighL,
                Segment::ShankL,
                Segment::FootL,
            )
        } else {
            (
                Segment::UpperArmR,
                Segment::ForearmR,
                Segment::HandR,
                Segment::ThighR,
                Segment::ShankR,
                Segment::FootR,
            )
        };
        let d = |a: V3, b: V3| (b - a).normalize_or(-V3::Z);
        // Upper arm: distal of the plane through the acromion and the axilla, containing the
        // antero-posterior axis (de Leva 1996 / Zatsiorsky's shoulder boundary).
        let stature = {
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for p in &b.pos[..b.lm.nb] {
                lo = lo.min(p.z);
                hi = hi.max(p.z);
            }
            hi - lo
        };
        let acr = b.lm.skin_acromion(b.pos, k, stature);
        let ax = b.pos[b.lm.axilla[k] as usize];
        let mut nrm = (ax - acr).cross(V3::Y).normalize_or(V3::X);
        let lat = if k == 0 { V3::X } else { -V3::X };
        if nrm.dot(lat) < 0.0 {
            nrm = -nrm;
        }
        cuts.push((si(ua), acr, nrm, si(Segment::Trunk)));
        cuts.push((si(fa), el, d(el, wr), si(ua)));
        cuts.push((si(ha), wr, d(el, wr), si(fa)));
        cuts.push((si(th), hip, d(hip, kn), si(Segment::Trunk)));
        cuts.push((si(sh), kn, d(kn, an), si(th)));
        cuts.push((si(ft), an, d(kn, an), si(sh)));
    }
    // Integrate.
    let cell = h * h * h;
    let mut vol = [0.0f64; 14];
    let mut first = [V3::ZERO; 14];
    let mut second = [M3::ZERO; 14];
    for i in 0..nx {
        for j in 0..ny {
            for k in 0..nz {
                let q = idx(i, j, k);
                if !inside[q] {
                    continue;
                }
                let mut s = if label[q] == NONE {
                    1
                } else {
                    label[q] as usize
                };
                let p = V3::new(cx(i), cy(j), cz(k));
                // Proximal cut of the segment (repeat: a voxel cut from the hand may also lie
                // proximal of the forearm's cut).
                for _ in 0..3 {
                    match cuts.iter().find(|c| c.0 == s) {
                        Some(c) if (p - c.1).dot(c.2) < 0.0 => s = c.3,
                        _ => break,
                    }
                }
                vol[s] += cell;
                first[s] += p * cell;
                second[s] = second[s].add(&M3::outer(p, p).scale(cell));
            }
        }
    }
    let trunk = 1usize;
    let trunk_vol = vol[trunk].max(1e-12);
    let mut segs = Vec::new();
    let mut total_m = 0.0;
    let mut total_first = V3::ZERO;
    for (s, seg) in segments::ALL.iter().enumerate() {
        let mut rho = seg.density_at(fat);
        if s == trunk {
            rho *= (1.0 - lung / trunk_vol).max(0.0);
        }
        let v = vol[s];
        let m = rho * v;
        let com = if v > 0.0 { first[s] / v } else { V3::ZERO };
        // I = ρ ∫ (|r|² 1 − r rᵀ) about the COM; voxel self-inertia h²/6 per axis added.
        let c = if v > 0.0 {
            second[s]
                .scale(1.0 / v)
                .add(&M3::outer(com, com).scale(-1.0))
        } else {
            M3::ZERO
        };
        let tr = c.cols[0].x + c.cols[1].y + c.cols[2].z;
        // m (tr(C) 1 − C) plus each voxel's own inertia m h²/6 about every axis.
        let inertia = M3::IDENTITY
            .scale(tr + h * h / 6.0)
            .add(&c.scale(-1.0))
            .scale(m);
        total_m += m;
        total_first += com * m;
        segs.push(SegmentMass {
            segment: *seg,
            volume: v,
            mass: m,
            com,
            inertia,
        });
    }
    MassReport {
        voxel: h,
        voxel_volume: vol.iter().sum(),
        segments: segs,
        mass: total_m,
        com: if total_m > 0.0 {
            total_first / total_m
        } else {
            V3::ZERO
        },
    }
}

/// Every reported measurement, metres / kg / m³.
#[derive(Clone, Debug, Default)]
pub struct Anthro {
    pub stature: f64,
    pub mass: f64,
    pub volume: f64,
    pub crotch_height: f64,
    pub biacromial: f64,
    pub hip_breadth: f64,
    pub acromion_radiale: f64,
    pub radiale_stylion: f64,
    pub chest_circ: f64,
    pub waist_circ: f64,
    pub bideltoid: f64,
    pub body_depth: f64,
    pub foot_length: f64,
    pub hand_length: f64,
    pub eye_height: f64,
    pub shoulder_height: f64,
    pub hip_joint_height: f64,
    pub knee_height: f64,
    /// Shoulder joint → middle fingertip with the arm straight.
    pub arm_reach: f64,
    /// Standing overhead fingertip height with the arm vertical (shoulder girdle at rest).
    pub overhead_reach: f64,
    pub com_height: f64,
    pub bmi: f64,
}

/// Joint positions needed by [`full`], armature space.
pub struct Joints {
    pub gh: [V3; 2],
    pub elbow: [V3; 2],
    pub wrist: [V3; 2],
    pub fingertip: [V3; 2],
    pub hip: [V3; 2],
    pub knee: [V3; 2],
    pub eye: [V3; 2],
    pub chest_z: f64,
}

/// All measurements; `mass` and `com` come from the voxel report.
pub fn full(b: &BodyView, j: &Joints, mass: &MassReport) -> Anthro {
    let c = core(b);
    let lo = c.sole_z;
    let ra = |k: usize| b.pos[b.lm.radiale[k] as usize];
    let st = |k: usize| b.pos[b.lm.stylion[k] as usize];
    let radiale_stylion = 0.5 * ((ra(0) - st(0)).length() + (ra(1) - st(1)).length());
    let chest_circ = hull_perimeter(&slice(b.pos, &b.lm.trunk_tris, j.chest_z));
    // Natural waist: the smallest trunk girth between hip-joint height + 8 cm and the chest.
    let zh = 0.5 * (j.hip[0].z + j.hip[1].z) + 0.08;
    let mut waist = f64::INFINITY;
    let n = 40;
    for s in 0..=n {
        let z = zh + (j.chest_z - 0.05 - zh) * s as f64 / n as f64;
        let p = hull_perimeter(&slice(b.pos, &b.lm.trunk_tris, z));
        if p > 0.0 {
            waist = waist.min(p);
        }
    }
    let extent = |set: &[u32], f: &dyn Fn(V3) -> f64| {
        let mut a = f64::INFINITY;
        let mut z = f64::NEG_INFINITY;
        for &i in set {
            let v = f(b.pos[i as usize]);
            a = a.min(v);
            z = z.max(v);
        }
        if a.is_finite() {
            z - a
        } else {
            0.0
        }
    };
    // Bideltoid: widest point across the deltoids, within 5 cm below to 3 cm above the
    // glenohumeral centres (the rest pose holds the arms away from the body).
    let ghz = 0.5 * (b.lm.gh_centre(b.pos, 0).z + b.lm.gh_centre(b.pos, 1).z);
    let delt: Vec<u32> =
        b.lm.deltoid
            .iter()
            .copied()
            .filter(|&i| {
                let z = b.pos[i as usize].z;
                z > ghz - 0.05 && z < ghz + 0.03
            })
            .collect();
    let bideltoid = extent(&delt, &|p| p.x);
    let mut depth = 0.0f64;
    {
        let mut a = f64::INFINITY;
        let mut z = f64::NEG_INFINITY;
        for t in &b.lm.trunk_tris {
            for &v in t {
                let y = b.pos[v as usize].y;
                a = a.min(y);
                z = z.max(y);
            }
        }
        if a.is_finite() {
            depth = z - a;
        }
    }
    let foot_length = c.foot_length;
    let hand_length = 0.5
        * ((0..2)
            .map(|k| {
                let w = j.wrist[k];
                let ax = (j.fingertip[k] - w).normalize_or(-V3::Z);
                b.lm.hand[k]
                    .iter()
                    .map(|&i| (b.pos[i as usize] - w).dot(ax))
                    .fold(0.0f64, f64::max)
            })
            .sum::<f64>());
    let arm = 0.5
        * (0..2)
            .map(|k| {
                (j.elbow[k] - j.gh[k]).length()
                    + (j.wrist[k] - j.elbow[k]).length()
                    + (j.fingertip[k] - j.wrist[k]).length()
            })
            .sum::<f64>();
    let shoulder_height =
        0.5 * (b.pos[b.lm.acromion[0] as usize].z + b.pos[b.lm.acromion[1] as usize].z) - lo;
    let gh_z = 0.5 * (j.gh[0].z + j.gh[1].z) - lo;
    Anthro {
        stature: c.stature,
        mass: mass.mass,
        volume: c.volume,
        crotch_height: c.crotch_height,
        biacromial: c.biacromial,
        hip_breadth: c.hip_breadth,
        acromion_radiale: c.acromion_radiale,
        radiale_stylion,
        chest_circ,
        waist_circ: if waist.is_finite() { waist } else { 0.0 },
        bideltoid,
        body_depth: depth,
        foot_length,
        hand_length,
        eye_height: 0.5 * (j.eye[0].z + j.eye[1].z) - lo,
        shoulder_height,
        hip_joint_height: 0.5 * (j.hip[0].z + j.hip[1].z) - lo,
        knee_height: 0.5 * (j.knee[0].z + j.knee[1].z) - lo,
        arm_reach: arm,
        overhead_reach: gh_z + arm,
        com_height: mass.com.z - lo,
        bmi: mass.mass / (c.stature * c.stature),
    }
}

/// Accessor for the asset joints by name on morphed positions.
pub fn joint_at(assets: &Assets, pos: &[V3], name: &str) -> V3 {
    match assets.skel.joints.get(name) {
        Some(ids) if !ids.is_empty() => {
            let mut s = V3::ZERO;
            for &i in ids {
                s += pos[i as usize];
            }
            s / ids.len() as f64
        }
        _ => V3::ZERO,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube() -> (Vec<V3>, Vec<[u32; 3]>) {
        let p: Vec<V3> = (0..8)
            .map(|i| V3::new((i & 1) as f64, ((i >> 1) & 1) as f64, ((i >> 2) & 1) as f64))
            .collect();
        let q = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let t = q
            .iter()
            .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
            .collect();
        (p, t)
    }

    #[test]
    fn cube_volume_section_and_girth() {
        let (p, t) = cube();
        assert!((volume(&p, &t) - 1.0).abs() < 1e-12);
        let s = slice(&p, &t, 0.5);
        assert!(!s.is_empty());
        assert!((hull_perimeter(&s) - 4.0).abs() < 1e-9);
        assert!((lung_gas(1.75, 30.0, 1.0) - (2.34 * 1.75 + 0.3 - 1.09) * 1e-3).abs() < 1e-12);
    }
}
