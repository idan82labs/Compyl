//! Layered procedural skin: colour from chromophores, regions, and baked maps.
//!
//! **Optics.** A two-layer model with absorption from cited spectra at three wavelengths
//! (R 650, G 550, B 450 nm):
//! - epidermis, 60 µm, melanin volume fraction `f_mel`:
//!   `μa = f_mel·6.6e11·λ^−3.33 + (1 − f_mel)·μa_base` cm⁻¹ (Jacques 1998, "Skin optics
//!   summary"; Jacques 2013, Phys. Med. Biol. 58 R37) with the bloodless baseline
//!   `μa_base = 0.244 + 85.3·exp(−(λ − 154)/66.2)` cm⁻¹;
//! - dermis, semi-infinite, blood volume fraction `B` at saturation `S`:
//!   `μa = B·(S·μa_HbO2 + (1 − S)·μa_Hb) + (1 − B)·μa_base`, haemoglobin from molar
//!   extinction (Prahl's tabulation) at 150 g/L; reduced scattering
//!   `μs' = 2e5·λ^−1.5 + 2e12·λ^−4` cm⁻¹ (Jacques 1998, Mie + Rayleigh);
//! - diffuse reflectance of the dermis by the dipole formula of Jensen et al. 2001
//!   (`R_d = α'/2·(1 + e^{−4/3·A·√(3(1−α'))})·e^{−√(3(1−α'))}`, η = 1.4, A = 3.25), seen
//!   through the epidermis twice, under a flat 4 % stratum-corneum term:
//!   albedo = `0.04 + 0.96·T_epi²·R_d` (linear). Without that term dark tones come out
//!   orange (b* ≈ 34 against ≈ 13 measured); the one value is calibrated so the seven tones
//!   span the ITA categories, very light (ITA > 55°) to dark (< −30°);
//! - subsurface mean free path per channel `1/σ_tr`, `σ_tr = √(3μa(μa + μs'))` — the
//!   Principled BSDF's subsurface radius.
//!
//! Carotene, bilirubin and the stratum corneum's own scattering are left out [estimated].
//!
//! **Regions** (per quad, from the rig and landmarks): face, cheeks, nose, lips, palms, soles,
//! nails, elbows and knees (extensor side), lid margins (wet line) and the rest. Each scales
//! melanin and blood and sets roughness: volar skin carries a fraction of the dorsal melanin
//! (palms and soles ×0.3), lips and cheeks more blood, nails a keratin plate over a pink bed.
//!
//! **Maps** (UV space, square, size stated by the caller): albedo with low-frequency
//! mottling (±6 % melanin at 2–4 cm, ±10 % blood at 1 cm), roughness, and a height map for
//! bump with pores (cellular noise; 0.7 mm spacing on the face, 1.2 mm elsewhere) and
//! micro-relief lines; texels outside the islands are filled by dilation.

use crate::features::Look;
use crate::figure::Figure;
use crate::math::V3;
use crate::rng::Rng;
use crate::segments::Segment;

/// Named tones → epidermal melanin volume fraction (Jacques 1998: light 1.3–6.3 %,
/// moderately pigmented 11–16 %, dark 18–43 %).
pub const TONES: [(&str, f64); 7] = [
    ("very_light", 0.02),
    ("light", 0.045),
    ("medium", 0.09),
    ("olive", 0.13),
    ("brown", 0.19),
    ("dark", 0.28),
    ("very_dark", 0.40),
];

/// Melanin fraction from a tone word or a number.
pub fn melanin_of(w: &str) -> Option<f64> {
    if let Some(t) = TONES.iter().find(|t| t.0 == w) {
        return Some(t.1);
    }
    w.parse::<f64>().ok().filter(|x| (0.01..=0.45).contains(x))
}

const LAMBDA: [f64; 3] = [650.0, 550.0, 450.0];
/// Diffuse reflectance of the stratum corneum (wavelength-flat), on top of the BSDF's
/// specular: one value, 0.04, chosen so the seven tones span the ITA skin-colour categories
/// (Chardon et al. 1991; Del Bino & Bernerd 2013) — see `ita` and its test [calibrated].
const STRATUM: f64 = 0.04;
/// Molar extinction, cm⁻¹/M (Prahl): oxy- and deoxyhaemoglobin at 650, 550, 450 nm.
const EPS_HBO2: [f64; 3] = [368.0, 43016.0, 62816.0];
const EPS_HB: [f64; 3] = [3750.12, 53412.0, 103292.0];

fn base(l: f64) -> f64 {
    0.244 + 85.3 * (-(l - 154.0) / 66.2).exp()
}

/// Chromophores of one skin site.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Chromo {
    pub melanin: f64,
    pub blood: f64,
    pub saturation: f64,
}

/// (albedo linear RGB, subsurface mean free path per channel in metres).
pub fn reflectance(c: Chromo) -> ([f64; 3], [f64; 3]) {
    let mut alb = [0.0; 3];
    let mut mfp = [0.0; 3];
    let a_coef = 3.25;
    for k in 0..3 {
        let l = LAMBDA[k];
        let mel = 6.6e11 * l.powf(-3.33);
        let mu_epi = c.melanin * mel + (1.0 - c.melanin) * base(l);
        let t = (-mu_epi * 0.006).exp();
        let hb = 2.303 * 150.0 / 64_500.0;
        let blood = c.saturation * EPS_HBO2[k] * hb + (1.0 - c.saturation) * EPS_HB[k] * hb;
        let mu_a = c.blood * blood + (1.0 - c.blood) * base(l);
        let mu_s = 2e5 * l.powf(-1.5) + 2e12 * l.powf(-4.0);
        let ap = mu_s / (mu_s + mu_a);
        let s3 = (3.0 * (1.0 - ap)).sqrt();
        let rd = ap / 2.0 * (1.0 + (-4.0 / 3.0 * a_coef * s3).exp()) * (-s3).exp();
        alb[k] = STRATUM + (1.0 - STRATUM) * t * t * rd;
        let tr = (3.0 * mu_a * (mu_a + mu_s)).sqrt();
        mfp[k] = 0.01 / tr;
    }
    (alb, mfp)
}

/// CIELAB (D65) of a linear-sRGB reflectance.
pub fn lab(rgb: [f64; 3]) -> [f64; 3] {
    let [r, g, b] = rgb;
    let x = (0.4124 * r + 0.3576 * g + 0.1805 * b) / 0.950_47;
    let y = 0.2126 * r + 0.7152 * g + 0.0722 * b;
    let z = (0.0193 * r + 0.1192 * g + 0.9505 * b) / 1.088_83;
    let f = |t: f64| {
        if t > 0.008_856 {
            t.cbrt()
        } else {
            7.787 * t + 16.0 / 116.0
        }
    };
    [
        116.0 * f(y) - 16.0,
        500.0 * (f(x) - f(y)),
        200.0 * (f(y) - f(z)),
    ]
}

/// Individual typology angle, degrees: `atan((L* − 50)/b*)` (Chardon et al. 1991).
pub fn ita(rgb: [f64; 3]) -> f64 {
    let [l, _, b] = lab(rgb);
    (l - 50.0).atan2(b).to_degrees()
}

pub fn lin_to_srgb(c: f64) -> f64 {
    let c = c.clamp(0.0, 1.0);
    if c <= 0.003_130_8 {
        12.92 * c
    } else {
        1.055 * c.powf(1.0 / 2.4) - 0.055
    }
}

/// Skin regions, in material order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Region {
    Body,
    Face,
    Cheeks,
    Nose,
    Lips,
    Palms,
    Soles,
    Nails,
    Elbows,
    Knees,
    WetLine,
    Scalp,
}

impl Region {
    pub const ALL: [Region; 12] = [
        Region::Body,
        Region::Face,
        Region::Cheeks,
        Region::Nose,
        Region::Lips,
        Region::Palms,
        Region::Soles,
        Region::Nails,
        Region::Elbows,
        Region::Knees,
        Region::WetLine,
        Region::Scalp,
    ];
    pub fn word(self) -> &'static str {
        match self {
            Region::Body => "skin",
            Region::Face => "skin_face",
            Region::Cheeks => "skin_cheeks",
            Region::Nose => "skin_nose",
            Region::Lips => "lips",
            Region::Palms => "skin_palms",
            Region::Soles => "skin_soles",
            Region::Nails => "nails",
            Region::Elbows => "skin_elbows",
            Region::Knees => "skin_knees",
            Region::WetLine => "wet_line",
            Region::Scalp => "scalp",
        }
    }
    /// (melanin ×, blood ×, roughness).
    fn modifiers(self) -> (f64, f64, f64) {
        match self {
            Region::Body => (1.0, 1.0, 0.58),
            Region::Face => (1.0, 1.15, 0.52),
            Region::Cheeks => (1.0, 1.7, 0.52),
            Region::Nose => (1.0, 1.5, 0.46),
            Region::Lips => (0.85, 3.5, 0.36),
            Region::Palms => (0.3, 1.3, 0.55),
            Region::Soles => (0.3, 1.1, 0.6),
            Region::Nails => (0.15, 2.0, 0.18),
            Region::Elbows => (1.25, 0.9, 0.58),
            Region::Knees => (1.2, 0.9, 0.56),
            Region::WetLine => (0.5, 2.0, 0.08),
            Region::Scalp => (1.0, 1.0, 0.6),
        }
    }
}

/// Skin parameters of a figure.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SkinSpec {
    pub melanin: f64,
    pub blood: f64,
    pub saturation: f64,
    pub seed: u64,
}

impl SkinSpec {
    /// From the statement (`skin=` word or fraction), else sampled log-uniformly over
    /// 2–40 % melanin by the seed (a spread, not a demographic model).
    pub fn of(f: &Figure) -> SkinSpec {
        let mel = f
            .spec
            .skin
            .as_deref()
            .and_then(melanin_of)
            .unwrap_or_else(|| {
                let mut r = Rng::stream(f.spec.seed, 17);
                (0.02f64.ln() + r.uniform() * (0.40f64.ln() - 0.02f64.ln())).exp()
            });
        let mut r = Rng::stream(f.spec.seed, 19);
        SkinSpec {
            melanin: mel,
            blood: 0.005 + 0.004 * r.uniform(),
            saturation: 0.75,
            seed: f.spec.seed,
        }
    }
    pub fn chromo(&self, r: Region) -> Chromo {
        let (m, b, _) = r.modifiers();
        Chromo {
            melanin: (self.melanin * m).min(0.5),
            blood: (self.blood * b).min(0.2),
            saturation: self.saturation,
        }
    }
    /// One material per region; the scalp is tinted 60 % toward the hair colour.
    pub fn looks_with_hair(&self, hair_srgb: [f64; 3]) -> Vec<Look> {
        let mut l = self.looks();
        if let Some(sc) = l.iter_mut().find(|x| x.name == "scalp") {
            for (c, h) in sc.srgb.iter_mut().zip(hair_srgb) {
                *c = 0.4 * *c + 0.6 * h;
            }
        }
        l
    }

    /// One material per region.
    pub fn looks(&self) -> Vec<Look> {
        Region::ALL
            .iter()
            .map(|&r| {
                let (alb, mfp) = reflectance(self.chromo(r));
                let mut srgb = alb.map(lin_to_srgb);
                if r == Region::Nails {
                    // Keratin plate over the bed: 35 % whitish, translucent.
                    srgb = srgb.map(|c| 0.65 * c + 0.35 * 0.92);
                }
                Look {
                    subsurface: if r == Region::Nails { 0.3 } else { 1.0 },
                    subsurface_radius: mfp,
                    ..Look::plain(r.word(), srgb, r.modifiers().2)
                }
            })
            .collect()
    }
}

/// Region of every body quad (`scalp`: quads under the hair, from `hair::scalp_quads`).
pub fn regions(f: &Figure, wet: &[bool], scalp: &[bool]) -> Vec<Region> {
    let sk = &f.skeleton;
    let head = |n: &str| sk.bone(n).map(|b| b.head).unwrap_or(V3::ZERO);
    let tail = |n: &str| sk.bone(n).map(|b| b.tail).unwrap_or(V3::ZERO);
    let n = crate::skin::normals(&f.positions, &f.tris());
    let dominant = |v: usize| {
        f.weights
            .of(v)
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .map(|x| x.0)
            .unwrap_or(0)
    };
    // Landmarks.
    let eye_l = head("eye.L");
    let eye_r = head("eye.R");
    let eye_z = 0.5 * (eye_l.z + eye_r.z);
    // Lips from their skin landmarks: the vertices most weighted to the upper-lip (oris05)
    // and lower-lip (oris01) bones, and the mouth corners (levator05).
    let top_vertex = |name: &str| -> Option<V3> {
        let b = sk.index(name)?;
        (0..f.positions.len())
            .filter_map(|v| f.weights.of(v).find(|x| x.0 == b).map(|x| (v, x.1)))
            .max_by(|a, c| a.1.total_cmp(&c.1).then(c.0.cmp(&a.0)))
            .map(|x| f.positions[x.0])
    };
    let up = top_vertex("oris05").unwrap_or(head("oris05"));
    let low = top_vertex("oris01").unwrap_or(head("oris01"));
    let mouth = (up + low) * 0.5;
    let corner = top_vertex("levator05.L")
        .map(|c| c.x.abs() + 0.002)
        .unwrap_or(0.024)
        .clamp(0.018, 0.035);
    let lip_h = (up.z - low.z).abs() * 0.5 + 0.005;
    let face_front = 0.5 * (eye_l.y + eye_r.y) + 0.035;
    // Palm normals per hand (pointing out of the palm).
    let palm = |s: &str, sign: f64| {
        let fd =
            (head(&format!("finger3-1.{s}")) - head(&format!("wrist.{s}"))).normalize_or(-V3::Z);
        let across = head(&format!("finger2-1.{s}")) - head(&format!("finger5-1.{s}"));
        fd.cross(across).normalize_or(V3::X) * sign
    };
    let palm_l = palm("L", 1.0);
    let palm_r = palm("R", -1.0);
    let distal: Vec<usize> = sk
        .bones
        .iter()
        .enumerate()
        .filter(|(_, b)| {
            let nm = b.name.as_str();
            (nm.starts_with("finger") && nm.contains("-3."))
                || nm.starts_with("toe1-2.")
                || (nm.starts_with("toe") && nm.contains("-3."))
        })
        .map(|(i, _)| i)
        .collect();
    let elbows = [head("lowerarm01.L"), head("lowerarm01.R")];
    let knees = [head("lowerleg01.L"), head("lowerleg01.R")];
    f.quads
        .iter()
        .enumerate()
        .map(|(qi, q)| {
            let c = q.iter().fold(V3::ZERO, |s, &v| s + f.positions[v as usize]) / 4.0;
            let nq = q
                .iter()
                .fold(V3::ZERO, |s, &v| s + n[v as usize])
                .normalize_or(V3::Z);
            if q.iter().filter(|&&v| wet[v as usize]).count() >= 3 {
                return Region::WetLine;
            }
            if scalp.get(qi).copied().unwrap_or(false) {
                return Region::Scalp;
            }
            let b = dominant(q[0] as usize);
            let seg = sk.bones[b].segment;
            match seg {
                Segment::HeadNeck => {
                    if c.y > face_front || c.z < mouth.z - 0.05 {
                        return Region::Body;
                    }
                    let dx = c.x / corner;
                    let dz = (c.z - mouth.z) / lip_h;
                    if dx * dx + dz * dz <= 1.0 && c.y < mouth.y + 0.012 {
                        return Region::Lips;
                    }
                    if c.x.abs() < 0.018
                        && c.z > mouth.z + 0.012
                        && c.z < eye_z - 0.005
                        && nq.y < -0.2
                    {
                        return Region::Nose;
                    }
                    if (0.025..0.065).contains(&c.x.abs())
                        && c.z > mouth.z + 0.005
                        && c.z < eye_z - 0.018
                        && nq.y < -0.3
                    {
                        return Region::Cheeks;
                    }
                    if c.z > mouth.z - 0.05 && c.z < eye_z + 0.06 {
                        return Region::Face;
                    }
                    Region::Body
                }
                Segment::HandL | Segment::HandR => {
                    let pn = if seg == Segment::HandL {
                        palm_l
                    } else {
                        palm_r
                    };
                    if distal.contains(&b) {
                        let bn = &sk.bones[b];
                        let ax = bn.tail - bn.head;
                        let t = (c - bn.head).dot(ax) / ax.length_sq().max(1e-12);
                        if t > 0.3 && nq.dot(-pn) > 0.5 {
                            return Region::Nails;
                        }
                    }
                    if nq.dot(pn) > 0.35 {
                        Region::Palms
                    } else {
                        Region::Body
                    }
                }
                Segment::FootL | Segment::FootR => {
                    if distal.contains(&b) {
                        let bn = &sk.bones[b];
                        let ax = bn.tail - bn.head;
                        let t = (c - bn.head).dot(ax) / ax.length_sq().max(1e-12);
                        if t > 0.25 && nq.z > 0.5 {
                            return Region::Nails;
                        }
                    }
                    if nq.z < -0.6 {
                        Region::Soles
                    } else {
                        Region::Body
                    }
                }
                _ => {
                    if elbows.iter().any(|e| (c - *e).length() < 0.045) && nq.y > 0.4 {
                        return Region::Elbows;
                    }
                    if knees.iter().any(|k| (c - *k).length() < 0.06) && nq.y < -0.4 {
                        return Region::Knees;
                    }
                    let _ = tail;
                    Region::Body
                }
            }
        })
        .collect()
}

/// Baked maps, row-major from the top (v = 1) down.
#[derive(Clone, Debug)]
pub struct Maps {
    pub size: usize,
    /// sRGB, 3 bytes per texel.
    pub albedo: Vec<u8>,
    /// 1 byte per texel.
    pub roughness: Vec<u8>,
    /// Height for bump, 0.5 = skin surface; 1 byte per texel.
    pub height: Vec<u8>,
    /// Texels covered by the UV islands (before dilation).
    pub covered: usize,
}

fn hash(seed: u64, x: i64, y: i64, z: i64) -> u64 {
    let mut h = seed ^ 0x9E37_79B9_7F4A_7C15;
    for v in [x, y, z] {
        h ^= v as u64;
        h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        h ^= h >> 31;
    }
    h
}

fn unit(h: u64) -> f64 {
    (h >> 11) as f64 / (1u64 << 53) as f64
}

/// Smooth value noise in [−1, 1] at `scale` metres.
fn value_noise(seed: u64, p: V3, scale: f64) -> f64 {
    let q = p / scale;
    let (ix, iy, iz) = (q.x.floor(), q.y.floor(), q.z.floor());
    let (fx, fy, fz) = (q.x - ix, q.y - iy, q.z - iz);
    let s = |t: f64| t * t * (3.0 - 2.0 * t);
    let (sx, sy, sz) = (s(fx), s(fy), s(fz));
    let mut acc = 0.0;
    for dz in 0..2 {
        for dy in 0..2 {
            for dx in 0..2 {
                let w = (if dx == 1 { sx } else { 1.0 - sx })
                    * (if dy == 1 { sy } else { 1.0 - sy })
                    * (if dz == 1 { sz } else { 1.0 - sz });
                let h = hash(seed, ix as i64 + dx, iy as i64 + dy, iz as i64 + dz);
                acc += w * (2.0 * unit(h) - 1.0);
            }
        }
    }
    acc
}

/// Distance to the nearest pore centre (one jittered centre per cell), in cells.
fn cellular(seed: u64, p: V3, cell: f64) -> f64 {
    let q = p / cell;
    let (ix, iy, iz) = (q.x.floor() as i64, q.y.floor() as i64, q.z.floor() as i64);
    let mut best = f64::INFINITY;
    for dz in -1..=1 {
        for dy in -1..=1 {
            for dx in -1..=1 {
                let h = hash(seed ^ 0x5151, ix + dx, iy + dy, iz + dz);
                let c = V3::new(
                    (ix + dx) as f64 + unit(h),
                    (iy + dy) as f64 + unit(h.rotate_left(21)),
                    (iz + dz) as f64 + unit(h.rotate_left(42)),
                );
                best = best.min((c - q).length());
            }
        }
    }
    best
}

/// Bake albedo, roughness and height maps of `size`² texels.
pub fn bake(f: &Figure, s: &SkinSpec, region: &[Region], size: usize) -> Maps {
    let looks: Vec<([f64; 3], f64)> = Region::ALL
        .iter()
        .map(|&r| (reflectance(s.chromo(r)).0, r.modifiers().2))
        .collect();
    let mut alb = vec![[0.0f64; 3]; size * size];
    let mut rough = vec![0.0f64; size * size];
    let mut height = vec![0.5f64; size * size];
    let mut done = vec![false; size * size];
    let seed = s.seed;
    for (qi, q) in f.quads.iter().enumerate() {
        let r = region[qi];
        let ri = Region::ALL.iter().position(|x| *x == r).unwrap_or(0);
        let uvq = f.quad_uv[qi];
        for tri in [[0usize, 1, 2], [0, 2, 3]] {
            let uv: Vec<[f64; 2]> = tri.iter().map(|&k| f.uvs[uvq[k] as usize]).collect();
            let p: Vec<V3> = tri.iter().map(|&k| f.positions[q[k] as usize]).collect();
            let px: Vec<[f64; 2]> = uv
                .iter()
                .map(|t| [t[0] * size as f64, (1.0 - t[1]) * size as f64])
                .collect();
            let x0 = px
                .iter()
                .map(|a| a[0])
                .fold(f64::MAX, f64::min)
                .floor()
                .max(0.0) as usize;
            let x1 =
                (px.iter().map(|a| a[0]).fold(f64::MIN, f64::max).ceil() as usize).min(size - 1);
            let y0 = px
                .iter()
                .map(|a| a[1])
                .fold(f64::MAX, f64::min)
                .floor()
                .max(0.0) as usize;
            let y1 =
                (px.iter().map(|a| a[1]).fold(f64::MIN, f64::max).ceil() as usize).min(size - 1);
            let den = (px[1][1] - px[2][1]) * (px[0][0] - px[2][0])
                + (px[2][0] - px[1][0]) * (px[0][1] - px[2][1]);
            if den.abs() < 1e-12 {
                continue;
            }
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let (cx, cy) = (x as f64 + 0.5, y as f64 + 0.5);
                    let a = ((px[1][1] - px[2][1]) * (cx - px[2][0])
                        + (px[2][0] - px[1][0]) * (cy - px[2][1]))
                        / den;
                    let b = ((px[2][1] - px[0][1]) * (cx - px[2][0])
                        + (px[0][0] - px[2][0]) * (cy - px[2][1]))
                        / den;
                    let c = 1.0 - a - b;
                    if a < -1e-9 || b < -1e-9 || c < -1e-9 {
                        continue;
                    }
                    let i = y * size + x;
                    let pt = p[0] * a + p[1] * b + p[2] * c;
                    // Mottling: melanin and blood vary slowly over the skin.
                    let dm = 0.06 * value_noise(seed, pt, 0.03)
                        + 0.03 * value_noise(seed ^ 7, pt, 0.012);
                    let db = 0.10 * value_noise(seed ^ 3, pt, 0.01);
                    let base = looks[ri].0;
                    let mel_dark = [0.92, 0.85, 0.75];
                    let mut col = [0.0; 3];
                    for k in 0..3 {
                        // Linearised response to the melanin / blood change.
                        let m = 1.0 - dm * (1.0 - mel_dark[k]) * 4.0;
                        let bl = if k == 0 { 1.0 } else { 1.0 - db * 0.5 };
                        col[k] = base[k] * m * bl;
                    }
                    alb[i] = col;
                    // Pores: pits at cell centres; finer on the face.
                    let cell = match r {
                        Region::Face | Region::Cheeks | Region::Nose => 0.0007,
                        Region::Lips | Region::Nails | Region::WetLine => 0.0,
                        _ => 0.0012,
                    };
                    let mut h = 0.5;
                    if cell > 0.0 {
                        let d = cellular(seed, pt, cell);
                        h -= 0.35 * (1.0 - (d / 0.22).min(1.0)).powi(2);
                        // Micro-relief: fine ridges.
                        h += 0.08 * value_noise(seed ^ 11, pt, cell * 2.5);
                    }
                    height[i] = h.clamp(0.0, 1.0);
                    rough[i] =
                        (looks[ri].1 + 0.04 * value_noise(seed ^ 5, pt, 0.02)).clamp(0.05, 1.0);
                    done[i] = true;
                }
            }
        }
    }
    let covered = done.iter().filter(|d| **d).count();
    // Dilate 4 texels so filtering across island edges does not pick up the background.
    for _ in 0..4 {
        let prev = done.clone();
        for y in 0..size {
            for x in 0..size {
                let i = y * size + x;
                if prev[i] {
                    continue;
                }
                let mut n = 0.0;
                let (mut a, mut r, mut h) = ([0.0; 3], 0.0, 0.0);
                for (dx, dy) in [(-1i64, 0i64), (1, 0), (0, -1), (0, 1)] {
                    let (nx, ny) = (x as i64 + dx, y as i64 + dy);
                    if nx < 0 || ny < 0 || nx >= size as i64 || ny >= size as i64 {
                        continue;
                    }
                    let j = ny as usize * size + nx as usize;
                    if prev[j] {
                        n += 1.0;
                        for k in 0..3 {
                            a[k] += alb[j][k];
                        }
                        r += rough[j];
                        h += height[j];
                    }
                }
                if n > 0.0 {
                    alb[i] = a.map(|c| c / n);
                    rough[i] = r / n;
                    height[i] = h / n;
                    done[i] = true;
                }
            }
        }
    }
    let q8 = |x: f64| (x.clamp(0.0, 1.0) * 255.0).round() as u8;
    Maps {
        size,
        albedo: alb
            .iter()
            .flat_map(|c| c.map(|x| q8(lin_to_srgb(x))))
            .collect(),
        roughness: rough.iter().map(|&x| q8(x)).collect(),
        height: height.iter().map(|&x| q8(x)).collect(),
        covered,
    }
}

/// A PNG (8-bit, gray or RGB) with stored (uncompressed) deflate blocks.
pub fn png(w: usize, h: usize, channels: usize, data: &[u8]) -> Vec<u8> {
    fn crc(bytes: &[u8]) -> u32 {
        let mut c = 0xFFFF_FFFFu32;
        for &b in bytes {
            c ^= b as u32;
            for _ in 0..8 {
                c = if c & 1 != 0 {
                    0xEDB8_8320 ^ (c >> 1)
                } else {
                    c >> 1
                };
            }
        }
        !c
    }
    fn chunk(out: &mut Vec<u8>, kind: &[u8], body: &[u8]) {
        out.extend((body.len() as u32).to_be_bytes());
        let mut c = kind.to_vec();
        c.extend_from_slice(body);
        out.extend_from_slice(&c);
        out.extend(crc(&c).to_be_bytes());
    }
    let mut raw = Vec::with_capacity(h * (w * channels + 1));
    for y in 0..h {
        raw.push(0);
        raw.extend_from_slice(&data[y * w * channels..(y + 1) * w * channels]);
    }
    let mut z = vec![0x78, 0x01];
    let mut chunks = raw.chunks(65_535).peekable();
    while let Some(c) = chunks.next() {
        z.push(if chunks.peek().is_none() { 1 } else { 0 });
        z.extend((c.len() as u16).to_le_bytes());
        z.extend((!(c.len() as u16)).to_le_bytes());
        z.extend_from_slice(c);
    }
    let (mut a, mut b) = (1u32, 0u32);
    for &x in &raw {
        a = (a + x as u32) % 65_521;
        b = (b + a) % 65_521;
    }
    z.extend(((b << 16) | a).to_be_bytes());
    let mut out = vec![0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];
    let mut ihdr = Vec::new();
    ihdr.extend((w as u32).to_be_bytes());
    ihdr.extend((h as u32).to_be_bytes());
    ihdr.extend([8, if channels == 3 { 2 } else { 0 }, 0, 0, 0]);
    chunk(&mut out, b"IHDR", &ihdr);
    chunk(&mut out, b"IDAT", &z);
    chunk(&mut out, b"IEND", &[]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn darker_with_melanin_redder_with_blood() {
        let c = |m, b| {
            reflectance(Chromo {
                melanin: m,
                blood: b,
                saturation: 0.75,
            })
            .0
        };
        let light = c(0.02, 0.007);
        let dark = c(0.4, 0.007);
        for k in 0..3 {
            assert!(
                dark[k] < light[k] * 0.6,
                "channel {k}: {dark:?} vs {light:?}"
            );
        }
        // Red reflects most in every tone; blood lowers green more than red.
        assert!(light[0] > light[1] && light[1] > light[2] * 0.9);
        let flushed = c(0.02, 0.03);
        assert!(flushed[1] / light[1] < flushed[0] / light[0]);
        // Light skin albedo in the measured range (red 0.4–0.7, blue 0.15–0.45).
        assert!(
            (0.4..0.7).contains(&light[0]) && (0.1..0.45).contains(&light[2]),
            "{light:?}"
        );
    }

    #[test]
    fn tones_span_the_ita_categories() {
        let c = |m: f64| {
            reflectance(Chromo {
                melanin: m,
                blood: 0.007,
                saturation: 0.75,
            })
            .0
        };
        let itas: Vec<f64> = TONES.iter().map(|t| ita(c(t.1))).collect();
        // Monotone from very light (> 55°) to dark (< −30°); L* of the darkest 30–45.
        assert!(itas.windows(2).all(|w| w[1] < w[0]), "{itas:?}");
        assert!(itas[0] > 55.0 && itas[6] < -30.0, "{itas:?}");
        let l = lab(c(0.40))[0];
        assert!((30.0..45.0).contains(&l), "L* {l}");
    }

    #[test]
    fn png_header_and_crc() {
        let p = png(2, 1, 3, &[255, 0, 0, 0, 255, 0]);
        assert_eq!(&p[1..4], b"PNG");
        assert_eq!(&p[12..16], b"IHDR");
        // IEND chunk CRC is fixed.
        assert_eq!(&p[p.len() - 4..], &[0xAE, 0x42, 0x60, 0x82]);
    }
}
