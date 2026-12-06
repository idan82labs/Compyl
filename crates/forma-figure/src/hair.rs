//! Hair, beards, brows and lashes generated on the figure's own head (the asset family's hair
//! library was not reachable).
//!
//! Roots are sampled (seeded, area-weighted) on the scalp — the head skin above a hairline
//! given in head-centred elevation by azimuth, with a recession parameter and an ear notch.
//! Each root grows a guide strand: out along the skin normal, combed away from a parting,
//! bent by gravity with a stiffness, curled as a helix, and kept outside the body (head,
//! shoulders, back) by projection onto the skin plus a layer offset that gives volume. Tied
//! styles first gather every strand to a tie point, then hang (ponytail) or coil (bun).
//!
//! Colour follows the melanin model of Chiang et al. 2016 ("A Practical and Controllable Hair
//! and Fur Model for Production Path Tracing", used by Cycles' Principled Hair BSDF):
//! eumelanin and pheomelanin concentrations give an absorption coefficient
//! `σ = e·(0.419, 0.697, 1.37) + p·(0.187, 0.4, 1.05)`; the exchange file carries melanin
//! and redness for Blender, and the engine's renderer (no hair shader yet) gets a base colour
//! `exp(−2σ)` [estimated].
//!
//! Strands render in the engine as ribbons (clumps of hair, 0.9 mm at the root tapering to
//! 0.3 mm) and export to Blender as curves.

use crate::bvh::Bvh;
use crate::figure::Figure;
use crate::math::V3;
use crate::rng::Rng;
use crate::segments::Segment;
use crate::{FigError, Result};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Style {
    Bald,
    Buzz,
    Short,
    ShortCurly,
    Medium,
    Bob,
    Long,
    LongCurly,
    Afro,
    Ponytail,
    Bun,
}

impl Style {
    pub const ALL: [Style; 11] = [
        Style::Bald,
        Style::Buzz,
        Style::Short,
        Style::ShortCurly,
        Style::Medium,
        Style::Bob,
        Style::Long,
        Style::LongCurly,
        Style::Afro,
        Style::Ponytail,
        Style::Bun,
    ];
    pub fn word(self) -> &'static str {
        match self {
            Style::Bald => "bald",
            Style::Buzz => "buzz",
            Style::Short => "short",
            Style::ShortCurly => "short_curly",
            Style::Medium => "medium",
            Style::Bob => "bob",
            Style::Long => "long",
            Style::LongCurly => "long_curly",
            Style::Afro => "afro",
            Style::Ponytail => "ponytail",
            Style::Bun => "bun",
        }
    }
    pub fn parse(w: &str) -> Option<Style> {
        Style::ALL.iter().copied().find(|s| s.word() == w)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Beard {
    None,
    Stubble,
    Short,
    Full,
}

impl Beard {
    pub fn word(self) -> &'static str {
        match self {
            Beard::None => "none",
            Beard::Stubble => "stubble",
            Beard::Short => "short",
            Beard::Full => "full",
        }
    }
    pub fn parse(w: &str) -> Option<Beard> {
        [Beard::None, Beard::Stubble, Beard::Short, Beard::Full]
            .into_iter()
            .find(|b| b.word() == w)
    }
}

/// Hair parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct HairSpec {
    pub style: Style,
    pub beard: Beard,
    /// Eumelanin + pheomelanin amount, 0 (white) … 1 (black).
    pub melanin: f64,
    /// Share of pheomelanin, 0 … 1 (red).
    pub redness: f64,
    /// Scales the style's length.
    pub length: f64,
    /// Hairline recession, degrees of elevation added at the front.
    pub recession: f64,
    /// Parting azimuth, degrees (0 = centre, + = to the figure's left).
    pub parting: f64,
    pub seed: u64,
}

impl HairSpec {
    pub fn new(style: Style, seed: u64) -> HairSpec {
        HairSpec {
            style,
            beard: Beard::None,
            melanin: 0.75,
            redness: 0.15,
            length: 1.0,
            recession: 0.0,
            parting: 25.0,
            seed,
        }
    }
    /// From the statement's `hair=` words (style, beard as `<kind>_beard`, colour, `length=`
    /// is not a word: use `long`/`short` styles), with defaults chosen from sex, age and seed:
    /// a style from the sex's common set, a colour from a dark-weighted mix, greying from
    /// 35 y and frontal recession for men from 25 y [estimated].
    /// Separators: space, comma or `+` (`hair=long_curly+auburn`).
    pub fn from_words(words: Option<&str>, male: bool, age: f64, seed: u64) -> Result<HairSpec> {
        let mut rng = Rng::stream(seed, 11);
        let pick = |r: f64, xs: &[Style]| xs[((r * xs.len() as f64) as usize).min(xs.len() - 1)];
        let style = if male {
            pick(
                rng.uniform(),
                &[
                    Style::Short,
                    Style::Short,
                    Style::Buzz,
                    Style::ShortCurly,
                    Style::Medium,
                ],
            )
        } else {
            pick(
                rng.uniform(),
                &[
                    Style::Long,
                    Style::Bob,
                    Style::Medium,
                    Style::Ponytail,
                    Style::LongCurly,
                    Style::Bun,
                ],
            )
        };
        let mut h = HairSpec::new(style, seed);
        let c = rng.uniform();
        let (m, r) = match c {
            x if x < 0.35 => (0.88, 0.08),
            x if x < 0.65 => (0.78, 0.14),
            x if x < 0.82 => (0.62, 0.2),
            x if x < 0.94 => (0.38, 0.25),
            _ => (0.6, 0.7),
        };
        h.melanin = m;
        h.redness = r;
        let grey = ((age - 35.0) / 40.0).clamp(0.0, 0.85);
        h.melanin *= 1.0 - grey;
        h.redness *= 1.0 - grey;
        if male {
            h.recession = ((age - 25.0) * 0.3).clamp(0.0, 14.0) * rng.uniform();
        }
        h.parting = if rng.uniform() < 0.5 { 25.0 } else { -25.0 };
        if let Some(w) = words {
            for t in w
                .split([' ', ',', '+'])
                .map(str::trim)
                .filter(|t| !t.is_empty())
            {
                if let Some(st) = Style::parse(t) {
                    h.style = st;
                } else if let Some(b) = t.strip_suffix("_beard").and_then(Beard::parse) {
                    h.beard = b;
                } else if t == "stubble" {
                    h.beard = Beard::Stubble;
                } else if let Some((m, r)) = HairSpec::colour(t) {
                    h.melanin = m;
                    h.redness = r;
                } else {
                    return Err(FigError::Spec(format!(
                        "unknown hair word '{t}'; styles: {}; beards: stubble short_beard full_beard; colours: black dark_brown brown light_brown blonde platinum red auburn grey white",
                        Style::ALL.map(|s| s.word()).join(" ")
                    )));
                }
            }
        }
        Ok(h)
    }

    /// The hair a figure's statement asks for (or its defaults).
    pub fn of(f: &Figure) -> Result<HairSpec> {
        HairSpec::from_words(
            f.spec.hair.as_deref(),
            f.spec.sex == crate::spec::Sex::Male,
            f.targets.age,
            f.spec.seed,
        )
    }

    /// Named colours → (melanin, redness).
    pub fn colour(word: &str) -> Option<(f64, f64)> {
        Some(match word {
            "black" => (0.95, 0.05),
            "dark_brown" => (0.82, 0.12),
            "brown" => (0.65, 0.2),
            "light_brown" => (0.48, 0.25),
            "blonde" => (0.28, 0.25),
            "platinum" => (0.1, 0.1),
            "red" => (0.5, 0.92),
            "auburn" => (0.66, 0.62),
            "grey" => (0.18, 0.02),
            "white" => (0.03, 0.0),
            _ => return None,
        })
    }
    /// Absorption coefficient per channel (Chiang et al. 2016 constants), for unit length.
    pub fn sigma(&self) -> [f64; 3] {
        let m = -(1.0 - self.melanin.clamp(0.0, 0.9999)).ln();
        let e = m * (1.0 - self.redness);
        let p = m * self.redness;
        [
            e * 0.419 + p * 0.187,
            e * 0.697 + p * 0.4,
            e * 1.37 + p * 1.05,
        ]
    }
    /// Base colour for renderers without a hair shader [estimated], display sRGB.
    pub fn srgb(&self) -> [f64; 3] {
        let s = self.sigma();
        let lin = s.map(|x| (-2.0 * x).exp() * 0.85);
        lin.map(|c| {
            if c <= 0.003_130_8 {
                12.92 * c
            } else {
                1.055 * c.powf(1.0 / 2.4) - 0.055
            }
        })
    }
}

/// Generated hair: polylines (guide strands, clumps of hair) by group.
#[derive(Clone, Debug, Default)]
pub struct Hair {
    pub strands: Vec<Vec<V3>>,
    /// Group of each strand: 0 scalp, 1 beard, 2 brows, 3 lashes.
    pub group: Vec<u8>,
    pub root_radius: f64,
    pub tip_radius: f64,
}

struct Head {
    centre: V3,
    eye: [V3; 2],
    top: f64,
    chin: f64,
    /// Head skin triangles and vertices.
    tris: Vec<[u32; 3]>,
}

fn head_of(f: &Figure) -> Head {
    let seg: Vec<Segment> = (0..f.positions.len())
        .map(|v| {
            f.weights
                .of(v)
                .next()
                .map(|(b, _)| f.skeleton.bones[b].segment)
                .unwrap_or(Segment::Trunk)
        })
        .collect();
    let eye = |s: &str| {
        f.skeleton
            .bone(&format!("eye.{s}"))
            .map(|b| b.head)
            .unwrap_or(V3::ZERO)
    };
    let e = [eye("L"), eye("R")];
    let eye_z = 0.5 * (e[0].z + e[1].z);
    let headv: Vec<usize> = (0..f.positions.len())
        .filter(|&v| seg[v] == Segment::HeadNeck)
        .collect();
    let top = headv
        .iter()
        .map(|&v| f.positions[v].z)
        .fold(f64::NEG_INFINITY, f64::max);
    let upper: Vec<V3> = headv
        .iter()
        .map(|&v| f.positions[v])
        .filter(|p| p.z > eye_z - 0.03)
        .collect();
    let mut centre = upper.iter().fold(V3::ZERO, |s, p| s + *p) / upper.len().max(1) as f64;
    centre.x = 0.0;
    let jaw = f
        .skeleton
        .bone("jaw")
        .map(|b| b.tail.z)
        .unwrap_or(eye_z - 0.1);
    let tris = f
        .tris()
        .into_iter()
        .filter(|t| t.iter().all(|&v| seg[v as usize] == Segment::HeadNeck))
        .collect();
    Head {
        centre,
        eye: e,
        top,
        chin: jaw,
        tris,
    }
}

/// The region in front of the face, below the brows, that scalp hair must not enter.
struct FaceBox {
    front_y: f64,
    brow_z: f64,
    chin_z: f64,
    half_w: f64,
}

impl FaceBox {
    fn of(h: &Head) -> FaceBox {
        let eye_z = 0.5 * (h.eye[0].z + h.eye[1].z);
        FaceBox {
            front_y: h.centre.y - 0.03,
            brow_z: eye_z + 0.022,
            chin_z: h.chin - 0.04,
            half_w: (h.eye[0].x - h.eye[1].x).abs() * 0.5 + 0.035,
        }
    }
    fn contains(&self, p: V3) -> bool {
        p.y < self.front_y && p.z < self.brow_z && p.z > self.chin_z && p.x.abs() < self.half_w
    }
}

/// Elevation (deg) and azimuth (deg, 0 = front, + = left) of a point about the head centre.
fn angles(h: &Head, p: V3) -> (f64, f64) {
    let d = p - h.centre;
    let horiz = (d.x * d.x + d.y * d.y).sqrt();
    (d.z.atan2(horiz).to_degrees(), d.x.atan2(-d.y).to_degrees())
}

/// Minimum elevation of the scalp at an azimuth (the hairline).
fn hairline(az: f64, recession: f64) -> f64 {
    let a = az.abs().min(180.0) / 180.0;
    let front = 22.0 + recession;
    let back = -28.0;
    let smooth = a * a * (3.0 - 2.0 * a);
    let mut e = front + (back - front) * smooth;
    // The ear: no hair on and in front of it.
    if (65.0..=115.0).contains(&az.abs()) {
        e = e.max(8.0);
    }
    e
}

fn sample_on(
    pos: &[V3],
    tris: &[[u32; 3]],
    keep: &dyn Fn(V3) -> bool,
    n: usize,
    rng: &mut Rng,
) -> Vec<(V3, V3)> {
    let cand: Vec<(usize, f64)> = tris
        .iter()
        .enumerate()
        .filter_map(|(i, t)| {
            let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
            let cen = (a + b + c) / 3.0;
            keep(cen).then(|| (i, 0.5 * (b - a).cross(c - a).length()))
        })
        .collect();
    let total: f64 = cand.iter().map(|x| x.1).sum();
    if cand.is_empty() || total <= 0.0 {
        return Vec::new();
    }
    let mut cum = Vec::with_capacity(cand.len());
    let mut s = 0.0;
    for c in &cand {
        s += c.1;
        cum.push(s);
    }
    (0..n)
        .map(|k| {
            // Stratified: one sample per equal-area stratum.
            let u = (k as f64 + rng.uniform()) / n as f64 * total;
            let i = cum.partition_point(|&x| x < u).min(cand.len() - 1);
            let t = tris[cand[i].0];
            let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
            let (mut r1, mut r2) = (rng.uniform(), rng.uniform());
            if r1 + r2 > 1.0 {
                r1 = 1.0 - r1;
                r2 = 1.0 - r2;
            }
            let p = a + (b - a) * r1 + (c - a) * r2;
            (p, (b - a).cross(c - a).normalize_or(V3::Z))
        })
        .collect()
}

struct Grow {
    len: f64,
    seg: usize,
    /// Fraction of each step pulled toward gravity, growing along the strand (stiffness).
    gravity: f64,
    curl_r: f64,
    curl_pitch: f64,
    /// Extra clearance above the skin per strand rank (volume).
    lift: f64,
}

/// Move `p` (reached by a step of at most `step` from a point outside the body) out to
/// `want` above the skin. A point farther than `step` from the skin cannot have crossed it,
/// so the inside test runs only near the surface.
fn clear(body: &Bvh, p: V3, n: V3, want: f64, step: f64) -> V3 {
    let Some((dist, c, _)) = body.nearest(p, &|_| true) else {
        return p;
    };
    if dist >= want && dist > step {
        return p;
    }
    let inside = body.inside(p);
    if !inside && dist >= want {
        return p;
    }
    let out_dir = if inside {
        (c - p).normalize_or(n)
    } else {
        (p - c).normalize_or(n)
    };
    c + out_dir * want
}

/// Grow one strand from a root with a starting direction.
#[expect(clippy::too_many_arguments, reason = "strand state")]
fn grow(root: V3, n: V3, dir0: V3, g: &Grow, body: &Bvh, lift: f64, phase: f64, out: &mut Vec<V3>) {
    let step = g.len / g.seg as f64;
    let mut p = root + n * 0.0005;
    let mut d = dir0.normalize_or(n);
    let mut axis_pts = vec![p];
    for i in 1..=g.seg {
        let s = i as f64 / g.seg as f64;
        let w = (g.gravity * s).min(1.0);
        d = (d * (1.0 - w) + V3::new(0.0, 0.0, -1.0) * w).normalize_or(d);
        p += d * step;
        // Stay outside the body by the strand's layer clearance.
        p = clear(body, p, n, 0.002 + lift, step);
        axis_pts.push(p);
    }
    // Curl about the strand's own axis.
    for (i, q) in axis_pts.iter().enumerate() {
        if g.curl_r <= 0.0 || i == 0 {
            out.push(*q);
            continue;
        }
        let t = (axis_pts[i] - axis_pts[i - 1]).normalize_or(V3::Z);
        let u = t
            .cross(if t.x.abs() < 0.9 { V3::X } else { V3::Y })
            .normalize_or(V3::X);
        let w = t.cross(u);
        let arc = i as f64 * step;
        let th = phase + 2.0 * std::f64::consts::PI * arc / g.curl_pitch;
        let r = g.curl_r * (i as f64 / g.seg as f64).sqrt();
        // The curl moves a point at most `curl_r` from its (clear) axis point.
        let c = *q + u * (r * th.cos()) + w * (r * th.sin());
        out.push(clear(body, c, n, 0.001, g.curl_r));
    }
}

/// Generate the hair for a figure.
pub fn generate(f: &Figure, h: &HairSpec) -> Result<Hair> {
    let head = head_of(f);
    if head.tris.is_empty() {
        return Err(FigError::Spec("figure has no head skin".into()));
    }
    let body = Bvh::new(&f.positions, &f.tris());
    let mut rng = Rng::stream(h.seed, 7);
    let mut hair = Hair {
        root_radius: 0.00045,
        tip_radius: 0.00015,
        ..Hair::default()
    };
    let scale = h.length.max(0.05);
    let (count, g) = match h.style {
        Style::Bald => (0, None),
        Style::Buzz => (
            9000,
            Some(Grow {
                len: 0.006,
                seg: 2,
                gravity: 0.0,
                curl_r: 0.0,
                curl_pitch: 1.0,
                lift: 0.0,
            }),
        ),
        Style::Short => (
            6000,
            Some(Grow {
                len: 0.05,
                seg: 6,
                gravity: 0.5,
                curl_r: 0.0,
                curl_pitch: 1.0,
                lift: 0.010,
            }),
        ),
        Style::ShortCurly => (
            6000,
            Some(Grow {
                len: 0.055,
                seg: 10,
                gravity: 0.3,
                curl_r: 0.006,
                curl_pitch: 0.012,
                lift: 0.014,
            }),
        ),
        Style::Medium => (
            5000,
            Some(Grow {
                len: 0.15,
                seg: 10,
                gravity: 0.9,
                curl_r: 0.0,
                curl_pitch: 1.0,
                lift: 0.012,
            }),
        ),
        Style::Bob => (
            5000,
            Some(Grow {
                len: 0.17,
                seg: 10,
                gravity: 0.95,
                curl_r: 0.0,
                curl_pitch: 1.0,
                lift: 0.012,
            }),
        ),
        Style::Long => (
            4500,
            Some(Grow {
                len: 0.40,
                seg: 16,
                gravity: 1.0,
                curl_r: 0.0,
                curl_pitch: 1.0,
                lift: 0.012,
            }),
        ),
        Style::LongCurly => (
            4500,
            Some(Grow {
                len: 0.36,
                seg: 24,
                gravity: 0.9,
                curl_r: 0.011,
                curl_pitch: 0.03,
                lift: 0.02,
            }),
        ),
        Style::Afro => (
            7000,
            Some(Grow {
                len: 0.10,
                seg: 24,
                gravity: 0.03,
                curl_r: 0.009,
                curl_pitch: 0.012,
                lift: 0.03,
            }),
        ),
        Style::Ponytail | Style::Bun => (
            4500,
            Some(Grow {
                len: 0.0,
                seg: 8,
                gravity: 0.0,
                curl_r: 0.0,
                curl_pitch: 1.0,
                lift: 0.006,
            }),
        ),
    };
    if let Some(mut g) = g {
        g.len *= scale;
        let roots = sample_on(
            &f.positions,
            &head.tris,
            &|p| {
                let (e, a) = angles(&head, p);
                e >= hairline(a, h.recession)
            },
            count,
            &mut rng,
        );
        // Tie point: on the skin along a direction from the head centre, lifted clear of it.
        let tie_at = |dir: V3, lift: f64| {
            let far = head.centre + dir.normalize_or(V3::Y) * 0.3;
            let c = body.nearest(far, &|_| true).map(|x| x.1).unwrap_or(far);
            c + dir.normalize_or(V3::Y) * lift
        };
        let face = FaceBox::of(&head);
        let tie = match h.style {
            Style::Ponytail => Some(tie_at(V3::new(0.0, 1.0, 0.15), 0.012)),
            Style::Bun => Some(tie_at(V3::new(0.0, 0.6, 0.8), 0.010)),
            _ => None,
        };
        for (k, (root, n)) in roots.iter().enumerate() {
            let (_, az) = angles(&head, *root);
            // Combed away from the parting, down and slightly back.
            let side = if az > h.parting { 1.0 } else { -1.0 };
            // Front roots are combed back and to the side (off the face), the rest down
            // and slightly back; the direction is taken in the scalp's tangent plane so the
            // hair lies on the head before gravity takes it, instead of standing out.
            let comb = if az.abs() < 60.0 {
                V3::new(side * 0.8, 0.6, -0.2)
            } else {
                V3::new(side * 0.25, 0.35, -1.0)
            };
            let comb = (comb - *n * comb.dot(*n)).normalize_or(comb.normalize_or(V3::Z));
            let lift = g.lift * rng.uniform();
            let mut s = Vec::with_capacity(g.seg + 12);
            match tie {
                None => {
                    let mut gg = Grow { ..g };
                    // Bob: shorter bangs over the forehead.
                    if h.style == Style::Bob && az.abs() < 50.0 {
                        gg.len *= 0.45;
                    }
                    gg.len *= 0.85 + 0.3 * rng.uniform();
                    let d0 = if h.style == Style::Afro {
                        *n
                    } else {
                        (*n * 0.15 + comb).normalize_or(*n)
                    };
                    grow(
                        *root,
                        *n,
                        d0,
                        &gg,
                        &body,
                        lift,
                        std::f64::consts::TAU * rng.uniform(),
                        &mut s,
                    );
                }
                Some(t) => {
                    // Gather over the head to the tie, hugging the scalp.
                    // Around the head centre: direction and radius interpolated, then kept
                    // clear of the scalp.
                    let gather = 8;
                    let (dr, dt) = (*root - head.centre, t - head.centre);
                    s.push(*root + *n * 0.0005);
                    for i in 1..=gather {
                        let u = i as f64 / gather as f64;
                        let dir = dr
                            .normalize_or(V3::Z)
                            .lerp(dt.normalize_or(V3::Z), u)
                            .normalize_or(V3::Z);
                        let r = dr.length() + (dt.length() - dr.length()) * u;
                        let p = head.centre + dir * r;
                        s.push(clear(&body, p, dir, 0.002 + lift * (1.0 - u), 1.0));
                    }
                    let tail = s.last().copied().unwrap_or(t);
                    if h.style == Style::Ponytail {
                        let gg = Grow {
                            len: 0.30 * scale * (0.8 + 0.4 * rng.uniform()),
                            seg: 12,
                            gravity: 1.0,
                            curl_r: 0.0,
                            curl_pitch: 1.0,
                            lift: 0.0,
                        };
                        // The tail is a bundle about 3 cm across, not a single line.
                        let a = std::f64::consts::TAU * rng.uniform();
                        let rr = 0.015 * rng.uniform().sqrt();
                        let start = tail + V3::new(rr * a.cos(), 0.0, rr * a.sin());
                        s.push(start);
                        let mut tailp = Vec::new();
                        grow(
                            start,
                            V3::new(0.0, 1.0, 0.0),
                            V3::new(0.0, 0.8, -0.6),
                            &gg,
                            &body,
                            0.01 * rng.uniform(),
                            0.0,
                            &mut tailp,
                        );
                        s.extend(tailp.into_iter().skip(1));
                    } else {
                        // Bun: coil around a centre one bun radius out from the tie point.
                        let up = (t - head.centre).normalize_or(V3::Z);
                        let e1 = up.cross(V3::X).normalize_or(V3::Y);
                        let e2 = up.cross(e1);
                        let rb = 0.035;
                        let bc = t + up * (rb * 0.8);
                        let r = rb * (0.6 + 0.4 * rng.uniform());
                        let ph = std::f64::consts::TAU * rng.uniform();
                        for i in 1..=10 {
                            let a = ph + i as f64 * 0.7;
                            let q = bc
                                + e1 * (r * a.cos())
                                + e2 * (r * a.sin())
                                + up * (0.5 * r * (a * 0.5).sin());
                            s.push(clear(&body, q, up, 0.003, 1.0));
                        }
                    }
                }
            }
            // Keep the face clear: cut the strand where it first enters the region in front
            // of the face from the brows down (a bob's fringe ends above the brows).
            if let Some(i) = s.iter().position(|p| face.contains(*p)) {
                s.truncate(i.max(2));
            }
            hair.strands.push(s);
            hair.group.push(0);
            let _ = k;
        }
    }
    // Beard.
    if h.beard != Beard::None {
        let (len, count) = match h.beard {
            Beard::Stubble => (0.0015, 9000),
            Beard::Short => (0.012, 6000),
            _ => (0.035, 6000),
        };
        let mouth_z = head.chin + 0.35 * (0.5 * (head.eye[0].z + head.eye[1].z) - head.chin);
        let roots = sample_on(
            &f.positions,
            &head.tris,
            &|p| {
                let (_, a) = angles(&head, p);
                a.abs() < 85.0
                    && p.z < mouth_z + 0.018
                    && p.z > head.chin - 0.03
                    && p.y < head.centre.y
                    && !(p.z > mouth_z - 0.012 && p.z < mouth_z + 0.006 && p.x.abs() < 0.025)
            },
            count,
            &mut rng,
        );
        let g = Grow {
            len,
            seg: if len < 0.005 { 1 } else { 5 },
            gravity: 0.6,
            curl_r: 0.0,
            curl_pitch: 1.0,
            lift: 0.0,
        };
        for (root, n) in roots {
            let mut s = Vec::new();
            grow(
                root,
                n,
                (n + V3::new(0.0, 0.0, -0.8)).normalize_or(n),
                &g,
                &body,
                0.0,
                0.0,
                &mut s,
            );
            hair.strands.push(s);
            hair.group.push(1);
        }
    }
    // Brows and lashes from the eye centres.
    for (k, e) in head.eye.iter().enumerate() {
        let lat = if k == 0 { 1.0 } else { -1.0 };
        for i in 0..70 {
            let u = i as f64 / 69.0;
            let x = e.x + lat * (-0.012 + 0.03 * u);
            let z = e.z + 0.022 + 0.006 * (std::f64::consts::PI * u).sin();
            let guess = V3::new(x, e.y - 0.03, z);
            let Some((_, c, _)) = body.nearest(guess, &|_| true) else {
                continue;
            };
            let s = vec![
                c + V3::new(0.0, -0.0008, 0.0),
                c + V3::new(lat * 0.004, -0.0015, 0.0015),
                c + V3::new(lat * 0.008, -0.0015, 0.002),
            ];
            hair.strands.push(s);
            hair.group.push(2);
        }
        for i in 0..40 {
            let a = -0.9 + 1.8 * i as f64 / 39.0;
            let r = 0.0125;
            let guess = *e + V3::new(lat * r * a.sin(), -r * a.cos(), 0.006);
            let base = body.nearest(guess, &|_| true).map(|x| x.1).unwrap_or(guess);
            let s = vec![
                base,
                base + V3::new(0.0, -0.004, 0.003),
                base + V3::new(0.0, -0.006, 0.007),
            ];
            hair.strands.push(s);
            hair.group.push(3);
        }
    }
    let _ = head.top;
    Ok(hair)
}

/// Body quads of the scalp under this hair (none when bald): renderers tint them toward the
/// hair colour, as hair roots and the shadow of the hair do, so partings do not show bare
/// skin.
pub fn scalp_quads(f: &Figure, h: &HairSpec) -> Vec<bool> {
    let mut out = vec![false; f.quads.len()];
    if h.style == Style::Bald {
        return out;
    }
    let head = head_of(f);
    let on_head: std::collections::BTreeSet<u32> =
        head.tris.iter().flat_map(|t| t.iter().copied()).collect();
    for (qi, q) in f.quads.iter().enumerate() {
        if !q.iter().all(|v| on_head.contains(v)) {
            continue;
        }
        let c = q.iter().fold(V3::ZERO, |s, &v| s + f.positions[v as usize]) / 4.0;
        let (e, a) = angles(&head, c);
        out[qi] = e >= hairline(a, h.recession) + 2.0;
    }
    out
}

/// Ribbon mesh of the strands (two vertices per point), for renderers without curves:
/// positions and triangles, width tapering from `2·root_radius` to `2·tip_radius`.
pub fn ribbons(h: &Hair, width_scale: f64) -> (Vec<V3>, Vec<[u32; 3]>) {
    let mut pos = Vec::new();
    let mut tris = Vec::new();
    for (k, s) in h.strands.iter().enumerate() {
        if s.len() < 2 {
            continue;
        }
        // Beard, brows and lashes are finer clumps than scalp hair.
        let width_scale = if h.group.get(k).copied().unwrap_or(0) == 0 {
            width_scale
        } else {
            width_scale * 0.4
        };
        let base = pos.len() as u32;
        for i in 0..s.len() {
            let t = if i + 1 < s.len() {
                s[i + 1] - s[i]
            } else {
                s[i] - s[i - 1]
            };
            let t = t.normalize_or(V3::Z);
            let side = t.cross(V3::Z).normalize_or(V3::X);
            let u = i as f64 / (s.len() - 1) as f64;
            let w = width_scale * (h.root_radius + (h.tip_radius - h.root_radius) * u) * 2.0;
            pos.push(s[i] - side * w);
            pos.push(s[i] + side * w);
        }
        for i in 0..s.len() as u32 - 1 {
            let a = base + 2 * i;
            tris.push([a, a + 1, a + 3]);
            tris.push([a, a + 3, a + 2]);
        }
    }
    (pos, tris)
}

/// Total strand length, metres (for reports).
pub fn total_length(h: &Hair) -> f64 {
    h.strands
        .iter()
        .map(|s| s.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>())
        .sum()
}
