//! Garments generated over the solved body (nothing downloaded): t-shirt, long-sleeve shirt,
//! jacket, trousers, jeans, shorts, skirt, dress, underwear, socks, shoes, sneakers.
//!
//! A garment is a region of the body surface (chosen from body segments and joint
//! landmarks of *this* body, so it is sized by the body's own measurements) offset outward by
//! the garment's ease, stacked over the layers beneath it, with a thickness, open hems, side
//! seams, a fabric (areal density, thickness, colour) and therefore a mass. Each garment vertex
//! is attached to one body vertex with an offset: it inherits that vertex's skin weights
//! exactly, and at any pose it is rebuilt as `skin + normal · offset` from the posed (contact-
//! corrected) skin, so cloth never falls inside skin. The skirt is the exception: a tube
//! around both legs from waist to hem, skinned by blended weights and pushed out of the body.
//!
//! Ease allowances (circumference, after Aldrich, *Metric Pattern Cutting*, close-fitting to
//! loose blocks): underwear and socks 0 (knit), jeans 4 cm, trousers and shorts 6 cm, t-shirt
//! 8 cm, shirt 10 cm, jacket 12 cm; radial offset = ease / 2π [estimated mapping].
//! Fabric areal densities are typical catalogue values [estimated]: jersey 180 g/m², shirting
//! 120, denim 400, twill 250, suiting 320, sock knit 250, underwear knit 170, shoe upper
//! 1,200 plus a 20 mm rubber sole (1,100 kg/m³).

use crate::bvh::Bvh;
use crate::clothes::Garment;
use crate::figure::Figure;
use crate::math::V3;
use crate::rig::SkinWeights;
use crate::segments::Segment;
use crate::skin;
use crate::{FigError, Result};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Kind {
    Underwear,
    Socks,
    TShirt,
    Shirt,
    Trousers,
    Jeans,
    Shorts,
    Skirt,
    Dress,
    Jacket,
    Shoes,
    Sneakers,
}

impl Kind {
    pub const ALL: [Kind; 12] = [
        Kind::Underwear,
        Kind::Socks,
        Kind::TShirt,
        Kind::Shirt,
        Kind::Trousers,
        Kind::Jeans,
        Kind::Shorts,
        Kind::Skirt,
        Kind::Dress,
        Kind::Jacket,
        Kind::Shoes,
        Kind::Sneakers,
    ];
    pub fn word(self) -> &'static str {
        match self {
            Kind::Underwear => "underwear",
            Kind::Socks => "socks",
            Kind::TShirt => "t-shirt",
            Kind::Shirt => "shirt",
            Kind::Trousers => "trousers",
            Kind::Jeans => "jeans",
            Kind::Shorts => "shorts",
            Kind::Skirt => "skirt",
            Kind::Dress => "dress",
            Kind::Jacket => "jacket",
            Kind::Shoes => "shoes",
            Kind::Sneakers => "sneakers",
        }
    }
    pub fn parse(w: &str) -> Option<Kind> {
        let w = w.trim().trim_matches('"').to_ascii_lowercase();
        Some(match w.as_str() {
            "underwear" | "briefs" | "pants_under" => Kind::Underwear,
            "socks" | "sock" => Kind::Socks,
            "t-shirt" | "tshirt" | "tee" => Kind::TShirt,
            "shirt" | "long-sleeve" | "longsleeve" | "long-sleeve shirt" | "blouse" => Kind::Shirt,
            "trousers" | "pants" | "slacks" => Kind::Trousers,
            "jeans" => Kind::Jeans,
            "shorts" => Kind::Shorts,
            "skirt" => Kind::Skirt,
            "dress" => Kind::Dress,
            "jacket" | "coat" => Kind::Jacket,
            "shoes" => Kind::Shoes,
            "sneakers" | "trainers" => Kind::Sneakers,
            _ => return None,
        })
    }
    /// Layer order (lower first).
    pub fn layer(self) -> u8 {
        match self {
            Kind::Underwear | Kind::Socks => 0,
            Kind::TShirt | Kind::Shirt => 1,
            Kind::Trousers | Kind::Jeans | Kind::Shorts | Kind::Skirt | Kind::Dress => 2,
            Kind::Jacket | Kind::Shoes | Kind::Sneakers => 3,
        }
    }
    /// (ease circumference m, fabric).
    fn cut(self) -> (f64, Fabric) {
        match self {
            Kind::Underwear => (
                0.0,
                Fabric::new("underwear knit", 0.17, 0.0006, [0.85, 0.85, 0.82], 0.7),
            ),
            Kind::Socks => (
                0.0,
                Fabric::new("sock knit", 0.25, 0.0015, [0.15, 0.15, 0.16], 0.9),
            ),
            Kind::TShirt => (
                0.08,
                Fabric::new("cotton jersey", 0.18, 0.0008, [0.80, 0.80, 0.78], 0.8),
            ),
            Kind::Shirt => (
                0.10,
                Fabric::new("cotton shirting", 0.12, 0.0004, [0.62, 0.70, 0.82], 0.7),
            ),
            Kind::Trousers => (
                0.06,
                Fabric::new("wool twill", 0.25, 0.0008, [0.22, 0.22, 0.24], 0.75),
            ),
            Kind::Jeans => (
                0.04,
                Fabric::new("denim", 0.40, 0.0012, [0.16, 0.24, 0.42], 0.85),
            ),
            Kind::Shorts => (
                0.06,
                Fabric::new("cotton twill", 0.25, 0.0008, [0.55, 0.48, 0.36], 0.8),
            ),
            Kind::Skirt => (
                0.04,
                Fabric::new("cotton twill", 0.25, 0.0008, [0.35, 0.12, 0.14], 0.8),
            ),
            Kind::Dress => (
                0.08,
                Fabric::new("viscose crepe", 0.15, 0.0005, [0.20, 0.32, 0.30], 0.6),
            ),
            Kind::Jacket => (
                0.12,
                Fabric::new("wool suiting", 0.32, 0.0025, [0.18, 0.20, 0.26], 0.7),
            ),
            Kind::Shoes => (
                0.035,
                Fabric::new("leather", 1.2, 0.0025, [0.10, 0.07, 0.05], 0.45),
            ),
            Kind::Sneakers => (
                0.035,
                Fabric::new("mesh and rubber", 1.2, 0.0025, [0.92, 0.92, 0.92], 0.6),
            ),
        }
    }
}

/// A fabric.
#[derive(Clone, Debug, PartialEq)]
pub struct Fabric {
    pub name: &'static str,
    /// kg/m².
    pub areal_density: f64,
    /// m.
    pub thickness: f64,
    /// Display sRGB.
    pub srgb: [f64; 3],
    pub roughness: f64,
}

impl Fabric {
    fn new(
        name: &'static str,
        areal_density: f64,
        thickness: f64,
        srgb: [f64; 3],
        roughness: f64,
    ) -> Fabric {
        Fabric {
            name,
            areal_density,
            thickness,
            srgb,
            roughness,
        }
    }
}

/// What the cloth solver needs to drape a garment later (`crates/forma-soft`): the rest shape
/// is `Garment::pos`; each vertex's attachment to the skin; hems and seams; the fabric.
#[derive(Clone, Debug)]
pub struct Drape {
    pub kind: Kind,
    pub fabric: Fabric,
    pub mass: f64,
    /// Body vertex and offset (m) per garment vertex; `None` for free vertices (skirt).
    pub attach: Vec<Option<(u32, f64)>>,
    /// Vertices pinned when draping (waistbands, shoulders, collars): indices into `pos`.
    pub pins: Vec<u32>,
    /// Open boundary loops (hems, cuffs, neck), as vertex index lists.
    pub hems: Vec<Vec<u32>>,
    /// Seam edges (side seams), vertex pairs.
    pub seams: Vec<[u32; 2]>,
    /// Body quads hidden under this garment.
    pub hides: Vec<u32>,
    /// Warp (lengthwise grain) per garment quad, unit vector in the quad's plane: along the
    /// limb's axis on sleeves and trouser legs, vertical on the trunk and the skirt. The cloth
    /// solver unfolds each rest triangle with this as its pattern u axis.
    pub warp: Vec<V3>,
}

impl Fabric {
    /// The nearest fabric in the cloth solver's KES table (`forma-soft` `Fabric::by_name`:
    /// cotton, denim, silk, wool, canvas, polyester), for stiffness and damping, which this
    /// table does not carry. Knits and shirting map to cotton, crepe to silk (light and
    /// drapey), leather and shoe mesh to canvas (stiff) — stated stand-ins, not measurements.
    pub fn solver_name(&self) -> &'static str {
        match self.name {
            "denim" => "denim",
            n if n.starts_with("wool") => "wool",
            "viscose crepe" => "silk",
            "leather" | "mesh and rubber" => "canvas",
            _ => "cotton",
        }
    }
}

/// Warp per quad: the axis of the body part under the quad (limb axis, else vertical),
/// projected into the quad's plane.
fn warps(f: &Figure, c: &Coords, pos: &[V3], quads: &[[u32; 4]], skin: &[Option<u32>]) -> Vec<V3> {
    let sk = &f.skeleton;
    let head = |n: &str| sk.bone(n).map(|b| b.head).unwrap_or(V3::ZERO);
    quads
        .iter()
        .map(|q| {
            let axis = skin[q[0] as usize]
                .map(|b| match c.seg[b as usize] {
                    Segment::ThighL => head("lowerleg01.L") - head("upperleg01.L"),
                    Segment::ShankL => head("foot.L") - head("lowerleg01.L"),
                    Segment::ThighR => head("lowerleg01.R") - head("upperleg01.R"),
                    Segment::ShankR => head("foot.R") - head("lowerleg01.R"),
                    Segment::UpperArmL => head("lowerarm01.L") - head("upperarm01.L"),
                    Segment::ForearmL => head("wrist.L") - head("lowerarm01.L"),
                    Segment::UpperArmR => head("lowerarm01.R") - head("upperarm01.R"),
                    Segment::ForearmR => head("wrist.R") - head("lowerarm01.R"),
                    _ => -V3::Z,
                })
                .unwrap_or(-V3::Z)
                .normalize_or(-V3::Z);
            let [a, b, cc, d] = q.map(|k| pos[k as usize]);
            let n = (cc - a).cross(d - b).normalize_or(V3::Z);
            let w = axis - n * axis.dot(n);
            if w.length() > 1e-6 {
                w.normalize_or(-V3::Z)
            } else {
                (b - a).normalize_or(V3::X)
            }
        })
        .collect()
}

/// A worn garment.
#[derive(Clone, Debug)]
pub struct Worn {
    pub mesh: Garment,
    pub drape: Drape,
}

/// Body coordinates used to cut regions.
struct Coords {
    seg: Vec<Segment>,
    /// Position along the limb segment's axis, 0 at its proximal joint, 1 at its distal one.
    t: Vec<f64>,
    hip_z: f64,
    neck_z: f64,
    ankle_z: f64,
}

fn coords(f: &Figure) -> Coords {
    let sk = &f.skeleton;
    let head = |n: &str| sk.bone(n).map(|b| b.head).unwrap_or(V3::ZERO);
    let seg: Vec<Segment> = (0..f.positions.len())
        .map(|v| {
            f.weights
                .of(v)
                .next()
                .map(|(b, _)| sk.bones[b].segment)
                .unwrap_or(Segment::Trunk)
        })
        .collect();
    let axis = |s: Segment| -> Option<(V3, V3)> {
        let (a, b) = match s {
            Segment::UpperArmL => ("upperarm01.L", "lowerarm01.L"),
            Segment::UpperArmR => ("upperarm01.R", "lowerarm01.R"),
            Segment::ForearmL => ("lowerarm01.L", "wrist.L"),
            Segment::ForearmR => ("lowerarm01.R", "wrist.R"),
            Segment::ThighL => ("upperleg01.L", "lowerleg01.L"),
            Segment::ThighR => ("upperleg01.R", "lowerleg01.R"),
            Segment::ShankL => ("lowerleg01.L", "foot.L"),
            Segment::ShankR => ("lowerleg01.R", "foot.R"),
            _ => return None,
        };
        Some((head(a), head(b)))
    };
    let t = (0..f.positions.len())
        .map(|v| match axis(seg[v]) {
            Some((a, b)) => {
                let d = b - a;
                (f.positions[v] - a).dot(d) / d.length_sq().max(1e-12)
            }
            None => 0.0,
        })
        .collect();
    Coords {
        seg,
        t,
        hip_z: 0.5 * (head("upperleg01.L").z + head("upperleg01.R").z),
        neck_z: head("neck01").z,
        ankle_z: 0.5 * (head("foot.L").z + head("foot.R").z),
    }
}

fn is(s: Segment, any: &[Segment]) -> bool {
    any.contains(&s)
}

const UPPER_ARM: [Segment; 2] = [Segment::UpperArmL, Segment::UpperArmR];
const FOREARM: [Segment; 2] = [Segment::ForearmL, Segment::ForearmR];
const THIGH: [Segment; 2] = [Segment::ThighL, Segment::ThighR];
const SHANK: [Segment; 2] = [Segment::ShankL, Segment::ShankR];
const FOOT: [Segment; 2] = [Segment::FootL, Segment::FootR];

/// Body vertices a garment covers.
fn region(k: Kind, c: &Coords, pos: &[V3]) -> Vec<bool> {
    let waist = c.hip_z + 0.10;
    (0..pos.len())
        .map(|v| {
            let (s, t, z) = (c.seg[v], c.t[v], pos[v].z);
            let trunk = s == Segment::Trunk;
            let top = |hem: f64| trunk && z >= hem && z <= c.neck_z - 0.015;
            match k {
                Kind::Underwear => (trunk && z <= c.hip_z + 0.07) || (is(s, &THIGH) && t < 0.10),
                Kind::Socks => is(s, &FOOT) || (is(s, &SHANK) && t > 0.62),
                Kind::TShirt => top(c.hip_z - 0.01) || (is(s, &UPPER_ARM) && t < 0.45),
                Kind::Shirt => {
                    top(c.hip_z - 0.03) || is(s, &UPPER_ARM) || (is(s, &FOREARM) && t < 0.93)
                }
                Kind::Jacket => {
                    top(c.hip_z - 0.08) || is(s, &UPPER_ARM) || (is(s, &FOREARM) && t < 0.90)
                }
                Kind::Trousers | Kind::Jeans => {
                    (trunk && z <= waist) || is(s, &THIGH) || (is(s, &SHANK) && t < 0.94)
                }
                Kind::Shorts => (trunk && z <= waist) || (is(s, &THIGH) && t < 0.45),
                Kind::Dress => top(c.hip_z + 0.06) || (is(s, &UPPER_ARM) && t < 0.12),
                Kind::Skirt => false,
                Kind::Shoes | Kind::Sneakers => is(s, &FOOT) && z <= c.ankle_z + 0.015,
            }
        })
        .collect()
}

fn hems_of(quads: &[[u32; 4]]) -> Vec<Vec<u32>> {
    let mut count: std::collections::BTreeMap<(u32, u32), i32> = std::collections::BTreeMap::new();
    for q in quads {
        for k in 0..4 {
            let (a, b) = (q[k], q[(k + 1) % 4]);
            *count.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    let mut next: std::collections::BTreeMap<u32, Vec<u32>> = std::collections::BTreeMap::new();
    for ((a, b), n) in count {
        if n == 1 {
            next.entry(a).or_default().push(b);
            next.entry(b).or_default().push(a);
        }
    }
    let mut seen = std::collections::BTreeSet::new();
    let mut loops = Vec::new();
    let keys: Vec<u32> = next.keys().copied().collect();
    for s in keys {
        if seen.contains(&s) {
            continue;
        }
        let mut lp = vec![s];
        seen.insert(s);
        let mut cur = s;
        while let Some(n) = next
            .get(&cur)
            .and_then(|v| v.iter().find(|x| !seen.contains(x)).copied())
        {
            seen.insert(n);
            lp.push(n);
            cur = n;
        }
        loops.push(lp);
    }
    loops
}

fn area(pos: &[V3], quads: &[[u32; 4]]) -> f64 {
    quads
        .iter()
        .map(|q| {
            let (a, b, c, d) = (
                pos[q[0] as usize],
                pos[q[1] as usize],
                pos[q[2] as usize],
                pos[q[3] as usize],
            );
            0.5 * ((b - a).cross(c - a).length() + (c - a).cross(d - a).length())
        })
        .sum()
}

/// Smoothed vertex normals of the body.
/// How a garment hangs instead of following every concavity: (fit 0…1 on limbs, fit on the
/// trunk, how fast a hanging tube may narrow per metre).
fn hang(k: Kind) -> (f64, f64, f64) {
    match k {
        Kind::Trousers => (1.0, 0.0, 0.08),
        Kind::Jeans => (0.7, 0.0, 0.15),
        Kind::Shorts => (1.0, 0.0, 0.0),
        // Tops hang from the bust and the shoulder blades (trunk fit 1): fabric does not
        // follow the chest wall under the bust or the small of the back.
        Kind::TShirt => (0.5, 1.0, 0.15),
        Kind::Shirt => (0.7, 1.0, 0.15),
        Kind::Jacket => (1.0, 1.0, 0.1),
        Kind::Dress => (0.5, 1.0, 0.0),
        _ => (0.0, 0.0, 0.0),
    }
}

/// Extra offset per garment vertex so that the garment hangs: along each limb (hip → knee →
/// ankle, shoulder → elbow → wrist) and on the trunk below the armpits (per azimuth), the
/// garment's distance from the axis may shrink going down only at the `hang` slope, so it
/// bridges the knee hollow, the waist and the small of the back the way cloth does rather
/// than following them like a second skin. Inner-thigh growth is capped at the midline.
fn hang_offsets(f: &Figure, c: &Coords, k: Kind, ids: &[u32], normals: &[V3]) -> Vec<f64> {
    let (fit_limb, fit_trunk, slope) = hang(k);
    let mut extra = vec![0.0f64; ids.len()];
    if fit_limb == 0.0 && fit_trunk == 0.0 {
        return extra;
    }
    let sk = &f.skeleton;
    let head = |n: &str| sk.bone(n).map(|b| b.head).unwrap_or(V3::ZERO);
    const BIN: f64 = 0.02;
    // (channel, distal parameter u in metres, distance from the axis) per garment vertex.
    let mut key: Vec<Option<(usize, f64, f64)>> = vec![None; ids.len()];
    let arm_top = 0.5 * (head("upperarm01.L").z + head("upperarm01.R").z) - 0.06;
    for (i, &b) in ids.iter().enumerate() {
        let v = b as usize;
        let p = f.positions[v];
        let sg = c.seg[v];
        let chain = |a: &str, m: &str, e: &str, first: bool| {
            let (pa, pm, pe) = (head(a), head(m), head(e));
            let (s0, s1, off) = if first {
                (pa, pm, 0.0)
            } else {
                (pm, pe, (pm - pa).length())
            };
            let d = s1 - s0;
            let t = ((p - s0).dot(d) / d.length_sq().max(1e-12)).clamp(0.0, 1.0);
            let q = s0 + d * t;
            (off + t * d.length(), (p - q).length())
        };
        let limb = match sg {
            Segment::ThighL => Some((0, chain("upperleg01.L", "lowerleg01.L", "foot.L", true))),
            Segment::ShankL => Some((0, chain("upperleg01.L", "lowerleg01.L", "foot.L", false))),
            Segment::ThighR => Some((1, chain("upperleg01.R", "lowerleg01.R", "foot.R", true))),
            Segment::ShankR => Some((1, chain("upperleg01.R", "lowerleg01.R", "foot.R", false))),
            Segment::UpperArmL => Some((2, chain("upperarm01.L", "lowerarm01.L", "wrist.L", true))),
            Segment::ForearmL => Some((2, chain("upperarm01.L", "lowerarm01.L", "wrist.L", false))),
            Segment::UpperArmR => Some((3, chain("upperarm01.R", "lowerarm01.R", "wrist.R", true))),
            Segment::ForearmR => Some((3, chain("upperarm01.R", "lowerarm01.R", "wrist.R", false))),
            _ => None,
        };
        key[i] = match limb {
            // The armpit end of a sleeve stays close (it would grow into the trunk).
            Some((ch, (u, r))) if fit_limb > 0.0 && !(ch >= 2 && u < 0.05) => Some((ch, u, r)),
            Some(_) => None,
            None if fit_trunk > 0.0 && p.z < arm_top && p.z > c.hip_z - 0.25 => {
                let az = p.x.atan2(-p.y);
                let a =
                    (((az + std::f64::consts::PI) / std::f64::consts::TAU * 24.0) as usize).min(23);
                Some((4 + a, arm_top - p.z, 0.0))
            }
            None => None,
        };
    }
    // Trunk: distance from the section's vertical axis (centroid of the garment's trunk
    // vertices in each 2 cm band).
    let mut band: std::collections::BTreeMap<i64, (V3, usize)> = Default::default();
    for (i, k) in key.iter().enumerate() {
        if let Some((ch, u, _)) = k {
            if *ch >= 4 {
                let e = band.entry((u / BIN) as i64).or_insert((V3::ZERO, 0));
                e.0 += f.positions[ids[i] as usize];
                e.1 += 1;
            }
        }
    }
    for (i, k) in key.iter_mut().enumerate() {
        if let Some((ch, u, r)) = k {
            if *ch >= 4 {
                let (sum, n) = band[&((*u / BIN) as i64)];
                let cen = sum / n as f64;
                let p = f.positions[ids[i] as usize];
                *r = ((p.x - cen.x).powi(2) + (p.y - cen.y).powi(2)).sqrt();
            }
        }
    }
    // Profiles: max distance per (channel, bin), then allowed to shrink only at the slope.
    let mut prof: std::collections::BTreeMap<(usize, i64), f64> = Default::default();
    for (ch, u, r) in key.iter().flatten() {
        let e = prof.entry((*ch, (u / BIN) as i64)).or_insert(0.0);
        *e = e.max(*r);
    }
    let mut last: Option<(usize, i64, f64)> = None;
    for ((ch, b), r) in prof.iter_mut() {
        if let Some((lc, lb, lr)) = last {
            if lc == *ch {
                let sl = if *ch >= 4 { slope.max(0.3) } else { slope };
                *r = r.max(lr - sl * BIN * (b - lb) as f64);
            }
        }
        last = Some((*ch, *b, *r));
    }
    for (i, k) in key.iter().enumerate() {
        let Some((ch, u, r)) = k else { continue };
        let target = prof[&(*ch, (u / BIN) as i64)];
        let fit = if *ch >= 4 { fit_trunk } else { fit_limb };
        // Cloth drapes in toward the waist faster than a trouser leg narrows.
        let cap = if *ch >= 4 { 0.035 } else { 0.06 };
        let mut e = (fit * (target - r)).clamp(0.0, cap);
        // Leg tubes start at the crotch from the body's own surface (no step at the seam).
        if *ch < 2 {
            let x = ((u - 0.04) / 0.12).clamp(0.0, 1.0);
            e *= x * x * (3.0 - 2.0 * x);
        }
        // Inner thigh: stop 6 mm short of the midline.
        let v = ids[i] as usize;
        let (p, n) = (f.positions[v], normals[v]);
        if *ch < 2 && n.x * p.x < 0.0 {
            e = e.min(((p.x.abs() - 0.006) / n.x.abs().max(1e-3)).max(0.0));
        }
        extra[i] = e;
    }
    extra
}

/// 2D convex hull (counter-clockwise, Andrew's monotone chain).
fn hull2(mut p: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    p.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut h: Vec<(f64, f64)> = Vec::new();
    for pass in 0..2 {
        let start = h.len();
        let it: Box<dyn Iterator<Item = &(f64, f64)>> = if pass == 0 {
            Box::new(p.iter())
        } else {
            Box::new(p.iter().rev())
        };
        for &q in it {
            while h.len() >= start + 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
    }
    h
}

/// Distance from `c` along unit direction `d` to the boundary of convex polygon `h` (0 if
/// `c` is outside or the polygon is degenerate).
fn ray_hull(h: &[(f64, f64)], c: (f64, f64), d: (f64, f64)) -> f64 {
    let mut best = 0.0f64;
    for i in 0..h.len() {
        let a = h[i];
        let b = h[(i + 1) % h.len()];
        let e = (b.0 - a.0, b.1 - a.1);
        let den = d.0 * e.1 - d.1 * e.0;
        if den.abs() < 1e-12 {
            continue;
        }
        let w = (a.0 - c.0, a.1 - c.1);
        let t = (w.0 * e.1 - w.1 * e.0) / den;
        let u = (w.0 * d.1 - w.1 * d.0) / den;
        if t > 0.0 && (-1e-9..=1.0 + 1e-9).contains(&u) {
            best = best.max(t);
        }
    }
    best
}

/// Cloth bridges hollows: a tape around a section goes over the section's convex hull, not
/// into the cleavage, the navel or the grooves between muscles. Per section — horizontal
/// on the trunk, normal to the limb's axis on arms and legs — each garment vertex gets the
/// extra offset that puts it on the convex hull of the body section under the garment
/// (divided by how squarely its normal faces outward, at most 6 cm). Sections are 1 cm.
fn hull_offsets(f: &Figure, c: &Coords, ids: &[u32], normals: &[V3]) -> Vec<f64> {
    section_deficits(f, c, ids, &f.positions, Some(normals))
}

/// Per vertex `i` of a set laid over body vertices `ids[i]` at positions `at[ids[i]]` (body)
/// or `at[i]` (a garment, when `at.len() == ids.len()` and `normals` is `None`): how far
/// inside the convex hull of its section it lies (along the section's radial direction;
/// with `normals`, divided by how squarely the normal faces out, capped at 6 cm).
fn section_deficits(
    f: &Figure,
    c: &Coords,
    ids: &[u32],
    at: &[V3],
    normals: Option<&[V3]>,
) -> Vec<f64> {
    let pos_of = |i: usize| -> V3 {
        if normals.is_none() && at.len() == ids.len() {
            at[i]
        } else {
            at[ids[i] as usize]
        }
    };
    let sk = &f.skeleton;
    let head = |n: &str| sk.bone(n).map(|b| b.head).unwrap_or(V3::ZERO);
    const BIN: f64 = 0.01;
    let arm_z = 0.5 * (head("upperarm01.L").z + head("upperarm01.R").z) - 0.06;
    // Per garment vertex: channel, section index, a 2D frame (origin, u axis, v axis) in which
    // the point is expressed.
    let frame = |v: usize, p: V3| -> (usize, i64, V3, V3, V3) {
        let limb = |a: &str, b: &str, ch: usize| {
            let (pa, pb) = (head(a), head(b));
            let ax = (pb - pa).normalize_or(V3::Z);
            let u0 = if ax.x.abs() < 0.9 { V3::X } else { V3::Y };
            let u = (u0 - ax * u0.dot(ax)).normalize_or(V3::X);
            let w = ax.cross(u);
            let t = (p - pa).dot(ax);
            // The sleeve's root (within 13 cm of the shoulder joint: the armpit of a heavy
            // body) meets the bodice in a seam that is concave by nature: neither wrapped nor
            // judged.
            if (ch == 5 || ch == 7) && t < 0.13 {
                return (99, 0, V3::ZERO, V3::X, V3::Y);
            }
            (ch, (t / BIN).floor() as i64, pa + ax * t, u, w)
        };
        match c.seg[v] {
            Segment::ThighL => limb("upperleg01.L", "lowerleg01.L", 1),
            Segment::ShankL => limb("lowerleg01.L", "foot.L", 2),
            Segment::ThighR => limb("upperleg01.R", "lowerleg01.R", 3),
            Segment::ShankR => limb("lowerleg01.R", "foot.R", 4),
            Segment::UpperArmL => limb("upperarm01.L", "lowerarm01.L", 5),
            Segment::ForearmL => limb("lowerarm01.L", "wrist.L", 6),
            Segment::UpperArmR => limb("upperarm01.R", "lowerarm01.R", 7),
            Segment::ForearmR => limb("lowerarm01.R", "wrist.R", 8),
            Segment::Trunk => (
                0,
                (p.z / BIN).floor() as i64,
                V3::new(0.0, 0.0, p.z),
                V3::X,
                V3::Y,
            ),
            _ => (99, 0, V3::ZERO, V3::X, V3::Y),
        }
    };
    // Sections by the skin vertex under each point (a garment point lifted along the normal
    // stays in its skin's section).
    let fr: Vec<_> = ids
        .iter()
        .map(|&b| frame(b as usize, f.positions[b as usize]))
        .collect();
    let mut sect: std::collections::BTreeMap<(usize, i64), Vec<(f64, f64)>> = Default::default();
    for (i, &(ch, k, o, u, w)) in fr.iter().enumerate() {
        if ch == 99 {
            continue;
        }
        let d = pos_of(i) - o;
        sect.entry((ch, k)).or_default().push((d.dot(u), d.dot(w)));
    }
    // Each section's hull and centroid.
    type Hull = (Vec<(f64, f64)>, (f64, f64));
    let hulls: std::collections::BTreeMap<(usize, i64), Hull> = sect
        .into_iter()
        .filter(|(_, pts)| pts.len() >= 6)
        .map(|(key, pts)| {
            let n = pts.len() as f64;
            let cen = (
                pts.iter().map(|p| p.0).sum::<f64>() / n,
                pts.iter().map(|p| p.1).sum::<f64>() / n,
            );
            (key, (hull2(pts), cen))
        })
        .collect();
    ids.iter()
        .enumerate()
        .map(|(i, &b)| {
            let (ch, k, o, u, w) = fr[i];
            let Some((h, cen)) = hulls.get(&(ch, k)) else {
                return 0.0;
            };
            // Trunk: from the hip joints to the armpits (a garment goes between the legs
            // and under the arms, it does not bridge them).
            let z = f.positions[b as usize].z;
            if ch == 0 && (z < c.hip_z || z > arm_z) {
                return 0.0;
            }
            let d3 = pos_of(i) - o;
            let p = (d3.dot(u), d3.dot(w));
            let dir = (p.0 - cen.0, p.1 - cen.1);
            let r = (dir.0 * dir.0 + dir.1 * dir.1).sqrt();
            if r < 1e-6 {
                return 0.0;
            }
            let dn = (dir.0 / r, dir.1 / r);
            let deficit = (ray_hull(h, *cen, dn) - r).max(0.0);
            match normals {
                Some(nr) => {
                    let n = nr[b as usize];
                    let facing = (n.dot(u) * dn.0 + n.dot(w) * dn.1).max(0.3);
                    (deficit / facing).min(0.06)
                }
                None => deficit,
            }
        })
        .collect()
}

/// Deepest hollow a worn garment still has at rest, metres: over its sections (trunk
/// horizontal, limbs normal to their axes), how far any garment vertex lies inside the
/// section's convex hull. Cloth stretched over a body leaves none narrower than its bending
/// length; 3 mm is the stated gate (`examples/outfit.rs`).
pub fn hollow_depth(f: &Figure, w: &Worn) -> f64 {
    hollow_depth_at(f, w).0
}

/// [`hollow_depth`] and the garment vertex where it is.
pub fn hollow_depth_at(f: &Figure, w: &Worn) -> (f64, usize) {
    if w.drape.kind == Kind::Skirt {
        return (0.0, 0);
    }
    let c = coords(f);
    let ids: Vec<u32> = w
        .drape
        .attach
        .iter()
        .map(|a| a.map_or(0, |x| x.0))
        .collect();
    section_deficits(f, &c, &ids, &w.mesh.pos, None)
        .into_iter()
        .enumerate()
        .fold((0.0, 0), |a, (i, d)| if d > a.0 { (d, i) } else { a })
}

fn body_normals(f: &Figure) -> Vec<V3> {
    let tris = f.tris();
    let nb = crate::contact::neighbours(f.positions.len(), &tris);
    smooth_normals(&f.positions, &tris, &nb)
}

/// Area-weighted normals smoothed twice over the one-ring: the normals garments are offset
/// along, at rest and at every pose.
pub fn smooth_normals(pos: &[V3], tris: &[[u32; 3]], nb: &[Vec<u32>]) -> Vec<V3> {
    let n = skin::normals(pos, tris);
    let mut s = n;
    // Ten passes (about 3 cm on the trunk): in a crease (cleavage, gluteal fold, armpit
    // front) the offset direction points out of the crease, not across it.
    for _ in 0..10 {
        let prev = s.clone();
        for v in 0..s.len() {
            let mut a = prev[v] * 2.0;
            for &u in &nb[v] {
                a += prev[u as usize];
            }
            s[v] = a.normalize_or(prev[v]);
        }
    }
    s
}

/// Minimum clearance between layers and over the skin, m.
pub const LAYER_GAP: f64 = 0.0015;

/// Dress a figure. Garments are built lowest layer first; each sits above the shells beneath.
pub fn dress(f: &Figure, kinds: &[Kind]) -> Result<Vec<Worn>> {
    let mut kinds = kinds.to_vec();
    kinds.sort_by_key(|k| (k.layer(), *k));
    kinds.dedup();
    let c = coords(f);
    let normals = body_normals(f);
    let body = Bvh::new(&f.positions, &f.tris());
    let nv = f.positions.len();
    // Shell height above the skin already occupied at each body vertex.
    let mut shell = vec![0.0f64; nv];
    let mut out = Vec::new();
    for k in kinds {
        if k == Kind::Skirt {
            out.push(skirt(f, &c, &shell)?);
            continue;
        }
        let reg = region(k, &c, &f.positions);
        let (ease, fabric) = k.cut();
        let mut map = vec![u32::MAX; nv];
        let mut ids: Vec<u32> = Vec::new();
        let mut quads = Vec::new();
        let mut hides = Vec::new();
        for (qi, q) in f.quads.iter().enumerate() {
            if !q.iter().all(|&v| reg[v as usize]) {
                continue;
            }
            let mut g = [0u32; 4];
            for (gk, &v) in g.iter_mut().zip(q) {
                if map[v as usize] == u32::MAX {
                    map[v as usize] = ids.len() as u32;
                    ids.push(v);
                }
                *gk = map[v as usize];
            }
            quads.push(g);
            hides.push(qi as u32);
        }
        if quads.is_empty() {
            return Err(FigError::Spec(format!(
                "{} covers no part of this body",
                k.word()
            )));
        }
        let hems = hems_of(&quads);
        // Keep the border ring of skin visible (no gap at hems).
        // Two rings of skin along every hem stay visible (no gap, no grazing at the edge).
        let mut border: std::collections::BTreeSet<u32> =
            hems.iter().flatten().map(|&g| ids[g as usize]).collect();
        let ring1: Vec<u32> = f
            .quads
            .iter()
            .filter(|q| q.iter().any(|v| border.contains(v)))
            .flat_map(|q| q.iter().copied())
            .collect();
        border.extend(ring1);
        let radial = ease / (2.0 * std::f64::consts::PI);
        let mut hangs = hang_offsets(f, &c, k, &ids, &normals);
        {
            // Smooth the hang over the garment so bin edges leave no steps.
            let gt: Vec<[u32; 3]> = quads
                .iter()
                .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
                .collect();
            let gnb = crate::contact::neighbours(ids.len(), &gt);
            for _ in 0..6 {
                let prev = hangs.clone();
                for (i, h) in hangs.iter_mut().enumerate() {
                    if !gnb[i].is_empty() {
                        let avg = gnb[i].iter().map(|&j| prev[j as usize]).sum::<f64>()
                            / gnb[i].len() as f64;
                        *h = 0.5 * prev[i] + 0.5 * avg;
                    }
                }
            }
        }
        // After the hang's blur, so the hull's sharp needs (the cleavage) are not averaged away.
        if !matches!(
            k,
            Kind::Underwear | Kind::Socks | Kind::Shoes | Kind::Sneakers
        ) {
            for (h, x) in hangs.iter_mut().zip(hull_offsets(f, &c, &ids, &normals)) {
                *h = h.max(x);
            }
        }
        let mut attach = Vec::with_capacity(ids.len());
        let mut pos = Vec::with_capacity(ids.len());
        for (i, &b) in ids.iter().enumerate() {
            let off = (radial + fabric.thickness + hangs[i])
                .max(shell[b as usize] + LAYER_GAP + fabric.thickness);
            attach.push(Some((b, off)));
            pos.push(f.positions[b as usize] + normals[b as usize] * off);
        }
        // Bending: woven and knitted fabric cannot follow relief much finer than its bending
        // length (nipples, navel, muscle grooves). Laplacian smoothing of the garment surface,
        // outward only (never closer to the skin than its own offset), hems held; the result
        // is kept as each vertex's offset along its skin normal so posing keeps it.
        if !matches!(
            k,
            Kind::Underwear | Kind::Socks | Kind::Shoes | Kind::Sneakers
        ) {
            let gt: Vec<[u32; 3]> = quads
                .iter()
                .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
                .collect();
            let gnb = crate::contact::neighbours(ids.len(), &gt);
            let on_hem: std::collections::BTreeSet<u32> = hems.iter().flatten().copied().collect();
            // Taubin λ|μ smoothing (no shrinkage, unlike plain Laplacian: the ease stays).
            let passes = 40;
            for pass in 0..2 * passes {
                let lam = if pass % 2 == 0 { 0.5 } else { -0.53 };
                let prev = pos.clone();
                for i in 0..ids.len() {
                    if on_hem.contains(&(i as u32)) || gnb[i].is_empty() {
                        continue;
                    }
                    let avg = gnb[i].iter().fold(V3::ZERO, |a, &j| a + prev[j as usize])
                        / gnb[i].len() as f64;
                    let b = ids[i] as usize;
                    let (sk, n) = (f.positions[b], normals[b]);
                    // Never into the layer below or onto the skin.
                    let min = shell[b] + LAYER_GAP + fabric.thickness;
                    let q = prev[i] + (avg - prev[i]) * lam;
                    let d = (q - sk).dot(n);
                    pos[i] = if d < min { q + n * (min - d) } else { q };
                }
            }
            for i in 0..ids.len() {
                let b = ids[i] as usize;
                let d = (pos[i] - f.positions[b]).dot(normals[b]);
                if let Some(a) = attach[i].as_mut() {
                    a.1 = d.max(shell[b] + LAYER_GAP + fabric.thickness);
                }
                pos[i] = f.positions[b] + normals[b] * attach[i].map_or(0.0, |a| a.1);
            }
        }
        // Hems smoothed along their loops first; the wraps below keep them on the hulls.
        smooth_hems(&mut pos, &hems, &body, LAYER_GAP + fabric.thickness);
        for i in 0..ids.len() {
            let b = ids[i] as usize;
            if let Some(a) = attach[i].as_mut() {
                a.1 = a.1.max((pos[i] - f.positions[b]).dot(normals[b]));
            }
        }
        // Underwear bridges the gluteal cleft (its own sections onto their hulls, no more).
        if k == Kind::Underwear {
            for _ in 0..3 {
                let def = section_deficits(f, &c, &ids, &pos, None);
                for i in 0..ids.len() {
                    let b = ids[i] as usize;
                    if let Some(a) = attach[i].as_mut() {
                        a.1 += def[i].clamp(0.0, 0.03);
                        pos[i] = f.positions[b] + normals[b] * a.1;
                    }
                }
            }
        }
        // Finally the garment's own sections onto their own hulls (the bust's offset grows
        // with the hang, so the body's hull is not enough): three passes along the normals.
        if !matches!(
            k,
            Kind::Underwear | Kind::Socks | Kind::Shoes | Kind::Sneakers
        ) {
            for _ in 0..3 {
                let def = section_deficits(f, &c, &ids, &pos, None);
                for i in 0..ids.len() {
                    if def[i] <= 0.0 {
                        continue;
                    }
                    let b = ids[i] as usize;
                    if let Some(a) = attach[i].as_mut() {
                        a.1 += def[i].min(0.06);
                        pos[i] = f.positions[b] + normals[b] * a.1;
                    }
                }
            }
            // Round the tents over small points (nipples) the wrap leaves: a short Taubin
            // pass, stored back as offsets.
            let gt: Vec<[u32; 3]> = quads
                .iter()
                .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
                .collect();
            let gnb = crate::contact::neighbours(ids.len(), &gt);
            let on_hem: std::collections::BTreeSet<u32> = hems.iter().flatten().copied().collect();
            for pass in 0..30 {
                let lam = if pass % 2 == 0 { 0.5 } else { -0.53 };
                let prev = pos.clone();
                for i in 0..ids.len() {
                    if on_hem.contains(&(i as u32)) || gnb[i].is_empty() {
                        continue;
                    }
                    let avg = gnb[i].iter().fold(V3::ZERO, |a, &j| a + prev[j as usize])
                        / gnb[i].len() as f64;
                    let b = ids[i] as usize;
                    let (sk, n) = (f.positions[b], normals[b]);
                    let min = shell[b] + LAYER_GAP + fabric.thickness;
                    let q = prev[i] + (avg - prev[i]) * lam;
                    let d = (q - sk).dot(n);
                    pos[i] = if d < min { q + n * (min - d) } else { q };
                }
            }
            for i in 0..ids.len() {
                let b = ids[i] as usize;
                if let Some(a) = attach[i].as_mut() {
                    a.1 = (pos[i] - f.positions[b])
                        .dot(normals[b])
                        .max(shell[b] + LAYER_GAP + fabric.thickness);
                    pos[i] = f.positions[b] + normals[b] * a.1;
                }
            }
            // The rounding reopens shallow dents (navel, cleavage, gluteal cleft): fill them, at
            // most 5 mm each pass, so the tents stay round.
            for _ in 0..10 {
                let def = section_deficits(f, &c, &ids, &pos, None);
                if def.iter().all(|&d| d < 5e-4) {
                    break;
                }
                for i in 0..ids.len() {
                    let b = ids[i] as usize;
                    if let Some(a) = attach[i].as_mut() {
                        a.1 += def[i].clamp(0.0, 0.005);
                        pos[i] = f.positions[b] + normals[b] * a.1;
                    }
                }
            }
        }
        for &b in &ids {
            let i = map[b as usize] as usize;
            if let Some((_, off)) = attach[i] {
                shell[b as usize] = shell[b as usize].max(off);
            }
        }
        // A loose opening shows the skin inside it: keep skin within 3 × the hem's stand-off
        // (+ 1 cm) of every hem point visible as well.
        for &g in hems.iter().flatten() {
            let Some((b, off)) = attach[g as usize] else {
                continue;
            };
            let at = f.positions[b as usize];
            let reach = 3.0 * off + 0.01;
            for &v in &ids {
                if (f.positions[v as usize] - at).length() < reach {
                    border.insert(v);
                }
            }
        }
        // Cull skin only where the garment really covers it at rest: away from the hems and
        // with the skin's normal ray meeting the garment (not looking out of an opening).
        let gb = Bvh::new(
            &pos,
            &quads
                .iter()
                .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
                .collect::<Vec<_>>(),
        );
        let covered = |v: u32| {
            let n = normals[v as usize];
            let o = f.positions[v as usize];
            [
                n,
                (n + V3::new(2e-3, 1e-3, 0.0)).normalize_or(n),
                (n + V3::new(-1e-3, 0.0, 2e-3)).normalize_or(n),
            ]
            .iter()
            .filter(|d| gb.first_hit(o, **d, 0.05).is_some())
            .count()
                >= 2
        };
        let hides: Vec<u32> = hides
            .into_iter()
            .filter(|&qi| {
                f.quads[qi as usize]
                    .iter()
                    .all(|v| !border.contains(v) && covered(*v))
            })
            .collect();
        let mut weights = SkinWeights {
            start: vec![0],
            bone: Vec::new(),
            weight: Vec::new(),
        };
        for &b in &ids {
            for (bone, w) in f.weights.of(b as usize) {
                weights.bone.push(bone as u16);
                weights.weight.push(w);
            }
            weights.start.push(weights.bone.len() as u32);
        }
        // Pins: the top hem of tops and bottoms (shoulders/collar or waistband).
        let pins: Vec<u32> = hems
            .iter()
            .max_by(|a, b| {
                let za = a.iter().map(|&i| pos[i as usize].z).sum::<f64>() / a.len() as f64;
                let zb = b.iter().map(|&i| pos[i as usize].z).sum::<f64>() / b.len() as f64;
                za.total_cmp(&zb)
            })
            .cloned()
            .unwrap_or_default();
        // Side seams: garment edges crossing the coronal plane through the body's centre line.
        let mut seams = Vec::new();
        for q in &quads {
            for kq in 0..4 {
                let (a, b) = (q[kq], q[(kq + 1) % 4]);
                let (pa, pb) = (pos[a as usize], pos[b as usize]);
                if a < b && pa.y.signum() != pb.y.signum() && pa.x.abs() > 0.05 {
                    seams.push([a, b]);
                }
            }
        }
        let mut mass = area(&pos, &quads) * fabric.areal_density;
        if matches!(k, Kind::Shoes | Kind::Sneakers) {
            // Rubber sole: footprint × 20 mm × 1,100 kg/m³ (footprint ≈ a third of the area).
            mass += area(&pos, &quads) / 3.0 * 0.02 * 1100.0 * 0.5;
        }
        let warp = warps(
            f,
            &c,
            &pos,
            &quads,
            &attach.iter().map(|a| a.map(|x| x.0)).collect::<Vec<_>>(),
        );
        out.push(Worn {
            mesh: Garment {
                name: k.word().into(),
                pos,
                quads,
                weights,
            },
            drape: Drape {
                kind: k,
                warp,
                fabric,
                mass,
                attach,
                pins,
                hems,
                seams,
                hides,
            },
        });
    }
    Ok(out)
}

/// A skirt: rings around both legs from the waist to a hem at 55 % of the thigh-to-knee span
/// below the crotch, each ring the convex hull of the body section grown by the ease.
fn skirt(f: &Figure, c: &Coords, shell: &[f64]) -> Result<Worn> {
    let (ease, fabric) = Kind::Skirt.cut();
    let radial = ease / (2.0 * std::f64::consts::PI);
    let sk = &f.skeleton;
    let knee = sk.bone("lowerleg01.L").map(|b| b.head.z).unwrap_or(0.5);
    let top = c.hip_z + 0.10;
    let hem = c.hip_z - 0.55 * (c.hip_z - knee);
    let rings = 14usize;
    let n = 48usize;
    let lower: Vec<[u32; 3]> = f
        .tris()
        .into_iter()
        .filter(|t| {
            t.iter().all(|&v| {
                matches!(
                    c.seg[v as usize],
                    Segment::Trunk | Segment::ThighL | Segment::ThighR
                )
            })
        })
        .collect();
    let mut pos = Vec::new();
    let mut prev_r = vec![0.0f64; n];
    for r in 0..rings {
        let z = top + (hem - top) * r as f64 / (rings - 1) as f64;
        let pts = crate::measure::slice(&f.positions, &lower, z.max(hem));
        let (cx, cy) = if pts.is_empty() {
            (0.0, 0.0)
        } else {
            let s = pts.iter().fold((0.0, 0.0), |a, p| (a.0 + p.0, a.1 + p.1));
            (s.0 / pts.len() as f64, s.1 / pts.len() as f64)
        };
        for (i, pr) in prev_r.iter_mut().enumerate() {
            let a = 2.0 * std::f64::consts::PI * i as f64 / n as f64;
            let (dx, dy) = (a.cos(), a.sin());
            // Support distance of the section along this direction.
            let mut d = pts
                .iter()
                .map(|p| (p.0 - cx) * dx + (p.1 - cy) * dy)
                .fold(0.0f64, f64::max);
            d += radial + shell.iter().copied().fold(0.0, f64::max).min(0.004) + fabric.thickness;
            // A skirt never narrows going down (A-line at least straight).
            d = d.max(*pr);
            *pr = d;
            pos.push(V3::new(cx + dx * d, cy + dy * d, z));
        }
    }
    let mut quads = Vec::new();
    for r in 0..rings - 1 {
        for i in 0..n {
            let a = (r * n + i) as u32;
            let b = (r * n + (i + 1) % n) as u32;
            quads.push([a, (a as usize + n) as u32, (b as usize + n) as u32, b]);
        }
    }
    // Weights: nearest skin vertex's weights, blended toward the hips (root) going down.
    let bvh = Bvh::new(&f.positions, &f.tris());
    let root = sk.index("root").unwrap_or(0);
    let mut weights = SkinWeights {
        start: vec![0],
        bone: Vec::new(),
        weight: Vec::new(),
    };
    for (i, p) in pos.iter().enumerate() {
        let near = bvh
            .nearest(*p, &|_| true)
            .map(|x| bvh.tri(x.2)[0] as usize)
            .unwrap_or(0);
        let ring = (i / n) as f64 / (rings - 1) as f64;
        // Top rings follow the skin; lower rings take more of the hips' motion.
        let to_root = 0.2 + 0.5 * ring;
        let mut acc: Vec<(u16, f64)> = f
            .weights
            .of(near)
            .map(|(b, w)| (b as u16, w * (1.0 - to_root)))
            .collect();
        match acc.iter_mut().find(|x| x.0 as usize == root) {
            Some(x) => x.1 += to_root,
            None => acc.push((root as u16, to_root)),
        }
        acc.sort_by(|a, b| b.1.total_cmp(&a.1));
        acc.truncate(8);
        let s: f64 = acc.iter().map(|x| x.1).sum();
        for (b, w) in acc {
            weights.bone.push(b);
            weights.weight.push(w / s);
        }
        weights.start.push(weights.bone.len() as u32);
    }
    let hems: Vec<Vec<u32>> = vec![
        (0..n as u32).collect(),
        ((rings - 1) * n..rings * n).map(|i| i as u32).collect(),
    ];
    let pins = hems[0].clone();
    let mass = area(&pos, &quads) * fabric.areal_density;
    // Hide the body under the skirt only where nothing else will show (none: legs show below).
    let warp = warps(f, c, &pos, &quads, &vec![None; pos.len()]);
    Ok(Worn {
        mesh: Garment {
            name: "skirt".into(),
            pos,
            quads,
            weights,
        },
        drape: Drape {
            kind: Kind::Skirt,
            warp,
            fabric,
            mass,
            attach: vec![None; rings * n],
            pins,
            hems,
            seams: Vec::new(),
            hides: Vec::new(),
        },
    })
}

/// Garment positions at a pose, from the posed (contact-corrected) skin and its normals:
/// attached vertices sit at `skin + normal · offset`; free ones are skinned and pushed out
/// of the body to the layer gap.
pub fn pose(
    w: &Worn,
    mats: &[crate::math::Xform],
    skin_posed: &[V3],
    skin_normals: &[V3],
    body: &Bvh,
) -> Vec<V3> {
    let free = skin::dqs(&w.mesh.pos, &w.mesh.weights, mats);
    let mut out: Vec<V3> = w
        .drape
        .attach
        .iter()
        .enumerate()
        .map(|(i, a)| match a {
            Some((b, off)) => skin_posed[*b as usize] + skin_normals[*b as usize] * *off,
            None => {
                let p = free[i];
                match body.nearest(p, &|_| true) {
                    Some((d, c, _)) => {
                        let inside = body.inside(p);
                        let want = LAYER_GAP + w.drape.fabric.thickness;
                        if inside || d < want {
                            let n = if inside {
                                (c - p).normalize_or(V3::Z)
                            } else {
                                (p - c).normalize_or(V3::Z)
                            };
                            c + n * want
                        } else {
                            p
                        }
                    }
                    None => p,
                }
            }
        })
        .collect();
    if w.drape.kind != Kind::Skirt {
        smooth_hems(
            &mut out,
            &w.drape.hems,
            body,
            LAYER_GAP + w.drape.fabric.thickness,
        );
    }
    out
}

/// Hem lines follow quad edges in steps; relax each hem loop along itself (four passes of
/// ½·self + ¼·neighbours) and keep it `want` above the skin.
fn smooth_hems(pos: &mut [V3], hems: &[Vec<u32>], body: &Bvh, want: f64) {
    for lp in hems {
        let n = lp.len();
        if n < 4 {
            continue;
        }
        for _ in 0..4 {
            let prev: Vec<V3> = lp.iter().map(|&i| pos[i as usize]).collect();
            for k in 0..n {
                pos[lp[k] as usize] =
                    prev[k] * 0.5 + (prev[(k + n - 1) % n] + prev[(k + 1) % n]) * 0.25;
            }
        }
        for &i in lp {
            let p = pos[i as usize];
            if let Some((d, c, _)) = body.nearest(p, &|_| true) {
                let inside = body.inside(p);
                if inside || d < want {
                    let dir = if inside {
                        (c - p).normalize_or(V3::Z)
                    } else {
                        (p - c).normalize_or(V3::Z)
                    };
                    pos[i as usize] = c + dir * want;
                }
            }
        }
    }
}

/// Skin that shows through the outfit at a pose. A hidden skin vertex shows when the ray
/// along its outward normal escapes (within 0.5 m) without meeting any garment or any other
/// skin (skin in a fold or in contact is not visible); its depth is the distance to the
/// nearest garment surface. Returns (count, deepest).
pub fn poke(
    skin_posed: &[V3],
    skin_tris: &[[u32; 3]],
    skin_normals: &[V3],
    hidden: &[bool],
    garments: &[(Vec<V3>, Vec<[u32; 3]>)],
) -> (usize, f64) {
    let bvhs: Vec<Bvh> = garments.iter().map(|(p, t)| Bvh::new(p, t)).collect();
    let body = Bvh::new(skin_posed, skin_tris);
    let mut count = 0;
    let mut worst = 0.0f64;
    for v in 0..skin_posed.len() {
        if !hidden[v] {
            continue;
        }
        // Three slightly different rays: the mesh is mirror-symmetric and a ray in the
        // mirror plane can slip between two triangles along their shared edge.
        let n = skin_normals[v];
        let o = skin_posed[v] + n * 1e-4;
        let rays = [
            n,
            (n + V3::new(2e-3, 1e-3, 0.0)).normalize_or(n),
            (n + V3::new(-1e-3, 0.0, 2e-3)).normalize_or(n),
        ];
        let blocked = |d: V3| {
            bvhs.iter().any(|b| b.first_hit(o, d, 0.5).is_some())
                || body.first_hit(o + d * 1e-3, d, 0.5).is_some()
        };
        if rays.iter().filter(|d| blocked(**d)).count() >= 2 {
            continue;
        }
        let near = bvhs
            .iter()
            .filter_map(|b| b.nearest(skin_posed[v], &|_| true).map(|x| x.0))
            .fold(f64::INFINITY, f64::min);
        if near.is_finite() {
            count += 1;
            worst = worst.max(near);
        }
    }
    (count, worst)
}
