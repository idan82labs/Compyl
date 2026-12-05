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
            "shirt" | "long-sleeve" | "longsleeve" | "blouse" => Kind::Shirt,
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
    for _ in 0..2 {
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
        let mut attach = Vec::with_capacity(ids.len());
        let mut pos = Vec::with_capacity(ids.len());
        for &b in &ids {
            let off =
                (radial + fabric.thickness).max(shell[b as usize] + LAYER_GAP + fabric.thickness);
            attach.push(Some((b, off)));
            pos.push(f.positions[b as usize] + normals[b as usize] * off);
        }
        for &b in &ids {
            let i = map[b as usize] as usize;
            if let Some((_, off)) = attach[i] {
                shell[b as usize] = shell[b as usize].max(off);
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
        out.push(Worn {
            mesh: Garment {
                name: k.word().into(),
                pos,
                quads,
                weights,
            },
            drape: Drape {
                kind: k,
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
    Ok(Worn {
        mesh: Garment {
            name: "skirt".into(),
            pos,
            quads,
            weights,
        },
        drape: Drape {
            kind: Kind::Skirt,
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
    w.drape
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
        .collect()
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
