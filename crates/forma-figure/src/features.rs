//! Eyes, teeth and tongue as their own meshes with their own materials.
//!
//! - **Eyes**: the asset family's high-poly eye proxy (fitted through its `.mhclo` data) has
//!   two shells per eye: an eyeball and a larger cornea shell that bulges in front of it. The
//!   eyeball's faces are split by their angle from the gaze axis into pupil (≤ 10°, a 4 mm
//!   pupil on a 24 mm globe), iris (≤ 27°), limbal ring (27–30°, the iris is 11.8 mm
//!   across; Bekerman et al. 2014 give 11.6–12.0 mm) and sclera. The cornea shell is a clear
//!   coat (transmission 1, IOR 1.376, Gullstrand). Iris colour by melanin (light: blue/grey
//!   from stromal scattering; more melanin: green, hazel, brown).
//! - **Teeth and tongue**: the base mesh's helper groups (`helper-upper-teeth`,
//!   `helper-lower-teeth`, `helper-tongue`), morphed with the body; upper teeth follow the
//!   head bone, lower teeth and tongue the jaw.
//! - **Wet line**: skin within 2.5 mm of the eyeball (the lid margins) gets a wet material
//!   (roughness 0.08) — the tear meniscus.

use crate::clothes::Garment;
use crate::figure::{Figure, Prep};
use crate::math::V3;
use crate::rig::SkinWeights;
use crate::rng::Rng;
use crate::Result;

/// A material for a part, in the subset both the engine and the bridge carry.
#[derive(Clone, Debug, PartialEq)]
pub struct Look {
    pub name: String,
    /// Display sRGB.
    pub srgb: [f64; 3],
    pub roughness: f64,
    /// Subsurface weight (Principled), 0 … 1.
    pub subsurface: f64,
    /// Subsurface mean free path per channel, metres (Principled "radius").
    pub subsurface_radius: [f64; 3],
    /// 1 = clear (glass-like); the engine's renderer has no transmission and skips these.
    pub transmission: f64,
    pub ior: f64,
}

impl Look {
    pub fn plain(name: &str, srgb: [f64; 3], roughness: f64) -> Look {
        Look {
            name: name.into(),
            srgb,
            roughness,
            subsurface: 0.0,
            subsurface_radius: [0.0; 3],
            transmission: 0.0,
            ior: 1.45,
        }
    }
}

/// A rigid or skinned part with per-face materials.
#[derive(Clone, Debug)]
pub struct Part {
    pub mesh: Garment,
    pub face_material: Vec<u8>,
    pub looks: Vec<Look>,
}

/// Iris colours by name: display sRGB [estimated from photographs' mean iris colour].
pub const IRIS: [(&str, [f64; 3]); 7] = [
    ("blue", [0.33, 0.47, 0.62]),
    ("grey", [0.47, 0.51, 0.53]),
    ("green", [0.36, 0.45, 0.30]),
    ("hazel", [0.45, 0.36, 0.20]),
    ("light_brown", [0.43, 0.27, 0.13]),
    ("brown", [0.30, 0.17, 0.08]),
    ("dark_brown", [0.16, 0.09, 0.05]),
];

/// Iris colour for a word, or sampled: darker skin (melanin fraction `skin`) gives brown
/// eyes; lighter skin a spread over all colours.
pub fn iris(word: Option<&str>, skin: f64, seed: u64) -> Option<(&'static str, [f64; 3])> {
    if let Some(w) = word {
        return IRIS.iter().find(|x| x.0 == w).copied();
    }
    let mut rng = Rng::stream(seed, 13);
    let u = rng.uniform();
    // Share of non-brown eyes falls with skin melanin.
    let light = (0.6 * (1.0 - skin / 0.12)).clamp(0.0, 0.6);
    let i = if u < light {
        (u / light * 4.0) as usize
    } else if u < light + (1.0 - light) * 0.5 {
        5
    } else if skin > 0.15 {
        6
    } else {
        4
    };
    IRIS.get(i.min(6)).copied()
}

fn components(n: usize, quads: &[[u32; 4]]) -> Vec<usize> {
    let mut p: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for q in quads {
        for k in 1..4 {
            let (a, b) = (find(&mut p, q[0] as usize), find(&mut p, q[k] as usize));
            p[a] = b;
        }
    }
    (0..n).map(|v| find(&mut p, v)).collect()
}

/// The eyes with pupil, iris, limbus, sclera and cornea materials.
pub fn eyes(prep: &Prep, f: &Figure, iris_srgb: [f64; 3]) -> Result<Part> {
    let g = crate::clothes::eyes(prep, f)?;
    let comp = components(g.pos.len(), &g.quads);
    let mut count: std::collections::BTreeMap<usize, usize> = Default::default();
    for &c in &comp {
        *count.entry(c).or_insert(0) += 1;
    }
    // Per eye: the shell with fewer vertices is the cornea. Pair shells by side (x sign).
    let mut shells: Vec<(usize, usize, f64)> = count
        .iter()
        .map(|(&c, &n)| {
            let x = (0..g.pos.len())
                .filter(|&v| comp[v] == c)
                .map(|v| g.pos[v].x)
                .sum::<f64>()
                / n as f64;
            (c, n, x)
        })
        .collect();
    shells.sort_by(|a, b| a.2.total_cmp(&b.2).then(a.1.cmp(&b.1)));
    // Per eyeball: the gaze axis is the eye bone (head → tail); the asset's iris is a shallow
    // dish around it whose rim (the limbus ridge) is where the faces stand farthest forward.
    let mut ball_axis: std::collections::BTreeMap<usize, (V3, V3, f64)> = Default::default();
    let mut cornea = std::collections::BTreeSet::new();
    for side in [true, false] {
        let mine: Vec<&(usize, usize, f64)> =
            shells.iter().filter(|s| (s.2 > 0.0) == side).collect();
        if mine.len() < 2 {
            continue;
        }
        let ball = mine.iter().max_by_key(|s| s.1).map(|s| s.0).unwrap_or(0);
        for s in &mine {
            if s.0 != ball {
                cornea.insert(s.0);
            }
        }
        let Some(bone) = f.skeleton.bone(if side { "eye.L" } else { "eye.R" }) else {
            continue;
        };
        let axis = (bone.tail - bone.head).normalize_or(-V3::Y);
        let ridge = g
            .quads
            .iter()
            .filter(|q| comp[q[0] as usize] == ball)
            .map(|q| {
                let d = q.iter().fold(V3::ZERO, |s, &v| s + g.pos[v as usize]) / 4.0 - bone.head;
                let along = d.dot(axis);
                ((d - axis * along).length(), along)
            })
            .filter(|x| x.0 < 0.01)
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .map(|x| x.0)
            .unwrap_or(0.0055)
            .max(0.004);
        ball_axis.insert(ball, (bone.head, axis, ridge));
    }
    let looks = vec![
        Look::plain("sclera", [0.86, 0.83, 0.79], 0.35),
        Look::plain("iris", iris_srgb, 0.5),
        Look::plain("limbus", iris_srgb.map(|c| c * 0.45), 0.5),
        Look::plain("pupil", [0.02, 0.02, 0.02], 0.5),
        Look {
            transmission: 1.0,
            ior: 1.376,
            ..Look::plain("cornea", [1.0, 1.0, 1.0], 0.0)
        },
    ];
    let face_material = g
        .quads
        .iter()
        .map(|q| {
            let c = comp[q[0] as usize];
            if cornea.contains(&c) {
                return 4u8;
            }
            let Some((centre, axis, ridge)) = ball_axis.get(&c) else {
                return 0;
            };
            let d = q.iter().fold(V3::ZERO, |s, &v| s + g.pos[v as usize]) / 4.0 - *centre;
            if d.dot(*axis) < 0.0 {
                return 0;
            }
            let r = (d - *axis * d.dot(*axis)).length() / ridge;
            match r {
                x if x <= 0.34 => 3,
                x if x <= 0.9 => 1,
                x if x <= 1.08 => 2,
                _ => 0,
            }
        })
        .collect();
    Ok(Part {
        mesh: g,
        face_material,
        looks,
    })
}

/// Teeth and tongue from the base mesh's helper groups.
pub fn mouth(prep: &Prep, f: &Figure) -> Result<Part> {
    let base = &prep.assets.base;
    let head = f.skeleton.index("head").unwrap_or(0);
    let jaw = f.skeleton.index("jaw").unwrap_or(head);
    let mut map = vec![u32::MAX; base.positions.len()];
    let mut ids: Vec<u32> = Vec::new();
    let mut bone_of: Vec<usize> = Vec::new();
    let mut quads = Vec::new();
    let mut face_material = Vec::new();
    for (group, bone, mat) in [
        ("helper-upper-teeth", head, 0u8),
        ("helper-lower-teeth", jaw, 0),
        ("helper-tongue", jaw, 1),
    ] {
        for fi in base.group_faces(group) {
            let face = &base.faces[fi];
            let mut q = [0u32; 4];
            for (k, qk) in q.iter_mut().enumerate() {
                let v = face.v[k.min(face.n as usize - 1)] as usize;
                if map[v] == u32::MAX {
                    map[v] = ids.len() as u32;
                    ids.push(v as u32);
                    bone_of.push(bone);
                }
                *qk = map[v];
            }
            quads.push(q);
            face_material.push(mat);
        }
    }
    if quads.is_empty() {
        return Err(crate::FigError::Assets(
            "base mesh has no teeth or tongue helpers".into(),
        ));
    }
    let pos = ids.iter().map(|&i| f.base_positions[i as usize]).collect();
    let weights = SkinWeights {
        start: (0..=ids.len() as u32).collect(),
        bone: bone_of.iter().map(|&b| b as u16).collect(),
        weight: vec![1.0; ids.len()],
    };
    Ok(Part {
        mesh: Garment {
            name: "mouth".into(),
            pos,
            quads,
            weights,
        },
        face_material,
        looks: vec![
            Look {
                subsurface: 0.1,
                subsurface_radius: [0.0008, 0.0006, 0.0004],
                ..Look::plain("teeth", [0.90, 0.87, 0.78], 0.25)
            },
            Look {
                subsurface: 0.3,
                subsurface_radius: [0.002, 0.0008, 0.0005],
                ..Look::plain("tongue", [0.72, 0.36, 0.37], 0.4)
            },
        ],
    })
}

/// Body vertices of the lid margins: skin within `d` of an eyeball (the wet line).
pub fn wet_line(f: &Figure, eyes: &Part, d: f64) -> Vec<bool> {
    let balls: Vec<V3> = eyes
        .mesh
        .quads
        .iter()
        .zip(&eyes.face_material)
        .filter(|(_, m)| **m != 4)
        .flat_map(|(q, _)| q.iter().map(|&v| eyes.mesh.pos[v as usize]))
        .collect();
    let grid = crate::clothes::Grid::new(&balls, 0.01);
    f.positions
        .iter()
        .map(|p| {
            grid.nearest(&balls, *p, 1)
                .is_some_and(|i| (balls[i as usize] - *p).length() < d)
        })
        .collect()
}
