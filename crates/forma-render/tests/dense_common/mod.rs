//! Shared helpers for the `dense_*` tests: agreement metrics and small seeded instanced scenes.
#![allow(dead_code, reason = "each test crate uses a subset of these helpers")]
#![allow(
    clippy::approx_constant,
    reason = "layout constants of the seeded test scenes; changing them changes recorded results"
)]

use forma_render::accel::xform::Affine;
use forma_render::math::{v3, V3};
use forma_render::scene::instances::{Instance, InstancedScene, MeshData};
use forma_render::scene::pack::NONE;
use forma_render::{scenes, RenderOutput};
use forma_world::film::{Light, WorldLight};
use std::sync::Arc;

/// Pixels whose largest channel differs by more than `rel` (relative), as in `tests/gpu.rs`.
pub fn beyond(a: &RenderOutput, b: &RenderOutput, rel: f32) -> usize {
    a.color
        .iter()
        .zip(&b.color)
        .filter(|(x, y)| {
            (0..3).any(|c| (x[c] - y[c]).abs() > rel * x[c].abs().max(y[c].abs()).max(1e-6))
        })
        .count()
}

/// The existing CPU↔GPU agreement tolerance (T-G1): PSNR ≥ 80 dB and ≤ 0.1 % of pixels off by
/// more than 1e-3 relative. Returns `(psnr, fraction, id pixels differing)`.
pub fn agreement(a: &RenderOutput, b: &RenderOutput) -> (f64, f64, usize) {
    let psnr = forma_render::metrics::psnr_linear(&a.color, &b.color);
    let frac = beyond(a, b, 1e-3) as f64 / a.color.len() as f64;
    let ids = a
        .object_id
        .iter()
        .zip(&b.object_id)
        .filter(|(x, y)| x != y)
        .count();
    (psnr, frac, ids)
}

pub fn agrees(psnr: f64, frac: f64, ids: usize, n: usize) -> bool {
    psnr >= 80.0 && frac <= 0.001 && ids as f64 <= 0.001 * n as f64
}

/// Deterministic generator (SplitMix64) for scene layouts.
pub struct Sm(pub u64);
impl Sm {
    pub fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    pub fn f(&mut self) -> f32 {
        (self.next() >> 40) as f32 / (1u64 << 24) as f32
    }
    pub fn range(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.f()
    }
}

pub fn mesh_data(name: &str, m: &scenes::Mesh, slot: u32) -> MeshData {
    MeshData {
        name: name.into(),
        positions: Arc::new(m.v.iter().map(|p| p.arr()).collect()),
        tris: Arc::new(m.t.clone()),
        normals: m
            .n
            .as_ref()
            .map(|n| Arc::new(n.iter().map(|p| p.arr()).collect())),
        tri_material: Arc::new(vec![slot]),
    }
}

/// A bolt-like part: hexagonal head (flat) + smooth shank, in local space around the origin.
pub fn bolt(seg: u32) -> scenes::Mesh {
    let mut head = scenes::cylinder(v3(0.0, 0.0, 0.0), 0.5, 0.3, 6);
    let shank = scenes::limb(v3(0.0, 0.0, 0.3), v3(0.0, 0.0, 1.5), 0.25, 0.22, seg, 4);
    let off = head.v.len() as u32;
    head.v.extend(&shank.v);
    head.t
        .extend(shank.t.iter().map(|t| [t[0] + off, t[1] + off, t[2] + off]));
    head.n = None;
    head
}

fn base(w: u32, h: u32, eye: V3, target: V3) -> InstancedScene {
    InstancedScene {
        frame: 0,
        meshes: vec![],
        instances: vec![],
        bindings: vec![],
        materials: vec![],
        lights: vec![],
        world: WorldLight {
            radiance: [0.05, 0.06, 0.08],
        },
        camera: scenes::camera(eye, target, 35.0, w, h),
        notes: vec![],
    }
}

pub fn sun(dir_to: V3, irr: f32) -> Light {
    let d = dir_to.norm();
    Light::Sun {
        direction: d.arr(),
        irradiance: [irr, irr * 0.97, irr * 0.9],
        angle: 0.02,
    }
}

/// Instanced scene 1: a seeded grid of rotated bolts (shared mesh, smooth shank) on a floor,
/// sun + world light. `n` bolts.
pub fn bolts(w: u32, h: u32, n: usize, seed: u64) -> InstancedScene {
    let mut s = base(w, h, v3(0.0, -9.0, 6.0), v3(0.0, 0.0, 0.3));
    s.materials
        .push(scenes::mat("floor", [0.6, 0.6, 0.58], 0.0, 0.7));
    s.materials
        .push(scenes::mat("steel", [0.75, 0.74, 0.72], 1.0, 0.35));
    s.materials
        .push(scenes::mat("brass", [0.8, 0.55, 0.25], 1.0, 0.25));
    s.meshes.push(mesh_data(
        "floor",
        &scenes::quad(v3(-8.0, -8.0, 0.0), v3(16.0, 0.0, 0.0), v3(0.0, 16.0, 0.0)),
        0,
    ));
    s.meshes.push(mesh_data("bolt", &bolt(12), 1));
    s.instances.push(Instance {
        mesh: 0,
        transform: Affine::IDENTITY,
        object_id: 1,
        binding: NONE,
        visible: true,
    });
    // Binding table: slot 1 → brass for every third bolt.
    s.bindings = vec![0, 2];
    let mut r = Sm(seed);
    let side = (n as f32).sqrt().ceil() as usize;
    for k in 0..n {
        let (i, j) = (k % side, k / side);
        let x = -6.0 + 12.0 * (i as f32 + 0.5) / side as f32 + r.range(-0.1, 0.1);
        let y = -6.0 + 12.0 * (j as f32 + 0.5) / side as f32 + r.range(-0.1, 0.1);
        let lying = r.f() < 0.4;
        let scale = r.range(0.25, 0.45);
        // Parts rest 1 mm above the floor: exactly coplanar contact faces z-fight, which no
        // renderer resolves the same way under different rounding.
        let t = if lying {
            Affine::translate(v3(x, y, 0.5 * scale + 1e-3))
                .compose(&Affine::trs(
                    V3::ZERO,
                    v3(0.0, 0.0, 1.0),
                    r.range(0.0, 6.28),
                    V3::ONE,
                ))
                .compose(&Affine::trs(
                    V3::ZERO,
                    v3(1.0, 0.0, 0.0),
                    1.5708,
                    V3::splat(scale),
                ))
        } else {
            Affine::trs(
                v3(x, y, 1e-3),
                v3(0.0, 0.0, 1.0),
                r.range(0.0, 6.28),
                V3::splat(scale),
            )
        };
        s.instances.push(Instance {
            mesh: 1,
            transform: t,
            object_id: 2 + k as u32,
            binding: if k % 3 == 0 { 0 } else { NONE },
            visible: true,
        });
    }
    s.lights.push(sun(v3(0.4, -0.5, 1.0), 3.0));
    s
}

/// Instanced scene 2: non-uniform scale and shear, smooth spheres, emissive instanced panels
/// (light table through instances), one hidden instance.
pub fn skewed(w: u32, h: u32, seed: u64) -> InstancedScene {
    let mut s = base(w, h, v3(0.5, -3.6, 2.6), v3(0.0, 0.0, 1.2));
    s.world.radiance = [0.02, 0.02, 0.025];
    s.materials
        .push(scenes::mat("wall", [0.7, 0.7, 0.7], 0.0, 0.9));
    s.materials
        .push(scenes::mat("red", [0.7, 0.2, 0.15], 0.0, 0.5));
    s.materials.push(scenes::emitter("lamp", [6.0, 5.5, 5.0]));
    s.materials
        .push(scenes::mat("gold", [0.9, 0.7, 0.3], 1.0, 0.3));
    s.meshes.push(mesh_data(
        "room",
        &scenes::box_rot(v3(-4.0, -4.0, 0.0), v3(4.0, 4.0, 5.0), 0.0),
        0,
    ));
    s.meshes.push(mesh_data(
        "sphere",
        &scenes::sphere(V3::ZERO, 1.0, 24, 12, true),
        1,
    ));
    s.meshes.push(mesh_data(
        "panel",
        &scenes::quad(v3(-0.5, -0.5, 0.0), v3(0.0, 1.0, 0.0), v3(1.0, 0.0, 0.0)),
        2,
    ));
    s.instances.push(Instance {
        mesh: 0,
        transform: Affine::IDENTITY,
        object_id: 1,
        binding: NONE,
        visible: true,
    });
    s.bindings = vec![3];
    let mut r = Sm(seed);
    for k in 0..12 {
        let a = k as f32 / 12.0 * 6.283;
        let p = v3(2.2 * a.cos(), 2.2 * a.sin(), r.range(0.6, 1.6));
        let sc = v3(r.range(0.2, 0.6), r.range(0.2, 0.6), r.range(0.3, 0.8));
        let mut t = Affine::trs(p, v3(r.f(), r.f(), 1.0), r.range(0.0, 3.0), sc);
        t.m[0][1] += 0.15; // shear
        s.instances.push(Instance {
            mesh: 1,
            transform: t,
            object_id: 10 + k,
            binding: if k % 2 == 0 { 0 } else { NONE },
            visible: k != 5,
        });
    }
    for k in 0..3 {
        let x = -1.5 + 1.5 * k as f32;
        s.instances.push(Instance {
            mesh: 2,
            transform: Affine::trs(
                v3(x, 0.0, 4.9),
                v3(1.0, 0.0, 0.0),
                3.14159,
                v3(0.8, 1.6, 1.0),
            ),
            object_id: 30 + k,
            binding: NONE,
            visible: true,
        });
    }
    s
}

/// Instanced scene 3: the same part at scales from 1e-2 to 1e2, nested in view by distance,
/// with an area light.
pub fn scales(w: u32, h: u32) -> InstancedScene {
    let mut s = base(w, h, v3(0.0, -30.0, 12.0), v3(0.0, 0.0, 2.0));
    s.materials
        .push(scenes::mat("ground", [0.5, 0.55, 0.5], 0.0, 0.8));
    s.materials
        .push(scenes::mat("part", [0.3, 0.5, 0.8], 0.2, 0.4));
    s.meshes.push(mesh_data(
        "ground",
        &scenes::quad(
            v3(-60.0, -60.0, 0.0),
            v3(120.0, 0.0, 0.0),
            v3(0.0, 120.0, 0.0),
        ),
        0,
    ));
    s.meshes.push(mesh_data("bolt", &bolt(10), 1));
    s.instances.push(Instance {
        mesh: 0,
        transform: Affine::IDENTITY,
        object_id: 1,
        binding: NONE,
        visible: true,
    });
    let sc = [0.02f32, 0.1, 0.5, 1.0, 2.5, 6.0];
    let mut x = -9.0;
    for (k, &c) in sc.iter().enumerate() {
        s.instances.push(Instance {
            mesh: 1,
            transform: Affine::trs(
                v3(x, 0.0, 1e-3 * c),
                v3(0.0, 0.0, 1.0),
                0.3 * k as f32,
                V3::splat(c),
            ),
            object_id: 2 + k as u32,
            binding: NONE,
            visible: true,
        });
        x += 1.2 * c + 1.5;
    }
    s.lights.push(sun(v3(-0.3, -0.6, 1.0), 2.5));
    s
}

/// The control: the flat scene with every vertex coordinate moved by −1, 0 or +1 ulp
/// (deterministic hash). An `f32` world coordinate is only known to ±½ ulp, so this is an
/// equally valid copy of the same scene; the flat renderer's response to it measures how
/// chaotic the scene's image is under float-level geometry changes.
pub fn shifted(scene: &forma_world::film::FrameScene) -> forma_world::film::FrameScene {
    let mut s = scene.clone();
    let mut r = Sm(0x5eed);
    for m in &mut s.meshes {
        m.positions = Arc::new(
            m.positions
                .iter()
                .map(|p| {
                    p.map(|x| {
                        let k = (r.next() % 3) as i64 - 1;
                        if x == 0.0 || k == 0 {
                            x
                        } else {
                            f32::from_bits((i64::from(x.to_bits()) + k) as u32)
                        }
                    })
                })
                .collect(),
        );
    }
    s
}

/// Per pixel·channel mean and unbiased variance over independent runs.
fn moments(runs: &[Vec<[f32; 3]>]) -> (Vec<f64>, Vec<f64>) {
    let k = runs.len() as f64;
    let n = runs[0].len() * 3;
    let mut m = vec![0.0; n];
    let mut v = vec![0.0; n];
    for r in runs {
        for (i, p) in r.iter().enumerate() {
            for c in 0..3 {
                m[3 * i + c] += f64::from(p[c]) / k;
            }
        }
    }
    for r in runs {
        for (i, p) in r.iter().enumerate() {
            for c in 0..3 {
                v[3 * i + c] += (f64::from(p[c]) - m[3 * i + c]).powi(2) / (k - 1.0);
            }
        }
    }
    (m, v)
}

/// Welch statistics between two groups of independent runs (same count `k` each): per
/// pixel·channel `z = (m_a − m_b) / √((s²_a + s²_b)/k)`.
#[derive(Debug, Clone, Copy)]
pub struct ZStats {
    /// Mean of z: a global bias shifts it (sd under H0 ≈ 1/√n).
    pub mean_z: f64,
    /// Mean of z²: a bias confined to some pixels raises it.
    pub mean_z2: f64,
    /// Standard deviation of z² over pixel·channels.
    pub sd_z2: f64,
    /// Fraction with |z| > 4.
    pub frac4: f64,
    /// Number of pixel·channels with a defined z.
    pub n: usize,
}

pub fn zstats(a: &[Vec<[f32; 3]>], b: &[Vec<[f32; 3]>]) -> ZStats {
    let k = a.len() as f64;
    let (ma, va) = moments(a);
    let (mb, vb) = moments(b);
    let mut zs = Vec::with_capacity(ma.len());
    for i in 0..ma.len() {
        let se = ((va[i] + vb[i]) / k).sqrt();
        if se <= 0.0 {
            if ma[i] != mb[i] {
                zs.push(f64::INFINITY);
            }
            continue;
        }
        zs.push((ma[i] - mb[i]) / se);
    }
    let n = zs.len();
    let mean_z = zs.iter().sum::<f64>() / n as f64;
    let mean_z2 = zs.iter().map(|z| z * z).sum::<f64>() / n as f64;
    let sd_z2 = (zs.iter().map(|z| (z * z - mean_z2).powi(2)).sum::<f64>() / n as f64).sqrt();
    let frac4 = zs.iter().filter(|z| z.abs() > 4.0).count() as f64 / n as f64;
    ZStats {
        mean_z,
        mean_z2,
        sd_z2,
        frac4,
        n,
    }
}

/// Average of runs.
pub fn avg(runs: &[Vec<[f32; 3]>]) -> Vec<[f32; 3]> {
    let k = runs.len() as f32;
    let mut out = vec![[0.0f32; 3]; runs[0].len()];
    for r in runs {
        for (o, p) in out.iter_mut().zip(r) {
            for c in 0..3 {
                o[c] += p[c] / k;
            }
        }
    }
    out
}

/// RMS difference over pixel·channels.
pub fn rms(a: &[[f32; 3]], b: &[[f32; 3]]) -> f64 {
    let n = (a.len() * 3) as f64;
    (a.iter()
        .zip(b)
        .map(|(x, y)| (0..3).map(|c| f64::from(x[c] - y[c]).powi(2)).sum::<f64>())
        .sum::<f64>()
        / n)
        .sqrt()
}
