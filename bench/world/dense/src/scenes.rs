//! Seeded dense scenes for T36 (and the `dense_*` tests): a machine of ≥ 500 moving parts with
//! repeated fasteners, a warehouse of ≥ 10⁵ instances (≥ 10⁹ instanced triangles), and a street
//! of ≥ 10⁷ unique triangles. Every scene is an `InstancedScene` plus a rigid motion per moving
//! instance (spin about a pivot and/or a constant velocity), sampled per frame by
//! [`Dense::transforms_at`].

#![allow(dead_code, reason = "shared by the bench binary and the tests")]

use std::f32::consts::PI;
use std::sync::Arc;

use forma_render::accel::xform::Affine;
use forma_render::math::{v3, V3};
use forma_render::scene::instances::{Instance, InstancedScene, MeshData};
use forma_render::scene::pack::NONE;
use forma_render::scenes::{self, Mesh};
use forma_world::film::{Light, WorldLight};

/// SplitMix64: deterministic layouts.
pub struct Rng(pub u64);
impl Rng {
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
    pub fn int(&mut self, n: u32) -> u32 {
        (self.next() % u64::from(n.max(1))) as u32
    }
}

/// Rigid motion of one instance: `T(f) = translate(vel·f) · rotate(pivot, axis, omega·f) · base`.
#[derive(Clone, Copy, Debug)]
pub struct Motion {
    pub id: u32,
    pub pivot: V3,
    pub axis: V3,
    /// Radians per frame.
    pub omega: f32,
    /// Metres per frame.
    pub vel: V3,
}

/// A dense scene with its animation.
pub struct Dense {
    pub name: &'static str,
    pub scene: InstancedScene,
    pub base: Vec<Affine>,
    pub motion: Vec<Motion>,
}

impl Dense {
    /// Transforms of every instance at `frame`.
    pub fn transforms_at(&self, frame: u32) -> Vec<Affine> {
        let mut t = self.base.clone();
        let f = frame as f32;
        for m in &self.motion {
            let r = Affine::translate(m.pivot)
                .compose(&Affine::trs(V3::ZERO, m.axis, m.omega * f, V3::ONE))
                .compose(&Affine::translate(-m.pivot));
            t[m.id as usize] = Affine::translate(m.vel * f)
                .compose(&r)
                .compose(&self.base[m.id as usize]);
        }
        t
    }

    /// The scene with its instances placed at `frame`.
    pub fn at(&self, frame: u32) -> InstancedScene {
        let mut s = self.scene.clone();
        for (i, t) in s.instances.iter_mut().zip(self.transforms_at(frame)) {
            i.transform = t;
        }
        s.frame = frame as i32;
        s
    }
}

// ----------------------------------------------------------------------------- mesh builders

fn push_quad(m: &mut Mesh, a: V3, b: V3, c: V3, d: V3) {
    let o = m.v.len() as u32;
    m.v.extend([a, b, c, d]);
    m.t.extend([[o, o + 1, o + 2], [o, o + 2, o + 3]]);
}

fn append(dst: &mut Mesh, src: &Mesh) {
    let o = dst.v.len() as u32;
    dst.v.extend(&src.v);
    dst.t
        .extend(src.t.iter().map(|t| [t[0] + o, t[1] + o, t[2] + o]));
}

/// Axis-aligned box.
pub fn cube(min: V3, max: V3) -> Mesh {
    scenes::box_rot(min, max, 0.0)
}

/// Surface of revolution about +Z from a profile of `(radius, z)` points, smooth normals.
pub fn revolve(profile: &[(f32, f32)], seg: u32) -> Mesh {
    let mut m = Mesh::default();
    let mut n = Vec::new();
    let np = profile.len();
    for (k, &(r, z)) in profile.iter().enumerate() {
        let (pr, pz) = profile[k.saturating_sub(1)];
        let (nr, nz) = profile[(k + 1).min(np - 1)];
        // Profile tangent (dr, dz) → outward normal (dz, -dr) in the (radial, z) plane.
        let (dr, dz) = (nr - pr, nz - pz);
        let l = (dr * dr + dz * dz).sqrt().max(1e-12);
        let (nrad, nzz) = (dz / l, -dr / l);
        for i in 0..seg {
            let a = 2.0 * PI * i as f32 / seg as f32;
            let (s, c) = a.sin_cos();
            m.v.push(v3(r * c, r * s, z));
            n.push(v3(nrad * c, nrad * s, nzz).norm());
        }
    }
    for k in 0..np as u32 - 1 {
        for i in 0..seg {
            let a = k * seg + i;
            let b = k * seg + (i + 1) % seg;
            m.t.push([a, b, b + seg]);
            m.t.push([a, b + seg, a + seg]);
        }
    }
    m.n = Some(n);
    m
}

/// Prism between `z0` and `z1` over a closed outline, optionally with a hole outline of the
/// same point count (caps are quad strips between the two), flat shaded.
pub fn prism(outer: &[(f32, f32)], hole: Option<&[(f32, f32)]>, z0: f32, z1: f32) -> Mesh {
    let n = outer.len();
    let mut m = Mesh::default();
    let p = |q: (f32, f32), z: f32| v3(q.0, q.1, z);
    for i in 0..n {
        let j = (i + 1) % n;
        push_quad(
            &mut m,
            p(outer[i], z0),
            p(outer[j], z0),
            p(outer[j], z1),
            p(outer[i], z1),
        );
        match hole {
            Some(h) => {
                push_quad(&mut m, p(h[j], z0), p(h[i], z0), p(h[i], z1), p(h[j], z1));
                push_quad(
                    &mut m,
                    p(outer[i], z1),
                    p(outer[j], z1),
                    p(h[j], z1),
                    p(h[i], z1),
                );
                push_quad(
                    &mut m,
                    p(outer[j], z0),
                    p(outer[i], z0),
                    p(h[i], z0),
                    p(h[j], z0),
                );
            }
            None => {
                let o = m.v.len() as u32;
                m.v.extend([p(outer[i], z1), p(outer[j], z1), v3(0.0, 0.0, z1)]);
                m.t.push([o, o + 1, o + 2]);
                let o = m.v.len() as u32;
                m.v.extend([p(outer[j], z0), p(outer[i], z0), v3(0.0, 0.0, z0)]);
                m.t.push([o, o + 1, o + 2]);
            }
        }
    }
    m
}

pub fn circle(r: f32, n: usize) -> Vec<(f32, f32)> {
    (0..n)
        .map(|i| {
            let a = 2.0 * PI * i as f32 / n as f32;
            (r * a.cos(), r * a.sin())
        })
        .collect()
}

/// Regular hexagon (across flats `2·r·cos30°`) resampled to `n` points (multiple of 6).
pub fn hexagon(r: f32, n: usize) -> Vec<(f32, f32)> {
    let per = n / 6;
    let mut out = Vec::with_capacity(n);
    for k in 0..6 {
        let a0 = PI / 3.0 * k as f32;
        let a1 = PI / 3.0 * (k + 1) as f32;
        let (p0, p1) = ((r * a0.cos(), r * a0.sin()), (r * a1.cos(), r * a1.sin()));
        for i in 0..per {
            let t = i as f32 / per as f32;
            out.push((p0.0 + (p1.0 - p0.0) * t, p0.1 + (p1.1 - p0.1) * t));
        }
    }
    out
}

/// Spur-gear outline: `teeth` trapezoid teeth, `k` samples per tooth.
pub fn gear_outline(teeth: u32, r_root: f32, r_tip: f32, k: u32) -> Vec<(f32, f32)> {
    let n = teeth * k;
    (0..n)
        .map(|i| {
            let ph = (i % k) as f32 / k as f32;
            let w = if ph < 0.15 {
                ph / 0.15
            } else if ph < 0.45 {
                1.0
            } else if ph < 0.6 {
                1.0 - (ph - 0.45) / 0.15
            } else {
                0.0
            };
            let r = r_root + (r_tip - r_root) * w;
            let a = 2.0 * PI * i as f32 / n as f32;
            (r * a.cos(), r * a.sin())
        })
        .collect()
}

/// Gear with a bore, axis +Z, faces at z = ±h/2.
pub fn gear(teeth: u32, r: f32, h: f32) -> Mesh {
    let k = 8;
    let outer = gear_outline(teeth, r * 0.9, r, k);
    let hole = circle(r * 0.2, outer.len());
    prism(&outer, Some(&hole), -h / 2.0, h / 2.0)
}

/// Hex nut (across corners `2r`), axis +Z, `h` tall, sitting on z = 0.
pub fn nut(r: f32, h: f32) -> Mesh {
    let o = hexagon(r, 36);
    let hole = circle(r * 0.5, 36);
    prism(&o, Some(&hole), 0.0, h)
}

/// Washer, sitting on z = 0.
pub fn washer(r: f32, h: f32) -> Mesh {
    prism(&circle(r, 32), Some(&circle(r * 0.5, 32)), 0.0, h)
}

/// Bolt: hex head on z ∈ [0, head], threaded shank down to z = −len (smooth), radius `r`.
/// `seg` around and `threads` thread turns give ≈ 4·seg·threads + head triangles.
pub fn bolt(r: f32, len: f32, seg: u32, threads: u32) -> Mesh {
    let head = 0.7 * r;
    let mut m = prism(&hexagon(1.7 * r, 36), None, 0.0, head);
    let mut prof = vec![(0.0, -len), (0.85 * r, -len)];
    let pitch = (len - 0.1 * len) / threads as f32;
    for t in 0..threads {
        let z = -len + 0.05 * len + t as f32 * pitch;
        prof.push((r, z + 0.25 * pitch));
        prof.push((0.85 * r, z + 0.75 * pitch));
    }
    prof.push((r, -0.02 * len));
    prof.push((r, 0.0));
    let shank = revolve(&prof, seg);
    // The head's vertices are not shared between its faces, so face normals keep it flat
    // while the shank is smooth.
    let mut nrm = vec![V3::ZERO; m.v.len()];
    for t in &m.t {
        let (a, b, c) = (m.v[t[0] as usize], m.v[t[1] as usize], m.v[t[2] as usize]);
        let n = (b - a).cross(c - a).norm();
        for &i in t {
            nrm[i as usize] = n;
        }
    }
    append(&mut m, &shank);
    nrm.extend(shank.n.unwrap_or_default());
    m.n = Some(nrm);
    m
}

pub fn mesh_data(name: &str, m: &Mesh, slot: u32) -> MeshData {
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

fn base_scene(w: u32, h: u32, eye: V3, target: V3, lens: f64) -> InstancedScene {
    InstancedScene {
        frame: 0,
        meshes: vec![],
        instances: vec![],
        bindings: vec![],
        materials: vec![],
        lights: vec![],
        world: WorldLight {
            radiance: [0.25, 0.3, 0.38],
        },
        camera: scenes::camera(eye, target, lens, w, h),
        notes: vec![],
    }
}

fn sun(dir_to: V3, irr: f32) -> Light {
    Light::Sun {
        direction: dir_to.norm().arr(),
        irradiance: [irr, irr * 0.96, irr * 0.88],
        angle: 0.0093,
    }
}

struct B {
    s: InstancedScene,
    base: Vec<Affine>,
    motion: Vec<Motion>,
}

impl B {
    fn mesh(&mut self, name: &str, m: &Mesh, slot: u32) -> u32 {
        self.s.meshes.push(mesh_data(name, m, slot));
        self.s.meshes.len() as u32 - 1
    }
    fn inst(&mut self, mesh: u32, t: Affine) -> u32 {
        let id = self.s.instances.len() as u32;
        self.s.instances.push(Instance {
            mesh,
            transform: t,
            object_id: id + 1,
            binding: NONE,
            visible: true,
        });
        self.base.push(t);
        id
    }
    fn mat(&mut self, name: &str, base: [f32; 3], metallic: f32, rough: f32) -> u32 {
        self.s
            .materials
            .push(scenes::mat(name, base, metallic, rough));
        self.s.materials.len() as u32 - 1
    }
    fn done(self, name: &'static str) -> Dense {
        Dense {
            name,
            scene: self.s,
            base: self.base,
            motion: self.motion,
        }
    }
}

impl B {
    /// A moving instance: spins about `pivot`/`axis` at `omega` rad/frame, moves at `vel`.
    fn moving(&mut self, mesh: u32, t: Affine, pivot: V3, axis: V3, omega: f32, vel: V3) -> u32 {
        let id = self.inst(mesh, t);
        self.motion.push(Motion {
            id,
            pivot,
            axis,
            omega,
            vel,
        });
        id
    }
}

fn rot_z(a: f32) -> Affine {
    Affine::trs(V3::ZERO, v3(0.0, 0.0, 1.0), a, V3::ONE)
}

/// Machine: a plate with a 6×6 grid of gear stacks; each stack (gear, shaft, 8 bolts, 8 nuts,
/// 8 washers = 26 parts) spins about its axis, neighbours in opposite directions → 936 moving
/// parts; 400 static frame bolts around the plate.
pub fn machine(w: u32, h: u32, seed: u64) -> Dense {
    let mut r = Rng(seed);
    let mut b = B {
        s: base_scene(w, h, v3(5.5, -9.0, 7.5), v3(0.0, 0.0, 0.3), 32.0),
        base: vec![],
        motion: vec![],
    };
    b.s.lights.push(sun(v3(0.5, -0.4, 1.0), 3.5));
    let m_plate = b.mat("cast", [0.35, 0.37, 0.4], 0.6, 0.55);
    let m_gear = b.mat("steel", [0.72, 0.72, 0.7], 1.0, 0.3);
    let m_bolt = b.mat("zinc", [0.8, 0.78, 0.7], 1.0, 0.4);
    let m_brass = b.mat("brass", [0.85, 0.6, 0.3], 1.0, 0.3);
    let m_shaft = b.mat("black", [0.06, 0.06, 0.07], 0.2, 0.4);
    let plate = b.mesh(
        "plate",
        &cube(v3(-7.0, -7.0, -0.4), v3(7.0, 7.0, 0.0)),
        m_plate,
    );
    let gear_m = b.mesh("gear", &gear(28, 0.95, 0.25), m_gear);
    let shaft_m = b.mesh(
        "shaft",
        &scenes::cylinder(v3(0.0, 0.0, 0.001), 0.18, 1.2, 32),
        m_shaft,
    );
    let bolt_m = b.mesh("bolt", &bolt(0.05, 0.35, 24, 8), m_bolt);
    let nut_m = b.mesh("nut", &nut(0.09, 0.07), m_brass);
    let washer_m = b.mesh("washer", &washer(0.11, 0.015), m_bolt);
    b.inst(plate, Affine::IDENTITY);
    let spacing = 2.05;
    let z_axis = v3(0.0, 0.0, 1.0);
    for gy in 0..6 {
        for gx in 0..6 {
            let c = v3(
                (gx as f32 - 2.5) * spacing,
                (gy as f32 - 2.5) * spacing,
                0.55 + 0.3 * ((gx + gy) % 2) as f32,
            );
            let dir = if (gx + gy) % 2 == 0 { 1.0 } else { -1.0 };
            let om = dir * 2.0 * PI / 100.0 * (1.0 + 0.1 * r.f());
            let phase = r.range(0.0, 2.0 * PI);
            b.moving(
                gear_m,
                Affine::translate(c).compose(&rot_z(phase)),
                c,
                z_axis,
                om,
                V3::ZERO,
            );
            b.moving(
                shaft_m,
                Affine::translate(v3(c.x, c.y, 0.0)),
                c,
                z_axis,
                om,
                V3::ZERO,
            );
            for k in 0..8 {
                let a = phase + 2.0 * PI * k as f32 / 8.0;
                let p = v3(c.x + 0.55 * a.cos(), c.y + 0.55 * a.sin(), c.z);
                let roll = rot_z(r.range(0.0, 1.0));
                let top = Affine::translate(p + v3(0.0, 0.0, 0.125 + 0.016)).compose(&roll);
                b.moving(bolt_m, top, c, z_axis, om, V3::ZERO);
                let wsh = Affine::translate(p + v3(0.0, 0.0, 0.1255)).compose(&roll);
                b.moving(washer_m, wsh, c, z_axis, om, V3::ZERO);
                let under = Affine::translate(p - v3(0.0, 0.0, 0.1255 + 0.07)).compose(&roll);
                b.moving(nut_m, under, c, z_axis, om, V3::ZERO);
            }
        }
    }
    // Static frame bolts around the plate edge.
    for k in 0..400u32 {
        let side = k / 100;
        let t = (k % 100) as f32 / 100.0 * 13.6 - 6.8;
        let p = match side {
            0 => v3(t, -6.8, 0.0),
            1 => v3(6.8, t, 0.0),
            2 => v3(-t, 6.8, 0.0),
            _ => v3(-6.8, -t, 0.0),
        };
        let tf = Affine::translate(p + v3(0.0, 0.0, 0.001)).compose(&rot_z(r.range(0.0, 1.0)));
        b.inst(bolt_m, tf);
    }
    b.done("machine")
}

/// Warehouse: 20 racks × 5 shelves × 20 open bins, 50 high-resolution bolts (4 variants of
/// ≈ 10⁴ triangles) lying in each bin → 10⁵ bolts and ≈ 1.1·10⁹ instanced triangles; 1,000
/// crates ride a conveyor down the aisle (the moving parts).
pub fn warehouse(w: u32, h: u32, seed: u64) -> Dense {
    warehouse_spaced(w, h, seed, 10.8)
}

/// The warehouse as first stated (fixture `warehouse_overlap`): racks every 5.4 m along the
/// aisle, but each is 10 m long, so racks k and k+2 (the same side) overlap by 4.6 m and their
/// shelf boxes coincide exactly there — top faces (z = 0.13 + 0.5 s), bottom faces, front and
/// back faces (x = ±2.0, ±2.8) — and each rack's end posts stand inside its neighbour's shelves.
/// Kept so the overlap finding can be reproduced; T36 uses [`warehouse`] (10.8 m, no overlap).
pub fn warehouse_overlap(w: u32, h: u32, seed: u64) -> Dense {
    warehouse_spaced(w, h, seed, 5.4)
}

fn warehouse_spaced(w: u32, h: u32, seed: u64, spacing: f32) -> Dense {
    let mut r = Rng(seed);
    let mut b = B {
        s: base_scene(w, h, v3(1.2, -30.0, 3.2), v3(-0.5, 0.0, 1.6), 24.0),
        base: vec![],
        motion: vec![],
    };
    b.s.world.radiance = [0.35, 0.38, 0.42];
    b.s.lights.push(sun(v3(0.3, -0.5, 1.0), 2.0));
    let m_floor = b.mat("concrete", [0.45, 0.45, 0.43], 0.0, 0.8);
    let m_rack = b.mat("rack", [0.15, 0.25, 0.6], 0.3, 0.5);
    let m_bin = b.mat("bin", [0.75, 0.45, 0.1], 0.0, 0.6);
    let m_crate = b.mat("crate", [0.6, 0.45, 0.28], 0.0, 0.7);
    let steel = [
        b.mat("zinc", [0.8, 0.78, 0.7], 1.0, 0.35),
        b.mat("black", [0.1, 0.1, 0.11], 0.5, 0.4),
        b.mat("brass", [0.85, 0.6, 0.3], 1.0, 0.3),
        b.mat("steel", [0.65, 0.65, 0.66], 1.0, 0.25),
    ];
    let floor = b.mesh(
        "floor",
        &scenes::quad(
            v3(-30.0, -40.0, 0.0),
            v3(60.0, 0.0, 0.0),
            v3(0.0, 80.0, 0.0),
        ),
        m_floor,
    );
    b.inst(floor, Affine::IDENTITY);
    // Rack: 4 posts + 5 shelves, 10 m long, 0.8 m deep, 2.5 m tall.
    let mut rack = Mesh::default();
    for &x in &[-5.0f32, 4.95] {
        for &y in &[0.0f32, 0.75] {
            append(&mut rack, &cube(v3(x, y, 0.0), v3(x + 0.05, y + 0.05, 2.6)));
        }
    }
    for s in 0..5 {
        let z = 0.1 + 0.5 * s as f32;
        append(&mut rack, &cube(v3(-5.0, 0.0, z), v3(5.0, 0.8, z + 0.03)));
    }
    let rack_m = b.mesh("rack", &rack, m_rack);
    // Open bin: floor + 4 walls (inner 0.44 × 0.7 × 0.15).
    let mut bin = Mesh::default();
    append(&mut bin, &cube(v3(0.0, 0.0, 0.0), v3(0.46, 0.72, 0.01)));
    append(&mut bin, &cube(v3(0.0, 0.0, 0.01), v3(0.46, 0.01, 0.16)));
    append(&mut bin, &cube(v3(0.0, 0.71, 0.01), v3(0.46, 0.72, 0.16)));
    append(&mut bin, &cube(v3(0.0, 0.01, 0.01), v3(0.01, 0.71, 0.16)));
    append(&mut bin, &cube(v3(0.45, 0.01, 0.01), v3(0.46, 0.71, 0.16)));
    let bin_m = b.mesh("bin", &bin, m_bin);
    let bolts: Vec<u32> = (0..4)
        .map(|k| {
            let m = bolt(0.012 + 0.002 * k as f32, 0.09 + 0.02 * k as f32, 48, 52);
            b.mesh(&format!("bolt{k}"), &m, steel[k])
        })
        .collect();
    let crate_m = b.mesh(
        "crate",
        &cube(v3(-0.3, -0.3, 0.0), v3(0.3, 0.3, 0.45)),
        m_crate,
    );
    let x_axis = v3(1.0, 0.0, 0.0);
    for rk in 0..20 {
        // Racks run along y (rack-local x), 0.8 m deep (rack-local y → world −x), lining an
        // aisle x ∈ (−2, 2): left racks span x ∈ [−2.8, −2], right ones [2, 2.8].
        let ox = if rk % 2 == 0 { -2.0 } else { 2.8 };
        // 10 m racks `spacing` apart along the aisle (10.8 in T36: 0.8 m gaps; the fixture's
        // 5.4 overlaps neighbouring racks by 4.6 m, see `warehouse_overlap`).
        let oy = -27.0 + (rk / 2) as f32 * spacing;
        let rack_t = Affine::translate(v3(ox, oy, 0.0)).compose(&rot_z(PI / 2.0));
        b.inst(rack_m, rack_t);
        for s in 0..5 {
            let z = 0.13 + 0.5 * s as f32;
            for k in 0..20 {
                let y = -4.95 + 0.495 * k as f32;
                // Bin in rack-local coordinates (x along the rack, y across).
                let bin_local = Affine::translate(v3(y, 0.04, z));
                let bin_t = rack_t.compose(&bin_local);
                b.inst(bin_m, bin_t);
                let v = r.int(4) as usize;
                for i in 0..5 {
                    for j in 0..10 {
                        let p = v3(0.05 + 0.088 * i as f32, 0.04 + 0.068 * j as f32, 0.034);
                        let t = bin_t
                            .compose(&Affine::translate(p))
                            .compose(&rot_z(r.range(-0.3, 0.3) + PI / 2.0))
                            .compose(&Affine::trs(V3::ZERO, x_axis, PI / 2.0, V3::ONE));
                        b.inst(bolts[v], t);
                    }
                }
            }
        }
    }
    // Conveyor: 1,000 crates in a 2 × 500 queue moving +y along the aisle.
    for k in 0..1000 {
        let y = -38.0 + 0.75 * (k / 2) as f32;
        let x = -0.35 + 0.7 * (k % 2) as f32;
        let t = Affine::translate(v3(x, y, 0.002)).compose(&rot_z(r.range(-0.1, 0.1)));
        b.moving(
            crate_m,
            t,
            V3::ZERO,
            v3(0.0, 0.0, 1.0),
            0.0,
            v3(0.0, 0.03, 0.0),
        );
    }
    b.done("warehouse")
}

/// One building: a box body with a seeded grid of framed, mullioned windows and railed
/// balconies (unique triangles), footprint `w × d`, `floors` storeys of 3 m, on z = 0.
fn building(r: &mut Rng, w: f32, d: f32, floors: u32) -> Mesh {
    let mut m = Mesh::default();
    let hgt = 3.0 * floors as f32;
    append(&mut m, &cube(v3(0.0, 0.0, 0.0), v3(w, d, hgt)));
    let cols_w = (w / r.range(1.0, 1.4)).floor().max(1.0) as u32;
    let cols_d = (d / r.range(1.0, 1.4)).floor().max(1.0) as u32;
    let jitter = r.range(0.0, 0.02);
    let balcony_every = 2 + r.int(2);
    for f in 0..floors {
        let z0 = 3.0 * f as f32 + 0.9;
        let wh = r.range(1.2, 1.6);
        for face in 0..4 {
            let (len, cols) = if face % 2 == 0 {
                (w, cols_w)
            } else {
                (d, cols_d)
            };
            let cw = len / cols as f32;
            // Facade coordinates (u along the face, v up, depth out of the wall) → world.
            let to = |a0: f32, b0: f32, a1: f32, b1: f32, d0: f32, d1: f32| match face {
                0 => (v3(a0, -d1, b0), v3(a1, -d0, b1)),
                1 => (v3(w + d0, a0, b0), v3(w + d1, a1, b1)),
                2 => (v3(w - a1, d + d0, b0), v3(w - a0, d + d1, b1)),
                _ => (v3(-d1, d - a1, b0), v3(-d0, d - a0, b1)),
            };
            for c in 0..cols {
                let ww = cw * r.range(0.45, 0.7);
                let u0 = cw * c as f32 + (cw - ww) / 2.0 + r.range(-jitter, jitter);
                let um = u0 + ww / 2.0;
                let vm = z0 + wh * 0.6;
                let parts = [
                    (u0, z0, u0 + ww, z0 + 0.06, 0.0, 0.08),
                    (u0, z0 + wh - 0.06, u0 + ww, z0 + wh, 0.0, 0.08),
                    (u0, z0 + 0.06, u0 + 0.06, z0 + wh - 0.06, 0.0, 0.08),
                    (
                        u0 + ww - 0.06,
                        z0 + 0.06,
                        u0 + ww,
                        z0 + wh - 0.06,
                        0.0,
                        0.08,
                    ),
                    (u0 - 0.05, z0 - 0.08, u0 + ww + 0.05, z0, 0.0, 0.15),
                    (
                        u0 + 0.06,
                        z0 + 0.06,
                        u0 + ww - 0.06,
                        z0 + wh - 0.06,
                        0.0,
                        0.02,
                    ),
                    (um - 0.02, z0 + 0.06, um + 0.02, z0 + wh - 0.06, 0.02, 0.05),
                    (u0 + 0.06, vm - 0.02, u0 + ww - 0.06, vm + 0.02, 0.02, 0.05),
                ];
                for (a0, b0, a1, b1, d0, d1) in parts {
                    let (p0, p1) = to(a0, b0, a1, b1, d0, d1);
                    append(&mut m, &cube(p0, p1));
                }
                if face % 2 == 0 && f % balcony_every == 1 {
                    let (p0, p1) = to(u0 - 0.2, z0 - 0.3, u0 + ww + 0.2, z0 - 0.15, 0.16, 1.0);
                    append(&mut m, &cube(p0, p1));
                    for k in 0..6 {
                        let ub = u0 - 0.15 + (ww + 0.3) * k as f32 / 5.0;
                        let (p0, p1) = to(ub, z0 - 0.15, ub + 0.03, z0 + 0.75, 0.9, 0.93);
                        append(&mut m, &cube(p0, p1));
                    }
                }
            }
        }
    }
    m
}

/// Street: a 600 m road with sidewalks lined by two rows of unique buildings (≥ 10⁷ unique
/// triangles in total), 300 instanced cars (4 variants) driving along it (the moving parts).
pub fn street(w: u32, h: u32, seed: u64) -> Dense {
    let mut r = Rng(seed);
    let mut b = B {
        s: base_scene(w, h, v3(3.0, -292.0, 4.0), v3(-2.0, -190.0, 12.0), 20.0),
        base: vec![],
        motion: vec![],
    };
    b.s.world.radiance = [0.4, 0.45, 0.55];
    b.s.lights.push(sun(v3(-0.4, -0.3, 0.8), 3.0));
    let m_road = b.mat("asphalt", [0.08, 0.08, 0.09], 0.0, 0.85);
    let m_walk = b.mat("paving", [0.5, 0.48, 0.45], 0.0, 0.8);
    let facades = [
        b.mat("plaster", [0.75, 0.7, 0.62], 0.0, 0.8),
        b.mat("brick", [0.55, 0.28, 0.2], 0.0, 0.85),
        b.mat("stone", [0.6, 0.6, 0.58], 0.0, 0.7),
        b.mat("paint", [0.35, 0.45, 0.55], 0.0, 0.6),
    ];
    let car_mats = [
        b.mat("red", [0.6, 0.05, 0.04], 0.6, 0.25),
        b.mat("white", [0.85, 0.85, 0.85], 0.4, 0.3),
        b.mat("blue", [0.05, 0.12, 0.45], 0.6, 0.25),
        b.mat("grey", [0.3, 0.3, 0.32], 0.8, 0.3),
    ];
    let road = b.mesh(
        "road",
        &scenes::quad(
            v3(-6.0, -310.0, 0.0),
            v3(12.0, 0.0, 0.0),
            v3(0.0, 620.0, 0.0),
        ),
        m_road,
    );
    b.inst(road, Affine::IDENTITY);
    let walk = b.mesh(
        "walk",
        &cube(v3(-1.5, -310.0, 0.0), v3(1.5, 310.0, 0.15)),
        m_walk,
    );
    b.inst(walk, Affine::translate(v3(-7.5, 0.0, 0.0)));
    b.inst(walk, Affine::translate(v3(7.5, 0.0, 0.0)));
    for side in 0..2 {
        let mut y = -300.0;
        for k in 0..100 {
            let wd = r.range(12.0, 18.0);
            let dp = r.range(10.0, 14.0);
            let floors = 12 + r.int(33);
            let m = building(&mut r, wd, dp, floors);
            let mi = b.mesh(&format!("bldg{side}_{k}"), &m, facades[r.int(4) as usize]);
            // Facade 0 (local y = 0, the windowed front) faces the road on both sides.
            let t = if side == 0 {
                Affine::translate(v3(-9.0, y, 0.0)).compose(&rot_z(PI / 2.0))
            } else {
                Affine::translate(v3(9.0, y + wd, 0.0)).compose(&rot_z(-PI / 2.0))
            };
            b.inst(mi, t);
            y += wd + r.range(0.2, 1.5);
            if y > 290.0 {
                break;
            }
        }
    }
    let cars: Vec<u32> = (0..4)
        .map(|k| {
            let mut c = Mesh::default();
            let l = 4.0 + 0.3 * k as f32;
            append(
                &mut c,
                &cube(v3(-l / 2.0, -0.9, 0.3), v3(l / 2.0, 0.9, 1.0)),
            );
            append(
                &mut c,
                &cube(v3(-l / 4.0, -0.8, 1.0), v3(l / 4.0 + 0.2, 0.8, 1.5)),
            );
            for &(x, y) in &[(1.0f32, 1.0f32), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
                let mut wh = scenes::cylinder(V3::ZERO, 0.32, 0.25, 24);
                let t = Affine::translate(v3(x * l / 3.0, y * 0.78, 0.33))
                    .compose(&Affine::trs(V3::ZERO, v3(1.0, 0.0, 0.0), PI / 2.0, V3::ONE))
                    .compose(&Affine::translate(v3(0.0, 0.0, -0.125)));
                for p in &mut wh.v {
                    *p = t.point(*p);
                }
                append(&mut c, &wh);
            }
            b.mesh(&format!("car{k}"), &c, car_mats[k])
        })
        .collect();
    for k in 0..300 {
        let lane = k % 4;
        let dir = if lane < 2 { 1.0 } else { -1.0 };
        let x = [-4.3, -1.6, 1.6, 4.3][lane];
        let y = -280.0 + 560.0 * r.f();
        let t = Affine::translate(v3(x, y, 0.0)).compose(&rot_z(if dir > 0.0 {
            PI / 2.0
        } else {
            -PI / 2.0
        }));
        let v = v3(0.0, dir * r.range(0.15, 0.3), 0.0);
        b.moving(
            cars[r.int(4) as usize],
            t,
            V3::ZERO,
            v3(0.0, 0.0, 1.0),
            0.0,
            v,
        );
    }
    b.done("street")
}

/// By name: `machine`, `warehouse`, `street`.
pub fn by_name(name: &str, w: u32, h: u32, seed: u64) -> Option<Dense> {
    Some(match name {
        "machine" => machine(w, h, seed),
        "warehouse" => warehouse(w, h, seed),
        "warehouse_overlap" => warehouse_overlap(w, h, seed),
        "street" => street(w, h, seed),
        _ => return None,
    })
}
