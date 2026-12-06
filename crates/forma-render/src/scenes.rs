//! Built-in test scenes as `FrameScene`s: the R8 spike scenes (Cornell box, posed character)
//! and one "studio" scene per light kind. Used by tests, `forma-render demo` and evidence.

use std::f32::consts::PI;
use std::sync::Arc;

use forma_world::film::{
    FilmCamera, FrameMesh, FrameScene, Light, Projection, SurfaceMaterial, WorldLight,
};
use forma_world::math::{Pose, V3 as D3};
use forma_world::types::Provenance;

use crate::math::{onb, v3, V3};

/// Names accepted by [`by_name`].
pub const NAMES: &[&str] = &[
    "cornell",
    "character",
    "sun",
    "point",
    "spot",
    "area",
    "ellipse",
    "world",
    "furnace",
];

/// Build a named scene at `w`×`h`.
pub fn by_name(name: &str, w: u32, h: u32) -> Option<FrameScene> {
    Some(match name {
        "cornell" => cornell(w, h),
        "character" => character(w, h, 0.0),
        "sun" | "point" | "spot" | "area" | "ellipse" | "world" => studio(name, w, h),
        "furnace" => furnace(w, h),
        _ => return None,
    })
}

/// Triangle mesh under construction (world space).
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub v: Vec<V3>,
    pub t: Vec<[u32; 3]>,
    /// Per-vertex normals for smooth shading.
    pub n: Option<Vec<V3>>,
}

pub fn quad(p: V3, u: V3, w: V3) -> Mesh {
    Mesh {
        v: vec![p, p + u, p + u + w, p + w],
        t: vec![[0, 1, 2], [0, 2, 3]],
        n: None,
    }
}

/// Axis-aligned box (min, max) rotated by `rot` radians about +Z through its centre.
pub fn box_rot(min: V3, max: V3, rot: f32) -> Mesh {
    let c = (min + max) * 0.5;
    let (s, co) = rot.sin_cos();
    let mut v = vec![];
    for i in 0..8 {
        let p = v3(
            if i & 1 == 0 { min.x } else { max.x },
            if i & 2 == 0 { min.y } else { max.y },
            if i & 4 == 0 { min.z } else { max.z },
        );
        let d = p - c;
        v.push(c + v3(d.x * co - d.y * s, d.x * s + d.y * co, d.z));
    }
    let f = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let mut t = vec![];
    for q in f {
        t.push([q[0], q[1], q[2]]);
        t.push([q[0], q[2], q[3]]);
    }
    Mesh { v, t, n: None }
}

/// Ellipsoid with semi-axes `r` along the frame axes; smooth normals when `smooth`.
pub fn ellipsoid(c: V3, r: V3, frame: (V3, V3, V3), nu: u32, nv: u32, smooth: bool) -> Mesh {
    let mut m = Mesh::default();
    let mut nrm = Vec::new();
    for j in 0..=nv {
        let th = PI * j as f32 / nv as f32;
        for i in 0..nu {
            let ph = 2.0 * PI * i as f32 / nu as f32;
            let l = v3(
                th.sin() * ph.cos() * r.x,
                th.sin() * ph.sin() * r.y,
                th.cos() * r.z,
            );
            m.v.push(c + frame.0 * l.x + frame.1 * l.y + frame.2 * l.z);
            let g = v3(l.x / (r.x * r.x), l.y / (r.y * r.y), l.z / (r.z * r.z));
            nrm.push((frame.0 * g.x + frame.1 * g.y + frame.2 * g.z).norm());
        }
    }
    for j in 0..nv {
        for i in 0..nu {
            let a = j * nu + i;
            let b = j * nu + (i + 1) % nu;
            let cc = (j + 1) * nu + i;
            let d = (j + 1) * nu + (i + 1) % nu;
            // Wound so the geometric normal points outward (Cycles flips shading normals of
            // back faces, so the winding must agree with the vertex normals).
            if j != 0 {
                m.t.push([a, d, b]);
            }
            if j != nv - 1 {
                m.t.push([a, cc, d]);
            }
        }
    }
    if smooth {
        m.n = Some(nrm);
    }
    m
}

pub fn sphere(c: V3, r: f32, nu: u32, nv: u32, smooth: bool) -> Mesh {
    ellipsoid(
        c,
        V3::splat(r),
        (v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0)),
        nu,
        nv,
        smooth,
    )
}

/// Tapered open cylinder from `a` (radius `ra`) to `b` (radius `rb`).
pub fn limb(a: V3, b: V3, ra: f32, rb: f32, nu: u32, nv: u32) -> Mesh {
    let ax = (b - a).norm();
    let (t, s) = onb(ax);
    let mut m = Mesh::default();
    for j in 0..=nv {
        let f = j as f32 / nv as f32;
        let c = a + (b - a) * f;
        let r = ra + (rb - ra) * f;
        for i in 0..nu {
            let ph = 2.0 * PI * i as f32 / nu as f32;
            m.v.push(c + t * (r * ph.cos()) + s * (r * ph.sin()));
        }
    }
    for j in 0..nv {
        for i in 0..nu {
            let a0 = j * nu + i;
            let b0 = j * nu + (i + 1) % nu;
            m.t.push([a0, b0, b0 + nu]);
            m.t.push([a0, b0 + nu, a0 + nu]);
        }
    }
    m
}

/// Closed cylinder along +Z.
pub fn cylinder(c: V3, r: f32, h: f32, nu: u32) -> Mesh {
    let mut m = limb(c, c + v3(0.0, 0.0, h), r, r, nu, 1);
    let base = m.v.len() as u32;
    m.v.push(c);
    m.v.push(c + v3(0.0, 0.0, h));
    for i in 0..nu {
        let n = (i + 1) % nu;
        m.t.push([base, n, i]);
        m.t.push([base + 1, nu + i, nu + n]);
    }
    m
}

/// Scene under construction.
pub struct Builder {
    pub scene: FrameScene,
}

/// Principled-subset material shorthand.
pub fn mat(name: &str, base: [f32; 3], metallic: f32, roughness: f32) -> SurfaceMaterial {
    SurfaceMaterial {
        name: name.into(),
        base_color: base,
        metallic,
        roughness,
        emission: [0.0; 3],
        how: Provenance::Exact,
        inputs: None,
    }
}

/// Emitter with a black base.
pub fn emitter(name: &str, radiance: [f32; 3]) -> SurfaceMaterial {
    SurfaceMaterial {
        name: name.into(),
        base_color: [0.0; 3],
        metallic: 0.0,
        roughness: 1.0,
        emission: radiance,
        how: Provenance::Exact,
        inputs: None,
    }
}

impl Builder {
    pub fn new(camera: FilmCamera) -> Builder {
        Builder {
            scene: FrameScene {
                frame: 0,
                meshes: vec![],
                materials: vec![],
                lights: vec![],
                world: WorldLight { radiance: [0.0; 3] },
                camera,
                notes: vec![],
                images: vec![],
                environment: None,
                render_hints: None,
            },
        }
    }
    pub fn mat(&mut self, m: SurfaceMaterial) -> u32 {
        self.scene.materials.push(m);
        self.scene.materials.len() as u32 - 1
    }
    /// Add a mesh; `topology_key` defaults to the mesh index.
    pub fn add(&mut self, name: &str, m: &Mesh, mat: u32, object_id: u32) -> usize {
        let k = self.scene.meshes.len();
        self.scene.meshes.push(FrameMesh {
            name: name.into(),
            object_id,
            positions: Arc::new(m.v.iter().map(|p| p.arr()).collect()),
            tris: Arc::new(m.t.clone()),
            normals: m
                .n
                .as_ref()
                .map(|n| Arc::new(n.iter().map(|p| p.arr()).collect())),
            tri_material: Arc::new(vec![mat]),
            topology_key: 0x5eed_0000 + k as u64,
            deforming: false,
            surface: None,
        });
        k
    }
}

fn d3(v: V3) -> D3 {
    D3::new(f64::from(v.x), f64::from(v.y), f64::from(v.z))
}

/// Camera at `eye` looking at `target` with a given lens.
pub fn camera(eye: V3, target: V3, lens_mm: f64, w: u32, h: u32) -> FilmCamera {
    let mut c = FilmCamera::look_at(d3(eye), d3(target), [w, h]);
    c.lens_mm = lens_mm;
    c
}

/// Pose at `eye` whose local −Z points at `target` (lights aim along −Z).
pub fn aim(eye: V3, target: V3) -> Pose {
    FilmCamera::look_at(d3(eye), d3(target), [1, 1]).world_from_camera
}

/// The R8 Cornell box (16,170 triangles): light in a ceiling hole, gold GGX sphere.
pub fn cornell(w: u32, h: u32) -> FrameScene {
    let mut b = Builder::new(camera(v3(1.0, -3.4, 1.0), v3(1.0, 1.0, 1.0), 30.0, w, h));
    let white = b.mat(mat("white", [0.725, 0.71, 0.68], 0.0, 1.0));
    let red = b.mat(mat("red", [0.63, 0.065, 0.05], 0.0, 1.0));
    let green = b.mat(mat("green", [0.14, 0.45, 0.091], 0.0, 1.0));
    let light = b.mat(emitter("light", [17.0, 12.0, 4.0]));
    let gold = b.mat(mat("gold", [0.95, 0.75, 0.4], 1.0, 0.25));
    let x = v3(2.0, 0.0, 0.0);
    let y = v3(0.0, 2.0, 0.0);
    let z = v3(0.0, 0.0, 2.0);
    b.add("floor", &quad(V3::ZERO, x, y), white, 1);
    b.add("back", &quad(v3(0.0, 2.0, 0.0), x, z), white, 2);
    b.add("left", &quad(V3::ZERO, y, z), red, 3);
    b.add("right", &quad(v3(2.0, 0.0, 0.0), y, z), green, 4);
    let (l0, l1) = (0.75f32, 1.25f32);
    b.add(
        "ceiling_a",
        &quad(v3(0.0, 0.0, 2.0), x, v3(0.0, l0, 0.0)),
        white,
        5,
    );
    b.add(
        "ceiling_b",
        &quad(v3(0.0, l1, 2.0), x, v3(0.0, 2.0 - l1, 0.0)),
        white,
        5,
    );
    b.add(
        "ceiling_c",
        &quad(v3(0.0, l0, 2.0), v3(l0, 0.0, 0.0), v3(0.0, l1 - l0, 0.0)),
        white,
        5,
    );
    b.add(
        "ceiling_d",
        &quad(
            v3(l1, l0, 2.0),
            v3(2.0 - l1, 0.0, 0.0),
            v3(0.0, l1 - l0, 0.0),
        ),
        white,
        5,
    );
    b.add(
        "light",
        &quad(
            v3(l0, l0, 2.0),
            v3(l1 - l0, 0.0, 0.0),
            v3(0.0, l1 - l0, 0.0),
        ),
        light,
        6,
    );
    b.add(
        "tall_box",
        &box_rot(v3(0.25, 0.9, 0.0), v3(0.85, 1.5, 1.2), 0.30),
        white,
        7,
    );
    b.add(
        "short_box",
        &box_rot(v3(1.1, 0.35, 0.0), v3(1.7, 0.95, 0.6), -0.30),
        white,
        8,
    );
    b.add(
        "sphere",
        &sphere(v3(1.4, 0.65, 0.95), 0.35, 128, 64, false),
        gold,
        9,
    );
    b.scene
}

/// The R8 character scene (239,184 triangles): posed humanoid, table, mug, gold sphere, a 1 m
/// emissive key quad, a sun and a sky. `arm` rotates the right arm about the shoulder (radians)
/// — every frame keeps the same topology keys, so `Renderer::update` refits.
pub fn character(w: u32, h: u32, arm: f32) -> FrameScene {
    let mut b = Builder::new(camera(v3(2.5, -2.6, 1.45), v3(0.35, 0.4, 0.9), 42.0, w, h));
    let env = v3(0.3, 0.4, 0.55) * 0.6;
    b.scene.world.radiance = env.arr();
    b.scene.lights.push(Light::Sun {
        direction: v3(0.45, -0.55, 0.70).norm().arr(),
        irradiance: [3.0, 2.85, 2.6],
        angle: 0.00918,
    });
    let floor = b.mat(mat("floor", [0.45, 0.42, 0.40], 0.0, 0.8));
    let wood = b.mat(mat("wood", [0.45, 0.28, 0.15], 0.0, 0.6));
    let steel = b.mat(mat("steel", [0.8, 0.8, 0.82], 1.0, 0.3));
    let skin = b.mat(mat("skin", [0.8, 0.55, 0.45], 0.0, 0.7));
    let shirt = b.mat(mat("shirt", [0.15, 0.3, 0.6], 0.0, 0.9));
    let pants = b.mat(mat("pants", [0.2, 0.2, 0.22], 0.0, 0.9));
    let mug = b.mat(mat("mug", [0.7, 0.08, 0.06], 0.0, 0.3));
    let gold = b.mat(mat("gold", [1.0, 0.78, 0.34], 1.0, 0.2));
    let key = b.mat(emitter("key", [6.0, 5.6, 5.0]));
    b.add(
        "floor",
        &quad(
            v3(-10.0, -10.0, 0.0),
            v3(20.0, 0.0, 0.0),
            v3(0.0, 20.0, 0.0),
        ),
        floor,
        1,
    );
    let (tx, ty) = (0.9f32, 0.6f32);
    b.add(
        "table_top",
        &box_rot(
            v3(tx - 0.6, ty - 0.35, 0.72),
            v3(tx + 0.6, ty + 0.35, 0.76),
            0.0,
        ),
        wood,
        2,
    );
    for (dx, dy) in [(-0.55, -0.3), (0.55, -0.3), (-0.55, 0.3), (0.55, 0.3)] {
        b.add(
            "table_leg",
            &cylinder(v3(tx + dx, ty + dy, 0.0), 0.025, 0.72, 48),
            steel,
            3,
        );
    }
    b.add(
        "mug",
        &cylinder(v3(tx + 0.25, ty - 0.1, 0.76), 0.045, 0.10, 64),
        mug,
        4,
    );
    b.add(
        "ball",
        &sphere(v3(tx - 0.2, ty + 0.1, 0.84), 0.08, 96, 48, false),
        gold,
        5,
    );
    let kc = v3(-1.6, -1.4, 2.4);
    let kn = (v3(0.0, 0.0, 1.0) - kc).norm();
    let (ku, kv) = onb(kn);
    b.add("key_light", &quad(kc - ku * 0.5 - kv * 0.5, ku, kv), key, 6);
    let (nu, nv) = (128u32, 64u32);
    let ax = (v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0));
    let o = v3(-0.1, 0.35, 0.0);
    let body = 10;
    b.add(
        "head",
        &ellipsoid(
            o + v3(0.0, 0.0, 1.62),
            v3(0.085, 0.095, 0.115),
            ax,
            nu,
            nv,
            false,
        ),
        skin,
        body,
    );
    b.add(
        "neck",
        &limb(
            o + v3(0.0, 0.0, 1.44),
            o + v3(0.0, 0.0, 1.53),
            0.045,
            0.04,
            nu / 2,
            nv / 4,
        ),
        skin,
        body,
    );
    b.add(
        "torso",
        &ellipsoid(
            o + v3(0.0, 0.0, 1.22),
            v3(0.19, 0.12, 0.26),
            ax,
            nu,
            nv,
            false,
        ),
        shirt,
        body,
    );
    b.add(
        "pelvis",
        &ellipsoid(
            o + v3(0.0, 0.0, 0.95),
            v3(0.17, 0.11, 0.12),
            ax,
            nu,
            nv,
            false,
        ),
        pants,
        body,
    );
    let sh_r = o + v3(0.21, 0.0, 1.40);
    let el_r = o + v3(0.38, -0.08, 1.16);
    let wr_r = o + v3(0.62, -0.05, 1.02);
    let sh_l = o + v3(-0.21, 0.0, 1.40);
    let el_l = o + v3(-0.26, 0.02, 1.12);
    let wr_l = o + v3(-0.27, 0.05, 0.86);
    let (sn, cs) = arm.sin_cos();
    let rot = |p: V3| {
        let d = p - sh_r;
        sh_r + v3(d.x, d.y * cs - d.z * sn, d.y * sn + d.z * cs)
    };
    for (a, bb, c, right) in [(sh_r, el_r, wr_r, true), (sh_l, el_l, wr_l, false)] {
        let parts = [
            (sphere(a, 0.055, nu / 2, nv / 2, false), shirt),
            (limb(a, bb, 0.05, 0.04, nu, nv), shirt),
            (sphere(bb, 0.042, nu / 2, nv / 2, false), skin),
            (limb(bb, c, 0.04, 0.032, nu, nv), skin),
            (
                ellipsoid(
                    c + (c - bb).norm() * 0.06,
                    v3(0.05, 0.03, 0.08),
                    ax,
                    nu / 2,
                    nv / 2,
                    false,
                ),
                skin,
            ),
        ];
        for (mut m, mt) in parts {
            if right {
                m.v.iter_mut().for_each(|p| *p = rot(*p));
            }
            let k = b.add(if right { "arm_r" } else { "arm_l" }, &m, mt, body);
            b.scene.meshes[k].deforming = right;
        }
    }
    for (hip, knee, ankle) in [
        (
            o + v3(0.09, 0.0, 0.92),
            o + v3(0.10, -0.02, 0.50),
            o + v3(0.10, 0.0, 0.08),
        ),
        (
            o + v3(-0.09, 0.0, 0.92),
            o + v3(-0.11, 0.03, 0.50),
            o + v3(-0.12, 0.04, 0.08),
        ),
    ] {
        b.add(
            "leg",
            &sphere(hip, 0.08, nu / 2, nv / 2, false),
            pants,
            body,
        );
        b.add("leg", &limb(hip, knee, 0.075, 0.055, nu, nv), pants, body);
        b.add(
            "leg",
            &sphere(knee, 0.055, nu / 2, nv / 2, false),
            pants,
            body,
        );
        b.add("leg", &limb(knee, ankle, 0.055, 0.04, nu, nv), pants, body);
        b.add(
            "foot",
            &ellipsoid(
                ankle + v3(0.0, -0.06, -0.04),
                v3(0.05, 0.12, 0.04),
                ax,
                nu / 2,
                nv / 2,
                false,
            ),
            pants,
            body,
        );
    }
    b.scene
}

/// Studio set for one light kind: floor, back wall, smooth plastic sphere, smooth gold
/// sphere, a box. `"ellipse"` uses an orthographic camera.
pub fn studio(kind: &str, w: u32, h: u32) -> FrameScene {
    let mut cam = camera(v3(0.3, -5.0, 2.2), v3(0.0, 0.2, 0.6), 40.0, w, h);
    if kind == "ellipse" {
        cam.projection = Projection::Orthographic(4.5);
    }
    let mut b = Builder::new(cam);
    let floor = b.mat(mat("floor", [0.5, 0.5, 0.5], 0.0, 0.6));
    let wall = b.mat(mat("wall", [0.6, 0.55, 0.5], 0.0, 0.9));
    let red = b.mat(mat("plastic", [0.7, 0.1, 0.08], 0.0, 0.35));
    let gold = b.mat(mat("gold", [1.0, 0.78, 0.34], 1.0, 0.3));
    let blue = b.mat(mat("blue", [0.1, 0.25, 0.6], 0.0, 0.8));
    b.add(
        "floor",
        &quad(v3(-4.0, -4.0, 0.0), v3(8.0, 0.0, 0.0), v3(0.0, 8.0, 0.0)),
        floor,
        1,
    );
    b.add(
        "wall",
        &quad(v3(-4.0, 1.5, 0.0), v3(8.0, 0.0, 0.0), v3(0.0, 0.0, 4.0)),
        wall,
        2,
    );
    b.add(
        "plastic_ball",
        &sphere(v3(-0.75, 0.0, 0.5), 0.5, 64, 32, true),
        red,
        3,
    );
    b.add(
        "gold_ball",
        &sphere(v3(0.6, 0.3, 0.45), 0.45, 64, 32, true),
        gold,
        4,
    );
    b.add(
        "box",
        &box_rot(v3(0.0, -0.9, 0.0), v3(0.5, -0.4, 0.5), 0.5),
        blue,
        5,
    );
    match kind {
        "sun" => b.scene.lights.push(Light::Sun {
            direction: v3(0.4, -0.5, 0.75).norm().arr(),
            irradiance: [3.0, 2.9, 2.7],
            angle: 0.2,
        }),
        "point" => b.scene.lights.push(Light::Point {
            position: [1.2, -1.0, 2.0],
            power: [600.0, 560.0, 500.0],
            radius: 0.15,
        }),
        "spot" => b.scene.lights.push(Light::Spot {
            pose: aim(v3(0.0, -1.5, 3.0), v3(0.0, 0.3, 0.0)),
            power: [1500.0, 1450.0, 1400.0],
            radius: 0.05,
            cone: 50f32.to_radians(),
            blend: 0.25,
        }),
        "area" => b.scene.lights.push(Light::Area {
            pose: aim(v3(-1.5, -1.0, 2.2), v3(0.0, 0.0, 0.5)),
            size: [1.2, 0.6],
            ellipse: false,
            power: [300.0, 290.0, 280.0],
        }),
        "ellipse" => b.scene.lights.push(Light::Area {
            pose: aim(v3(1.5, -0.5, 2.5), v3(0.0, 0.0, 0.0)),
            size: [0.8, 0.5],
            ellipse: true,
            power: [300.0, 290.0, 280.0],
        }),
        _ => b.scene.world.radiance = [0.6, 0.7, 0.9],
    }
    b.scene
}

/// White furnace: a closed unit sphere of unit-radiance emitter around a white diffuse ball.
/// The camera sees the ball; every pixel must converge to 1.
pub fn furnace(w: u32, h: u32) -> FrameScene {
    let mut b = Builder::new(camera(v3(0.0, -0.6, 0.0), v3(0.0, 0.0, 0.0), 50.0, w, h));
    b.scene.world.radiance = [1.0, 1.0, 1.0];
    // Smooth white dielectric: diffuse (1 − F) plus near-mirror specular F, albedo ≈ 1.
    let white = b.mat(mat("white", [1.0, 1.0, 1.0], 0.0, 0.0));
    b.add("ball", &sphere(V3::ZERO, 0.2, 64, 32, true), white, 1);
    b.scene
}
