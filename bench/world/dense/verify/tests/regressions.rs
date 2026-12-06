//! Failing tests that document defects found by the verification of the dense track. They are
//! bug reports, not repairs: each one fails on the dense branch head (4ee3d37) and states the
//! expected behaviour. Run: `cargo test --release` in `bench/world/dense/verify`.

use std::sync::Arc;

use forma_render::accel::trace::offset_origin;
use forma_render::accel::xform::Affine;
use forma_render::math::{v3, V3};
use forma_render::scene::instances::{self, AccelMode, Instance, InstancedScene, MeshData};
use forma_render::scene::pack::NONE;
use forma_render::scenes::{self, box_rot, quad, Builder};
use forma_world::film::{FrameScene, Light, WorldLight};

fn md(m: &scenes::Mesh) -> MeshData {
    MeshData {
        name: "m".into(),
        positions: Arc::new(m.v.iter().map(|p| p.arr()).collect()),
        tris: Arc::new(m.t.clone()),
        normals: None,
        tri_material: Arc::new(vec![0]),
    }
}

struct Sm(u64);
impl Sm {
    fn f(&mut self) -> f32 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 40) as f32 / (1u64 << 24) as f32
    }
}

/// `accel/tlas.rs` documents: "Closest hits are made independent of tree shape (and equal to
/// the flat BVH's choice) by a total order on ties: equal t → lower (instance id, local
/// primitive id) wins". Two exact copies of one instance (same mesh, same transform) must
/// therefore always report the first copy, as the flat BVH of the flattened scene does.
/// Fails: box culling against `best.t` prunes the tied copy when the triangle lies on its
/// bounding-box face, so the copy visited first wins (here the second one).
#[test]
fn duplicate_instances_follow_the_documented_tie_break() {
    let mut s = InstancedScene {
        frame: 0,
        // a closed cylinder: its caps lie on the faces of its bounding box
        meshes: vec![md(&scenes::cylinder(v3(0.0, 0.0, 0.0), 0.5, 0.4, 16))],
        instances: vec![],
        bindings: vec![],
        materials: vec![scenes::mat("a", [0.5, 0.5, 0.5], 0.0, 0.5)],
        lights: vec![],
        world: WorldLight { radiance: [1.0; 3] },
        camera: scenes::camera(v3(0.0, -3.0, 2.0), V3::ZERO, 35.0, 32, 32),
        notes: vec![],
    };
    // 64 sheets on a grid, each placed twice (object ids 2k+1 and 2k+2, consecutive instances).
    let mut tfs = vec![];
    for k in 0..64u32 {
        let (i, j) = ((k % 8) as f32, (k / 8) as f32);
        let tf = Affine::trs(
            v3(1.5 * i, 1.5 * j, 0.1 * (k % 3) as f32),
            v3(0.3, 0.5, 0.8),
            0.7 + 0.1 * k as f32,
            v3(1.3, 0.8, 1.0),
        );
        tfs.push(tf);
        for c in 1..=2u32 {
            s.instances.push(Instance {
                mesh: 0,
                transform: tf,
                object_id: 2 * k + c,
                binding: NONE,
                visible: true,
            });
        }
    }
    let two = instances::prepare(&s).expect("two");
    let flat = instances::prepare_frame(&s.flatten(), AccelMode::Flat).expect("flat");
    let (gt, gf) = (two.geo(), flat.geo());
    let mut r = Sm(1);
    let (mut n, mut first_two, mut first_flat) = (0, 0, 0);
    for i in 0..20_000 {
        let tf = tfs[i % 64];
        let (a, b) = (r.f() - 0.5, r.f() - 0.5);
        // a point on the top cap (z = 0.4, on the box face), seen from above
        let p = tf.point(v3(a * 0.6, b * 0.6, 0.4));
        let o = p + tf.vector(v3(r.f() - 0.5, r.f() - 0.5, 1.0)).norm() * 0.5;
        let d = (p - o).norm();
        let (ht, hf) = (gt.trace(o, d, f32::MAX, false), gf.trace(o, d, f32::MAX, false));
        if ht.tri == NONE || hf.tri == NONE {
            continue;
        }
        n += 1;
        let first = 2 * (i % 64) as u32 + 1;
        first_two += usize::from(gt.hit_tri(&ht).obj == first);
        first_flat += usize::from(gf.hit_tri(&hf).obj == first);
    }
    println!("{n} rays on two exact copies: flat reports the first copy {first_flat}×, two-level {first_two}×");
    assert_eq!(first_flat, n, "flat oracle: lower primitive id wins");
    assert_eq!(first_two, n, "two-level must report the lower instance id on exact ties");
}

/// A floor at `t` with a box of height `h` standing on it, a sun at 25° elevation.
fn floor_box(t: V3, h: f32, eye_k: f32) -> FrameScene {
    let target = t + v3(0.0, 0.0, 0.05);
    let eye = target + v3(0.35, -1.6, 0.9) * eye_k;
    let mut cam = scenes::camera(eye, target, 35.0 * f64::from(eye_k), 96, 60);
    let dd = f64::from((eye - target).len());
    cam.clip = [dd * 0.2, dd * 5.0];
    let mut b = Builder::new(cam);
    let m = b.mat(scenes::mat("floor", [0.6, 0.6, 0.6], 0.0, 1.0));
    b.add(
        "floor",
        &quad(t + v3(-3.0, -3.0, 0.0), v3(6.0, 0.0, 0.0), v3(0.0, 6.0, 0.0)),
        m,
        1,
    );
    b.add(
        "box",
        &box_rot(t + v3(-0.06, 0.09, 0.0), t + v3(0.06, 0.21, h), 0.3),
        m,
        2,
    );
    let e = 25f32.to_radians();
    b.scene.lights.push(Light::Sun {
        direction: v3(-0.6 * e.cos(), 0.8 * e.cos(), e.sin()).arr(),
        irradiance: [3.0; 3],
        angle: 0.0,
    });
    b.scene
}

/// The shadow ray the integrator casts from floor point `p` (`integrator/path.rs`:
/// `po = offset_origin(pos, ng, o)`, then `geo.occluded(po, wi, dist)` toward the sun).
fn sun_blocked(scene: &FrameScene, p: V3, o: V3) -> bool {
    let prep = instances::prepare_frame(scene, AccelMode::Flat).expect("flat");
    let e = 25f32.to_radians();
    let wi = v3(-0.6 * e.cos(), 0.8 * e.cos(), e.sin()).norm();
    let po = offset_origin(p, v3(0.0, 0.0, 1.0), o);
    prep.geo().occluded(po, wi, f32::MAX)
}

/// Contact shadows must not depend on where the scene sits in the world. A 10 cm box on a
/// floor casts a shadow on the floor point 5 cm behind it (sun at 25°: shadow length 21 cm),
/// whether the scene is at the origin or 1 km / 10 km away (a street or a city in metres).
/// Fails at 1 km and 10 km: the origin offset is 2⁻¹⁵ × max |coordinate| over the hit point and
/// the previous ray origin (0.03 m at 1 km, 0.3 m at 10 km), applied along the floor normal even
/// though the floor's z coordinate is exact, so the shadow ray starts above the box.
#[test]
fn contact_shadow_is_independent_of_world_position() {
    for &x in &[0.0f32, 1e3, 1e4] {
        let t = v3(x, x, 0.0);
        let scene = floor_box(t, 0.1, 1.0);
        // floor point 5 cm from the box base on the side away from the sun
        let base = t + v3(0.0, 0.15, 0.0);
        let q = base + v3(0.6, -0.8, 0.0).norm() * 0.11;
        let cam = scene.camera.world_from_camera.translation;
        let o = v3(cam.x as f32, cam.y as f32, cam.z as f32);
        let blocked = sun_blocked(&scene, q, o);
        println!(
            "world offset {x:e} m: shadow ray origin raised by {:.3e} m; sun blocked {blocked}",
            (offset_origin(q, v3(0.0, 0.0, 1.0), o) - q).len()
        );
        assert!(blocked, "contact shadow lost at {x} m from the origin");
    }
}

/// The offset must not depend on how far away the camera is. A 2 cm box seen through a long
/// lens from 1.8 km (same framing) still shadows the floor point 2 cm behind it.
/// Fails: the camera ray's origin enters the offset (|o| = 1.8 km → 5.6 cm), so every shadow
/// ray seen by that camera starts 5.6 cm above the floor.
#[test]
fn contact_shadow_is_independent_of_camera_distance() {
    for &k in &[1.0f32, 100.0, 1000.0] {
        let scene = floor_box(V3::ZERO, 0.02, k);
        let base = v3(0.0, 0.15, 0.0);
        let q = base + v3(0.6, -0.8, 0.0).norm() * 0.08;
        let cam = scene.camera.world_from_camera.translation;
        let o = v3(cam.x as f32, cam.y as f32, cam.z as f32);
        // the primary ray from the camera hits q; its offset uses the camera origin
        let blocked = sun_blocked(&scene, q, o);
        println!(
            "camera at {:.0} m: offset {:.3e} m; sun blocked {blocked}",
            o.len(),
            (offset_origin(q, v3(0.0, 0.0, 1.0), o) - q).len()
        );
        assert!(blocked, "contact shadow lost with the camera {} m away", o.len());
    }
}

/// The same defect seen in rendered pixels (direct light only): the shadow area of four boxes
/// (2–30 cm) must be the same at the origin and 10 km away. Fails: 100 % of the shadow pixels
/// are lost at 10 km (17 % at 1 km). The base revision (fixed 0.1 mm offset, T_MIN = 1e-4)
/// keeps them (`docs/world/evidence/dense/verify_offset_sheet.png`).
#[test]
fn rendered_shadows_survive_at_10_km() {
    let count = |t: V3| {
        let mut sc = floor_box(t, 0.3, 1.0);
        sc.world = WorldLight { radiance: [0.0; 3] };
        let r = forma_render::Renderer::new(forma_render::Backend::Cpu).expect("cpu");
        let prep = r.prepare(&sc).expect("prep");
        let mut s = forma_render::RenderSettings::tier(forma_render::Tier::Final);
        s.spp = 4;
        s.max_bounces = 0;
        s.denoise = forma_render::Denoise::None;
        let o = r.render(&prep, &s).expect("render");
        o.color
            .iter()
            .zip(&o.object_id)
            .filter(|(c, &id)| id == 1 && c[1] < 0.05)
            .count()
    };
    let (a, b) = (count(V3::ZERO), count(v3(1e4, 1e4, 0.0)));
    println!("shadow pixels: origin {a}, 10 km {b}");
    assert!(a > 50);
    assert!(
        (b as f64) >= 0.9 * a as f64,
        "shadow pixels at 10 km: {b} of {a} at the origin"
    );
}

// ---------------------------------------------------------------------------------------------
// Re-verification at 3047423 (error-bounded offsets). Both scenes sit at the origin with the
// camera a few cm from the objects. The base revision keeps these shadows (`adv_flat`: 0.4 % lost
// on a 2 km ground, 0 % / 1 % on slivers of apex 1e-3 / 1e-5 rad).

/// Rotate about the axis (1, 0.4, 0) through the origin by 0.3 rad (a tilted ground).
fn tilt(p: V3) -> V3 {
    let k = v3(1.0, 0.4, 0.0).norm();
    let (s, c) = 0.3f32.sin_cos();
    p * c + k.cross(p) * s + k * (k.dot(p) * (1.0 - c))
}

/// Ground mesh `g` (already in the ground plane z = 0), four boxes 2–30 mm tall, 1 cm wide,
/// sun at 30°, all tilted; returns the number of dark ground pixels (direct light only).
fn small_shadows(g: scenes::Mesh) -> usize {
    let mut g = g;
    for p in &mut g.v {
        *p = tilt(*p);
    }
    let eye = tilt(v3(0.35, -1.6, 0.9) * 0.06);
    let mut cam = scenes::camera(eye, V3::ZERO, 35.0, 192, 120);
    cam.clip = [0.003, 50.0];
    let mut b = Builder::new(cam);
    let m = b.mat(scenes::mat("g", [0.6, 0.6, 0.6], 0.0, 1.0));
    b.add("ground", &g, m, 1);
    for (i, h) in [0.002f32, 0.005, 0.01, 0.03].iter().enumerate() {
        let c = v3((-1.5 + i as f32) * 0.025, 0.0, 0.0);
        let mut bx = box_rot(c - v3(0.005, 0.005, 0.0), c + v3(0.005, 0.005, *h), 0.3);
        for p in &mut bx.v {
            *p = tilt(*p);
        }
        b.add("box", &bx, m, 2 + i as u32);
    }
    let e = 30f32.to_radians();
    b.scene.lights.push(Light::Sun {
        direction: tilt(v3(-0.6 * e.cos(), 0.8 * e.cos(), e.sin())).arr(),
        irradiance: [3.0; 3],
        angle: 0.0,
    });
    let r = forma_render::Renderer::new(forma_render::Backend::Cpu).expect("cpu");
    let prep = r.prepare(&b.scene).expect("prep");
    let mut s = forma_render::RenderSettings::tier(forma_render::Tier::Final);
    s.spp = 4;
    s.max_bounces = 0;
    s.denoise = forma_render::Denoise::None;
    let o = r.render(&prep, &s).expect("render");
    o.color
        .iter()
        .zip(&o.object_id)
        .filter(|(c, &id)| id == 1 && c[1] < 0.1)
        .count()
}

fn ground_quad(g: f32) -> scenes::Mesh {
    quad(v3(-g, -g, 0.0), v3(2.0 * g, 0.0, 0.0), v3(0.0, 2.0 * g, 0.0))
}

/// Shadows of millimetre parts must not depend on how large the triangle they stand on is: a
/// 2 km ground made of two triangles casts the same contact shadows as a 40 cm one.
/// Fails: `mt_bound` is a bound over the whole triangle (|s| ≤ |e1| + |e2|), so the spawn
/// offset grows with the triangle's size (≈ 2 mm for 1 km edges) — 22 % of these shadow
/// pixels are lost (59 % for a 20 km ground).
#[test]
fn small_shadows_on_a_large_ground_triangle() {
    let (a, b) = (small_shadows(ground_quad(0.2)), small_shadows(ground_quad(1e3)));
    println!("dark ground pixels: 40 cm ground {a}, 2 km ground {b}");
    assert!(a > 500);
    assert!(b as f64 >= 0.95 * a as f64, "{b} of {a} shadow pixels remain on the 2 km ground");
}

/// The same on a ground triangulated as a fan of long thin triangles (apex 1e-4 rad, 5 m long,
/// as CAD fans and simplified meshes produce). Fails: the spawn offset scales with
/// |e|/sin(apex) and swallows the shadows of small parts.
#[test]
fn small_shadows_on_sliver_triangles() {
    let fan = {
        let mut m = scenes::Mesh::default();
        let piv = v3(-5.0, 0.0, 0.0);
        m.v.push(piv);
        let n = 2000u32;
        for k in 0..=n {
            let a = -0.1 + 0.2 * k as f32 / n as f32;
            m.v.push(piv + v3(a.cos(), a.sin(), 0.0) * 10.0);
        }
        for k in 0..n {
            m.t.push([0, 1 + k, 2 + k]);
        }
        m
    };
    let (a, b) = (small_shadows(ground_quad(5.0)), small_shadows(fan));
    println!("dark ground pixels: two-triangle ground {a}, sliver fan {b}");
    assert!(a > 500);
    assert!(b as f64 >= 0.95 * a as f64, "{b} of {a} shadow pixels remain on the slivers");
}

// ---------------------------------------------------------------------------------------------
// Round 3 (builder head cfcd123: per-ray `t_err` rejection in the triangle test, spawn offset
// from the hit point's own rounding, floating origin).

/// A ray that does not start on a surface must hit it however close it starts. Rays from
/// 0.2 mm in front of a tilted wall made of two 2 km triangles, straight at it.
/// Fails: `t_err` scales with `|o − v0|` (the distance to the triangle's far vertex), so hits
/// closer than ≈ 0.8 mm (1 km half-size; 79 µm at 100 m, 7.9 mm at 10 km) are rejected —
/// a large wall, floor or roof stops occluding within that band.
#[test]
fn large_occluder_is_hit_at_short_range() {
    let rot = Affine::trs(V3::ZERO, v3(1.0, 0.4, 0.0), 0.3, V3::ONE);
    let l = 1000.0f32;
    let mut wall = quad(v3(-l, -l, 0.0), v3(2.0 * l, 0.0, 0.0), v3(0.0, 2.0 * l, 0.0));
    for p in &mut wall.v {
        *p = rot.point(*p);
    }
    let mut b = Builder::new(scenes::camera(v3(0.0, -3.0, 1.0), V3::ZERO, 35.0, 16, 16));
    let m = b.mat(scenes::mat("w", [0.5, 0.5, 0.5], 0.0, 1.0));
    b.add("wall", &wall, m, 1);
    let prep = instances::prepare_frame(&b.scene, AccelMode::Flat).expect("flat");
    let g = prep.geo();
    let n = rot.vector(v3(0.0, 0.0, 1.0)).norm();
    let mut missed = 0;
    for j in 0..50 {
        let p = rot.point(v3(0.02 * j as f32 - 0.5, 0.01 * j as f32, 0.0));
        let h = g.trace(p + n * 2e-4, -n, f32::MAX, false);
        missed += usize::from(h.tri == NONE);
    }
    println!("rays 0.2 mm in front of a 2 km wall: {missed}/50 miss it");
    assert_eq!(missed, 0, "the wall is not hit from 0.2 mm");
}

/// A ground instanced with a rotation must not shadow itself. A 100 m ground mesh, placed by a
/// rotation-only instance transform (0.05, 0.3 and 1 rad about a tilted axis), camera 5.5 m
/// away, sun at 30°, direct light. Fails: 18 %, 41 % and 52 % of the ground pixels are darkened
/// by self-shadowing acne on the two-level path (the flat path and the unrotated instance: 0 %).
/// The same with a 2 m ground seen from 10 cm: 37 %. Probable cause: `Tlas::world_hit_point`
/// leaves the rotation's rounding of the hit point (and of the shadow ray's origin taken back
/// into instance space) to the local `t_err`, which does not cover it once the plane is rotated.
#[test]
fn rotated_instanced_ground_has_no_acne() {
    let darkened = |tilt: f32, flat: bool| {
        let rot = Affine::trs(V3::ZERO, v3(1.0, 0.4, 0.0), tilt, V3::ONE);
        let eye = rot.point(v3(0.35, -1.6, 0.9) * 3.0);
        let mut cam = scenes::camera(eye, V3::ZERO, 35.0, 96, 60);
        cam.clip = [0.025, 2500.0];
        let g = 50.0;
        let mut s = InstancedScene {
            frame: 0,
            meshes: vec![md(&quad(v3(-g, -g, 0.0), v3(2.0 * g, 0.0, 0.0), v3(0.0, 2.0 * g, 0.0)))],
            instances: vec![Instance { mesh: 0, transform: rot, object_id: 1, binding: NONE, visible: true }],
            bindings: vec![],
            materials: vec![scenes::mat("g", [0.6, 0.6, 0.6], 0.0, 1.0)],
            lights: vec![],
            world: WorldLight { radiance: [0.0; 3] },
            camera: cam,
            notes: vec![],
        };
        let e = 30f32.to_radians();
        s.lights.push(Light::Sun {
            direction: rot.vector(v3(-0.6 * e.cos(), 0.8 * e.cos(), e.sin())).norm().arr(),
            irradiance: [3.0; 3],
            angle: 0.0,
        });
        let r = forma_render::Renderer::new(forma_render::Backend::Cpu).expect("cpu");
        let prep = if flat {
            instances::prepare_frame_at_camera(&s.flatten(), AccelMode::Flat).expect("flat")
        } else {
            instances::prepare_at_camera(&s).expect("two-level")
        };
        let mut st = forma_render::RenderSettings::tier(forma_render::Tier::Final);
        st.spp = 4;
        st.max_bounces = 0;
        st.denoise = forma_render::Denoise::None;
        let o = r.render(&prep, &st).expect("render");
        let ground: Vec<f32> = o.color.iter().zip(&o.object_id).filter(|(_, &id)| id == 1).map(|(c, _)| c[1]).collect();
        let lit = ground.iter().copied().fold(0.0f32, f32::max);
        ground.iter().filter(|&&c| c < 0.7 * lit).count() as f64 / ground.len().max(1) as f64
    };
    let unrotated = darkened(0.0, false);
    println!("darkened ground pixels, unrotated instance: {:.2}%", 100.0 * unrotated);
    assert!(unrotated < 0.01);
    let mut bad = vec![];
    for tilt in [0.05f32, 0.3, 1.0] {
        let (two, flat) = (darkened(tilt, false), darkened(tilt, true));
        println!("rotation {tilt} rad: darkened ground pixels two-level {:.2}%, flat {:.2}%", 100.0 * two, 100.0 * flat);
        assert!(flat < 0.01, "flat control");
        if two >= 0.01 {
            bad.push(tilt);
        }
    }
    assert!(bad.is_empty(), "self-shadowing acne on the rotated instanced ground at rotations {bad:?}");
}

/// Long thin triangles must stay visible to camera rays. A ground triangulated as a fan of
/// 20,000 slivers 100 m long (apex 1e-6 rad), tilted like the other grounds, seen from 6 cm.
/// Fails: every camera hit is rejected by `t_err` (0 ground pixels; untilted, the fan is seen).
#[test]
fn sliver_ground_stays_visible() {
    let fan = |r: f32, ang: f32, n: u32| {
        let mut m = scenes::Mesh::default();
        let piv = v3(-r, 0.0, 0.0);
        m.v.push(piv);
        for k in 0..=n {
            let a = -0.5 * ang + ang * k as f32 / n as f32;
            m.v.push(piv + v3(a.cos(), a.sin(), 0.0) * (2.0 * r));
        }
        for k in 0..n {
            m.t.push([0, 1 + k, 2 + k]);
        }
        m
    };
    let visible = |mut g: scenes::Mesh| {
        for p in &mut g.v {
            *p = tilt(*p);
        }
        let eye = tilt(v3(0.35, -1.6, 0.9) * 0.06);
        let mut cam = scenes::camera(eye, V3::ZERO, 35.0, 96, 60);
        cam.clip = [0.003, 50.0];
        let mut b = Builder::new(cam);
        let m = b.mat(scenes::mat("g", [0.6, 0.6, 0.6], 0.0, 1.0));
        b.add("ground", &g, m, 1);
        let r = forma_render::Renderer::new(forma_render::Backend::Cpu).expect("cpu");
        let prep = r.prepare(&b.scene).expect("prep");
        let mut s = forma_render::RenderSettings::tier(forma_render::Tier::Final);
        s.spp = 1;
        s.max_bounces = 0;
        s.denoise = forma_render::Denoise::None;
        let o = r.render(&prep, &s).expect("render");
        o.object_id.iter().filter(|&&id| id == 1).count()
    };
    let (a, b) = (visible(ground_quad(5.0)), visible(fan(50.0, 0.02, 20_000)));
    println!("camera rays hitting the ground: two triangles {a}, sliver fan {b}");
    assert!(a > 1000);
    assert!(b as f64 >= 0.95 * a as f64, "{b} of {a} pixels see the sliver ground");
}
