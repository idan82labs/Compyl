//! Re-verification (builder head 3047423): fresh adversarial scenes for the error-bounded ray
//! offsets and the tie-break fix. Every case renders direct sunlight only (sun angle 0, no world
//! light, no bounces) so a floor pixel is either lit or in shadow, and compares the shadow mask
//! with a reference rendering of the same local geometry where the attack is absent.

use super::*;
use forma_render::scenes::{box_rot, quad, Builder};

const W: u32 = 192;
const H: u32 = 120;

/// Rotation of `p` about the axis (1, 0.4, 0) through `c` by `a` (f64).
fn rot(p: V3, c: V3, a: f64) -> V3 {
    let k = [1.0f64, 0.4, 0.0];
    let kl = (k[0] * k[0] + k[1] * k[1]).sqrt();
    let k = [k[0] / kl, k[1] / kl, 0.0];
    let x = [
        f64::from(p.x) - f64::from(c.x),
        f64::from(p.y) - f64::from(c.y),
        f64::from(p.z) - f64::from(c.z),
    ];
    let (s, co) = a.sin_cos();
    let cr = [
        k[1] * x[2] - k[2] * x[1],
        k[2] * x[0] - k[0] * x[2],
        k[0] * x[1] - k[1] * x[0],
    ];
    let kd = k[0] * x[0] + k[1] * x[1] + k[2] * x[2];
    let r: Vec<f64> = (0..3).map(|i| x[i] * co + cr[i] * s + k[i] * kd * (1.0 - co)).collect();
    v3(
        (f64::from(c.x) + r[0]) as f32,
        (f64::from(c.y) + r[1]) as f32,
        (f64::from(c.z) + r[2]) as f32,
    )
}

struct Setup {
    /// world position of the local origin
    t: V3,
    tilt: f64,
    /// sun elevation, degrees
    elev: f32,
    /// local camera distance from the target
    cam: f32,
}

fn tm(m: &scenes::Mesh, s: &Setup) -> scenes::Mesh {
    let mut m = m.clone();
    for p in &mut m.v {
        *p = rot(*p + s.t, s.t, s.tilt);
    }
    m
}

fn sun_dir(s: &Setup) -> V3 {
    let e = s.elev.to_radians();
    rot(v3(-0.6 * e.cos(), 0.8 * e.cos(), e.sin()), V3::ZERO, s.tilt)
}

/// Small boxes (heights in metres, footprint `fp`) at the local origin, on the ground plane z = 0.
fn boxes(b: &mut Builder, s: &Setup, heights: &[f32], fp: f32, mat: u32) {
    for (i, h) in heights.iter().enumerate() {
        let c = v3((-1.5 + i as f32) * 2.5 * fp, 0.0, 0.0);
        b.add(
            "box",
            &tm(&box_rot(c - v3(fp, fp, 0.0) * 0.5, c + v3(fp * 0.5, fp * 0.5, *h), 0.3), s),
            mat,
            2 + i as u32,
        );
    }
}

fn base(s: &Setup, fp: f32) -> Builder {
    let target = rot(s.t + v3(0.0, 0.0, 0.0), s.t, s.tilt);
    let eye = rot(s.t + v3(0.35, -1.6, 0.9) * (s.cam * fp), s.t, s.tilt);
    let mut cam = scenes::camera(eye, target, 35.0, W, H);
    let d = f64::from((eye - target).len());
    cam.clip = [d * 0.05, d * 50.0];
    let mut b = Builder::new(cam);
    b.scene.lights.push(Light::Sun {
        direction: sun_dir(s).arr(),
        irradiance: [3.0, 3.0, 3.0],
        angle: 0.0,
    });
    b
}

/// Ground as two triangles of half-size `g`.
fn ground_quad(s: &Setup, g: f32) -> scenes::Mesh {
    tm(&quad(v3(-g, -g, 0.0), v3(2.0 * g, 0.0, 0.0), v3(0.0, 2.0 * g, 0.0)), s)
}

/// Ground as a fan of `n` slivers from a pivot at distance `r` (apex angle `ang/n` each),
/// covering the local origin.
fn ground_fan(s: &Setup, r: f32, ang: f32, n: u32) -> scenes::Mesh {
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
    tm(&m, s)
}

/// Shadow statistics of ground pixels (object id 1): returns (shadow mask, lit level).
fn shadow_mask(o: &RenderOutput) -> (Vec<Option<bool>>, f32) {
    let mut lit: Vec<f32> = o
        .color
        .iter()
        .zip(&o.object_id)
        .filter(|(_, &i)| i == 1)
        .map(|(c, _)| c[1])
        .collect();
    let med = q(&mut lit, 0.75);
    let m = o
        .color
        .iter()
        .zip(&o.object_id)
        .map(|(c, &i)| (i == 1).then_some(c[1] < 0.3 * med))
        .collect();
    (m, med)
}

/// (shadow pixels lost %, lit pixels darkened %) of `test` against `reference`.
pub fn compare_shadows(reference: &RenderOutput, test: &RenderOutput) -> (f64, f64, usize) {
    let (rm, _) = shadow_mask(reference);
    let (tm_, _) = shadow_mask(test);
    let (mut lost, mut acne, mut ns, mut nl) = (0usize, 0usize, 0usize, 0usize);
    for (r, t) in rm.iter().zip(&tm_) {
        if let (Some(r), Some(t)) = (r, t) {
            if *r {
                ns += 1;
                lost += usize::from(!*t);
            } else {
                nl += 1;
                acne += usize::from(*t);
            }
        }
    }
    (
        100.0 * lost as f64 / ns.max(1) as f64,
        100.0 * acne as f64 / nl.max(1) as f64,
        ns,
    )
}

fn direct(scene: &FrameScene) -> RenderOutput {
    render(scene, &settings(16, 0, 3))
}

/// The local-geometry offset that `offset_by` would apply to a point of triangle `tr` (largest
/// over its vertices), for reporting.
fn mt_offset(scene: &FrameScene, mesh: usize) -> f32 {
    let m = &scene.meshes[mesh];
    let mut worst = 0f32;
    for t in m.tris.iter().take(200) {
        let p = |i: usize| V3::from_arr(m.positions[t[i] as usize]);
        let tr = forma_render::scene::pack::TriRec {
            v0: p(0),
            mat: 0,
            e1: p(1) - p(0),
            obj: 0,
            e2: p(2) - p(0),
            light: NONE,
            n: [0; 3],
            flags: 0,
        };
        worst = worst.max(2.0 * forma_render::accel::trace::mt_bound(&tr));
    }
    worst
}

pub fn adv(_args: &[String]) {
    println!("adv: {W}x{H}, 16 spp, sun only, direct light; loadavg {}", loadavg());
    let heights = [0.002f32, 0.005, 0.01, 0.03];
    let fp = 0.01f32;
    // (a) huge tilted ground, millimetre objects, camera 0.2 m away.
    let mk_a = |g: f32, s: &Setup| {
        let mut b = base(s, fp);
        let m = b.mat(scenes::mat("g", [0.6, 0.6, 0.6], 0.0, 1.0));
        b.add("ground", &ground_quad(s, g), m, 1);
        boxes(&mut b, s, &heights, fp, m);
        b.scene
    };
    let s0 = Setup { t: V3::ZERO, tilt: 0.3, elev: 30.0, cam: 6.0 };
    let reference = direct(&mk_a(0.2, &s0));
    for g in [10.0f32, 1e3, 1e4] {
        let sc = mk_a(g, &s0);
        let o = direct(&sc);
        let (l, a, n) = compare_shadows(&reference, &o);
        println!(
            "(a) tilted ground half-size {g:>6} m, boxes 2–30 mm: shadow px lost {l:5.1}% (of {n}), lit darkened {a:4.1}%; ground mt offset ≈ {:.2e} m",
            mt_offset(&sc, 0)
        );
    }
    // (b) sliver ground (fan), same objects; reference = two-triangle ground.
    let refb = direct(&mk_a(5.0, &s0));
    for (r, ang, n) in [(5.0f32, 0.2f32, 200u32), (5.0, 0.2, 20_000), (50.0, 0.02, 20_000)] {
        let mut b = base(&s0, fp);
        let m = b.mat(scenes::mat("g", [0.6, 0.6, 0.6], 0.0, 1.0));
        b.add("ground", &ground_fan(&s0, r, ang, n), m, 1);
        boxes(&mut b, &s0, &heights, fp, m);
        let sc = b.scene;
        let o = direct(&sc);
        let (l, a, nn) = compare_shadows(&refb, &o);
        println!(
            "(b) sliver fan ground r={r} m, apex {:.1e} rad: shadow px lost {l:5.1}% (of {nn}), lit darkened {a:4.1}%; ground mt offset ≈ {:.2e} m",
            ang / n as f32,
            mt_offset(&sc, 0)
        );
    }
    // (c) instanced: ground = unit quad × 200, boxes = unit cube × (2–30 mm), at the origin
    //     and 10 km away, tilted.
    let mk_c = |t: V3| {
        let s = Setup { t, tilt: 0.3, elev: 30.0, cam: 6.0 };
        let target = rot(t, t, s.tilt);
        let eye = rot(t + v3(0.35, -1.6, 0.9) * (s.cam * fp), t, s.tilt);
        let mut sc = base_scene(W, H, eye, target);
        sc.camera.clip = [0.003, 50.0];
        sc.world.radiance = [0.0; 3];
        sc.materials.push(scenes::mat("g", [0.6, 0.6, 0.6], 0.0, 1.0));
        sc.meshes.push(md("quad", &quad(v3(-0.5, -0.5, 0.0), v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0)), 0));
        sc.meshes.push(md("cube", &box_rot(v3(-0.5, -0.5, 0.0), v3(0.5, 0.5, 1.0), 0.0), 0));
        let r = Affine::translate(t)
            .compose(&Affine::trs(V3::ZERO, v3(1.0, 0.4, 0.0), 0.3, V3::ONE));
        sc.instances.push(Instance {
            mesh: 0,
            transform: r.compose(&Affine::trs(V3::ZERO, v3(0.0, 0.0, 1.0), 0.0, V3::splat(200.0))),
            object_id: 1,
            binding: NONE,
            visible: true,
        });
        for (i, h) in heights.iter().enumerate() {
            let c = v3((-1.5 + i as f32) * 2.5 * fp, 0.0, 0.0);
            sc.instances.push(Instance {
                mesh: 1,
                transform: r.compose(&Affine::trs(c, v3(0.0, 0.0, 1.0), 0.3, v3(fp, fp, *h))),
                object_id: 2 + i as u32,
                binding: NONE,
                visible: true,
            });
        }
        sc.lights.push(Light::Sun { direction: sun_dir(&s).arr(), irradiance: [3.0; 3], angle: 0.0 });
        sc
    };
    let rc = {
        let sc = mk_c(V3::ZERO);
        render(&sc.flatten(), &settings(16, 0, 3))
    };
    for t in [V3::ZERO, v3(1e3, 1e3, 0.0), v3(1e4, 1e4, 0.0)] {
        let sc = mk_c(t);
        let two = cpu().render(&instances::prepare(&sc).expect("p"), &settings(16, 0, 3)).expect("r");
        let flat = render(&sc.flatten(), &settings(16, 0, 3));
        let (l2, a2, n) = compare_shadows(&rc, &two);
        let (lf, af, _) = compare_shadows(&rc, &flat);
        println!(
            "(c) instanced ground ×200 + boxes ×(1 cm, 2–30 mm) at {:>6.0} m: two-level lost {l2:5.1}% darkened {a2:4.1}%; flat lost {lf:5.1}% darkened {af:4.1}% (of {n})",
            t.x
        );
    }
    // (d) grazing sun on the tilted ground (1° and 0.2°), boxes 3 cm, at the origin and 1 km.
    for elev in [1.0f32, 0.2] {
        let mk = |t: V3| {
            let s = Setup { t, tilt: 0.3, elev, cam: 6.0 };
            let mut b = base(&s, fp);
            let m = b.mat(scenes::mat("g", [0.6, 0.6, 0.6], 0.0, 1.0));
            b.add("ground", &ground_quad(&s, 0.3), m, 1);
            boxes(&mut b, &s, &[0.002, 0.003, 0.005, 0.01], fp, m);
            b.scene
        };
        let r0 = direct(&mk(V3::ZERO));
        for t in [v3(1e3, 1e3, 0.0), v3(1e4, 1e4, 0.0)] {
            let o = direct(&mk(t));
            let (l, a, n) = compare_shadows(&r0, &o);
            println!(
                "(d) grazing sun {elev}° at {:>6.0} m: shadow px lost {l:5.1}% (of {n}), lit darkened {a:4.1}%",
                t.x
            );
        }
    }
}

/// (e) nearly coincident sheets: the upper of two parallel sheets δ apart must be the one seen.
/// (f) exact duplicates of a mesh whose vertices sit 1 km from its local origin, hit by short
///     rays (secondary-ray lengths): the documented tie order.
pub fn adv_coincident(_args: &[String]) {
    let r = cpu();
    for &far in &[0.0f32, 1e3] {
        for &delta in &[1e-2f32, 1e-3, 1e-4, 1e-5, 1e-6] {
            let mut sc = base_scene(160, 100, v3(far + 0.3, -1.2, 0.8), v3(far, 0.0, 0.0));
            sc.materials.push(scenes::mat("a", [0.8, 0.2, 0.2], 0.0, 0.8));
            sc.meshes.push(md("sheet", &quad(v3(-1.0, -1.0, 0.0), v3(2.0, 0.0, 0.0), v3(0.0, 2.0, 0.0)), 0));
            let tilt = Affine::trs(v3(far, 0.0, 0.0), v3(1.0, 0.4, 0.0), 0.3, V3::ONE);
            for (k, z) in [(1u32, 0.0f32), (2, delta)] {
                sc.instances.push(Instance {
                    mesh: 0,
                    transform: tilt.compose(&Affine::translate(v3(0.0, 0.0, z))),
                    object_id: k,
                    binding: NONE,
                    visible: true,
                });
            }
            let two = r.render(&instances::prepare(&sc).expect("p"), &settings(1, 0, 1)).expect("r");
            let flat = r
                .render(&instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("p"), &settings(1, 0, 1))
                .expect("r");
            let lower = |o: &RenderOutput| o.object_id.iter().filter(|&&i| i == 1).count();
            let hit = |o: &RenderOutput| o.object_id.iter().filter(|&&i| i != 0).count();
            let agree = two.object_id.iter().zip(&flat.object_id).filter(|(a, b)| a == b).count();
            println!(
                "(e) sheets δ={delta:.0e} m at {far:>5} m: lower sheet visible on two-level {}/{} px, flat {}/{} px; id agreement two-level vs flat {:.3}%",
                lower(&two),
                hit(&two),
                lower(&flat),
                hit(&flat),
                100.0 * agree as f64 / two.object_id.len() as f64
            );
        }
    }
    // (f)
    for &off in &[0.0f32, 1e2, 1e3] {
        let mut s = base_scene(32, 32, v3(0.0, -3.0, 2.0), V3::ZERO);
        s.materials.push(scenes::mat("a", [0.5, 0.5, 0.5], 0.0, 0.5));
        // a closed cylinder whose vertices sit `off` metres from the local origin
        let mut cyl = scenes::cylinder(v3(off, 0.0, 0.0), 0.5, 0.4, 16);
        cyl.n = None;
        s.meshes.push(md("cyl", &cyl, 0));
        let mut tfs = vec![];
        for k in 0..32u32 {
            let tf = Affine::trs(
                v3(1.5 * (k % 8) as f32, 1.5 * (k / 8) as f32, 0.0),
                v3(0.3, 0.5, 0.8),
                0.7 + 0.1 * k as f32,
                v3(1.3, 0.8, 1.0),
            )
            .compose(&Affine::translate(v3(-off, 0.0, 0.0)));
            tfs.push(tf);
            for c in 1..=2u32 {
                s.instances.push(Instance { mesh: 0, transform: tf, object_id: 2 * k + c, binding: NONE, visible: true });
            }
        }
        let two = instances::prepare(&s).expect("two");
        let flat = instances::prepare_frame(&s.flatten(), AccelMode::Flat).expect("flat");
        let (gt, gf) = (two.geo(), flat.geo());
        let mut rr = Sm(5);
        let (mut n, mut t_first, mut f_first) = (0, 0, 0);
        for i in 0..20_000usize {
            let tf = tfs[i % 32];
            let (a, b) = (rr.f() - 0.5, rr.f() - 0.5);
            let p = tf.point(v3(off + a * 0.6, b * 0.6, 0.4));
            let len = 1e-3 * (1.0 + 10.0 * rr.f());
            let o = p + tf.vector(v3(rr.f() - 0.5, rr.f() - 0.5, 1.0)).norm() * len;
            let d = (p - o).norm();
            let (ht, hf) = (gt.trace(o, d, f32::MAX, false), gf.trace(o, d, f32::MAX, false));
            if ht.tri == NONE || hf.tri == NONE {
                continue;
            }
            n += 1;
            let first = 2 * (i % 32) as u32 + 1;
            t_first += usize::from(gt.hit_tri(&ht).obj == first);
            f_first += usize::from(gf.hit_tri(&hf).obj == first);
        }
        println!(
            "(f) exact duplicates, mesh {off} m from its local origin, rays 1–11 mm long: {n} hits; first copy reported by flat {f_first}, two-level {t_first}"
        );
    }
}
