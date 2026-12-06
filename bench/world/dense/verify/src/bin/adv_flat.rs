//! Parts (a) and (b) of `adv` on the flat path only, so the same source builds at the base
//! revision (21ea9fc) for a before/after comparison.

use dense_verify::*;
use forma_render::math::{v3, V3};
use forma_render::scenes;
use forma_render::RenderOutput;
use forma_world::film::{FrameScene, Light};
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
fn compare_shadows(reference: &RenderOutput, test: &RenderOutput) -> (f64, f64, usize) {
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


fn q(v: &mut [f32], f: f64) -> f32 {
    v.sort_by(f32::total_cmp);
    v[((v.len() - 1) as f64 * f) as usize]
}

fn main() {
    println!("adv_flat (flat path only; builds at base and head): {W}x{H}, 16 spp, sun only; loadavg {}", loadavg());
    let heights = [0.002f32, 0.005, 0.01, 0.03];
    let fp = 0.01f32;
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
        let o = direct(&mk_a(g, &s0));
        let (l, a, n) = compare_shadows(&reference, &o);
        println!("(a) tilted ground half-size {g:>6} m, boxes 2-30 mm: shadow px lost {l:5.1}% (of {n}), lit darkened {a:4.1}%");
    }
    let refb = direct(&mk_a(5.0, &s0));
    for (r, ang, n) in [(5.0f32, 0.2f32, 200u32), (5.0, 0.2, 20_000), (50.0, 0.02, 20_000)] {
        let mut b = base(&s0, fp);
        let m = b.mat(scenes::mat("g", [0.6, 0.6, 0.6], 0.0, 1.0));
        b.add("ground", &ground_fan(&s0, r, ang, n), m, 1);
        boxes(&mut b, &s0, &heights, fp, m);
        let o = direct(&b.scene);
        let (l, a, nn) = compare_shadows(&refb, &o);
        println!("(b) sliver fan ground r={r} m, apex {:.1e} rad: shadow px lost {l:5.1}% (of {nn}), lit darkened {a:4.1}%", ang / n as f32);
    }
}
