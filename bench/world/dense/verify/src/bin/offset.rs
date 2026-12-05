//! Claim 3 (and the offset part of claim 2): the scale-relative ray offset with `T_MIN = 0`
//! changes the flat path too. This binary only uses APIs that exist at the base revision
//! (21ea9fc), so the same source renders "before" (base) and "after" (head).
//!
//! usage: offset <out_dir> [--spp N]
//!
//! Every variant is the same physical scene — a floor with four boxes of heights 2, 5, 10 and
//! 30 % of a unit, lit by a sun only (no world light, direct light only, so shadows are black) —
//! moved away from the origin, scaled down to millimetres, or seen through a long lens from far
//! away. An exact renderer gives the same image for every variant; each image is written as PFM
//! for the comparison step (`verify offset-compare`), and a shadow/acne summary is printed.

use dense_verify::*;
use forma_render::math::{v3, V3};
use forma_render::scenes::{self, box_rot, quad, Builder};
use forma_world::film::{FrameScene, Light};

const W: u32 = 192;
const H: u32 = 120;

/// `t`: translation; `s`: scale; `k`: camera distance factor (lens × k, same framing);
/// `elev`: sun elevation (degrees).
fn scene(t: V3, s: f32, k: f32, elev: f32) -> FrameScene {
    let target = t + v3(0.0, 0.0, 0.05) * s;
    let eye0 = t + v3(0.35, -1.6, 0.9) * s;
    let eye = target + (eye0 - target) * k;
    let mut cam = scenes::camera(eye, target, 35.0 * f64::from(k), W, H);
    let d = f64::from((eye - target).len());
    cam.clip = [d * 0.2, d * 5.0];
    let mut b = Builder::new(cam);
    let floor = b.mat(scenes::mat("floor", [0.6, 0.6, 0.6], 0.0, 1.0));
    let white = b.mat(scenes::mat("box", [0.8, 0.8, 0.8], 0.0, 1.0));
    b.add(
        "floor",
        &quad(t + v3(-3.0, -3.0, 0.0) * s, v3(6.0, 0.0, 0.0) * s, v3(0.0, 6.0, 0.0) * s),
        floor,
        1,
    );
    for (i, h) in [0.02f32, 0.05, 0.1, 0.3].iter().enumerate() {
        let x = -0.45 + 0.3 * i as f32;
        let c = t + v3(x, 0.15, 0.0) * s;
        b.add(
            "box",
            &box_rot(c - v3(0.06, 0.06, 0.0) * s, c + v3(0.06, 0.06, *h) * s, 0.3),
            white,
            2 + i as u32,
        );
    }
    let e = elev.to_radians();
    let dir = v3(-0.6 * e.cos(), 0.8 * e.cos(), e.sin());
    b.scene.lights.push(Light::Sun {
        direction: dir.arr(),
        irradiance: [3.0, 3.0, 3.0],
        angle: 0.0,
    });
    b.scene
}

pub struct Variant {
    pub name: &'static str,
    pub t: V3,
    pub s: f32,
    pub k: f32,
    pub elev: f32,
}

pub fn variants() -> Vec<Variant> {
    let mut v = Vec::new();
    for &elev in &[25.0f32, 4.0] {
        let tag = |a: &'static str, b: &'static str| if elev > 10.0 { a } else { b };
        v.push(Variant { name: tag("origin", "origin_grazing"), t: V3::ZERO, s: 1.0, k: 1.0, elev });
        v.push(Variant { name: tag("at_1e3m", "at_1e3m_grazing"), t: v3(1e3, 1e3, 0.0), s: 1.0, k: 1.0, elev });
        v.push(Variant { name: tag("at_1e4m", "at_1e4m_grazing"), t: v3(1e4, 1e4, 0.0), s: 1.0, k: 1.0, elev });
    }
    v.push(Variant { name: "at_3e4m", t: v3(3e4, 0.0, 0.0), s: 1.0, k: 1.0, elev: 25.0 });
    v.push(Variant { name: "mm_scale_close", t: V3::ZERO, s: 1e-3, k: 1.0, elev: 25.0 });
    v.push(Variant { name: "mm_scale_cam_x100", t: V3::ZERO, s: 1e-3, k: 100.0, elev: 25.0 });
    v.push(Variant { name: "mm_scale_cam_x1000", t: V3::ZERO, s: 1e-3, k: 1000.0, elev: 25.0 });
    v.push(Variant { name: "unit_cam_x100", t: V3::ZERO, s: 1.0, k: 100.0, elev: 25.0 });
    v.push(Variant { name: "unit_cam_x1000", t: V3::ZERO, s: 1.0, k: 1000.0, elev: 25.0 });
    v.push(Variant { name: "km_scale", t: V3::ZERO, s: 1e3, k: 1.0, elev: 25.0 });
    v
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let out = args.get(1).cloned().unwrap_or_else(|| "offset_out".into());
    let spp: u32 = args
        .iter()
        .position(|a| a == "--spp")
        .and_then(|i| args.get(i + 1))
        .and_then(|s| s.parse().ok())
        .unwrap_or(16);
    std::fs::create_dir_all(&out).expect("out dir");
    println!("offset sheet: {W}x{H}, {spp} spp, direct light only; loadavg {}", loadavg());
    for v in variants() {
        let sc = scene(v.t, v.s, v.k, v.elev);
        let o = render(&sc, &settings(spp, 0, 7));
        o.save_pfm(format!("{out}/{}.pfm", v.name)).expect("pfm");
        let ids: Vec<u8> = o.object_id.iter().map(|&i| i as u8).collect();
        std::fs::write(format!("{out}/{}.ids", v.name), ids).expect("ids");
        println!("{:<22} mean {:.5}", v.name, mean(&o.color));
    }
}
