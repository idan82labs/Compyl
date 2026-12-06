//! Materials track, D2/D3: software texture sampling, mips and the HDRI world on the CPU
//! integrator (the GPU kernel is compared with it in `tex_gpu.rs`).

mod common;

use std::sync::Arc;

use common::settings;
use forma_render::math::{v3, V3};
use forma_render::scene::pack::Params;
use forma_render::scene::textures::{self, euler_xyz, mip_chain, pack_static, slot, SLOT_WORDS};
use forma_render::shading::texture::{env_eval, env_pdf, env_sample, slot_rgba};
use forma_render::{scenes, Backend, Renderer};
use forma_world::film::{
    ColorSpace, Environment, FrameScene, Image, ImageData, Input, Interpolation, MaterialInputs,
    MeshSurface, TexRef, UvSet,
};

fn image(id: &str, w: u32, h: u32, ch: u8, cs: ColorSpace, data: ImageData) -> Image {
    let mut hash = [0u8; 32];
    let s = format!("{id}{w}{h}{ch}{cs:?}{:?}", data);
    let digest = forma_world::bridge::sha256::sha256_hex(s.as_bytes());
    for (i, b) in hash.iter_mut().enumerate() {
        *b = u8::from_str_radix(&digest[2 * i..2 * i + 2], 16).expect("hex");
    }
    Image {
        id: id.into(),
        width: w,
        height: h,
        channels: ch,
        color_space: cs,
        alpha_premultiplied: false,
        data: Arc::new(data),
        content_hash: hash,
    }
}

fn srgb(v: f32) -> f32 {
    if v <= 0.04045 {
        v / 12.92
    } else {
        ((v + 0.055) / 1.055).powf(2.4)
    }
}

/// Independent Cycles-style bilinear (REPEAT) on stored values, sRGB decoded afterwards.
fn reference_bilinear(img: &[u8], w: i32, h: i32, u: f32, v: f32) -> [f32; 3] {
    let (x, y) = (u * w as f32 - 0.5, v * h as f32 - 0.5);
    let (ix, iy) = (x.floor() as i32, y.floor() as i32);
    let (tx, ty) = (x - ix as f32, y - iy as f32);
    let at = |x: i32, y: i32, c: usize| -> f32 {
        let (x, y) = (x.rem_euclid(w), y.rem_euclid(h));
        img[((y * w + x) * 3) as usize + c] as f32 / 255.0
    };
    let mut out = [0f32; 3];
    for (c, o) in out.iter_mut().enumerate() {
        let s = (1.0 - ty) * ((1.0 - tx) * at(ix, iy, c) + tx * at(ix + 1, iy, c))
            + ty * ((1.0 - tx) * at(ix, iy + 1, c) + tx * at(ix + 1, iy + 1, c));
        *o = srgb(s);
    }
    out
}

fn textured_scene(img: Image, w: u32, h: u32) -> FrameScene {
    // A unit quad facing −Y at y = 0 seen by a long lens from −Y: UV (0, 0) bottom-left.
    let mut b = scenes::Builder::new(scenes::camera(
        v3(0.5, -40.0, 0.5),
        v3(0.5, 0.0, 0.5),
        2000.0,
        w,
        h,
    ));
    let mut m = scenes::emitter("tex", [1.0; 3]);
    let mut inp = MaterialInputs::from_constants(&m);
    inp.base_color = Input::Const([0.0; 3]);
    inp.emission = Input::Tex {
        tex: TexRef::plain(0),
        fallback: [0.5; 3],
    };
    m.inputs = Some(Arc::new(inp));
    let mat = b.mat(m);
    let q = scenes::quad(v3(0.0, 0.0, 0.0), v3(1.0, 0.0, 0.0), v3(0.0, 0.0, 1.0));
    let k = b.add("quad", &q, mat, 1);
    // Corner UVs follow the quad's vertices (p, p+u, p+u+w, p+w).
    let uvs = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    let tri_uv: Vec<[f32; 2]> =
        q.t.iter()
            .flat_map(|t| t.map(|i| uvs[i as usize]))
            .collect();
    b.scene.meshes[k].surface = Some(Arc::new(MeshSurface {
        uv_sets: vec![UvSet {
            name: "UVMap".into(),
            uv: Arc::new(tri_uv),
        }],
        tangents: None,
        colors: None,
    }));
    b.scene.images.push(img);
    b.scene
}

#[test]
fn level0_lookup_is_cycles_bilinear() {
    let (w, h) = (5i32, 3i32);
    let texels: Vec<u8> = (0..w * h * 3)
        .map(|i| ((i * 37 + 11) % 256) as u8)
        .collect();
    let img = image(
        "t",
        w as u32,
        h as u32,
        3,
        ColorSpace::Srgb,
        ImageData::U8(texels.clone()),
    );
    let scene = textured_scene(img, 8, 8);
    let mut notes = vec![];
    let t = pack_static(&scene, scene.materials.len(), &mut notes).expect("textures");
    let rec = t.data[t.mat_tab as usize] as usize;
    let k = rec + 1 + slot::EMIT * SLOT_WORDS;
    let sl = &t.data[k..k + SLOT_WORDS];
    let mut worst = 0f32;
    for i in 0..400 {
        let u = -0.7 + 2.3 * ((i * 7919) % 400) as f32 / 400.0;
        let v = -0.4 + 1.9 * ((i * 104_729) % 400) as f32 / 400.0;
        let a = slot_rgba(&t.data, t.img_tab, sl, [u, v], f32::NEG_INFINITY);
        let b = reference_bilinear(&texels, w, h, u, v);
        for c in 0..3 {
            worst = worst.max((a[c] - b[c]).abs());
        }
    }
    println!("level 0 vs reference bilinear: max |Δ| {worst:.2e}");
    assert!(worst < 1e-5);
}

#[test]
fn mips_filter_linear_values_and_renormalise_normals() {
    // 2×2 sRGB black/white: level 1 is the sRGB encoding of linear 0.5 (188), not 128.
    let img = image(
        "chk",
        2,
        2,
        3,
        ColorSpace::Srgb,
        ImageData::U8(vec![0, 0, 0, 255, 255, 255, 255, 255, 255, 0, 0, 0]),
    );
    let c = mip_chain(&img, false);
    assert_eq!(c.levels.len(), 2);
    let p = c.levels[1].2[0];
    assert_eq!(p & 0xff, 188, "level-1 texel {:#x}", p);
    // Two opposite tilted normals average to +Z, renormalised: (128, 128, 255).
    let n = |x: f32, z: f32| [(0.5 + 0.5 * x) * 255.0, 127.5, (0.5 + 0.5 * z) * 255.0];
    let (a, b) = (n(0.6, 0.8), n(-0.6, 0.8));
    let data: Vec<u8> = [a, b, b, a]
        .iter()
        .flatten()
        .map(|v| v.round() as u8)
        .collect();
    let img = image("nrm", 2, 2, 3, ColorSpace::NonColor, ImageData::U8(data));
    let c = mip_chain(&img, true);
    let p = c.levels[1].2[0];
    let z = ((p >> 16) & 0xff) as f32 / 255.0 * 2.0 - 1.0;
    println!("normal mip z = {z}");
    assert!(z > 0.99, "{z}");
}

#[test]
fn textured_quad_renders_its_texture_upright() {
    // 4×4 image, row 0 at the bottom: the top-left pixel of the render shows texel (0, 3).
    let mut data = vec![0u8; 4 * 4 * 3];
    for y in 0..4 {
        for x in 0..4 {
            let i = (y * 4 + x) * 3;
            data[i] = (60 * x) as u8;
            data[i + 1] = (60 * y) as u8;
            data[i + 2] = 40;
        }
    }
    let img = image("grad", 4, 4, 3, ColorSpace::Linear, ImageData::U8(data));
    let scene = textured_scene(img, 16, 16);
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    let mut s = settings(64, 1, 3);
    s.texture_lod_bias = f32::NEG_INFINITY;
    let o = common::render(&r, &scene, &s);
    let at = |x: usize, y: usize| o.color[y * 16 + x];
    let tl = at(1, 1);
    let br = at(14, 14);
    println!("top-left {tl:?} bottom-right {br:?}");
    // Top-left: low u (red ≈ 0), high v (green ≈ 180/255); bottom-right the reverse.
    assert!(tl[0] < 0.1 && tl[1] > 0.6, "{tl:?}");
    assert!(br[0] > 0.6 && br[1] < 0.1, "{br:?}");
}

fn env_params(t: &textures::TexStatic) -> Params {
    let mut p = Params::default();
    textures::apply_params(&mut p, Some(t), &[], -1.0);
    p
}

fn env_scene(data: Vec<f32>, w: u32, h: u32, rot: [f32; 3]) -> FrameScene {
    let mut s = scenes::furnace(8, 8);
    s.images = vec![image(
        "env",
        w,
        h,
        3,
        ColorSpace::Linear,
        ImageData::F32(data),
    )];
    s.environment = Some(Environment {
        image: 0,
        strength: [2.0; 3],
        rotation: rot,
        interpolation: Interpolation::Linear,
    });
    s
}

fn sky(w: u32, h: u32) -> Vec<f32> {
    let mut d = Vec::new();
    for y in 0..h {
        for x in 0..w {
            let sun = (x == w / 3 && y == 3 * h / 4) as u32 as f32 * 500.0;
            d.extend_from_slice(&[
                0.2 + sun + 0.01 * x as f32,
                0.3 + 0.02 * y as f32,
                0.5 + sun,
            ]);
        }
    }
    d
}

#[test]
fn hdri_sampling_pdf_is_consistent_and_unbiased() {
    let (w, h) = (32u32, 16u32);
    let scene = env_scene(sky(w, h), w, h, [0.2, -0.4, 0.7]);
    let mut notes = vec![];
    let t = pack_static(&scene, scene.materials.len(), &mut notes).expect("env");
    let p = env_params(&t);
    // Reference ∫ L dω by a fine stratified grid over the sphere.
    let n = 1024;
    let mut reference = V3::ZERO;
    for i in 0..n {
        for j in 0..n / 2 {
            let phi = 2.0 * std::f32::consts::PI * (i as f32 + 0.5) / n as f32;
            let ct = 1.0 - 2.0 * (j as f32 + 0.5) / (n / 2) as f32;
            let st = (1.0 - ct * ct).sqrt();
            let d = v3(st * phi.cos(), st * phi.sin(), ct);
            reference += env_eval(&t.data, &p, d);
        }
    }
    reference = reference * (4.0 * std::f32::consts::PI / (n * n / 2) as f32);
    // Importance-sampled estimate and pdf consistency.
    let mut rng = forma_render::rng::Rng::new(7, 0, 1);
    let m = 400_000;
    let mut est = V3::ZERO;
    let mut worst_pdf = 0f32;
    // Samples within float rounding of a texel edge may look up the neighbouring texel.
    let mut n_off = 0usize;
    for _ in 0..m {
        let (d, pdf) = env_sample(&t.data, &p, rng.f(), rng.f());
        if pdf <= 0.0 {
            continue;
        }
        let q = env_pdf(&t.data, &p, d);
        let e = (q - pdf).abs() / pdf;
        if e > 1e-3 {
            n_off += 1;
        } else {
            worst_pdf = worst_pdf.max(e);
        }
        est += env_eval(&t.data, &p, d) * (1.0 / pdf);
    }
    est = est * (1.0 / m as f32);
    let rel = ((est - reference).len() / reference.len()).abs();
    println!(
        "∫L dω: grid {reference:?}, importance {est:?} (rel {rel:.4}); pdf mismatch: \
         {n_off}/{m} samples on texel edges, worst elsewhere {worst_pdf:.2e}"
    );
    assert!(
        worst_pdf < 1e-3 && (n_off as f64) < 1e-3 * m as f64,
        "{worst_pdf} {n_off}"
    );
    assert!(rel < 0.01, "{rel}");
}

#[test]
fn hdri_rotation_matches_blender_mapping() {
    // The lookup direction is R · d (Cycles: Mapping on the Generated coordinate).
    let r = euler_xyz([0.0, 0.0, std::f32::consts::FRAC_PI_2]);
    let d = [0.0f32, 1.0, 0.0];
    let l = [
        r[0][0] * d[0] + r[0][1] * d[1] + r[0][2] * d[2],
        r[1][0] * d[0] + r[1][1] * d[1] + r[1][2] * d[2],
        r[2][0] * d[0] + r[2][1] * d[1] + r[2][2] * d[2],
    ];
    // Rz(90°) · (0, 1, 0) = (−1, 0, 0).
    assert!(
        (l[0] + 1.0).abs() < 1e-6 && l[1].abs() < 1e-6 && l[2].abs() < 1e-6,
        "{l:?}"
    );
}

#[test]
fn constant_hdri_equals_constant_world() {
    // An HDRI of constant 0.5 at strength 2 lights the furnace like a world of radiance 1.
    let (w, h) = (16u32, 8u32);
    let hd = env_scene(vec![0.5; (w * h * 3) as usize], w, h, [0.3, 0.1, 1.2]);
    let flat = scenes::furnace(32, 32);
    let mut hd32 = hd;
    hd32.camera = flat.camera.clone();
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    let s = settings(128, 8, 5);
    let a = common::render(&r, &flat, &s);
    let b = common::render(&r, &hd32, &s);
    let mean = |c: &[[f32; 3]]| {
        c.iter()
            .map(|p| (p[0] + p[1] + p[2]) as f64 / 3.0)
            .sum::<f64>()
            / c.len() as f64
    };
    let (ma, mb) = (mean(&a.color), mean(&b.color));
    println!("furnace mean: world 1.0 → {ma:.5}, HDRI 0.5 × 2 → {mb:.5}");
    assert!((mb / ma - 1.0).abs() < 0.005, "{ma} {mb}");
}
