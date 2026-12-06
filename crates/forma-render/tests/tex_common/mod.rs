//! The textured test scene shared by `tex_gpu` (CPU/GPU agreement) and `tex_cost` (cost and
//! memory): a floor with an sRGB checker and a normal map, a cut-out card, a glossy ball and
//! an HDRI world, each switchable.

use std::sync::Arc;

use forma_render::math::v3;
use forma_render::scenes;
use forma_world::film::{
    Channel, ColorSpace, Environment, FrameScene, Image, ImageData, Input, Interpolation,
    MaterialInputs, MeshSurface, NormalMap, TexRef, UvSet,
};

pub fn image(id: &str, w: u32, h: u32, ch: u8, cs: ColorSpace, data: ImageData) -> Image {
    let digest = forma_world::bridge::sha256::sha256_hex(format!("{id}{w}{h}{data:?}").as_bytes());
    let mut hash = [0u8; 32];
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

/// Corner UVs and tangents for a `scenes::quad(p, u, w)`: UV follows (u, w), the tangent
/// is `u` normalised with sign +1 (the quad's normal is `u × w`, so `N × T` points along w).
pub fn quad_surface(q: &scenes::Mesh, u: [f32; 3], rep: f32) -> MeshSurface {
    let uvs = [[0.0, 0.0], [rep, 0.0], [rep, rep], [0.0, rep]];
    let l = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
    let t = [u[0] / l, u[1] / l, u[2] / l, 1.0];
    let uv: Vec<[f32; 2]> =
        q.t.iter()
            .flat_map(|c| c.map(|i| uvs[i as usize]))
            .collect();
    let n = uv.len();
    MeshSurface {
        uv_sets: vec![UvSet {
            name: "UVMap".into(),
            uv: Arc::new(uv),
        }],
        tangents: Some(Arc::new(vec![t; n])),
        colors: None,
    }
}

/// Feature switches for [`scene`].
pub const ENV: u32 = 1;
pub const BASE: u32 = 2;
pub const NORMAL: u32 = 4;
pub const ALPHA: u32 = 8;
/// Principled v2 on the ball and floor: F82-tinted metal, specular IOR level and tint.
pub const V2: u32 = 16;
pub const ALL: u32 = ENV | BASE | NORMAL | ALPHA | V2;

pub fn scene(w: u32, h: u32, feats: u32) -> FrameScene {
    let mut b = scenes::Builder::new(scenes::camera(
        v3(0.0, -4.0, 1.2),
        v3(0.0, 0.0, 0.4),
        35.0,
        w,
        h,
    ));
    // 0: sRGB checker with a colour ramp (RGB, 64²).
    let mut chk = Vec::new();
    for y in 0..64u32 {
        for x in 0..64u32 {
            let on = ((x / 8) + (y / 8)) % 2 == 0;
            chk.extend_from_slice(&[
                if on { 230 } else { 30 },
                (x * 4) as u8,
                if on { 60 } else { 200 },
            ]);
        }
    }
    b.scene.images.push(image(
        "chk",
        64,
        64,
        3,
        ColorSpace::Srgb,
        ImageData::U8(chk),
    ));
    // 1: tangent-space normal map of sinusoidal bumps (non-colour, 32²).
    let mut nm = Vec::new();
    for y in 0..32u32 {
        for x in 0..32u32 {
            let a = 0.5 * (x as f32 * 0.6).sin();
            let c = 0.4 * (y as f32 * 0.45).cos();
            let l = (a * a + c * c + 1.0).sqrt();
            for v in [a / l, c / l, 1.0 / l] {
                nm.push(((0.5 + 0.5 * v) * 255.0).round() as u8);
            }
        }
    }
    b.scene.images.push(image(
        "nrm",
        32,
        32,
        3,
        ColorSpace::NonColor,
        ImageData::U8(nm),
    ));
    // 2: RGBA leaf with circular holes in the alpha (16²).
    let mut leaf = Vec::new();
    for y in 0..16i32 {
        for x in 0..16i32 {
            let d = (x - 8) * (x - 8) + (y - 8) * (y - 8);
            let a = if d < 20 {
                0
            } else if d < 30 {
                128
            } else {
                255
            };
            leaf.extend_from_slice(&[40, 180, 60, a]);
        }
    }
    b.scene.images.push(image(
        "leaf",
        16,
        16,
        4,
        ColorSpace::Srgb,
        ImageData::U8(leaf),
    ));
    // 3: HDRI with a sun (linear float, 64×32).
    let (ew, eh) = (64u32, 32u32);
    let mut env = Vec::new();
    for y in 0..eh {
        for x in 0..ew {
            let sun = if x == 20 && y == 24 { 800.0 } else { 0.0 };
            env.extend_from_slice(&[0.3 + sun, 0.35 + 0.01 * y as f32 + sun, 0.5 + 0.6 * sun]);
        }
    }
    b.scene.images.push(image(
        "env",
        ew,
        eh,
        3,
        ColorSpace::Linear,
        ImageData::F32(env),
    ));
    if feats & ENV != 0 {
        b.scene.environment = Some(Environment {
            image: 3,
            strength: [1.2; 3],
            rotation: [0.1, -0.2, 0.7],
            interpolation: Interpolation::Linear,
        });
    } else {
        b.scene.world.radiance = [0.6, 0.65, 0.8];
    }

    // Floor: checker base colour, normal map, rough dielectric.
    let mut floor = scenes::mat("floor", [0.5; 3], 0.0, 0.4);
    let mut fi = MaterialInputs::from_constants(&floor);
    if feats & BASE != 0 {
        fi.base_color = Input::Tex {
            tex: TexRef::plain(0),
            fallback: [0.5; 3],
        };
    }
    if feats & NORMAL != 0 {
        fi.normal = Some(NormalMap {
            tex: TexRef::plain(1),
            strength: 0.9,
        });
    }
    if feats & V2 != 0 {
        fi.specular_weight = 0.6;
        fi.specular_ior = 1.45;
        fi.specular_color = Input::Const([1.0, 0.8, 0.6]);
    }
    floor.inputs = Some(Arc::new(fi));
    let fm = b.mat(floor);
    let (u, wv) = (v3(6.0, 0.0, 0.0), v3(0.0, 6.0, 0.0));
    let q = scenes::quad(v3(-3.0, -3.0, 0.0), u, wv);
    let k = b.add("floor", &q, fm, 1);
    b.scene.meshes[k].surface = Some(Arc::new(quad_surface(&q, u.arr(), 6.0)));

    // Standing card: base colour and alpha from the RGBA leaf, two-sided cut-out.
    let mut card = scenes::mat("card", [0.5; 3], 0.0, 0.6);
    let mut ci = MaterialInputs::from_constants(&card);
    ci.base_color = Input::Tex {
        tex: TexRef::plain(2),
        fallback: [0.2, 0.7, 0.2],
    };
    let mut at = TexRef::plain(2);
    at.channel = Channel::A;
    if feats & ALPHA != 0 {
        ci.opacity = Input::Tex {
            tex: at,
            fallback: 1.0,
        };
    }
    card.inputs = Some(Arc::new(ci));
    let cm = b.mat(card);
    let (u, wv) = (v3(1.6, 0.0, 0.0), v3(0.0, 0.0, 1.2));
    let q = scenes::quad(v3(-0.8, 0.0, 0.0), u, wv);
    let k = b.add("card", &q, cm, 2);
    b.scene.meshes[k].surface = Some(Arc::new(quad_surface(&q, u.arr(), 3.0)));
    // An untextured glossy ball behind it (constant material next to textured ones).
    let mut ball = scenes::mat("ball", [0.8, 0.6, 0.3], 1.0, 0.25);
    if feats & V2 != 0 {
        let mut bi = MaterialInputs::from_constants(&ball);
        bi.base_metalness = Input::Const(0.7);
        bi.specular_color = Input::Const([0.6, 0.9, 1.0]);
        ball.inputs = Some(Arc::new(bi));
    }
    let ball = b.mat(ball);
    b.add(
        "ball",
        &scenes::sphere(v3(0.6, 1.0, 0.45), 0.45, 32, 16, true),
        ball,
        3,
    );
    b.scene
}
