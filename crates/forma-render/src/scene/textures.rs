//! film/2 textures in renderer form (materials track): one flat `u32` buffer of images, mip
//! chains and material texture records shared by the CPU and GPU integrators, plus one
//! per-triangle buffer of corner UVs and tangents in BVH order.
//!
//! # Static buffer layout (`u32` words)
//!
//! ```text
//! [mat_tab .. + n_mats)      per material: word offset of its texture record, or NONE
//! [img_tab .. + n_images)    per image: word offset of its header
//! image header               flags (bit 0 float, bit 1 sRGB), n_levels, then per level
//!                            (texel offset, width, height, 0)
//! material record            MAT_WORDS: present-slot bits, N_SLOTS × SLOT_WORDS, normal strength,
//!                            Principled v2 words (`shading::principled::REC_*`)
//! ggx tables                 `shading::principled::TABLE_WORDS` f32 (when any v2 material)
//! texels                     8-bit images: one word per texel (RGBA8, R in the low byte, stored
//!                            as the file stores it: sRGB-encoded for sRGB images);
//!                            float images: four words per texel (f32 RGBA)
//! ```
//!
//! Mips are built once per image content hash (process-wide cache): 8-bit sRGB texels are
//! decoded before filtering and re-encoded; normal maps are renormalised. Level 0 is the
//! image itself, so a level-0 lookup is Cycles' (no texture cache): bilinear with the −0.5
//! texel offset on the stored values, sRGB decoded after interpolation.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

use forma_world::film::{
    Channel, ColorSpace, Extension, FrameScene, Image, ImageData, Input, Interpolation,
    MaterialInputs, TexRef,
};

pub const NONE: u32 = u32::MAX;
/// Per-triangle record: three corner UVs (6 × f32), three octahedral tangents
/// (`pack2x16snorm`), flags (bits 0–2: bitangent sign negative per corner; bit 3: tangents).
pub const TEXTRI_WORDS: usize = 10;
pub const SLOT_WORDS: usize = 12;
pub const N_SLOTS: usize = 6;
/// Material record words: present-slot bits, slots, normal strength, Principled v2 words
/// (`crate::shading::principled::REC_*`).
pub const MAT_WORDS: usize = crate::shading::principled::MAT_WORDS;
const _: () = assert!(1 + N_SLOTS * SLOT_WORDS == crate::shading::principled::REC_NSTRENGTH);

/// Material texture slots.
pub mod slot {
    pub const BASE: usize = 0;
    pub const METAL: usize = 1;
    pub const ROUGH: usize = 2;
    pub const EMIT: usize = 3;
    pub const OPACITY: usize = 4;
    pub const NORMAL: usize = 5;
}

/// One image's mip chain, as buffer words.
#[derive(Debug)]
pub struct MipChain {
    pub float: bool,
    pub srgb: bool,
    /// `(width, height, words)`.
    pub levels: Vec<(u32, u32, Vec<u32>)>,
}

/// Process-wide mip cache: `(content hash, is normal map)` → chain.
type MipCache = Mutex<HashMap<([u8; 32], bool), Arc<MipChain>>>;

fn cache() -> &'static MipCache {
    static C: OnceLock<MipCache> = OnceLock::new();
    C.get_or_init(|| Mutex::new(HashMap::new()))
}

fn srgb_decode_lut() -> &'static [f32; 256] {
    static L: OnceLock<[f32; 256]> = OnceLock::new();
    L.get_or_init(|| {
        let mut t = [0f32; 256];
        for (i, v) in t.iter_mut().enumerate() {
            *v = srgb_to_linear(i as f32 / 255.0);
        }
        t
    })
}

#[inline(always)]
pub fn srgb_to_linear(v: f32) -> f32 {
    if v <= 0.04045 {
        (v / 12.92).max(0.0)
    } else {
        ((v + 0.055) / 1.055).powf(2.4)
    }
}

fn linear_to_srgb(v: f32) -> f32 {
    if v <= 0.003_130_8 {
        (v * 12.92).max(0.0)
    } else {
        1.055 * v.powf(1.0 / 2.4) - 0.055
    }
}

/// RGBA of texel `i` as stored (u8 images: `0..=1`, not decoded).
fn texel_rgba(img: &Image, i: usize) -> [f32; 4] {
    let ch = img.channels as usize;
    let get = |c: usize| -> f32 {
        match img.data.as_ref() {
            ImageData::U8(d) => d[i * ch + c] as f32 / 255.0,
            ImageData::F32(d) => d[i * ch + c],
        }
    };
    match ch {
        1 => {
            let g = get(0);
            [g, g, g, 1.0]
        }
        2 => {
            let g = get(0);
            [g, g, g, get(1)]
        }
        3 => [get(0), get(1), get(2), 1.0],
        _ => [get(0), get(1), get(2), get(3)],
    }
}

fn pack8(c: [f32; 4]) -> u32 {
    let q = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round() as u32;
    q(c[0]) | (q(c[1]) << 8) | (q(c[2]) << 16) | (q(c[3]) << 24)
}

fn level_words(float: bool, px: &[[f32; 4]]) -> Vec<u32> {
    if float {
        px.iter().flat_map(|p| p.map(f32::to_bits)).collect()
    } else {
        px.iter().map(|&p| pack8(p)).collect()
    }
}

/// Build (or fetch) the mip chain of `img`. `normal`: renormalise vectors when filtering.
pub fn mip_chain(img: &Image, normal: bool) -> Arc<MipChain> {
    let key = (img.content_hash, normal);
    if let Some(c) = cache().lock().ok().and_then(|c| c.get(&key).cloned()) {
        return c;
    }
    let float = matches!(img.data.as_ref(), ImageData::F32(_));
    let srgb = !float && img.color_space == ColorSpace::Srgb;
    let (mut w, mut h) = (img.width as usize, img.height as usize);
    let n = w * h;
    // Level 0 exactly as stored; filtering works on linear values.
    let stored: Vec<[f32; 4]> = (0..n).map(|i| texel_rgba(img, i)).collect();
    let mut levels = vec![(w as u32, h as u32, level_words(float, &stored))];
    let lut = srgb_decode_lut();
    let to_lin = |p: [f32; 4]| -> [f32; 4] {
        if srgb {
            let d = |v: f32| lut[(v * 255.0).round() as usize];
            [d(p[0]), d(p[1]), d(p[2]), p[3]]
        } else if normal {
            [2.0 * p[0] - 1.0, 2.0 * p[1] - 1.0, 2.0 * p[2] - 1.0, p[3]]
        } else {
            p
        }
    };
    let from_lin = |p: [f32; 4]| -> [f32; 4] {
        if srgb {
            [
                linear_to_srgb(p[0]),
                linear_to_srgb(p[1]),
                linear_to_srgb(p[2]),
                p[3],
            ]
        } else if normal {
            let l = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1e-12);
            [
                0.5 + 0.5 * p[0] / l,
                0.5 + 0.5 * p[1] / l,
                0.5 + 0.5 * p[2] / l,
                p[3],
            ]
        } else {
            p
        }
    };
    let mut cur: Vec<[f32; 4]> = stored.into_iter().map(to_lin).collect();
    while w > 1 || h > 1 {
        let (nw, nh) = ((w / 2).max(1), (h / 2).max(1));
        let mut next = vec![[0f32; 4]; nw * nh];
        for y in 0..nh {
            for x in 0..nw {
                let mut acc = [0f32; 4];
                let (x0, y0) = (2 * x, 2 * y);
                let xs = if w > 1 {
                    [x0, (x0 + 1).min(w - 1)]
                } else {
                    [0, 0]
                };
                let ys = if h > 1 {
                    [y0, (y0 + 1).min(h - 1)]
                } else {
                    [0, 0]
                };
                for &yy in &ys {
                    for &xx in &xs {
                        let p = cur[yy * w + xx];
                        for c in 0..4 {
                            acc[c] += 0.25 * p[c];
                        }
                    }
                }
                next[y * nw + x] = acc;
            }
        }
        let enc: Vec<[f32; 4]> = next.iter().map(|&p| from_lin(p)).collect();
        levels.push((nw as u32, nh as u32, level_words(float, &enc)));
        // Keep filtering the re-encoded values so every level is what the shader reads.
        cur = enc.into_iter().map(to_lin).collect();
        w = nw;
        h = nh;
    }
    let chain = Arc::new(MipChain {
        float,
        srgb,
        levels,
    });
    if let Ok(mut c) = cache().lock() {
        c.insert(key, Arc::clone(&chain));
    }
    chain
}

/// The static texture buffer of a scene.
#[derive(Clone, Debug, Default)]
pub struct TexStatic {
    pub data: Vec<u32>,
    pub mat_tab: u32,
    pub img_tab: u32,
    /// Any material reads opacity (cut-out / stochastic transparency).
    pub alpha: bool,
    /// Any material is textured or has a normal map (per-triangle records needed).
    pub textured: bool,
    /// Bytes of texel data (all levels).
    pub texel_bytes: u64,
    /// Content key (images + records), for GPU upload reuse.
    pub key: u64,
    /// HDRI environment, when the scene has one.
    pub env: Option<EnvPack>,
    /// Word offset of the Principled v2 tables (`NONE`: no film/2 material).
    pub ggx: u32,
}

/// An equirectangular environment ready for lookup and importance sampling.
#[derive(Clone, Copy, Debug, Default)]
pub struct EnvPack {
    /// Word offset of the image header.
    pub hdr: u32,
    /// Word offset of the marginal CDF over rows (`h + 1` floats, bottom row first); the
    /// conditional CDFs (`w + 1` floats per row) follow.
    pub cdf: u32,
    pub w: u32,
    pub h: u32,
    /// Rows of the world → lookup rotation (Blender Mapping, Euler XYZ).
    pub rot: [[f32; 3]; 3],
    pub strength: [f32; 3],
}

/// Blender's Euler XYZ rotation matrix (`eul_to_mat3`): `Rz · Ry · Rx`.
pub fn euler_xyz(e: [f32; 3]) -> [[f32; 3]; 3] {
    let (ci, cj, ch) = (e[0].cos(), e[1].cos(), e[2].cos());
    let (si, sj, sh) = (e[0].sin(), e[1].sin(), e[2].sin());
    let (cc, cs) = (ci * ch, ci * sh);
    let (sc, ss) = (si * ch, si * sh);
    // Blender stores mat[col][row]; these are rows of the matrix acting on column vectors.
    [
        [cj * ch, sj * sc - cs, sj * cc + ss],
        [cj * sh, sj * ss + cc, sj * cs - sc],
        [-sj, cj * si, cj * ci],
    ]
}

/// Luminance-times-sin(theta) CDFs of the environment's level 0 (piecewise constant per
/// texel), appended to `d`. Returns the marginal CDF offset.
fn env_cdf(d: &mut Vec<u32>, chain: &MipChain) -> u32 {
    let (w, h, words) = (&chain.levels[0].0, &chain.levels[0].1, &chain.levels[0].2);
    let (w, h) = (*w as usize, *h as usize);
    let lum = |i: usize| -> f32 {
        let p = if chain.float {
            [
                f32::from_bits(words[4 * i]),
                f32::from_bits(words[4 * i + 1]),
                f32::from_bits(words[4 * i + 2]),
            ]
        } else {
            let q = words[i];
            let g = |s: u32| {
                let v = ((q >> s) & 0xff) as f32 / 255.0;
                if chain.srgb {
                    srgb_to_linear(v)
                } else {
                    v
                }
            };
            [g(0), g(8), g(16)]
        };
        (0.2126 * p[0] + 0.7152 * p[1] + 0.0722 * p[2]).max(0.0)
    };
    let marg = d.len();
    d.resize(marg + (h + 1) + h * (w + 1), 0);
    let mut row_sum = vec![0f64; h];
    for (y, rs) in row_sum.iter_mut().enumerate() {
        let st = (std::f64::consts::PI * (1.0 - (y as f64 + 0.5) / h as f64)).sin();
        let base = marg + (h + 1) + y * (w + 1);
        let mut acc = 0f64;
        d[base] = 0f32.to_bits();
        for x in 0..w {
            acc += f64::from(lum(y * w + x)) * st;
            d[base + x + 1] = (acc as f32).to_bits();
        }
        *rs = acc;
        for x in 0..=w {
            let v = if acc > 0.0 {
                f64::from(f32::from_bits(d[base + x])) / acc
            } else {
                (x as f64) / w as f64
            };
            d[base + x] = (v as f32).to_bits();
        }
        d[base + w] = 1f32.to_bits();
    }
    let total: f64 = row_sum.iter().sum();
    let mut acc = 0f64;
    d[marg] = 0f32.to_bits();
    for y in 0..h {
        acc += row_sum[y];
        let v = if total > 0.0 {
            acc / total
        } else {
            (y + 1) as f64 / h as f64
        };
        d[marg + y + 1] = (v as f32).to_bits();
    }
    d[marg + h] = 1f32.to_bits();
    marg as u32
}

fn put_slot(d: &mut [u32], t: &TexRef, uv_note: &mut bool) {
    if t.uv_set != 0 {
        *uv_note = true;
    }
    let ch = match t.channel {
        Channel::Rgb => 0,
        Channel::R => 1,
        Channel::G => 2,
        Channel::B => 3,
        Channel::A => 4,
    };
    let ext = match t.extension {
        Extension::Repeat => 0,
        Extension::Extend => 1,
        Extension::Clip => 2,
        Extension::Mirror => 3,
    };
    let interp = match t.interpolation {
        Interpolation::Linear => 0,
        Interpolation::Closest => 1,
    };
    d[0] = t.image;
    d[1] = ch | (ext << 4) | (interp << 8);
    d[2] = t.offset[0].to_bits();
    d[3] = t.offset[1].to_bits();
    d[4] = t.scale[0].to_bits();
    d[5] = t.scale[1].to_bits();
    d[6] = t.rotation.cos().to_bits();
    d[7] = t.rotation.sin().to_bits();
    d[8] = t.mul.to_bits();
    d[9] = t.add.to_bits();
}

fn put_const(d: &mut [u32], v: f32) {
    d[0] = NONE;
    d[8] = 0f32.to_bits();
    d[9] = v.to_bits();
}

fn fnv(h: &mut u64, w: &[u32]) {
    for &x in w {
        *h ^= u64::from(x);
        *h = h.wrapping_mul(0x0100_0000_01b3);
    }
}

/// Material texture records for `scene` (`n_mats` = packed material count, the grey
/// fallback included). `None` when no material uses film/2 textures or opacity.
pub fn pack_static(
    scene: &FrameScene,
    n_mats: usize,
    notes: &mut Vec<String>,
) -> Option<TexStatic> {
    let inputs: Vec<Option<&MaterialInputs>> = (0..n_mats)
        .map(|i| scene.materials.get(i).and_then(|m| m.inputs.as_deref()))
        .collect();
    // Every film/2 material gets a record: Principled v2 shading reads its words.
    let uses = |_: &MaterialInputs| -> bool { true };
    if !inputs.iter().flatten().any(|m| uses(m)) && scene.environment.is_none() {
        return None;
    }
    let normal_imgs: std::collections::BTreeSet<u32> = inputs
        .iter()
        .flatten()
        .filter_map(|m| m.normal.as_ref().map(|n| n.tex.image))
        .collect();
    let used_imgs: std::collections::BTreeSet<u32> = inputs
        .iter()
        .flatten()
        .flat_map(|m| {
            [
                m.base_color.tex(),
                m.base_metalness.tex(),
                m.specular_roughness.tex(),
                m.emission.tex(),
                m.opacity.tex(),
                m.normal.as_ref().map(|n| &n.tex),
            ]
            .into_iter()
            .flatten()
            .map(|t| t.image)
            .collect::<Vec<_>>()
        })
        .collect();
    let mut out = TexStatic::default();
    let n_img = scene.images.len();
    let mut d: Vec<u32> = vec![NONE; n_mats + n_img];
    out.mat_tab = 0;
    out.img_tab = n_mats as u32;
    // Material records.
    let mut uv_note = false;
    let mut any_v2 = false;
    for (i, m) in inputs.iter().enumerate() {
        let Some(m) = m.filter(|m| uses(m)) else {
            continue;
        };
        let off = d.len();
        d[i] = off as u32;
        d.resize(off + MAT_WORDS, 0);
        let rec = &mut d[off..off + MAT_WORDS];
        let mut bits = 0u32;
        let mut slot_of = |s: usize, t: Option<&TexRef>, rec: &mut [u32]| {
            if let Some(t) = t {
                bits |= 1 << s;
                put_slot(
                    &mut rec[1 + s * SLOT_WORDS..1 + (s + 1) * SLOT_WORDS],
                    t,
                    &mut uv_note,
                );
            }
        };
        slot_of(slot::BASE, m.base_color.tex(), rec);
        slot_of(slot::METAL, m.base_metalness.tex(), rec);
        slot_of(slot::ROUGH, m.specular_roughness.tex(), rec);
        slot_of(slot::EMIT, m.emission.tex(), rec);
        slot_of(slot::OPACITY, m.opacity.tex(), rec);
        slot_of(slot::NORMAL, m.normal.as_ref().map(|n| &n.tex), rec);
        if let Input::Const(a) = m.opacity {
            if a < 1.0 {
                bits |= 1 << slot::OPACITY;
                let s = 1 + slot::OPACITY * SLOT_WORDS;
                put_const(&mut rec[s..s + SLOT_WORDS], a.clamp(0.0, 1.0));
            }
        }
        if bits & (1 << slot::OPACITY) != 0 {
            out.alpha = true;
        }
        if bits & !(1 << slot::OPACITY) != 0 || m.opacity.tex().is_some() {
            out.textured = true;
        }
        rec[0] = bits;
        rec[crate::shading::principled::REC_NSTRENGTH] =
            m.normal.as_ref().map_or(1.0f32, |n| n.strength).to_bits();
        let tint = m.specular_color.value();
        let v2 = crate::shading::principled::record_words(m.specular_ior, m.specular_weight, tint);
        rec[crate::shading::principled::REC_V2..crate::shading::principled::REC_V2 + 10]
            .copy_from_slice(&v2);
        any_v2 = true;
    }
    if uv_note {
        notes.push("TEXTURE_UV_SET_NOT_RENDER_UV_USES_RENDER_UV".into());
    }
    out.ggx = NONE;
    if any_v2 {
        out.ggx = d.len() as u32;
        d.extend_from_slice(crate::shading::principled::table_words());
    }
    // Images: headers and texels.
    for (i, img) in scene.images.iter().enumerate() {
        if !used_imgs.contains(&(i as u32)) {
            continue;
        }
        let chain = mip_chain(img, normal_imgs.contains(&(i as u32)));
        let hdr = d.len();
        d[out.img_tab as usize + i] = hdr as u32;
        let nl = chain.levels.len();
        d.resize(hdr + 2 + 4 * nl, 0);
        d[hdr] = u32::from(chain.float) | (u32::from(chain.srgb) << 1);
        d[hdr + 1] = nl as u32;
        for (l, (w, h, words)) in chain.levels.iter().enumerate() {
            let off = d.len();
            d[hdr + 2 + 4 * l] = off as u32;
            d[hdr + 3 + 4 * l] = *w;
            d[hdr + 4 + 4 * l] = *h;
            d.extend_from_slice(words);
            out.texel_bytes += 4 * words.len() as u64;
        }
    }
    // HDRI environment.
    if let Some(e) = &scene.environment {
        match scene.images.get(e.image as usize) {
            Some(img) => {
                let chain = mip_chain(img, false);
                let hdr = d.len();
                let l0 = &chain.levels[0];
                d.extend_from_slice(&[
                    u32::from(chain.float) | (u32::from(chain.srgb) << 1),
                    1,
                    (hdr + 6) as u32,
                    l0.0,
                    l0.1,
                    0,
                ]);
                d.extend_from_slice(&l0.2);
                out.texel_bytes += 4 * l0.2.len() as u64;
                let cdf = env_cdf(&mut d, &chain);
                if e.interpolation == Interpolation::Closest {
                    notes.push("ENV_CLOSEST_INTERPOLATION_AS_LINEAR".into());
                }
                out.env = Some(EnvPack {
                    hdr: hdr as u32,
                    cdf,
                    w: l0.0,
                    h: l0.1,
                    rot: euler_xyz(e.rotation),
                    strength: e.strength,
                });
            }
            None => notes.push("ENV_IMAGE_MISSING".into()),
        }
    }
    let mut key = 0xcbf2_9ce4_8422_2325u64;
    fnv(&mut key, &d);
    out.key = key;
    out.data = d;
    Some(out)
}

/// Octahedral encoding of a unit vector as `pack2x16snorm` (same as the normal encoding).
fn oct(v: [f32; 3]) -> u32 {
    crate::math::oct_encode(crate::math::v3(v[0], v[1], v[2]))
}

/// Per-triangle surface records in `order` (BVH primitive order). `corner(p)` gives the
/// source triangle `p`'s `(uv, tangent)` per corner.
pub fn pack_tri_records(
    order: &[u32],
    uv: &[[[f32; 2]; 3]],
    tan: &[Option<[[f32; 4]; 3]>],
) -> Vec<u32> {
    let mut d = Vec::with_capacity(order.len() * TEXTRI_WORDS);
    for &p in order {
        let p = p as usize;
        let u = uv[p];
        for c in u {
            d.push(c[0].to_bits());
            d.push(c[1].to_bits());
        }
        match tan[p] {
            Some(t) => {
                let mut flags = 8u32;
                for (k, c) in t.iter().enumerate() {
                    d.push(oct([c[0], c[1], c[2]]));
                    if c[3] < 0.0 {
                        flags |= 1 << k;
                    }
                }
                d.push(flags);
            }
            None => {
                d.extend_from_slice(&[0, 0, 0, 0]);
            }
        }
    }
    d
}

/// Fill the texture / HDRI parameters (all off without textures: v1 behaviour).
pub fn apply_params(
    p: &mut super::pack::Params,
    t: Option<&TexStatic>,
    tri: &[u32],
    lod_bias: f32,
) {
    p.tex_flags = 0;
    p.env_hdr = NONE;
    p.ggx_tab = NONE;
    let Some(t) = t else {
        return;
    };
    p.ggx_tab = t.ggx;
    if t.ggx != NONE {
        p.tex_flags |= 4;
    }
    if t.textured && !tri.is_empty() {
        p.tex_flags |= 1;
    }
    if t.alpha {
        p.tex_flags |= 2;
    }
    p.tex_mat_tab = t.mat_tab;
    p.tex_img_tab = t.img_tab;
    p.tex_lod_bias = if lod_bias.is_finite() {
        lod_bias
    } else {
        -1e30
    };
    if let Some(e) = &t.env {
        p.env_hdr = e.hdr;
        p.env_cdf = e.cdf;
        p.env_w = e.w;
        p.env_h = e.h;
        p.env_r0 = crate::math::V3::from_arr(e.rot[0]);
        p.env_r1 = crate::math::V3::from_arr(e.rot[1]);
        p.env_r2 = crate::math::V3::from_arr(e.rot[2]);
        p.env_s0 = e.strength[0];
        p.env_s1 = e.strength[1];
        p.env_s2 = e.strength[2];
    }
}
