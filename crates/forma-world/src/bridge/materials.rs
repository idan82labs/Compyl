//! film/2 surface data from a pull (materials track): the `surface` section of
//! `scene.json` (`forma.surface/1`, written by `blender/forma_bridge/surface.py`), the
//! per-corner attributes in `meshes[].corners`, and the texel files in `images/`.
//!
//! Everything read here is either exact (a constant, an image texture chain the renderer
//! evaluates as Cycles does, Blender's own MikkTSpace tangents) or carries a machine code
//! that `film_build` turns into Estimated provenance and a `MATERIAL_ESTIMATED` note.

use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Arc;

use serde_json::Value;

use super::buffers::Buffers;
use super::load::Affine;
use super::schema::BufRef;
use super::sha256::sha256_hex;
use crate::film::{
    Channel, ColorSpace, Environment, Extension, Image, ImageData, Input, Interpolation,
    MaterialInputs, MaterialSource, NormalMap, PixelFilter, RenderHints, TexRef,
};
use crate::{Result, WorldError};

pub const SURFACE_SCHEMA: &str = "forma.surface/1";

fn bad(msg: impl Into<String>) -> WorldError {
    WorldError::Invalid(msg.into())
}

/// How a source material reaches the renderer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MaterialClass {
    /// Constants and supported image-texture chains, imported as they are.
    PassThrough,
    /// A Principled BSDF with input chains the renderer does not evaluate, all functions of
    /// surface position: `materials.bake` can bake them to textures.
    Bakeable,
    /// View- or light-dependent nodes, or a surface that is not one Principled BSDF.
    NotBakeable,
}

/// One material's graph as the pull read it.
#[derive(Clone, Debug)]
pub struct MaterialGraph {
    pub class: MaterialClass,
    /// Machine codes for everything not imported exactly (empty = exact).
    pub codes: Vec<String>,
    /// Inputs with texture references resolved against [`SurfaceDump::uv_names`]; `None`
    /// when the surface is not a Principled BSDF.
    pub inputs: Option<MaterialInputs>,
    /// OpenPBR input names `materials.bake` would bake.
    pub bake_inputs: Vec<String>,
}

/// Per-corner attributes of one pulled mesh (object space, loop-triangle order).
#[derive(Clone, Debug, Default)]
pub struct CornerDump {
    /// `(name, uv)`; index 0 is the render UV map.
    pub uv: Vec<(String, Arc<Vec<[f32; 2]>>)>,
    /// Blender `calc_tangents` for the render UV map: `xyz`, bitangent sign.
    pub tangents: Option<Arc<Vec<[f32; 4]>>>,
    pub colors: Option<Arc<Vec<[f32; 4]>>>,
    pub codes: Vec<String>,
}

/// Object matrix part the loader bakes into the mesh (`K`) and the mirror flag, needed to
/// carry tangents the way Cycles does (`object_dir_transform`, sign flipped when mirrored).
#[derive(Clone, Debug)]
pub struct ObjectSurface {
    pub mesh_id: String,
    pub k: [[f64; 3]; 3],
    pub mirrored: bool,
}

#[derive(Clone, Debug)]
pub struct EnvDump {
    pub env: Option<Environment>,
    pub codes: Vec<String>,
}

/// The film/2 surface data of a pull.
#[derive(Clone, Debug, Default)]
pub struct SurfaceDump {
    pub hints: Option<RenderHints>,
    pub images: Vec<Image>,
    pub materials: BTreeMap<String, MaterialGraph>,
    pub environment: Option<EnvDump>,
    /// By mesh id.
    pub corners: BTreeMap<String, CornerDump>,
    pub objects: BTreeMap<String, ObjectSurface>,
    /// UV map names materials refer to: index 0 = "" (each mesh's render UV map), then
    /// named maps in first-use order. Meshes order their UV sets the same way.
    pub uv_names: Vec<String>,
    /// Image codes (colour spaces etc.) by image index.
    pub image_codes: Vec<Vec<String>>,
}

fn f(v: &Value, k: &str) -> Option<f64> {
    v.get(k).and_then(Value::as_f64)
}
fn u(v: &Value, k: &str) -> Option<u32> {
    v.get(k).and_then(Value::as_u64).map(|x| x as u32)
}
fn s<'a>(v: &'a Value, k: &str) -> Option<&'a str> {
    v.get(k).and_then(Value::as_str)
}
fn strings(v: &Value, k: &str) -> Vec<String> {
    v.get(k)
        .and_then(Value::as_array)
        .map(|a| {
            a.iter()
                .filter_map(|x| x.as_str().map(str::to_string))
                .collect()
        })
        .unwrap_or_default()
}

fn read_hints(v: &Value) -> Option<RenderHints> {
    if v.is_null() {
        return None;
    }
    let d = RenderHints::cycles_defaults();
    let pf = match s(v, "pixel_filter") {
        Some("BOX") => PixelFilter::Box,
        Some("GAUSSIAN") => PixelFilter::Gaussian,
        _ => PixelFilter::BlackmanHarris,
    };
    Some(RenderHints {
        max_bounces: u(v, "max_bounces").unwrap_or(d.max_bounces),
        diffuse_bounces: u(v, "diffuse_bounces").unwrap_or(d.diffuse_bounces),
        glossy_bounces: u(v, "glossy_bounces").unwrap_or(d.glossy_bounces),
        transmission_bounces: u(v, "transmission_bounces").unwrap_or(d.transmission_bounces),
        transparent_bounces: u(v, "transparent_bounces").unwrap_or(d.transparent_bounces),
        clamp_direct: f(v, "clamp_direct").map_or(d.clamp_direct, |x| x as f32),
        clamp_indirect: f(v, "clamp_indirect").map_or(d.clamp_indirect, |x| x as f32),
        filter_glossy: f(v, "filter_glossy").map_or(d.filter_glossy, |x| x as f32),
        pixel_filter: pf,
        filter_width: f(v, "filter_width").map_or(d.filter_width, |x| x as f32),
        caustics_reflective: v
            .get("caustics_reflective")
            .and_then(Value::as_bool)
            .unwrap_or(true),
        caustics_refractive: v
            .get("caustics_refractive")
            .and_then(Value::as_bool)
            .unwrap_or(true),
    })
}

fn read_image(v: &Value, dir: &Path) -> Result<(Image, Vec<String>)> {
    let id = s(v, "id").unwrap_or("").to_string();
    let (w, h) = (u(v, "width").unwrap_or(0), u(v, "height").unwrap_or(0));
    let ch = u(v, "channels").unwrap_or(0);
    if w == 0 || h == 0 || !(1..=4).contains(&ch) {
        return Err(bad(format!("image {id:?}: bad size {w}x{h}x{ch}")));
    }
    let file = s(v, "file").ok_or_else(|| bad(format!("image {id:?}: no file")))?;
    if !file.starts_with("images/") || file.contains("..") {
        return Err(bad(format!("image {id:?}: file outside images/")));
    }
    let bytes = std::fs::read(dir.join(file))
        .map_err(|e| WorldError::NotFound(format!("image {id:?}: {file}: {e}")))?;
    let n = w as usize * h as usize * ch as usize;
    let data = match s(v, "dtype") {
        Some("u8") if bytes.len() == n => ImageData::U8(bytes),
        Some("f32") if bytes.len() == 4 * n => ImageData::F32(
            bytes
                .chunks_exact(4)
                .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
                .collect(),
        ),
        d => {
            return Err(bad(format!(
                "image {id:?}: dtype {d:?} with {} bytes for {w}x{h}x{ch}",
                bytes.len()
            )))
        }
    };
    let color_space = match s(v, "color_space") {
        Some("srgb") => ColorSpace::Srgb,
        Some("non_color") => ColorSpace::NonColor,
        _ => ColorSpace::Linear,
    };
    let sha = s(v, "sha256").unwrap_or("");
    let mut content_hash = [0u8; 32];
    if sha.len() == 64 {
        for (i, b) in content_hash.iter_mut().enumerate() {
            *b = u8::from_str_radix(&sha[2 * i..2 * i + 2], 16).unwrap_or(0);
        }
    } else {
        let h = sha256_hex(file.as_bytes());
        for (i, b) in content_hash.iter_mut().enumerate() {
            *b = u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap_or(0);
        }
    }
    Ok((
        Image {
            id,
            width: w,
            height: h,
            channels: ch as u8,
            color_space,
            alpha_premultiplied: s(v, "alpha_mode") == Some("PREMUL"),
            data: Arc::new(data),
            content_hash,
        },
        strings(v, "codes"),
    ))
}

/// Linear value of texel component `c` (sRGB decoded for colour channels of sRGB images).
pub fn texel_linear(img: &Image, i: usize, c: usize) -> f32 {
    let ch = img.channels as usize;
    let c = c.min(ch - 1);
    let v = match img.data.as_ref() {
        ImageData::U8(d) => d[i * ch + c] as f32 / 255.0,
        ImageData::F32(d) => d[i * ch + c],
    };
    if img.color_space == ColorSpace::Srgb && c < 3 && matches!(*img.data, ImageData::U8(_)) {
        srgb_to_linear(v)
    } else {
        v
    }
}

pub fn srgb_to_linear(v: f32) -> f32 {
    if v <= 0.04045 {
        v / 12.92
    } else {
        ((v + 0.055) / 1.055).powf(2.4)
    }
}

/// Mean of a texture lookup over the whole image (the v1 constant / fallback).
fn tex_mean(img: &Image, t: &TexRef) -> [f32; 3] {
    let n = img.width as usize * img.height as usize;
    let step = (n / 65536).max(1);
    let mut acc = [0f64; 3];
    let mut k = 0usize;
    for i in (0..n).step_by(step) {
        let px = [
            texel_linear(img, i, 0),
            texel_linear(img, i, 1),
            texel_linear(img, i, 2),
        ];
        let a = if img.channels == 4 {
            texel_linear(img, i, 3)
        } else {
            1.0
        };
        let v = match t.channel {
            Channel::Rgb => px,
            Channel::R => [px[0]; 3],
            Channel::G => [px[1]; 3],
            Channel::B => [px[2]; 3],
            Channel::A => [a; 3],
        };
        for c in 0..3 {
            acc[c] += f64::from(v[c] * t.mul + t.add);
        }
        k += 1;
    }
    let k = k.max(1) as f64;
    [
        (acc[0] / k) as f32,
        (acc[1] / k) as f32,
        (acc[2] / k) as f32,
    ]
}

fn luminance(c: [f32; 3]) -> f32 {
    0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]
}

struct Ctx<'a> {
    images: &'a [Image],
    uv_names: &'a mut Vec<String>,
}

impl Ctx<'_> {
    fn tex(&mut self, v: &Value) -> Result<TexRef> {
        let image = u(v, "image").ok_or_else(|| bad("texture without image"))?;
        if image as usize >= self.images.len() {
            return Err(bad(format!("texture image {image} out of range")));
        }
        let name = s(v, "uv_map").unwrap_or("").to_string();
        let uv_set = match self.uv_names.iter().position(|n| *n == name) {
            Some(i) => i,
            None => {
                self.uv_names.push(name);
                self.uv_names.len() - 1
            }
        } as u32;
        let pair = |k: &str, d: f32| -> [f32; 2] {
            v.get(k)
                .and_then(Value::as_array)
                .map(|a| {
                    [
                        a.first().and_then(Value::as_f64).map_or(d, |x| x as f32),
                        a.get(1).and_then(Value::as_f64).map_or(d, |x| x as f32),
                    ]
                })
                .unwrap_or([d; 2])
        };
        Ok(TexRef {
            image,
            uv_set,
            offset: pair("offset", 0.0),
            scale: pair("scale", 1.0),
            rotation: f(v, "rotation").unwrap_or(0.0) as f32,
            channel: match s(v, "channel") {
                Some("R") => Channel::R,
                Some("G") => Channel::G,
                Some("B") => Channel::B,
                Some("A") => Channel::A,
                _ => Channel::Rgb,
            },
            extension: match s(v, "extension") {
                Some("EXTEND") => Extension::Extend,
                Some("CLIP") => Extension::Clip,
                Some("MIRROR") => Extension::Mirror,
                _ => Extension::Repeat,
            },
            interpolation: match s(v, "interpolation") {
                Some("Closest") => Interpolation::Closest,
                _ => Interpolation::Linear,
            },
            mul: f(v, "mul").unwrap_or(1.0) as f32,
            add: f(v, "add").unwrap_or(0.0) as f32,
        })
    }

    fn rgb(&mut self, inputs: &Value, k: &str, d: [f32; 3]) -> Result<Input<[f32; 3]>> {
        let Some(v) = inputs.get(k) else {
            return Ok(Input::Const(d));
        };
        if let Some(t) = v.get("tex") {
            let tex = self.tex(t)?;
            let fallback = tex_mean(&self.images[tex.image as usize], &tex);
            return Ok(Input::Tex { tex, fallback });
        }
        let c = v
            .get("const")
            .and_then(Value::as_array)
            .map(|a| {
                let g = |i: usize| a.get(i).and_then(Value::as_f64).unwrap_or(0.0) as f32;
                [g(0), g(1), g(2)]
            })
            .unwrap_or(d);
        Ok(Input::Const(c))
    }

    fn float(&mut self, inputs: &Value, k: &str, d: f32) -> Result<Input<f32>> {
        let Some(v) = inputs.get(k) else {
            return Ok(Input::Const(d));
        };
        if let Some(t) = v.get("tex") {
            let tex = self.tex(t)?;
            let m = tex_mean(&self.images[tex.image as usize], &tex);
            let fallback = if tex.channel == Channel::Rgb {
                luminance(m)
            } else {
                m[0]
            };
            return Ok(Input::Tex { tex, fallback });
        }
        Ok(Input::Const(f(v, "const").map_or(d, |x| x as f32)))
    }
}

fn konst(inputs: &Value, k: &str, d: f32) -> f32 {
    inputs
        .get(k)
        .and_then(|v| v.get("const"))
        .and_then(Value::as_f64)
        .map_or(d, |x| x as f32)
}

fn konst3(inputs: &Value, k: &str, d: [f32; 3]) -> [f32; 3] {
    inputs
        .get(k)
        .and_then(|v| v.get("const"))
        .and_then(Value::as_array)
        .map(|a| {
            let g = |i: usize| a.get(i).and_then(Value::as_f64).unwrap_or(0.0) as f32;
            [g(0), g(1), g(2)]
        })
        .unwrap_or(d)
}

fn read_material(v: &Value, ctx: &mut Ctx<'_>) -> Result<MaterialGraph> {
    let mut codes = strings(v, "codes");
    let class = match s(v, "class") {
        Some("pass_through") => MaterialClass::PassThrough,
        Some("bakeable") => MaterialClass::Bakeable,
        _ => MaterialClass::NotBakeable,
    };
    let Some(inp) = v
        .get("inputs")
        .filter(|x| x.as_object().is_some_and(|o| !o.is_empty()))
    else {
        return Ok(MaterialGraph {
            class,
            codes,
            inputs: None,
            bake_inputs: strings(v, "bake_inputs"),
        });
    };
    // Textured inputs Cycles evaluates that the renderer only takes as constants for now.
    for (k, label) in [
        ("specular_ior_level", "SPECULAR_IOR_LEVEL"),
        ("specular_color", "SPECULAR_TINT"),
        ("coat_weight", "COAT"),
        ("fuzz_weight", "SHEEN"),
        ("emission_luminance", "EMISSION_STRENGTH"),
    ] {
        if inp.get(k).and_then(|x| x.get("tex")).is_some() {
            codes.push(format!("TEXTURED_CONSTANT_INPUT:{label}"));
        }
    }
    // Lobes the renderer does not model (Principled v2 here is metal + dielectric specular +
    // diffuse): reported whenever they contribute, never silently dropped.
    for (k, label) in [("coat_weight", "COAT"), ("fuzz_weight", "SHEEN")] {
        let textured = inp.get(k).and_then(|x| x.get("tex")).is_some();
        if textured || konst(inp, k, 0.0) > 0.0 {
            codes.push(format!("UNMODELLED:{label}"));
        }
    }
    let strength = konst(inp, "emission_luminance", 0.0);
    let mut emission = ctx.rgb(inp, "emission_color", [1.0; 3])?;
    match &mut emission {
        Input::Const(c) => *c = c.map(|x| x * strength),
        Input::Tex { tex, fallback } => {
            tex.mul *= strength;
            tex.add *= strength;
            *fallback = fallback.map(|x| x * strength);
        }
    }
    let specular_color = ctx.rgb(inp, "specular_color", [1.0; 3])?;
    let normal = match v.get("normal").filter(|n| !n.is_null()) {
        Some(n) => {
            let t = n
                .get("tex")
                .ok_or_else(|| bad("normal map without texture"))?;
            Some(NormalMap {
                tex: ctx.tex(t)?,
                strength: f(n, "strength").unwrap_or(1.0) as f32,
            })
        }
        None => None,
    };
    let inputs = MaterialInputs {
        base_color: ctx.rgb(inp, "base_color", [0.8; 3])?,
        base_metalness: ctx.float(inp, "base_metalness", 0.0)?,
        specular_roughness: ctx.float(inp, "specular_roughness", 0.5)?,
        specular_weight: 2.0 * konst(inp, "specular_ior_level", 0.5),
        specular_color,
        specular_ior: konst(inp, "specular_ior", 1.5),
        coat_weight: konst(inp, "coat_weight", 0.0),
        coat_roughness: konst(inp, "coat_roughness", 0.03),
        coat_ior: konst(inp, "coat_ior", 1.5),
        coat_color: konst3(inp, "coat_color", [1.0; 3]),
        fuzz_weight: konst(inp, "fuzz_weight", 0.0),
        fuzz_color: konst3(inp, "fuzz_color", [1.0; 3]),
        fuzz_roughness: konst(inp, "fuzz_roughness", 0.5),
        emission,
        opacity: ctx.float(inp, "opacity", 1.0)?,
        normal,
        thin_walled: v
            .get("thin_walled")
            .and_then(Value::as_bool)
            .unwrap_or(false),
        source: match v.get("baked").filter(|b| !b.is_null()) {
            Some(b) => MaterialSource::Baked {
                bake_id: s(b, "bake_id").unwrap_or("").to_string(),
                resolution: u(b, "resolution").unwrap_or(0),
            },
            None => MaterialSource::PassThrough,
        },
    };
    Ok(MaterialGraph {
        class,
        codes,
        inputs: Some(inputs),
        bake_inputs: strings(v, "bake_inputs"),
    })
}

fn read_env(v: &Value, images: &[Image]) -> EnvDump {
    let mut codes = strings(v, "codes");
    let Some(image) = u(v, "image") else {
        return EnvDump { env: None, codes };
    };
    if image as usize >= images.len() {
        codes.push("ENV_IMAGE_OUT_OF_RANGE".into());
        return EnvDump { env: None, codes };
    }
    let st = f(v, "strength").unwrap_or(1.0) as f32;
    let rot = v
        .get("rotation")
        .and_then(Value::as_array)
        .map(|a| {
            let g = |i: usize| a.get(i).and_then(Value::as_f64).unwrap_or(0.0) as f32;
            [g(0), g(1), g(2)]
        })
        .unwrap_or([0.0; 3]);
    EnvDump {
        env: Some(Environment {
            image,
            strength: [st; 3],
            rotation: rot,
            interpolation: if s(v, "interpolation") == Some("Closest") {
                Interpolation::Closest
            } else {
                Interpolation::Linear
            },
        }),
        codes,
    }
}

fn read_corners(v: &Value, bufs: &Buffers, mesh: &str, n_tris: usize) -> Result<CornerDump> {
    let n = 3 * n_tris as u64;
    let what = |k: &str| format!("mesh {mesh} corners.{k}");
    let refv = |x: &Value| -> Result<BufRef> {
        serde_json::from_value(x.clone()).map_err(|e| bad(format!("mesh {mesh}: {e}")))
    };
    let mut out = CornerDump {
        codes: strings(v, "codes"),
        ..Default::default()
    };
    for e in v.get("uv").and_then(Value::as_array).into_iter().flatten() {
        let r = refv(e.get("data").unwrap_or(&Value::Null))?;
        if Buffers::len0(&r) as u64 != n {
            return Err(bad(format!(
                "{}: {} corners, expected {n}",
                what("uv"),
                Buffers::len0(&r)
            )));
        }
        let d = bufs.floats(&r, &what("uv"), &[2])?;
        let uv: Vec<[f32; 2]> = d
            .chunks_exact(2)
            .map(|c| [c[0] as f32, c[1] as f32])
            .collect();
        out.uv
            .push((s(e, "name").unwrap_or("").to_string(), Arc::new(uv)));
    }
    let four = |k: &str| -> Result<Option<Arc<Vec<[f32; 4]>>>> {
        match v.get(k).filter(|x| !x.is_null()) {
            None => Ok(None),
            Some(x) => {
                let r = refv(x)?;
                if Buffers::len0(&r) as u64 != n {
                    return Err(bad(format!("{}: corner count", what(k))));
                }
                let d = bufs.floats(&r, &what(k), &[4])?;
                Ok(Some(Arc::new(
                    d.chunks_exact(4)
                        .map(|c| [c[0] as f32, c[1] as f32, c[2] as f32, c[3] as f32])
                        .collect(),
                )))
            }
        }
    };
    out.tangents = four("tangent")?;
    out.colors = four("color")?;
    Ok(out)
}

/// Read the film/2 surface data of a pull, or `None` for a pull without it (older pulls,
/// `detail = physics`).
pub fn read(raw: &Value, bufs: &Buffers, dir: &Path) -> Result<Option<SurfaceDump>> {
    let Some(sec) = raw.get("surface").filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    if s(sec, "schema") != Some(SURFACE_SCHEMA) {
        return Err(bad(format!(
            "surface schema is {:?}, expected {SURFACE_SCHEMA:?}",
            s(sec, "schema")
        )));
    }
    let mut out = SurfaceDump {
        hints: read_hints(sec.get("render_hints").unwrap_or(&Value::Null)),
        uv_names: vec![String::new()],
        ..Default::default()
    };
    for v in sec
        .get("images")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let (img, codes) = read_image(v, dir)?;
        out.images.push(img);
        out.image_codes.push(codes);
    }
    if let Some(mats) = sec.get("materials").and_then(Value::as_object) {
        let mut ctx = Ctx {
            images: &out.images,
            uv_names: &mut out.uv_names,
        };
        let mut read_mats = BTreeMap::new();
        for (name, v) in mats {
            read_mats.insert(name.clone(), read_material(v, &mut ctx)?);
        }
        out.materials = read_mats;
    }
    if let Some(e) = sec.get("environment").filter(|v| !v.is_null()) {
        out.environment = Some(read_env(e, &out.images));
    }
    for m in raw
        .get("meshes")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let (Some(id), Some(c)) = (s(m, "id"), m.get("corners").filter(|v| !v.is_null())) else {
            continue;
        };
        let nt = m.get("n_tris").and_then(Value::as_u64).unwrap_or(0) as usize;
        out.corners
            .insert(id.to_string(), read_corners(c, bufs, id, nt)?);
    }
    for o in raw
        .get("objects")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let (Some(name), Some(mid)) = (s(o, "name"), s(o, "mesh_ref")) else {
            continue;
        };
        if !out.corners.contains_key(mid) {
            continue;
        }
        let m: Vec<f64> = o
            .get("matrix_world")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_f64).collect())
            .unwrap_or_default();
        let Ok(x) = Affine::from_m16(&m, name) else {
            continue;
        };
        out.objects.insert(
            name.to_string(),
            ObjectSurface {
                mesh_id: mid.to_string(),
                k: x.k,
                mirrored: x.mirrored,
            },
        );
    }
    Ok(Some(out))
}

// ---------------------------------------------------------------------------------------
// materials.bake
// ---------------------------------------------------------------------------------------

/// One material `materials.bake` baked (or found in its cache).
#[derive(Clone, Debug, PartialEq)]
pub struct BakedMaterial {
    pub material: String,
    /// The object whose render UV map the textures are laid out in.
    pub object: String,
    /// Cache key: graph (images by content) + evaluated mesh + resolution + samples + margin.
    pub key: String,
    /// Texture size (square), chosen from the texel density on screen unless given.
    pub resolution: u32,
    /// Screen extent (px) and UV fill behind the chosen resolution (None when given).
    pub screen_px: Option<f64>,
    pub uv_fill: Option<f64>,
    /// OpenPBR inputs baked (`base_color`, `specular_roughness`, `normal`, …).
    pub inputs: Vec<String>,
    /// A UV map was made by Smart UV Project for this bake (revertable with `push_id`).
    pub uv_generated: bool,
    pub codes: Vec<String>,
}

/// Reply of `materials.bake`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BakeReport {
    pub baked: Vec<BakedMaterial>,
    pub cached: Vec<BakedMaterial>,
    /// Materials that cannot be baked, with their codes.
    pub not_bakeable: Vec<(String, Vec<String>)>,
    pub pass_through: Vec<String>,
    /// Revert handle when the bake changed the file (generated UV maps).
    pub push_id: Option<String>,
    pub samples: u32,
}

fn baked_row(v: &Value) -> BakedMaterial {
    let why = v.get("resolution_reason").cloned().unwrap_or(Value::Null);
    BakedMaterial {
        material: s(v, "material").unwrap_or("").to_string(),
        object: s(v, "object").unwrap_or("").to_string(),
        key: s(v, "key").unwrap_or("").to_string(),
        resolution: u(v, "resolution").unwrap_or(0),
        screen_px: f(&why, "screen_px"),
        uv_fill: f(&why, "uv_fill"),
        inputs: strings(v, "inputs"),
        uv_generated: v
            .get("uv_generated")
            .and_then(Value::as_bool)
            .unwrap_or(false),
        codes: strings(v, "codes"),
    }
}

impl BakeReport {
    /// Parse the `data` of a `materials.bake` reply.
    pub fn from_reply(data: &Value) -> BakeReport {
        let rows = |k: &str| -> Vec<BakedMaterial> {
            data.get(k)
                .and_then(Value::as_array)
                .map(|a| a.iter().map(baked_row).collect())
                .unwrap_or_default()
        };
        BakeReport {
            baked: rows("baked"),
            cached: rows("cached"),
            not_bakeable: data
                .get("not_bakeable")
                .and_then(Value::as_array)
                .map(|a| {
                    a.iter()
                        .map(|r| {
                            (
                                s(r, "material").unwrap_or("").to_string(),
                                strings(r, "codes"),
                            )
                        })
                        .collect()
                })
                .unwrap_or_default(),
            pass_through: strings(data, "pass_through"),
            push_id: s(data, "push_id").map(str::to_string),
            samples: u(data, "samples").unwrap_or(0),
        }
    }

    /// Diagnostics: `MATERIAL_NOT_BAKEABLE` (warn) per material the renderer can only
    /// approximate, `MATERIAL_UV_GENERATED` (warn) per mesh given a Smart UV Project map,
    /// `MATERIAL_BAKED` (pass) per baked material, its resolution as the value.
    pub fn findings(&self) -> Vec<crate::types::Finding> {
        use crate::types::{Finding, Provenance, Severity};
        let mut out = Vec::new();
        for (m, codes) in &self.not_bakeable {
            let reason = codes.join(";");
            out.push(Finding {
                code: "MATERIAL_NOT_BAKEABLE".into(),
                severity: Severity::Warn,
                subject: m.clone(),
                frames: None,
                value: codes.len() as f64,
                limit: 0.0,
                unit: "codes",
                message: format!("material {m} cannot be baked: {}", codes.join(", "))
                    .chars()
                    .take(100)
                    .collect(),
                fix: Some(
                    "replace view-dependent nodes / mixed BSDFs by one Principled BSDF".into(),
                ),
                how: Provenance::Estimated { reason },
            });
        }
        for b in self.baked.iter().chain(&self.cached) {
            if b.uv_generated {
                out.push(Finding {
                    code: "MATERIAL_UV_GENERATED".into(),
                    severity: Severity::Warn,
                    subject: b.object.clone(),
                    frames: None,
                    value: 1.0,
                    limit: 0.0,
                    unit: "uv maps",
                    message: format!("{} had no UV map: Smart UV Project made one", b.object),
                    fix: Some("undo.revert the bake push to remove it".into()),
                    how: Provenance::Estimated {
                        reason: "UV_GENERATED:SMART_PROJECT".into(),
                    },
                });
            }
            out.push(Finding {
                code: "MATERIAL_BAKED".into(),
                severity: Severity::Pass,
                subject: b.material.clone(),
                frames: None,
                value: f64::from(b.resolution),
                limit: 0.0,
                unit: "px",
                message: format!(
                    "{} baked to {}² ({})",
                    b.material,
                    b.resolution,
                    b.inputs.join(", ")
                )
                .chars()
                .take(100)
                .collect(),
                fix: None,
                how: Provenance::Estimated {
                    reason: format!("BAKED:{}", b.inputs.join(",")),
                },
            });
        }
        out
    }
}

/// Run `materials.bake` (`args`: see `blender/forma_bridge/materials.py`). The next pull
/// imports the baked textures (`MaterialSource::Baked`, Estimated provenance).
pub fn bake(w: &mut super::worker::Worker, args: Value) -> Result<BakeReport> {
    let r = w.call("materials.bake", args)?;
    Ok(BakeReport::from_reply(&r.data))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn codes_of(inputs: Value) -> Vec<String> {
        let raw = json!({"surface": {"schema": SURFACE_SCHEMA, "materials": {
            "m": {"class": "pass_through", "codes": [], "inputs": inputs}
        }}});
        let bufs = Buffers::load(Path::new("."), &[]).expect("no buffers");
        let sd = read(&raw, &bufs, Path::new("."))
            .expect("read")
            .expect("surface");
        sd.materials["m"].codes.clone()
    }

    #[test]
    fn coat_and_sheen_are_reported_as_unmodelled_only_when_they_contribute() {
        let base = json!({"base_color": {"const": [0.5, 0.5, 0.5]}});
        assert!(codes_of(base).is_empty());
        let off = json!({"coat_weight": {"const": 0.0}, "fuzz_weight": {"const": 0.0}});
        assert!(codes_of(off).is_empty());
        let on = json!({"coat_weight": {"const": 0.4}, "fuzz_weight": {"const": 1.0}});
        assert_eq!(codes_of(on), ["UNMODELLED:COAT", "UNMODELLED:SHEEN"]);
    }
}
