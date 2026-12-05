//! Reading published asset files: glTF 2.0 (`.gltf` + buffers, or `.glb`) and Wavefront
//! OBJ (+ MTL). Geometry is flattened into one triangle list in the file's own axes and
//! units; materials are kept as references (texture paths relative to the asset folder,
//! never copied or decoded).
//!
//! Supported: triangle, strip and fan primitives; indexed and non-indexed; every accessor
//! component type allowed for positions and indices; node TRS and matrices; data URIs;
//! GLB binary chunks. Refused with [`WorldError::Unsupported`]: compressed geometry
//! (`KHR_draco_mesh_compression`, `EXT_meshopt_compression`), sparse position accessors.

use std::path::{Path, PathBuf};

use serde_json::Value;

use crate::math::V3;
use crate::{Result, WorldError};

/// Up axis of the source file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UpAxis {
    /// glTF convention: +Y up, front +Z, metres.
    Y,
    /// Z up (engine and most scan pipelines).
    Z,
}

/// A material as the source declares it (references only).
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MatRef {
    pub name: String,
    /// Linear RGBA base colour factor.
    pub base_color: [f64; 4],
    pub metallic: f64,
    pub roughness: f64,
    /// Texture paths relative to the asset folder (or `embedded:<image>` inside a GLB).
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub color_map: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub normal_map: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub metal_rough_map: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub occlusion_map: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub emissive_map: Option<String>,
    pub alpha_blend: bool,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub transmission: Option<f64>,
}

/// Flattened geometry of one source file.
#[derive(Clone, Debug, Default)]
pub struct SourceMesh {
    pub verts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    /// Material index per triangle (`u32::MAX` = none).
    pub tri_mat: Vec<u32>,
    pub materials: Vec<MatRef>,
    pub up: Option<UpAxis>,
    /// Bytes read (all files).
    pub bytes: u64,
    pub notes: Vec<String>,
}

/// Loads `.gltf`, `.glb` or `.obj` by extension.
pub fn load(path: &Path) -> Result<SourceMesh> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "gltf" | "glb" => load_gltf(path),
        "obj" => load_obj(path),
        e => Err(WorldError::Unsupported(format!("asset format .{e}"))),
    }
}

// --------------------------------------------------------------------------------------
// glTF
// --------------------------------------------------------------------------------------

fn bad(msg: impl Into<String>) -> WorldError {
    WorldError::Invalid(format!("gltf: {}", msg.into()))
}

/// Decodes standard base64 (padding optional, whitespace ignored).
pub fn base64_decode(s: &str) -> Result<Vec<u8>> {
    let mut out = Vec::with_capacity(s.len() * 3 / 4);
    let (mut acc, mut bits) = (0u32, 0u32);
    for c in s.bytes() {
        let v = match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' | b'-' => 62,
            b'/' | b'_' => 63,
            b'=' | b'\n' | b'\r' | b' ' => continue,
            _ => return Err(bad("invalid base64")),
        } as u32;
        acc = (acc << 6) | v;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((acc >> bits) as u8);
            acc &= (1 << bits) - 1;
        }
    }
    Ok(out)
}

fn read_u32(b: &[u8], at: usize) -> Result<u32> {
    let s = b.get(at..at + 4).ok_or_else(|| bad("truncated"))?;
    Ok(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

type M4 = [f64; 16]; // column-major

fn m4_mul(a: &M4, b: &M4) -> M4 {
    let mut r = [0.0; 16];
    for c in 0..4 {
        for row in 0..4 {
            r[c * 4 + row] = (0..4).map(|k| a[k * 4 + row] * b[c * 4 + k]).sum();
        }
    }
    r
}

const M4_ID: M4 = [
    1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
];

fn m4_point(m: &M4, p: V3) -> V3 {
    V3::new(
        m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12],
        m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13],
        m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14],
    )
}

fn m4_det3(m: &M4) -> f64 {
    m[0] * (m[5] * m[10] - m[9] * m[6]) - m[4] * (m[1] * m[10] - m[9] * m[2])
        + m[8] * (m[1] * m[6] - m[5] * m[2])
}

fn nums(v: Option<&Value>) -> Option<Vec<f64>> {
    v?.as_array()?.iter().map(|x| x.as_f64()).collect()
}

fn node_matrix(n: &Value) -> M4 {
    if let Some(m) = nums(n.get("matrix")) {
        if m.len() == 16 {
            let mut r = [0.0; 16];
            r.copy_from_slice(&m);
            return r;
        }
    }
    let t = nums(n.get("translation")).unwrap_or_else(|| vec![0.0; 3]);
    let q = nums(n.get("rotation")).unwrap_or_else(|| vec![0.0, 0.0, 0.0, 1.0]);
    let s = nums(n.get("scale")).unwrap_or_else(|| vec![1.0; 3]);
    if t.len() != 3 || q.len() != 4 || s.len() != 3 {
        return M4_ID;
    }
    let (x, y, z, w) = (q[0], q[1], q[2], q[3]);
    let r = [
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y + z * w),
        2.0 * (x * z - y * w),
        2.0 * (x * y - z * w),
        1.0 - 2.0 * (x * x + z * z),
        2.0 * (y * z + x * w),
        2.0 * (x * z + y * w),
        2.0 * (y * z - x * w),
        1.0 - 2.0 * (x * x + y * y),
    ];
    [
        r[0] * s[0],
        r[1] * s[0],
        r[2] * s[0],
        0.0,
        r[3] * s[1],
        r[4] * s[1],
        r[5] * s[1],
        0.0,
        r[6] * s[2],
        r[7] * s[2],
        r[8] * s[2],
        0.0,
        t[0],
        t[1],
        t[2],
        1.0,
    ]
}

struct Gltf {
    json: Value,
    buffers: Vec<Vec<u8>>,
}

impl Gltf {
    fn arr(&self, key: &str) -> &[Value] {
        self.json
            .get(key)
            .and_then(Value::as_array)
            .map_or(&[], |v| v.as_slice())
    }

    fn view(&self, idx: usize) -> Result<(&[u8], usize)> {
        let v = self
            .arr("bufferViews")
            .get(idx)
            .ok_or_else(|| bad("bufferView index"))?;
        let b = v.get("buffer").and_then(Value::as_u64).unwrap_or(0) as usize;
        let off = v.get("byteOffset").and_then(Value::as_u64).unwrap_or(0) as usize;
        let len = v
            .get("byteLength")
            .and_then(Value::as_u64)
            .ok_or_else(|| bad("byteLength"))? as usize;
        let stride = v.get("byteStride").and_then(Value::as_u64).unwrap_or(0) as usize;
        let buf = self.buffers.get(b).ok_or_else(|| bad("buffer index"))?;
        let s = buf
            .get(off..off + len)
            .ok_or_else(|| bad("bufferView range"))?;
        Ok((s, stride))
    }

    /// Accessor as f64 rows of `n` components.
    fn accessor(&self, idx: usize) -> Result<(Vec<f64>, usize)> {
        let a = self
            .arr("accessors")
            .get(idx)
            .ok_or_else(|| bad("accessor index"))?;
        if a.get("sparse").is_some() {
            return Err(WorldError::Unsupported("gltf sparse accessor".into()));
        }
        let count = a.get("count").and_then(Value::as_u64).unwrap_or(0) as usize;
        let ncomp = match a.get("type").and_then(Value::as_str).unwrap_or("") {
            "SCALAR" => 1,
            "VEC2" => 2,
            "VEC3" => 3,
            "VEC4" => 4,
            "MAT4" => 16,
            t => return Err(bad(format!("accessor type {t}"))),
        };
        let ct = a.get("componentType").and_then(Value::as_u64).unwrap_or(0);
        let csize = match ct {
            5120 | 5121 => 1,
            5122 | 5123 => 2,
            5125 | 5126 => 4,
            _ => return Err(bad(format!("componentType {ct}"))),
        };
        let normalized = a
            .get("normalized")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let Some(bv) = a.get("bufferView").and_then(Value::as_u64) else {
            return Ok((vec![0.0; count * ncomp], ncomp));
        };
        let (data, stride) = self.view(bv as usize)?;
        let off = a.get("byteOffset").and_then(Value::as_u64).unwrap_or(0) as usize;
        let elem = ncomp * csize;
        let stride = if stride == 0 { elem } else { stride };
        let mut out = Vec::with_capacity(count * ncomp);
        for i in 0..count {
            let base = off + i * stride;
            let row = data
                .get(base..base + elem)
                .ok_or_else(|| bad("accessor out of range"))?;
            for c in 0..ncomp {
                let s = &row[c * csize..(c + 1) * csize];
                let x = match ct {
                    5120 => {
                        let v = s[0] as i8 as f64;
                        if normalized {
                            (v / 127.0).max(-1.0)
                        } else {
                            v
                        }
                    }
                    5121 => {
                        let v = s[0] as f64;
                        if normalized {
                            v / 255.0
                        } else {
                            v
                        }
                    }
                    5122 => {
                        let v = i16::from_le_bytes([s[0], s[1]]) as f64;
                        if normalized {
                            (v / 32767.0).max(-1.0)
                        } else {
                            v
                        }
                    }
                    5123 => {
                        let v = u16::from_le_bytes([s[0], s[1]]) as f64;
                        if normalized {
                            v / 65535.0
                        } else {
                            v
                        }
                    }
                    5125 => u32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f64,
                    _ => f32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f64,
                };
                out.push(x);
            }
        }
        Ok((out, ncomp))
    }

    fn texture_path(&self, tex: Option<&Value>) -> Option<String> {
        let ti = tex?.get("index")?.as_u64()? as usize;
        let t = self.arr("textures").get(ti)?;
        let src = t.get("source").and_then(Value::as_u64).or_else(|| {
            t.get("extensions")?
                .as_object()?
                .values()
                .find_map(|e| e.get("source")?.as_u64())
        })? as usize;
        let img = self.arr("images").get(src)?;
        match img.get("uri").and_then(Value::as_str) {
            Some(u) if u.starts_with("data:") => Some(format!("embedded:{src}")),
            Some(u) => Some(percent_decode(u)),
            None => Some(format!("embedded:{src}")),
        }
    }

    fn materials(&self) -> Vec<MatRef> {
        self.arr("materials")
            .iter()
            .enumerate()
            .map(|(i, m)| {
                let pbr = m.get("pbrMetallicRoughness");
                let bc = nums(pbr.and_then(|p| p.get("baseColorFactor")))
                    .filter(|v| v.len() == 4)
                    .map_or([1.0; 4], |v| [v[0], v[1], v[2], v[3]]);
                let ext = m.get("extensions");
                MatRef {
                    name: m
                        .get("name")
                        .and_then(Value::as_str)
                        .map_or_else(|| format!("material_{i}"), str::to_string),
                    base_color: bc,
                    metallic: pbr
                        .and_then(|p| p.get("metallicFactor"))
                        .and_then(Value::as_f64)
                        .unwrap_or(1.0),
                    roughness: pbr
                        .and_then(|p| p.get("roughnessFactor"))
                        .and_then(Value::as_f64)
                        .unwrap_or(1.0),
                    color_map: self.texture_path(pbr.and_then(|p| p.get("baseColorTexture"))),
                    normal_map: self.texture_path(m.get("normalTexture")),
                    metal_rough_map: self
                        .texture_path(pbr.and_then(|p| p.get("metallicRoughnessTexture"))),
                    occlusion_map: self.texture_path(m.get("occlusionTexture")),
                    emissive_map: self.texture_path(m.get("emissiveTexture")),
                    alpha_blend: m.get("alphaMode").and_then(Value::as_str) == Some("BLEND"),
                    transmission: ext
                        .and_then(|e| e.get("KHR_materials_transmission"))
                        .map(|t| {
                            t.get("transmissionFactor")
                                .and_then(Value::as_f64)
                                .unwrap_or(0.0)
                        }),
                }
            })
            .collect()
    }
}

fn percent_decode(s: &str) -> String {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%' && i + 2 < b.len() {
            if let Ok(v) = u8::from_str_radix(&s[i + 1..i + 3], 16) {
                out.push(v);
                i += 3;
                continue;
            }
        }
        out.push(b[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn load_gltf(path: &Path) -> Result<SourceMesh> {
    let raw = std::fs::read(path)?;
    let mut bytes = raw.len() as u64;
    let dir: PathBuf = path.parent().map(Path::to_path_buf).unwrap_or_default();
    let (json, bin) = if raw.starts_with(b"glTF") {
        let total = read_u32(&raw, 8)? as usize;
        let mut at = 12;
        let (mut json, mut bin) = (None, None);
        while at + 8 <= total.min(raw.len()) {
            let len = read_u32(&raw, at)? as usize;
            let kind = read_u32(&raw, at + 4)?;
            let body = raw
                .get(at + 8..at + 8 + len)
                .ok_or_else(|| bad("GLB chunk"))?;
            match kind {
                0x4E4F_534A => json = Some(serde_json::from_slice::<Value>(body)?),
                0x004E_4942 => bin = Some(body.to_vec()),
                _ => {}
            }
            at += 8 + len;
        }
        (json.ok_or_else(|| bad("GLB without JSON"))?, bin)
    } else {
        (serde_json::from_slice::<Value>(&raw)?, None)
    };
    for key in ["extensionsRequired", "extensionsUsed"] {
        if let Some(list) = json.get(key).and_then(Value::as_array) {
            for e in list.iter().filter_map(Value::as_str) {
                if e == "KHR_draco_mesh_compression" || e == "EXT_meshopt_compression" {
                    return Err(WorldError::Unsupported(format!("gltf extension {e}")));
                }
            }
        }
    }
    let mut buffers = Vec::new();
    for (i, b) in json
        .get("buffers")
        .and_then(Value::as_array)
        .map_or(&[][..], |v| v.as_slice())
        .iter()
        .enumerate()
    {
        let data = match b.get("uri").and_then(Value::as_str) {
            Some(u) if u.starts_with("data:") => {
                let comma = u.find(',').ok_or_else(|| bad("data uri"))?;
                base64_decode(&u[comma + 1..])?
            }
            Some(u) => {
                let p = dir.join(percent_decode(u));
                let d = std::fs::read(&p)
                    .map_err(|e| WorldError::NotFound(format!("{}: {e}", p.display())))?;
                bytes += d.len() as u64;
                d
            }
            None if i == 0 => bin.clone().ok_or_else(|| bad("GLB buffer missing"))?,
            None => return Err(bad("buffer without uri")),
        };
        buffers.push(data);
    }
    let g = Gltf { json, buffers };
    let mut out = SourceMesh {
        materials: g.materials(),
        up: Some(UpAxis::Y),
        bytes,
        ..Default::default()
    };
    let scene_idx = g.json.get("scene").and_then(Value::as_u64).unwrap_or(0) as usize;
    let roots: Vec<usize> = match g.arr("scenes").get(scene_idx) {
        Some(s) => s
            .get("nodes")
            .and_then(Value::as_array)
            .map(|v| {
                v.iter()
                    .filter_map(|x| x.as_u64().map(|k| k as usize))
                    .collect()
            })
            .unwrap_or_default(),
        None => {
            // No scene: every node that is nobody's child.
            let n = g.arr("nodes").len();
            let mut child = vec![false; n];
            for nd in g.arr("nodes") {
                for c in nd
                    .get("children")
                    .and_then(Value::as_array)
                    .map_or(&[][..], |v| v.as_slice())
                {
                    if let Some(k) = c.as_u64() {
                        if (k as usize) < n {
                            child[k as usize] = true;
                        }
                    }
                }
            }
            (0..n).filter(|&i| !child[i]).collect()
        }
    };
    let mut stack: Vec<(usize, M4, usize)> = roots.into_iter().map(|r| (r, M4_ID, 0)).collect();
    while let Some((ni, parent, depth)) = stack.pop() {
        if depth > 64 {
            return Err(bad("node hierarchy too deep or cyclic"));
        }
        let node = g.arr("nodes").get(ni).ok_or_else(|| bad("node index"))?;
        let m = m4_mul(&parent, &node_matrix(node));
        if let Some(mi) = node.get("mesh").and_then(Value::as_u64) {
            add_mesh(&g, mi as usize, &m, &mut out)?;
        }
        if let Some(ch) = node.get("children").and_then(Value::as_array) {
            for c in ch.iter().rev().filter_map(Value::as_u64) {
                stack.push((c as usize, m, depth + 1));
            }
        }
    }
    Ok(out)
}

fn add_mesh(g: &Gltf, mi: usize, m: &M4, out: &mut SourceMesh) -> Result<()> {
    let mesh = g.arr("meshes").get(mi).ok_or_else(|| bad("mesh index"))?;
    let flip = m4_det3(m) < 0.0;
    for prim in mesh
        .get("primitives")
        .and_then(Value::as_array)
        .map_or(&[][..], |v| v.as_slice())
    {
        let mode = prim.get("mode").and_then(Value::as_u64).unwrap_or(4);
        if !(4..=6).contains(&mode) {
            out.notes.push(format!("SKIPPED_PRIMITIVE mode {mode}"));
            continue;
        }
        let Some(pa) = prim
            .get("attributes")
            .and_then(|a| a.get("POSITION"))
            .and_then(Value::as_u64)
        else {
            continue;
        };
        let (pos, nc) = g.accessor(pa as usize)?;
        if nc != 3 {
            return Err(bad("POSITION must be VEC3"));
        }
        let base = out.verts.len() as u32;
        let nv = pos.len() / 3;
        out.verts.extend(
            pos.chunks_exact(3)
                .map(|c| m4_point(m, V3::new(c[0], c[1], c[2]))),
        );
        let idx: Vec<u32> = match prim.get("indices").and_then(Value::as_u64) {
            Some(ia) => g
                .accessor(ia as usize)?
                .0
                .into_iter()
                .map(|x| x as u32)
                .collect(),
            None => (0..nv as u32).collect(),
        };
        if idx.iter().any(|&i| i as usize >= nv) {
            return Err(bad("index out of range"));
        }
        let mat = prim
            .get("material")
            .and_then(Value::as_u64)
            .map_or(u32::MAX, |x| x as u32);
        let mut push = |a: u32, b: u32, c: u32| {
            if a == b || b == c || a == c {
                return;
            }
            let t = if flip { [a, c, b] } else { [a, b, c] };
            out.tris.push([base + t[0], base + t[1], base + t[2]]);
            out.tri_mat.push(mat);
        };
        match mode {
            4 => idx.chunks_exact(3).for_each(|t| push(t[0], t[1], t[2])),
            5 => {
                for k in 2..idx.len() {
                    if k % 2 == 0 {
                        push(idx[k - 2], idx[k - 1], idx[k]);
                    } else {
                        push(idx[k - 1], idx[k - 2], idx[k]);
                    }
                }
            }
            _ => {
                for k in 2..idx.len() {
                    push(idx[0], idx[k - 1], idx[k]);
                }
            }
        }
    }
    Ok(())
}

// --------------------------------------------------------------------------------------
// OBJ
// --------------------------------------------------------------------------------------

fn parse_mtl(path: &Path, mats: &mut Vec<MatRef>) {
    let Ok(text) = std::fs::read_to_string(path) else {
        return;
    };
    let rel = |s: &str| s.trim().replace('\\', "/");
    let mtl_dir = path.parent().map(Path::to_path_buf).unwrap_or_default();
    let obj_rel = |s: &str| -> String {
        // Texture paths are stored relative to the folder of the main file's parent chain;
        // keep them relative to the MTL file and let the record resolve them.
        let p = mtl_dir.join(rel(s));
        p.to_string_lossy().into_owned()
    };
    for line in text.lines() {
        let l = line.trim();
        let mut it = l.splitn(2, char::is_whitespace);
        let key = it.next().unwrap_or("");
        let rest = it.next().unwrap_or("").trim();
        match key {
            "newmtl" => mats.push(MatRef {
                name: rest.to_string(),
                base_color: [1.0; 4],
                metallic: 0.0,
                roughness: 0.8,
                ..Default::default()
            }),
            "Kd" => {
                if let Some(m) = mats.last_mut() {
                    let v: Vec<f64> = rest
                        .split_whitespace()
                        .filter_map(|x| x.parse().ok())
                        .collect();
                    if v.len() >= 3 {
                        m.base_color = [v[0], v[1], v[2], m.base_color[3]];
                    }
                }
            }
            "d" => {
                if let (Some(m), Ok(v)) = (mats.last_mut(), rest.parse::<f64>()) {
                    m.base_color[3] = v;
                    m.alpha_blend = v < 1.0;
                }
            }
            "map_Kd" => {
                if let Some(m) = mats.last_mut() {
                    m.color_map = rest.split_whitespace().last().map(obj_rel);
                }
            }
            "map_Bump" | "bump" | "norm" => {
                if let Some(m) = mats.last_mut() {
                    m.normal_map = rest.split_whitespace().last().map(obj_rel);
                }
            }
            _ => {}
        }
    }
}

fn load_obj(path: &Path) -> Result<SourceMesh> {
    let text = std::fs::read_to_string(path)?;
    let dir = path.parent().map(Path::to_path_buf).unwrap_or_default();
    let mut out = SourceMesh {
        bytes: text.len() as u64,
        ..Default::default()
    };
    let mut cur = u32::MAX;
    for line in text.lines() {
        let l = line.trim();
        let mut it = l.split_whitespace();
        match it.next() {
            Some("v") => {
                let c: Vec<f64> = it.take(3).filter_map(|x| x.parse().ok()).collect();
                if c.len() != 3 {
                    return Err(WorldError::Invalid("obj: bad vertex".into()));
                }
                out.verts.push(V3::new(c[0], c[1], c[2]));
            }
            Some("f") => {
                let nv = out.verts.len() as i64;
                let idx: Vec<u32> = it
                    .filter_map(|w| w.split('/').next()?.parse::<i64>().ok())
                    .map(|i| if i < 0 { nv + i } else { i - 1 })
                    .filter(|&i| i >= 0 && i < nv)
                    .map(|i| i as u32)
                    .collect();
                for k in 2..idx.len() {
                    let t = [idx[0], idx[k - 1], idx[k]];
                    if t[0] != t[1] && t[1] != t[2] && t[0] != t[2] {
                        out.tris.push(t);
                        out.tri_mat.push(cur);
                    }
                }
            }
            Some("mtllib") => {
                let name = l["mtllib".len()..].trim();
                let before = out.materials.len();
                parse_mtl(&dir.join(name), &mut out.materials);
                // Texture paths relative to the OBJ's folder.
                for m in &mut out.materials[before..] {
                    for p in [
                        &mut m.color_map,
                        &mut m.normal_map,
                        &mut m.metal_rough_map,
                        &mut m.occlusion_map,
                    ]
                    .into_iter()
                    .flatten()
                    {
                        if let Ok(r) = Path::new(p.as_str()).strip_prefix(&dir) {
                            *p = r.to_string_lossy().replace('\\', "/");
                        }
                    }
                }
            }
            Some("usemtl") => {
                let name = l["usemtl".len()..].trim();
                cur = out
                    .materials
                    .iter()
                    .position(|m| m.name == name)
                    .map_or(u32::MAX, |p| p as u32);
            }
            _ => {}
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base64_roundtrip() {
        assert_eq!(base64_decode("aGVsbG8=").expect("valid"), b"hello");
        assert_eq!(base64_decode("aGk").expect("valid"), b"hi");
    }
}
