//! Native readers for the MakeHuman 1.2 CC0 asset family: `base.obj` (hm08), `.target`
//! vertex offsets, `.mhskel` skeletons, `.mhw` weights and `.mhclo` proxy fitting files.
//!
//! Every position is converted on load from the asset convention (decimetres, Y up, the body
//! facing +Z) to the engine convention (metres, Z up, the body facing −Y):
//! `(x, y, z)_asset ↦ (x, −z, y) / 10`. The map is a proper rotation plus a scale, so cross
//! products and winding keep their meaning.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use serde_json::Value;

use crate::math::V3;
use crate::{FigError, Result};

/// Asset units per metre (the asset is in decimetres).
pub const ASSET_UNITS_PER_M: f64 = 10.0;

/// Asset → engine position.
pub fn conv(x: f64, y: f64, z: f64) -> V3 {
    V3::new(x, -z, y) / ASSET_UNITS_PER_M
}

/// One polygon of the base mesh (the hm08 mesh is quads only; triangles are stored with
/// `v[3] == v[2]` is never used — a face has `n` corners).
#[derive(Clone, Debug)]
pub struct Face {
    pub n: u8,
    pub v: [u32; 4],
    pub uv: [u32; 4],
    pub group: u16,
}

#[derive(Clone, Debug)]
pub struct BaseMesh {
    pub positions: Vec<V3>,
    pub uvs: Vec<[f64; 2]>,
    pub faces: Vec<Face>,
    pub groups: Vec<String>,
}

impl BaseMesh {
    pub fn group_index(&self, name: &str) -> Option<u16> {
        self.groups.iter().position(|g| g == name).map(|i| i as u16)
    }
    /// Faces of one group.
    pub fn group_faces(&self, name: &str) -> Vec<usize> {
        match self.group_index(name) {
            Some(g) => (0..self.faces.len())
                .filter(|&f| self.faces[f].group == g)
                .collect(),
            None => Vec::new(),
        }
    }
}

/// Sparse vertex offsets, engine units.
#[derive(Clone, Debug, Default)]
pub struct Target {
    pub index: Vec<u32>,
    pub delta: Vec<V3>,
}

#[derive(Clone, Debug)]
pub struct BoneDef {
    pub name: String,
    pub parent: Option<String>,
    pub head: String,
    pub tail: String,
    pub plane: String,
}

#[derive(Clone, Debug, Default)]
pub struct SkelDef {
    /// Bones in file order.
    pub bones: Vec<BoneDef>,
    /// Joint name → base-mesh vertex indices whose centroid is the joint.
    pub joints: BTreeMap<String, Vec<u32>>,
    /// Plane name → three joint names.
    pub planes: BTreeMap<String, [String; 3]>,
}

/// A proxy/clothes fitting file: each proxy vertex is a barycentric combination of three
/// base vertices plus an offset scaled by the body's local size.
#[derive(Clone, Debug)]
pub struct Mhclo {
    pub name: String,
    pub obj_file: String,
    /// (vertex a, vertex b, reference length) per axis x, y, z (asset axes).
    pub scale: [(u32, u32, f64); 3],
    pub refs: Vec<([u32; 3], [f64; 3], [f64; 3])>,
}

#[derive(Clone, Debug)]
pub struct Assets {
    pub root: PathBuf,
    pub base: BaseMesh,
    pub targets: BTreeMap<String, Target>,
    pub skel: SkelDef,
    /// Bone name → (vertex, raw weight) as stored (not normalised).
    pub weights: BTreeMap<String, Vec<(u32, f64)>>,
}

/// The asset directory: `$FORMA_FIGURE_ASSETS/mh-1.2.0`, else `~/.cache/forma-figure/mh-1.2.0`.
pub fn default_dir() -> PathBuf {
    let base = std::env::var_os("FORMA_FIGURE_ASSETS")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".cache/forma-figure")))
        .unwrap_or_else(|| PathBuf::from(".cache/forma-figure"));
    base.join("mh-1.2.0")
}

fn read(path: &Path) -> Result<String> {
    fs::read_to_string(path).map_err(|e| {
        FigError::Assets(format!(
            "{}: {e} (run bench/world/figures/fetch_assets.sh)",
            path.display()
        ))
    })
}

fn num(s: Option<&str>, what: &str) -> Result<f64> {
    s.and_then(|t| t.parse::<f64>().ok())
        .ok_or_else(|| FigError::Assets(format!("bad number in {what}")))
}

fn idx(s: Option<&str>, what: &str) -> Result<u32> {
    s.and_then(|t| t.parse::<u32>().ok())
        .ok_or_else(|| FigError::Assets(format!("bad index in {what}")))
}

/// Parse a Wavefront OBJ with groups and texture coordinates.
pub fn parse_obj(text: &str) -> Result<BaseMesh> {
    let mut positions = Vec::new();
    let mut uvs = Vec::new();
    let mut faces = Vec::new();
    let mut groups: Vec<String> = Vec::new();
    let mut cur: u16 = 0;
    for line in text.lines() {
        let mut it = line.split_whitespace();
        match it.next() {
            Some("v") => {
                let x = num(it.next(), "v")?;
                let y = num(it.next(), "v")?;
                let z = num(it.next(), "v")?;
                positions.push(conv(x, y, z));
            }
            Some("vt") => {
                let u = num(it.next(), "vt")?;
                let v = num(it.next(), "vt")?;
                uvs.push([u, v]);
            }
            Some("g") | Some("o") => {
                let name = it.next().unwrap_or("default").to_string();
                cur = match groups.iter().position(|g| *g == name) {
                    Some(i) => i as u16,
                    None => {
                        groups.push(name);
                        (groups.len() - 1) as u16
                    }
                };
            }
            Some("f") => {
                if groups.is_empty() {
                    groups.push("default".into());
                }
                let mut f = Face {
                    n: 0,
                    v: [0; 4],
                    uv: [0; 4],
                    group: cur,
                };
                for tok in it {
                    if f.n as usize >= 4 {
                        return Err(FigError::Assets("face with more than 4 corners".into()));
                    }
                    let mut parts = tok.split('/');
                    let v = idx(parts.next(), "f")?;
                    let t = match parts.next() {
                        Some(s) if !s.is_empty() => idx(Some(s), "f")?,
                        _ => v,
                    };
                    if v == 0 || t == 0 {
                        return Err(FigError::Assets("zero index in face".into()));
                    }
                    f.v[f.n as usize] = v - 1;
                    f.uv[f.n as usize] = t - 1;
                    f.n += 1;
                }
                if f.n < 3 {
                    return Err(FigError::Assets("face with fewer than 3 corners".into()));
                }
                faces.push(f);
            }
            _ => {}
        }
    }
    let nv = positions.len() as u32;
    let nt = uvs.len() as u32;
    for f in &faces {
        for k in 0..f.n as usize {
            if f.v[k] >= nv || (nt > 0 && f.uv[k] >= nt) {
                return Err(FigError::Assets("face index out of range".into()));
            }
        }
    }
    Ok(BaseMesh {
        positions,
        uvs,
        faces,
        groups,
    })
}

/// Parse a `.target` file: lines `index dx dy dz`, `#` comments.
pub fn parse_target(text: &str) -> Result<Target> {
    let mut t = Target::default();
    for line in text.lines() {
        let l = line.trim();
        if l.is_empty() || l.starts_with('#') {
            continue;
        }
        let mut it = l.split_whitespace();
        let i = idx(it.next(), "target")?;
        let x = num(it.next(), "target")?;
        let y = num(it.next(), "target")?;
        let z = num(it.next(), "target")?;
        t.index.push(i);
        t.delta.push(conv(x, y, z));
    }
    Ok(t)
}

fn jstr(v: &Value) -> Option<String> {
    v.as_str().map(str::to_string)
}

/// Parse a `.mhskel` (JSON) skeleton definition.
pub fn parse_mhskel(text: &str) -> Result<SkelDef> {
    let v: Value =
        serde_json::from_str(text).map_err(|e| FigError::Assets(format!("mhskel: {e}")))?;
    let bad = |w: &str| FigError::Assets(format!("mhskel: {w}"));
    let bones_v = v
        .get("bones")
        .and_then(Value::as_object)
        .ok_or_else(|| bad("bones"))?;
    let mut bones = Vec::new();
    for (name, b) in bones_v {
        bones.push(BoneDef {
            name: name.clone(),
            parent: b.get("parent").and_then(jstr),
            head: b.get("head").and_then(jstr).ok_or_else(|| bad("head"))?,
            tail: b.get("tail").and_then(jstr).ok_or_else(|| bad("tail"))?,
            plane: b.get("rotation_plane").and_then(jstr).unwrap_or_default(),
        });
    }
    let mut joints = BTreeMap::new();
    for (name, list) in v
        .get("joints")
        .and_then(Value::as_object)
        .ok_or_else(|| bad("joints"))?
    {
        let ids: Option<Vec<u32>> = list.as_array().map(|a| {
            a.iter()
                .filter_map(|x| x.as_u64().map(|u| u as u32))
                .collect()
        });
        joints.insert(name.clone(), ids.ok_or_else(|| bad("joint list"))?);
    }
    let mut planes = BTreeMap::new();
    if let Some(p) = v.get("planes").and_then(Value::as_object) {
        for (name, list) in p {
            let a: Vec<String> = list
                .as_array()
                .map(|a| a.iter().filter_map(jstr).collect())
                .unwrap_or_default();
            if a.len() == 3 {
                planes.insert(name.clone(), [a[0].clone(), a[1].clone(), a[2].clone()]);
            }
        }
    }
    Ok(SkelDef {
        bones,
        joints,
        planes,
    })
}

/// Parse a `.mhw` (JSON) weights file.
pub fn parse_mhw(text: &str) -> Result<BTreeMap<String, Vec<(u32, f64)>>> {
    let v: Value = serde_json::from_str(text).map_err(|e| FigError::Assets(format!("mhw: {e}")))?;
    let w = v
        .get("weights")
        .and_then(Value::as_object)
        .ok_or_else(|| FigError::Assets("mhw: weights".into()))?;
    let mut out = BTreeMap::new();
    for (bone, list) in w {
        let mut l = Vec::new();
        for pair in list.as_array().into_iter().flatten() {
            let a = pair.as_array();
            let i = a.and_then(|a| a.first()).and_then(Value::as_u64);
            let x = a.and_then(|a| a.get(1)).and_then(Value::as_f64);
            match (i, x) {
                (Some(i), Some(x)) => l.push((i as u32, x)),
                _ => return Err(FigError::Assets(format!("mhw: bad pair for {bone}"))),
            }
        }
        out.insert(bone.clone(), l);
    }
    Ok(out)
}

/// Parse a `.mhclo` proxy fitting file.
pub fn parse_mhclo(text: &str) -> Result<Mhclo> {
    let mut name = String::new();
    let mut obj_file = String::new();
    let mut scale = [(0u32, 0u32, 1.0f64); 3];
    let mut refs = Vec::new();
    let mut in_verts = false;
    for line in text.lines() {
        let l = line.trim();
        if l.is_empty() || l.starts_with('#') {
            continue;
        }
        let mut it = l.split_whitespace();
        let Some(key) = it.next() else { continue };
        if in_verts {
            if key.parse::<u32>().is_ok() {
                let toks: Vec<&str> = l.split_whitespace().collect();
                if toks.len() == 9 {
                    let a = [
                        idx(Some(toks[0]), "mhclo")?,
                        idx(Some(toks[1]), "mhclo")?,
                        idx(Some(toks[2]), "mhclo")?,
                    ];
                    let w = [
                        num(Some(toks[3]), "mhclo")?,
                        num(Some(toks[4]), "mhclo")?,
                        num(Some(toks[5]), "mhclo")?,
                    ];
                    let d = [
                        num(Some(toks[6]), "mhclo")?,
                        num(Some(toks[7]), "mhclo")?,
                        num(Some(toks[8]), "mhclo")?,
                    ];
                    refs.push((a, w, d));
                    continue;
                }
                if toks.len() == 1 {
                    let a = idx(Some(toks[0]), "mhclo")?;
                    refs.push(([a, a, a], [1.0, 0.0, 0.0], [0.0; 3]));
                    continue;
                }
            }
            in_verts = false;
        }
        match key {
            "name" => name = it.next().unwrap_or_default().to_string(),
            "obj_file" => obj_file = it.next().unwrap_or_default().to_string(),
            "x_scale" | "y_scale" | "z_scale" => {
                let k = match key {
                    "x_scale" => 0,
                    "y_scale" => 1,
                    _ => 2,
                };
                scale[k] = (
                    idx(it.next(), "scale")?,
                    idx(it.next(), "scale")?,
                    num(it.next(), "scale")?,
                );
            }
            "verts" => in_verts = true,
            _ => {}
        }
    }
    Ok(Mhclo {
        name,
        obj_file,
        scale,
        refs,
    })
}

/// Names of the targets this crate uses, relative to `targets/`, without extension.
pub fn target_names() -> Vec<String> {
    let mut v = Vec::new();
    let gs = ["female", "male"];
    let ages = ["baby", "child", "young", "old"];
    let ms = ["minmuscle", "averagemuscle", "maxmuscle"];
    let ws = ["minweight", "averageweight", "maxweight"];
    for e in ["african", "asian", "caucasian"] {
        for g in gs {
            for a in ages {
                v.push(format!("macrodetails/{e}-{g}-{a}"));
            }
        }
    }
    for g in gs {
        for a in ages {
            for m in ms {
                for w in ws {
                    v.push(format!("macrodetails/universal-{g}-{a}-{m}-{w}"));
                    for h in ["minheight", "maxheight"] {
                        v.push(format!("macrodetails/height/{g}-{a}-{m}-{w}-{h}"));
                    }
                    if a != "baby" {
                        for p in ["idealproportions", "uncommonproportions"] {
                            v.push(format!("macrodetails/proportions/{g}-{a}-{m}-{w}-{p}"));
                        }
                    }
                }
            }
        }
    }
    for m in crate::model::MODIFIERS {
        for s in ["decr", "incr"] {
            v.push(format!("{m}-{s}"));
        }
    }
    v.extend(crate::face::target_names());
    v
}

impl Assets {
    /// Load everything the figure builder needs from `dir` (see [`default_dir`]).
    pub fn load(dir: &Path) -> Result<Assets> {
        let base = parse_obj(&read(&dir.join("3dobjs/base.obj"))?)?;
        let skel = parse_mhskel(&read(&dir.join("rigs/default.mhskel"))?)?;
        let weights = parse_mhw(&read(&dir.join("rigs/default_weights.mhw"))?)?;
        let mut targets = BTreeMap::new();
        for name in target_names() {
            let t = parse_target(&read(&dir.join(format!("targets/{name}.target")))?)?;
            if t.index.iter().any(|&i| i as usize >= base.positions.len()) {
                return Err(FigError::Assets(format!(
                    "target {name}: index out of range"
                )));
            }
            targets.insert(name, t);
        }
        Ok(Assets {
            root: dir.to_path_buf(),
            base,
            targets,
            skel,
            weights,
        })
    }

    /// Load from [`default_dir`].
    pub fn load_default() -> Result<Assets> {
        Self::load(&default_dir())
    }

    pub fn target(&self, name: &str) -> Option<&Target> {
        self.targets.get(name)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_obj_target_and_mhclo() {
        let m = parse_obj("v 0 0 0\nv 10 0 0\nv 10 10 0\nv 0 10 0\nvt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\ng body\nf 1/1 2/2 3/3 4/4\n")
            .expect("obj");
        assert_eq!(m.faces.len(), 1);
        assert_eq!(m.groups, vec!["body".to_string()]);
        // Asset (x, y, z) dm, Y up → engine (x, −z, y) m.
        assert_eq!(m.positions[2], V3::new(1.0, 0.0, 1.0));
        let t = parse_target("# c\n3 1 2 3\n").expect("target");
        assert_eq!(t.index, vec![3]);
        assert_eq!(t.delta[0], V3::new(0.1, -0.3, 0.2));
        let c = parse_mhclo("name eyes\nobj_file e.obj\nx_scale 1 2 3.0\nverts 0\n4 5 6 0.2 0.3 0.5 0.1 0.2 0.3\n7\n")
            .expect("mhclo");
        assert_eq!(c.refs.len(), 2);
        assert_eq!(c.scale[0], (1, 2, 3.0));
        assert!(
            parse_obj("f 1 2 3\n").is_err(),
            "face index out of range must fail"
        );
    }
}
