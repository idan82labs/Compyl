//! Exports: Wavefront OBJ (quads, UVs) and the `forma-figure/1` exchange file that the Blender
//! bridge command `figure.create` reads (format in `docs/world/figures.md` §7).
//!
//! JSON numbers are written with the shortest representation that parses back to the same
//! f64, so the exchange itself loses nothing.

use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use serde_json::{json, Map, Value};

use crate::figure::Figure;
use crate::math::V3;
use crate::{FigError, Result};

/// Exchange format identifier.
pub const FORMAT: &str = "forma-figure/1";

/// OBJ text of a quad mesh with UVs.
pub fn obj_text(pos: &[V3], quads: &[[u32; 4]], uvs: &[[f64; 2]], quad_uv: &[[u32; 4]]) -> String {
    let mut s = String::with_capacity(pos.len() * 40 + quads.len() * 40);
    s.push_str("# forma-figure (metres, Z up, facing -Y)\n");
    for p in pos {
        let _ = writeln!(s, "v {} {} {}", p.x, p.y, p.z);
    }
    for t in uvs {
        let _ = writeln!(s, "vt {} {}", t[0], t[1]);
    }
    let with_uv = !uvs.is_empty() && quad_uv.len() == quads.len();
    for (i, q) in quads.iter().enumerate() {
        s.push('f');
        for k in 0..4 {
            if with_uv {
                let _ = write!(s, " {}/{}", q[k] + 1, quad_uv[i][k] + 1);
            } else {
                let _ = write!(s, " {}", q[k] + 1);
            }
        }
        s.push('\n');
    }
    s
}

pub fn write_obj(
    path: &Path,
    pos: &[V3],
    quads: &[[u32; 4]],
    uvs: &[[f64; 2]],
    quad_uv: &[[u32; 4]],
) -> Result<()> {
    fs::write(path, obj_text(pos, quads, uvs, quad_uv))
        .map_err(|e| FigError::Io(format!("{}: {e}", path.display())))
}

fn v3(p: V3) -> Value {
    json!([p.x, p.y, p.z])
}

/// Material slots with their physically based parameters (base colour in display sRGB).
pub fn materials_json(f: &Figure) -> Value {
    let mut out = Vec::new();
    for m in &f.materials {
        let v = match m.as_str() {
            "skin" => json!({
                "name": "skin",
                "base_color": crate::clothes::SKIN_SRGB,
                "roughness": 0.45,
                "subsurface_weight": 0.15,
                "subsurface_radius": [1.0, 0.35, 0.2],
                "subsurface_scale": 0.01,
            }),
            "garment" => json!({
                "name": "garment",
                "base_color": crate::clothes::GARMENT_SRGB,
                "roughness": 0.8,
                "subsurface_weight": 0.0,
            }),
            "eyes" => json!({
                "name": "eyes",
                "base_color": [0.85, 0.85, 0.82],
                "roughness": 0.1,
                "subsurface_weight": 0.0,
            }),
            other => json!({"name": other, "base_color": [0.7, 0.7, 0.7], "roughness": 0.5}),
        };
        out.push(v);
    }
    Value::Array(out)
}

/// The exchange document for one figure.
pub fn exchange(f: &Figure, name: &str) -> Value {
    let bones: Vec<Value> = f
        .skeleton
        .bones
        .iter()
        .map(|b| {
            let m = b.rest.rot.to_mat3();
            json!({
                "name": b.name,
                "parent": b.parent.map(|p| f.skeleton.bones[p].name.clone()),
                "head": v3(b.head),
                "tail": v3(b.tail),
                "x_axis": v3(m.cols[0]),
                "z_axis": v3(m.cols[2]),
                "deform": b.deform,
            })
        })
        .collect();
    let mut groups: Map<String, Value> = Map::new();
    let mut per_bone: Vec<Vec<Value>> = vec![Vec::new(); f.skeleton.bones.len()];
    for v in 0..f.positions.len() {
        for (b, w) in f.weights.of(v) {
            per_bone[b].push(json!([v, w]));
        }
    }
    for (b, list) in per_bone.into_iter().enumerate() {
        if !list.is_empty() {
            groups.insert(f.skeleton.bones[b].name.clone(), Value::Array(list));
        }
    }
    json!({
        "format": FORMAT,
        "units": "m",
        "up": "+Z",
        "forward": "-Y",
        "name": name,
        "statement": f.spec.statement(),
        "vertices": f.positions.iter().map(|p| v3(*p)).collect::<Vec<_>>(),
        "faces": f.quads,
        "uvs": f.uvs,
        "face_uvs": f.quad_uv,
        "face_material": f.quad_material,
        "materials": materials_json(f),
        "bones": bones,
        "weights": Value::Object(groups),
    })
}

pub fn write_exchange(path: &Path, f: &Figure, name: &str) -> Result<()> {
    let text =
        serde_json::to_string(&exchange(f, name)).map_err(|e| FigError::Io(e.to_string()))?;
    fs::write(path, text).map_err(|e| FigError::Io(format!("{}: {e}", path.display())))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn obj_text_writes_quads_with_uvs() {
        let pos = [
            V3::new(0.0, 0.0, 0.0),
            V3::new(1.0, 0.0, 0.0),
            V3::new(1.0, 1.0, 0.0),
            V3::new(0.0, 1.0, 0.0),
        ];
        let t = obj_text(&pos, &[[0, 1, 2, 3]], &[[0.0, 0.0]; 4], &[[0, 1, 2, 3]]);
        assert!(t.contains("v 1 1 0\n"));
        assert!(t.contains("f 1/1 2/2 3/3 4/4\n"));
        let parsed = crate::assets::parse_obj(&t).expect("round trip");
        assert_eq!(parsed.faces.len(), 1);
    }
}
