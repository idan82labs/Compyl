//! Exports: Wavefront OBJ (quads, UVs) and the exchange files that the Blender bridge command
//! `figure.create` reads (format in `docs/world/figures.md` §7): `forma-figure/1` (body,
//! skeleton, weights) and `forma-figure/2` (a whole person: `/1` plus skin regions and baked
//! maps, eyes, mouth, garments with their drape data, hair strands, and expression poses).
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
/// Exchange format of a whole person.
pub const FORMAT2: &str = "forma-figure/2";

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
    if !f.skin_looks.is_empty() {
        return Value::Array(f.skin_looks.iter().map(look_json).collect());
    }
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
        "parts": f.eyes.as_ref().map(|e| vec![part_json(f, "eyes", e)]).unwrap_or_default(),
        "hair": brows_json(f),
    })
}

/// One skinned part (eyes, mouth) in the exchange's `parts` form.
fn part_json(f: &Figure, name: &str, p: &crate::features::Part) -> Value {
    json!({
        "name": name,
        "vertices": p.mesh.pos.iter().map(|q| v3(*q)).collect::<Vec<_>>(),
        "faces": p.mesh.quads,
        "face_material": p.face_material,
        "materials": p.looks.iter().map(look_json).collect::<Vec<_>>(),
        "weights": weights_json(&f.skeleton.bones, &p.mesh.weights, p.mesh.pos.len()),
    })
}

/// Brows and lashes (the figure's own, no scalp hair or beard) in the exchange's `hair` form;
/// `null` if they cannot be grown.
fn brows_json(f: &Figure) -> Value {
    let Ok(mut h) = crate::hair::HairSpec::of(f) else {
        return Value::Null;
    };
    h.style = crate::hair::Style::Bald;
    h.beard = crate::hair::Beard::None;
    let Ok(hair) = crate::hair::generate(f, &h) else {
        return Value::Null;
    };
    json!({
        "style": "brows",
        "beard": "none",
        "melanin": h.melanin,
        "redness": h.redness,
        "base_color": h.srgb(),
        "root_radius": hair.root_radius,
        "tip_radius": hair.tip_radius,
        "bone": "head",
        "groups": ["scalp", "beard", "brows", "lashes"],
        "strand_group": hair.group,
        "strands": hair.strands.iter().map(|s| s.iter().map(|q| v3(*q)).collect::<Vec<_>>()).collect::<Vec<_>>(),
    })
}

fn look_json(l: &crate::features::Look) -> Value {
    json!({
        "name": l.name,
        "base_color": l.srgb,
        "roughness": l.roughness,
        "subsurface_weight": l.subsurface,
        "subsurface_radius": l.subsurface_radius,
        "subsurface_scale": 1.0,
        "transmission": l.transmission,
        "ior": l.ior,
    })
}

fn weights_json(bones: &[crate::rig::Bone], w: &crate::rig::SkinWeights, n: usize) -> Value {
    let mut per_bone: Vec<Vec<Value>> = vec![Vec::new(); bones.len()];
    for v in 0..n {
        for (b, x) in w.of(v) {
            per_bone[b].push(json!([v, x]));
        }
    }
    let mut groups: Map<String, Value> = Map::new();
    for (b, list) in per_bone.into_iter().enumerate() {
        if !list.is_empty() {
            groups.insert(bones[b].name.clone(), Value::Array(list));
        }
    }
    Value::Object(groups)
}

/// Bone rotations of a pose in each bone's own rest frame (what Blender's pose bones hold):
/// `q_local = q_rest⁻¹ · q_armature · q_rest`, only for bones that move.
pub fn pose_json(f: &Figure, pose: &crate::skin::Pose) -> Value {
    let mut m = Map::new();
    for (i, b) in f.skeleton.bones.iter().enumerate() {
        let r = pose.delta[i];
        if r.angle() < 1e-9 {
            continue;
        }
        let q = b.rest.rot.conj() * r * b.rest.rot;
        m.insert(b.name.clone(), json!([q.w, q.x, q.y, q.z]));
    }
    Value::Object(m)
}

/// The exchange document of a whole person; `maps` names the baked skin map files (relative
/// to the document) and their size.
pub fn person_exchange(
    p: &crate::person::Person,
    name: &str,
    maps: Option<(&str, usize)>,
) -> Value {
    use crate::face::{self, Expression};
    let f = &p.figure;
    let mut doc = exchange(f, name);
    let skin = p.skin_looks();
    let region_index: Vec<usize> = p
        .regions
        .iter()
        .map(|r| {
            crate::dermis::Region::ALL
                .iter()
                .position(|x| x == r)
                .unwrap_or(0)
        })
        .collect();
    let o = doc.as_object_mut().expect("object");
    o.insert("format".into(), json!(FORMAT2));
    // Skin replaces the single skin material: one material per region.
    o.insert(
        "materials".into(),
        Value::Array(skin.iter().map(look_json).collect()),
    );
    o.insert("face_material".into(), json!(region_index));
    o.insert(
        "hidden_faces".into(),
        json!(p
            .hidden
            .iter()
            .enumerate()
            .filter(|x| *x.1)
            .map(|x| x.0)
            .collect::<Vec<_>>()),
    );
    o.insert(
        "skin".into(),
        json!({
            "melanin": p.skin.melanin,
            "blood": p.skin.blood,
            "saturation": p.skin.saturation,
            "maps": maps.map(|(prefix, size)| json!({
                "size": size,
                "albedo": format!("{prefix}_albedo.png"),
                "roughness": format!("{prefix}_roughness.png"),
                "height": format!("{prefix}_height.png"),
                "bump_distance": 0.0004,
            })),
        }),
    );
    let part = |name: &str,
                g: &crate::clothes::Garment,
                fm: &[u8],
                looks: &[crate::features::Look],
                extra: Option<Value>| {
        let mut v = json!({
            "name": name,
            "vertices": g.pos.iter().map(|p| v3(*p)).collect::<Vec<_>>(),
            "faces": g.quads,
            "face_material": fm,
            "materials": looks.iter().map(look_json).collect::<Vec<_>>(),
            "weights": weights_json(&f.skeleton.bones, &g.weights, g.pos.len()),
        });
        if let Some(e) = extra {
            v.as_object_mut().expect("object").insert("drape".into(), e);
        }
        v
    };
    let mut parts = vec![
        part(
            "eyes",
            &p.eyes.mesh,
            &p.eyes.face_material,
            &p.eyes.looks,
            None,
        ),
        part(
            "mouth",
            &p.mouth.mesh,
            &p.mouth.face_material,
            &p.mouth.looks,
            None,
        ),
    ];
    for w in &p.worn {
        let d = &w.drape;
        let look = crate::features::Look {
            ..crate::features::Look::plain(d.fabric.name, d.fabric.srgb, d.fabric.roughness)
        };
        parts.push(part(
            &w.mesh.name,
            &w.mesh,
            &vec![0u8; w.mesh.quads.len()],
            &[look],
            Some(json!({
                "kind": d.kind.word(),
                "fabric": {"name": d.fabric.name, "solver": d.fabric.solver_name(), "areal_density": d.fabric.areal_density, "thickness": d.fabric.thickness},
                "warp": d.warp.iter().map(|w| v3(*w)).collect::<Vec<_>>(),
                "mass": d.mass,
                "attach": d.attach.iter().map(|a| a.map(|(b, off)| json!([b, off])).unwrap_or(Value::Null)).collect::<Vec<_>>(),
                "pins": d.pins,
                "hems": d.hems,
                "seams": d.seams,
            })),
        ));
    }
    o.insert("parts".into(), Value::Array(parts));
    let h = &p.hair;
    o.insert(
        "hair".into(),
        json!({
            "style": p.hair_spec.style.word(),
            "beard": p.hair_spec.beard.word(),
            "melanin": p.hair_spec.melanin,
            "redness": p.hair_spec.redness,
            "base_color": p.hair_spec.srgb(),
            "root_radius": h.root_radius,
            "tip_radius": h.tip_radius,
            "bone": "head",
            "groups": ["scalp", "beard", "brows", "lashes"],
            "strand_group": h.group,
            "strands": h.strands.iter().map(|s| s.iter().map(|q| v3(*q)).collect::<Vec<_>>()).collect::<Vec<_>>(),
        }),
    );
    // Expression poses, with skinned check vertices (every 37th head vertex) for verification.
    let mut poses = Vec::new();
    type Case = (String, Vec<(Expression, f64)>, (f64, f64));
    let mut cases: Vec<Case> = Expression::ALL
        .iter()
        .map(|e| (e.word().to_string(), vec![(*e, 1.0)], (0.0, 0.0)))
        .collect();
    cases.push(("gaze_left".into(), vec![], (30.0, 0.0)));
    cases.push(("gaze_up".into(), vec![], (0.0, 20.0)));
    let head_v: Vec<usize> = (0..f.positions.len())
        .filter(|&v| {
            f.weights.of(v).next().is_some_and(|(b, _)| {
                f.skeleton.bones[b].segment == crate::segments::Segment::HeadNeck
            })
        })
        .step_by(37)
        .collect();
    for (k, (pname, mix, gaze)) in cases.into_iter().enumerate() {
        let pose = face::expression_pose(f, &mix, gaze);
        let mats = crate::skin::matrices(&f.skeleton, &pose);
        let posed = crate::skin::dqs(&f.positions, &f.weights, &mats);
        poses.push(json!({
            "name": pname,
            "frame": k + 1,
            "bones": pose_json(f, &pose),
            "check": head_v.iter().map(|&v| json!([v, v3(posed[v])])).collect::<Vec<_>>(),
        }));
    }
    // The standing posture by age (identity for young adults).
    {
        let pose = crate::posture::stance(f);
        let mats = crate::skin::matrices(&f.skeleton, &pose);
        let posed = crate::skin::dqs(&f.positions, &f.weights, &mats);
        poses.push(json!({
            "name": "stance",
            "frame": poses.len() + 1,
            "bones": pose_json(f, &pose),
            "check": head_v.iter().map(|&v| json!([v, v3(posed[v])])).collect::<Vec<_>>(),
        }));
    }
    o.insert("poses".into(), Value::Array(poses));
    o.insert(
        "person".into(),
        json!({
            "iris": p.iris,
            "face_dimensions_m": {
                "names": face::DIMS,
                "target": f.face.target,
                "measured": f.face.got,
            },
        }),
    );
    doc
}

/// Write a person: `<dir>/<name>.json` plus the baked skin maps (`map_size`² texels; 0 for
/// none). Returns the files written.
pub fn write_person(
    dir: &Path,
    p: &crate::person::Person,
    name: &str,
    map_size: usize,
) -> Result<Vec<std::path::PathBuf>> {
    fs::create_dir_all(dir).map_err(|e| FigError::Io(format!("{}: {e}", dir.display())))?;
    let mut out = Vec::new();
    let maps = if map_size > 0 {
        let m = crate::dermis::bake(&p.figure, &p.skin, &p.regions, map_size);
        for (kind, data, ch) in [
            ("albedo", &m.albedo, 3),
            ("roughness", &m.roughness, 1),
            ("height", &m.height, 1),
        ] {
            let path = dir.join(format!("{name}_{kind}.png"));
            fs::write(&path, crate::dermis::png(m.size, m.size, ch, data))
                .map_err(|e| FigError::Io(format!("{}: {e}", path.display())))?;
            out.push(path);
        }
        Some((name, map_size))
    } else {
        None
    };
    let path = dir.join(format!("{name}.json"));
    let text = serde_json::to_string(&person_exchange(p, name, maps))
        .map_err(|e| FigError::Io(e.to_string()))?;
    fs::write(&path, text).map_err(|e| FigError::Io(format!("{}: {e}", path.display())))?;
    out.push(path);
    Ok(out)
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
