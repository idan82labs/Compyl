//! Baking a built assembly for a renderer or a checker: unique meshes (shared by every
//! instance of a part), one object per moving body with its transform at every frame
//! (springs carry a per-frame axial scale; chain links are bodies of their own), and the
//! static bodies merged into one object per material. Plus the manifest an independent
//! checker reads (`assembly.json`: parameters, parts, joints in world coordinates at the
//! first frame).
//!
//! Nothing here solves anything: it reads the solved poses of [`Built`].

use std::collections::BTreeMap;
use std::sync::Arc;

use serde_json::{json, Value};

use super::answer::{mate_track, Built};
use super::kin::conn_world;
use super::{Coupling, Look, MateKind, Motion};
use crate::math::{Pose, V3};
use crate::types::TriMeshData;

/// One unique mesh, in its part's frame (metres).
#[derive(Clone, Debug)]
pub struct BakedMesh {
    pub name: String,
    pub mesh: Arc<TriMeshData>,
}

/// A material: a named finish when the part has one, else Principled parameters.
#[derive(Clone, Debug)]
pub struct BakedMaterial {
    pub name: String,
    pub look: Look,
    pub finish: Option<String>,
}

/// One object of the output file.
#[derive(Clone, Debug)]
pub struct BakedObject {
    pub name: String,
    /// Index into [`Baked::meshes`].
    pub mesh: usize,
    /// Index into [`Baked::materials`].
    pub material: usize,
    /// Index into [`Baked::tracks`] for moving objects; `None` for static ones (their mesh is
    /// already in world coordinates).
    pub track: Option<usize>,
    /// Bodies this object carries (one for a moving body; all merged ones for a static object).
    pub bodies: Vec<String>,
}

/// Transform of one moving object at every frame: location (m), rotation (w, x, y, z; sign
/// continuous) and local scale.
#[derive(Clone, Debug, Default)]
pub struct Track {
    pub loc: Vec<[f64; 3]>,
    pub rot: Vec<[f64; 4]>,
    pub scale: Vec<[f64; 3]>,
}

/// A baked assembly.
#[derive(Clone, Debug)]
pub struct Baked {
    pub name: String,
    pub fps: f64,
    pub frames: Vec<i32>,
    pub meshes: Vec<BakedMesh>,
    pub materials: Vec<BakedMaterial>,
    pub objects: Vec<BakedObject>,
    pub tracks: Vec<Track>,
    /// Body name → object name.
    pub object_of: BTreeMap<String, String>,
}

impl Baked {
    /// Triangles over all objects (instances counted every time).
    pub fn triangles(&self) -> usize {
        self.objects
            .iter()
            .map(|o| self.meshes[o.mesh].mesh.tris.len())
            .sum()
    }
    /// Triangles stored once per unique mesh.
    pub fn triangles_unique(&self) -> usize {
        self.meshes.iter().map(|m| m.mesh.tris.len()).sum()
    }
}

fn moved(poses: &[Vec<Pose>], i: usize) -> bool {
    let p0 = poses[0][i];
    poses.iter().any(|p| {
        (p[i].translation - p0.translation).length() > 1e-12
            || p[i].rotation.dot(p0.rotation).abs() < 1.0 - 1e-15
    })
}

/// A name usable as a Blender datablock and glTF node name.
pub fn sanitize(s: &str) -> String {
    s.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' || c == '.' {
                c
            } else {
                '_'
            }
        })
        .collect()
}

fn look_key(look: &Look, finish: &Option<String>) -> String {
    format!(
        "{:?}|{:.6},{:.6},{:.6}|{:.6}|{:.6}",
        finish, look.color[0], look.color[1], look.color[2], look.metallic, look.roughness
    )
}

fn push_track(tr: &mut Track, p: &Pose, s: [f64; 3]) {
    let q = p.rotation;
    let mut r = [q.w, q.x, q.y, q.z];
    if let Some(prev) = tr.rot.last() {
        let d = prev[0] * r[0] + prev[1] * r[1] + prev[2] * r[2] + prev[3] * r[3];
        if d < 0.0 {
            r = [-r[0], -r[1], -r[2], -r[3]];
        }
    }
    tr.loc
        .push([p.translation.x, p.translation.y, p.translation.z]);
    tr.rot.push(r);
    tr.scale.push(s);
}

struct Tables {
    meshes: Vec<BakedMesh>,
    mesh_of_hash: BTreeMap<String, usize>,
    materials: Vec<BakedMaterial>,
    mat_of_key: BTreeMap<String, usize>,
}

impl Tables {
    fn mesh(&mut self, b: &Built, pi: usize) -> usize {
        let part = &b.asm.parts[pi];
        let key = if part.mesh_hash.is_empty() {
            format!("part:{pi}")
        } else {
            part.mesh_hash.clone()
        };
        let meshes = &mut self.meshes;
        *self.mesh_of_hash.entry(key).or_insert_with(|| {
            meshes.push(BakedMesh {
                name: sanitize(&part.name),
                mesh: Arc::clone(&part.mesh),
            });
            meshes.len() - 1
        })
    }
    fn material(&mut self, b: &Built, pi: usize, finish: &Option<String>) -> usize {
        let part = &b.asm.parts[pi];
        let finish = finish.clone().or_else(|| part.finish.clone());
        let key = look_key(&part.look, &finish);
        let mats = &mut self.materials;
        *self.mat_of_key.entry(key).or_insert_with(|| {
            let base = sanitize(if part.material.is_empty() {
                "material"
            } else {
                &part.material
            });
            let taken = mats.iter().filter(|m| m.name.starts_with(&base)).count();
            let name = if taken == 0 {
                base
            } else {
                format!("{base}_{}", taken + 1)
            };
            mats.push(BakedMaterial {
                name,
                look: part.look.clone(),
                finish,
            });
            mats.len() - 1
        })
    }
}

/// Bakes the solved motion of `b` (every frame of the assembly's range).
pub fn bake(b: &Built) -> Baked {
    let asm = &b.asm;
    let poses = &b.solved.poses;
    let nf = poses.len();
    let mut tb = Tables {
        meshes: Vec::new(),
        mesh_of_hash: BTreeMap::new(),
        materials: Vec::new(),
        mat_of_key: BTreeMap::new(),
    };
    let spring_scale: BTreeMap<usize, &Vec<f64>> = b
        .tracks
        .springs
        .iter()
        .map(|s| (s.instance, &s.scale))
        .collect();
    let mut objects = Vec::new();
    let mut tracks = Vec::new();
    let mut object_of = BTreeMap::new();
    // static bodies merged per material: (vertices, triangles, bodies)
    type Merged = (Vec<V3>, Vec<[u32; 3]>, Vec<String>);
    let mut statics: BTreeMap<usize, Merged> = BTreeMap::new();
    for (i, inst) in asm.instances.iter().enumerate() {
        let mat = tb.material(b, inst.part, &inst.finish);
        let deforms = spring_scale
            .get(&i)
            .is_some_and(|s| s.iter().any(|x| (x - s[0]).abs() > 1e-12));
        if nf > 0 && (deforms || moved(poses, i)) {
            let mesh = tb.mesh(b, inst.part);
            let mut tr = Track::default();
            for (f, p) in poses.iter().enumerate() {
                let s = spring_scale.get(&i).map_or(1.0, |s| s[f]);
                push_track(&mut tr, &p[i], [1.0, 1.0, s]);
            }
            let name = sanitize(&inst.name);
            object_of.insert(inst.name.clone(), name.clone());
            objects.push(BakedObject {
                name,
                mesh,
                material: mat,
                track: Some(tracks.len()),
                bodies: vec![inst.name.clone()],
            });
            tracks.push(tr);
        } else {
            let p = poses.first().map_or_else(|| inst.rest.pose(), |p| p[i]);
            let s = spring_scale.get(&i).map_or(1.0, |s| s[0]);
            let m = &asm.parts[inst.part].mesh;
            let e = statics.entry(mat).or_default();
            let base = e.0.len() as u32;
            e.0.extend(
                m.verts
                    .iter()
                    .map(|v| p.transform_point(V3::new(v.x, v.y, v.z * s))),
            );
            e.1.extend(
                m.tris
                    .iter()
                    .map(|t| [t[0] + base, t[1] + base, t[2] + base]),
            );
            e.2.push(inst.name.clone());
        }
    }
    // chain links: bodies of their own
    for ch in &b.tracks.chains {
        for (k, link) in ch.links.iter().enumerate() {
            let pi = ch.parts[k];
            let mesh = tb.mesh(b, pi);
            let mat = tb.material(b, pi, &None);
            let mut tr = Track::default();
            for fp in ch.poses.iter().take(nf) {
                push_track(&mut tr, &fp[k], [1.0, 1.0, 1.0]);
            }
            let name = sanitize(link);
            object_of.insert(link.clone(), name.clone());
            objects.push(BakedObject {
                name,
                mesh,
                material: mat,
                track: Some(tracks.len()),
                bodies: vec![link.clone()],
            });
            tracks.push(tr);
        }
    }
    for (mat, (verts, tris, bodies)) in statics {
        let name = format!("static_{}", tb.materials[mat].name);
        tb.meshes.push(BakedMesh {
            name: name.clone(),
            mesh: Arc::new(TriMeshData {
                verts,
                tris,
                watertight: false,
            }),
        });
        for bd in &bodies {
            object_of.insert(bd.clone(), name.clone());
        }
        objects.push(BakedObject {
            name,
            mesh: tb.meshes.len() - 1,
            material: mat,
            track: None,
            bodies,
        });
    }
    Baked {
        name: sanitize(&asm.name),
        fps: asm.fps,
        frames: b.solved.frames.clone(),
        meshes: tb.meshes,
        materials: tb.materials,
        objects,
        tracks,
        object_of,
    }
}

fn v3(v: V3) -> Value {
    json!([v.x, v.y, v.z])
}

/// Mates of two rotational coordinates and the measured ratio Δq_c / Δq_a over the motion.
fn rotation_ratio(b: &Built, a: &str, c: &str) -> Option<(usize, usize, f64)> {
    let ma = b.asm.mate_index(a)?;
    let mc = b.asm.mate_index(c)?;
    let (ka, kc) = (&b.asm.mates[ma].kind, &b.asm.mates[mc].kind);
    if !ka.is_angle(ka.primary()) || !kc.is_angle(kc.primary()) {
        return None;
    }
    let (ta, tc) = (mate_track(b, ma), mate_track(b, mc));
    let da = ta.last()? - ta.first()?;
    let dc = tc.last()? - tc.first()?;
    if da.abs() < 1e-9 {
        return None;
    }
    Some((ma, mc, dc / da))
}

/// The checker manifest (`assembly.json`): units, frames, declared parameters, every object
/// as a part (moving bodies under their own names, merged statics under their object name
/// with the bodies they carry) and every fixed, revolute or prismatic mate between bodies of
/// different objects as a joint in world coordinates at the first frame. A static parent is
/// written as `world`, so contact with static geometry is never excused as "jointed".
/// Rotational couplings become `coupling` joints with the measured ratio (child turns per
/// parent turn). Cams, springs and chains are not joints: their effect is in the baked motion.
pub fn manifest(b: &Built, baked: &Baked) -> Value {
    let asm = &b.asm;
    let p0: &[Pose] = b.solved.poses.first().map_or(&[], |p| p.as_slice());
    let moving: BTreeMap<&str, bool> = baked
        .objects
        .iter()
        .map(|o| (o.name.as_str(), o.track.is_some()))
        .collect();
    let springs: Vec<&str> = b
        .tracks
        .springs
        .iter()
        .map(|s| asm.instances[s.instance].name.as_str())
        .collect();
    let mut parts = Vec::new();
    for o in &baked.objects {
        let mut e = json!({"name": o.name, "object": o.name, "moving": o.track.is_some()});
        if o.track.is_none() {
            e["bodies"] = json!(o.bodies);
        }
        if springs.contains(&o.name.as_str()) {
            e["deforms"] = json!("axial scale (spring)");
        }
        parts.push(e);
    }
    let mut joints = Vec::new();
    for m in &asm.mates {
        let (Some(oa), Some(ob)) = (
            baked.object_of.get(&m.a.instance),
            baked.object_of.get(&m.b.instance),
        ) else {
            continue;
        };
        if oa == ob
            || springs.contains(&m.a.instance.as_str())
            || springs.contains(&m.b.instance.as_str())
        {
            continue;
        }
        let (ma, mb) = (moving[oa.as_str()], moving[ob.as_str()]);
        if !ma && !mb {
            continue;
        }
        let Some(fa) = conn_world(asm, p0, &m.a) else {
            continue;
        };
        let typ = match m.kind {
            MateKind::Fixed => "fixed",
            MateKind::Revolute => "revolute",
            MateKind::Prismatic => "prismatic",
            _ => continue,
        };
        // the a side is the parent unless it is the only moving one
        let (parent, child) = if mb {
            (if ma { oa.clone() } else { "world".into() }, ob.clone())
        } else {
            ("world".to_string(), oa.clone())
        };
        joints.push(json!({
            "name": m.name,
            "type": typ,
            "parent": parent,
            "child": child,
            "axis": v3(fa.rotation * V3::Z),
            "origin": v3(fa.translation),
        }));
    }
    for (ci, c) in asm.couplings.iter().enumerate() {
        let (a, bb) = match c {
            Coupling::Gear { a, b, .. }
            | Coupling::Belt { a, b, .. }
            | Coupling::Linear { a, b, .. } => (a, b),
            _ => continue,
        };
        let Some((ma, mc, ratio)) = rotation_ratio(b, &a.mate, &bb.mate) else {
            continue;
        };
        let (pa, pc) = (&asm.mates[ma], &asm.mates[mc]);
        let (Some(par), Some(ch)) = (
            baked.object_of.get(&pa.b.instance),
            baked.object_of.get(&pc.b.instance),
        ) else {
            continue;
        };
        let (Some(fa), Some(fc)) = (conn_world(asm, p0, &pa.a), conn_world(asm, p0, &pc.a)) else {
            continue;
        };
        joints.push(json!({
            "name": format!("coupling_{}", ci + 1),
            "type": "coupling",
            "parent": par,
            "child": ch,
            "axis": v3(fc.rotation * V3::Z),
            "parent_axis": v3(fa.rotation * V3::Z),
            "origin": v3(fc.translation),
            "ratio": ratio,
        }));
    }
    let mut params = serde_json::Map::new();
    for (k, v) in &asm.params {
        params.insert(k.clone(), json!(v));
    }
    for (k, v) in &asm.param_lists {
        let ints = v.iter().all(|x| x.fract() == 0.0);
        params.insert(
            k.clone(),
            if ints {
                json!(v.iter().map(|x| *x as i64).collect::<Vec<_>>())
            } else {
                json!(v)
            },
        );
    }
    let per_frame_deg = asm
        .drives
        .first()
        .and_then(|d| match &d.motion {
            Motion::Constant { per_frame, .. } => Some(per_frame.to_degrees().abs()),
            _ => None,
        })
        .unwrap_or(0.0);
    json!({
        "units": "m",
        "fps": baked.fps,
        "frames": [asm.frames[0], asm.frames[1]],
        "crank_deg_per_frame": per_frame_deg,
        "name": asm.name,
        "params": params,
        "parts": parts,
        "joints": joints,
        "motion": "solved and baked: one key per frame per moving object, linear; no constraints, drivers or modifiers",
    })
}
