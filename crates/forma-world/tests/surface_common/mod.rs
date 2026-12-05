//! Hand-written `forma.scene/1` pull directories for tests that run without Blender.
//!
//! The manifest is written the way `scene.pull` writes it (same keys, row-major matrices,
//! `<f4`/`<u4` buffers with size and sha256), with only the fields the loader reads.

#![allow(dead_code, reason = "each test binary uses a subset")]

use std::path::{Path, PathBuf};

use forma_world::bridge::sha256::sha256_hex;
use forma_world::math::{Pose, V3};
use forma_world::skeleton::RigDump;
use forma_world::world::box_mesh_between;
use serde_json::{json, Value};

pub struct Obj {
    pub name: String,
    /// Local vertices (object frame, metres).
    pub verts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    pub at: V3,
    pub yaw_deg: f64,
    pub material: Option<String>,
    /// `(type, mass, friction)` of a Blender rigid body.
    pub rigid: Option<(&'static str, f64, f64)>,
    pub visible: bool,
}

/// Axis-aligned box spanning `lo..hi` in its own frame, placed at `at`.
pub fn boxed(name: &str, lo: [f64; 3], hi: [f64; 3], at: [f64; 3]) -> Obj {
    let m = box_mesh_between(V3::from_array(lo), V3::from_array(hi));
    Obj {
        name: name.into(),
        verts: m.verts,
        tris: m.tris,
        at: V3::from_array(at),
        yaw_deg: 0.0,
        material: None,
        rigid: None,
        visible: true,
    }
}

/// Box of size `s` whose base centre is at `at` (origin at the base centre).
pub fn block(name: &str, s: [f64; 3], at: [f64; 3]) -> Obj {
    boxed(
        name,
        [-s[0] / 2.0, -s[1] / 2.0, 0.0],
        [s[0] / 2.0, s[1] / 2.0, s[2]],
        at,
    )
}

/// A box with its top face removed (an open mesh).
pub fn open_block(name: &str, s: [f64; 3], at: [f64; 3]) -> Obj {
    let mut o = block(name, s, at);
    // box_mesh_between: triangles 2 and 3 are the +Z face.
    o.tris.remove(3);
    o.tris.remove(2);
    o
}

/// A square ground plane (two triangles, open, zero volume).
pub fn plane(name: &str, size: f64) -> Obj {
    let h = size / 2.0;
    Obj {
        name: name.into(),
        verts: vec![
            V3::new(-h, -h, 0.0),
            V3::new(h, -h, 0.0),
            V3::new(h, h, 0.0),
            V3::new(-h, h, 0.0),
        ],
        tris: vec![[0, 1, 2], [0, 2, 3]],
        at: V3::ZERO,
        yaw_deg: 0.0,
        material: None,
        rigid: None,
        visible: true,
    }
}

fn row_major(p: &Pose) -> Vec<f64> {
    let m = p.to_mat4();
    let mut out = Vec::with_capacity(16);
    for r in 0..4 {
        for c in 0..4 {
            out.push(m.col(c)[r]);
        }
    }
    out
}

struct Buf {
    bytes: Vec<u8>,
}

impl Buf {
    fn align(&mut self) {
        while !self.bytes.len().is_multiple_of(8) {
            self.bytes.push(0);
        }
    }
    fn f4(&mut self, v: &[f32]) -> u64 {
        self.align();
        let off = self.bytes.len() as u64;
        for x in v {
            self.bytes.extend_from_slice(&x.to_le_bytes());
        }
        off
    }
    fn u4(&mut self, v: &[u32]) -> u64 {
        self.align();
        let off = self.bytes.len() as u64;
        for x in v {
            self.bytes.extend_from_slice(&x.to_le_bytes());
        }
        off
    }
}

/// Writes `<dir>/scene.json` and `<dir>/buffers/geom.bin`. Returns `dir`.
pub fn write_pull(
    dir: &Path,
    objs: &[Obj],
    rigs: &[RigDump],
    gravity: [f64; 3],
    fps: f64,
) -> PathBuf {
    let _ = std::fs::remove_dir_all(dir);
    std::fs::create_dir_all(dir.join("buffers")).expect("mkdir");
    let mut buf = Buf { bytes: Vec::new() };
    let mut objects: Vec<Value> = Vec::new();
    let mut meshes: Vec<Value> = Vec::new();
    let mut sorted: Vec<&Obj> = objs.iter().collect();
    sorted.sort_by(|a, b| a.name.cmp(&b.name));
    for (k, o) in sorted.iter().enumerate() {
        let id = format!("mesh:{k}");
        let pos: Vec<f32> = o
            .verts
            .iter()
            .flat_map(|v| [v.x as f32, v.y as f32, v.z as f32])
            .collect();
        let tri: Vec<u32> = o.tris.iter().flatten().copied().collect();
        let po = buf.f4(&pos);
        let to = buf.u4(&tri);
        meshes.push(json!({
            "id": id, "n_verts": o.verts.len(), "n_tris": o.tris.len(),
            "positions": {"buf": "geom.bin", "offset": po, "dtype": "<f4", "shape": [o.verts.len(), 3]},
            "triangles": {"buf": "geom.bin", "offset": to, "dtype": "<u4", "shape": [o.tris.len(), 3]},
        }));
        let pose = Pose::from_parts(
            o.at,
            forma_world::math::Quat::from_rotation_z(o.yaw_deg.to_radians()),
        );
        let rb = o.rigid.map(|(t, m, f)| {
            json!({"type": t, "enabled": true, "kinematic": false, "mass_kg": m, "friction": f,
                   "restitution": 0.0, "collision_shape": "CONVEX_HULL"})
        });
        objects.push(json!({
            "name": o.name, "type": "MESH", "matrix_world": row_major(&pose),
            "visible_render": o.visible, "collections": ["Collection"], "mesh_ref": id,
            "material_slots": o.material.iter().collect::<Vec<_>>(), "rigid_body": rb,
            "animated": false,
        }));
    }
    let mut armatures = Vec::new();
    for r in rigs {
        objects.push(json!({"name": r.object, "type": "ARMATURE", "matrix_world": row_major(&r.world_from_armature)}));
        let bones: Vec<Value> = r
            .bones
            .iter()
            .map(|b| {
                json!({"name": b.name, "parent": b.parent, "use_deform": b.use_deform,
                       "head_m": [b.head.x, b.head.y, b.head.z], "tail_m": [b.tail.x, b.tail.y, b.tail.z],
                       "matrix_local": row_major(&b.rest)})
            })
            .collect();
        let q = r.world_from_armature.rotation;
        let t = r.world_from_armature.translation;
        armatures.push(json!({
            "object": r.object, "armature_unit_m": 1.0, "object_scale": [1.0, 1.0, 1.0],
            "uniform_scale": true,
            "world_rigid": {"location_m": [t.x, t.y, t.z], "rotation_wxyz": [q.w, q.x, q.y, q.z]},
            "bones": bones,
            "sole_points": r.sole_points.iter().map(|(b, p)| json!({"bone": b, "point_m": [p.x, p.y, p.z]})).collect::<Vec<_>>(),
            "rig_family": r.family_hint.as_ref().map(|g| json!({"guess": g, "score": 1.0})),
        }));
    }
    std::fs::write(dir.join("buffers").join("geom.bin"), &buf.bytes).expect("write geom");
    let g = gravity;
    let manifest = json!({
        "schema": "forma.scene/1",
        "source": {"blender_version": [5, 3, 0], "scene": "Scene", "detail": "full", "frame": 1,
                   "pull_id": "pull_handwritten"},
        "frame_of_reference": {"up": "+Z", "forward": "-Y", "bu_to_m": 1.0, "unit_system": "METRIC",
                               "units_confidence": 1.0},
        "time": {"fps": fps, "frame_start": 1, "frame_end": 48, "frame_step": 1, "frame_current": 1},
        "physics": {"gravity_raw": g, "gravity_m_s2": g, "use_gravity": true},
        "objects": objects,
        "meshes": meshes,
        "armatures": armatures,
        "buffers": [{"name": "geom.bin", "bytes": buf.bytes.len(), "sha256": sha256_hex(&buf.bytes)}],
    });
    std::fs::write(
        dir.join("scene.json"),
        serde_json::to_string_pretty(&manifest).expect("json"),
    )
    .expect("write scene.json");
    dir.to_path_buf()
}

/// Table, floor, three props (one overhanging the table edge by 60 %), an unnamed cube,
/// an open crate and a Mixamo-style rig.
pub fn table_scene() -> (Vec<Obj>, Vec<RigDump>) {
    let mut objs = vec![
        plane("floor", 6.0),
        block("table", [1.2, 0.8, 0.75], [0.0, 0.0, 0.0]),
        block("mug", [0.08, 0.08, 0.1], [0.2, 0.1, 0.75]),
        // 0.3 m long, 60 % past the +X edge at x = 0.6: centre at 0.6 + 0.3·(0.6 − 0.5).
        block("book", [0.3, 0.2, 0.04], [0.63, -0.15, 0.75]),
        open_block("crate", [0.4, 0.4, 0.4], [1.5, 0.0, 0.0]),
        block("Cube.001", [0.2, 0.2, 0.2], [-1.5, 1.0, 0.0]),
    ];
    objs[2].material = Some("Ceramic".into());
    let mut rig = forma_world::rig::fixtures::mixamo().dump;
    rig.object = "Armature".into();
    rig.world_from_armature = Pose::from_translation(V3::new(-1.5, -1.0, 0.0));
    (objs, vec![rig])
}

/// Fourteen bodies of a small room plus one rig (for the token-cost measurement).
pub fn room14() -> (Vec<Obj>, Vec<RigDump>) {
    let mut objs = vec![
        plane("floor", 8.0),
        boxed(
            "wall_north",
            [-4.0, 0.0, 0.0],
            [4.0, 0.1, 2.5],
            [0.0, 4.0, 0.0],
        ),
        boxed(
            "wall_east",
            [0.0, -4.0, 0.0],
            [0.1, 4.0, 2.5],
            [4.0, 0.0, 0.0],
        ),
        block("table", [1.2, 0.8, 0.75], [0.0, 0.0, 0.0]),
        block("chair", [0.45, 0.45, 0.45], [0.0, -0.8, 0.0]),
        block("shelf", [1.0, 0.3, 1.8], [2.0, 3.5, 0.0]),
        block("lamp", [0.15, 0.15, 0.4], [-0.45, 0.25, 0.75]),
        block("mug", [0.08, 0.08, 0.1], [0.2, 0.1, 0.75]),
        block("plate", [0.25, 0.25, 0.02], [-0.1, -0.2, 0.75]),
        block("book_a", [0.3, 0.2, 0.04], [0.63, -0.15, 0.75]),
        block("book_b", [0.25, 0.18, 0.04], [2.0, 3.5, 1.8]),
        block("vase", [0.12, 0.12, 0.3], [2.3, 3.5, 1.8]),
        open_block("crate", [0.4, 0.4, 0.4], [1.5, 0.0, 0.0]),
        block("Cube.001", [0.2, 0.2, 0.2], [-1.5, 1.0, 0.0]),
    ];
    objs[7].material = Some("Ceramic".into());
    let mut rig = forma_world::rig::fixtures::mixamo().dump;
    rig.object = "hero".into();
    rig.world_from_armature = Pose::from_translation(V3::new(-1.5, -1.5, 0.0));
    (objs, vec![rig])
}

/// A fresh directory under the test temp dir.
pub fn tmp(name: &str) -> PathBuf {
    let d = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("surface")
        .join(name);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("tmp dir");
    d
}

pub const G: [f64; 3] = [0.0, 0.0, -9.80665];
