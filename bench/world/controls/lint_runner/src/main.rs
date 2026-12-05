//! Lint an imported clip with the engine's public library API, exactly the "imported clip" path the
//! lint documents (`rig::from_bone_keys` -> `lint::lint_clip`, contacts auto-labelled, Savitzky-Golay
//! kinematics). Nothing in the engine is edited.
//!
//! ```text
//! control-lint-runner IN.json OUT.json
//! ```
//!
//! IN.json (written by `bench/world/controls/lint.py` from the referee's control .blend):
//! `{ fps, frame_start, gravity:[x,y,z], mass_kg, armature, roles:{Role: bone},
//!    bones:[{name, parent, head:[3], tail:[3], rest:{t:[3], q:[x,y,z,w]}}],
//!    sole_points:[[bone,[x,y,z]]...], object:[{t,q}...],
//!    tracks:[{bone, rot:[[x,y,z,w]...], loc:[[x,y,z]...]}],
//!    floor:{t:[3], q:[x,y,z,w], half:[3]} }`
//! OUT.json: the findings plus the character's contact points (to compare sole polygons).

use std::collections::BTreeMap;
use std::sync::Arc;

use forma_world::ingest::parse_role;
use forma_world::lint::{self, LintOptions, SourceMode};
use forma_world::math::{Pose, Quat, M3, V3};
use forma_world::rig::{self, BoneKeys, BoneTrack, BuildOptions, Overrides};
use forma_world::skeleton::{RigBone, RigDump};
use forma_world::types::{
    Body, BodyKind, ColliderShape, MassProps, PhysMaterial, Provenance, TriMeshData, World,
    WorldRules,
};
use serde_json::{json, Value};

fn v3(v: &Value) -> V3 {
    let a = |i: usize| v[i].as_f64().unwrap_or(0.0);
    V3::new(a(0), a(1), a(2))
}

fn quat(v: &Value) -> Quat {
    let a = |i: usize| v[i].as_f64().unwrap_or(0.0);
    Quat::from_xyzw(a(0), a(1), a(2), a(3)).normalize()
}

fn pose(v: &Value) -> Pose {
    Pose::from_parts(v3(&v["t"]), quat(&v["q"]))
}

fn box_mesh(h: V3) -> TriMeshData {
    let mut verts = Vec::new();
    for i in 0..8 {
        let sx = if i & 1 == 0 { -h.x } else { h.x };
        let sy = if i & 2 == 0 { -h.y } else { h.y };
        let sz = if i & 4 == 0 { -h.z } else { h.z };
        verts.push(V3::new(sx, sy, sz));
    }
    // outward-wound faces (two triangles each)
    let quads = [
        [0, 2, 3, 1], // -z
        [4, 5, 7, 6], // +z
        [0, 1, 5, 4], // -y
        [2, 6, 7, 3], // +y
        [0, 4, 6, 2], // -x
        [1, 3, 7, 5], // +x
    ];
    let mut tris = Vec::new();
    for q in quads {
        tris.push([q[0], q[1], q[2]]);
        tris.push([q[0], q[2], q[3]]);
    }
    TriMeshData {
        verts,
        tris,
        watertight: true,
    }
}

fn run(inp: &Value) -> Result<Value, String> {
    let fps = inp["fps"].as_f64().ok_or("fps")?;
    let frame_start = inp["frame_start"].as_i64().unwrap_or(1) as i32;
    let gravity = v3(&inp["gravity"]);
    let bones: Vec<RigBone> = inp["bones"]
        .as_array()
        .ok_or("bones")?
        .iter()
        .map(|b| RigBone {
            name: b["name"].as_str().unwrap_or("").to_string(),
            parent: b["parent"].as_str().map(|s| s.to_string()),
            head: v3(&b["head"]),
            tail: v3(&b["tail"]),
            rest: pose(&b["rest"]),
            use_deform: true,
            has_constraints: false,
            skin_volume: None,
            skin_radius: None,
        })
        .collect();
    let sole_points = inp["sole_points"]
        .as_array()
        .ok_or("sole_points")?
        .iter()
        .map(|p| (p[0].as_str().unwrap_or("").to_string(), v3(&p[1])))
        .collect();
    let dump = RigDump {
        object: inp["armature"].as_str().unwrap_or("CharacterRig").to_string(),
        world_from_armature: Pose::IDENTITY,
        bones,
        sole_points,
        family_hint: None,
    };
    let mut ov = Overrides {
        gravity: Some(gravity),
        ..Default::default()
    };
    if let Some(m) = inp["roles"].as_object() {
        for (r, b) in m {
            let role = parse_role(r).ok_or(format!("unknown role {r}"))?;
            ov.roles.insert(role, b.as_str().unwrap_or("").to_string());
        }
    }
    let report = rig::map_roles(&dump, &ov);
    let ch = rig::build_character(
        &dump,
        &report,
        &BuildOptions {
            mass: inp["mass_kg"].as_f64(),
            accept_ambiguous: true,
        },
    )
    .map_err(|e| format!("build_character: {e}"))?;
    let object: Vec<Pose> = inp["object"]
        .as_array()
        .ok_or("object")?
        .iter()
        .map(pose)
        .collect();
    let tracks: Vec<BoneTrack> = inp["tracks"]
        .as_array()
        .ok_or("tracks")?
        .iter()
        .map(|t| BoneTrack {
            bone: t["bone"].as_str().unwrap_or("").to_string(),
            rotation: t["rot"]
                .as_array()
                .map(|a| a.iter().map(quat).collect())
                .unwrap_or_default(),
            location: t["loc"]
                .as_array()
                .map(|a| a.iter().map(v3).collect())
                .unwrap_or_default(),
        })
        .collect();
    let keys = BoneKeys {
        fps,
        frame_start,
        object,
        bones: tracks,
    };
    let clip = rig::from_bone_keys(&ch, &keys).map_err(|e| format!("from_bone_keys: {e}"))?;
    let f = &inp["floor"];
    let half = v3(&f["half"]);
    let floor = Body {
        name: "floor".into(),
        kind: BodyKind::Static,
        mesh: Arc::new(box_mesh(half)),
        rest: pose(f),
        collider: ColliderShape::Box { half },
        mass: MassProps {
            mass: 0.0,
            volume: 8.0 * half.x * half.y * half.z,
            com_local: V3::ZERO,
            inertia_local: M3::IDENTITY,
            how: Provenance::Exact,
        },
        material: PhysMaterial {
            name: "floor".into(),
            density: 1000.0,
            friction: 0.8,
            restitution: 0.1,
            how: Provenance::Exact,
        },
        notes: vec![],
    };
    let world = World {
        rules: WorldRules {
            gravity,
            ..Default::default()
        },
        bodies: vec![floor],
        characters: vec![ch.clone()],
        fps,
        frame_start,
    };
    let opts = LintOptions {
        source: SourceMode::Imported,
        ..Default::default()
    };
    let rep = lint::lint_clip(&world, &ch, &clip, &opts);
    let findings: Vec<Value> = rep
        .findings
        .iter()
        .map(|f| {
            json!({"code": f.code, "severity": format!("{:?}", f.severity), "subject": f.subject,
                   "frames": f.frames.map(|(a, b)| vec![a, b]), "value": f.value, "limit": f.limit,
                   "unit": f.unit, "message": f.message})
        })
        .collect();
    let rest = ch.skeleton.fk(&ch.skeleton.rest_frame(Pose::IDENTITY));
    let contacts: Vec<Value> = ch
        .skeleton
        .contacts
        .iter()
        .map(|c| {
            let p = rest[c.joint].transform_point(c.local);
            json!({"joint": ch.skeleton.joints[c.joint].name, "kind": format!("{:?}", c.kind),
                   "rest": [p.x, p.y, p.z]})
        })
        .collect();
    let mapped: BTreeMap<String, String> = report
        .mapped
        .iter()
        .map(|m| (format!("{:?}", m.role), m.bone.clone()))
        .collect();
    Ok(json!({"score": lint::score(&rep), "findings": findings, "contacts": contacts,
              "character": {"height": ch.height, "leg_length": ch.leg_length, "mass": ch.skeleton.total_mass(),
                            "notes": ch.notes, "map_confidence": ch.map_confidence},
              "roles": mapped}))
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    if a.len() != 3 {
        eprintln!("usage: control-lint-runner IN.json OUT.json");
        std::process::exit(2);
    }
    let txt = match std::fs::read_to_string(&a[1]) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("read {}: {e}", a[1]);
            std::process::exit(2);
        }
    };
    let inp: Value = match serde_json::from_str(&txt) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("parse: {e}");
            std::process::exit(2);
        }
    };
    let out = match run(&inp) {
        Ok(v) => v,
        Err(e) => json!({"error": e}),
    };
    if let Err(e) = std::fs::write(&a[2], out.to_string()) {
        eprintln!("write: {e}");
        std::process::exit(1);
    }
}
