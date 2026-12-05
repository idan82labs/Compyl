//! Walk experiments on the rig the figures track hands to the planner.

use std::sync::Arc;

use forma_world::math::{Pose, Quat, V3};
use forma_world::motion::{plan, Action, PlanOptions, Speed, Target};
use forma_world::rig::{build_character, map_roles, BuildOptions, Overrides};
use forma_world::skeleton::{Character, RigBone, RigDump, Role};
use forma_world::types::{
    Body, BodyKind, ColliderShape, MassProps, PhysMaterial, Provenance, TriMeshData, World,
    WorldRules,
};
use serde_json::{json, Value};

pub fn world() -> World {
    let half = V3::new(10.0, 10.0, 0.1);
    let verts: Vec<V3> = (0..8)
        .map(|i| {
            V3::new(
                if i & 1 == 0 { -half.x } else { half.x },
                if i & 2 == 0 { -half.y } else { half.y },
                if i & 4 == 0 { -half.z } else { half.z },
            )
        })
        .collect();
    let tris = vec![
        [0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4],
        [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5],
    ];
    let est = || Provenance::Estimated { reason: "VERIFY".into() };
    World {
        rules: WorldRules::default(),
        bodies: vec![Body {
            name: "floor".into(),
            kind: BodyKind::Static,
            mesh: Arc::new(TriMeshData { verts, tris, watertight: true }),
            rest: Pose::from_parts(V3::new(0.0, 0.0, -0.1), Quat::IDENTITY),
            collider: ColliderShape::Box { half },
            mass: MassProps {
                mass: 0.0,
                volume: 8.0 * half.x * half.y * half.z,
                com_local: V3::ZERO,
                inertia_local: forma_world::math::M3::IDENTITY,
                how: est(),
            },
            material: PhysMaterial { name: "wood".into(), density: 600.0, friction: 0.6, restitution: 0.2, how: est() },
            notes: vec![],
        }],
        characters: vec![],
        fps: 24.0,
        frame_start: 1,
    }
}

/// Lowest hips height over the clip / rest hips height, and frame-0 hips loc and root.
pub fn walk(ch: &Character, dist: f64) -> Result<(f64, V3, V3), String> {
    let w = world();
    let acts = [Action::Walk { to: Target::Point(V3::new(dist, 0.0, 0.0)), speed: Speed::Auto }];
    let h = ch.skeleton.joint(Role::Hips).ok_or("no hips")?;
    let rest = ch.skeleton.fk(&ch.skeleton.rest_frame(ch.root_rest))[h].translation.z;
    let p = plan(&w, ch, &acts, &PlanOptions::default()).map_err(|e| e.to_string())?;
    let mut lo = f64::INFINITY;
    for (i, f) in p.clip.frames.iter().enumerate() {
        let w = ch.skeleton.fk(f)[h];
        lo = lo.min(w.translation.z);
        if std::env::var_os("VERIFY_TRACE").is_some() && (i < 3 || i % 12 == 0) {
            eprintln!(
                "frame {i}: hips world ({:.3},{:.3},{:.3}) loc ({:.3},{:.3},{:.3}) |rot| {:.4}",
                w.translation.x, w.translation.y, w.translation.z,
                f.loc[h].x, f.loc[h].y, f.loc[h].z, f.rot[h].length()
            );
        }
    }
    Ok((lo / rest, p.clip.frames[0].loc[h], p.clip.frames[0].root.translation))
}

pub fn dump_json(d: &RigDump, overrides: &Overrides, mass: f64) -> Value {
    let v = |p: V3| json!([p.x, p.y, p.z]);
    json!({
        "object": d.object,
        "world_from_armature": {"t": v(d.world_from_armature.translation),
            "q_xyzw": [d.world_from_armature.rotation.x, d.world_from_armature.rotation.y,
                       d.world_from_armature.rotation.z, d.world_from_armature.rotation.w]},
        "family_hint": d.family_hint,
        "mass": mass,
        "overrides": overrides.roles.iter().map(|(r, b)| (format!("{r:?}"), json!(b))).collect::<serde_json::Map<_, _>>(),
        "bones": d.bones.iter().map(|b| json!({
            "name": b.name, "parent": b.parent, "head": v(b.head), "tail": v(b.tail),
            "rest_t": v(b.rest.translation),
            "rest_q_xyzw": [b.rest.rotation.x, b.rest.rotation.y, b.rest.rotation.z, b.rest.rotation.w],
            "use_deform": b.use_deform, "skin_radius": b.skin_radius})).collect::<Vec<_>>(),
        "sole_points": d.sole_points.iter().map(|(n, p)| json!([n, v(*p)])).collect::<Vec<_>>(),
    })
}

fn f3(v: &Value) -> V3 {
    let a = v.as_array().expect("vec3");
    V3::new(a[0].as_f64().expect("x"), a[1].as_f64().expect("y"), a[2].as_f64().expect("z"))
}

fn q4(v: &Value) -> Quat {
    let a = v.as_array().expect("quat");
    Quat::from_xyzw(a[0].as_f64().expect("x"), a[1].as_f64().expect("y"), a[2].as_f64().expect("z"), a[3].as_f64().expect("w"))
}

pub fn role_of(s: &str) -> Role {
    forma_world::figure::CONSTRUCTION_ROLES
        .iter()
        .map(|(r, _)| *r)
        .find(|r| format!("{r:?}") == s)
        .unwrap_or_else(|| panic!("override role {s} not handled"))
}

/// Read a dump written by [`dump_json`] and build the planner's character through the
/// import path, exactly as `forma_world::figure::character` does.
pub fn load(doc: &Value) -> (RigDump, Character) {
    let wfa = &doc["world_from_armature"];
    let d = RigDump {
        object: doc["object"].as_str().unwrap_or("rig").into(),
        world_from_armature: Pose::from_parts(f3(&wfa["t"]), q4(&wfa["q_xyzw"])),
        bones: doc["bones"].as_array().expect("bones").iter().map(|b| RigBone {
            name: b["name"].as_str().expect("name").into(),
            parent: b["parent"].as_str().map(String::from),
            head: f3(&b["head"]),
            tail: f3(&b["tail"]),
            rest: Pose::from_parts(f3(&b["rest_t"]), q4(&b["rest_q_xyzw"])),
            use_deform: b["use_deform"].as_bool().unwrap_or(true),
            has_constraints: false,
            skin_volume: None,
            skin_radius: b["skin_radius"].as_f64(),
        }).collect(),
        sole_points: doc["sole_points"].as_array().expect("soles").iter().map(|s| {
            (s[0].as_str().expect("n").to_string(), f3(&s[1]))
        }).collect(),
        family_hint: doc["family_hint"].as_str().map(String::from),
    };
    let mut ov = Overrides::default();
    if let Some(o) = doc["overrides"].as_object() {
        for (k, v) in o {
            ov.roles.insert(role_of(k), v.as_str().expect("bone").into());
        }
    }
    let r = map_roles(&d, &ov);
    let ch = build_character(&d, &r, &BuildOptions { mass: doc["mass"].as_f64(), accept_ambiguous: false })
        .expect("character");
    (d, ch)
}
