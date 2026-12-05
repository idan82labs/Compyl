//! Positive and negative controls for the motion lint (track jlint).
//!
//! * Real clips: the CMU Graphics Lab Motion Capture Database clips of the control study
//!   (`bench/world/controls/RESULTS.md`), exported by `bench/world/controls/lint.py` as the
//!   lint runner's `IN.json` (rig dump + per-frame pose-bone keys + floor). They are not in the
//!   repository: set `FORMA_LINT_CONTROLS=<dir of *_B_{24,120}_fallback.json>` to run the full
//!   set; tests that need it skip with a message otherwise.
//! * Fixtures: up to five short clips derived from those (retargeted to the mannequin,
//!   24 fps) under `tests/fixtures/mocap/`, so the regression tests need no network.
#![allow(
    dead_code,
    reason = "each test binary uses a different subset of the helpers"
)]

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use forma_world::ingest::parse_role;
use forma_world::lint::import::{clip_from_armature_poses, ArmaturePoses};
use forma_world::math::{Pose, Quat, M3, V3};
use forma_world::rig::{self, BuildOptions, Overrides};
use forma_world::skeleton::{
    Character, ContactKind, ContactPoint, MotionClip, RigBone, RigDump, Role,
};
use forma_world::types::{
    Body, BodyKind, ColliderShape, MassProps, PhysMaterial, Provenance, TriMeshData, World,
    WorldRules,
};
use serde_json::Value;

/// Environment variable naming the directory of exported control clips.
pub const ENV_DIR: &str = "FORMA_LINT_CONTROLS";

/// The 20 study clips and their kinds (CMU trial labels, `bench/world/controls/clips.py`).
pub const CLIPS: [(&str, &str); 20] = [
    ("02_01", "walk"),
    ("07_01", "walk"),
    ("07_12", "walk"),
    ("08_01", "walk"),
    ("08_04", "walk"),
    ("16_15", "walk"),
    ("16_21", "walk"),
    ("35_01", "walk"),
    ("35_02", "walk"),
    ("16_17", "turn"),
    ("69_20", "turn"),
    ("16_01", "jump"),
    ("16_05", "jump"),
    ("118_10", "jump"),
    ("91_39", "jump"),
    ("113_21", "stand"),
    ("140_06", "stand"),
    ("140_07", "stand"),
    ("16_35", "run"),
    ("35_17", "run"),
];

/// Which contact points the control character gets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// Whatever `rig::build_character` chose (on CMU: `SOLE_FALLBACK`, see below).
    Rig,
    /// The referee's sole slabs: two heel, two ball (foot bone) and two toe (toe bone) corners.
    Sole6,
    /// Two heel and two toe corners (the layout track `loco` is moving the mannequin to).
    HeelToe4,
    /// Heel centre, two ball corners, toe centre (the mannequin's current kite).
    Kite,
}

/// The layout of the control runs (`FORMA_LINT_CONTROLS_LAYOUT=rig|sole6|heeltoe4|kite`).
pub fn layout_from_env() -> Layout {
    match std::env::var("FORMA_LINT_CONTROLS_LAYOUT").as_deref() {
        Ok("rig") => Layout::Rig,
        Ok("heeltoe4") => Layout::HeelToe4,
        Ok("kite") => Layout::Kite,
        _ => Layout::Sole6,
    }
}

/// Contact points from the sole slabs of the export (8 per foot: the bottom corners of the
/// rear slab on the foot bone and of the front slab on the toe bone, armature rest space).
///
/// Why not the rig's own: CMU's ASF rest pose has the legs abducted by about 20°, so the
/// soles are rolled in rest; `rig::build_character` detects soles in the rest pose against
/// armature up, rejects them and falls back to proportional points placed *horizontal in
/// rest*, which roll by the same 20–25° once the foot stands flat (lateral and medial points
/// 2–4 cm apart in height in stance). That is a rig-builder limitation, reported to the
/// lead, not a lint estimator; the slabs themselves are flat in stance by construction
/// (fitted from flat-foot frames by the control study).
fn sole_contacts(
    ch: &Character,
    sole: &[(String, V3)],
    layout: Layout,
) -> Result<Vec<ContactPoint>, String> {
    let sk = &ch.skeleton;
    let rest = sk.fk(&sk.rest_frame(Pose::IDENTITY));
    let mut out = Vec::new();
    for (foot, toes) in [
        (Role::LeftFoot, Role::LeftToes),
        (Role::RightFoot, Role::RightToes),
    ] {
        let fj = sk.joint(foot).ok_or("no foot")?;
        let tj = sk.joint(toes).ok_or("no toes")?;
        let (fname, tname) = (&sk.joints[fj].name, &sk.joints[tj].name);
        let fpts: Vec<V3> = sole.iter().filter(|s| &s.0 == fname).map(|s| s.1).collect();
        let tpts: Vec<V3> = sole.iter().filter(|s| &s.0 == tname).map(|s| s.1).collect();
        if fpts.len() != 4 || tpts.len() != 4 {
            return Err(format!(
                "{fname}: {} / {} sole points",
                fpts.len(),
                tpts.len()
            ));
        }
        // Forward along the sole: from the rear slab's centre to the front slab's centre.
        let c = |v: &[V3]| v.iter().fold(V3::ZERO, |a, p| a + *p) / v.len() as f64;
        let fwd = (c(&tpts) - c(&fpts)).normalize();
        let by_fwd = |v: &[V3]| {
            let mut v = v.to_vec();
            v.sort_by(|a, b| a.dot(fwd).total_cmp(&b.dot(fwd)));
            v
        };
        let fs = by_fwd(&fpts);
        let ts = by_fwd(&tpts);
        let (heel, ball, toe) = ([fs[0], fs[1]], [fs[2], fs[3]], [ts[2], ts[3]]);
        let mid = |a: [V3; 2]| (a[0] + a[1]) * 0.5;
        let mut add = |j: usize, p: V3, kind: ContactKind| {
            out.push(ContactPoint {
                joint: j,
                local: rest[j].inverse_transform_point(p),
                kind,
            });
        };
        match layout {
            Layout::Rig => {}
            Layout::Sole6 => {
                for p in heel {
                    add(fj, p, ContactKind::Heel);
                }
                for p in ball {
                    add(fj, p, ContactKind::Ball);
                }
                for p in toe {
                    add(tj, p, ContactKind::Toe);
                }
            }
            Layout::HeelToe4 => {
                for p in heel {
                    add(fj, p, ContactKind::Heel);
                }
                for p in toe {
                    add(tj, p, ContactKind::Toe);
                }
            }
            Layout::Kite => {
                add(fj, mid(heel), ContactKind::Heel);
                for p in ball {
                    add(fj, p, ContactKind::Ball);
                }
                add(tj, mid(toe), ContactKind::Toe);
            }
        }
    }
    Ok(out)
}

/// A clip ready for the lint.
pub struct Loaded {
    pub name: String,
    pub kind: String,
    pub world: World,
    pub ch: Character,
    pub clip: MotionClip,
}

/// The controls directory when it is set and holds the export, `None` (with a message) else.
pub fn controls_dir(test: &str) -> Option<PathBuf> {
    match std::env::var_os(ENV_DIR) {
        Some(d) if Path::new(&d).join("16_15_B_24_fallback.json").exists() => Some(d.into()),
        Some(d) => {
            eprintln!(
                "SKIP {test}: {ENV_DIR}={} has no 16_15_B_24_fallback.json",
                Path::new(&d).display()
            );
            None
        }
        None => {
            eprintln!(
                "SKIP {test}: the CMU control clips are not present; export them with \
                 bench/world/controls/lint.py and set {ENV_DIR}=<dir>"
            );
            None
        }
    }
}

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

/// Closed box mesh with outward-facing triangles, centred at the local origin.
pub fn box_mesh(h: V3) -> TriMeshData {
    let mut verts = Vec::new();
    for i in 0..8 {
        let sx = if i & 1 == 0 { -h.x } else { h.x };
        let sy = if i & 2 == 0 { -h.y } else { h.y };
        let sz = if i & 4 == 0 { -h.z } else { h.z };
        verts.push(V3::new(sx, sy, sz));
    }
    let quads = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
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

/// A static box floor with friction `mu`.
pub fn floor_body(rest: Pose, half: V3, mu: f64) -> Body {
    Body {
        name: "floor".into(),
        kind: BodyKind::Static,
        mesh: Arc::new(box_mesh(half)),
        rest,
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
            friction: mu,
            restitution: 0.1,
            how: Provenance::Exact,
        },
        notes: vec![],
    }
}

/// World with one floor and one character.
pub fn world_of(gravity: V3, floor: Body, ch: &Character, fps: f64, frame_start: i32) -> World {
    World {
        rules: WorldRules {
            gravity,
            ..Default::default()
        },
        bodies: vec![floor],
        characters: vec![ch.clone()],
        fps,
        frame_start,
    }
}

/// Load one exported control clip (`IN.json` of the lint runner). The clip is built from the
/// evaluated armature-space pose of every bone (Blender FK over the whole rig), so bones the
/// character folds away (CMU `upperneck`, `lwrist`, `rwrist`) still move their children.
pub fn load(path: &Path, name: &str, kind: &str, layout: Layout) -> Result<Loaded, String> {
    let txt = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let inp: Value = serde_json::from_str(&txt).map_err(|e| format!("parse: {e}"))?;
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
    let sole_points: Vec<(String, V3)> = inp["sole_points"]
        .as_array()
        .ok_or("sole_points")?
        .iter()
        .map(|p| (p[0].as_str().unwrap_or("").to_string(), v3(&p[1])))
        .collect();
    let dump = RigDump {
        object: inp["armature"]
            .as_str()
            .unwrap_or("CharacterRig")
            .to_string(),
        world_from_armature: Pose::IDENTITY,
        bones: bones.clone(),
        sole_points: sole_points.clone(),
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
    let mut ch = rig::build_character(
        &dump,
        &report,
        &BuildOptions {
            mass: inp["mass_kg"].as_f64(),
            accept_ambiguous: true,
        },
    )
    .map_err(|e| format!("build_character: {e}"))?;
    if layout != Layout::Rig {
        ch.skeleton.contacts = sole_contacts(&ch, &sole_points, layout)?;
    }
    let object: Vec<Pose> = inp["object"]
        .as_array()
        .ok_or("object")?
        .iter()
        .map(pose)
        .collect();
    let mut tracks: BTreeMap<String, (Vec<Quat>, Vec<V3>)> = BTreeMap::new();
    for t in inp["tracks"].as_array().ok_or("tracks")? {
        let rot: Vec<Quat> = t["rot"]
            .as_array()
            .map(|a| a.iter().map(quat).collect())
            .unwrap_or_default();
        let loc: Vec<V3> = t["loc"]
            .as_array()
            .map(|a| a.iter().map(v3).collect())
            .unwrap_or_default();
        tracks.insert(t["bone"].as_str().unwrap_or("").to_string(), (rot, loc));
    }
    // Blender FK over every bone: armature_from_bone = armature_from_parent · rest_rel · basis.
    let index: BTreeMap<&str, usize> = bones
        .iter()
        .enumerate()
        .map(|(i, b)| (b.name.as_str(), i))
        .collect();
    let nf = object.len();
    let mut poses = Vec::with_capacity(nf);
    for f in 0..nf {
        let mut a: Vec<Pose> = Vec::with_capacity(bones.len());
        for b in &bones {
            let parent = b.parent.as_deref().and_then(|p| index.get(p).copied());
            let rest_rel = match parent {
                Some(p) => bones[p].rest.inverse() * b.rest,
                None => b.rest,
            };
            let basis = tracks.get(&b.name).map_or(Pose::IDENTITY, |(r, l)| {
                Pose::from_parts(
                    l.get(f).copied().unwrap_or(V3::ZERO),
                    r.get(f).copied().unwrap_or(Quat::IDENTITY),
                )
            });
            let pa = parent.map_or(Pose::IDENTITY, |p| a[p]);
            a.push(pa * rest_rel * basis);
        }
        poses.push(a);
    }
    let src = ArmaturePoses {
        fps,
        frame_start,
        object,
        bones: bones.iter().map(|b| b.name.clone()).collect(),
        armature_from_bone: poses,
    };
    let clip = if std::env::var_os("FORMA_LINT_CONTROLS_BASIS").is_some() {
        // The pre-repair path: pose-bone keys per joint, folded bones frozen at rest.
        let keys = rig::BoneKeys {
            fps,
            frame_start,
            object: src.object,
            bones: tracks
                .iter()
                .map(|(b, (r, l))| rig::BoneTrack {
                    bone: b.clone(),
                    rotation: r.clone(),
                    location: l.clone(),
                })
                .collect(),
        };
        rig::from_bone_keys(&ch, &keys).map_err(|e| format!("keys: {e}"))?
    } else {
        clip_from_armature_poses(&ch, &src).map_err(|e| format!("import: {e}"))?
    };
    let f = &inp["floor"];
    let floor = floor_body(pose(f), v3(&f["half"]), 0.8);
    let world = world_of(gravity, floor, &ch, fps, frame_start);
    Ok(Loaded {
        name: name.to_string(),
        kind: kind.to_string(),
        world,
        ch,
        clip,
    })
}

/// Every control clip at one frame rate (24 or 120) found in `dir`.
pub fn load_all(dir: &Path, fps: u32, layout: Layout) -> Vec<Loaded> {
    let mut out = Vec::new();
    for (id, kind) in CLIPS {
        let p = dir.join(format!("{id}_B_{fps}_fallback.json"));
        match load(&p, id, kind, layout) {
            Ok(l) => out.push(l),
            Err(e) => panic!("{id}@{fps}: {e}"),
        }
    }
    out
}

/// The checked-in 24 fps fixtures (`tests/fixtures/mocap`, see its NOTICE): id and kind.
pub const FIXTURES: [(&str, &str); 5] = [
    ("140_07", "stand"),
    ("16_15", "walk"),
    ("16_01", "jump"),
    ("16_35", "run"),
    ("16_17", "turn"),
];

/// Load one checked-in fixture with the 6-point sole layout.
pub fn fixture(id: &str) -> Result<Loaded, String> {
    let kind = FIXTURES.iter().find(|f| f.0 == id).map_or("?", |f| f.1);
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/mocap")
        .join(format!("{id}_24.json"));
    load(&path, id, kind, Layout::Sole6)
}
