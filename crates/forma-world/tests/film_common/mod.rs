//! Shared helpers for the film tests that talk to a real Blender.
//!
//! Gated on `FORMA_BLENDER_PY` (a Python with `bpy`): without it every Blender test prints a
//! SKIP line and passes. Fixtures come from `blender/tests/fixtures.py` and
//! `blender/tests/fixtures_film.py`; Blender's own evaluation comes from
//! `blender/tests/test_film.py` (run as a script, never through the worker).
//! `FORMA_FILM_EVIDENCE=<dir>` copies evidence images there.

#![allow(dead_code, reason = "each test binary uses a different subset")]

use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use forma_world::bridge::load::{load_scene, LoadedScene};
use forma_world::bridge::worker::{Worker, WorkerConfig};
use forma_world::math::{Pose, Quat, V3};
use forma_world::rig::{build_character, map_roles, BuildOptions, Overrides};
use forma_world::skeleton::{Character, PoseFrame};
use serde_json::{json, Value};

pub fn python() -> Option<PathBuf> {
    std::env::var_os("FORMA_BLENDER_PY")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

pub fn skip(name: &str) -> bool {
    if python().is_none() {
        eprintln!("SKIP {name}: FORMA_BLENDER_PY is not set (a Python with bpy is required)");
        return true;
    }
    false
}

pub fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("..")
}

pub fn evidence_dir() -> Option<PathBuf> {
    std::env::var_os("FORMA_FILM_EVIDENCE")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

/// Run a Python script with the `bpy` interpreter; panics with stderr on failure.
pub fn run_py(script: &Path, args: &[&Path]) {
    let py = python().expect("FORMA_BLENDER_PY");
    let out = std::process::Command::new(py)
        .arg("-I")
        .arg(script)
        .args(args)
        .output()
        .expect("run python");
    assert!(
        out.status.success(),
        "{} failed:\n{}",
        script.display(),
        String::from_utf8_lossy(&out.stderr)
    );
}

/// Fixture directory (bridge fixtures + film fixtures), built once per test binary.
pub fn fixtures(tag: &str) -> PathBuf {
    static DIR: OnceLock<PathBuf> = OnceLock::new();
    DIR.get_or_init(|| {
        let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("film_fixtures_{tag}"));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("fixture dir");
        let t = repo().join("blender").join("tests");
        let py = python().expect("FORMA_BLENDER_PY");
        for (script, names) in [
            (
                "fixtures.py",
                vec!["mixamo", "mixamo_scaled", "rigify", "rotmodes"],
            ),
            (
                "fixtures_film.py",
                vec!["film_smooth", "film_dq", "film_big", "film_scene"],
            ),
        ] {
            let out = std::process::Command::new(&py)
                .arg("-I")
                .arg(t.join(script))
                .arg(&dir)
                .args(names)
                .output()
                .expect("run fixtures");
            assert!(
                out.status.success(),
                "{script} failed: {}",
                String::from_utf8_lossy(&out.stderr)
            );
        }
        dir
    })
    .clone()
}

/// Fresh job directory with one fixture blend; returns (dir, worker).
pub fn open(tag: &str, job: &str, blend: &str) -> (PathBuf, Worker) {
    let fx = fixtures(tag);
    let d = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("film_jobs")
        .join(job);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("job dir");
    std::fs::copy(
        fx.join(format!("{blend}.blend")),
        d.join(format!("{blend}.blend")),
    )
    .expect("copy blend");
    let cfg = WorkerConfig::from_env(&d).expect("worker config");
    let mut w = Worker::start(cfg).expect("worker start");
    w.open(&format!("{blend}.blend")).expect("open");
    (d, w)
}

pub fn pull(w: &mut Worker, dir: &Path, out: &str, samples: Value) -> LoadedScene {
    w.pull(out, json!({ "samples": samples }))
        .expect("scene.pull");
    load_scene(&dir.join(out)).expect("load_scene")
}

/// Character for the scene's armature `name` (ambiguous roles accepted).
pub fn character(scene: &LoadedScene, name: &str) -> Character {
    let rig = scene.rig(name).expect("rig");
    let report = map_roles(rig, &Overrides::default());
    build_character(
        rig,
        &report,
        &BuildOptions {
            mass: None,
            accept_ambiguous: true,
        },
    )
    .expect("build character")
}

pub fn read_f64(path: &str) -> Vec<f64> {
    let b = std::fs::read(path).expect("read f64 file");
    b.chunks_exact(8)
        .map(|c| f64::from_le_bytes(c.try_into().expect("8 bytes")))
        .collect()
}

pub fn read_v3(path: &str) -> Vec<V3> {
    read_f64(path)
        .chunks_exact(3)
        .map(|c| V3::new(c[0], c[1], c[2]))
        .collect()
}

pub fn wxyz(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}

/// Pose request for `test_film.py` (`job: poses`): root and every joint's location and
/// rotation, in metres.
pub fn pose_json(ch: &Character, f: &PoseFrame) -> Value {
    let mut bones = serde_json::Map::new();
    for (j, jt) in ch.skeleton.joints.iter().enumerate() {
        let l = f.loc[j];
        bones.insert(
            jt.name.clone(),
            json!({"loc_m": [l.x, l.y, l.z], "q_wxyz": wxyz(f.rot[j])}),
        );
    }
    let t = f.root.translation;
    json!({"root": {"t_m": [t.x, t.y, t.z], "q_wxyz": wxyz(f.root.rotation)}, "bones": bones})
}

/// Seeded test poses on a character: rest, moderate random, extreme bends, large random,
/// root translation with hip offset, deep crouch.
pub fn test_poses(ch: &Character, seed: u64) -> Vec<PoseFrame> {
    use forma_world::rng::Rng;
    use forma_world::skeleton::Role;
    let n = ch.skeleton.joints.len();
    let mut rng = Rng::new(seed);
    let rand_q = |rng: &mut Rng, max: f64| {
        let axis = V3::new(rng.normal(), rng.normal(), rng.normal()).normalize_or(V3::X);
        Quat::from_axis_angle(axis, rng.range(-max, max))
    };
    let base = ch.root_rest;
    let moved = |dx: f64, dy: f64, yaw: f64| {
        Pose::from_parts(
            base.translation + V3::new(dx, dy, 0.0),
            Quat::from_rotation_z(yaw) * base.rotation,
        )
    };
    let set = |f: &mut PoseFrame, r: Role, q: Quat| {
        if let Some(j) = ch.skeleton.joint(r) {
            f.rot[j] = q;
        }
    };
    let mut out = vec![ch.skeleton.rest_frame(base)];
    // Moderate random.
    let mut f = ch.skeleton.rest_frame(moved(0.3, -0.2, 0.7));
    for j in 0..n {
        f.rot[j] = rand_q(&mut rng, 0.5);
    }
    out.push(f);
    // Extreme bends: elbows, knees, spine twist, shoulders up, neck.
    let mut f = ch.skeleton.rest_frame(moved(-0.4, 0.1, -1.1));
    set(&mut f, Role::LeftLowerArm, Quat::from_rotation_x(2.6));
    set(&mut f, Role::RightLowerArm, Quat::from_rotation_z(-2.5));
    set(&mut f, Role::LeftLowerLeg, Quat::from_rotation_x(-2.4));
    set(&mut f, Role::RightLowerLeg, Quat::from_rotation_x(2.4));
    set(&mut f, Role::Spine, Quat::from_rotation_y(1.2));
    set(&mut f, Role::LeftUpperArm, Quat::from_rotation_z(2.0));
    set(&mut f, Role::RightUpperArm, Quat::from_rotation_x(-1.8));
    set(&mut f, Role::Neck, Quat::from_rotation_x(0.8));
    set(&mut f, Role::LeftHand, Quat::from_rotation_z(1.4));
    out.push(f);
    // Large random.
    let mut f = ch.skeleton.rest_frame(moved(0.0, 0.5, 2.4));
    for j in 0..n {
        f.rot[j] = rand_q(&mut rng, 1.5);
    }
    out.push(f);
    // Hip translation + tilted root.
    let tilt = Pose::from_parts(
        base.translation + V3::new(0.1, 0.0, 0.2),
        Quat::from_rotation_x(0.3) * base.rotation,
    );
    let mut f = ch.skeleton.rest_frame(tilt);
    if let Some(h) = ch.skeleton.joint(Role::Hips) {
        f.loc[h] = V3::new(0.05, -0.12, 0.08);
    }
    for j in 0..n {
        f.rot[j] = rand_q(&mut rng, 0.8);
    }
    out.push(f);
    // Deep crouch.
    let mut f = ch.skeleton.rest_frame(moved(0.0, 0.0, 0.3));
    set(&mut f, Role::LeftUpperLeg, Quat::from_rotation_x(2.0));
    set(&mut f, Role::RightUpperLeg, Quat::from_rotation_x(2.0));
    set(&mut f, Role::LeftLowerLeg, Quat::from_rotation_x(-2.6));
    set(&mut f, Role::RightLowerLeg, Quat::from_rotation_x(-2.6));
    set(&mut f, Role::Spine, Quat::from_rotation_x(0.9));
    set(&mut f, Role::LeftFoot, Quat::from_rotation_x(0.7));
    out.push(f);
    out
}

/// Write a JSON request and run `test_film.py` on it.
pub fn blender_job(dir: &Path, name: &str, req: &Value) {
    let p = dir.join(format!("{name}.json"));
    std::fs::write(&p, serde_json::to_vec_pretty(req).expect("json")).expect("write request");
    run_py(
        &repo().join("blender").join("tests").join("test_film.py"),
        &[&p],
    );
}

/// A role-free character whose joints are every bone of the rig (for rigs the role mapper
/// refuses): FK over the full hierarchy, rest offsets from the rig's rest matrices.
pub fn generic_character(scene: &LoadedScene, name: &str) -> Character {
    use forma_world::skeleton::{Joint, Skeleton};
    let rig = scene.rig(name).expect("rig");
    let index: std::collections::BTreeMap<&str, usize> = rig
        .bones
        .iter()
        .enumerate()
        .map(|(i, b)| (b.name.as_str(), i))
        .collect();
    let joints = rig
        .bones
        .iter()
        .map(|b| {
            let parent = b.parent.as_deref().map(|p| index[p]);
            let rest_local = match parent {
                Some(p) => rig.bones[p].rest.inverse() * b.rest,
                None => b.rest,
            };
            Joint {
                name: b.name.clone(),
                role: None,
                parent,
                rest_local,
                length: (b.tail - b.head).length(),
                mass: 0.0,
                com_local: V3::ZERO,
                radius: 0.0,
            }
        })
        .collect();
    Character {
        name: name.into(),
        skeleton: Skeleton {
            joints,
            ..Default::default()
        },
        root_rest: rig.world_from_armature,
        height: 1.7,
        leg_length: 0.9,
        forward: V3::NEG_Y,
        mass_how: forma_world::types::Provenance::Estimated {
            reason: "TEST".into(),
        },
        map_confidence: 0.0,
        notes: vec!["GENERIC_ALL_BONES".into()],
    }
}

/// Seeded poses for a role-free character: rest, then random rotations of growing size
/// on every deform bone (up to ±2.6 rad), with root motion.
pub fn generic_poses(scene: &LoadedScene, ch: &Character, seed: u64) -> Vec<PoseFrame> {
    use forma_world::rng::Rng;
    let rig = scene.rig(&ch.name).expect("rig");
    let mut rng = Rng::new(seed);
    let base = ch.root_rest;
    let mut out = vec![ch.skeleton.rest_frame(base)];
    for (k, max) in [0.4, 0.9, 1.5, 2.6, 2.6].into_iter().enumerate() {
        let root = Pose::from_parts(
            base.translation + V3::new(0.1 * k as f64, -0.05 * k as f64, 0.0),
            Quat::from_rotation_z(0.5 * k as f64) * base.rotation,
        );
        let mut f = ch.skeleton.rest_frame(root);
        for (j, b) in rig.bones.iter().enumerate() {
            if b.use_deform {
                let axis = V3::new(rng.normal(), rng.normal(), rng.normal()).normalize_or(V3::X);
                f.rot[j] = Quat::from_axis_angle(axis, rng.range(-max, max));
            }
        }
        out.push(f);
    }
    out
}
