//! End-to-end bridge tests against a real Blender.
//!
//! Gated on `FORMA_BLENDER_PY` (a Python interpreter with the `bpy` module). Without it
//! every test prints a skip line and passes. When `FORMA_BLENDER` (a Blender binary) is
//! also set, the fixtures are built and the worker runs in that binary instead.
//! Timings are printed (`cargo test -- --nocapture`).

use std::path::{Path, PathBuf};
use std::sync::OnceLock;
use std::time::{Duration, Instant};

use forma_world::bridge::bake::{write_bake, ArmatureKeys, BakePackage, ObjectTracks};
use forma_world::bridge::load::{load_scene, LoadedScene};
use forma_world::bridge::schema::BakeProvenance;
use forma_world::bridge::worker::{CallError, Worker, WorkerConfig};
use forma_world::math::{Pose, Quat, V3};
use forma_world::skeleton::RigDump;
use serde_json::json;

fn python() -> Option<PathBuf> {
    std::env::var_os("FORMA_BLENDER_PY")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

fn skip(name: &str) -> bool {
    if python().is_none() {
        eprintln!("SKIP {name}: FORMA_BLENDER_PY is not set (a Python with bpy is required)");
        return true;
    }
    false
}

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("..")
}

/// Fixture directory, built once per test binary.
fn fixtures() -> &'static Path {
    static DIR: OnceLock<PathBuf> = OnceLock::new();
    DIR.get_or_init(|| {
        let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("bridge_fixtures");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("fixture dir");
        let script = repo().join("blender").join("tests").join("fixtures.py");
        let names = ["mixamo", "mixamo_scaled", "physics", "rigify"];
        // Build the fixtures with the same Blender that runs the worker.
        let mut cmd = match std::env::var_os("FORMA_BLENDER").filter(|v| !v.is_empty()) {
            Some(b) => {
                let mut c = std::process::Command::new(b);
                c.args([
                    "-b",
                    "--factory-startup",
                    "-Y",
                    "-q",
                    "--python-exit-code",
                    "1",
                ])
                .arg("--python")
                .arg(&script)
                .arg("--");
                c
            }
            None => {
                let mut c = std::process::Command::new(python().expect("FORMA_BLENDER_PY"));
                c.arg("-I").arg(&script);
                c
            }
        };
        let out = cmd.arg(&dir).args(names).output().expect("run fixtures.py");
        assert!(
            out.status.success(),
            "fixtures.py failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        dir
    })
}

/// A fresh job directory with the given fixture blends copied in.
fn job(name: &str, blends: &[&str]) -> PathBuf {
    let fx = fixtures();
    let d = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("bridge_jobs")
        .join(name);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("job dir");
    for b in blends {
        std::fs::copy(fx.join(format!("{b}.blend")), d.join(format!("{b}.blend"))).expect("copy");
    }
    d
}

fn worker(dir: &Path) -> Worker {
    let cfg = WorkerConfig::from_env(dir).expect("worker config");
    let w = Worker::start(cfg).expect("worker start");
    eprintln!(
        "worker cold start {:.3} s ({})",
        w.cold_start().as_secs_f64(),
        w.config().program.display()
    );
    w
}

fn pull(w: &mut Worker, dir: &Path, out: &str, samples: serde_json::Value) -> LoadedScene {
    let t0 = Instant::now();
    w.pull(out, json!({"samples": samples}))
        .expect("scene.pull");
    let pull_s = t0.elapsed().as_secs_f64();
    let t1 = Instant::now();
    let s = load_scene(&dir.join(out)).expect("load_scene");
    eprintln!(
        "pull {out}: worker {:.3} s, load {:.3} s",
        pull_s,
        t1.elapsed().as_secs_f64()
    );
    s
}

fn world_aabb(o: &forma_world::bridge::LoadedObject) -> (V3, V3) {
    let mut lo = V3::splat(f64::INFINITY);
    let mut hi = V3::splat(f64::NEG_INFINITY);
    for v in &o.mesh.verts {
        let p = o.pose.transform_point(*v);
        lo = lo.min(p);
        hi = hi.max(p);
    }
    (lo, hi)
}

#[test]
fn pull_and_load_units_bodies_cameras() {
    if skip("pull_and_load_units_bodies_cameras") {
        return;
    }
    let d = job("load_physics", &["physics"]);
    let mut w = worker(&d);
    w.open("physics.blend").expect("open");
    let s = pull(
        &mut w,
        &d,
        "pull",
        json!({"frames": "scene", "objects": "animated"}),
    );
    // Units: scale_length 0.01, a 1-BU cube is 0.01 m; gravity -981 BU/s² → -9.81 m/s².
    assert!((s.meta.bu_to_m - 0.01).abs() < 1e-9);
    assert!(
        (s.meta.gravity.z + 9.81).abs() < 1e-5,
        "{:?}",
        s.meta.gravity
    );
    let cube = s.object("unit_cube").expect("unit_cube");
    let (lo, hi) = world_aabb(cube);
    let size = hi - lo;
    assert!(
        (size - V3::splat(0.01)).abs().max_element() < 1e-7,
        "{size:?}"
    );
    assert!(cube.mesh.watertight);
    let rb = cube.rigid_body.as_ref().expect("rigid body");
    assert_eq!(rb.kind, forma_world::types::BodyKind::Dynamic);
    assert!((rb.mass - 2.0).abs() < 1e-9);
    assert!(
        s.object("floor")
            .and_then(|o| o.rigid_body.as_ref())
            .map(|r| r.kind)
            == Some(forma_world::types::BodyKind::Static)
    );
    assert_eq!(cube.materials, vec!["red".to_string()]);
    // Instances: unique names, shared geometry.
    let a = s.object("chair_inst_0/chair_seat#0").expect("instance 0");
    let b = s.object("chair_inst_1/chair_seat#0").expect("instance 1");
    assert!(a.is_instance && b.is_instance);
    assert!(std::sync::Arc::ptr_eq(&a.mesh, &b.mesh));
    // Cameras: lens, sensor, per-frame matrices.
    let cam = s.camera("CAM_main").expect("camera");
    assert!(cam.lens_mm > 0.0 && cam.sensor_width_mm > 0.0);
    assert_eq!(
        cam.frames.len() as i32,
        s.meta.frame_end - s.meta.frame_start + 1
    );
    assert_eq!(cam.world_per_frame.len(), cam.frames.len());
    let moved = (cam.world_per_frame[0].translation
        - cam.world_per_frame[cam.frames.len() - 1].translation)
        .length();
    assert!(moved > 0.0, "the fixture camera is animated");
    assert!(!s.lights.is_empty());
    // Determinism: a second pull is byte-identical.
    w.pull(
        "pull2",
        json!({"samples": {"frames": "scene", "objects": "animated"}}),
    )
    .expect("pull2");
    for f in ["scene.json", "buffers/geom.bin", "buffers/samples.bin"] {
        let x = std::fs::read(d.join("pull").join(f)).expect("read");
        let y = std::fs::read(d.join("pull2").join(f)).expect("read");
        assert!(x == y, "{f} differs between pulls");
    }
    w.shutdown().expect("shutdown");
}

#[test]
fn rigs_load_in_metres() {
    if skip("rigs_load_in_metres") {
        return;
    }
    let d = job("load_rigs", &["mixamo", "mixamo_scaled", "rigify"]);
    let mut w = worker(&d);
    let mut rigs: Vec<(LoadedScene, RigDump)> = Vec::new();
    for b in ["mixamo", "mixamo_scaled"] {
        w.open(&format!("{b}.blend")).expect("open");
        let s = pull(&mut w, &d, &format!("p_{b}"), json!({"frames": "current"}));
        assert_eq!(s.rigs.len(), 1);
        assert_eq!(s.skinned.len(), 1, "skinned body comes separately");
        assert!(s.objects.iter().all(|o| o.name != s.skinned[0].object));
        let rig = s.rigs[0].clone();
        assert_eq!(rig.family_hint.as_deref(), Some("MIXAMO"));
        assert!(s.rig_extras[0].rest_fingerprint.is_some());
        rigs.push((s, rig));
    }
    // The cm-scaled rig (object scale 0.01) has the same bone lengths in metres.
    let (a, b) = (&rigs[0].1, &rigs[1].1);
    assert_eq!(a.bones.len(), b.bones.len());
    for (x, y) in a.bones.iter().zip(&b.bones) {
        let (lx, ly) = ((x.tail - x.head).length(), (y.tail - y.head).length());
        assert!((lx - ly).abs() < 1e-5, "{}: {lx} vs {ly}", x.name);
    }
    // Skinned rest positions are metres: a human-sized character.
    for (s, _) in &rigs {
        let sk = &s.skinned[0];
        let extent = sk.rest_positions.iter().fold(
            (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
            |(l, h), p| (l.min(*p), h.max(*p)),
        );
        let span = (extent.1 - extent.0).max_element();
        assert!(span > 1.0 && span < 2.5, "character span {span} m");
        assert!(sk.influences.iter().all(|v| {
            let s: f32 = v.iter().map(|x| x.1).sum();
            v.is_empty() || (s - 1.0).abs() < 1e-3
        }));
    }
    w.open("rigify.blend").expect("open rigify");
    let s = pull(&mut w, &d, "p_rigify", json!({"frames": "current"}));
    let rig = s.rig("rig").expect("generated rig");
    assert_eq!(rig.family_hint.as_deref(), Some("RIGIFY_GENERATED"));
    assert!(s
        .rig_extras
        .iter()
        .any(|e| e.object == "rig" && e.control_rig));
    w.shutdown().expect("shutdown");
}

/// Armature-space FK over the pulled rest pose (default bone flags).
fn fk(rig: &RigDump, keys: &ArmatureKeys, f: usize) -> Vec<Pose> {
    let idx = |n: &str| keys.bones.iter().position(|b| b == n);
    let mut out: Vec<Pose> = Vec::new();
    for (i, b) in rig.bones.iter().enumerate() {
        let (loc, rot) = match idx(&b.name) {
            Some(k) => (keys.loc[f][k], keys.rot[f][k]),
            None => (V3::ZERO, Quat::IDENTITY),
        };
        let local = Pose::from_parts(loc, rot);
        let p = match &b.parent {
            Some(pn) => {
                let pi = rig.bones[..i]
                    .iter()
                    .position(|x| &x.name == pn)
                    .expect("parent first");
                out[pi] * (rig.bones[pi].rest.inverse() * b.rest) * local
            }
            None => b.rest * local,
        };
        out.push(p);
    }
    out
}

fn smooth_keys(rig: &RigDump, frames: &[i32], fingerprint: Option<String>) -> ArmatureKeys {
    let bones: Vec<String> = rig.bones.iter().map(|b| b.name.clone()).collect();
    let rot = frames
        .iter()
        .map(|&f| {
            let t = f64::from(f) / 24.0;
            (0..bones.len())
                .map(|b| {
                    let ph = b as f64 * 0.7;
                    let axis = V3::new((ph).sin(), 1.0, (ph * 1.3).cos()).normalize();
                    Quat::from_axis_angle(axis, 0.35 * (2.0 * t + ph).sin())
                })
                .collect()
        })
        .collect();
    let loc = frames
        .iter()
        .map(|&f| {
            let t = f64::from(f) / 24.0;
            (0..bones.len())
                .map(|b| {
                    if b == 0 {
                        V3::new(0.03 * t.sin(), 0.0, 0.02 * (3.0 * t).sin())
                    } else {
                        V3::ZERO
                    }
                })
                .collect()
        })
        .collect();
    ArmatureKeys {
        object: rig.object.clone(),
        take: "rt".into(),
        bones,
        frames: frames.to_vec(),
        rot,
        loc,
        root: None,
        rest_fingerprint: fingerprint,
    }
}

#[test]
fn rust_bake_round_trip_through_blender() {
    if skip("rust_bake_round_trip_through_blender") {
        return;
    }
    let d = job("round_trip", &["mixamo_scaled", "physics"]);
    let mut w = worker(&d);
    w.open("mixamo_scaled.blend").expect("open");
    let s0 = pull(&mut w, &d, "p0", json!({"frames": "current"}));
    let rig = s0.rigs[0].clone();
    let frames: Vec<i32> = (1..=24).collect();
    let keys = smooth_keys(&rig, &frames, s0.rig_extras[0].rest_fingerprint.clone());
    let pkg = BakePackage {
        fps: s0.meta.fps,
        armatures: vec![keys.clone()],
        objects: None,
        events: Vec::new(),
        provenance: BakeProvenance {
            engine: "forma-world bridge test".into(),
            seed: 1,
            lint: None,
        },
    };
    write_bake(&d.join("bake_rt"), &pkg).expect("write bake");
    let t0 = Instant::now();
    let r = w.push_motion("bake_rt", json!({})).expect("motion.push");
    eprintln!("motion.push {:.3} s", t0.elapsed().as_secs_f64());
    let res = &r.data["results"][0];
    assert_eq!(res["route"], "direct");
    let fid = &res["fidelity"];
    let (rot_deg, pos_mm) = (
        fid["max_rot_deg"].as_f64().expect("rot"),
        fid["max_pos_mm"].as_f64().expect("pos"),
    );
    eprintln!("worker fidelity: {rot_deg:.2e} deg, {pos_mm:.2e} mm");
    assert!(rot_deg < 0.05 && pos_mm < 0.1);
    let push_id = r.data["push_id"].as_str().expect("push id").to_string();

    // Re-pull the sampled bone poses and compare with FK in Rust.
    let s1 = pull(
        &mut w,
        &d,
        "p1",
        json!({"frames": [1, 24], "objects": "none", "armatures": true}),
    );
    let bs = s1
        .bone_samples
        .iter()
        .find(|b| b.object == rig.object)
        .expect("bone samples");
    let (mut max_m, mut max_rad) = (0.0f64, 0.0f64);
    for (fi, f) in bs.frames.iter().enumerate() {
        let k = keys.frames.iter().position(|x| x == f).expect("frame");
        let want = fk(&rig, &keys, k);
        for (bi, name) in bs.bones.iter().enumerate() {
            let wi = rig
                .bones
                .iter()
                .position(|b| &b.name == name)
                .expect("bone");
            let got = bs.armature_from_bone[fi][bi];
            max_m = max_m.max((got.translation - want[wi].translation).length());
            max_rad = max_rad.max(got.rotation.angle_between(want[wi].rotation));
        }
    }
    eprintln!("round trip: max {max_m:.2e} m, {max_rad:.2e} rad");
    assert!(max_m < 1e-5, "position error {max_m} m");
    assert!(max_rad < 1e-4, "rotation error {max_rad} rad");

    // Idempotent: same package, same push id, nothing new.
    let again = w.push_motion("bake_rt", json!({})).expect("re-push");
    assert_eq!(again.data["push_id"], push_id.as_str());
    assert_eq!(again.data["idempotent"], true);
    // A changed rest pose is refused: tamper with the fingerprint.
    let mut bad = pkg;
    bad.armatures[0].rest_fingerprint = Some("ffffffffffffffff".into());
    write_bake(&d.join("bake_bad"), &bad).expect("write");
    let e = w
        .push_motion("bake_bad", json!({}))
        .expect_err("must refuse");
    assert_eq!(e.code(), "REST_CHANGED");
    // Save a copy, revert, and check the log is empty.
    let saved = w.save("copy", None).expect("save copy");
    assert!(saved.data["path"]
        .as_str()
        .is_some_and(|p| p.ends_with(".blend")));
    w.revert(&push_id).expect("revert");
    let summary = w.summary().expect("summary");
    assert_eq!(
        summary["pushes"].as_array().map(Vec::len),
        Some(0),
        "{summary}"
    );

    // Physics: Rust-written object tracks, pushed and re-pulled.
    w.open("physics.blend").expect("open physics");
    let names = vec!["unit_cube".to_string(), "crate".to_string()];
    let frames: Vec<i32> = (1..=30).collect();
    let poses: Vec<Vec<Pose>> = frames
        .iter()
        .map(|&f| {
            let t = f64::from(f - 1) / 24.0;
            vec![
                Pose::from_parts(
                    V3::new(0.0, 0.0, 0.5 - 0.5 * 9.81 * t * t * 0.1),
                    Quat::from_rotation_y(0.8 * t),
                ),
                Pose::from_parts(
                    V3::new(0.2 + 0.1 * t, -0.1, 0.05),
                    Quat::from_rotation_z(-0.4 * t),
                ),
            ]
        })
        .collect();
    let ppkg = BakePackage {
        fps: 24.0,
        armatures: Vec::new(),
        objects: Some(ObjectTracks {
            names: names.clone(),
            frames: frames.clone(),
            poses: poses.clone(),
        }),
        events: vec![forma_world::bridge::BakeEvent {
            name: "landed".into(),
            frame: 20,
            subject: Some("unit_cube".into()),
        }],
        provenance: BakeProvenance {
            engine: "forma-world bridge test".into(),
            seed: 2,
            lint: None,
        },
    };
    write_bake(&d.join("bake_phys"), &ppkg).expect("write physics bake");
    let t0 = Instant::now();
    let r = w
        .push_physics("bake_phys", json!({"rb_policy": "kinematic"}))
        .expect("physics.push");
    eprintln!("physics.push {:.3} s", t0.elapsed().as_secs_f64());
    w.push_events("bake_phys").expect("events.push");
    assert!(r.data["fidelity"]["max_pos_mm"].as_f64().expect("pos") < 0.1);
    let s2 = pull(
        &mut w,
        &d,
        "p2",
        json!({"frames": [1, 30], "objects": names}),
    );
    let tr = s2.object_samples.as_ref().expect("object samples");
    let (mut max_m, mut max_rad) = (0.0f64, 0.0f64);
    for (fi, f) in s2.sample_frames.iter().enumerate() {
        let k = frames.iter().position(|x| x == f).expect("frame");
        for (oi, n) in tr.names.iter().enumerate() {
            let want = poses[k][names.iter().position(|x| x == n).expect("name")];
            let got = tr.frames[fi][oi];
            max_m = max_m.max((got.translation - want.translation).length());
            max_rad = max_rad.max(got.rotation.angle_between(want.rotation));
        }
    }
    eprintln!("physics re-pull: max {max_m:.2e} m, {max_rad:.2e} rad");
    assert!(max_m < 1e-5 && max_rad < 1e-4);
    assert!(s2
        .object("unit_cube")
        .and_then(|o| o.rigid_body.as_ref())
        .is_some_and(|rb| rb.kind == forma_world::types::BodyKind::Kinematic));
    w.shutdown().expect("shutdown");
}

#[test]
fn protocol_rejects_unknown_commands_and_escapes() {
    if skip("protocol_rejects_unknown_commands_and_escapes") {
        return;
    }
    let d = job("protocol", &["physics"]);
    let mut w = worker(&d);
    for cmd in ["exec", "eval", "python", "run_script", "scene.exec"] {
        let e = w
            .call(cmd, json!({"code": "print(1)"}))
            .expect_err("unknown");
        assert_eq!(e.code(), "UNKNOWN_COMMAND", "{cmd}");
        assert!(!e.retryable());
    }
    let outside = std::env::temp_dir().join("forma_bridge_outside.blend");
    for p in [
        "../physics.blend".to_string(),
        "/etc/passwd".to_string(),
        outside.display().to_string(),
    ] {
        let e = w
            .call("scene.open", json!({"blend": p}))
            .expect_err("escape");
        assert_eq!(e.code(), "PATH_OUTSIDE_JOB", "{p}");
    }
    let e = w
        .call("scene.pull", json!({"out": "../escape"}))
        .expect_err("escape");
    assert_eq!(e.code(), "PATH_OUTSIDE_JOB");
    let e = w
        .call("scene.open", json!({"blend": "physics.blend", "extra": 1}))
        .expect_err("bad args");
    assert_eq!(e.code(), "BAD_ARGS");
    let e = w
        .call("save", json!({"mode": "in_place"}))
        .expect_err("in place refused");
    assert_eq!(e.code(), "REFUSED_IN_PLACE");
    // Still alive and serving.
    w.ping(0.0).expect("ping");
    assert_eq!(w.restarts(), 0);
    w.shutdown().expect("shutdown");
}

#[test]
fn crash_and_hang_restart_with_retryable_errors() {
    if skip("crash_and_hang_restart_with_retryable_errors") {
        return;
    }
    let d = job("crash", &["physics"]);
    let mut w = worker(&d);
    w.open("physics.blend").expect("open");
    let pid = w.pid().expect("pid");
    let killer = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(500));
        let _ = std::process::Command::new("kill")
            .args(["-9", &pid.to_string()])
            .status();
    });
    let t0 = Instant::now();
    let e = w.ping(20.0).expect_err("killed mid-command");
    killer.join().expect("killer thread");
    eprintln!(
        "crash detected + restart in {:.3} s: {e}",
        t0.elapsed().as_secs_f64()
    );
    assert!(matches!(e, CallError::Crashed { .. }), "{e}");
    assert!(e.retryable());
    assert_eq!(w.restarts(), 1);
    assert_ne!(w.pid(), Some(pid));
    // The scene was re-opened from disk.
    let s = w.summary().expect("summary after restart");
    assert!(s["counts"].is_object() || s.is_object());
    let open_ok = w.call("scene.pull", json!({"out": "after_crash"})).is_ok();
    assert!(open_ok);

    // Hang: a call that exceeds its timeout is killed and restarted.
    let e = w
        .call_raw("ping", json!({"sleep_s": 30}), Some(Duration::from_secs(1)))
        .expect_err("timeout");
    assert!(matches!(e, CallError::Timeout { .. }), "{e}");
    assert!(e.retryable());
    assert_eq!(w.restarts(), 2);
    w.ping(0.0).expect("ping after timeout");
    w.shutdown().expect("shutdown");
}
