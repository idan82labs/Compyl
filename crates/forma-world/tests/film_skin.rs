//! Skinning against Blender's own evaluated mesh (armature modifier, same pose).
//!
//! Five rig styles: Mixamo boxes, FBX-style Mixamo (cm bones, armature scaled 0.01 and
//! rotated), Rigify DEF bones (constraints muted so the pose is ours), a UE-style smooth
//! character with unmapped twist bones, a root control bone, up to 8 influences and
//! unweighted vertices, and the same with Preserve Volume (dual quaternion). Six poses
//! each, extreme bends included, via both `RigPose::from_frame` (our FK) and
//! `RigPose::from_samples` (Blender's bone matrices). Gate: max vertex error ≤ 0.1 mm
//! relative to a 1.7 m character wherever Blender skins linearly.

mod film_common;

use std::time::Instant;

use film_common::{
    blender_job, character, generic_character, generic_poses, open, pose_json, pull, read_f64,
    read_v3, skip, test_poses,
};
use forma_world::bridge::load::BoneSamples;
use forma_world::film::FilmCamera;
use forma_world::film_build::raster::rasterize;
use forma_world::film_build::skin::vertex_normals;
use forma_world::film_build::{CameraChoice, FrameBuilder, FrameInputs, Options, RigPose, Skinner};
use forma_world::math::{Pose, V3};
use serde_json::json;

const GATE_MM: f64 = 0.1;

struct Case {
    blend: &'static str,
    armature: &'static str,
    mesh: &'static str,
    mute_constraints: bool,
    /// Blender uses linear blend skinning (the gate applies).
    linear: bool,
    /// The role mapper refuses this rig: pose every bone as a joint instead.
    generic: bool,
    /// Set every bone's B-bone segments to 1 in Blender before evaluating.
    flatten_bbones: bool,
}

#[derive(Debug, Default)]
struct Stats {
    max_fk_mm: f64,
    max_samples_mm: f64,
    max_normal_deg: f64,
    mean_normal_deg: f64,
    p99_normal_deg: f64,
    height: f64,
}

fn run_case(c: &Case) -> (Stats, Vec<String>) {
    let (dir, mut w) = open(
        "skin",
        &format!("skin_{}_{}", c.blend, c.flatten_bbones),
        c.blend,
    );
    let scene = pull(
        &mut w,
        &dir,
        "pull",
        json!({"frames": "current", "objects": "none"}),
    );
    w.shutdown().expect("shutdown");
    let rig = scene.rig(c.armature).expect("rig");
    let extra = &scene.rig_extras[scene
        .rigs
        .iter()
        .position(|r| r.object == c.armature)
        .expect("rig index")];
    let skin = scene
        .skinned
        .iter()
        .find(|s| s.object == c.mesh)
        .expect("skinned mesh");
    assert_eq!(
        skin.preserve_volume,
        c.blend == "film_dq",
        "{}: preserve_volume flag",
        c.blend
    );
    let (ch, poses) = if c.generic {
        let ch = generic_character(&scene, c.armature);
        let p = generic_poses(&scene, &ch, 42);
        (ch, p)
    } else {
        let ch = character(&scene, c.armature);
        let p = test_poses(&ch, 42);
        (ch, p)
    };
    let req = json!({
        "job": "poses",
        "blend": dir.join(format!("{}.blend", c.blend)),
        "armature": c.armature,
        "meshes": [c.mesh],
        "mute_constraints": c.mute_constraints,
        "flatten_bbones": c.flatten_bbones,
        "bu_to_m": scene.meta.bu_to_m,
        "armature_unit_m": extra.armature_unit_m,
        "bone_order": rig.bones.iter().map(|b| b.name.clone()).collect::<Vec<_>>(),
        "poses": poses.iter().map(|p| pose_json(&ch, p)).collect::<Vec<_>>(),
        "out_dir": dir.join("eval"),
    });
    blender_job(&dir, "poses", &req);
    let index: serde_json::Value =
        serde_json::from_slice(&std::fs::read(dir.join("eval").join("index.json")).expect("index"))
            .expect("index json");
    let mut skinner = Skinner::new(skin, rig).expect("bind");
    if !c.flatten_bbones {
        skinner.note_bbones(rig, &extra.bbone_segments);
    }
    let zr = skin
        .rest_positions
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
            (lo.min(p.z), hi.max(p.z))
        });
    let mut st = Stats {
        // Role-free rigs have no measured stature: use the skin's rest height.
        height: if c.generic { zr.1 - zr.0 } else { ch.height },
        ..Default::default()
    };
    let mut nsum = 0.0;
    let mut ncount = 0usize;
    for (i, pf) in poses.iter().enumerate() {
        let e = &index["poses"][i];
        let m = &e["meshes"][c.mesh];
        let want = read_v3(m["positions"].as_str().expect("path"));
        let want_n = read_v3(m["normals"].as_str().expect("path"));
        assert_eq!(want.len(), skin.rest_positions.len(), "vertex count");
        // (1) Our FK.
        let rp = RigPose::from_frame(rig, &ch, pf).expect("rig pose");
        let got = skinner.positions_f64(&rp).expect("skin");
        let err = got
            .iter()
            .zip(&want)
            .map(|(a, b)| (*a - *b).length())
            .fold(0.0, f64::max);
        st.max_fk_mm = st.max_fk_mm.max(err * 1000.0);
        // (2) Blender's own bone matrices.
        let b = read_f64(e["bones"].as_str().expect("path"));
        let poses_b: Vec<Pose> = b
            .chunks_exact(16)
            .map(|m| {
                let rot = forma_world::math::M3::from_cols(
                    V3::new(m[0], m[4], m[8]),
                    V3::new(m[1], m[5], m[9]),
                    V3::new(m[2], m[6], m[10]),
                );
                Pose::from_parts(
                    V3::new(m[3], m[7], m[11]),
                    forma_world::math::Quat::from_mat3(&rot).normalize(),
                )
            })
            .collect();
        let samples = BoneSamples {
            object: c.armature.into(),
            frames: vec![0],
            bones: rig.bones.iter().map(|b| b.name.clone()).collect(),
            armature_from_bone: vec![poses_b],
        };
        let rs = RigPose::from_samples(rig, &samples, 0, pf.root).expect("samples pose");
        let got_s = skinner.positions_f64(&rs).expect("skin");
        let err_s = got_s
            .iter()
            .zip(&want)
            .map(|(a, b)| (*a - *b).length())
            .fold(0.0, f64::max);
        st.max_samples_mm = st.max_samples_mm.max(err_s * 1000.0);
        // Normals: ours (per-triangle angle weighting) vs Blender's vertex normals.
        let ours = vertex_normals(&got, skinner.tris());
        let mut ds: Vec<f64> = ours
            .iter()
            .zip(&want_n)
            .map(|(a, b)| {
                let a = V3::new(f64::from(a[0]), f64::from(a[1]), f64::from(a[2]));
                a.dot(*b).clamp(-1.0, 1.0).acos().to_degrees()
            })
            .collect();
        for &d in &ds {
            st.max_normal_deg = st.max_normal_deg.max(d);
            nsum += d;
            ncount += 1;
        }
        ds.sort_by(f64::total_cmp);
        let p99 = ds[(ds.len() * 99 / 100).min(ds.len() - 1)];
        st.p99_normal_deg = st.p99_normal_deg.max(p99);
        eprintln!("{} pose {i}: normals p99 {p99:.3} deg", c.blend);
        eprintln!(
            "{} pose {i}: max err FK {:.5} mm, samples {:.5} mm",
            c.blend,
            err * 1000.0,
            err_s * 1000.0
        );
    }
    st.mean_normal_deg = nsum / ncount.max(1) as f64;
    for n in &skinner.notes {
        eprintln!("{} note: {n}", c.blend);
    }
    (st, skinner.notes.clone())
}

#[test]
fn skinning_matches_blender() {
    if skip("skinning_matches_blender") {
        return;
    }
    let cases = [
        Case {
            blend: "mixamo",
            armature: "Armature",
            mesh: "Body",
            mute_constraints: false,
            linear: true,
            generic: false,
            flatten_bbones: false,
        },
        Case {
            blend: "mixamo_scaled",
            armature: "Armature",
            mesh: "Body",
            mute_constraints: false,
            linear: true,
            generic: false,
            flatten_bbones: false,
        },
        // Rigify DEF bones are B-bones (10 segments): Blender bends them, we do not.
        Case {
            blend: "rigify",
            armature: "rig",
            mesh: "Body",
            mute_constraints: true,
            linear: false,
            generic: true,
            flatten_bbones: false,
        },
        Case {
            blend: "rigify",
            armature: "rig",
            mesh: "Body",
            mute_constraints: true,
            linear: true,
            generic: true,
            flatten_bbones: true,
        },
        Case {
            blend: "film_smooth",
            armature: "Armature",
            mesh: "Body",
            mute_constraints: false,
            linear: true,
            generic: false,
            flatten_bbones: false,
        },
        Case {
            blend: "film_dq",
            armature: "Armature",
            mesh: "Body",
            mute_constraints: false,
            linear: false,
            generic: false,
            flatten_bbones: false,
        },
    ];
    let mut fails = Vec::new();
    for c in &cases {
        let (st, notes) = run_case(c);
        let rel = |mm: f64| mm * 1.7 / st.height;
        eprintln!(
            "SKIN {}: H {:.3} m | max err FK {:.5} mm ({:.5} mm @1.7m) | samples {:.5} mm | normals vs Blender max {:.3} / p99 {:.3} / mean {:.4} deg | {}",
            c.blend,
            st.height,
            st.max_fk_mm,
            rel(st.max_fk_mm),
            st.max_samples_mm,
            st.max_normal_deg,
            st.p99_normal_deg,
            st.mean_normal_deg,
            match (c.linear, c.flatten_bbones) {
                (true, true) => "linear (B-bones flattened in Blender)",
                (true, false) => "linear",
                (false, _) => "Blender is not straight-bone LBS here (see note): reported, not gated",
            }
        );
        if c.linear && (rel(st.max_fk_mm) > GATE_MM || rel(st.max_samples_mm) > GATE_MM) {
            fails.push(format!(
                "{}: {:.5} / {:.5} mm",
                c.blend,
                rel(st.max_fk_mm),
                rel(st.max_samples_mm)
            ));
        }
        if !c.linear {
            // Dual quaternion / B-bones differ from straight-bone linear blending: the error
            // must be visible and the binding must say why.
            assert!(
                st.max_fk_mm > GATE_MM,
                "{}: should differ from straight LBS",
                c.blend
            );
            assert!(
                notes.iter().any(|n| n.starts_with("SKIN_DUAL_QUATERNION")
                    || n.starts_with("SKIN_BBONES_AS_STRAIGHT")),
                "{}: missing note, got {notes:?}",
                c.blend
            );
        }
    }
    assert!(fails.is_empty(), "skinning gate failed: {fails:?}");
}

#[test]
fn skinning_and_raster_timing_240k() {
    if skip("skinning_and_raster_timing_240k") {
        return;
    }
    let (dir, mut w) = open("skin", "skin_big", "film_big");
    let scene = pull(
        &mut w,
        &dir,
        "pull",
        json!({"frames": "current", "objects": "none"}),
    );
    w.shutdown().expect("shutdown");
    let rig = scene.rig("Armature").expect("rig");
    let skin = &scene.skinned[0];
    let ch = character(&scene, "Armature");
    let poses = test_poses(&ch, 3);
    let skinner = Skinner::new(skin, rig).expect("bind");
    let t0 = Instant::now();
    let n = 10;
    for k in 0..n {
        let rp = RigPose::from_frame(rig, &ch, &poses[k % poses.len()]).expect("pose");
        let s = skinner.skin(&rp).expect("skin");
        assert_eq!(s.positions.len(), skin.rest_positions.len());
    }
    let per = t0.elapsed().as_secs_f64() / n as f64;
    let build = if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    };
    eprintln!(
        "TIMING skin {} tris / {} verts: {:.2} ms per frame (positions + normals; {build} build)",
        skin.tris.len(),
        skin.rest_positions.len(),
        per * 1000.0,
    );
    // Whole snapshot (skin + shading split + normals) and the ID raster at 1920x1080.
    let builder = FrameBuilder::new(&scene, Options::default()).expect("builder");
    let mut cam = FilmCamera::look_at(
        V3::new(2.5, -3.0, 1.4),
        V3::new(0.3, -0.2, 0.9),
        [1920, 1080],
    );
    cam.clip = [0.1, 100.0];
    let (mut t_frame, mut t_raster) = (0.0, 0.0);
    let mut covered = 0;
    for k in 0..n {
        let t = Instant::now();
        let fs = builder
            .frame(FrameInputs {
                frame: 1,
                object_poses: None,
                characters: &[(&ch, &poses[k % poses.len()])],
                camera: CameraChoice::Explicit(cam.clone()),
            })
            .expect("frame");
        t_frame += t.elapsed().as_secs_f64();
        let t = Instant::now();
        let img = rasterize(&fs);
        t_raster += t.elapsed().as_secs_f64();
        covered = covered.max(img.ids.iter().filter(|&&v| v != 0).count());
    }
    eprintln!(
        "TIMING FrameBuilder::frame {} tris: {:.2} ms; raster 1920x1080: {:.2} ms per frame ({covered} px covered; {build} build)",
        builder_tris(&scene),
        t_frame * 1000.0 / n as f64,
        t_raster * 1000.0 / n as f64,
    );
    assert!(covered > 10_000);
}

fn builder_tris(scene: &forma_world::bridge::load::LoadedScene) -> usize {
    scene.skinned.iter().map(|s| s.tris.len()).sum::<usize>()
        + scene
            .objects
            .iter()
            .map(|o| o.mesh.tris.len())
            .sum::<usize>()
}
