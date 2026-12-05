//! Bake package writer/reader: round trip, relocation, tamper detection, input checks.
//! Needs no Blender.

use std::collections::BTreeMap;
use std::path::PathBuf;

use forma_world::bridge::bake::{read_bake, write_bake, ArmatureKeys, BakePackage, ObjectTracks};
use forma_world::bridge::schema::{BakeEvent, BakeProvenance, LintSummary};
use forma_world::bridge::sha256::sha256_hex;
use forma_world::math::{Pose, Quat, V3};
use forma_world::skeleton::{Joint, MotionClip, PoseFrame, Skeleton};
use forma_world::types::{Finding, Provenance, Report, Severity, Trajectory};

fn tmp(name: &str) -> PathBuf {
    let d = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("bridge_bake")
        .join(name);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("create temp dir");
    d
}

fn sample_package() -> BakePackage {
    let bones = vec!["Hips".to_string(), "Spine".to_string(), "Head".to_string()];
    let frames: Vec<i32> = (5..17).collect();
    let rot = frames
        .iter()
        .map(|&f| {
            (0..bones.len())
                .map(|b| {
                    Quat::from_axis_angle(
                        V3::new(0.3, 1.0, -0.2).normalize(),
                        0.05 * f64::from(f) * (b as f64 + 1.0),
                    )
                })
                .collect()
        })
        .collect();
    let loc = frames
        .iter()
        .map(|&f| {
            (0..bones.len())
                .map(|b| {
                    if b == 0 {
                        V3::new(0.01 * f64::from(f), 0.0, 0.002)
                    } else {
                        V3::ZERO
                    }
                })
                .collect()
        })
        .collect();
    let root = frames
        .iter()
        .map(|&f| {
            Pose::from_parts(
                V3::new(0.1 * f64::from(f), -2.0, 0.0),
                Quat::from_rotation_z(0.1 * f64::from(f)),
            )
        })
        .collect();
    let objects = ObjectTracks {
        names: vec!["box".into(), "ball".into()],
        frames: frames.clone(),
        poses: frames
            .iter()
            .map(|&f| {
                vec![
                    Pose::from_parts(
                        V3::new(0.0, 0.0, 1.0 - 0.01 * f64::from(f)),
                        Quat::from_rotation_x(0.2 * f64::from(f)),
                    ),
                    Pose::from_parts(V3::new(1.0, 2.0, 3.0), Quat::IDENTITY),
                ]
            })
            .collect(),
    };
    BakePackage {
        fps: 24.0,
        armatures: vec![ArmatureKeys {
            object: "Armature".into(),
            take: "walk".into(),
            bones,
            frames,
            rot,
            loc,
            root: Some(root),
            rest_fingerprint: Some("0123456789abcdef".into()),
        }],
        objects: Some(objects),
        events: vec![BakeEvent {
            name: "impact".into(),
            frame: 9,
            subject: Some("box".into()),
        }],
        provenance: BakeProvenance {
            engine: "forma-world test".into(),
            seed: 42,
            lint: Some(LintSummary::from_report(&Report {
                findings: vec![Finding {
                    code: "M1_SKATE".into(),
                    severity: Severity::Warn,
                    subject: "LeftFoot".into(),
                    frames: Some((5, 7)),
                    value: 0.02,
                    limit: 0.01,
                    unit: "m",
                    message: "foot slides".into(),
                    fix: None,
                    how: Provenance::Exact,
                }],
            })),
        },
    }
}

fn assert_close(a: &BakePackage, b: &BakePackage) {
    assert_eq!(a.fps, b.fps);
    assert_eq!(a.events, b.events);
    assert_eq!(a.provenance, b.provenance);
    assert_eq!(a.armatures.len(), b.armatures.len());
    for (x, y) in a.armatures.iter().zip(&b.armatures) {
        assert_eq!(
            (&x.object, &x.take, &x.bones, &x.frames),
            (&y.object, &y.take, &y.bones, &y.frames)
        );
        assert_eq!(x.rest_fingerprint, y.rest_fingerprint);
        for (fx, fy) in x.rot.iter().zip(&y.rot) {
            for (qx, qy) in fx.iter().zip(fy) {
                assert!(qx.dot(*qy) > 1.0 - 1e-12, "{qx:?} {qy:?}");
            }
        }
        for (fx, fy) in x.loc.iter().zip(&y.loc) {
            for (vx, vy) in fx.iter().zip(fy) {
                assert!((*vx - *vy).length() < 1e-12);
            }
        }
        let (rx, ry) = (
            x.root.as_ref().expect("root"),
            y.root.as_ref().expect("root"),
        );
        for (px, py) in rx.iter().zip(ry) {
            assert!((px.translation - py.translation).length() < 1e-9);
            assert!(px.rotation.dot(py.rotation).abs() > 1.0 - 1e-12);
        }
    }
    let (ox, oy) = (
        a.objects.as_ref().expect("objects"),
        b.objects.as_ref().expect("objects"),
    );
    assert_eq!((&ox.names, &ox.frames), (&oy.names, &oy.frames));
    for (fx, fy) in ox.poses.iter().zip(&oy.poses) {
        for (px, py) in fx.iter().zip(fy) {
            assert!((px.translation - py.translation).length() < 1e-9);
            assert!(px.rotation.dot(py.rotation).abs() > 1.0 - 1e-12);
        }
    }
}

#[test]
fn write_read_round_trip_and_seal() {
    let d = tmp("round_trip");
    let pkg = sample_package();
    let info = write_bake(&d, &pkg).expect("write");
    let json = std::fs::read(d.join("bake.json")).expect("bake.json");
    assert_eq!(info.manifest_sha256, sha256_hex(&json));
    let bin = std::fs::read(d.join("keys.bin")).expect("keys.bin");
    assert_eq!(info.buffers[0].sha256, sha256_hex(&bin));
    let back = read_bake(&d).expect("read");
    assert_close(&pkg, &back);
    // Deterministic: the same package writes the same bytes.
    let d2 = tmp("round_trip_again");
    let info2 = write_bake(&d2, &pkg).expect("write again");
    assert_eq!(info.manifest_sha256, info2.manifest_sha256);
    // Lint summary carried.
    let lint = back.provenance.lint.expect("lint");
    assert_eq!(
        (lint.worst.as_str(), lint.warns, lint.fails),
        ("warn", 1, 0)
    );
}

#[test]
fn package_is_relocatable() {
    let d = tmp("reloc_src");
    write_bake(&d, &sample_package()).expect("write");
    let moved = tmp("reloc_dst").join("deeper").join("pkg");
    std::fs::create_dir_all(&moved).expect("mkdir");
    for f in ["bake.json", "keys.bin"] {
        std::fs::copy(d.join(f), moved.join(f)).expect("copy");
    }
    std::fs::remove_dir_all(&d).expect("remove source");
    let back = read_bake(&moved.join("bake.json")).expect("read moved package");
    assert_close(&sample_package(), &back);
}

#[test]
fn tampering_is_detected() {
    let d = tmp("tamper");
    write_bake(&d, &sample_package()).expect("write");
    let mut bin = std::fs::read(d.join("keys.bin")).expect("read");
    let i = bin.len() / 2;
    bin[i] ^= 1;
    std::fs::write(d.join("keys.bin"), &bin).expect("write");
    let e = read_bake(&d).expect_err("flipped byte must fail");
    assert!(e.to_string().contains("sha256"), "{e}");

    // A buffer name that escapes the package directory.
    let d = tmp("tamper_name");
    write_bake(&d, &sample_package()).expect("write");
    let text = std::fs::read_to_string(d.join("bake.json")).expect("read");
    let mut v: serde_json::Value = serde_json::from_str(&text).expect("json");
    v["buffers"][0]["name"] = serde_json::json!("../keys.bin");
    std::fs::write(d.join("bake.json"), v.to_string()).expect("write");
    assert!(read_bake(&d).is_err());

    // Out-of-bounds reference.
    let d = tmp("tamper_oob");
    write_bake(&d, &sample_package()).expect("write");
    let mut v: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(d.join("bake.json")).expect("read"))
            .expect("json");
    v["armatures"][0]["rotation"]["offset"] = serde_json::json!(1u64 << 40);
    std::fs::write(d.join("bake.json"), v.to_string()).expect("write");
    assert!(read_bake(&d).is_err());
}

#[test]
fn invalid_inputs_are_refused() {
    let mut p = sample_package();
    p.armatures[0].frames[3] = p.armatures[0].frames[2];
    assert!(write_bake(&tmp("bad_frames"), &p).is_err());

    let mut p = sample_package();
    p.armatures[0].rot[0][0] = Quat::from_xyzw(0.0, 0.0, 0.0, 2.0);
    assert!(write_bake(&tmp("bad_quat"), &p).is_err());

    let mut p = sample_package();
    p.armatures[0].bones[1] = "Hips".into();
    assert!(write_bake(&tmp("dup_bones"), &p).is_err());

    let mut p = sample_package();
    p.armatures[0].loc[2][1] = V3::new(f64::NAN, 0.0, 0.0);
    assert!(write_bake(&tmp("nan"), &p).is_err());

    let mut p = sample_package();
    if let Some(o) = p.objects.as_mut() {
        o.poses[1].pop();
    }
    assert!(write_bake(&tmp("ragged"), &p).is_err());
}

#[test]
fn from_clip_and_trajectory() {
    let joint = |name: &str, parent: Option<usize>| Joint {
        name: name.into(),
        role: None,
        parent,
        rest_local: Pose::from_translation(V3::new(0.0, 0.5, 0.0)),
        length: 0.5,
        mass: 1.0,
        com_local: V3::ZERO,
        radius: 0.05,
    };
    let sk = Skeleton {
        joints: vec![joint("root", None), joint("child", Some(0))],
        roles: BTreeMap::new(),
        contacts: Vec::new(),
    };
    let frames: Vec<PoseFrame> = (0..4)
        .map(|i| PoseFrame {
            root: Pose::from_translation(V3::new(f64::from(i), 0.0, 0.0)),
            loc: vec![V3::ZERO; 2],
            rot: vec![Quat::IDENTITY, Quat::from_rotation_x(0.1 * f64::from(i))],
        })
        .collect();
    let clip = MotionClip {
        character: "c".into(),
        fps: 30.0,
        frame_start: 11,
        frames,
        contacts: Vec::new(),
        phases: Vec::new(),
        props: None,
        seed: 7,
    };
    let k = ArmatureKeys::from_clip("Rig", "t", &sk, &clip, true, None).expect("from clip");
    assert_eq!(k.frames, vec![11, 12, 13, 14]);
    assert_eq!(k.bones, vec!["root", "child"]);
    assert_eq!(k.root.as_ref().map(Vec::len), Some(4));
    let no_root = ArmatureKeys::from_clip("Rig", "t", &sk, &clip, false, None).expect("from clip");
    assert!(no_root.root.is_none());

    let tr = Trajectory {
        fps: 30.0,
        names: vec!["a".into()],
        frames: vec![vec![Pose::IDENTITY]; 3],
        events: Vec::new(),
        how: None,
    };
    let o = ObjectTracks::from_trajectory(&tr, -1).expect("tracks");
    assert_eq!(o.frames, vec![-1, 0, 1]);
}
