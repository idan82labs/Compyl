//! Track H: clip ⇄ pose-bone keys.

use forma_world::math::{Pose, Quat, V3};
use forma_world::rig::fixtures::{self, Spec, Style};
use forma_world::rig::{
    build_character, from_bone_keys, key_coverage, map_roles, to_bone_keys, BuildOptions, Overrides,
};
use forma_world::skeleton::{Character, MotionClip, PoseFrame, Role};

fn hero() -> Character {
    let mut s = Spec::new(Style::RigifyGenerated);
    s.roll = true;
    s.seed = 3;
    let f = fixtures::build(&s);
    let r = map_roles(&f.dump, &Overrides::default());
    build_character(&f.dump, &r, &BuildOptions::default()).expect("build")
}

/// The forearm spins three full turns; everything else wobbles.
fn spinning_clip(c: &Character, frames: usize) -> MotionClip {
    let n = c.skeleton.joints.len();
    let spin = c.skeleton.joint(Role::LeftLowerArm).expect("forearm");
    let hips = c.skeleton.joint(Role::Hips).expect("hips");
    let frames = (0..frames)
        .map(|f| {
            let t = f as f64 / 24.0;
            let mut rot: Vec<Quat> = (0..n)
                .map(|j| {
                    Quat::from_axis_angle(
                        V3::new(1.0, 0.2 * j as f64, 0.5).normalize(),
                        0.4 * (t + j as f64).sin(),
                    )
                })
                .collect();
            rot[spin] = Quat::from_rotation_y(3.0 * std::f64::consts::TAU * f as f64 / 95.0);
            // Deliberately feed sign flips: the raw clip is not sign-continuous.
            if f % 3 == 1 {
                rot[spin] = -rot[spin];
            }
            let mut loc = vec![V3::ZERO; n];
            loc[hips] = V3::new(0.0, -0.5 * t, 0.02 * (6.0 * t).sin());
            PoseFrame {
                root: Pose::from_translation(V3::new(t, 0.0, 0.0)),
                loc,
                rot,
            }
        })
        .collect();
    MotionClip {
        character: c.name.clone(),
        fps: 24.0,
        frame_start: 101,
        frames,
        contacts: vec![],
        phases: vec![],
        props: None,
        seed: 0,
    }
}

#[test]
fn keys_are_sign_continuous_on_a_spinning_joint() {
    let c = hero();
    let clip = spinning_clip(&c, 96);
    let keys = to_bone_keys(&c, &clip);
    assert_eq!(keys.bones.len(), c.skeleton.joints.len());
    assert_eq!(keys.frame_start, 101);
    for t in &keys.bones {
        assert_eq!(t.rotation.len(), 96);
        for w in t.rotation.windows(2) {
            assert!(w[0].dot(w[1]) >= 0.0, "{}: sign flip", t.bone);
        }
    }
    // Same rotations as the clip (up to sign), bone names are the user's.
    let spin = c.skeleton.joint(Role::LeftLowerArm).expect("forearm");
    let tr = keys.track(&c.skeleton.joints[spin].name).expect("track");
    assert_eq!(tr.bone, "DEF-forearm.L");
    for (q, f) in tr.rotation.iter().zip(&clip.frames) {
        assert!((q.dot(f.rot[spin]).abs() - 1.0).abs() < 1e-12);
    }
}

#[test]
fn keys_round_trip_exactly() {
    let c = hero();
    let clip = spinning_clip(&c, 96);
    let keys = to_bone_keys(&c, &clip);
    // keys → clip → keys is the identity.
    let back = to_bone_keys(&c, &from_bone_keys(&c, &keys).expect("pull"));
    assert_eq!(back.object.len(), keys.object.len());
    for (a, b) in keys.bones.iter().zip(&back.bones) {
        assert_eq!(a.bone, b.bone);
        for (qa, qb) in a.rotation.iter().zip(&b.rotation) {
            assert!((*qa - *qb).length() < 1e-12);
        }
        for (la, lb) in a.location.iter().zip(&b.location) {
            assert!((*la - *lb).length() < 1e-12);
        }
    }
    // clip → keys → clip reproduces every pose (rotation up to quaternion sign).
    let pulled = from_bone_keys(&c, &keys).expect("pull");
    assert_eq!(pulled.fps, clip.fps);
    assert_eq!(pulled.frame_start, clip.frame_start);
    let sk = &c.skeleton;
    for (a, b) in clip.frames.iter().zip(&pulled.frames) {
        let (wa, wb) = (sk.fk(a), sk.fk(b));
        for (pa, pb) in wa.iter().zip(&wb) {
            assert!((pa.translation - pb.translation).length() < 1e-12);
            assert!(1.0 - pa.rotation.dot(pb.rotation).abs() < 1e-12);
        }
    }
}

#[test]
fn pulled_actions_report_coverage_and_reject_ragged_tracks() {
    let c = hero();
    let mut keys = to_bone_keys(&c, &spinning_clip(&c, 10));
    let dropped = keys.bones.remove(0);
    keys.bones.push(forma_world::rig::BoneTrack {
        bone: "DEF-f_index.01.L".into(),
        rotation: vec![Quat::IDENTITY; 10],
        location: vec![V3::ZERO; 10],
    });
    let (missing, extra) = key_coverage(&c, &keys);
    assert_eq!(missing, vec![dropped.bone.clone()]);
    assert_eq!(extra, vec!["DEF-f_index.01.L".to_string()]);
    let clip = from_bone_keys(&c, &keys).expect("partial keys are fine");
    let j = c
        .skeleton
        .joints
        .iter()
        .position(|j| j.name == dropped.bone)
        .expect("joint");
    assert_eq!(clip.frames[3].rot[j], Quat::IDENTITY);
    keys.bones[0].rotation.pop();
    assert!(from_bone_keys(&c, &keys).is_err());
}
