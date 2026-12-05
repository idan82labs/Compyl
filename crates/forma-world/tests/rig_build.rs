//! Track H: building a Character from a rig dump.

use std::collections::BTreeMap;

use forma_world::mannequin::mannequin;
use forma_world::math::{Pose, Quat, V3};
use forma_world::rig::fixtures::{self, Fixture, Spec, Style};
use forma_world::rig::{build_character, map_roles, BuildOptions, Overrides, BMI_DEFAULT};
use forma_world::skeleton::{Character, ContactKind, Role};

fn character(f: &Fixture, opts: &BuildOptions) -> Character {
    let r = map_roles(&f.dump, &Overrides::default());
    assert!(r.ok_for_push, "{:?}", r.blockers);
    build_character(&f.dump, &r, opts).expect("build")
}

/// Rest FK through `root_rest` reproduces every mapped bone's rest frame in the world.
pub fn assert_fk_reproduces(name: &str, f: &Fixture, c: &Character) {
    let sk = &c.skeleton;
    let w = sk.fk(&sk.rest_frame(c.root_rest));
    let bones: BTreeMap<&str, _> = f.dump.bones.iter().map(|b| (b.name.as_str(), b)).collect();
    let wa = f.dump.world_from_armature;
    for (j, joint) in sk.joints.iter().enumerate() {
        let b = bones[joint.name.as_str()];
        let want = wa.transform_point(b.head);
        let err = (w[j].translation - want).length();
        assert!(err < 1e-9, "{name}: {} head off by {err:e}", joint.name);
        let q = (wa * b.rest).rotation;
        let qe = 1.0 - q.dot(w[j].rotation).abs();
        assert!(qe < 1e-12, "{name}: {} rotation off by {qe:e}", joint.name);
        assert!(joint.parent.is_none_or(|p| p < j));
    }
}

/// Contacts lie on the sole plane (armature space, along the rig's up).
fn assert_soles_on_ground(name: &str, c: &Character, sole: f64) {
    let sk = &c.skeleton;
    let w = sk.fk(&sk.rest_frame(Pose::IDENTITY));
    let up = V3::Z;
    let pts = sk.contact_positions(&w);
    // CONTRACT CHANGE (loco): heel, ball and toe lines each carry a medial and a lateral
    // point (6 per foot) instead of one heel and one toe point (4 per foot).
    assert_eq!(pts.len(), 12, "{name}");
    for p in pts {
        assert!((p.dot(up) - sole).abs() < 1e-9, "{name}: contact {p:?}");
    }
}

#[test]
fn every_style_reproduces_rest_and_stands_on_the_ground() {
    let mut cases: Vec<(&str, Spec)> = vec![
        ("mixamo", fixtures::mixamo().spec),
        ("rigify", fixtures::rigify().spec),
        ("ue5", fixtures::unreal().spec),
        ("vrm", fixtures::vrm().spec),
        ("generic", fixtures::generic().spec),
    ];
    let mut s = Spec::new(Style::RigifyGenerated);
    s.roll = true;
    s.seed = 99;
    s.world_from_armature = Pose::from_parts(
        V3::new(-4.0, 1.5, 2.0),
        Quat::from_axis_angle(V3::new(0.3, -0.5, 0.8).normalize(), 2.3),
    );
    cases.push(("rigify roll + transformed armature", s));
    let mut s = Spec::new(Style::Unreal { ue5: false });
    s.roll = true;
    s.a_pose_deg = 50.0;
    s.yaw = 0.7;
    cases.push(("ue4 roll + yaw + A-pose", s));
    for (name, spec) in cases {
        let f = fixtures::build(&spec);
        let c = character(&f, &BuildOptions::default());
        assert_fk_reproduces(name, &f, &c);
        assert_soles_on_ground(name, &c, 0.0);
        assert!(
            (c.height - spec.height).abs() < 1e-9,
            "{name}: height {}",
            c.height
        );
        assert!(
            (c.leg_length - spec.hip_frac * spec.height).abs() < 1e-9,
            "{name}: leg {}",
            c.leg_length
        );
        let fwd = Quat::from_rotation_z(spec.yaw) * V3::NEG_Y;
        assert!((c.forward - fwd).length() < 1e-9, "{name}");
        assert!(c.notes.iter().any(|n| n == "SOLE_DEFAULT"), "{name}");
        assert!(c.notes.iter().any(|n| n == "MASS_EST"), "{name}");
        // Default mass: BMI-22 rule, labelled estimated.
        let m = BMI_DEFAULT * c.height * c.height;
        assert!((c.skeleton.total_mass() - m).abs() < 1e-9, "{name}");
        assert_eq!(c.mass_how.tag(), "estimated");
    }
}

#[test]
fn folded_bones_stay_at_rest() {
    // Rigify DEF thigh/shin/arm segments and UE twist bones are not joints.
    let f = fixtures::rigify();
    let c = character(&f, &BuildOptions::default());
    let names: Vec<&str> = c.skeleton.joints.iter().map(|j| j.name.as_str()).collect();
    assert!(!names.contains(&"DEF-thigh.L.001"));
    assert!(names.contains(&"DEF-shin.L"));
    assert!(c.notes.iter().any(|n| n.starts_with("FOLDED:")));
    assert!(c.notes.iter().any(|n| n == "PROXY_BAKE_REQUIRED"));
    assert_eq!(c.skeleton.joints.len(), 22);
}

/// Blender-style pose evaluation over the *whole* dump hierarchy (default flags):
/// `P_b = P_parent · R_parent⁻¹ · R_b · B_b`, with `B_b = T(loc)·R(rot)` for mapped bones
/// and identity for every other bone.
fn blender_pose(f: &Fixture, basis: &BTreeMap<String, Pose>) -> BTreeMap<String, Pose> {
    let mut out: BTreeMap<String, Pose> = BTreeMap::new();
    let mut remaining: Vec<usize> = (0..f.dump.bones.len()).collect();
    while !remaining.is_empty() {
        remaining.retain(|&i| {
            let b = &f.dump.bones[i];
            let parent = match &b.parent {
                Some(p) => match out.get(p) {
                    Some(pp) => Some((
                        *pp,
                        f.dump.bones.iter().find(|x| &x.name == p).map(|x| x.rest),
                    )),
                    None => return true,
                },
                None => None,
            };
            let bb = basis.get(&b.name).copied().unwrap_or(Pose::IDENTITY);
            let p = match parent {
                Some((pp, Some(rp))) => pp * rp.inverse() * b.rest * bb,
                _ => b.rest * bb,
            };
            out.insert(b.name.clone(), p);
            false
        });
    }
    out
}

#[test]
fn pose_rotation_is_the_user_bones_own_basis() {
    let mut spec = Spec::new(Style::Unreal { ue5: true });
    spec.roll = true;
    spec.seed = 5;
    spec.a_pose_deg = 30.0;
    let f = fixtures::build(&spec);
    let c = character(&f, &BuildOptions::default());
    let sk = &c.skeleton;
    let mut frame = sk.rest_frame(Pose::IDENTITY);
    let mut basis = BTreeMap::new();
    for (j, joint) in sk.joints.iter().enumerate() {
        let q = Quat::from_axis_angle(
            V3::new((j as f64).sin(), 1.0, (j as f64 * 0.7).cos()).normalize(),
            0.3 + 0.05 * j as f64,
        );
        let loc = if joint.role == Some(Role::Hips) {
            V3::new(0.1, -0.2, 0.05)
        } else {
            V3::ZERO
        };
        frame.rot[j] = q;
        frame.loc[j] = loc;
        basis.insert(joint.name.clone(), Pose::from_parts(loc, q));
    }
    let w = sk.fk(&frame);
    let p = blender_pose(&f, &basis);
    for (j, joint) in sk.joints.iter().enumerate() {
        let want = p[&joint.name];
        assert!(
            (w[j].translation - want.translation).length() < 1e-9,
            "{}",
            joint.name
        );
        assert!(
            1.0 - w[j].rotation.dot(want.rotation).abs() < 1e-12,
            "{}",
            joint.name
        );
    }
}

#[test]
fn mixamo_build_agrees_with_the_mannequin() {
    let f = fixtures::mixamo();
    let c = character(
        &f,
        &BuildOptions {
            mass: Some(70.0),
            ..Default::default()
        },
    );
    let m = mannequin("m", 1.75, 70.0, Pose::IDENTITY);
    assert!(
        (c.height - m.height).abs() < 1e-9,
        "{} vs {}",
        c.height,
        m.height
    );
    assert!((c.leg_length - m.leg_length).abs() < 1e-9);
    assert!((c.skeleton.total_mass() - 70.0).abs() < 1e-9);
    assert!((c.forward - m.forward).length() < 1e-12);
    assert!(!c.notes.iter().any(|n| n == "MASS_EST"));
    // Same anthropometric split ⇒ the standing centre of mass is close to the mannequin's.
    let wc = c.skeleton.fk(&c.skeleton.rest_frame(Pose::IDENTITY));
    let wm = m.skeleton.fk(&m.skeleton.rest_frame(Pose::IDENTITY));
    let (cc, cm) = (c.skeleton.com(&wc), m.skeleton.com(&wm));
    assert!((cc - cm).length() < 0.02, "{cc:?} vs {cm:?}");
    // Contact layout matches the mannequin's: heel, two balls, toe per foot.
    let kinds: Vec<ContactKind> = c.skeleton.contacts.iter().map(|p| p.kind).collect();
    let mk: Vec<ContactKind> = m.skeleton.contacts.iter().map(|p| p.kind).collect();
    assert_eq!(kinds, mk);
    let pc = c.skeleton.contact_positions(&wc);
    let pm = m.skeleton.contact_positions(&wm);
    for (a, b) in pc.iter().zip(&pm) {
        assert!((*a - *b).length() < 0.02, "{a:?} vs {b:?}");
    }
}

#[test]
fn sole_points_and_skin_volumes_are_used() {
    let mut spec = Spec::new(Style::Mixamo {
        prefix: "mixamorig:",
    });
    spec.soles = true;
    spec.skin = true;
    spec.roll = true;
    let f = fixtures::build(&spec);
    let c = character(
        &f,
        &BuildOptions {
            mass: Some(67.0),
            ..Default::default()
        },
    );
    assert!(
        !c.notes.iter().any(|n| n == "SOLE_DEFAULT"),
        "{:?}",
        c.notes
    );
    assert!(
        !c.notes.iter().any(|n| n == "RADIUS_DEFAULT"),
        "{:?}",
        c.notes
    );
    assert!(
        c.notes.iter().any(|n| n.starts_with("MASS_SKIN_BLEND")),
        "{:?}",
        c.notes
    );
    assert!((c.skeleton.total_mass() - 67.0).abs() < 1e-9);
    assert_soles_on_ground("mesh soles", &c, 0.0);
    assert_fk_reproduces("mesh soles", &f, &c);
    // Heel behind the ankle, toe ahead of the balls, along the facing direction.
    let sk = &c.skeleton;
    let w = sk.fk(&sk.rest_frame(Pose::IDENTITY));
    let p = sk.contact_positions(&w);
    let fwd = c.forward;
    // CONTRACT CHANGE (loco): each line carries medial/lateral points; checked by kind.
    let n = p.len() / 2;
    for foot in 0..2 {
        let of = |k: ContactKind| -> Vec<(usize, V3)> {
            (foot * n..(foot + 1) * n)
                .filter(|&i| sk.contacts[i].kind == k)
                .map(|i| (i, p[i]))
                .collect()
        };
        let (heels, balls, toes) = (
            of(ContactKind::Heel),
            of(ContactKind::Ball),
            of(ContactKind::Toe),
        );
        let x = |v: &V3| v.dot(fwd);
        let heel_max = heels.iter().map(|q| x(&q.1)).fold(f64::MIN, f64::max);
        let heel_min = heels.iter().map(|q| x(&q.1)).fold(f64::MAX, f64::min);
        let ball_min = balls.iter().map(|q| x(&q.1)).fold(f64::MAX, f64::min);
        let ball_max = balls.iter().map(|q| x(&q.1)).fold(f64::MIN, f64::max);
        let toe_min = toes.iter().map(|q| x(&q.1)).fold(f64::MAX, f64::min);
        let toe_max = toes.iter().map(|q| x(&q.1)).fold(f64::MIN, f64::max);
        assert!(
            heel_max < ball_min && ball_max < toe_min,
            "{heels:?} {balls:?} {toes:?}"
        );
        assert_eq!(balls.len(), 2);
        assert!((balls[0].1 - balls[1].1).length() > 0.01);
        assert!((heel_min - (-0.040 * 1.75)).abs() < 1e-9, "heel {heels:?}");
        assert!((toe_max - 0.112 * 1.75).abs() < 1e-9, "toe {toes:?}");
        // Toe contacts live on the toes joint.
        let tj = sk
            .joint(if foot == 0 {
                Role::LeftToes
            } else {
                Role::RightToes
            })
            .expect("toes");
        assert!(toes.iter().all(|&(i, _)| sk.contacts[i].joint == tj));
    }
}

#[test]
fn implausible_skin_volume_is_rejected_not_used() {
    let mut spec = Spec::new(Style::Mixamo { prefix: "" });
    spec.skin = true;
    let f = fixtures::build(&spec);
    // Volumes sized for ~67 kg; declaring 120 kg implies 1780 kg/m³.
    let c = character(
        &f,
        &BuildOptions {
            mass: Some(120.0),
            ..Default::default()
        },
    );
    assert!(
        c.notes
            .iter()
            .any(|n| n.starts_with("SKIN_VOLUME_REJECTED")),
        "{:?}",
        c.notes
    );
    assert!((c.skeleton.total_mass() - 120.0).abs() < 1e-9);
}

#[test]
fn stylized_big_head_shifts_mass_with_skin_volume() {
    let mut spec = Spec::new(Style::Vrm);
    spec.skin = true;
    let mut f = fixtures::build(&spec);
    let head = f.truth[&Role::Head].clone();
    let base = character(&f, &BuildOptions::default());
    for b in &mut f.dump.bones {
        if b.name == head {
            b.skin_volume = b.skin_volume.map(|v| v * 1.8);
        }
    }
    let c = character(&f, &BuildOptions::default());
    let hj = c.skeleton.joint(Role::Head).expect("head");
    assert!(c.skeleton.joints[hj].mass > base.skeleton.joints[hj].mass * 1.2);
    assert!((c.skeleton.total_mass() - base.skeleton.total_mass()).abs() < 1e-9);
}

#[test]
fn missing_toes_use_defaults_and_say_so() {
    let mut f = fixtures::generic();
    let toes: Vec<String> = [Role::LeftToes, Role::RightToes]
        .iter()
        .map(|r| f.truth[r].clone())
        .collect();
    f.dump.bones.retain(|b| !toes.contains(&b.name));
    f.truth.remove(&Role::LeftToes);
    f.truth.remove(&Role::RightToes);
    let c = character(&f, &BuildOptions::default());
    assert!(c.notes.iter().any(|n| n == "NO_TOES"));
    assert!(c.skeleton.joint(Role::LeftToes).is_none());
    // The foot tail sits on the floor, so the sole plane is still z = 0.
    assert_soles_on_ground("no toes", &c, 0.0);
}

#[test]
fn ambiguous_and_refused_rigs_do_not_build_silently() {
    let f = fixtures::ambiguous();
    let r = map_roles(&f.dump, &Overrides::default());
    let e = build_character(&f.dump, &r, &BuildOptions::default())
        .expect_err("ambiguous must not build")
        .to_string();
    assert!(e.contains("LeftUpperLeg"), "{e}");
    let c = build_character(
        &f.dump,
        &r,
        &BuildOptions {
            accept_ambiguous: true,
            ..Default::default()
        },
    )
    .expect("explicit opt-in");
    assert!(c.notes.iter().any(|n| n.starts_with("ROLE_GUESSED")));

    let q = fixtures::quadruped();
    let r = map_roles(&q.dump, &Overrides::default());
    assert!(build_character(&q.dump, &r, &BuildOptions::default()).is_err());
}
