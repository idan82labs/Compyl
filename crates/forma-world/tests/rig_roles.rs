//! Track H: role mapping on synthetic rigs.

use std::collections::BTreeMap;

use forma_world::math::{Pose, Quat, V3};
use forma_world::rig::fixtures::{self, Spec, Style};
use forma_world::rig::{map_roles, Overrides, RigFamily, RoleReport};
use forma_world::skeleton::Role;

fn report(f: &fixtures::Fixture) -> RoleReport {
    map_roles(&f.dump, &Overrides::default())
}

/// Every required role mapped to the ground-truth bone with confidence >= 0.85.
fn assert_family(name: &str, f: &fixtures::Fixture, family: RigFamily) {
    let r = report(f);
    assert_eq!(r.family, family, "{name}: family");
    assert!(r.refusal.is_none(), "{name}: refused {:?}", r.refusal);
    for role in Role::REQUIRED {
        let m = r
            .get(role)
            .unwrap_or_else(|| panic!("{name}: {role:?} not mapped; {:?}", r.blockers));
        assert!(
            m.confidence >= 0.85,
            "{name}: {role:?} confidence {}",
            m.confidence
        );
        assert_eq!(Some(&m.bone), f.truth.get(&role), "{name}: {role:?}");
    }
    for (role, bone) in &f.truth {
        if let Some(m) = r.get(*role) {
            assert_eq!(&m.bone, bone, "{name}: optional {role:?}");
        }
    }
    assert!(r.ok_for_push, "{name}: blockers {:?}", r.blockers);
    assert!(r.confidence >= 0.85, "{name}: overall {}", r.confidence);
    assert!(r.unmapped.is_empty() && r.ambiguous.is_empty(), "{name}");
    assert!((r.up - V3::Z).length() < 1e-9, "{name}: up {:?}", r.up);
    assert!(
        (r.facing - V3::NEG_Y).length() < 1e-9,
        "{name}: facing {:?}",
        r.facing
    );
}

#[test]
fn named_families_map_every_required_role() {
    for prefix in ["mixamorig:", "mixamorig1:", ""] {
        let f = fixtures::build(&Spec::new(Style::Mixamo { prefix }));
        assert_family(&format!("mixamo '{prefix}'"), &f, RigFamily::Mixamo);
    }
    assert_family("mixamo", &fixtures::mixamo(), RigFamily::Mixamo);
    assert_family("rigify", &fixtures::rigify(), RigFamily::RigifyGenerated);
    assert_family("ue5", &fixtures::unreal(), RigFamily::Unreal5);
    let mut ue4 = Spec::new(Style::Unreal { ue5: false });
    ue4.a_pose_deg = 40.0;
    assert_family("ue4", &fixtures::build(&ue4), RigFamily::Unreal4);
    assert_family("vrm", &fixtures::vrm(), RigFamily::Vrm);
    for fam in [
        RigFamily::AutoRigPro,
        RigFamily::CharacterCreator,
        RigFamily::DazGenesis8,
        RigFamily::DazGenesis9,
        RigFamily::MakeHuman,
    ] {
        let f = fixtures::build(&Spec::new(Style::Named(fam)));
        assert_family(fam.code(), &f, fam);
    }
}

#[test]
fn rigify_metarig_names_are_detected_and_blocked() {
    let f = fixtures::build(&Spec::new(Style::Named(RigFamily::RigifyMetarig)));
    let r = report(&f);
    assert_eq!(r.family, RigFamily::RigifyMetarig);
    for role in Role::REQUIRED {
        assert_eq!(r.bone(role), f.truth.get(&role).map(String::as_str));
    }
    assert!(!r.ok_for_push);
    assert!(r.blockers.iter().any(|b| b.starts_with("RIGIFY_METARIG")));
}

#[test]
fn rigify_prefers_def_bones_and_needs_a_proxy_bake() {
    let f = fixtures::rigify();
    let r = report(&f);
    assert!(r.needs_proxy_bake);
    assert!(r.ok_for_push);
    // The dump also holds ORG/MCH/control bones at the same places.
    for prefix in ["ORG-", "MCH-"] {
        assert!(f.dump.bones.iter().any(|b| b.name.starts_with(prefix)));
    }
    assert!(f.dump.bones.iter().any(|b| b.name == "thigh_fk.L"));
    for m in &r.mapped {
        assert!(m.bone.starts_with("DEF-"), "{:?} -> {}", m.role, m.bone);
        assert!(!m.bone.contains(".00") || m.bone.starts_with("DEF-spine"));
    }
    assert!(!report(&fixtures::mixamo()).needs_proxy_bake);
}

#[test]
fn generic_names_are_recovered_by_topology_alone() {
    let f = fixtures::generic();
    let r = report(&f);
    assert_eq!(r.family, RigFamily::Generic);
    let correct = Role::REQUIRED
        .iter()
        .filter(|role| {
            r.bone(**role).is_some() && r.bone(**role) == f.truth.get(role).map(String::as_str)
        })
        .count();
    println!("generic: {correct}/15 required roles recovered");
    assert!(correct >= 13, "only {correct}/15");
    assert_no_side_swap("generic", &f, &r);
    // Topology-only confidence is capped below names-confirmed mappings.
    assert!(r.mapped.iter().all(|m| m.confidence <= 0.9 + 1e-12));
}

/// A mapped left role never points at a right-side bone and vice versa.
fn assert_no_side_swap(name: &str, f: &fixtures::Fixture, r: &RoleReport) {
    let truth_role: BTreeMap<&str, Role> = f.truth.iter().map(|(k, v)| (v.as_str(), *k)).collect();
    for m in &r.mapped {
        if let Some(t) = truth_role.get(m.bone.as_str()) {
            let side = |x: Role| {
                format!("{x:?}").starts_with("Left") as i8
                    - format!("{x:?}").starts_with("Right") as i8
            };
            assert!(
                side(*t) == side(m.role) || side(*t) == 0 && side(m.role) == 0,
                "{name}: {:?} mapped to {} which is {t:?}",
                m.role,
                m.bone
            );
        }
    }
}

#[test]
fn ambiguous_rig_is_not_pushed_until_confirmed() {
    let f = fixtures::ambiguous();
    let r = report(&f);
    assert!(!r.ambiguous.is_empty());
    assert!(!r.ok_for_push);
    assert!(r.get(Role::LeftUpperLeg).is_none(), "ambiguity hidden");
    let a = r
        .ambiguous
        .iter()
        .find(|a| a.role == Role::LeftUpperLeg)
        .expect("left thigh ambiguous");
    assert_eq!(a.reason, "EXTRA_LIMB");
    assert!(a.candidates.len() >= 2);
    assert!(r.blockers.iter().any(|b| b.contains("LeftUpperLeg")));
    assert!(r.notes.iter().any(|n| n.starts_with("EXTRA_LIMB")));

    // The user confirms the leg: overrides always win and clear the blockers.
    let mut ov = Overrides::default();
    for (role, bone) in [
        (Role::LeftUpperLeg, "mixamorig:LeftUpLeg"),
        (Role::LeftLowerLeg, "mixamorig:LeftLeg"),
        (Role::LeftFoot, "mixamorig:LeftFoot"),
        (Role::LeftToes, "mixamorig:LeftToeBase"),
    ] {
        ov.roles.insert(role, bone.to_string());
    }
    let r = map_roles(&f.dump, &ov);
    assert!(r.ok_for_push, "{:?}", r.blockers);
    assert_eq!(r.bone(Role::LeftFoot), Some("mixamorig:LeftFoot"));
    assert_eq!(
        r.get(Role::LeftFoot).map(|m| m.evidence.clone()),
        Some(vec!["override".to_string()])
    );
}

#[test]
fn quadruped_is_refused_with_a_reason() {
    let f = fixtures::quadruped();
    let r = report(&f);
    let why = r.refusal.clone().expect("refused");
    assert!(why.starts_with("NOT_HUMANOID"), "{why}");
    assert!(why.contains("4 leg-like chains"), "{why}");
    assert!(!r.ok_for_push);
    assert!(r.mapped.is_empty());
    // Overrides cannot turn a refused rig into a pushable one.
    let mut ov = Overrides::default();
    ov.roles.insert(Role::Hips, "spine".into());
    assert!(!map_roles(&f.dump, &ov).ok_for_push);
}

#[test]
fn overrides_win_and_unknown_bones_block() {
    let f = fixtures::mixamo();
    let mut ov = Overrides::default();
    ov.roles.insert(Role::Spine, "mixamorig:Spine1".into());
    let r = map_roles(&f.dump, &ov);
    assert_eq!(r.bone(Role::Spine), Some("mixamorig:Spine1"));
    // Spine1 was the chest: the displaced role becomes ambiguous, never silently shared.
    assert!(r.get(Role::Chest).is_none());
    assert!(r
        .ambiguous
        .iter()
        .any(|a| a.role == Role::Chest && a.reason == "DUPLICATE_BONE"));
    ov.roles.insert(Role::Head, "NoSuchBone".into());
    let r = map_roles(&f.dump, &ov);
    assert!(!r.ok_for_push);
    assert!(r
        .blockers
        .iter()
        .any(|b| b.starts_with("OVERRIDE_UNKNOWN_BONE")));
}

#[test]
fn swapped_side_names_are_never_mapped_swapped() {
    // Rename every Left* bone to Right* and vice versa: names now lie about the side.
    let mut f = fixtures::mixamo();
    let swap = |s: &str| {
        s.replace("Left", "\u{0}")
            .replace("Right", "Left")
            .replace('\u{0}', "Right")
    };
    for b in &mut f.dump.bones {
        b.name = swap(&b.name);
        b.parent = b.parent.as_deref().map(swap);
    }
    let truth: BTreeMap<Role, String> = f.truth.iter().map(|(r, n)| (*r, swap(n))).collect();
    f.truth = truth;
    let r = report(&f);
    assert!(!r.ok_for_push);
    assert_no_side_swap("swapped names", &f, &r);
    assert!(r.notes.iter().any(|n| n.starts_with("SIDE_CONFLICT")));
}

#[test]
fn variants_map_correctly() {
    let mut specs = Vec::new();
    let base = Style::Mixamo {
        prefix: "mixamorig:",
    };
    let mut s = Spec::new(base);
    s.a_pose_deg = 45.0;
    specs.push(("a-pose", s));
    let mut s = Spec::new(Style::Vrm);
    s.height = 1.1;
    s.hip_frac = 0.45;
    specs.push(("child", s));
    let mut s = Spec::new(Style::Generic);
    s.hip_frac = 0.62;
    specs.push(("long legs", s));
    let mut s = Spec::new(Style::RigifyGenerated);
    s.roll = true;
    s.seed = 7;
    specs.push(("roll", s));
    let mut s = Spec::new(Style::Unreal { ue5: true });
    s.world_from_armature = Pose::from_parts(V3::new(3.0, -2.0, 0.5), Quat::from_rotation_z(1.1));
    specs.push(("moved armature", s));
    let mut s = Spec::new(base);
    s.yaw = std::f64::consts::PI;
    specs.push(("faces +Y", s));
    // Y-up rig inside a +90° X-rotated object (glTF-style import).
    let mut s = Spec::new(Style::Generic);
    s.world_from_armature = Pose::from_rotation(Quat::from_rotation_x(std::f64::consts::FRAC_PI_2));
    specs.push(("object-rotated", s));
    for (name, spec) in specs {
        let f = fixtures::build(&spec);
        let r = report(&f);
        for role in Role::REQUIRED {
            assert_eq!(
                r.bone(role),
                f.truth.get(&role).map(String::as_str),
                "{name}: {role:?}; blockers {:?}",
                r.blockers
            );
        }
        assert!(r.ok_for_push, "{name}: {:?}", r.blockers);
        assert_no_side_swap(name, &f, &r);
        let yaw = Quat::from_rotation_z(spec.yaw);
        assert!(
            (r.facing - yaw * V3::NEG_Y).length() < 1e-9,
            "{name}: facing {:?}",
            r.facing
        );
    }
}

#[test]
fn family_hint_and_scores_are_reported() {
    let f = fixtures::unreal();
    let r = report(&f);
    assert!(r.family_scores.len() >= 10);
    assert!(r.notes.iter().any(|n| n.starts_with("FAMILY:UNREAL5")));
    for m in &r.mapped {
        assert!(!m.evidence.is_empty());
    }
    // Name evidence records whether the table entry is verified or from memory.
    let hips = r.get(Role::Hips).expect("hips");
    assert!(
        hips.evidence.iter().any(|e| e.contains("verified")),
        "{:?}",
        hips.evidence
    );
}

#[test]
fn mapping_is_deterministic() {
    let f = fixtures::random(42);
    let a = report(&f);
    let b = report(&f);
    assert_eq!(a.mapped, b.mapped);
    assert_eq!(a.ambiguous, b.ambiguous);
    assert_eq!(a.notes, b.notes);
}
