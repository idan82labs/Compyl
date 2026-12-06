//! A non-human biped (`forma_figure::creature`) as a world character, through the same
//! imported-rig path as people: rig dump → role mapper (every role given by construction
//! through the mapper's override input) → `build_character` with the voxel mass.

use forma_figure::creature::Creature;

use super::{quat, v3};
use crate::math::Pose;
use crate::rig::{build_character, map_roles, BuildOptions, Overrides, RoleReport};
use crate::skeleton::{Character, RigBone, RigDump, Role};
use crate::{Result, WorldError};

fn role(name: &str) -> Option<Role> {
    Some(match name {
        "Hips" => Role::Hips,
        "Spine" => Role::Spine,
        "Chest" => Role::Chest,
        "Neck" => Role::Neck,
        "Head" => Role::Head,
        "LeftUpperArm" => Role::LeftUpperArm,
        "LeftLowerArm" => Role::LeftLowerArm,
        "LeftHand" => Role::LeftHand,
        "RightUpperArm" => Role::RightUpperArm,
        "RightLowerArm" => Role::RightLowerArm,
        "RightHand" => Role::RightHand,
        "LeftUpperLeg" => Role::LeftUpperLeg,
        "LeftLowerLeg" => Role::LeftLowerLeg,
        "LeftFoot" => Role::LeftFoot,
        "LeftToes" => Role::LeftToes,
        "RightUpperLeg" => Role::RightUpperLeg,
        "RightLowerLeg" => Role::RightLowerLeg,
        "RightFoot" => Role::RightFoot,
        "RightToes" => Role::RightToes,
        _ => return None,
    })
}

/// The creature's rig dump: bones, fitted radii, sole points (lowest skin per foot/toe bone).
pub fn rig_dump(c: &Creature, name: &str, world_from_armature: Pose) -> RigDump {
    let sk = &c.skeleton;
    let mut rs = vec![(0.0f64, 0usize); sk.bones.len()];
    for v in 0..c.positions.len() {
        if let Some((b, _)) = c.weights.of(v).max_by(|a, b| a.1.total_cmp(&b.1)) {
            let bone = &sk.bones[b];
            let ax = (bone.tail - bone.head).normalize_or(forma_figure::math::V3::Z);
            let d = c.positions[v] - bone.head;
            rs[b].0 += (d - ax * d.dot(ax)).length();
            rs[b].1 += 1;
        }
    }
    let zmin = c
        .positions
        .iter()
        .map(|p| p.z)
        .fold(f64::INFINITY, f64::min);
    let mut sole_points = Vec::new();
    for v in 0..c.positions.len() {
        if c.positions[v].z > zmin + 0.008 {
            continue;
        }
        if let Some((b, _)) = c.weights.of(v).max_by(|a, b| a.1.total_cmp(&b.1)) {
            let n = &sk.bones[b].name;
            if n.starts_with("foot.") || n.starts_with("toe.") {
                sole_points.push((n.clone(), v3(c.positions[v])));
            }
        }
    }
    RigDump {
        object: name.to_string(),
        world_from_armature,
        bones: sk
            .bones
            .iter()
            .enumerate()
            .map(|(i, b)| RigBone {
                name: b.name.clone(),
                parent: b.parent.map(|p| sk.bones[p].name.clone()),
                head: v3(b.head),
                tail: v3(b.tail),
                rest: Pose::from_parts(v3(b.rest.trans), quat(b.rest.rot)),
                use_deform: b.deform,
                has_constraints: false,
                skin_volume: Some(c.bone_mass[i] / 1000.0),
                skin_radius: (rs[i].1 > 0).then(|| rs[i].0 / rs[i].1 as f64),
            })
            .collect(),
        sole_points,
        family_hint: Some("FORMA_CREATURE".into()),
    }
}

/// The creature as a character; every role is given by construction.
pub fn character(
    c: &Creature,
    name: &str,
    world_from_armature: Pose,
) -> Result<(Character, RoleReport)> {
    let dump = rig_dump(c, name, world_from_armature);
    let mut ov = Overrides::default();
    for (r, b) in &c.roles {
        if let Some(role) = role(r) {
            ov.roles.insert(role, b.clone());
        }
    }
    let roles = map_roles(&dump, &ov);
    if !roles.ok_for_push {
        return Err(WorldError::Invalid(format!(
            "creature rig not accepted by the role mapper: {:?} {:?}",
            roles.blockers, roles.refusal
        )));
    }
    let mut ch = build_character(
        &dump,
        &roles,
        &BuildOptions {
            mass: Some(c.mass),
            accept_ambiguous: false,
        },
    )?;
    ch.notes.push("CREATURE:ratite".into());
    Ok((ch, roles))
}
