//! Figures created by the engine (`forma-figure`) as world characters, through the same rig
//! path an imported armature takes: figure → [`RigDump`] → [`map_roles`] →
//! [`build_character`]. Nothing is mapped by hand: roles the mapper resolves must agree with
//! the skeleton's construction table, and roles it leaves ambiguous (today: the upper arms,
//! because MakeHuman's `shoulder01` deltoid bone sits between clavicle and upper arm) are
//! settled from that table through the mapper's override input.

pub mod creature;
pub mod surface;

use forma_figure::figure::{Figure, Prep};
use forma_figure::math as fm;
use forma_figure::FigureSpec;

use crate::math::{Pose, Quat, V3};
use crate::rig::{build_character, map_roles, BuildOptions, Overrides, RoleReport};
use crate::skeleton::{Character, RigBone, RigDump, Role};
use crate::{Result, WorldError};

fn v3(p: fm::V3) -> V3 {
    V3::new(p.x, p.y, p.z)
}

fn quat(q: fm::Quat) -> Quat {
    Quat::from_xyzw(q.x, q.y, q.z, q.w).normalize()
}

/// Rig dump of a figure: every bone with its rest frame, deform flag, the skin volume and
/// capsule radius of the skin each bone dominates, and the lowest skin points per foot bone.
pub fn rig_dump(fig: &Figure, name: &str, world_from_armature: Pose) -> RigDump {
    let sk = &fig.skeleton;
    let n = sk.bones.len();
    // Dominant bone per vertex.
    let dom: Vec<usize> = (0..fig.positions.len())
        .map(|v| fig.weights.of(v).next().map(|(b, _)| b).unwrap_or(0))
        .collect();
    let mut radius_sum = vec![0.0f64; n];
    let mut count = vec![0usize; n];
    for (v, &b) in dom.iter().enumerate() {
        let bone = &sk.bones[b];
        let axis = (bone.tail - bone.head).normalize_or(fm::V3::Z);
        let d = fig.positions[v] - bone.head;
        let radial = (d - axis * d.dot(axis)).length();
        radius_sum[b] += radial;
        count[b] += 1;
    }
    // Sole band per side: every skin vertex within 8 mm of that side's lowest point, named by
    // its dominant bone when that is a foot or toe bone, else by the foot bone (heel skin can
    // be dominated by the shank).
    let mut sole_points = Vec::new();
    for side in ["L", "R"] {
        let sign = if side == "L" { 1.0 } else { -1.0 };
        let on_side: Vec<usize> = (0..fig.positions.len())
            .filter(|&v| fig.positions[v].x * sign > 0.0)
            .collect();
        let zmin = on_side
            .iter()
            .map(|&v| fig.positions[v].z)
            .fold(f64::INFINITY, f64::min);
        for &v in &on_side {
            let p = fig.positions[v];
            if p.z > zmin + 0.008 {
                continue;
            }
            let bname = &sk.bones[dom[v]].name;
            let base = bname.trim_end_matches(".L").trim_end_matches(".R");
            let name = if bname.ends_with(&format!(".{side}"))
                && (base == "foot" || base.starts_with("toe"))
            {
                bname.clone()
            } else {
                format!("foot.{side}")
            };
            sole_points.push((name, v3(p)));
        }
    }
    let bones = sk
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
            skin_volume: None,
            skin_radius: (count[i] > 0).then(|| radius_sum[i] / count[i] as f64),
        })
        .collect();
    RigDump {
        object: name.to_string(),
        world_from_armature,
        bones,
        sole_points,
        family_hint: Some("MAKEHUMAN".into()),
    }
}

/// Roles of the figure skeleton, known by construction (the default MakeHuman skeleton).
pub const CONSTRUCTION_ROLES: [(Role, &str); 20] = [
    (Role::Hips, "root"),
    (Role::Spine, "spine05"),
    (Role::Neck, "neck01"),
    (Role::Head, "head"),
    (Role::LeftShoulder, "clavicle.L"),
    (Role::LeftUpperArm, "upperarm01.L"),
    (Role::LeftLowerArm, "lowerarm01.L"),
    (Role::LeftHand, "wrist.L"),
    (Role::RightShoulder, "clavicle.R"),
    (Role::RightUpperArm, "upperarm01.R"),
    (Role::RightLowerArm, "lowerarm01.R"),
    (Role::RightHand, "wrist.R"),
    (Role::LeftUpperLeg, "upperleg01.L"),
    (Role::LeftLowerLeg, "lowerleg01.L"),
    (Role::LeftFoot, "foot.L"),
    (Role::LeftToes, "toe1-1.L"),
    (Role::RightUpperLeg, "upperleg01.R"),
    (Role::RightLowerLeg, "lowerleg01.R"),
    (Role::RightFoot, "foot.R"),
    (Role::RightToes, "toe1-1.R"),
];

/// A figure as a world character, with the role report that mapped it.
pub struct FigureCharacter {
    pub figure: Figure,
    pub character: Character,
    pub roles: RoleReport,
    /// Roles the mapper left ambiguous and the construction table settled (no human step).
    pub settled: Vec<Role>,
}

/// Build the engine character of a figure placed at `world_from_armature`. The total mass is
/// the figure's measured mass (volume × segment densities); the split over segments is the
/// same table the imported-rig path uses.
pub fn character(fig: Figure, name: &str, world_from_armature: Pose) -> Result<FigureCharacter> {
    let dump = rig_dump(&fig, name, world_from_armature);
    let first = map_roles(&dump, &Overrides::default());
    if let Some(r) = &first.refusal {
        return Err(WorldError::Invalid(format!(
            "figure rig refused by the role mapper: {r}"
        )));
    }
    // Every role the mapper resolved by itself must agree with the construction table.
    for (role, bone) in CONSTRUCTION_ROLES {
        if let Some(m) = first.get(role) {
            if m.bone != bone {
                return Err(WorldError::Invalid(format!(
                    "role mapper put {role:?} on {} but the figure skeleton has it on {bone}",
                    m.bone
                )));
            }
        }
    }
    // Ambiguous roles are settled from the construction table, through the mapper's own
    // override input (overrides always win), and the mapping is redone.
    let mut ov = Overrides::default();
    let mut settled = Vec::new();
    for a in &first.ambiguous {
        if let Some((_, bone)) = CONSTRUCTION_ROLES.iter().find(|(r, _)| *r == a.role) {
            ov.roles.insert(a.role, (*bone).to_string());
            settled.push(a.role);
        }
    }
    let roles = if settled.is_empty() {
        first
    } else {
        map_roles(&dump, &ov)
    };
    if !roles.ok_for_push {
        return Err(WorldError::Invalid(format!(
            "figure rig not accepted by the role mapper: {:?} {:?}",
            roles.blockers, roles.refusal
        )));
    }
    let opts = BuildOptions {
        mass: Some(fig.anthro.mass),
        accept_ambiguous: false,
    };
    let mut ch = build_character(&dump, &roles, &opts)?;
    ch.notes.push(format!("FIGURE:{}", fig.spec.statement()));
    if !settled.is_empty() {
        ch.notes
            .push(format!("ROLES_FROM_CONSTRUCTION:{settled:?}"));
    }
    Ok(FigureCharacter {
        figure: fig,
        character: ch,
        roles,
        settled,
    })
}

/// Parse a statement, build the figure and its character.
pub fn make(
    prep: &Prep,
    name: &str,
    statement: &str,
    world_from_armature: Pose,
) -> Result<FigureCharacter> {
    let spec = FigureSpec::parse(statement).map_err(|e| WorldError::Invalid(e.to_string()))?;
    let fig = forma_figure::build(prep, &spec).map_err(|e| WorldError::Invalid(e.to_string()))?;
    character(fig, name, world_from_armature)
}

/// Load the figure assets (see `bench/world/figures/fetch_assets.sh`).
pub fn prep() -> Result<Prep> {
    Prep::load_default().map_err(|e| WorldError::NotFound(e.to_string()))
}
