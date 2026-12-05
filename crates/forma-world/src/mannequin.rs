//! Built-in humanoid used when no user rig is present, and as the common test character.
//!
//! Armature space: Z up, facing -Y, origin on the ground between the feet, left side at +X
//! (the Blender convention). Rest pose is a T-pose. Proportions follow Winter's segment
//! lengths; masses follow de Leva (1996).

use std::collections::BTreeMap;

use crate::math::{Pose, Quat, M3, V3};
use crate::skeleton::{Character, ContactKind, ContactPoint, Joint, Role, Skeleton};
use crate::types::Provenance;

/// Rest frame for a bone from head to tail: local +Y along the bone.
pub fn bone_frame(head: V3, tail: V3) -> Pose {
    let y = (tail - head).normalize_or(V3::Z);
    let reference = if y.dot(V3::Z).abs() < 0.99 {
        V3::Z
    } else {
        V3::NEG_Y
    };
    let x = y.cross(reference).normalize_or(V3::X);
    let z = x.cross(y);
    Pose::from_parts(head, Quat::from_mat3(&M3::from_cols(x, y, z)))
}

struct Spec {
    name: String,
    role: Role,
    parent: Option<usize>,
    head: V3,
    tail: V3,
    mass_frac: f64,
    com_frac: f64,
    radius: f64,
}

/// A 19-joint humanoid of the given standing height (m) and total mass (kg).
pub fn mannequin(name: &str, height: f64, mass: f64, root: Pose) -> Character {
    let h = height;
    let v = |x: f64, y: f64, z: f64| V3::new(x * h, y * h, z * h);
    let (hip_x, sho_x) = (0.085, 0.129);
    let (z_hip, z_knee, z_ankle) = (0.530, 0.285, 0.039);
    let z_sho = 0.818;
    let (ua, la, hand) = (0.186, 0.146, 0.108);
    let (y_heel, y_ball, y_toe) = (0.040, -0.075, -0.112);

    let mut specs: Vec<Spec> = vec![
        Spec {
            name: "Hips".into(),
            role: Role::Hips,
            parent: None,
            head: v(0.0, 0.0, z_hip),
            tail: v(0.0, 0.0, 0.60),
            mass_frac: 0.1117,
            com_frac: 0.5,
            radius: 0.075,
        },
        Spec {
            name: "Spine".into(),
            role: Role::Spine,
            parent: Some(0),
            head: v(0.0, 0.0, 0.60),
            tail: v(0.0, 0.0, 0.72),
            mass_frac: 0.1633,
            com_frac: 0.5,
            radius: 0.075,
        },
        Spec {
            name: "Chest".into(),
            role: Role::Chest,
            parent: Some(1),
            head: v(0.0, 0.0, 0.72),
            tail: v(0.0, 0.0, z_sho),
            mass_frac: 0.1596,
            com_frac: 0.5,
            radius: 0.080,
        },
        Spec {
            name: "Neck".into(),
            role: Role::Neck,
            parent: Some(2),
            head: v(0.0, 0.0, z_sho),
            tail: v(0.0, 0.0, 0.870),
            mass_frac: 0.0,
            com_frac: 0.5,
            radius: 0.030,
        },
        Spec {
            name: "Head".into(),
            role: Role::Head,
            parent: Some(3),
            head: v(0.0, 0.0, 0.870),
            tail: v(0.0, 0.0, 1.0),
            mass_frac: 0.0694,
            com_frac: 0.5,
            radius: 0.055,
        },
    ];
    for (side, sx) in [("Left", 1.0), ("Right", -1.0)] {
        let left = sx > 0.0;
        let chest = 2;
        let base = specs.len();
        let x0 = sx * sho_x;
        let x1 = sx * (sho_x + ua);
        let x2 = sx * (sho_x + ua + la);
        let x3 = sx * (sho_x + ua + la + hand);
        let role = |l: Role, r: Role| if left { l } else { r };
        let nm = |part: &str| format!("{side}{part}");
        specs.push(Spec {
            name: nm("UpperArm"),
            role: role(Role::LeftUpperArm, Role::RightUpperArm),
            parent: Some(chest),
            head: v(x0, 0.0, z_sho),
            tail: v(x1, 0.0, z_sho),
            mass_frac: 0.0271,
            com_frac: 0.5772,
            radius: 0.026,
        });
        specs.push(Spec {
            name: nm("LowerArm"),
            role: role(Role::LeftLowerArm, Role::RightLowerArm),
            parent: Some(base),
            head: v(x1, 0.0, z_sho),
            tail: v(x2, 0.0, z_sho),
            mass_frac: 0.0162,
            com_frac: 0.4574,
            radius: 0.021,
        });
        specs.push(Spec {
            name: nm("Hand"),
            role: role(Role::LeftHand, Role::RightHand),
            parent: Some(base + 1),
            head: v(x2, 0.0, z_sho),
            tail: v(x3, 0.0, z_sho),
            mass_frac: 0.0061,
            com_frac: 0.5,
            radius: 0.018,
        });
    }
    for (side, sx) in [("Left", 1.0), ("Right", -1.0)] {
        let left = sx > 0.0;
        let base = specs.len();
        let x = sx * hip_x;
        let role = |l: Role, r: Role| if left { l } else { r };
        let nm = |part: &str| format!("{side}{part}");
        specs.push(Spec {
            name: nm("UpperLeg"),
            role: role(Role::LeftUpperLeg, Role::RightUpperLeg),
            parent: Some(0),
            head: v(x, 0.0, z_hip),
            tail: v(x, 0.0, z_knee),
            mass_frac: 0.1416,
            com_frac: 0.4095,
            radius: 0.042,
        });
        specs.push(Spec {
            name: nm("LowerLeg"),
            role: role(Role::LeftLowerLeg, Role::RightLowerLeg),
            parent: Some(base),
            head: v(x, 0.0, z_knee),
            tail: v(x, 0.0, z_ankle),
            mass_frac: 0.0433,
            com_frac: 0.4459,
            radius: 0.030,
        });
        specs.push(Spec {
            name: nm("Foot"),
            role: role(Role::LeftFoot, Role::RightFoot),
            parent: Some(base + 1),
            head: v(x, 0.0, z_ankle),
            tail: v(x, y_ball, 0.0),
            mass_frac: 0.0137,
            com_frac: 0.5,
            radius: 0.020,
        });
        specs.push(Spec {
            name: nm("Toes"),
            role: role(Role::LeftToes, Role::RightToes),
            parent: Some(base + 2),
            head: v(x, y_ball, 0.0),
            tail: v(x, y_toe, 0.0),
            mass_frac: 0.0,
            com_frac: 0.5,
            radius: 0.012,
        });
    }

    let rest_world: Vec<Pose> = specs.iter().map(|s| bone_frame(s.head, s.tail)).collect();
    let mut joints = Vec::with_capacity(specs.len());
    let mut roles = BTreeMap::new();
    for (i, s) in specs.iter().enumerate() {
        let rest_local = match s.parent {
            Some(p) => rest_world[p].inverse() * rest_world[i],
            None => rest_world[i],
        };
        let length = (s.tail - s.head).length();
        joints.push(Joint {
            name: s.name.clone(),
            role: Some(s.role),
            parent: s.parent,
            rest_local,
            length,
            mass: mass * s.mass_frac,
            com_local: V3::new(0.0, length * s.com_frac, 0.0),
            radius: s.radius * h,
        });
        roles.insert(s.role, i);
    }

    let mut contacts = Vec::new();
    for (foot, toes, sx) in [
        (Role::LeftFoot, Role::LeftToes, 1.0),
        (Role::RightFoot, Role::RightToes, -1.0),
    ] {
        let (fi, ti) = (roles[&foot], roles[&toes]);
        let x = sx * hip_x;
        // CONTRACT CHANGE (loco): a sole with width at the heel and the toes, not a kite.
        // Foot breadth ≈ 0.055 H (Drillis & Contini 1966); heel breadth ≈ 0.65 of it.
        // Half-widths (fractions of H): heel 0.017, ball 0.025 (unchanged), toes 0.020.
        let (half_heel, half_w, half_toe) = (0.017, 0.025, 0.020);
        let mut add = |joint: usize, p: V3, kind: ContactKind| {
            contacts.push(ContactPoint {
                joint,
                local: rest_world[joint].inverse_transform_point(p),
                kind,
            });
        };
        add(fi, v(x - half_heel, y_heel, 0.0), ContactKind::Heel);
        add(fi, v(x + half_heel, y_heel, 0.0), ContactKind::Heel);
        add(fi, v(x - half_w, y_ball, 0.0), ContactKind::Ball);
        add(fi, v(x + half_w, y_ball, 0.0), ContactKind::Ball);
        add(ti, v(x - half_toe, y_toe, 0.0), ContactKind::Toe);
        add(ti, v(x + half_toe, y_toe, 0.0), ContactKind::Toe);
    }

    Character {
        name: name.to_string(),
        skeleton: Skeleton {
            joints,
            roles,
            contacts,
        },
        root_rest: root,
        height,
        leg_length: z_hip * h,
        forward: V3::NEG_Y,
        mass_how: Provenance::Estimated {
            reason: "ANTHROPOMETRIC_TABLE".into(),
        },
        map_confidence: 1.0,
        notes: vec!["MANNEQUIN".into()],
    }
}
