//! Build the engine's [`Character`] from a user's rig and its role report (R3 §9.3, §9.6,
//! §9.7).
//!
//! The skeleton holds only the mapped role bones, parents first. Every unmapped bone
//! between two mapped bones (twist bones, extra spine links, Rigify `.001` segments,
//! control-rig roots) is folded into the child's `rest_local = R_parent⁻¹ · R_child`, so it
//! stays at rest and `PoseFrame.rot[j]` is exactly the pose rotation of that user bone in
//! its own rest frame (Blender `matrix_basis` with default inheritance flags).

use std::collections::BTreeMap;

use crate::math::V3;
use crate::skeleton::RigDump;
use crate::skeleton::{Character, ContactKind, ContactPoint, Joint, Role, Skeleton};
use crate::types::Provenance;
use crate::{Result, WorldError};

use super::roles::RoleReport;

#[derive(Clone, Debug, Default)]
pub struct BuildOptions {
    /// Total body mass, kg. `None` → `BMI_DEFAULT · height²` (estimated).
    pub mass: Option<f64>,
    /// Use the best candidate of ambiguous roles instead of failing (adds `ROLE_GUESSED`).
    pub accept_ambiguous: bool,
}

/// Default body-mass index for the mass estimate: `mass = 22 · height²` (kg, m). A
/// mid-normal adult BMI; R3 §9.6 suggests 22.5, the brief fixes 22.
pub const BMI_DEFAULT: f64 = 22.0;

/// Per-role anthropometric table, matching `mannequin()`:
/// (mass fraction, COM fraction along joint→distal joint, capsule radius / height).
/// Mass fractions are de Leva 1996 (R3 §3.1, males): head+neck on Head, LPT on Hips, MPT on
/// Spine, UPT on Chest (split with UpperChest when both exist); shoulders, neck and toes
/// carry no mass, as in the built-in mannequin.
fn table(role: Role) -> (f64, f64, f64) {
    match role {
        Role::Hips => (0.1117, 0.5, 0.075),
        Role::Spine => (0.1633, 0.5, 0.075),
        Role::Chest => (0.1596, 0.5, 0.080),
        Role::UpperChest => (0.0, 0.5, 0.080),
        Role::Neck => (0.0, 0.5, 0.030),
        Role::Head => (0.0694, 0.5, 0.055),
        Role::LeftShoulder | Role::RightShoulder => (0.0, 0.5, 0.020),
        Role::LeftUpperArm | Role::RightUpperArm => (0.0271, 0.5772, 0.026),
        Role::LeftLowerArm | Role::RightLowerArm => (0.0162, 0.4574, 0.021),
        Role::LeftHand | Role::RightHand => (0.0061, 0.5, 0.018),
        Role::LeftUpperLeg | Role::RightUpperLeg => (0.1416, 0.4095, 0.042),
        Role::LeftLowerLeg | Role::RightLowerLeg => (0.0433, 0.4459, 0.030),
        Role::LeftFoot | Role::RightFoot => (0.0137, 0.5, 0.020),
        Role::LeftToes | Role::RightToes => (0.0, 0.5, 0.012),
    }
}

fn is_trunk(role: Role) -> bool {
    matches!(
        role,
        Role::Hips | Role::Spine | Role::Chest | Role::UpperChest | Role::Neck | Role::Head
    )
}

/// Build a character from a rig dump and its role report.
pub fn build_character(
    dump: &RigDump,
    report: &RoleReport,
    opts: &BuildOptions,
) -> Result<Character> {
    let mut notes: Vec<String> = Vec::new();
    if let Some(r) = &report.refusal {
        return Err(WorldError::Unsupported(format!("rig refused: {r}")));
    }
    let index: BTreeMap<&str, usize> = dump
        .bones
        .iter()
        .enumerate()
        .map(|(i, b)| (b.name.as_str(), i))
        .collect();
    let mut role_bone: BTreeMap<Role, usize> = BTreeMap::new();
    for m in &report.mapped {
        let i = *index
            .get(m.bone.as_str())
            .ok_or_else(|| WorldError::NotFound(format!("bone {}", m.bone)))?;
        role_bone.insert(m.role, i);
    }
    if opts.accept_ambiguous {
        for a in &report.ambiguous {
            if role_bone.contains_key(&a.role) {
                continue;
            }
            if let Some((name, _)) = a.candidates.first() {
                if let Some(&i) = index.get(name.as_str()) {
                    if !role_bone.values().any(|&b| b == i) {
                        role_bone.insert(a.role, i);
                        notes.push(format!("ROLE_GUESSED:{:?}:{name}", a.role));
                    }
                }
            }
        }
    }
    let missing: Vec<Role> = Role::REQUIRED
        .into_iter()
        .filter(|r| !role_bone.contains_key(r))
        .collect();
    if !missing.is_empty() {
        let amb: Vec<String> = report
            .ambiguous
            .iter()
            .filter(|a| missing.contains(&a.role))
            .map(|a| format!("{:?}", a.role))
            .collect();
        return Err(WorldError::Invalid(format!(
            "required roles not mapped: {missing:?}; ambiguous: [{}]; confirm them with overrides",
            amb.join(", ")
        )));
    }
    {
        let mut seen = BTreeMap::new();
        for (r, b) in &role_bone {
            if let Some(o) = seen.insert(*b, *r) {
                return Err(WorldError::Invalid(format!(
                    "bone {} mapped to both {o:?} and {r:?}",
                    dump.bones[*b].name
                )));
            }
        }
    }

    // Full-hierarchy parents and depth.
    let n = dump.bones.len();
    let parent: Vec<Option<usize>> = dump
        .bones
        .iter()
        .map(|b| b.parent.as_deref().and_then(|p| index.get(p).copied()))
        .collect();
    let bone_role: BTreeMap<usize, Role> = role_bone.iter().map(|(r, b)| (*b, *r)).collect();
    let ancestors = |i: usize| -> Vec<usize> {
        let mut out = Vec::new();
        let mut cur = parent[i];
        while let Some(p) = cur {
            if out.len() > n {
                break;
            }
            out.push(p);
            cur = parent[p];
        }
        out
    };
    let mapped_parent = |i: usize| ancestors(i).into_iter().find(|a| bone_role.contains_key(a));
    let mut order: Vec<usize> = role_bone.values().copied().collect();
    order.sort_by_key(|&i| (ancestors(i).len(), bone_role[&i]));
    let jidx: BTreeMap<usize, usize> = order.iter().enumerate().map(|(j, &b)| (b, j)).collect();

    let up = report.up.normalize_or(V3::Z);
    let forward = report.facing;
    let h = |p: V3| p.dot(up);
    let rest = |i: usize| dump.bones[i].rest;
    for &b in &order {
        let rb = &dump.bones[b];
        if (rb.rest.translation - rb.head).length() > 1e-6 {
            notes.push(format!("REST_HEAD_MISMATCH:{}", rb.name));
        }
    }

    // Folded bones: unmapped bones strictly between a mapped bone and its mapped parent.
    let mut folded = 0usize;
    for &b in &order {
        if let Some(p) = mapped_parent(b) {
            folded += ancestors(b).into_iter().take_while(|&a| a != p).count();
        }
    }
    if folded > 0 {
        notes.push(format!("FOLDED:{folded}"));
    }

    // Owner of every bone = nearest mapped ancestor-or-self.
    let owner = |i: usize| -> Option<Role> {
        if let Some(r) = bone_role.get(&i) {
            return Some(*r);
        }
        ancestors(i)
            .into_iter()
            .find_map(|a| bone_role.get(&a).copied())
    };

    // Soles.
    let side_feet = [
        (Role::LeftFoot, Role::LeftToes),
        (Role::RightFoot, Role::RightToes),
    ];
    let mut sole_pts: BTreeMap<Role, Vec<V3>> = BTreeMap::new();
    for (name, p) in &dump.sole_points {
        if let Some(&i) = index.get(name.as_str()) {
            if let Some(r) = owner(i) {
                for (f, t) in side_feet {
                    if r == f || r == t {
                        sole_pts.entry(f).or_default().push(*p);
                    }
                }
            }
        }
    }
    let have_soles = side_feet
        .iter()
        .all(|(f, _)| sole_pts.get(f).is_some_and(|v| !v.is_empty()));
    let sole_h = if have_soles {
        sole_pts
            .values()
            .flatten()
            .map(|&p| h(p))
            .fold(f64::INFINITY, f64::min)
    } else {
        notes.push("SOLE_DEFAULT".into());
        let mut lo = f64::INFINITY;
        for (f, t) in side_feet {
            for r in [f, t] {
                if let Some(&b) = role_bone.get(&r) {
                    lo = lo.min(h(dump.bones[b].head)).min(h(dump.bones[b].tail));
                }
            }
        }
        lo
    };
    if have_soles {
        let l = sole_pts[&Role::LeftFoot]
            .iter()
            .map(|&p| h(p))
            .fold(f64::INFINITY, f64::min);
        let r = sole_pts[&Role::RightFoot]
            .iter()
            .map(|&p| h(p))
            .fold(f64::INFINITY, f64::min);
        if (l - r).abs() > 0.005 {
            notes.push(format!("SOLE_UNEVEN:{:.4}", (l - r).abs()));
        }
    }
    if sole_h.abs() > 1e-6 {
        notes.push(format!("FLOOR_OFFSET:{sole_h:.4}"));
    }

    // Stature and leg length.
    let head_b = role_bone[&Role::Head];
    let mut top = h(dump.bones[head_b].tail);
    for i in 0..n {
        if ancestors(i).contains(&head_b) {
            top = top.max(h(dump.bones[i].head));
        }
    }
    let height = top - sole_h;
    if height <= 0.0 {
        return Err(WorldError::Invalid(format!(
            "non-positive standing height {height:.4} m"
        )));
    }
    notes.push("HEIGHT_FROM_BONES".into());
    let leg_length = 0.5
        * (h(dump.bones[role_bone[&Role::LeftUpperLeg]].head)
            + h(dump.bones[role_bone[&Role::RightUpperLeg]].head))
        - sole_h;

    // Segment geometry: distal point per role.
    let head_of = |r: Role| role_bone.get(&r).map(|&b| dump.bones[b].head);
    let first = |rs: &[Role]| rs.iter().find_map(|&r| head_of(r));
    let distal = |role: Role| -> V3 {
        let b = role_bone[&role];
        let tail = dump.bones[b].tail;
        let pick = match role {
            Role::Hips => first(&[Role::Spine]),
            Role::Spine => first(&[Role::Chest, Role::UpperChest, Role::Neck, Role::Head]),
            Role::Chest => first(&[Role::UpperChest, Role::Neck, Role::Head]),
            Role::UpperChest => first(&[Role::Neck, Role::Head]),
            Role::Neck => first(&[Role::Head]),
            Role::Head => Some(dump.bones[b].head + up * (top - h(dump.bones[b].head))),
            Role::LeftShoulder => first(&[Role::LeftUpperArm]),
            Role::RightShoulder => first(&[Role::RightUpperArm]),
            Role::LeftUpperArm => first(&[Role::LeftLowerArm]),
            Role::RightUpperArm => first(&[Role::RightLowerArm]),
            Role::LeftLowerArm => first(&[Role::LeftHand]),
            Role::RightLowerArm => first(&[Role::RightHand]),
            Role::LeftUpperLeg => first(&[Role::LeftLowerLeg]),
            Role::RightUpperLeg => first(&[Role::RightLowerLeg]),
            Role::LeftLowerLeg => first(&[Role::LeftFoot]),
            Role::RightLowerLeg => first(&[Role::RightFoot]),
            Role::LeftFoot => first(&[Role::LeftToes]),
            Role::RightFoot => first(&[Role::RightToes]),
            Role::LeftHand | Role::RightHand | Role::LeftToes | Role::RightToes => None,
        };
        pick.unwrap_or(tail)
    };

    // Masses: anthropometric prior (a).
    let mut frac: BTreeMap<Role, f64> = role_bone.keys().map(|&r| (r, table(r).0)).collect();
    let chest = role_bone.contains_key(&Role::Chest);
    let upper = role_bone.contains_key(&Role::UpperChest);
    let upt = table(Role::Chest).0;
    match (chest, upper) {
        (true, true) => {
            frac.insert(Role::Chest, upt * 0.5);
            frac.insert(Role::UpperChest, upt * 0.5);
        }
        (false, true) => {
            frac.insert(Role::UpperChest, upt);
        }
        (false, false) => {
            *frac.entry(Role::Spine).or_insert(0.0) += upt;
        }
        (true, false) => {}
    }
    let total_frac: f64 = frac.values().sum();
    let (mass, mass_how) = match opts.mass {
        Some(m) if m > 0.0 => (
            m,
            Provenance::Estimated {
                reason: "DECLARED_TOTAL_TABLE_SPLIT".into(),
            },
        ),
        Some(m) => {
            return Err(WorldError::Invalid(format!(
                "mass must be positive, got {m}"
            )));
        }
        None => {
            notes.push("MASS_EST".into());
            (
                BMI_DEFAULT * height * height,
                Provenance::Estimated {
                    reason: "MASS_EST_BMI22_FROM_HEIGHT".into(),
                },
            )
        }
    };
    let mut m_a: BTreeMap<Role, f64> = frac
        .iter()
        .map(|(&r, &f)| (r, mass * f / total_frac))
        .collect();

    // Stylized proportions: segment / stature outside de Leva ±30%.
    let seg = |a: Role, b: Role| -> Option<f64> { Some((head_of(b)? - head_of(a)?).length()) };
    let mut stylized = false;
    for (a, b, reference) in [
        (Role::LeftUpperLeg, Role::LeftLowerLeg, 422.2 / 1741.0),
        (Role::LeftLowerLeg, Role::LeftFoot, 434.0 / 1741.0),
        (Role::LeftUpperArm, Role::LeftLowerArm, 281.7 / 1741.0),
        (Role::LeftLowerArm, Role::LeftHand, 268.9 / 1741.0),
    ] {
        if let Some(l) = seg(a, b) {
            let r = l / height / reference;
            if !(0.7..=1.3).contains(&r) {
                stylized = true;
            }
        }
    }
    if stylized {
        notes.push("STYLIZED".into());
    }

    // Mesh volumes (b), blended per R3 §9.6(c).
    let group = |r: Role| -> Role {
        match r {
            Role::Neck => Role::Head,
            Role::LeftToes => Role::LeftFoot,
            Role::RightToes => Role::RightFoot,
            Role::LeftShoulder | Role::RightShoulder => {
                if upper {
                    Role::UpperChest
                } else if chest {
                    Role::Chest
                } else {
                    Role::Spine
                }
            }
            other => other,
        }
    };
    let mut vol: BTreeMap<Role, f64> = BTreeMap::new();
    let mut any_vol = false;
    for (i, b) in dump.bones.iter().enumerate() {
        if let (Some(v), Some(r)) = (b.skin_volume, owner(i).or(Some(Role::Hips))) {
            if v > 0.0 {
                any_vol = true;
                *vol.entry(group(r)).or_insert(0.0) += v;
            }
        }
    }
    let mut m_final = m_a.clone();
    if any_vol {
        let v_total: f64 = vol.values().sum();
        let density = mass / v_total;
        let rel = v_total / (mass / 1050.0);
        if (850.0..=1250.0).contains(&density) && (0.7..=1.3).contains(&rel) {
            let rho = |r: Role| if is_trunk(r) { 1050.0 } else { 1100.0 };
            let wsum: f64 = vol.iter().map(|(&r, &v)| rho(r) * v).sum();
            let w = if stylized { 0.8 } else { 0.5 };
            for (r, ma) in m_a.iter_mut() {
                if *ma <= 0.0 {
                    continue;
                }
                let mb = mass * rho(*r) * vol.get(r).copied().unwrap_or(0.0) / wsum;
                let mb = mb.clamp(0.5 * *ma, 2.0 * *ma);
                m_final.insert(*r, (1.0 - w) * *ma + w * mb);
            }
            let s: f64 = m_final.values().sum();
            for v in m_final.values_mut() {
                *v *= mass / s;
            }
            notes.push(format!("MASS_SKIN_BLEND:{w:.1}"));
        } else {
            notes.push(format!(
                "SKIN_VOLUME_REJECTED: density {density:.0} kg/m3, volume {:.0}% of prior",
                rel * 100.0
            ));
        }
    }

    // Joints.
    let mut radius_default = false;
    let mut joints = Vec::with_capacity(order.len());
    let mut roles = BTreeMap::new();
    for (j, &b) in order.iter().enumerate() {
        let role = bone_role[&b];
        let rb = &dump.bones[b];
        let p = mapped_parent(b);
        let rest_local = match p {
            Some(p) => rest(p).inverse() * rest(b),
            None => rest(b),
        };
        let (_, com_frac, rad_frac) = table(role);
        let com_world = rb.head + (distal(role) - rb.head) * com_frac;
        let radius = match rb.skin_radius {
            Some(r) if r > 0.0 => r,
            _ => {
                radius_default = true;
                rad_frac * height
            }
        };
        joints.push(Joint {
            name: rb.name.clone(),
            role: Some(role),
            parent: p.map(|p| jidx[&p]),
            rest_local,
            length: (rb.tail - rb.head).length(),
            mass: m_final.get(&role).copied().unwrap_or(0.0),
            com_local: rest(b).inverse_transform_point(com_world),
            radius,
        });
        roles.insert(role, j);
    }
    if radius_default {
        notes.push("RADIUS_DEFAULT".into());
    }

    // Contacts per foot: heel, two ball points, toe.
    let mut contacts = Vec::new();
    let mut no_toes = false;
    let ground = |p: V3| p - up * (h(p) - sole_h);
    for (foot, toes) in side_feet {
        let fb = role_bone[&foot];
        let fj = roles[&foot];
        let tj = roles.get(&toes).copied();
        if tj.is_none() {
            no_toes = true;
        }
        let ankle = dump.bones[fb].head;
        let ball = role_bone
            .get(&toes)
            .map_or(dump.bones[fb].tail, |&t| dump.bones[t].head);
        let toe_tip = role_bone.get(&toes).map(|&t| dump.bones[t].tail);
        let hz = |v: V3| v - up * v.dot(up);
        let fdir = hz(ball - ankle).normalize_or(hz(forward).normalize_or(V3::NEG_Y));
        let lat = up.cross(fdir).normalize_or(V3::X);
        let mut add = |joint: usize, p: V3, kind: ContactKind| {
            contacts.push(ContactPoint {
                joint,
                local: rest(order[joint]).inverse_transform_point(p),
                kind,
            });
        };
        let pts = sole_pts.get(&foot).cloned().unwrap_or_default();
        let ball_x = (ball - ankle).dot(fdir);
        let mut used_mesh = false;
        if have_soles && pts.len() >= 3 {
            // CONTRACT CHANGE (loco): the sole is a polygon with width at the heel and the
            // toes, from the mesh's own sole band: the rearmost and foremost points, the
            // medial/lateral extremes within 15 % of the foot length of the heel, around the
            // ball (as before) and within 10 % of the toe tip. Points closer than 5 mm to one
            // already kept are dropped; no point is invented off the mesh.
            let zmin = pts.iter().map(|&p| h(p)).fold(f64::INFINITY, f64::min);
            let band: Vec<V3> = pts
                .iter()
                .copied()
                .filter(|&p| h(p) <= zmin + 0.008)
                .collect();
            let x = |p: &V3| (*p - ankle).dot(fdir);
            let y = |p: &V3| (*p - ankle).dot(lat);
            let heel = band.iter().min_by(|a, b| x(a).total_cmp(&x(b))).copied();
            let toe = band.iter().max_by(|a, b| x(a).total_cmp(&x(b))).copied();
            if let (Some(heel), Some(toe)) = (heel, toe) {
                let foot_len = x(&toe) - x(&heel);
                let extremes = |keep: &dyn Fn(&V3) -> bool| -> Option<(V3, V3)> {
                    let near: Vec<V3> = band.iter().copied().filter(|p| keep(p)).collect();
                    let m = near.iter().min_by(|a, b| y(a).total_cmp(&y(b))).copied()?;
                    let l = near.iter().max_by(|a, b| y(a).total_cmp(&y(b))).copied()?;
                    Some((m, l))
                };
                let fl = foot_len.max(1e-6);
                let ball_pair = extremes(&|p| (x(p) - ball_x).abs() <= 0.15 * fl);
                let heel_pair = extremes(&|p| x(p) <= x(&heel) + 0.15 * fl);
                let toe_pair = extremes(&|p| x(p) >= x(&toe) - 0.10 * fl);
                if let Some((m, l)) =
                    ball_pair.filter(|(m, l)| (y(l) - y(m)).abs() > 1e-4 && foot_len > 1e-3)
                {
                    let mut kept: Vec<(V3, ContactKind)> = Vec::new();
                    let mut keep = |p: V3, k: ContactKind| {
                        if kept.iter().all(|(q, _)| (*q - p).length() >= 0.005) {
                            kept.push((p, k));
                        }
                    };
                    keep(heel, ContactKind::Heel);
                    if let Some((hm, hl)) = heel_pair {
                        keep(hm, ContactKind::Heel);
                        keep(hl, ContactKind::Heel);
                    }
                    keep(m, ContactKind::Ball);
                    keep(l, ContactKind::Ball);
                    keep(toe, ContactKind::Toe);
                    if let Some((tm, tl)) = toe_pair {
                        keep(tm, ContactKind::Toe);
                        keep(tl, ContactKind::Toe);
                    }
                    for (p, k) in kept {
                        let joint = if k == ContactKind::Toe && x(&p) >= ball_x {
                            tj.unwrap_or(fj)
                        } else {
                            fj
                        };
                        add(joint, p, k);
                    }
                    used_mesh = true;
                }
            }
        }
        if !used_mesh {
            if have_soles {
                notes.push(format!("SOLE_FALLBACK:{foot:?}"));
            }
            // Proportional defaults (R3 §9.7): foot 0.152 H, heel 0.25 ℓf behind the ankle.
            // CONTRACT CHANGE (loco): half-widths 0.017 H at the heel, 0.025 H at the ball and
            // 0.020 H at the toes (as the mannequin; Drillis & Contini 1966 foot breadth).
            let lf = 0.152 * height;
            let heel = ground(ankle) - fdir * (0.25 * lf);
            let ball_c = ground(ball);
            let (half_heel, half_w, half_toe) = (0.017 * height, 0.025 * height, 0.020 * height);
            let toe = toe_tip.map_or(heel + fdir * lf, ground);
            add(fj, heel - lat * half_heel, ContactKind::Heel);
            add(fj, heel + lat * half_heel, ContactKind::Heel);
            add(fj, ball_c - lat * half_w, ContactKind::Ball);
            add(fj, ball_c + lat * half_w, ContactKind::Ball);
            add(tj.unwrap_or(fj), toe - lat * half_toe, ContactKind::Toe);
            add(tj.unwrap_or(fj), toe + lat * half_toe, ContactKind::Toe);
        }
    }
    if no_toes {
        notes.push("NO_TOES".into());
    }
    if report.needs_proxy_bake {
        notes.push("PROXY_BAKE_REQUIRED".into());
    }
    notes.push(format!("RIG_FAMILY:{}", report.family.code()));

    Ok(Character {
        name: dump.object.clone(),
        skeleton: Skeleton {
            joints,
            roles,
            contacts,
        },
        root_rest: dump.world_from_armature,
        height,
        leg_length,
        forward,
        mass_how,
        map_confidence: report.confidence,
        notes,
    })
}
