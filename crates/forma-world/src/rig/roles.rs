//! Bone-role mapping: names (stage 1) × topology/geometry (stage 2) → scored roles
//! (stage 3), with every uncertainty reported.
//!
//! Scoring follows R7 §4.3 step 6: `c = 0.5·name + 0.3·topology + 0.2·geometry` when the
//! role has a name candidate; `c = 0.9·(0.6·topology + 0.4·geometry)` when it has none
//! (names unused → capped below 1 on purpose). A role is *mapped* when its best candidate
//! has `c ≥ 0.85` and the runner-up is more than 0.1 behind; *ambiguous* when two
//! candidates are within 0.1, or `0.5 ≤ c < 0.85`, or the rig has an extra limb on that
//! side; *unmapped* otherwise.

use std::collections::{BTreeMap, BTreeSet};

use crate::math::{up_of, V3};
use crate::skeleton::RigDump;
use crate::skeleton::Role;
use crate::types::WorldRules;

use super::names::{self, class_role, classify, detect_family, normalize, GClass, RigFamily};
use super::topo::{self, all_roles, Graph, Topo, TopoError};

/// Mapped above this confidence.
pub const MAP_THRESHOLD: f64 = 0.85;
/// Two candidates closer than this are ambiguous.
pub const AMBIGUITY_MARGIN: f64 = 0.1;

/// Caller-supplied mapping fixes. Overrides always win.
#[derive(Clone, Debug, Default)]
pub struct Overrides {
    /// Role → bone name, e.g. a user-confirmed mapping.
    pub roles: BTreeMap<Role, String>,
    /// World gravity used to find "up" (default: `WorldRules::default().gravity`).
    pub gravity: Option<V3>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct RoleMatch {
    pub role: Role,
    pub bone: String,
    /// 0..1.
    pub confidence: f64,
    /// Short human-readable reasons (name table hit, topology rule, geometry checks).
    pub evidence: Vec<String>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Ambiguity {
    pub role: Role,
    /// (bone, confidence), best first.
    pub candidates: Vec<(String, f64)>,
    /// `CLOSE_CANDIDATES`, `LOW_CONFIDENCE`, `EXTRA_LIMB`, `DUPLICATE_BONE`.
    pub reason: String,
}

#[derive(Clone, Debug)]
pub struct RoleReport {
    pub armature: String,
    pub family: RigFamily,
    pub family_score: f64,
    /// Score of every known family (fraction of its name table present).
    pub family_scores: Vec<(RigFamily, f64)>,
    pub mapped: Vec<RoleMatch>,
    /// Required roles that are neither mapped nor ambiguous.
    pub unmapped: Vec<Role>,
    /// Optional roles not found (informational).
    pub missing_optional: Vec<Role>,
    pub ambiguous: Vec<Ambiguity>,
    /// Minimum confidence over the required roles (0 when any is not mapped).
    pub confidence: f64,
    /// Armature-space up axis the topology pass used.
    pub up: V3,
    /// Armature-space facing direction measured from the feet.
    pub facing: V3,
    /// Some mapped deform bone is constraint-driven: keys must go through a proxy bake.
    pub needs_proxy_bake: bool,
    pub ok_for_push: bool,
    /// Set when the rig is not a humanoid; `ok_for_push` is then false.
    pub refusal: Option<String>,
    /// Why `ok_for_push` is false, one machine-readable item per reason.
    pub blockers: Vec<String>,
    pub notes: Vec<String>,
}

impl RoleReport {
    pub fn get(&self, role: Role) -> Option<&RoleMatch> {
        self.mapped.iter().find(|m| m.role == role)
    }
    pub fn bone(&self, role: Role) -> Option<&str> {
        self.get(role).map(|m| m.bone.as_str())
    }
}

#[derive(Default, Clone)]
struct Cand {
    name: f64,
    topo: f64,
    ev: Vec<String>,
}

/// Map a dumped armature's bones to canonical humanoid roles.
pub fn map_roles(dump: &RigDump, ov: &Overrides) -> RoleReport {
    let gravity = ov.gravity.unwrap_or(WorldRules::default().gravity);
    let up_world = up_of(gravity);
    let up_hint = (dump.world_from_armature.rotation.inverse() * up_world).normalize_or(V3::Z);
    let mut notes = Vec::new();

    // Working set: deform bones when there are enough of them.
    let deform = dump.bones.iter().filter(|b| b.use_deform).count();
    let work: Vec<bool> = if deform >= Role::REQUIRED.len() {
        dump.bones.iter().map(|b| b.use_deform).collect()
    } else {
        notes.push(format!("FEW_DEFORM_BONES:{deform}: using all bones"));
        vec![true; dump.bones.len()]
    };
    let g = Graph::new(dump, work);

    let (family, family_score, family_scores) = detect_family(dump);
    notes.push(format!("FAMILY:{}:{:.2}", family.code(), family_score));

    // Stage 2 over candidate up axes: the world up seen from the armature when it is within
    // 15° of a principal axis, then the six principal axes, then the raw world up. The most
    // complete, most plausible humanoid wins; ties go to the earlier axis.
    let principal = [V3::Z, V3::Y, V3::NEG_Y, V3::X, V3::NEG_X, V3::NEG_Z];
    let snap_cos = 15f64.to_radians().cos();
    let snapped = principal
        .iter()
        .copied()
        .find(|a| a.dot(up_hint) >= snap_cos);
    // A tilted armature object (hint far from every principal axis) is tried last: rigs
    // are built upright along an armature axis.
    let mut axes: Vec<V3> = snapped.into_iter().collect();
    for a in principal.into_iter().chain([up_hint]) {
        if axes.iter().all(|b: &V3| b.dot(a) < 0.999) {
            axes.push(a);
        }
    }
    let mut best: Option<(f64, Topo)> = None;
    let mut refusal: Option<String> = None;
    let mut fails = Vec::new();
    for &ax in &axes {
        match topo::analyse(&g, ax) {
            Ok(t) => {
                let found = Role::REQUIRED
                    .iter()
                    .filter(|r| t.picks.contains_key(r))
                    .count() as f64;
                let geo = Role::REQUIRED
                    .iter()
                    .map(|r| t.geo.get(r).copied().unwrap_or(0.0))
                    .sum::<f64>()
                    / Role::REQUIRED.len() as f64;
                let score = found + geo;
                if best.as_ref().is_none_or(|b| score > b.0 + 1e-9) {
                    best = Some((score, t));
                }
            }
            Err(TopoError::Refuse(r)) => {
                if refusal.is_none() {
                    refusal = Some(r);
                }
            }
            Err(TopoError::NoFit(r)) => fails.push(r),
        }
    }
    let complete = best
        .as_ref()
        .is_some_and(|b| b.0 >= Role::REQUIRED.len() as f64);
    let topo_res = if complete || refusal.is_none() {
        refusal = None;
        best.map(|b| b.1)
    } else {
        None
    };
    if let Some(t) = &topo_res {
        if t.up.dot(up_hint) < snap_cos {
            notes.push(format!(
                "UP_AXIS_NOT_WORLD_UP: rig is upright along armature ({:.2},{:.2},{:.2}), {:.0}° from world up",
                t.up.x,
                t.up.y,
                t.up.z,
                t.up.dot(up_hint).clamp(-1.0, 1.0).acos().to_degrees()
            ));
        }
    }
    if topo_res.is_none() && refusal.is_none() {
        refusal = Some(format!(
            "NOT_HUMANOID: {}",
            fails.first().cloned().unwrap_or_default()
        ));
    }

    let mut report = RoleReport {
        armature: dump.object.clone(),
        family,
        family_score,
        family_scores,
        mapped: Vec::new(),
        unmapped: Vec::new(),
        missing_optional: Vec::new(),
        ambiguous: Vec::new(),
        confidence: 0.0,
        up: up_hint,
        facing: V3::NEG_Y,
        needs_proxy_bake: false,
        ok_for_push: false,
        refusal: refusal.clone(),
        blockers: Vec::new(),
        notes,
    };

    let Some(topo) = topo_res else {
        report.notes.push("FACING_UNKNOWN".into());
        report.unmapped = Role::REQUIRED.to_vec();
        report.blockers.push(refusal.unwrap_or_default());
        apply_overrides(dump, ov, &mut report);
        finish(dump, &mut report);
        // A refusal stands even if overrides cover every role.
        report.ok_for_push = false;
        return report;
    };
    report.up = topo.up;
    report.facing = topo.forward;
    report.notes.extend(topo.notes.iter().cloned());

    // Stage 1: name candidates per role, restricted to the working set.
    let tbl = names::table(family);
    let mut cands: BTreeMap<Role, BTreeMap<usize, Cand>> = BTreeMap::new();
    for &i in &g.order {
        if let Some(&(role, src)) = tbl.get(&normalize(g.name(i))) {
            let c = cands.entry(role).or_default().entry(i).or_default();
            c.name = 1.0;
            c.ev.push(format!("name: {} table ({})", family.code(), src.tag()));
        }
    }
    let table_roles: BTreeSet<Role> = cands.keys().copied().collect();
    let mut spine_like: Vec<usize> = Vec::new();
    for &i in &g.order {
        let Some((class, side, index)) = classify(g.name(i)) else {
            continue;
        };
        if class == GClass::SpineLike {
            if side.is_none() && i != topo.hips {
                spine_like.push(i);
            }
            continue;
        }
        let Some(role) = class_role(class, side) else {
            continue;
        };
        if table_roles.contains(&role) {
            continue;
        }
        let s = if index <= 1 { 0.8 } else { 0.5 };
        let c = cands.entry(role).or_default().entry(i).or_default();
        if s > c.name {
            c.name = s;
            c.ev.push(format!("name: generic tokens ({s:.1})"));
        }
    }
    if !table_roles.contains(&Role::Spine) {
        // Shallowest spine-like bone that is not the hips.
        if let Some(&i) = spine_like.iter().min_by_key(|&&i| (g.depth[i], i)) {
            let c = cands.entry(Role::Spine).or_default().entry(i).or_default();
            c.name = c.name.max(0.8);
            c.ev.push("name: generic tokens, lowest spine bone (0.8)".into());
        }
    }

    // Topology candidates.
    for (role, list) in &topo.compat {
        for &(b, s) in list {
            let c = cands.entry(*role).or_default().entry(b).or_default();
            if s > c.topo {
                c.topo = s;
            }
        }
    }
    for (role, (b, s, why)) in &topo.picks {
        let c = cands.entry(*role).or_default().entry(*b).or_default();
        c.topo = c.topo.max(*s);
        c.ev.push(format!("topology: {why} ({s:.2})"));
    }

    // Stage 3: score.
    let mut decided: BTreeMap<Role, (usize, f64, Vec<String>)> = BTreeMap::new();
    for role in all_roles() {
        let geo = topo.geo.get(&role).copied().unwrap_or(0.5);
        let Some(list) = cands.get(&role) else {
            continue;
        };
        let has_name = list.values().any(|c| c.name > 0.0);
        let mut scored: Vec<(usize, f64, Vec<String>)> = list
            .iter()
            .map(|(&b, c)| {
                let s = if has_name {
                    0.5 * c.name + 0.3 * c.topo + 0.2 * geo
                } else {
                    0.9 * (0.6 * c.topo + 0.4 * geo)
                };
                let mut ev = c.ev.clone();
                if c.topo == 0.0 && c.name > 0.0 {
                    ev.push("topology: not on the structural chain for this role".into());
                }
                ev.push(format!("geometry: {geo:.2}"));
                (b, s, ev)
            })
            .collect();
        scored.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        let named = |v: &[(usize, f64, Vec<String>)]| -> Vec<(String, f64)> {
            v.iter().map(|x| (g.name(x.0).to_string(), x.1)).collect()
        };
        // Side conflict: the best name candidate sits on the other side.
        if let (Some(side), Some(best_name)) = (
            names::side_of(role),
            list.iter()
                .filter(|(_, c)| c.name > 0.0)
                .max_by(|a, b| a.1.name.total_cmp(&b.1.name))
                .map(|(&b, _)| b),
        ) {
            let lat = topo.side_of_point(&g, g.head(best_name));
            let geo_side = if lat > 0.0 {
                names::Side::Left
            } else {
                names::Side::Right
            };
            if lat.abs() > 0.01 * (topo.top - topo.floor) && geo_side != side {
                report.notes.push(format!(
                    "SIDE_CONFLICT:{role:?}: name '{}' is on the {:?} side by geometry",
                    g.name(best_name),
                    geo_side
                ));
            }
        }
        if let Some(extra) = topo.extra.get(&role) {
            let mut all = scored.clone();
            for &e in extra {
                if !all.iter().any(|x| x.0 == e) {
                    all.push((e, scored.first().map_or(0.0, |x| x.1), vec![]));
                }
            }
            report.ambiguous.push(Ambiguity {
                role,
                candidates: named(&all),
                reason: "EXTRA_LIMB".into(),
            });
            continue;
        }
        let Some(top) = scored.first() else { continue };
        let second = scored.get(1).map_or(0.0, |x| x.1);
        if top.1 >= MAP_THRESHOLD && top.1 - second > AMBIGUITY_MARGIN {
            decided.insert(role, (top.0, top.1, top.2.clone()));
        } else if top.1 >= 0.5 {
            let reason = if top.1 - second <= AMBIGUITY_MARGIN {
                "CLOSE_CANDIDATES"
            } else {
                "LOW_CONFIDENCE"
            };
            let keep: Vec<(usize, f64, Vec<String>)> =
                scored.iter().filter(|x| x.1 >= 0.3).cloned().collect();
            report.ambiguous.push(Ambiguity {
                role,
                candidates: named(&keep),
                reason: reason.into(),
            });
        }
    }

    // One bone, one role.
    let mut by_bone: BTreeMap<usize, Vec<Role>> = BTreeMap::new();
    for (r, (b, _, _)) in &decided {
        by_bone.entry(*b).or_default().push(*r);
    }
    for (b, roles) in by_bone {
        if roles.len() > 1 {
            for r in roles {
                if let Some((_, s, _)) = decided.remove(&r) {
                    report.ambiguous.push(Ambiguity {
                        role: r,
                        candidates: vec![(g.name(b).to_string(), s)],
                        reason: "DUPLICATE_BONE".into(),
                    });
                }
            }
        }
    }
    for (role, (b, s, ev)) in decided {
        report.mapped.push(RoleMatch {
            role,
            bone: g.name(b).to_string(),
            confidence: s,
            evidence: ev,
        });
    }
    if family == RigFamily::RigifyMetarig {
        report
            .blockers
            .push("RIGIFY_METARIG: generate the Rigify rig and map the generated rig".into());
    }
    apply_overrides(dump, ov, &mut report);
    finish(dump, &mut report);
    report
}

fn apply_overrides(dump: &RigDump, ov: &Overrides, report: &mut RoleReport) {
    for (role, bone) in &ov.roles {
        if !dump.bones.iter().any(|b| &b.name == bone) {
            report
                .blockers
                .push(format!("OVERRIDE_UNKNOWN_BONE:{role:?}:{bone}"));
            continue;
        }
        report.mapped.retain(|m| m.role != *role);
        report.ambiguous.retain(|a| a.role != *role);
        // A bone taken by an override cannot also serve another, non-overridden role.
        let mut displaced = Vec::new();
        report.mapped.retain(|m| {
            let clash = m.bone == *bone && !ov.roles.contains_key(&m.role);
            if clash {
                displaced.push(m.clone());
            }
            !clash
        });
        for m in displaced {
            report.ambiguous.push(Ambiguity {
                role: m.role,
                candidates: vec![(m.bone, m.confidence)],
                reason: "DUPLICATE_BONE".into(),
            });
        }
        report.mapped.push(RoleMatch {
            role: *role,
            bone: bone.clone(),
            confidence: 1.0,
            evidence: vec!["override".into()],
        });
    }
}

fn finish(dump: &RigDump, report: &mut RoleReport) {
    report.mapped.sort_by_key(|m| m.role);
    report.ambiguous.sort_by_key(|a| a.role);
    let mapped: BTreeSet<Role> = report.mapped.iter().map(|m| m.role).collect();
    let ambiguous: BTreeSet<Role> = report.ambiguous.iter().map(|a| a.role).collect();
    report.unmapped = Role::REQUIRED
        .iter()
        .copied()
        .filter(|r| !mapped.contains(r) && !ambiguous.contains(r))
        .collect();
    report.missing_optional = all_roles()
        .into_iter()
        .filter(|r| !Role::REQUIRED.contains(r) && !mapped.contains(r) && !ambiguous.contains(r))
        .collect();
    let mut conf = 1.0f64;
    for r in Role::REQUIRED {
        conf = conf.min(report.get(r).map_or(0.0, |m| m.confidence));
    }
    report.confidence = conf;
    report.needs_proxy_bake = report.mapped.iter().any(|m| {
        dump.bones
            .iter()
            .any(|b| b.name == m.bone && b.has_constraints)
    });
    if report.needs_proxy_bake {
        report
            .notes
            .push("PROXY_BAKE: mapped deform bones are constraint-driven".into());
    }
    for r in &report.unmapped {
        report.blockers.push(format!("UNMAPPED:{r:?}"));
    }
    for a in &report.ambiguous {
        if Role::REQUIRED.contains(&a.role) {
            report
                .blockers
                .push(format!("AMBIGUOUS:{:?}:{}", a.role, a.reason));
        }
    }
    report.blockers.sort();
    report.blockers.dedup();
    report.ok_for_push = report.refusal.is_none() && report.blockers.is_empty();
}
