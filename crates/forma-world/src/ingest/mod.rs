//! Scene ingest: a pulled Blender scene (or a Forma script) becomes a [`World`] plus an
//! itemised [`Report`] of everything the engine had to guess.
//!
//! Precedence for every body property: **user override > declared in the .blend > inferred
//! by the engine**. The engine decides through the one shared path
//! ([`crate::world::finalize_body`]), so roles, materials, mass properties and colliders are
//! identical for every scene source. Each body records where each property came from
//! ([`Source`]), and every guess the agent may want to correct is a [`Finding`] whose `fix`
//! is a literal command (`world set crate.mass=12`).
//!
//! Skinned meshes are never bodies: the loader hands them over separately and each
//! armature becomes a [`crate::skeleton::Character`] through [`crate::rig::map_roles`] and
//! [`crate::rig::build_character`].
//!
//! Finding codes (all `Warn`; ingest never fails a scene):
//! `MASS_EST` (open/degenerate mesh, mass from hull or box volume), `MATERIAL_ASSUMED`
//! (no table material matched), `ROLE_GUESSED` (generic object name, role from the default
//! rules), `RB_MASS_DEFAULT` (rigid body still has Blender's 1 kg default),
//! `RIG_AMBIGUOUS`, `RIG_UNMAPPED`, `RIG_REFUSED`, `GRAVITY_OFF`, `HIDDEN_SKIPPED`,
//! `OVERRIDE_UNKNOWN`, and the manifest's own warning codes passed through unchanged.

use std::collections::{BTreeMap, BTreeSet};

use crate::bridge::load::{LoadedScene, RigidBodyHint};
use crate::math::{Pose, V3};
use crate::rig::{self, BuildOptions as RigBuildOptions};
use crate::skeleton::Role;
use crate::types::{
    BodyKind, Finding, PhysMaterial, Provenance, Report, Severity, TriMeshData, World, WorldRules,
};
use crate::world::{finalize_body, BodySpec, BuildParams};
use crate::Result;

/// Where a property's value came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Set by the agent (`world set …`).
    Override,
    /// Declared in the scene file (Blender rigid-body settings).
    Declared,
    /// Decided by the engine (name, size, material table, geometry).
    Inferred,
}

impl Source {
    /// Short word for replies: `set`, `blend`, `inferred`.
    pub fn tag(self) -> &'static str {
        match self {
            Source::Override => "set",
            Source::Declared => "blend",
            Source::Inferred => "inferred",
        }
    }
}

/// Agent overrides of one body.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BodyOverride {
    pub kind: Option<BodyKind>,
    pub mass: Option<f64>,
    pub material: Option<String>,
    pub friction: Option<f64>,
    pub restitution: Option<f64>,
}

/// Agent overrides of one character (keyed by armature object name).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CharOverride {
    pub mass: Option<f64>,
    /// Role → bone name.
    pub bones: BTreeMap<Role, String>,
}

/// Everything the agent has set. Applied on top of the scene on every ingest.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Overrides {
    pub gravity: Option<V3>,
    pub fps: Option<f64>,
    pub seed: Option<u64>,
    pub bodies: BTreeMap<String, BodyOverride>,
    pub chars: BTreeMap<String, CharOverride>,
    /// Objects whose only animation is a placement hold written by `world place`: that
    /// animation does not make them kinematic.
    pub held: BTreeSet<String>,
}

/// Knobs that are not agent overrides.
#[derive(Clone, Copy, Debug)]
pub struct IngestOptions {
    pub build: BuildParams,
    /// Build characters from the best candidate of ambiguous roles (each guess is reported
    /// as `RIG_AMBIGUOUS`). Default true: the agent sees the guess and can pin it.
    pub accept_ambiguous: bool,
}

impl Default for IngestOptions {
    fn default() -> Self {
        Self {
            build: BuildParams::default(),
            accept_ambiguous: true,
        }
    }
}

/// Provenance of one body's properties, same order as `World::bodies`.
#[derive(Clone, Debug)]
pub struct BodyInfo {
    pub name: String,
    pub role: Source,
    /// Why the role is what it is (`name 'table'`, `rigid body PASSIVE`, `animated`, ...).
    pub role_rule: String,
    pub mass: Source,
    pub material: Source,
    pub friction: Source,
    /// `object_from_body`: the scene object's frame expressed from the body frame (the body
    /// frame sits at the centre of mass). Object pose = body rest · this⁻¹… see
    /// [`BodyInfo::object_pose`].
    pub body_in_object: Pose,
    /// The scene object this body came from (Blender object name or Forma part).
    pub object: String,
    pub is_instance: bool,
    pub animated: bool,
    /// Why the mesh is not watertight (`OPEN_MESH`, ...), when it is not.
    pub mesh_issue: Option<String>,
    pub generic_name: bool,
}

impl BodyInfo {
    /// The scene object's world pose for a body rest pose.
    pub fn object_pose(&self, rest: &Pose) -> Pose {
        *rest * self.body_in_object.inverse()
    }
}

/// One armature and what became of it.
#[derive(Clone, Debug)]
pub struct CharInfo {
    pub name: String,
    /// Rig family code (`MIXAMO`, `RIGIFY_GENERATED`, ...).
    pub family: String,
    /// Minimum confidence over the required roles.
    pub confidence: f64,
    pub roles_mapped: usize,
    pub roles_required: usize,
    /// Index into `World::characters` when the character was built.
    pub built: Option<usize>,
    pub height: f64,
    pub mass: f64,
    pub mass_how: Provenance,
    pub mass_src: Source,
    pub skins: Vec<String>,
    pub refused: Option<String>,
}

/// Scene-wide facts for the reply header.
#[derive(Clone, Debug)]
pub struct SceneInfo {
    /// `blend`, `script` or `manifest`.
    pub source_kind: String,
    /// `5.3` for Blender scenes.
    pub blender: Option<String>,
    pub fps: f64,
    pub frame_start: i32,
    pub frame_end: i32,
    /// Metres per Blender unit.
    pub bu_to_m: f64,
    pub gravity_src: Source,
    pub fps_src: Source,
    /// Cameras: `(name, world pose)`.
    pub cameras: Vec<(String, Pose)>,
}

/// Result of an ingest.
#[derive(Clone, Debug)]
pub struct Ingested {
    pub world: World,
    pub report: Report,
    pub bodies: Vec<BodyInfo>,
    pub chars: Vec<CharInfo>,
    pub info: SceneInfo,
}

impl Ingested {
    pub fn body_index(&self, name: &str) -> Option<usize> {
        self.world.bodies.iter().position(|b| b.name == name)
    }
    pub fn char_info(&self, name: &str) -> Option<&CharInfo> {
        self.chars.iter().find(|c| c.name == name)
    }
}

/// Blender's default primitive names: an object called like this was never named by a
/// person, so name-based guesses about it are weak.
const GENERIC_TOKENS: &[&str] = &[
    "cube",
    "plane",
    "cylinder",
    "sphere",
    "uv",
    "ico",
    "icosphere",
    "cone",
    "torus",
    "mesh",
    "object",
    "suzanne",
    "monkey",
    "circle",
    "grid",
    "untitled",
    "body",
    "geo",
    "geometry",
    "obj",
    "shape",
];

/// True when every token of `name` is a default primitive word or a number.
pub fn is_generic_name(name: &str) -> bool {
    let toks = crate::world::materials::tokens(name);
    !toks.is_empty()
        && toks
            .iter()
            .all(|t| GENERIC_TOKENS.contains(&t.as_str()) || t.chars().all(|c| c.is_ascii_digit()))
}

/// What a scene source knows about one rigid object before the engine decides.
struct Raw {
    name: String,
    mesh: TriMeshData,
    pose: Pose,
    material: Option<String>,
    hint: Option<RigidBodyHint>,
    animated: bool,
    is_instance: bool,
}

/// Every role name, for parsing (`LeftUpperLeg`, case-insensitive, `_` ignored).
pub const ALL_ROLES: [Role; 22] = [
    Role::Hips,
    Role::Spine,
    Role::Chest,
    Role::UpperChest,
    Role::Neck,
    Role::Head,
    Role::LeftShoulder,
    Role::LeftUpperArm,
    Role::LeftLowerArm,
    Role::LeftHand,
    Role::RightShoulder,
    Role::RightUpperArm,
    Role::RightLowerArm,
    Role::RightHand,
    Role::LeftUpperLeg,
    Role::LeftLowerLeg,
    Role::LeftFoot,
    Role::LeftToes,
    Role::RightUpperLeg,
    Role::RightLowerLeg,
    Role::RightFoot,
    Role::RightToes,
];

/// Role from its name (`LeftUpperLeg`, `left_upper_leg`, `leftupperleg`).
pub fn parse_role(s: &str) -> Option<Role> {
    let key: String = s
        .chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .collect::<String>()
        .to_ascii_lowercase();
    ALL_ROLES
        .into_iter()
        .find(|r| format!("{r:?}").to_ascii_lowercase() == key)
}

/// Role name as written in replies and commands.
pub fn role_name(r: Role) -> String {
    format!("{r:?}")
}

fn warn(
    code: &str,
    subject: &str,
    value: f64,
    unit: &'static str,
    message: String,
    fix: Option<String>,
    how: Provenance,
) -> Finding {
    Finding {
        code: code.into(),
        severity: Severity::Warn,
        subject: subject.into(),
        frames: None,
        value,
        limit: 0.0,
        unit,
        message,
        fix,
        how,
    }
}

fn est(reason: &str) -> Provenance {
    Provenance::Estimated {
        reason: reason.into(),
    }
}

/// Rounds a mass for a fix command: 2 significant digits, at least 0.001 kg.
pub fn round_sig(x: f64, sig: i32) -> f64 {
    if !(x.is_finite()) || x == 0.0 {
        return 0.0;
    }
    let mag = x.abs().log10().floor() as i32;
    let p = 10f64.powi(sig - 1 - mag);
    (x * p).round() / p
}

/// Number as it appears in commands: shortest of up to 6 decimals, no trailing zeros.
pub fn num_text(x: f64) -> String {
    let mut s = format!("{x:.6}");
    if s.contains('.') {
        while s.ends_with('0') {
            s.pop();
        }
        if s.ends_with('.') {
            s.pop();
        }
    }
    if s == "-0" {
        s = "0".into();
    }
    s
}

/// `(what is wrong with the mesh, which volume was used)` for a `MASS_EST` reason code.
fn mass_reason_text(reason: &str) -> (&'static str, &'static str) {
    let cause = if reason.starts_with("OPEN_MESH") {
        "open mesh"
    } else if reason.starts_with("NON_MANIFOLD") {
        "non-manifold mesh"
    } else if reason.starts_with("BAD_WINDING") {
        "inconsistent winding"
    } else if reason.starts_with("EMPTY_MESH") {
        "empty mesh"
    } else {
        "no enclosed volume"
    };
    let vol = match reason.rsplit('_').next().unwrap_or("") {
        "HULL" => "hull volume",
        "BBOX" => "bounding-box volume",
        _ => "zero volume",
    };
    (cause, vol)
}

fn build_rules(base: &WorldRules, ov: &Overrides) -> (WorldRules, Source) {
    let mut rules = base.clone();
    let mut src = Source::Declared;
    if let Some(g) = ov.gravity {
        rules.gravity = g;
        src = Source::Override;
    }
    if let Some(s) = ov.seed {
        rules.seed = s;
    }
    (rules, src)
}

/// Ingest a pulled Blender scene.
pub fn build(scene: &LoadedScene, ov: &Overrides, opts: &IngestOptions) -> Result<Ingested> {
    let m = &scene.meta;
    let base = WorldRules {
        gravity: m.gravity,
        ..WorldRules::default()
    };
    let (rules, gravity_src) = build_rules(&base, ov);
    let mut findings = Vec::new();
    for w in &scene.warnings {
        findings.push(warn(
            &w.code,
            &w.subject,
            0.0,
            "",
            if w.message.is_empty() {
                format!("reported by the scene pull for '{}'", w.subject)
            } else {
                w.message.clone()
            },
            None,
            Provenance::Exact,
        ));
    }
    if !m.use_gravity && ov.gravity.is_none() {
        findings.push(warn(
            "GRAVITY_OFF",
            "scene",
            0.0,
            "m/s²",
            "scene gravity is disabled in the .blend; the world has no gravity".into(),
            Some("world set gravity=9.81".into()),
            Provenance::Exact,
        ));
    }
    let mut raws = Vec::new();
    let mut hidden = Vec::new();
    for o in &scene.objects {
        if !o.visible_render && o.rigid_body.is_none() {
            hidden.push(o.name.clone());
            continue;
        }
        raws.push(Raw {
            name: o.name.clone(),
            mesh: (*o.mesh).clone(),
            pose: o.pose,
            material: o.materials.first().cloned(),
            hint: o.rigid_body.clone(),
            animated: o.animated && !ov.held.contains(&o.name),
            is_instance: o.is_instance,
        });
    }
    if !hidden.is_empty() {
        let shown: Vec<&str> = hidden.iter().take(3).map(String::as_str).collect();
        findings.push(warn(
            "HIDDEN_SKIPPED",
            "scene",
            hidden.len() as f64,
            "objects",
            format!(
                "{} render-hidden meshes without rigid body are not bodies: {}{}",
                hidden.len(),
                shown.join(", "),
                if hidden.len() > 3 { ", …" } else { "" }
            ),
            None,
            Provenance::Exact,
        ));
    }
    let (bodies, infos) = build_bodies(raws, &rules, ov, opts, &mut findings);

    // Characters.
    let mut characters = Vec::new();
    let mut chars = Vec::new();
    for (k, dump) in scene.rigs.iter().enumerate() {
        let cov = ov.chars.get(&dump.object).cloned().unwrap_or_default();
        let rov = rig::Overrides {
            roles: cov.bones.clone(),
            gravity: Some(rules.gravity),
        };
        let rep = rig::map_roles(dump, &rov);
        let skins = scene
            .rig_extras
            .get(k)
            .map(|e| e.skins.clone())
            .unwrap_or_default();
        let required = Role::REQUIRED.len();
        let mapped = Role::REQUIRED
            .iter()
            .filter(|r| rep.get(**r).is_some())
            .count();
        let mut info = CharInfo {
            name: dump.object.clone(),
            family: rep.family.code().to_string(),
            confidence: rep.confidence,
            roles_mapped: mapped,
            roles_required: required,
            built: None,
            height: 0.0,
            mass: 0.0,
            mass_how: est("NOT_BUILT"),
            mass_src: if cov.mass.is_some() {
                Source::Override
            } else {
                Source::Inferred
            },
            skins,
            refused: rep.refusal.clone(),
        };
        if let Some(r) = &rep.refusal {
            findings.push(warn(
                "RIG_REFUSED",
                &dump.object,
                0.0,
                "",
                format!("armature is not used as a character: {r}"),
                None,
                Provenance::Exact,
            ));
            chars.push(info);
            continue;
        }
        let amb: Vec<_> = rep
            .ambiguous
            .iter()
            .filter(|a| !cov.bones.contains_key(&a.role))
            .collect();
        if let Some(first) = amb.first() {
            let parts: Vec<String> = amb
                .iter()
                .take(3)
                .map(|a| {
                    let c: Vec<String> = a
                        .candidates
                        .iter()
                        .take(2)
                        .map(|(b, p)| format!("{b} {p:.2}"))
                        .collect();
                    format!("{} ({})", role_name(a.role), c.join(" vs "))
                })
                .collect();
            let fix = first.candidates.first().map(|(b, _)| {
                format!(
                    "world set {}.bone.{}={b}",
                    dump.object,
                    role_name(first.role)
                )
            });
            findings.push(warn(
                "RIG_AMBIGUOUS",
                &dump.object,
                amb.len() as f64,
                "roles",
                format!(
                    "{} role(s) guessed: {}{}",
                    amb.len(),
                    parts.join(", "),
                    if amb.len() > 3 { ", …" } else { "" }
                ),
                fix,
                est("RIG_AMBIGUOUS"),
            ));
        }
        let bo = RigBuildOptions {
            mass: cov.mass,
            accept_ambiguous: opts.accept_ambiguous,
        };
        match rig::build_character(dump, &rep, &bo) {
            Ok(ch) => {
                info.height = ch.height;
                info.mass = ch.skeleton.total_mass();
                info.mass_how = ch.mass_how.clone();
                info.roles_mapped = Role::REQUIRED
                    .iter()
                    .filter(|r| ch.skeleton.roles.contains_key(r))
                    .count();
                info.built = Some(characters.len());
                characters.push(ch);
            }
            Err(e) => {
                let missing: Vec<String> = rep.unmapped.iter().map(|r| role_name(*r)).collect();
                let fix = rep
                    .unmapped
                    .first()
                    .map(|r| format!("world set {}.bone.{}=<bone>", dump.object, role_name(*r)));
                findings.push(warn(
                    "RIG_UNMAPPED",
                    &dump.object,
                    missing.len() as f64,
                    "roles",
                    format!(
                        "no character built: {}{}",
                        e,
                        if missing.is_empty() {
                            String::new()
                        } else {
                            format!(" (missing {})", missing.join(", "))
                        }
                    ),
                    fix,
                    Provenance::Exact,
                ));
            }
        }
        chars.push(info);
    }
    for name in ov.chars.keys() {
        if !scene.rigs.iter().any(|r| &r.object == name) {
            findings.push(override_unknown(name));
        }
    }

    let fps = ov.fps.unwrap_or(m.fps);
    let world = World {
        rules,
        bodies,
        characters,
        fps,
        frame_start: m.frame_start,
    };
    let bv = &m.blender_version;
    Ok(Ingested {
        world,
        report: Report { findings },
        bodies: infos,
        chars,
        info: SceneInfo {
            source_kind: "blend".into(),
            blender: (bv.len() >= 2).then(|| format!("{}.{}", bv[0], bv[1])),
            fps,
            frame_start: m.frame_start,
            frame_end: m.frame_end,
            bu_to_m: m.bu_to_m,
            gravity_src,
            fps_src: if ov.fps.is_some() {
                Source::Override
            } else {
                Source::Declared
            },
            cameras: scene
                .cameras
                .iter()
                .map(|c| (c.object.clone(), c.pose))
                .collect(),
        },
    })
}

/// Ingest a Forma scene (from a `.fp` script). Part vertices are world coordinates in the
/// scene unit; every part becomes a body with an identity object pose.
pub fn build_forma(
    scene: &forma_core::scene::Scene,
    ov: &Overrides,
    opts: &IngestOptions,
) -> Result<Ingested> {
    let (rules, gravity_src) = build_rules(&WorldRules::default(), ov);
    let mpu = scene.unit.meters_per_unit();
    let mut raws = Vec::new();
    for name in scene.part_names() {
        let part = scene
            .get_part(&name)
            .map_err(|e| crate::WorldError::NotFound(format!("{name}: {e}")))?;
        let (mesh, mat, _) = crate::world::from_forma::part_trimesh(part, mpu);
        if mesh.tris.is_empty() {
            continue;
        }
        raws.push(Raw {
            name,
            mesh,
            pose: Pose::IDENTITY,
            material: mat,
            hint: None,
            animated: false,
            is_instance: false,
        });
    }
    let mut findings = Vec::new();
    let (bodies, infos) = build_bodies(raws, &rules, ov, opts, &mut findings);
    let fps = ov.fps.unwrap_or(24.0);
    Ok(Ingested {
        world: World {
            rules,
            bodies,
            characters: Vec::new(),
            fps,
            frame_start: 1,
        },
        report: Report { findings },
        bodies: infos,
        chars: Vec::new(),
        info: SceneInfo {
            source_kind: "script".into(),
            blender: None,
            fps,
            frame_start: 1,
            frame_end: 1,
            bu_to_m: 1.0,
            gravity_src: if ov.gravity.is_some() {
                gravity_src
            } else {
                Source::Inferred
            },
            fps_src: if ov.fps.is_some() {
                Source::Override
            } else {
                Source::Inferred
            },
            cameras: Vec::new(),
        },
    })
}

fn override_unknown(name: &str) -> Finding {
    warn(
        "OVERRIDE_UNKNOWN",
        name,
        0.0,
        "",
        format!("a setting targets '{name}', which is not in the scene (renamed or deleted?)"),
        None,
        Provenance::Exact,
    )
}

fn kind_word(k: BodyKind) -> &'static str {
    match k {
        BodyKind::Static => "static",
        BodyKind::Dynamic => "dynamic",
        BodyKind::Kinematic => "kinematic",
    }
}

fn build_bodies(
    raws: Vec<Raw>,
    rules: &WorldRules,
    ov: &Overrides,
    opts: &IngestOptions,
    findings: &mut Vec<Finding>,
) -> (Vec<crate::types::Body>, Vec<BodyInfo>) {
    let mut bodies = Vec::with_capacity(raws.len());
    let mut infos = Vec::with_capacity(raws.len());
    for raw in raws {
        let bo = ov.bodies.get(&raw.name).cloned().unwrap_or_default();
        let hint = raw.hint.as_ref();
        let (kind, role_src, mut role_rule) = if let Some(k) = bo.kind {
            (Some(k), Source::Override, "set".to_string())
        } else if let Some(h) = hint {
            let k = if h.kind == BodyKind::Dynamic && !h.enabled {
                BodyKind::Static
            } else {
                h.kind
            };
            (
                Some(k),
                Source::Declared,
                format!("rigid body {}", h.blender_type),
            )
        } else if raw.animated {
            (
                Some(BodyKind::Kinematic),
                Source::Inferred,
                "animated".to_string(),
            )
        } else {
            (None, Source::Inferred, String::new())
        };
        let declared_dynamic = hint.is_some_and(|h| h.kind == BodyKind::Dynamic);
        let (mass, mass_src) = if let Some(m) = bo.mass {
            (Some(m), Source::Override)
        } else if declared_dynamic && bo.kind.is_none_or(|k| k == BodyKind::Dynamic) {
            (hint.map(|h| h.mass), Source::Declared)
        } else {
            (None, Source::Inferred)
        };
        let (friction, friction_src) = match (bo.friction, hint) {
            (Some(f), _) => (Some(f), Source::Override),
            (None, Some(h)) => (Some(h.friction), Source::Declared),
            _ => (None, Source::Inferred),
        };
        let restitution = bo.restitution.or(hint.map(|h| h.restitution));
        let material_src = if bo.material.is_some() {
            Source::Override
        } else {
            Source::Inferred
        };
        let material = bo.material.clone().or(raw.material.clone());
        let raw_mesh_for_estimate = (mass_src == Source::Declared
            && mass.is_some_and(|m| (m - 1.0).abs() < 1e-9))
        .then(|| raw.mesh.clone());
        let spec = BodySpec {
            name: raw.name.clone(),
            mesh: raw.mesh,
            pose: raw.pose,
            kind,
            mass,
            friction,
            restitution,
            material,
        };
        let body = finalize_body(spec, rules, &opts.build);
        let body_in_object = raw.pose.inverse() * body.rest;
        if role_rule.is_empty() {
            role_rule = body
                .notes
                .iter()
                .find_map(|n| n.strip_prefix("ROLE_GUESSED "))
                .and_then(|s| {
                    let open = s.find('(')?;
                    Some(s[open + 1..].trim_end_matches(')').to_string())
                })
                .unwrap_or_else(|| "default".into());
        }
        let generic = is_generic_name(&raw.name);
        let mesh_issue = body
            .notes
            .iter()
            .find_map(|n| n.strip_prefix("MASS_EST "))
            .map(|r| r.split('_').take(2).collect::<Vec<_>>().join("_"));
        let mass_reason = body
            .notes
            .iter()
            .find_map(|n| n.strip_prefix("MASS_EST "))
            .map(str::to_string);

        // Findings.
        let name = body.name.clone();
        if body.kind == BodyKind::Dynamic && mass_src == Source::Inferred {
            if let Some(reason) = &mass_reason {
                let m = round_sig(body.mass.mass, 2);
                let (cause, vol) = mass_reason_text(reason);
                findings.push(warn(
                    "MASS_EST",
                    &name,
                    body.mass.mass,
                    "kg",
                    format!(
                        "{cause}: {} kg = {vol} × {} density [estimated]",
                        num_text(m),
                        body.material.name
                    ),
                    Some(format!("world set {name}.mass={}", num_text(m))),
                    body.mass.how.clone(),
                ));
            }
        }
        if material_src == Source::Inferred
            && body.notes.iter().any(|n| n.starts_with("MATERIAL_ASSUMED"))
        {
            let PhysMaterial {
                density, friction, ..
            } = body.material;
            findings.push(warn(
                "MATERIAL_ASSUMED",
                &name,
                density,
                "kg/m³",
                format!(
                    "no known material in '{name}' or its material; assumed {} kg/m³, μ {} [estimated]",
                    num_text(density),
                    num_text(friction)
                ),
                Some("ask materials()".into()),
                body.material.how.clone(),
            ));
        }
        if generic && role_src == Source::Inferred {
            let other = if body.kind == BodyKind::Dynamic {
                BodyKind::Static
            } else {
                BodyKind::Dynamic
            };
            findings.push(warn(
                "ROLE_GUESSED",
                &name,
                0.0,
                "",
                format!(
                    "unnamed object guessed {} ({role_rule})",
                    kind_word(body.kind)
                ),
                Some(format!("world set {name}.role={}", kind_word(other))),
                est("ROLE_GUESSED"),
            ));
        }
        if let Some(mesh) = raw_mesh_for_estimate {
            let r = crate::world::mass::mass_properties(&mesh, body.material.density);
            let e = r.props.mass;
            if e > 0.0 && !(0.5..=2.0).contains(&e) {
                let m = round_sig(e, 2);
                findings.push(warn(
                    "RB_MASS_DEFAULT",
                    &name,
                    1.0,
                    "kg",
                    format!(
                        "rigid-body mass is Blender's default 1 kg; volume × {} density gives {} kg [estimated]",
                        body.material.name,
                        num_text(m)
                    ),
                    Some(format!("world set {name}.mass={}", num_text(m))),
                    est("RB_MASS_DEFAULT"),
                ));
            }
        }
        infos.push(BodyInfo {
            name: name.clone(),
            role: role_src,
            role_rule,
            mass: mass_src,
            material: material_src,
            friction: friction_src,
            body_in_object,
            object: name,
            is_instance: raw.is_instance,
            animated: raw.animated,
            mesh_issue,
            generic_name: generic,
        });
        bodies.push(body);
    }
    for name in ov.bodies.keys() {
        if !infos.iter().any(|b| &b.name == name) {
            findings.push(override_unknown(name));
        }
    }
    (bodies, infos)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generic_names() {
        assert!(is_generic_name("Cube.001"));
        assert!(is_generic_name("Cylinder"));
        assert!(!is_generic_name("mug"));
        assert!(!is_generic_name("Cube_crate"));
    }

    #[test]
    fn roles_parse() {
        assert_eq!(parse_role("LeftUpperLeg"), Some(Role::LeftUpperLeg));
        assert_eq!(parse_role("left_upper_leg"), Some(Role::LeftUpperLeg));
        assert_eq!(parse_role("tail"), None);
    }

    #[test]
    fn rounding() {
        assert_eq!(round_sig(12.345, 2), 12.0);
        assert_eq!(round_sig(0.01234, 2), 0.012);
        assert_eq!(num_text(12.0), "12");
        assert_eq!(num_text(-0.0), "0");
        assert_eq!(num_text(0.125), "0.125");
    }
}
