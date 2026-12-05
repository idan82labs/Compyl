//! Building bodies and worlds.
//!
//! [`finalize_body`] is the one place a body is assembled; both the Forma scene loader
//! ([`world_from_scene`]) and the Blender bridge loader call it, so mass, material, role and
//! collider rules are identical for every scene source.

use std::collections::BTreeMap;
use std::sync::Arc;

use forma_core::scene::Scene;

use crate::math::{up_of, Pose, V3};
use crate::types::{Body, BodyKind, PhysMaterial, Provenance, TriMeshData, World, WorldRules};
use crate::world::colliders::{self, ColliderParams};
use crate::world::mass::{mass_properties, with_declared_mass};
use crate::world::materials::lookup;
use crate::world::roles::{self, RoleParams};
use crate::{Result, WorldError};

/// Everything a scene source knows about one object.
#[derive(Clone, Debug)]
pub struct BodySpec {
    pub name: String,
    /// Triangles in the object's own frame (any origin).
    pub mesh: TriMeshData,
    /// `world_from_object`.
    pub pose: Pose,
    pub kind: Option<BodyKind>,
    /// Declared mass, kg. Overrides density × volume; COM and inertia shape are kept.
    pub mass: Option<f64>,
    /// Declared friction / restitution; override the material's.
    pub friction: Option<f64>,
    pub restitution: Option<f64>,
    /// Material name as the user wrote it (`"Wood.001"`, `"brushed_steel"`).
    pub material: Option<String>,
}

impl BodySpec {
    pub fn new(name: impl Into<String>, mesh: TriMeshData, pose: Pose) -> Self {
        Self {
            name: name.into(),
            mesh,
            pose,
            kind: None,
            mass: None,
            friction: None,
            restitution: None,
            material: None,
        }
    }
}

/// Knobs shared by every body built in one world.
#[derive(Clone, Copy, Debug, Default)]
pub struct BuildParams {
    pub roles: RoleParams,
    pub colliders: ColliderParams,
}

/// Turns a [`BodySpec`] into a complete [`Body`]: exact or labelled mass properties, a
/// material from the table, a role, a collider, and the mesh re-expressed in a local frame
/// whose origin is the centre of mass (`rest = pose · translate(com)`; rotation unchanged).
pub fn finalize_body(spec: BodySpec, rules: &WorldRules, params: &BuildParams) -> Body {
    let BodySpec {
        name,
        mut mesh,
        pose,
        kind,
        mass,
        friction,
        restitution,
        material,
    } = spec;
    let mut notes = Vec::new();

    let mut mat: PhysMaterial = lookup(material.as_deref(), &name);
    if let Provenance::Estimated { reason } = &mat.how {
        if reason == crate::world::materials::REASON_DEFAULT {
            notes.push(format!(
                "MATERIAL_ASSUMED no match for material {:?} or name '{name}'",
                material.as_deref().unwrap_or("")
            ));
        }
    }
    if let Some(f) = friction {
        mat.friction = f;
        notes.push("FRICTION_DECLARED".into());
    }
    if let Some(r) = restitution {
        mat.restitution = r;
        notes.push("RESTITUTION_DECLARED".into());
    }

    let report = mass_properties(&mesh, mat.density);
    mesh.watertight = report.check.watertight;
    notes.extend(report.notes);
    let mut mp = report.props;
    if let Some(m) = mass {
        mp = with_declared_mass(&mp, m);
        notes.push("MASS_DECLARED".into());
    }

    // Re-express the mesh at the COM.
    let com = mp.com_local;
    for v in &mut mesh.verts {
        *v -= com;
    }
    mp.com_local = V3::ZERO;
    let rest = pose * Pose::from_translation(com);

    // Role from the world-axis size.
    let up = up_of(rules.gravity);
    let size = world_size(&mesh, &rest);
    let role = roles::decide(&name, kind, size, up, mp.mass, mp.volume, &params.roles);
    notes.extend(role.note);

    let choice = colliders::choose(&mesh, role.kind, mp.volume, &params.colliders);
    notes.extend(choice.notes);

    Body {
        name,
        kind: role.kind,
        mesh: Arc::new(mesh),
        rest,
        collider: choice.shape,
        mass: mp,
        material: mat,
        notes,
    }
}

fn world_size(mesh: &TriMeshData, pose: &Pose) -> V3 {
    let mut it = mesh.verts.iter().map(|v| pose.transform_point(*v));
    let Some(first) = it.next() else {
        return V3::ZERO;
    };
    let (lo, hi) = it.fold((first, first), |(lo, hi), p| (lo.min(p), hi.max(p)));
    hi - lo
}

/// Per-part overrides when loading a Forma scene.
#[derive(Clone, Debug, Default)]
pub struct PartOverrides {
    pub kind: Option<BodyKind>,
    pub mass: Option<f64>,
    pub friction: Option<f64>,
    pub restitution: Option<f64>,
    pub material: Option<String>,
}

/// Options for [`world_from_scene`].
#[derive(Clone, Debug, Default)]
pub struct FromFormaOptions {
    pub rules: WorldRules,
    pub build: BuildParams,
    /// Keyed by part name.
    pub overrides: BTreeMap<String, PartOverrides>,
    pub fps: Option<f64>,
}

/// Triangulates a Forma part into a [`TriMeshData`] in metres and names its dominant
/// material (by face area). Returns `(mesh, material name, number of distinct materials)`.
pub fn part_trimesh(
    mesh: &forma_core::mesh::PolyMesh,
    meters_per_unit: f64,
) -> (TriMeshData, Option<String>, usize) {
    let verts: Vec<V3> = mesh
        .verts
        .iter()
        .map(|v| V3::new(v.x, v.y, v.z) * meters_per_unit)
        .collect();
    let mut tris = Vec::new();
    let mut area_by_mat: BTreeMap<u16, f64> = BTreeMap::new();
    for fi in 0..mesh.faces.len() {
        let mat = mesh.faces[fi].mat_id;
        for t in mesh.triangulate_face(fi) {
            let a = verts[t[0]];
            let b = verts[t[1]];
            let c = verts[t[2]];
            *area_by_mat.entry(mat).or_insert(0.0) += 0.5 * (b - a).cross(c - a).length();
            tris.push([t[0] as u32, t[1] as u32, t[2] as u32]);
        }
    }
    let dominant = area_by_mat
        .iter()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .and_then(|(id, _)| mesh.materials.get(usize::from(*id)))
        .map(|m| m.name.clone())
        .filter(|n| !n.is_empty());
    let n_mats = area_by_mat
        .keys()
        .filter(|id| mesh.materials.get(usize::from(**id)).is_some())
        .count();
    (
        TriMeshData {
            verts,
            tris,
            watertight: false,
        },
        dominant,
        n_mats,
    )
}

/// Builds a [`World`] from every named part of a Forma scene. Part vertices are world
/// coordinates in the scene unit; they are converted to metres.
pub fn world_from_scene(scene: &Scene, opts: &FromFormaOptions) -> Result<World> {
    let mpu = scene.unit.meters_per_unit();
    let mut bodies = Vec::new();
    for name in scene.part_names() {
        let part = scene
            .get_part(&name)
            .map_err(|e| WorldError::NotFound(format!("{name}: {e}")))?;
        let (mesh, mat_name, n_mats) = part_trimesh(part, mpu);
        if mesh.tris.is_empty() {
            continue;
        }
        let ov = opts.overrides.get(&name).cloned().unwrap_or_default();
        let spec = BodySpec {
            name,
            mesh,
            pose: Pose::IDENTITY,
            kind: ov.kind,
            mass: ov.mass,
            friction: ov.friction,
            restitution: ov.restitution,
            material: ov.material.or(mat_name),
        };
        let mut body = finalize_body(spec, &opts.rules, &opts.build);
        if n_mats > 1 {
            body.notes.push(format!(
                "MULTI_MATERIAL {n_mats} materials, dominant '{}' used for the whole part",
                body.material.name
            ));
        }
        bodies.push(body);
    }
    Ok(World {
        rules: opts.rules.clone(),
        bodies,
        characters: Vec::new(),
        fps: opts.fps.unwrap_or(24.0),
        frame_start: 1,
    })
}
