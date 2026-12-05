//! MuJoCo MJCF export of the articulated model (robotics interchange, first piece).
//!
//! The XML is the *same* model the engine's inverse dynamics use, body for body:
//! * one `<body>` per [`Model`] body in depth-first order (MuJoCo's body/DOF order equals
//!   the model's, so qpos/qvel vectors are exchanged without permutation);
//! * the base carries a `<freejoint>` (qpos `x y z qw qx qy qz`, qvel `v_world ω_local`);
//!   every other body a `<joint type="ball">` at its origin (qpos `qw qx qy qz` relative to
//!   the rest frame, qvel `ω_local`), with `armature` only on helper-only subtrees;
//! * child `pos`/`quat` are the skeleton's `rest_local`; the base's `pos`/`quat` are the
//!   character's rest pose (MuJoCo's `qpos0`);
//! * `<inertial>` carries mass, COM and the full inertia tensor about the COM in body axes;
//!   `inertiafromgeom="false"`, so collision geoms never add mass;
//! * gravity and timestep from `WorldRules`; angles in radians; units m, kg, s;
//! * optional collision proxies (character geoms collide with the world only:
//!   `contype=1 conaffinity=0` on the character, `contype=0 conaffinity=1` on the world):
//!   contact points as spheres resting on the sole, other segments as bone capsules;
//!   static world bodies as boxes, spheres, capsules or meshes (MuJoCo collides with the
//!   convex hull of a mesh); dynamic and kinematic world bodies are not exported;
//! * a `<site>` at every skeleton contact point (`contact_<i>`), for force application and
//!   for checking forward kinematics independently.
//!
//! Joint ranges are not exported: anatomical ranges are per anatomical axis, which a MuJoCo
//! ball-joint cone cannot express.

use std::fmt::Write as _;

use crate::idyn::model::{JointType, Model, ModelOptions};
use crate::math::{Pose, M3, V3};
use crate::skeleton::Character;
use crate::types::{BodyKind, ColliderShape, World, WorldRules};
use crate::Result;

/// Options for [`export_model`].
#[derive(Clone, Debug)]
pub struct MjcfOptions {
    /// Emit collision proxies for the character and the world's static bodies.
    pub collision: bool,
    /// Radius of the contact-point spheres, as a fraction of the character's height.
    pub contact_radius_frac: f64,
    /// Emit sites at the contact points.
    pub sites: bool,
}

impl Default for MjcfOptions {
    fn default() -> Self {
        Self {
            collision: true,
            contact_radius_frac: 0.006,
            sites: true,
        }
    }
}

/// MJCF of `character` (with `world`'s gravity, timestep and static collision geometry when
/// given; Earth gravity and no world geometry otherwise).
pub fn export(character: &Character, world: Option<&World>) -> Result<String> {
    let rules = world.map_or_else(WorldRules::default, |w| w.rules.clone());
    let model = Model::build(character, &ModelOptions::new(rules.gravity))?;
    Ok(export_model(
        &model,
        character,
        world,
        &MjcfOptions::default(),
    ))
}

/// Shortest round-trip decimal of a float.
fn f(x: f64) -> String {
    if x == 0.0 {
        "0".to_string()
    } else {
        format!("{x}")
    }
}

fn v(x: V3) -> String {
    format!("{} {} {}", f(x.x), f(x.y), f(x.z))
}

fn q(p: &Pose) -> String {
    let r = p.rotation;
    format!("{} {} {} {}", f(r.w), f(r.x), f(r.y), f(r.z))
}

fn esc(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

fn full_inertia(i: &M3) -> String {
    // ixx iyy izz ixy ixz iyz (symmetric part).
    let c = |r: usize, k: usize| 0.5 * (i.col(k)[r] + i.col(r)[k]);
    format!(
        "{} {} {} {} {} {}",
        f(c(0, 0)),
        f(c(1, 1)),
        f(c(2, 2)),
        f(c(0, 1)),
        f(c(0, 2)),
        f(c(1, 2))
    )
}

/// Names of the qvel entries (`<body>:vx`, …, `<body>:wz`).
pub fn dof_names(model: &Model) -> Vec<String> {
    let mut out = Vec::with_capacity(model.nv);
    for b in &model.bodies {
        let comps: &[&str] = match b.jtype {
            JointType::Free => &["vx", "vy", "vz", "wx", "wy", "wz"],
            JointType::Ball => &["wx", "wy", "wz"],
        };
        for c in comps {
            out.push(format!("{}:{c}", b.name));
        }
    }
    out
}

/// Names of the qpos entries.
pub fn qpos_names(model: &Model) -> Vec<String> {
    let mut out = Vec::with_capacity(model.nq);
    for b in &model.bodies {
        let comps: &[&str] = match b.jtype {
            JointType::Free => &["x", "y", "z", "qw", "qx", "qy", "qz"],
            JointType::Ball => &["qw", "qx", "qy", "qz"],
        };
        for c in comps {
            out.push(format!("{}:{c}", b.name));
        }
    }
    out
}

/// MJCF of a built model.
pub fn export_model(
    model: &Model,
    ch: &Character,
    world: Option<&World>,
    opts: &MjcfOptions,
) -> String {
    let dt = world.map_or(WorldRules::default().dt, |w| w.rules.dt);
    let mut s = String::new();
    let _ = writeln!(s, "<mujoco model=\"{}\">", esc(&model.name));
    let _ = writeln!(
        s,
        "  <!-- forma-world idyn MJCF. Units m kg s rad. Masses/COMs: {}; inertia: {}. \
         Notes: {} -->",
        esc(&format!("{:?}", model.mass_how)),
        esc(&format!("{:?}", model.inertia_how())),
        esc(&model.notes.join(" "))
    );
    let _ = writeln!(
        s,
        "  <compiler angle=\"radian\" inertiafromgeom=\"false\" autolimits=\"true\"/>"
    );
    let _ = writeln!(
        s,
        "  <option gravity=\"{}\" timestep=\"{}\"/>",
        v(model.gravity),
        f(dt)
    );
    // World meshes as assets.
    let mut assets = String::new();
    let mut world_geoms = String::new();
    if opts.collision {
        if let Some(w) = world {
            for (bi, b) in w.bodies.iter().enumerate() {
                if b.kind != BodyKind::Static {
                    let _ = writeln!(
                        world_geoms,
                        "    <!-- {} body '{}' not exported -->",
                        match b.kind {
                            BodyKind::Dynamic => "dynamic",
                            _ => "kinematic",
                        },
                        esc(&b.name)
                    );
                    continue;
                }
                let mu = b.material.friction.max(0.0);
                let mut n = 0usize;
                world_shape(
                    &mut world_geoms,
                    &mut assets,
                    &b.name,
                    bi,
                    &mut n,
                    b.rest,
                    &b.collider,
                    b,
                    mu,
                );
            }
        }
    }
    if !assets.is_empty() {
        let _ = writeln!(s, "  <asset>");
        s.push_str(&assets);
        let _ = writeln!(s, "  </asset>");
    }
    let _ = writeln!(s, "  <worldbody>");
    s.push_str(&world_geoms);
    let rest = ch.skeleton.fk(&ch.skeleton.rest_frame(ch.root_rest));
    let base_pose = rest[model.base_joint];
    // Armature-space rest rotations: contact spheres sit on the sole along armature +Z.
    let rest_a = ch.skeleton.fk(&ch.skeleton.rest_frame(Pose::IDENTITY));
    let ups: Vec<V3> = rest_a
        .iter()
        .map(|p| p.rotation.inverse().mul_vec3(V3::Z))
        .collect();
    write_body(&mut s, model, ch, 0, base_pose, &ups, 2, opts);
    let _ = writeln!(s, "  </worldbody>");
    let _ = writeln!(s, "</mujoco>");
    s
}

#[expect(
    clippy::too_many_arguments,
    reason = "recursive emitter: output buffers plus the shape context"
)]
fn world_shape(
    out: &mut String,
    assets: &mut String,
    name: &str,
    bi: usize,
    n: &mut usize,
    pose: Pose,
    shape: &ColliderShape,
    body: &crate::types::Body,
    mu: f64,
) {
    let gname = format!("{}#{}", esc(name), *n);
    *n += 1;
    let common = format!(
        "contype=\"0\" conaffinity=\"1\" friction=\"{} 0.005 0.0001\"",
        f(mu)
    );
    match shape {
        ColliderShape::Box { half } => {
            let _ = writeln!(
                out,
                "    <geom name=\"{gname}\" type=\"box\" size=\"{}\" pos=\"{}\" quat=\"{}\" {common}/>",
                v(*half),
                v(pose.translation),
                q(&pose)
            );
        }
        ColliderShape::Sphere { r } => {
            let _ = writeln!(
                out,
                "    <geom name=\"{gname}\" type=\"sphere\" size=\"{}\" pos=\"{}\" {common}/>",
                f(*r),
                v(pose.translation)
            );
        }
        ColliderShape::Capsule {
            half_height,
            r,
            axis,
        } => {
            let a = pose.transform_point(*axis * *half_height);
            let b = pose.transform_point(*axis * -*half_height);
            let _ = writeln!(
                out,
                "    <geom name=\"{gname}\" type=\"capsule\" fromto=\"{} {}\" size=\"{}\" {common}/>",
                v(a),
                v(b),
                f(*r)
            );
        }
        ColliderShape::Convex { points } => {
            let mname = format!("mesh{bi}_{}", *n);
            let verts: Vec<String> = points.iter().map(|p| v(*p)).collect();
            let _ = writeln!(
                assets,
                "    <mesh name=\"{mname}\" vertex=\"{}\"/>",
                verts.join(" ")
            );
            let _ = writeln!(
                out,
                "    <geom name=\"{gname}\" type=\"mesh\" mesh=\"{mname}\" pos=\"{}\" quat=\"{}\" {common}/>",
                v(pose.translation),
                q(&pose)
            );
        }
        ColliderShape::TriMesh => {
            let m = &body.mesh;
            if m.verts.len() < 4 {
                return;
            }
            let mname = format!("mesh{bi}_{}", *n);
            let verts: Vec<String> = m.verts.iter().map(|p| v(*p)).collect();
            let faces: Vec<String> = m
                .tris
                .iter()
                .map(|t| format!("{} {} {}", t[0], t[1], t[2]))
                .collect();
            let _ = writeln!(
                assets,
                "    <mesh name=\"{mname}\" vertex=\"{}\" face=\"{}\"/>",
                verts.join(" "),
                faces.join(" ")
            );
            let _ = writeln!(
                out,
                "    <geom name=\"{gname}\" type=\"mesh\" mesh=\"{mname}\" pos=\"{}\" quat=\"{}\" {common}/>",
                v(pose.translation),
                q(&pose)
            );
        }
        ColliderShape::Compound(parts) => {
            for (p, sh) in parts {
                world_shape(out, assets, name, bi, n, pose * *p, sh, body, mu);
            }
        }
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "recursive emitter: output buffer plus the model context"
)]
fn write_body(
    s: &mut String,
    model: &Model,
    ch: &Character,
    b: usize,
    base_pose: Pose,
    ups: &[V3],
    depth: usize,
    opts: &MjcfOptions,
) {
    let ind = "  ".repeat(depth);
    let body = &model.bodies[b];
    let pose = if b == 0 { base_pose } else { body.rest };
    let _ = writeln!(
        s,
        "{ind}<body name=\"{}\" pos=\"{}\" quat=\"{}\">",
        esc(&body.name),
        v(pose.translation),
        q(&pose)
    );
    match body.jtype {
        JointType::Free => {
            let _ = writeln!(s, "{ind}  <freejoint name=\"{}\"/>", esc(&body.name));
        }
        JointType::Ball => {
            if body.armature > 0.0 {
                let _ = writeln!(
                    s,
                    "{ind}  <joint name=\"{}\" type=\"ball\" armature=\"{}\"/>",
                    esc(&body.name),
                    f(body.armature)
                );
            } else {
                let _ = writeln!(
                    s,
                    "{ind}  <joint name=\"{}\" type=\"ball\"/>",
                    esc(&body.name)
                );
            }
        }
    }
    let _ = writeln!(
        s,
        "{ind}  <inertial pos=\"{}\" mass=\"{}\" fullinertia=\"{}\"/>",
        v(body.com),
        f(body.mass),
        full_inertia(&body.inertia)
    );
    let sk = &ch.skeleton;
    if opts.collision {
        let geom = "contype=\"1\" conaffinity=\"0\" friction=\"0 0 0\"";
        if body.contacts.is_empty() {
            if body.radius > 0.0 && body.length > 0.0 && body.mass > model.mass * 1e-4 {
                let _ = writeln!(
                    s,
                    "{ind}  <geom name=\"{}_capsule\" type=\"capsule\" fromto=\"0 0 0 0 {} 0\" size=\"{}\" {geom}/>",
                    esc(&body.name),
                    f(body.length),
                    f(body.radius)
                );
            }
        } else {
            let r = opts.contact_radius_frac * model.height.max(0.1);
            let up = ups[body.joint];
            for &c in &body.contacts {
                let p = sk.contacts[c].local + up * r;
                let _ = writeln!(
                    s,
                    "{ind}  <geom name=\"contact_{c}_sphere\" type=\"sphere\" pos=\"{}\" size=\"{}\" {geom}/>",
                    v(p),
                    f(r)
                );
            }
        }
    }
    if opts.sites {
        for &c in &body.contacts {
            let _ = writeln!(
                s,
                "{ind}  <site name=\"contact_{c}\" pos=\"{}\" size=\"{}\"/>",
                v(sk.contacts[c].local),
                f(0.004)
            );
        }
    }
    for &c in &body.children {
        write_body(s, model, ch, c, base_pose, ups, depth + 1, opts);
    }
    let _ = writeln!(s, "{ind}</body>");
}
