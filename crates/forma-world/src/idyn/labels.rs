//! Physical labels of a clip for synthetic data: states, joint torques, contact forces,
//! COM and ZMP, each with units, reference frame and provenance. On-disk form: an
//! uncompressed `.npz` of flat arrays plus a JSON manifest (`docs/world/schema/labels.md`).
//!
//! Rows are internal samples of the lint's track (`rate = k·fps`, ≥ 120 Hz); clip frame `f`
//! is row `f·k`.

use std::path::Path;

use serde_json::{json, Value};

use crate::idyn::limits::{HumanStrength, LimitSource};
use crate::idyn::mjcf;
use crate::idyn::npy::{write_npz, Array, Data};
use crate::idyn::rnea;
use crate::idyn::{analyze, ClipDynamics, IdynOptions};
use crate::lint::kin::KinPath;
use crate::math::V3;
use crate::skeleton::{Character, MotionClip};
use crate::types::{Provenance, World};
use crate::Result;

/// Schema version of the on-disk form.
pub const SCHEMA: &str = "forma.labels/1";

/// One labelled array with its metadata.
#[derive(Clone, Debug)]
pub struct Field {
    pub array: Array,
    pub unit: &'static str,
    /// Reference frame / layout, e.g. `world`, `child joint axes`, `MuJoCo qvel layout`.
    pub frame: &'static str,
    pub how: Provenance,
    pub doc: &'static str,
}

/// Labels of one clip.
#[derive(Clone, Debug)]
pub struct Labels {
    pub fields: Vec<Field>,
    pub manifest: Value,
    /// The analysis the labels were taken from.
    pub dynamics: ClipDynamics,
}

impl Labels {
    pub fn field(&self, name: &str) -> Option<&Field> {
        self.fields.iter().find(|f| f.array.name == name)
    }

    /// `f64` data of a field.
    pub fn f64s(&self, name: &str) -> Option<&[f64]> {
        match &self.field(name)?.array.data {
            Data::F64(v) => Some(v),
            _ => None,
        }
    }

    /// Number of rows.
    pub fn rows(&self) -> usize {
        self.dynamics.samples.len()
    }

    /// Write `<stem>.npz` and `<stem>.json` into `dir`.
    pub fn write(&self, dir: &Path, stem: &str) -> Result<()> {
        std::fs::create_dir_all(dir)?;
        let arrays: Vec<Array> = self.fields.iter().map(|f| f.array.clone()).collect();
        write_npz(&dir.join(format!("{stem}.npz")), &arrays)?;
        let mut m = self.manifest.clone();
        m["arrays_file"] = json!(format!("{stem}.npz"));
        std::fs::write(
            dir.join(format!("{stem}.json")),
            serde_json::to_string_pretty(&m)?,
        )?;
        Ok(())
    }
}

fn prov_json(p: &Provenance) -> Value {
    match p {
        Provenance::Exact => json!({"tag": "exact"}),
        Provenance::Simulated { seed, dt } => json!({"tag": "simulated", "seed": seed, "dt": dt}),
        Provenance::Estimated { reason } => json!({"tag": "estimated", "reason": reason}),
    }
}

fn est(r: &str) -> Provenance {
    Provenance::Estimated { reason: r.into() }
}

/// Labels of `clip` with default options (lint thresholds, de Leva inertia, R3 strength).
pub fn labels(clip: &MotionClip, world: &World, character: &Character) -> Result<Labels> {
    labels_with(
        clip,
        world,
        character,
        &IdynOptions::default(),
        &HumanStrength::default(),
    )
}

/// Labels with explicit options and torque-limit source (for `joint_torque_anat`).
pub fn labels_with(
    clip: &MotionClip,
    world: &World,
    character: &Character,
    opts: &IdynOptions,
    limits: &dyn LimitSource,
) -> Result<Labels> {
    let d = analyze(world, character, clip, opts)?;
    Ok(from_dynamics(d, clip, world, character, limits))
}

/// Labels from an existing analysis.
pub fn from_dynamics(
    d: ClipDynamics,
    clip: &MotionClip,
    world: &World,
    ch: &Character,
    limits: &dyn LimitSource,
) -> Labels {
    let model = &d.model;
    let n = d.samples.len();
    let nb = model.bodies.len();
    let nj = nb - 1;
    let nc = ch.skeleton.contacts.len();
    let st = &d.states;
    let kin_how = match st.path {
        KinPath::Planned => est("FD_CUBIC"),
        KinPath::Imported => est("FD_SG9"),
    };
    let dyn_how = d.how.clone();
    let mut fields: Vec<Field> = Vec::new();
    let mut add = |name: &str,
                   shape: Vec<usize>,
                   data: Data,
                   unit: &'static str,
                   frame: &'static str,
                   how: Provenance,
                   doc: &'static str| {
        fields.push(Field {
            array: Array {
                name: name.into(),
                shape,
                data,
            },
            unit,
            frame,
            how,
            doc,
        });
    };
    let flat3 = |f: &dyn Fn(usize) -> V3| -> Vec<f64> {
        (0..n)
            .flat_map(|s| {
                let v = f(s);
                [v.x, v.y, v.z]
            })
            .collect()
    };
    let nan3 = |o: Option<V3>| o.unwrap_or(V3::splat(f64::NAN));

    add(
        "time",
        vec![n],
        Data::F64((0..n).map(|s| s as f64 * st.dt).collect()),
        "s",
        "clip time from frames[0]",
        Provenance::Exact,
        "sample time",
    );
    add(
        "clip_frame",
        vec![n],
        Data::F64((0..n).map(|s| s as f64 / st.k as f64).collect()),
        "frame",
        "clip frame index (fractional between frames)",
        Provenance::Exact,
        "row s is clip frame s/k",
    );
    add(
        "qpos",
        vec![n, model.nq],
        Data::F64(st.q.concat()),
        "m | quaternion",
        "MuJoCo qpos layout (free base, ball joints wxyz)",
        Provenance::Exact,
        "generalised positions; interpolated between clip frames (Catmull-Rom)",
    );
    add(
        "qvel",
        vec![n, model.nv],
        Data::F64(st.v.concat()),
        "m/s | rad/s",
        "MuJoCo qvel layout (base v world, base w local, joint w child axes)",
        kin_how.clone(),
        "generalised velocities",
    );
    add(
        "qacc",
        vec![n, model.nv],
        Data::F64(st.a.concat()),
        "m/s^2 | rad/s^2",
        "MuJoCo qvel layout",
        kin_how.clone(),
        "generalised accelerations",
    );
    // Body kinematics.
    let kins: Vec<rnea::BodyKin> = (0..n)
        .map(|s| rnea::kinematics(model, &st.q[s], &st.v[s], &st.a[s]))
        .collect();
    add(
        "body_pos",
        vec![n, nb, 3],
        Data::F64(
            kins.iter()
                .flat_map(|k| k.pose.iter().flat_map(|p| p.translation.to_array()))
                .collect(),
        ),
        "m",
        "world; joint centre (body origin)",
        Provenance::Exact,
        "joint positions",
    );
    add(
        "body_quat",
        vec![n, nb, 4],
        Data::F64(
            kins.iter()
                .flat_map(|k| {
                    k.pose.iter().flat_map(|p| {
                        let r = p.rotation;
                        [r.w, r.x, r.y, r.z]
                    })
                })
                .collect(),
        ),
        "quaternion wxyz",
        "world_from_body",
        Provenance::Exact,
        "segment orientations",
    );
    add(
        "body_linvel",
        vec![n, nb, 3],
        Data::F64(
            kins.iter()
                .flat_map(|k| k.vel.iter().flat_map(|v| v.to_array()))
                .collect(),
        ),
        "m/s",
        "world; velocity of the body origin",
        kin_how.clone(),
        "joint-centre velocities",
    );
    add(
        "body_angvel",
        vec![n, nb, 3],
        Data::F64(
            kins.iter()
                .flat_map(|k| k.omega.iter().flat_map(|v| v.to_array()))
                .collect(),
        ),
        "rad/s",
        "world",
        kin_how.clone(),
        "segment angular velocities",
    );
    let samples = &d.samples;
    add(
        "qfrc",
        vec![n, model.nv],
        Data::F64(samples.iter().flat_map(|s| s.tau.iter().copied()).collect()),
        "N | N*m",
        "MuJoCo qvel layout (base F world at base origin, base moment local; joints child axes)",
        dyn_how.clone(),
        "generalised force that, with the contact forces, produces qacc (= qfrc_inverse - J^T f)",
    );
    add(
        "joint_torque",
        vec![n, nj, 3],
        Data::F64(
            samples
                .iter()
                .flat_map(|s| s.tau[6..].iter().copied())
                .collect(),
        ),
        "N*m",
        "child joint axes; moment the parent applies to the child about the joint centre",
        dyn_how.clone(),
        "ball-joint torques, bodies[1..] order",
    );
    add(
        "joint_power",
        vec![n, nj],
        Data::F64(
            samples
                .iter()
                .flat_map(|s| s.power[1..].iter().copied())
                .collect(),
        ),
        "W",
        "scalar",
        dyn_how.clone(),
        "mechanical joint power tau . w_rel",
    );
    add(
        "base_residual",
        vec![n, 6],
        Data::F64(
            samples
                .iter()
                .flat_map(|s| s.tau[0..6].iter().copied())
                .collect(),
        ),
        "N | N*m",
        "MuJoCo free-joint layout: force world at base origin, moment base axes",
        dyn_how.clone(),
        "wrench no contact can supply ('hand of god'); 0 for a dynamically consistent clip",
    );
    add(
        "residual_wrench_com",
        vec![n, 6],
        Data::F64(
            samples
                .iter()
                .flat_map(|s| {
                    let (f, m) = (s.res_force, s.res_moment);
                    [f.x, f.y, f.z, m.x, m.y, m.z]
                })
                .collect(),
        ),
        "N | N*m",
        "world; moment about the COM",
        dyn_how.clone(),
        "base residual expressed at the COM",
    );
    // Anatomical torque components.
    let lims = limits.limits(model, ch.skeleton.total_mass(), ch.height);
    let mut anat = Vec::with_capacity(n * lims.len());
    for (s, smp) in samples.iter().enumerate() {
        for l in &lims {
            anat.push(l.component(model, &smp.tau, &kins[s].pose));
        }
    }
    add(
        "joint_torque_anat",
        vec![n, lims.len()],
        Data::F64(anat),
        "N*m",
        "anatomical axes of the proximal segment; + = manifest joint_torque_anat[i].positive",
        dyn_how.clone(),
        "anatomical joint moments for the judged directions",
    );
    // Contacts.
    let mut active = vec![0u8; n * nc];
    let mut cpos = vec![0.0; n * nc * 3];
    let mut cforce = vec![0.0; n * nc * 3];
    let mut cnormal = vec![f64::NAN; n * nc * 3];
    let sk = &ch.skeleton;
    for (s, smp) in samples.iter().enumerate() {
        for (c, cp) in sk.contacts.iter().enumerate() {
            if let Some(b) = model.body_of_joint.get(cp.joint).copied().flatten() {
                let p = kins[s].pose[b].transform_point(cp.local);
                cpos[(s * nc + c) * 3..(s * nc + c) * 3 + 3].copy_from_slice(&p.to_array());
            }
        }
        for cf in &smp.contacts {
            let i = s * nc + cf.point;
            active[i] = 1;
            cforce[i * 3..i * 3 + 3].copy_from_slice(&cf.force.to_array());
            cnormal[i * 3..i * 3 + 3].copy_from_slice(&cf.normal.to_array());
        }
    }
    let contact_how = if d.contacts.auto {
        est("AUTO_CONTACTS")
    } else {
        Provenance::Exact
    };
    add(
        "contact_active",
        vec![n, nc],
        Data::U8(active),
        "bool",
        "per skeleton contact point",
        contact_how,
        "point may bear load (the lint's contact labelling)",
    );
    add(
        "contact_pos",
        vec![n, nc, 3],
        Data::F64(cpos),
        "m",
        "world",
        Provenance::Exact,
        "contact point positions (active or not)",
    );
    add(
        "contact_normal",
        vec![n, nc, 3],
        Data::F64(cnormal),
        "unit",
        "world; NaN when inactive",
        Provenance::Exact,
        "surface normal under the point",
    );
    add(
        "contact_force",
        vec![n, nc, 3],
        Data::F64(cforce),
        "N",
        "world; force of the surface on the body; 0 when inactive",
        dyn_how.clone(),
        "minimum-norm distribution inside 8-sided friction pyramids",
    );
    add(
        "com",
        vec![n, 3],
        Data::F64(flat3(&|s| samples[s].com)),
        "m",
        "world",
        Provenance::Exact,
        "whole-body centre of mass (helper masses included)",
    );
    add(
        "com_vel",
        vec![n, 3],
        Data::F64(flat3(&|s| samples[s].com_vel)),
        "m/s",
        "world",
        kin_how.clone(),
        "COM velocity",
    );
    add(
        "com_acc",
        vec![n, 3],
        Data::F64(flat3(&|s| samples[s].com_acc)),
        "m/s^2",
        "world",
        kin_how,
        "COM acceleration (from qacc through the model)",
    );
    add(
        "zmp",
        vec![n, 3],
        Data::F64(flat3(&|s| nan3(samples[s].zmp))),
        "m",
        "world; on the plane of the active contacts; NaN when undefined",
        dyn_how.clone(),
        "zero-moment point of the required wrench (coplanar contacts, normal load > 0.1 BW)",
    );
    add(
        "cop",
        vec![n, 3],
        Data::F64(flat3(&|s| nan3(samples[s].cop))),
        "m",
        "world; NaN when undefined",
        dyn_how,
        "centre of pressure of the distributed contact forces",
    );

    let manifest = manifest(&d, clip, world, ch, &fields, &lims, limits);
    Labels {
        fields,
        manifest,
        dynamics: d,
    }
}

fn manifest(
    d: &ClipDynamics,
    clip: &MotionClip,
    world: &World,
    ch: &Character,
    fields: &[Field],
    lims: &[crate::idyn::TorqueLimit],
    source: &dyn LimitSource,
) -> Value {
    let model = &d.model;
    let st = &d.states;
    let g = model.gravity;
    let arrays: Vec<Value> = fields
        .iter()
        .map(|f| {
            json!({
                "name": f.array.name,
                "shape": f.array.shape,
                "dtype": f.array.data.dtype(),
                "unit": f.unit,
                "frame": f.frame,
                "provenance": prov_json(&f.how),
                "doc": f.doc,
            })
        })
        .collect();
    let bodies: Vec<Value> = model
        .bodies
        .iter()
        .map(|b| {
            json!({
                "name": b.name,
                "role": b.role.map(|r| format!("{r:?}")),
                "parent": b.parent.map(|p| model.bodies[p].name.clone()),
                "joint": format!("{:?}", b.jtype).to_lowercase(),
                "mass": b.mass,
                "inertia_provenance": prov_json(&b.inertia_how),
            })
        })
        .collect();
    let anat: Vec<Value> = lims
        .iter()
        .map(|l| {
            json!({
                "joint": l.joint, "positive": l.pos_name, "negative": l.neg_name,
                "limit_positive": l.pos_limit, "limit_negative": l.neg_limit,
                "provenance": prov_json(&l.how),
            })
        })
        .collect();
    json!({
        "schema": SCHEMA,
        "level": "L2",
        "character": ch.name,
        "clip": { "fps": clip.fps, "frame_start": clip.frame_start, "frames": clip.frames.len(), "seed": clip.seed },
        "rate": st.rate,
        "k": st.k,
        "rows": d.samples.len(),
        "gravity": [g.x, g.y, g.z],
        "mass": model.mass,
        "skeleton_mass": model.skeleton_mass,
        "height": ch.height,
        "body_weight": d.bw,
        "differentiation": match st.path {
            KinPath::Planned => "lint track: Catmull-Rom/slerp-pyramid resampling, central differences (deriv1, deriv2)",
            KinPath::Imported => "lint track: resampling, Savitzky-Golay(9,3) on base position and angular velocities, central differences",
        },
        "dynamics_provenance": prov_json(&d.how),
        "mass_provenance": prov_json(&model.mass_how),
        "inertia_model": format!("{:?}", model.inertia_model),
        "model_notes": d.notes,
        "bodies": bodies,
        "qpos_names": mjcf::qpos_names(model),
        "dof_names": mjcf::dof_names(model),
        "contact_names": d.contact_names,
        "contacts_auto_labelled": d.contacts.auto,
        "joint_torque_anat": anat,
        "torque_limit_source": source.describe(),
        "world_bodies": world.bodies.iter().map(|b| b.name.clone()).collect::<Vec<_>>(),
        "arrays": arrays,
    })
}
