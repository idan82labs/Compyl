//! Gate harness for forma-dyn against MuJoCo oracle files (see `bench/world/dyncore/`).
//!
//! ```text
//! cargo run --release -p forma-dyn --example dyncore -- s0 MODEL.xml ORACLE.model.dyno
//! cargo run --release -p forma-dyn --example dyncore -- s0geom MODEL.xml ORACLE.geoms.dyno
//! cargo run --release -p forma-dyn --example dyncore -- s1 MODEL.xml ORACLE.states.dyno
//! cargo run --release -p forma-dyn --example dyncore -- s2 MODEL.xml ORACLE.traj.dyno
//! cargo run --release -p forma-dyn --example dyncore -- timing MODEL.xml [NAME]
//! cargo run --release -p forma-dyn --example dyncore -- ctiming MODEL.xml
//! cargo run --release -p forma-dyn --example dyncore -- s3gear ORACLE.dyno RATIO OMEGA LOAD DAMP
//! cargo run --release -p forma-dyn --example dyncore -- s3loop MODEL.xml [NSTEP]
//! cargo run --release -p forma-dyn --example dyncore -- s3soft MODEL.xml ORACLE.trajeq.dyno
//! cargo run --release -p forma-dyn --example dyncore -- s3linkages
//! cargo run --release -p forma-dyn --example dyncore -- s5 MODEL.xml ORACLE.contacts.dyno
//! cargo run --release -p forma-dyn --example dyncore -- s5timing MODEL.xml STATES.dyno [forma]
//! ```
//! Each command prints one gate line per quantity: the measured number, the gate and PASS or
//! FAIL; the process exits with status 1 if any gate fails.

use std::collections::BTreeMap;
use std::time::Instant;

use forma_dyn::math::{quat2mat, rotate_diag};
use forma_dyn::model::JointType;
use forma_dyn::{aba, forward, mjcf, smooth, Data, Model};

mod geoms;
mod perf;
mod s3;
mod s5;

type Fields = BTreeMap<String, Vec<f64>>;

fn read_dyno(path: &str) -> Fields {
    let bytes = std::fs::read(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let nl = bytes.iter().position(|b| *b == b'\n').expect("header line");
    let header = std::str::from_utf8(&bytes[..nl]).expect("ascii header");
    let mut it = header.split_whitespace();
    assert_eq!(it.next(), Some("DYNO1"), "not a DYNO1 file");
    let mut off = nl + 1;
    let mut out = Fields::new();
    for item in it {
        let (name, n) = item.rsplit_once(':').expect("name:count");
        let n: usize = n.parse().expect("count");
        let mut v = Vec::with_capacity(n);
        for k in 0..n {
            let s = off + 8 * k;
            v.push(f64::from_le_bytes(
                bytes[s..s + 8].try_into().expect("8 bytes"),
            ));
        }
        off += 8 * n;
        out.insert(name.to_string(), v);
    }
    out
}

struct Gates {
    fails: usize,
}

impl Gates {
    fn check(&mut self, what: &str, value: f64, gate: f64, note: &str) {
        let ok = value <= gate;
        if !ok {
            self.fails += 1;
        }
        println!(
            "{:<44} {:>11.3e}  gate {:>8.1e}  {}  {}",
            what,
            value,
            gate,
            if ok { "PASS" } else { "FAIL" },
            note
        );
    }
    fn info(&self, what: &str, value: f64, note: &str) {
        println!("{:<44} {:>11.3e}  {:>14}  {}", what, value, "(info)", note);
    }
}

fn maxabs(a: &[f64]) -> f64 {
    a.iter().fold(0.0, |m, x| m.max(x.abs()))
}

fn maxdiff(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len(), "length mismatch");
    a.iter().zip(b).fold(0.0, |m, (x, y)| m.max((x - y).abs()))
}

fn argmax_diff(a: &[f64], b: &[f64]) -> usize {
    let mut best = (0, -1.0);
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        if (x - y).abs() > best.1 {
            best = (i, (x - y).abs());
        }
    }
    best.0
}

/// A model for the parity harness: MuJoCo's contact defaults
/// ([`forma_dyn::model::ContactProfile::mujoco_defaults`]).
fn load(path: &str) -> Model {
    let mj = forma_dyn::model::ContactProfile::mujoco_defaults();
    let loaded = if path.ends_with(".urdf") {
        forma_dyn::urdf::load_file(path).map(|mut m| {
            m.opt.cone = mj.cone;
            m.opt.impratio = mj.impratio;
            m.opt.contact_damping = mj.damping;
            m
        })
    } else {
        mjcf::load_file_with(path, &mj)
    };
    match loaded {
        Ok(m) => m,
        Err(e) => {
            eprintln!("load failed: {e}");
            std::process::exit(2);
        }
    }
}

// ------------------------------------------------------------------------------------- S0

/// An oracle field, or a failed gate when the oracle predates it (regenerate with
/// `oracle.py model`): a missing field must not pass silently.
fn field<'a>(o: &'a Fields, k: &str, g: &mut Gates) -> Option<&'a Vec<f64>> {
    let f = o.get(k);
    if f.is_none() {
        g.check(
            &format!("oracle field '{k}' present"),
            1.0,
            0.0,
            "regenerate the oracle",
        );
    }
    f
}

/// S0 extension (after the independent verification): options and disable flags, joint
/// actuator-force ranges and limit parameters, equality types, objects and solver parameters,
/// and keyframes (quaternions normalised as MuJoCo does).
fn s0_extended(m: &Model, o: &Fields, g: &mut Gates) {
    use forma_dyn::constraint::{ConstraintKind, Coupling};
    use forma_dyn::model::{Cone, Integrator};
    if let (Some(opt), Some(opt2)) = (field(o, "opt", g), field(o, "opt2", g)) {
        let integ = match m.opt.integrator {
            Integrator::Euler => 0.0,
            Integrator::Rk4 => 1.0,
            Integrator::ImplicitFast => 3.0,
            Integrator::Variational => -1.0,
        };
        let dis = &m.opt.disable;
        let bits = [
            dis.constraint,
            dis.equality,
            dis.frictionloss,
            dis.limit,
            dis.contact,
            dis.spring,
            dis.damper,
            dis.gravity,
            dis.clampctrl,
            false, // warmstart: not modelled as a flag (always on)
            dis.filterparent,
            dis.actuation,
            dis.refsafe,
        ];
        let mut flags = 0u64;
        for (i, b) in bits.iter().enumerate() {
            flags |= u64::from(*b) << i;
        }
        // eulerdamp is bit 15; sensor, midphase and the collision-pipeline bits are not
        // modelled and are masked out of MuJoCo's value
        flags |= u64::from(dis.eulerdamp) << 15;
        let mj_flags = (opt2[6] as u64) & (((1 << 13) - 1) | (1 << 15));
        let ours = [
            m.opt.timestep,
            m.opt.gravity[0],
            m.opt.gravity[1],
            m.opt.gravity[2],
            integ,
        ];
        g.check(
            "opt timestep, gravity, integrator",
            maxdiff(&ours, opt),
            0.0,
            "",
        );
        let cone = match m.opt.cone {
            Cone::Pyramidal => 0.0,
            Cone::Elliptic => 1.0,
        };
        let ours2 = [
            m.opt.impratio,
            cone,
            m.opt.tolerance,
            m.opt.iterations as f64,
            m.opt.ls_iterations as f64,
            m.opt.ls_tolerance,
        ];
        g.check(
            "opt impratio, cone, tolerance, iterations, ls_*",
            maxdiff(&ours2, &opt2[..6]),
            0.0,
            "",
        );
        g.check(
            "opt disable flags (modelled bits)",
            if flags == mj_flags { 0.0 } else { 1.0 },
            0.0,
            &format!("ours {flags:#x}, MuJoCo {mj_flags:#x}"),
        );
    }
    if let (Some(l), Some(r)) = (
        field(o, "jnt_actfrclimited", g),
        field(o, "jnt_actfrcrange", g),
    ) {
        let lim: Vec<f64> = m
            .joints
            .iter()
            .map(|j| f64::from(u8::from(j.actfrclimited)))
            .collect();
        let rng: Vec<f64> = m.joints.iter().flat_map(|j| j.actfrcrange).collect();
        g.check(
            "joint actuatorfrclimited / range",
            maxdiff(&lim, l).max(maxdiff(&rng, r)),
            0.0,
            "",
        );
    }
    if let (Some(mg), Some(sr), Some(si)) = (
        field(o, "jnt_margin", g),
        field(o, "jnt_solref", g),
        field(o, "jnt_solimp", g),
    ) {
        let a: Vec<f64> = m.joints.iter().map(|j| j.margin).collect();
        let b: Vec<f64> = m.joints.iter().flat_map(|j| j.solref).collect();
        let c: Vec<f64> = m.joints.iter().flat_map(|j| j.solimp).collect();
        g.check(
            "joint limit margin, solref, solimp",
            maxdiff(&a, mg).max(maxdiff(&b, sr)).max(maxdiff(&c, si)),
            0.0,
            "",
        );
    }
    if !m.constraints.is_empty() {
        if let (Some(t), Some(o1), Some(o2), Some(sr), Some(si), Some(act)) = (
            field(o, "eq_type", g),
            field(o, "eq_obj1id", g),
            field(o, "eq_obj2id", g),
            field(o, "eq_solref", g),
            field(o, "eq_solimp", g),
            field(o, "eq_active0", g),
        ) {
            let mut ty = Vec::new();
            let mut ids = Vec::new();
            for c in &m.constraints {
                let (k, a, b) = match &c.kind {
                    ConstraintKind::Connect { body1, body2, .. } => {
                        (0.0, *body1 as f64, *body2 as f64)
                    }
                    ConstraintKind::Weld { body1, body2, .. } => {
                        (1.0, *body1 as f64, *body2 as f64)
                    }
                    ConstraintKind::Coupling {
                        a,
                        b,
                        law: Coupling::Polynomial { .. },
                    } => (2.0, *a as f64, b.map_or(-1.0, |b| b as f64)),
                    _ => (-1.0, -1.0, -1.0),
                };
                ty.push(k);
                ids.extend([a, b]);
            }
            // site semantics: compare the sites' bodies
            let site = |i: usize, id: f64| -> f64 {
                match (o.get("eq_objtype"), o.get("site_bodyid")) {
                    (Some(ot), Some(sb)) if ot[i] == 6.0 => sb[id as usize],
                    _ => id,
                }
            };
            let mj_ids: Vec<f64> = o1
                .iter()
                .zip(o2)
                .enumerate()
                .flat_map(|(i, (a, b))| [site(i, *a), site(i, *b)])
                .collect();
            g.check(
                "equality types and objects",
                maxdiff(&ty, t).max(maxdiff(&ids, &mj_ids)),
                0.0,
                "",
            );
            let a: Vec<f64> = m.constraints.iter().flat_map(|c| c.solref).collect();
            let b: Vec<f64> = m.constraints.iter().flat_map(|c| c.solimp).collect();
            let c: Vec<f64> = m
                .constraints
                .iter()
                .map(|c| f64::from(u8::from(c.active)))
                .collect();
            g.check(
                "equality solref, solimp, active",
                maxdiff(&a, sr).max(maxdiff(&b, si)).max(maxdiff(&c, act)),
                0.0,
                "",
            );
        }
    }
    if let Some(nk) = field(o, "nkey", g) {
        g.check(
            "keyframe count",
            (m.keyframes.len() as f64 - nk[0]).abs(),
            0.0,
            "",
        );
        if m.keyframes.len() as f64 == nk[0] && !m.keyframes.is_empty() {
            let mut worst = 0.0f64;
            for (k, name) in [
                ("key_qpos", 0usize),
                ("key_qvel", 1),
                ("key_ctrl", 2),
                ("key_act", 3),
            ] {
                if let Some(mj) = field(o, k, g) {
                    let ours: Vec<f64> = m
                        .keyframes
                        .iter()
                        .flat_map(|kf| match name {
                            0 => kf.qpos.clone(),
                            1 => kf.qvel.clone(),
                            2 => kf.ctrl.clone(),
                            _ => kf.act.clone(),
                        })
                        .collect();
                    worst = worst.max(if ours.len() == mj.len() {
                        maxdiff(&ours, mj)
                    } else {
                        f64::INFINITY
                    });
                }
            }
            g.check("keyframes qpos, qvel, ctrl, act", worst, 1e-15, "");
        }
    }
}

fn s0(xml: &str, oracle: &str) -> usize {
    let m = load(xml);
    let o = read_dyno(oracle);
    let mut g = Gates { fails: 0 };
    let sizes = &o["sizes"];
    let ours = [
        m.nq,
        m.nv,
        m.nu,
        m.na,
        m.nbody(),
        m.njnt(),
        m.constraints.len(),
        m.tendons.len(),
    ];
    let size_ok = ours.iter().zip(sizes).all(|(a, b)| *a as f64 == *b);
    g.check(
        "sizes nq nv nu na nbody njnt neq ntendon",
        if size_ok { 0.0 } else { 1.0 },
        0.0,
        &format!("{ours:?}"),
    );
    if !size_ok {
        return g.fails + 1;
    }
    let nb = m.nbody();
    let total_mj: f64 = o["body_mass"].iter().sum();
    // relative errors; a model of massless bodies only (an include fragment) has scale 0
    let rel = |x: f64, scale: f64| if scale > 0.0 { x / scale } else { x };
    g.check(
        "total mass (rel)",
        rel((m.total_mass() - total_mj).abs(), total_mj),
        1e-12,
        &format!("{:.6} kg", total_mj),
    );
    let mass: Vec<f64> = m.bodies.iter().map(|b| b.mass).collect();
    g.check(
        "per-body mass (rel to max)",
        rel(maxdiff(&mass, &o["body_mass"]), maxabs(&o["body_mass"])),
        1e-12,
        "",
    );
    // inertia about COM in body axes, compared as full tensors (principal axes are not unique)
    let mut worst = 0.0f64;
    for i in 0..nb {
        let b = &m.bodies[i];
        let full = rotate_diag(&quat2mat(&b.iquat), &b.inertia);
        let mj = &o["body_fullinertia"][9 * i..9 * i + 9];
        let scale = maxabs(mj).max(1e-300);
        if maxabs(mj) > 0.0 {
            worst = worst.max(maxdiff(&full, mj) / scale);
        } else {
            worst = worst.max(maxabs(&full));
        }
    }
    g.check("per-body inertia tensor (rel per body)", worst, 1e-12, "");
    let ipos: Vec<f64> = m.bodies.iter().flat_map(|b| b.ipos).collect();
    g.check(
        "per-body COM in body frame (m)",
        maxdiff(&ipos, &o["body_ipos"]),
        1e-12,
        "",
    );
    let pos: Vec<f64> = m.bodies.iter().flat_map(|b| b.pos).collect();
    g.check(
        "body frame positions (m)",
        maxdiff(&pos, &o["body_pos"]),
        1e-12,
        "",
    );
    let mut qd = 0.0f64;
    for i in 0..nb {
        let a = m.bodies[i].quat;
        let b = &o["body_quat"][4 * i..4 * i + 4];
        let s = if a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>() < 0.0 {
            -1.0
        } else {
            1.0
        };
        for k in 0..4 {
            qd = qd.max((a[k] - s * b[k]).abs());
        }
    }
    g.check("body frame orientations (quat)", qd, 1e-12, "");
    let stm: Vec<f64> = m.bodies.iter().map(|b| b.subtreemass).collect();
    g.check(
        "subtree mass (rel)",
        rel(maxdiff(&stm, &o["body_subtreemass"]), total_mj),
        1e-12,
        "",
    );
    let axis: Vec<f64> = m.joints.iter().flat_map(|j| j.axis).collect();
    g.check(
        "joint axes, body frame",
        maxdiff(&axis, &o["jnt_axis"]),
        1e-12,
        "",
    );
    let jpos: Vec<f64> = m.joints.iter().flat_map(|j| j.pos).collect();
    g.check(
        "joint anchors, body frame (m)",
        maxdiff(&jpos, &o["jnt_pos"]),
        1e-12,
        "",
    );
    let jt: Vec<f64> = m
        .joints
        .iter()
        .map(|j| match j.jtype {
            JointType::Free => 0.0,
            JointType::Ball => 1.0,
            JointType::Slide => 2.0,
            JointType::Hinge => 3.0,
        })
        .collect();
    g.check("joint types", maxdiff(&jt, &o["jnt_type"]), 0.0, "");
    let rng: Vec<f64> = m.joints.iter().flat_map(|j| j.range).collect();
    g.check("joint ranges", maxdiff(&rng, &o["jnt_range"]), 1e-12, "");
    let lim: Vec<f64> = m.joints.iter().map(|j| j.limited as u8 as f64).collect();
    g.check(
        "joint limited flags",
        maxdiff(&lim, &o["jnt_limited"]),
        0.0,
        "",
    );
    let st: Vec<f64> = m.joints.iter().map(|j| j.stiffness).collect();
    g.check(
        "joint stiffness",
        maxdiff(&st, &o["jnt_stiffness"]),
        1e-12,
        "",
    );
    g.check("qpos0", maxdiff(&m.qpos0, &o["qpos0"]), 1e-12, "");
    g.check(
        "qpos_spring",
        maxdiff(&m.qpos_spring, &o["qpos_spring"]),
        1e-12,
        "",
    );
    let par: Vec<f64> = m
        .dofs
        .iter()
        .map(|x| x.parent.map_or(-1.0, |p| p as f64))
        .collect();
    g.check(
        "dof tree (parent ids)",
        maxdiff(&par, &o["dof_parentid"]),
        0.0,
        "",
    );
    let arm: Vec<f64> = m.dofs.iter().map(|x| x.armature).collect();
    g.check("dof armature", maxdiff(&arm, &o["dof_armature"]), 1e-12, "");
    let dmp: Vec<f64> = m.dofs.iter().map(|x| x.damping).collect();
    g.check("dof damping", maxdiff(&dmp, &o["dof_damping"]), 1e-12, "");
    let fl: Vec<f64> = m.dofs.iter().map(|x| x.frictionloss).collect();
    g.check(
        "dof frictionloss (recorded)",
        maxdiff(&fl, &o["dof_frictionloss"]),
        1e-12,
        "",
    );
    if m.nu > 0 {
        let f = |v: Vec<f64>, k: &str, what: &str, g: &mut Gates| {
            let s = maxabs(&o[k]).max(1.0);
            g.check(what, maxdiff(&v, &o[k]) / s, 1e-12, "");
        };
        f(
            m.actuators.iter().map(|a| a.gear).collect(),
            "act_gear",
            "actuator gear",
            &mut g,
        );
        f(
            m.actuators.iter().flat_map(|a| a.gainprm).collect(),
            "act_gainprm",
            "actuator gainprm[0..3] (rel)",
            &mut g,
        );
        f(
            m.actuators.iter().flat_map(|a| a.biasprm).collect(),
            "act_biasprm",
            "actuator biasprm[0..3] (rel, incl. dampratio)",
            &mut g,
        );
        f(
            m.actuators.iter().flat_map(|a| a.dynprm).collect(),
            "act_dynprm",
            "actuator dynprm[0..3]",
            &mut g,
        );
        f(
            m.actuators.iter().flat_map(|a| a.ctrlrange).collect(),
            "act_ctrlrange",
            "actuator ctrlrange",
            &mut g,
        );
        f(
            m.actuators.iter().flat_map(|a| a.forcerange).collect(),
            "act_forcerange",
            "actuator forcerange",
            &mut g,
        );
        f(
            m.actuators
                .iter()
                .map(|a| a.ctrllimited as u8 as f64)
                .collect(),
            "act_ctrllimited",
            "actuator ctrllimited",
            &mut g,
        );
        f(
            m.actuators
                .iter()
                .map(|a| a.forcelimited as u8 as f64)
                .collect(),
            "act_forcelimited",
            "actuator forcelimited",
            &mut g,
        );
        f(
            m.actuators.iter().flat_map(|a| a.actrange).collect(),
            "act_actrange",
            "actuator actrange",
            &mut g,
        );
    }
    if !m.tendons.is_empty() {
        let ls: Vec<f64> = m.tendons.iter().flat_map(|t| t.lengthspring).collect();
        g.check(
            "tendon spring length",
            maxdiff(&ls, &o["ten_lengthspring"]),
            1e-12,
            "",
        );
    }
    if !m.constraints.is_empty() {
        let mut eq = Vec::new();
        for c in &m.constraints {
            // eq_data[10] is the weld torque scale; MuJoCo stores its default 1 for every type
            let mut row = [0.0; 11];
            row[10] = 1.0;
            match &c.kind {
                forma_dyn::constraint::ConstraintKind::Connect {
                    anchor1, anchor2, ..
                } => {
                    row[..3].copy_from_slice(anchor1);
                    row[3..6].copy_from_slice(anchor2);
                }
                forma_dyn::constraint::ConstraintKind::Weld {
                    anchor,
                    relpos,
                    relquat,
                    ..
                } => {
                    row[..3].copy_from_slice(anchor);
                    row[3..6].copy_from_slice(relpos);
                    row[6..10].copy_from_slice(relquat);
                }
                forma_dyn::constraint::ConstraintKind::Hinge { .. } => {}
                forma_dyn::constraint::ConstraintKind::Coupling { law, .. } => {
                    if let forma_dyn::constraint::Coupling::Polynomial { coef } = law {
                        row[..5].copy_from_slice(coef);
                    }
                }
            }
            eq.extend(row);
        }
        // site semantics (eq_objtype = site): MuJoCo keeps site ids and reads the anchors
        // from the sites at run time; this loader stores body ids and body-frame anchors
        let mut mj_eq = o["eq_data"].clone();
        if let (Some(ot), Some(sp)) = (o.get("eq_objtype"), o.get("site_pos")) {
            for (i, t) in ot.iter().enumerate() {
                if *t == 6.0 && m.constraints.len() > i {
                    // mjOBJ_SITE; connect: anchors are the two sites' positions
                    let (s1, s2) = (o["eq_obj1id"][i] as usize, o["eq_obj2id"][i] as usize);
                    mj_eq[11 * i..11 * i + 3].copy_from_slice(&sp[3 * s1..3 * s1 + 3]);
                    mj_eq[11 * i + 3..11 * i + 6].copy_from_slice(&sp[3 * s2..3 * s2 + 3]);
                    // MuJoCo leaves the (weld-only) torque scale at 0 for a site connect
                    mj_eq[11 * i + 10] = 1.0;
                }
            }
        }
        g.check(
            "equality data (anchors, polycoef)",
            maxdiff(&eq, &mj_eq),
            1e-12,
            "",
        );
    }
    s0_extended(&m, &o, &mut g);
    // qpos0 kinematics
    let mut d = Data::new(&m);
    smooth::fwd_position(&m, &mut d);
    let xpos: Vec<f64> = d.xpos.iter().flatten().copied().collect();
    g.check(
        "qpos0 body positions, world (m)",
        maxdiff(&xpos, &o["xpos"]),
        1e-12,
        "",
    );
    let xipos: Vec<f64> = d.xipos.iter().flatten().copied().collect();
    g.check(
        "qpos0 body COM, world (m)",
        maxdiff(&xipos, &o["xipos"]),
        1e-12,
        "",
    );
    let sc: Vec<f64> = d.subtree_com.iter().flatten().copied().collect();
    g.check(
        "qpos0 subtree COM, world (m)",
        maxdiff(&sc, &o["subtree_com"]),
        1e-12,
        "",
    );
    let xa: Vec<f64> = d.xaxis.iter().flatten().copied().collect();
    g.check(
        "qpos0 joint axes, world",
        maxdiff(&xa, &o["xaxis"]),
        1e-12,
        "",
    );
    if !m.ignored.is_empty() {
        println!("ignored by the loader: {}", m.ignored.join("; "));
    }
    g.fails
}

// ------------------------------------------------------------------------------------- S1

fn rel(a: &[f64], b: &[f64]) -> f64 {
    maxdiff(a, b) / maxabs(b).max(1e-300)
}

/// Spectral condition number `κ₂` of a symmetric positive definite `n × n` matrix (row-major)
/// from its eigenvalues by cyclic Jacobi rotations.
fn cond2(a: &[f64], n: usize) -> f64 {
    let mut a = a.to_vec();
    let norm = a.iter().fold(0.0f64, |m, x| m.max(x.abs()));
    for _sweep in 0..100 {
        let mut off = 0.0f64;
        for p in 0..n {
            for q in p + 1..n {
                off = off.max(a[p * n + q].abs());
            }
        }
        if off <= 1e-300 || off <= 1e-30 * norm {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                let apq = a[p * n + q];
                if apq == 0.0 {
                    continue;
                }
                let (app, aqq) = (a[p * n + p], a[q * n + q]);
                let theta = (aqq - app) / (2.0 * apq);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let sn = t * c;
                for k in 0..n {
                    let (akp, akq) = (a[k * n + p], a[k * n + q]);
                    a[k * n + p] = c * akp - sn * akq;
                    a[k * n + q] = sn * akp + c * akq;
                }
                for k in 0..n {
                    let (apk, aqk) = (a[p * n + k], a[q * n + k]);
                    a[p * n + k] = c * apk - sn * aqk;
                    a[q * n + k] = sn * apk + c * aqk;
                }
            }
        }
    }
    let (mut lo, mut hi) = (f64::INFINITY, 0.0f64);
    for i in 0..n {
        let l = a[i * n + i];
        lo = lo.min(l);
        hi = hi.max(l);
    }
    hi / lo
}

/// `x = A⁻¹ b` to the correctly rounded exact solution for the given (rounded) `A` and `b`:
/// a solve with our factor, refined with residuals evaluated in double-double arithmetic
/// (error-free products and sums), so the result is the exact solve of that system, as the
/// oracle's rational-residual refinement is for MuJoCo's.
fn exact_solve(m: &Model, d: &Data, a: &[f64], b: &[f64]) -> Vec<f64> {
    let n = b.len();
    let mut x = b.to_vec();
    smooth::solve_m(m, d, &mut x);
    let mut r = vec![0.0; n];
    for _ in 0..4 {
        for i in 0..n {
            // (hi, lo) = b_i − Σ_j A_ij x_j, accumulated in double-double
            let (mut hi, mut lo) = (b[i], 0.0f64);
            for j in 0..n {
                let p = -a[i * n + j] * x[j];
                let pe = (-a[i * n + j]).mul_add(x[j], -p);
                let s = hi + p;
                let bb = s - hi;
                let se = (hi - (s - bb)) + (p - bb);
                hi = s;
                lo += se + pe;
            }
            r[i] = hi + lo;
        }
        smooth::solve_m(m, d, &mut r);
        for (xi, ri) in x.iter_mut().zip(&r) {
            *xi += ri;
        }
    }
    x
}

/// Normwise relative backward error of `x` as a solution of `A x = f` (Higham, *Accuracy
/// and Stability of Numerical Algorithms*, §7.1): `‖A x − f‖∞ / (‖A‖∞ ‖x‖∞ + ‖f‖∞)`, with
/// the residual evaluated in double-double.
fn backward_error(a: &[f64], x: &[f64], f: &[f64]) -> f64 {
    let n = x.len();
    let (mut rmax, mut anorm) = (0.0f64, 0.0f64);
    for i in 0..n {
        let (mut hi, mut lo) = (-f[i], 0.0f64);
        let mut rowsum = 0.0f64;
        for j in 0..n {
            let aij = a[i * n + j];
            rowsum += aij.abs();
            let p = aij * x[j];
            let pe = aij.mul_add(x[j], -p);
            let s = hi + p;
            let bb = s - hi;
            let se = (hi - (s - bb)) + (p - bb);
            hi = s;
            lo += se + pe;
        }
        rmax = rmax.max((hi + lo).abs());
        anorm = anorm.max(rowsum);
    }
    rmax / (anorm * maxabs(x) + maxabs(f)).max(1e-300)
}

/// The solve gate of S1 and S2 (lead's decision 1): per state, error ≤ max(1e-12, 8 κ₂(M) ε)
/// and error ≤ 2 × MuJoCo's own error against the exact result. Records the worst ratio
/// against each bound and the state where it occurs.
#[derive(Default)]
struct SolveGate {
    states: usize,
    /// worst `err / max(1e-12, 8κε)`: (ratio, err, κ, state)
    kappa: (f64, f64, f64, usize),
    kappa_fail: usize,
    /// worst `err / (2 err_mj)`: (ratio, err, err_mj, state)
    mj: (f64, f64, f64, usize),
    mj_fail: usize,
    kappa_max: f64,
}

impl SolveGate {
    fn bound(kappa: f64) -> f64 {
        (8.0 * kappa * f64::EPSILON).max(1e-12)
    }
    fn add(&mut self, s: usize, err: f64, kappa: f64, err_mj: Option<f64>) {
        self.states += 1;
        self.kappa_max = self.kappa_max.max(kappa);
        let r = err / Self::bound(kappa);
        if r > 1.0 {
            self.kappa_fail += 1;
        }
        if r > self.kappa.0 || self.states == 1 {
            self.kappa = (r, err, kappa, s);
        }
        if let Some(em) = err_mj {
            let r = if err == 0.0 { 0.0 } else { err / (2.0 * em) };
            if r > 1.0 {
                self.mj_fail += 1;
            }
            if r > self.mj.0 || self.states == 1 {
                self.mj = (r, err, em, s);
            }
        }
    }
    fn report(&self, g: &mut Gates, what: &str, with_mj: bool) {
        let (r, e, k, s) = self.kappa;
        g.check(
            &format!("{what}: err / max(1e-12, 8κε)"),
            r,
            1.0,
            &format!(
                "worst state {s}: err {e:.2e}, κ₂(M) {k:.2e}, bound {:.2e}; {} of {} states over; max κ {:.2e}",
                Self::bound(k),
                self.kappa_fail,
                self.states,
                self.kappa_max
            ),
        );
        if with_mj {
            // the per-state "≤ 2 × MuJoCo's own error" clause, withdrawn by the lead as
            // ill-posed (a ratio to an error that is 0 or 1e-20 when the oracle shares
            // MuJoCo's arithmetic); the measurement stays as information
            let (r, e, em, s) = self.mj;
            g.info(
                &format!("  withdrawn: {what}: err / (2 · MuJoCo err)"),
                r,
                &format!(
                    "worst state {s}: err {e:.2e}, MuJoCo {em:.2e}; {} of {} states over",
                    self.mj_fail, self.states
                ),
            );
        }
    }
}

fn s1(xml: &str, oracle: &str) -> usize {
    let mut m = load(xml);
    m.opt.disable.constraint = true;
    let o = read_dyno(oracle);
    let n = o["n"][0] as usize;
    let (nq, nv, nu, na, nb) = (m.nq, m.nv, m.nu, m.na, m.nbody());
    let mut d = Data::new(&m);
    let mut w = [0.0f64; 18];
    let has_exact = o.contains_key("qacc_exact");
    let mut tmp3 = vec![0.0; nv];
    let mut tmp = vec![0.0; nv];
    let mut tmp2 = vec![0.0; nv];
    let mut tau = vec![0.0; nv];
    let (mut g_lt, mut g_aba, mut g_rt) = (
        SolveGate::default(),
        SolveGate::default(),
        SolveGate::default(),
    );
    // like-for-like: each implementation against the exact solve of its own (M, f)
    let (mut g_lt2, mut g_aba2) = (SolveGate::default(), SolveGate::default());
    let mut ratios: Vec<f64> = Vec::new();
    // lead's gate (b): backward error on our own (M, f); (c) max round-trip error vs MuJoCo's
    let (mut eta_lt, mut eta_aba) = ((0.0f64, 0usize), (0.0f64, 0usize));
    let (mut rt_ours, mut rt_mj) = (0.0f64, 0.0f64);
    for s in 0..n {
        let sl = |k: &str, len: usize| &o[k][s * len..(s + 1) * len];
        d.qpos.copy_from_slice(sl("qpos", nq));
        d.qvel.copy_from_slice(sl("qvel", nv));
        d.act.copy_from_slice(sl("act", na));
        d.ctrl.copy_from_slice(sl("ctrl", nu));
        d.qfrc_applied.copy_from_slice(sl("qfrc_applied", nv));
        for b in 0..nb {
            d.xfrc_applied[b].copy_from_slice(&sl("xfrc_applied", 6 * nb)[6 * b..6 * b + 6]);
        }
        forward::forward(&m, &mut d);
        let xpos: Vec<f64> = d.xpos.iter().flatten().copied().collect();
        w[0] = w[0].max(maxdiff(&xpos, sl("xpos", 3 * nb)));
        let mdense = smooth::dense_m(&m, &d.qm);
        w[1] = w[1].max(rel(&mdense, sl("M", nv * nv)));
        w[2] = w[2].max(rel(&d.qfrc_bias, sl("qfrc_bias", nv)));
        w[3] = w[3].max(rel(&d.qacc_smooth, sl("qacc_smooth", nv)));
        w[4] = w[4].max(
            rel(&d.qfrc_passive, sl("qfrc_passive", nv))
                .min(maxdiff(&d.qfrc_passive, sl("qfrc_passive", nv))),
        );
        w[5] = w[5].max(
            rel(&d.qfrc_actuator, sl("qfrc_actuator", nv))
                .min(maxdiff(&d.qfrc_actuator, sl("qfrc_actuator", nv))),
        );
        // ABA: qacc = M⁻¹(qfrc_smooth + bias − Jᵀxfrc) computed independently, external
        // wrenches through the tree
        for (i, t) in tau.iter_mut().enumerate() {
            *t = d.qfrc_passive[i] + d.qfrc_applied[i] + d.qfrc_actuator[i];
        }
        aba::aba(&m, &mut d, &tau, &mut tmp);
        w[6] = w[6].max(rel(&tmp, sl("qacc_smooth", nv)));
        let kappa = if has_exact {
            cond2(sl("M", nv * nv), nv)
        } else {
            0.0
        };
        if has_exact {
            let (ex, mj) = (sl("qacc_exact", nv), sl("qacc_smooth", nv));
            g_lt.add(s, rel(&d.qacc_smooth, ex), kappa, Some(rel(mj, ex)));
            g_aba.add(s, rel(&tmp, ex), kappa, Some(rel(mj, ex)));
            let mo = smooth::dense_m(&m, &d.qm);
            let ours_ex = exact_solve(&m, &d, &mo, &d.qfrc_smooth);
            g_lt2.add(s, rel(&d.qacc_smooth, &ours_ex), kappa, Some(rel(mj, ex)));
            g_aba2.add(s, rel(&tmp, &ours_ex), kappa, Some(rel(mj, ex)));
        }
        {
            let mo = smooth::dense_m(&m, &d.qm);
            let e1 = backward_error(&mo, &d.qacc_smooth, &d.qfrc_smooth);
            let e2 = backward_error(&mo, &tmp, &d.qfrc_smooth);
            if e1 > eta_lt.0 {
                eta_lt = (e1, s);
            }
            if e2 > eta_aba.0 {
                eta_aba = (e2, s);
            }
        }
        // inverse dynamics against mj_inverse
        smooth::inverse(&m, &mut d, sl("qacc_in", nv), &mut tmp2);
        w[7] = w[7].max(rel(&tmp2, sl("qfrc_inverse", nv)));
        // ABA ∘ RNEA identity: τ = inverse(qacc_in) + passive ⇒ ABA(τ) = qacc_in
        for i in 0..nv {
            tau[i] = tmp2[i] + d.qfrc_passive[i];
        }
        let save = d.xfrc_applied.clone();
        d.xfrc_applied.iter_mut().for_each(|x| *x = [0.0; 6]);
        aba::aba(&m, &mut d, &tau, &mut tmp);
        w[8] = w[8].max(rel(&tmp, sl("qacc_in", nv)));
        if has_exact {
            // the exact result of the round trip is q̈ itself
            let mj = rel(sl("mj_roundtrip", nv), sl("qacc_in", nv));
            let e = rel(&tmp, sl("qacc_in", nv));
            g_rt.add(s, e, kappa, Some(mj));
            ratios.push(e / mj.max(1e-300));
            rt_ours = rt_ours.max(e);
            rt_mj = rt_mj.max(mj);
        }
        // RNEA ∘ ABA: backward error of the same round trip, in force space
        smooth::inverse(&m, &mut d, &tmp, &mut tmp3);
        for (t, p) in tmp3.iter_mut().zip(&d.qfrc_passive) {
            *t += p;
        }
        w[9] = w[9].max(rel(&tmp3, &tau));
        // the same round trip through CRBA + LᵀDL
        for i in 0..nv {
            tmp[i] = tau[i] - d.qfrc_bias[i];
        }
        smooth::solve_m(&m, &d, &mut tmp);
        w[10] = w[10].max(rel(&tmp, sl("qacc_in", nv)));
        d.xfrc_applied = save;
        if has_exact {
            let ex = sl("qacc_exact", nv);
            w[11] = w[11].max(rel(&d.qacc_smooth, ex));
            w[12] = w[12].max(rel(sl("qacc_smooth", nv), ex));
            w[13] = w[13].max(rel(sl("mj_roundtrip", nv), sl("qacc_in", nv)));
            // our factor applied to MuJoCo's qfrc_smooth, and our qfrc_smooth vs MuJoCo's
            tmp.copy_from_slice(sl("qfrc_smooth", nv));
            smooth::solve_m(&m, &d, &mut tmp);
            w[14] = w[14].max(rel(&tmp, ex));
            w[15] = w[15].max(rel(&d.qfrc_smooth, sl("qfrc_smooth", nv)));
            // our LᵀDL of MuJoCo's M (same sparsity), on MuJoCo's f
            let md = sl("M", nv * nv);
            let mut dm = d.clone();
            for i in 0..nv {
                for k in 0..m.m_rownnz[i] {
                    let adr = m.m_rowadr[i] + k;
                    dm.qm[adr] = md[i * nv + m.m_colind[adr]];
                }
            }
            smooth::factor_m(&m, &mut dm);
            tmp.copy_from_slice(sl("qfrc_smooth", nv));
            smooth::solve_m(&m, &dm, &mut tmp);
            w[16] = w[16].max(rel(&tmp, ex));
            // entrywise relative difference of M
            let ours = smooth::dense_m(&m, &d.qm);
            for k in 0..nv * nv {
                if md[k] != 0.0 {
                    let r = ((ours[k] - md[k]) / md[k]).abs();
                    if r > w[17] && std::env::var("DYN_MDIFF").is_ok() {
                        println!(
                            "  M[{},{}] ours {:e} mj {:e} diag {:e} {:e}",
                            k / nv,
                            k % nv,
                            ours[k],
                            md[k],
                            md[(k / nv) * (nv + 1)],
                            md[(k % nv) * (nv + 1)]
                        );
                    }
                    w[17] = w[17].max(r);
                }
            }
        }
    }
    let mut g = Gates { fails: 0 };
    let note = format!("{n} states; max over states of ‖Δ‖∞/‖ref‖∞");
    g.check("body positions vs mj_kinematics (m)", w[0], 1e-12, "");
    g.check("mass matrix M (CRBA)", w[1], 1e-12, &note);
    g.check("bias force c(q,q̇) (RNEA)", w[2], 1e-12, "");
    g.check("passive force (abs if smaller)", w[4], 1e-12, "");
    g.check("actuator force (abs if smaller)", w[5], 1e-12, "");
    g.check("inverse dynamics vs mj_inverse", w[7], 1e-12, "");
    if has_exact {
        // decision 1 of slice 2: conditioning-aware solve gates against the exact solve
        g_lt.report(&mut g, "qacc (CRBA + LᵀDL) vs exact", true);
        g_aba.report(&mut g, "qacc (ABA) vs exact", true);
        println!("  (exact = MuJoCo's (M, f) solved exactly: ours carries our M's rounding, MuJoCo's does not)");
        let bgate = 8.0 * nv as f64 * f64::EPSILON;
        g.check(
            "backward error η, LᵀDL on own (M, f)",
            eta_lt.0,
            bgate,
            &format!(
                "max over states (state {}); η = ‖Mx − f‖∞/(‖M‖∞‖x‖∞ + ‖f‖∞), gate 8·nv·ε",
                eta_lt.1
            ),
        );
        g.check(
            "backward error η, ABA on own (M, f)",
            eta_aba.0,
            bgate,
            &format!("max over states (state {}); M from CRBA", eta_aba.1),
        );
        g.check(
            "ABA∘RNEA max error / (2 · MuJoCo max)",
            rt_ours / (2.0 * rt_mj).max(1e-300),
            1.0,
            &format!("ours max {rt_ours:.2e}, MuJoCo's forward(inverse) max {rt_mj:.2e}"),
        );
        g_lt2.report(&mut g, "qacc (CRBA + LᵀDL) vs own exact", true);
        g_aba2.report(&mut g, "qacc (ABA) vs own exact", true);
        println!("  (own exact = each implementation's own (M, f) solved exactly)");
        g_rt.report(&mut g, "ABA∘RNEA identity", true);
        ratios.sort_by(f64::total_cmp);
        if !ratios.is_empty() {
            let q = |f: f64| ratios[((ratios.len() - 1) as f64 * f) as usize];
            println!(
                "  round trip, ours / MuJoCo per state: median {:.2}, 90% {:.2}, max {:.2}",
                q(0.5),
                q(0.9),
                q(1.0)
            );
        }
        g.info(
            "  old gate: qacc (CRBA + LᵀDL) vs MuJoCo",
            w[3],
            "slice 1 gate 1e-12, superseded",
        );
        g.info(
            "  old gate: qacc (ABA) vs MuJoCo",
            w[6],
            "slice 1 gate 1e-12, superseded",
        );
        g.info(
            "  old gate: ABA∘RNEA identity",
            w[8],
            "slice 1 gate 1e-12, superseded; ‖ABA(RNEA(q̈)) − q̈‖∞/‖q̈‖∞",
        );
    } else {
        g.check("unconstrained qacc (CRBA + LᵀDL)", w[3], 1e-12, "");
        g.check("unconstrained qacc (ABA)", w[6], 1e-12, "");
        g.check("ABA∘RNEA identity", w[8], 1e-12, "‖ABA(RNEA(q̈)) − q̈‖∞/‖q̈‖∞");
    }
    g.info("  same round trip through CRBA + LᵀDL", w[10], "");
    g.info(
        "  RNEA∘ABA backward error (force space)",
        w[9],
        "‖RNEA(ABA(τ)) − τ‖∞/‖τ‖∞",
    );
    if has_exact {
        g.info(
            "  MuJoCo's own forward(inverse(q̈)) − q̈",
            w[13],
            "MuJoCo round trip, same norm",
        );
        g.info(
            "  qacc: ours vs exact M⁻¹f",
            w[11],
            "exact = rational-residual refinement",
        );
        g.info("  qacc: MuJoCo vs exact M⁻¹f", w[12], "");
        g.info(
            "  qacc: our LᵀDL on MuJoCo's f vs exact",
            w[14],
            "isolates the solve",
        );
        g.info("  qfrc_smooth f: ours vs MuJoCo", w[15], "");
        g.info(
            "  qacc: our LᵀDL of MuJoCo's M and f vs exact",
            w[16],
            "isolates M rounding",
        );
        g.info("  M entrywise relative difference (max)", w[17], "");
    }
    g.fails
}

// ------------------------------------------------------------------------------------- S2

fn s2(xml: &str, oracle: &str) -> usize {
    let mut m = load(xml);
    m.opt.disable.constraint = true;
    let o = read_dyno(oracle);
    let nstep = o["nstep"][0] as usize;
    m.opt.integrator = match o["integrator"][0] as i64 {
        0 => forma_dyn::model::Integrator::Euler,
        1 => forma_dyn::model::Integrator::Rk4,
        3 => forma_dyn::model::Integrator::ImplicitFast,
        other => panic!("integrator {other} not supported"),
    };
    let (nq, nv, nu, na) = (m.nq, m.nv, m.nu, m.na);
    let mut d = Data::new(&m);
    d.qpos.copy_from_slice(&o["qpos0"]);
    d.qvel.copy_from_slice(&o["qvel0"]);
    d.act.copy_from_slice(&o["act0"]);
    let (mut eq, mut ev, mut ea) = (0.0f64, 0.0f64, 0.0f64);
    let trace: usize = std::env::var("DYN_TRACE")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    let (mut sq, mut sv) = (0.0f64, 0.0f64);
    let (mut fq1, mut fv1) = (0.0f64, 0.0f64);
    for k in 0..nstep {
        d.ctrl.copy_from_slice(&o["ctrl"][k * nu..(k + 1) * nu]);
        forward::step(&m, &mut d);
        let rq = &o["qpos"][k * nq..(k + 1) * nq];
        let rv = &o["qvel"][k * nv..(k + 1) * nv];
        eq = eq.max(maxdiff(&d.qpos, rq));
        ev = ev.max(maxdiff(&d.qvel, rv));
        if k + 1 == ((1.0 / m.opt.timestep).round() as usize).min(nstep) {
            fq1 = maxdiff(&d.qpos, rq);
            fv1 = maxdiff(&d.qvel, rv);
        }
        if trace > 0 && (k % trace == 0 || k < 3) {
            let (iq, iv) = (argmax_diff(&d.qpos, rq), argmax_diff(&d.qvel, rv));
            println!(
                "  step {k:6}: |Δq| {:.3e} (q{iq})  |Δv| {:.3e} (v{iv})",
                maxdiff(&d.qpos, rq),
                maxdiff(&d.qvel, rv)
            );
        }
        sq = sq.max(maxabs(rq));
        sv = sv.max(maxabs(rv));
        if na > 0 {
            ea = ea.max(maxdiff(&d.act, &o["act"][k * na..(k + 1) * na]));
        }
    }
    let mut g = Gates { fails: 0 };
    let t = nstep as f64 * m.opt.timestep;
    // decision 2 of slice 2: (ii) free-running error at 1 s against 3× MuJoCo's own one-ulp
    // divergence, (i) teacher-forced one-step error against the S1 bound; a run on which
    // MuJoCo itself blows up has no reference
    let finite = ["qpos", "qvel", "act"]
        .iter()
        .all(|k| o[*k].iter().all(|x| x.is_finite()));
    let warned = o
        .get("warnings")
        .is_some_and(|w| w.iter().any(|x| *x != 0.0));
    let k1 = ((1.0 / m.opt.timestep).round() as usize).min(nstep) - 1;
    if !finite || warned {
        println!(
            "{:<44} {:>11}  {:>14}  MuJoCo {} on this run (warnings {:?}): neither pass nor fail",
            "trajectory: NO REFERENCE",
            "-",
            "",
            if finite {
                "raised warnings"
            } else {
                "produced non-finite values"
            },
            o.get("warnings")
        );
    } else if let (Some(pq), Some(pv)) = (o.get("pert_dq"), o.get("pert_dv")) {
        let rq = &o["qpos"][k1 * nq..(k1 + 1) * nq];
        let rv = &o["qvel"][k1 * nv..(k1 + 1) * nv];
        let gq = (3.0 * pq[k1]).max(1e-10);
        let gv = (3.0 * pv[k1] / sv.max(1.0)).max(1e-10);
        g.check(
            "free-running qpos |Δ| at 1 s / gate",
            fq1 / gq,
            1.0,
            &format!(
                "|Δq| {fq1:.2e}; gate max(1e-10, 3 × MuJoCo 1-ulp {:.2e}) = {gq:.2e}",
                pq[k1]
            ),
        );
        g.check(
            "free-running qvel |Δ|/max|v| at 1 s / gate",
            fv1 / sv.max(1.0) / gv,
            1.0,
            &format!(
                "|Δv|/max|v| {:.2e}; gate max(1e-10, 3 × MuJoCo 1-ulp {:.2e}) = {gv:.2e}",
                fv1 / sv.max(1.0),
                pv[k1] / sv.max(1.0)
            ),
        );
        let _ = (rq, rv);
        // calibrated line (lead): MuJoCo against itself with its initial state perturbed once
        // by this model's worst teacher-forced one-step difference (median of 16 directions)
        match std::fs::metadata(format!("{oracle}.calib")) {
            Ok(_) => {
                let c = read_dyno(&format!("{oracle}.calib"));
                let (cq, cv) = (c["div_q"][0], c["div_v"][0] / sv.max(1.0));
                g.check(
                    "free-running qpos |Δ| at 1 s / calibrated",
                    fq1 / (3.0 * cq),
                    1.0,
                    &format!(
                        "|Δq| {fq1:.2e}; 3 × MuJoCo self-divergence {cq:.2e} from δq {:.1e}, δv {:.1e}",
                        c["dq"][0], c["dv"][0]
                    ),
                );
                g.check(
                    "free-running qvel |Δ|/max|v| at 1 s / calib.",
                    fv1 / sv.max(1.0) / (3.0 * cv),
                    1.0,
                    &format!(
                        "|Δv|/max|v| {:.2e}; 3 × MuJoCo self-divergence {cv:.2e}",
                        fv1 / sv.max(1.0)
                    ),
                );
            }
            Err(_) => println!("  calibrated free-run line: no {oracle}.calib yet"),
        }
        let (tf, tq, tv) = teacher_forced(&m, &o);
        tf.report(&mut g, "teacher-forced one-step Δv", false);
        println!("  teacher-forced one-step max |Δq| {tq:.3e}, max |Δv| {tv:.3e} (abs; TFDELTA {tq:e} {tv:e})");
    }
    if let (Some(pq), Some(pv)) = (o.get("pert_dq"), o.get("pert_dv")) {
        g.info(
            "MuJoCo vs itself, 1-ulp qvel0: max |Δq|",
            maxabs(pq),
            "divergence floor of this trajectory",
        );
        g.info(
            "MuJoCo vs itself, 1-ulp qvel0: max |Δv|/max|v|",
            maxabs(pv) / sv.max(1.0),
            "",
        );
        if let Some(wn) = o.get("warnings") {
            if wn.iter().any(|x| *x != 0.0) {
                println!("  MuJoCo raised warnings on this run (counts by type): {wn:?}");
            }
        }
    }
    g.info(
        "  old gate: trajectory qpos max |Δ| (abs)",
        eq,
        &format!("slice 1 gate 1e-10, superseded; {nstep} steps, {t:.3} s, max|q| {sq:.2}"),
    );
    g.info(
        "  old gate: trajectory qvel max |Δ| / max|qvel|",
        ev / sv.max(1.0),
        &format!("slice 1 gate 1e-10, superseded; abs {ev:.2e}, max|v| {sv:.2}"),
    );
    if na > 0 {
        g.check("trajectory act max |Δ|", ea, 1e-10, "");
    }
    g.fails
}

/// MuJoCo's state before step `k` of a trajectory file.
fn set_state_before(o: &Fields, d: &mut Data, k: usize) {
    let (nq, nv, na) = (d.qpos.len(), d.qvel.len(), d.act.len());
    if k == 0 {
        d.qpos.copy_from_slice(&o["qpos0"]);
        d.qvel.copy_from_slice(&o["qvel0"]);
        d.act.copy_from_slice(&o["act0"]);
    } else {
        d.qpos.copy_from_slice(&o["qpos"][(k - 1) * nq..k * nq]);
        d.qvel.copy_from_slice(&o["qvel"][(k - 1) * nv..k * nv]);
        d.act.copy_from_slice(&o["act"][(k - 1) * na..k * na]);
    }
}

/// Teacher forcing: every step restarts from MuJoCo's state. The one-step error is the
/// relative error of the velocity increment, ‖v_ours − v_mj‖∞ / ‖v_mj − v_k‖∞ (the
/// step's acceleration solve), against max(1e-12, 8 κ₂(M) ε) with M at the step's start.
fn teacher_forced(m: &Model, o: &Fields) -> (SolveGate, f64, f64) {
    let (nq, nv, nu) = (m.nq, m.nv, m.nu);
    let (mut wq, mut wv) = (0.0f64, 0.0f64);
    let nstep = o["nstep"][0] as usize;
    let mut d = Data::new(m);
    let mut gate = SolveGate::default();
    let mut v0 = vec![0.0; nv];
    for k in 0..nstep {
        set_state_before(o, &mut d, k);
        d.ctrl.copy_from_slice(&o["ctrl"][k * nu..(k + 1) * nu]);
        v0.copy_from_slice(&d.qvel);
        smooth::fwd_position(m, &mut d);
        let kappa = cond2(&smooth::dense_m(m, &d.qm), nv);
        forward::step(m, &mut d);
        let rv = &o["qvel"][k * nv..(k + 1) * nv];
        let inc = rv
            .iter()
            .zip(&v0)
            .fold(0.0f64, |a, (x, y)| a.max((x - y).abs()));
        let e = maxdiff(&d.qvel, rv) / inc.max(1e-300);
        gate.add(k, e, kappa, None);
        wq = wq.max(maxdiff(&d.qpos, &o["qpos"][k * nq..(k + 1) * nq]));
        wv = wv.max(maxdiff(&d.qvel, rv));
    }
    (gate, wq, wv)
}

// ------------------------------------------------------------------------------------- timing

fn best_of<F: FnMut()>(reps: usize, iters: usize, mut f: F) -> f64 {
    let mut best = f64::INFINITY;
    for _ in 0..reps {
        let t0 = Instant::now();
        for _ in 0..iters {
            f();
        }
        best = best.min(t0.elapsed().as_secs_f64() / iters as f64);
    }
    best * 1e6
}

fn loadavg() -> String {
    std::fs::read_to_string("/proc/loadavg")
        .map(|s| s.split_whitespace().take(3).collect::<Vec<_>>().join(" "))
        .unwrap_or_else(|_| "?".into())
}

fn timing(xml: &str, name: &str) -> usize {
    let mut m = load(xml);
    m.opt.disable.constraint = true;
    let mut d = Data::new(&m);
    if let Some(k) = m.keyframes.first() {
        d.qpos.copy_from_slice(&k.qpos);
    }
    for (i, v) in d.qvel.iter_mut().enumerate() {
        *v = ((i * 7919) % 13) as f64 * 0.1 - 0.6;
    }
    forward::forward(&m, &mut d);
    let nv = m.nv;
    let qacc: Vec<f64> = (0..nv).map(|i| ((i * 31) % 7) as f64 * 0.3 - 0.9).collect();
    let mut out = vec![0.0; nv];
    let mut tau = vec![0.0; nv];
    let (reps, it) = (7, 20000);
    let la0 = loadavg();
    let t_kin = best_of(reps, it, || {
        smooth::kinematics(&m, &mut d);
        smooth::com_pos(&m, &mut d);
    });
    let t_crb = best_of(reps, it, || smooth::crb(&m, &mut d));
    let t_fac = best_of(reps, it, || {
        smooth::factor_m(&m, &mut d);
    });
    let t_vel = best_of(reps, it, || smooth::com_vel(&m, &mut d));
    let t_rne = best_of(reps, it, || smooth::rne(&m, &mut d, Some(&qacc), &mut out));
    let t_id = best_of(reps, it, || {
        smooth::kinematics(&m, &mut d);
        smooth::com_pos(&m, &mut d);
        smooth::com_vel(&m, &mut d);
        smooth::rne(&m, &mut d, Some(&qacc), &mut out);
    });
    let t_aba = best_of(reps, it, || {
        tau.copy_from_slice(&d.qfrc_applied);
        aba::aba(&m, &mut d, &tau, &mut out)
    });
    let t_fwd = best_of(reps, it / 2, || forward::forward(&m, &mut d));
    let mut d2 = d.clone();
    let t_step = best_of(reps, it / 2, || forward::step(&m, &mut d2));
    let la1 = loadavg();
    println!(
        "timing {name} (nv {nv}, nbody {}), µs, best of {reps}×{it}; load {la0} → {la1}",
        m.nbody()
    );
    for (k, v) in [
        ("kinematics + com_pos", t_kin),
        ("CRBA", t_crb),
        ("LᵀDL factor", t_fac),
        ("velocities (com_vel)", t_vel),
        ("RNEA (given kinematics)", t_rne),
        ("inverse dynamics from (q,q̇,q̈)", t_id),
        ("ABA (given kinematics)", t_aba),
        ("forward (all stages)", t_fwd),
        ("step (contact-free)", t_step),
    ] {
        println!("  {k:<34} {v:8.3}");
    }
    0
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 2 {
        eprintln!("usage: see the module documentation");
        std::process::exit(2);
    }
    let fails = match args[1].as_str() {
        "s0" => s0(&args[2], &args[3]),
        "s0geom" => geoms::s0geom(&args[2], &args[3]),
        "ctiming" => perf::ctiming(&args[2]),
        "cprof" => perf::cprof(&args[2], &args[3], args[4].parse().expect("count")),
        "s1" => s1(&args[2], &args[3]),
        "s2" => s2(&args[2], &args[3]),
        "timing" => timing(&args[2], args.get(3).map(String::as_str).unwrap_or("")),
        "s3gear" => {
            let f = |i: usize| -> f64 { args[i].parse().expect("number") };
            s3::gear(&args[2], f(3), f(4), f(5), f(6))
        }
        "s3loop" => s3::loop_model(
            &args[2],
            args.get(3).map_or(100_000, |s| s.parse().expect("steps")),
        ),
        "s5timing" => s5::s5timing(
            &args[2],
            &args[3],
            args.get(4).is_some_and(|a| a == "forma"),
        ),
        "s5energy" => s5::s5energy(
            &args[2],
            &args[3],
            args.get(4).map_or("0.8 0.01 0.001", String::as_str),
            args.get(5).is_some_and(|p| p == "mujoco"),
        ),
        "s5" => s5::s5(&args[2], &args[3]),
        "s3soft" => s3::soft(&args[2], &args[3]),
        "s3linkages" => s3::linkages(),
        "s3energy" => s3::energy_curves(
            args.get(2).map_or(1_000_000, |s| s.parse().expect("steps")),
            args.get(3).map_or(".", String::as_str),
        ),
        "s3diag" => s3::loop_diag(
            &args[2],
            args.get(3).map_or(100_000, |s| s.parse().expect("steps")),
            args.get(4).map_or("euler", String::as_str),
        ),
        other => {
            eprintln!("unknown command {other}");
            2
        }
    };
    if fails > 0 {
        std::process::exit(1);
    }
}
