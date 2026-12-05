//! Gate harness for forma-dyn against MuJoCo oracle files (see `bench/world/dyncore/`).
//!
//! ```text
//! cargo run --release -p forma-dyn --example dyncore -- s0 MODEL.xml ORACLE.model.dyno
//! cargo run --release -p forma-dyn --example dyncore -- s0geom MODEL.xml ORACLE.geoms.dyno
//! cargo run --release -p forma-dyn --example dyncore -- s1 MODEL.xml ORACLE.states.dyno
//! cargo run --release -p forma-dyn --example dyncore -- s2 MODEL.xml ORACLE.traj.dyno
//! cargo run --release -p forma-dyn --example dyncore -- timing MODEL.xml [NAME]
//! cargo run --release -p forma-dyn --example dyncore -- s3gear ORACLE.dyno RATIO OMEGA LOAD DAMP
//! cargo run --release -p forma-dyn --example dyncore -- s3loop MODEL.xml [NSTEP]
//! cargo run --release -p forma-dyn --example dyncore -- s3soft MODEL.xml ORACLE.trajeq.dyno
//! cargo run --release -p forma-dyn --example dyncore -- s3linkages
//! ```
//! Each command prints one gate line per quantity: the measured number, the gate and PASS or
//! FAIL; the process exits with status 1 if any gate fails.

use std::collections::BTreeMap;
use std::time::Instant;

use forma_dyn::math::{quat2mat, rotate_diag};
use forma_dyn::model::JointType;
use forma_dyn::{aba, forward, mjcf, smooth, Data, Model};

mod geoms;
mod s3;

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

fn load(path: &str) -> Model {
    let loaded = if path.ends_with(".urdf") {
        forma_dyn::urdf::load_file(path)
    } else {
        mjcf::load_file(path)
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
    g.check(
        "total mass (rel)",
        (m.total_mass() - total_mj).abs() / total_mj,
        1e-12,
        &format!("{:.6} kg", total_mj),
    );
    let mass: Vec<f64> = m.bodies.iter().map(|b| b.mass).collect();
    g.check(
        "per-body mass (rel to max)",
        maxdiff(&mass, &o["body_mass"]) / maxabs(&o["body_mass"]),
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
        maxdiff(&stm, &o["body_subtreemass"]) / total_mj,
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
        g.check(
            "equality data (anchors, polycoef)",
            maxdiff(&eq, &o["eq_data"]),
            1e-12,
            "",
        );
    }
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
    g.check("unconstrained qacc (CRBA + LᵀDL)", w[3], 1e-12, "");
    g.check("unconstrained qacc (ABA)", w[6], 1e-12, "");
    g.check("inverse dynamics vs mj_inverse", w[7], 1e-12, "");
    g.check("ABA∘RNEA identity", w[8], 1e-12, "‖ABA(RNEA(q̈)) − q̈‖∞/‖q̈‖∞");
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
    for k in 0..nstep {
        d.ctrl.copy_from_slice(&o["ctrl"][k * nu..(k + 1) * nu]);
        forward::step(&m, &mut d);
        let rq = &o["qpos"][k * nq..(k + 1) * nq];
        let rv = &o["qvel"][k * nv..(k + 1) * nv];
        eq = eq.max(maxdiff(&d.qpos, rq));
        ev = ev.max(maxdiff(&d.qvel, rv));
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
    g.check(
        "trajectory qpos max |Δ| (abs)",
        eq,
        1e-10,
        &format!("{nstep} steps, {t:.3} s, max|q| {sq:.2}"),
    );
    g.check(
        "trajectory qvel max |Δ| / max|qvel|",
        ev / sv.max(1.0),
        1e-10,
        &format!("abs {ev:.2e}, max|v| {sv:.2}"),
    );
    if na > 0 {
        g.check("trajectory act max |Δ|", ea, 1e-10, "");
    }
    g.fails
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
        "s3soft" => s3::soft(&args[2], &args[3]),
        "s3linkages" => s3::linkages(),
        other => {
            eprintln!("unknown command {other}");
            2
        }
    };
    if fails > 0 {
        std::process::exit(1);
    }
}
