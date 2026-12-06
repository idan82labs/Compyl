//! Verifier's comparison harness for forma-dyn (independent of examples/dyncore).
//!   vharness dyn   MODEL REF      compare model + random-state dynamics with `vor.py dyn`
//!   vharness eqres MODEL REF      equality residual at random states vs `vor.py eqres`
//!   vharness chain MODEL REF      planar chain vs mpmath reference (`vor.py chain`)
//!   vharness load  MODEL          load only; print result or error, and the ignored list
use forma_dyn::{aba, forward, mjcf, smooth, urdf, Data, Model};
use std::collections::BTreeMap;

fn read_ref(p: &str) -> BTreeMap<String, Vec<f64>> {
    let b = std::fs::read(p).expect("read ref");
    let nl = b.iter().position(|&c| c == b'\n').expect("header");
    let head = std::str::from_utf8(&b[..nl]).expect("utf8");
    let mut it = head.split_whitespace();
    let tag = it.next();
    assert!(tag == Some("VREF1") || tag == Some("DYNO1"));
    let mut off = nl + 1;
    let mut out = BTreeMap::new();
    for item in it {
        let (k, n) = item.rsplit_once(':').expect("item");
        let n: usize = n.parse().expect("len");
        let v = (0..n)
            .map(|i| f64::from_le_bytes(b[off + 8 * i..off + 8 * i + 8].try_into().expect("8")))
            .collect();
        off += 8 * n;
        out.insert(k.to_string(), v);
    }
    out
}

fn load(p: &str) -> Result<Model, String> {
    if p.ends_with(".urdf") {
        urdf::load_file(p).map_err(|e| e.to_string())
    } else {
        mjcf::load_file(p).map_err(|e| e.to_string())
    }
}

fn maxabs(a: &[f64]) -> f64 {
    a.iter().fold(0.0f64, |m, x| m.max(x.abs()))
}
fn maxdiff(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len(), "length mismatch");
    a.iter()
        .zip(b)
        .fold(0.0f64, |m, (x, y)| m.max((x - y).abs()))
}
fn rel(a: &[f64], b: &[f64]) -> f64 {
    // relative infinity-norm difference; references below 1e-9 in norm are compared absolutely
    let s = maxabs(b).max(1e-9);
    maxdiff(a, b) / s
}

struct Worst(BTreeMap<&'static str, (f64, usize)>);
impl Worst {
    fn add(&mut self, k: &'static str, v: f64, s: usize) {
        let e = self.0.entry(k).or_insert((0.0, 0));
        if v > e.0 || v.is_nan() {
            *e = (v, s);
        }
    }
}

fn cmd_dyn(model: &str, refp: &str) -> i32 {
    let mut m = match load(model) {
        Ok(m) => m,
        Err(e) => {
            println!("LOAD-ERROR {e}");
            return 3;
        }
    };
    let r = read_ref(refp);
    let sz = &r["sizes"];
    let ours = [
        m.nq,
        m.nv,
        m.nu,
        m.na,
        m.nbody(),
        m.joints.len(),
        m.constraints.len(),
        m.tendons.len(),
        m.keyframes.len(),
    ];
    let mut fails = 0;
    let names = [
        "nq", "nv", "nu", "na", "nbody", "njnt", "neq", "ntendon", "nkey",
    ];
    for i in 0..9 {
        if ours[i] as f64 != sz[i] {
            println!(
                "SIZE-MISMATCH {} ours {} mujoco {}",
                names[i], ours[i], sz[i]
            );
            fails += 1;
        }
    }
    if fails > 0 && (ours[0] as f64 != sz[0] || ours[1] as f64 != sz[1] || ours[4] as f64 != sz[4])
    {
        return 1;
    }
    let mut w = Worst(BTreeMap::new());
    let o = &r["opt"];
    w.add(
        "opt timestep/gravity",
        maxdiff(
            &[
                m.opt.timestep,
                m.opt.gravity[0],
                m.opt.gravity[1],
                m.opt.gravity[2],
            ],
            &o[..4],
        ),
        0,
    );
    let integ = match m.opt.integrator {
        forma_dyn::model::Integrator::Euler => 0.0,
        forma_dyn::model::Integrator::Rk4 => 1.0,
        forma_dyn::model::Integrator::ImplicitFast => 3.0,
        _ => -1.0,
    };
    if integ != o[4] {
        println!("INTEGRATOR-MISMATCH ours {integ} mujoco {}", o[4]);
        fails += 1;
    }
    let mass: Vec<f64> = m.bodies.iter().map(|b| b.mass).collect();
    w.add("body mass (rel)", rel(&mass, &r["body_mass"]), 0);
    let mut iw = 0.0f64;
    for (i, b) in m.bodies.iter().enumerate() {
        let rm = forma_dyn::math::quat2mat(&b.iquat);
        let full = forma_dyn::math::rotate_diag(&rm, &b.inertia);
        let f: Vec<f64> = full.to_vec();
        let mj = &r["body_inertia_full"][9 * i..9 * i + 9];
        let s = maxabs(mj).max(1e-300);
        iw = iw.max(maxdiff(&f, mj) / s);
    }
    w.add("body inertia (rel per body)", iw, 0);
    let ipos: Vec<f64> = m.bodies.iter().flat_map(|b| b.ipos).collect();
    w.add("body ipos", maxdiff(&ipos, &r["body_ipos"]), 0);
    let pos: Vec<f64> = m.bodies.iter().flat_map(|b| b.pos).collect();
    w.add("body pos", maxdiff(&pos, &r["body_pos"]), 0);
    let mut qd = 0.0f64;
    for (i, b) in m.bodies.iter().enumerate() {
        let mj = &r["body_quat"][4 * i..4 * i + 4];
        let d1 = maxdiff(&b.quat, mj);
        let neg: Vec<f64> = mj.iter().map(|x| -x).collect();
        qd = qd.max(d1.min(maxdiff(&b.quat, &neg)));
    }
    w.add("body quat", qd, 0);
    let ax: Vec<f64> = m.joints.iter().flat_map(|j| j.axis).collect();
    w.add("joint axis", maxdiff(&ax, &r["jnt_axis"]), 0);
    let jp: Vec<f64> = m.joints.iter().flat_map(|j| j.pos).collect();
    w.add("joint pos", maxdiff(&jp, &r["jnt_pos"]), 0);
    let jr: Vec<f64> = m.joints.iter().flat_map(|j| j.range).collect();
    w.add("joint range", maxdiff(&jr, &r["jnt_range"]), 0);
    let js: Vec<f64> = m.joints.iter().map(|j| j.stiffness).collect();
    w.add("joint stiffness", maxdiff(&js, &r["jnt_stiffness"]), 0);
    let arm: Vec<f64> = m.dofs.iter().map(|d| d.armature).collect();
    w.add("dof armature", maxdiff(&arm, &r["dof_armature"]), 0);
    let dmp: Vec<f64> = m.dofs.iter().map(|d| d.damping).collect();
    w.add("dof damping", maxdiff(&dmp, &r["dof_damping"]), 0);
    w.add("qpos0", maxdiff(&m.qpos0, &r["qpos0"]), 0);
    w.add("qpos_spring", maxdiff(&m.qpos_spring, &r["qpos_spring"]), 0);
    if let Some(k) = m.keyframes.first() {
        w.add("key qpos", maxdiff(&k.qpos, &r["key_qpos"]), 0);
    }
    let gear: Vec<f64> = m.actuators.iter().map(|a| a.gear).collect();
    w.add("actuator gear", maxdiff(&gear, &r["act_gear"]), 0);

    m.opt.disable.constraint = true;
    let n = r["n"][0] as usize;
    let (nq, nv, nu, na, nb) = (m.nq, m.nv, m.nu, m.na, m.nbody());
    let mut d = Data::new(&m);
    let mut tmp = vec![0.0; nv];
    let mut tau = vec![0.0; nv];
    let mut inv = vec![0.0; nv];
    let mut worst_cond = (0.0f64, 0.0f64);
    for s in 0..n {
        let sl = |k: &str, len: usize| &r[k][s * len..(s + 1) * len];
        d.reset(&m);
        d.qpos.copy_from_slice(sl("qpos", nq));
        d.qvel.copy_from_slice(sl("qvel", nv));
        d.act.copy_from_slice(sl("act", na));
        d.ctrl.copy_from_slice(sl("ctrl", nu));
        d.qfrc_applied.copy_from_slice(sl("qfrc_applied", nv));
        for b in 0..nb {
            d.xfrc_applied[b].copy_from_slice(&sl("xfrc_applied", 6 * nb)[6 * b..6 * b + 6]);
        }
        forward::forward(&m, &mut d);
        let xp: Vec<f64> = d.xpos.iter().flatten().copied().collect();
        w.add("xpos (m)", maxdiff(&xp, sl("xpos", 3 * nb)), s);
        let xi: Vec<f64> = d.xipos.iter().flatten().copied().collect();
        w.add("xipos (m)", maxdiff(&xi, sl("xipos", 3 * nb)), s);
        let mut qq = 0.0f64;
        for b in 0..nb {
            let mj = &sl("xquat", 4 * nb)[4 * b..4 * b + 4];
            let neg: Vec<f64> = mj.iter().map(|x| -x).collect();
            qq = qq.max(maxdiff(&d.xquat[b], mj).min(maxdiff(&d.xquat[b], &neg)));
        }
        w.add("xquat", qq, s);
        let md = smooth::dense_m(&m, &d.qm);
        w.add("M (rel)", rel(&md, sl("M", nv * nv)), s);
        w.add("bias (rel)", rel(&d.qfrc_bias, sl("bias", nv)), s);
        w.add(
            "bias abs diff / max|M| (info)",
            maxdiff(&d.qfrc_bias, sl("bias", nv)) / maxabs(sl("M", nv * nv)).max(1e-300),
            s,
        );
        w.add("passive (rel)", rel(&d.qfrc_passive, sl("passive", nv)), s);
        w.add(
            "actuator (rel)",
            rel(&d.qfrc_actuator, sl("qfrc_actuator", nv)),
            s,
        );
        w.add("act_dot (rel)", rel(&d.act_dot, sl("act_dot", na)), s);
        let e = rel(&d.qacc, sl("qacc", nv));
        let c = sl("cond", 1)[0];
        w.add("qacc (rel)", e, s);
        w.add(
            "qacc rel / max(1e-12, 8 cond eps)",
            e / (8.0 * c * f64::EPSILON).max(1e-12),
            s,
        );
        if c > worst_cond.0 {
            worst_cond = (c, e);
        }
        for i in 0..nv {
            tau[i] = d.qfrc_passive[i] + d.qfrc_applied[i] + d.qfrc_actuator[i];
        }
        aba::aba(&m, &mut d, &tau, &mut tmp);
        w.add("qacc ABA (rel)", rel(&tmp, sl("qacc", nv)), s);
        // inverse dynamics without wrenches (the reference zeroed them)
        for b in 0..nb {
            d.xfrc_applied[b] = [0.0; 6];
        }
        smooth::inverse(&m, &mut d, sl("qacc_in", nv), &mut inv);
        // MuJoCo qfrc_inverse = M qacc + bias - passive (constraints off); ours likewise
        w.add("inverse (rel)", rel(&inv, sl("inverse", nv)), s);
    }
    println!(
        "model {model}: n={n} nv={nv} worst cond(M)={:.3e} (qacc rel err there {:.2e})",
        worst_cond.0, worst_cond.1
    );
    for (k, (v, s)) in &w.0 {
        let gate = if k.contains("(info)") {
            f64::INFINITY
        } else if k.contains("cond") || k.starts_with("qacc") {
            if k.contains("cond") {
                1.0
            } else {
                f64::INFINITY
            }
        } else {
            1e-12
        };
        let flag = if *v <= gate {
            "ok"
        } else {
            fails += 1;
            "OVER"
        };
        println!("  {k:<28} {v:10.3e} (state {s}) {flag}");
    }
    if !m.ignored.is_empty() {
        let mut ig: Vec<String> = m
            .ignored
            .iter()
            .map(|s| s.split(" (line").next().unwrap_or("").to_string())
            .collect();
        ig.sort();
        ig.dedup();
        println!("  ignored: {}", ig.join("; "));
    }
    if fails > 0 {
        1
    } else {
        0
    }
}

fn cmd_eqres(model: &str, refp: &str) -> i32 {
    let mut m = load(model).expect("load");
    m.opt.disable.contact = true;
    m.opt.disable.limit = true;
    let r = read_ref(refp);
    let n = r["n"][0] as usize;
    let nq = m.nq;
    let mut d = Data::new(&m);
    let mut worst = (0.0f64, 0usize, 0.0, 0.0);
    for s in 0..n {
        d.reset(&m);
        d.qpos.copy_from_slice(&r["qpos"][s * nq..(s + 1) * nq]);
        forward::forward(&m, &mut d);
        let ours = forma_dyn::constraint::max_residual(&m, &mut d);
        let mj = r["res"][s];
        let e = (ours - mj).abs() / mj.max(1e-300);
        if e > worst.0 {
            worst = (e, s, ours, mj);
        }
    }
    println!(
        "eqres {model}: worst rel diff of max |g| {:.3e} at state {} (ours {:.6e}, mujoco {:.6e})",
        worst.0, worst.1, worst.2, worst.3
    );
    i32::from(worst.0 > 1e-9)
}

fn cmd_chain(model: &str, refp: &str) -> i32 {
    let m = load(model).expect("load");
    let r = read_ref(refp);
    let n = r["n"][0] as usize;
    let nv = m.nv;
    let mut d = Data::new(&m);
    let (mut wm, mut wb, mut wa, mut wmm, mut wbm, mut wam) =
        (0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
    for s in 0..n {
        let sl = |k: &str, len: usize| &r[k][s * len..(s + 1) * len];
        d.reset(&m);
        d.qpos.copy_from_slice(sl("qpos", nv));
        d.qvel.copy_from_slice(sl("qvel", nv));
        d.qfrc_applied.copy_from_slice(sl("qfrc_applied", nv));
        forward::forward(&m, &mut d);
        let md = smooth::dense_m(&m, &d.qm);
        wm = wm.max(rel(&md, sl("M_ref", nv * nv)));
        wb = wb.max(rel(&d.qfrc_bias, sl("bias_ref", nv)));
        wa = wa.max(rel(&d.qacc, sl("qacc_ref", nv)));
        wmm = wmm.max(rel(sl("M_mj", nv * nv), sl("M_ref", nv * nv)));
        wbm = wbm.max(rel(sl("bias_mj", nv), sl("bias_ref", nv)));
        wam = wam.max(rel(sl("qacc_mj", nv), sl("qacc_ref", nv)));
    }
    println!("chain {model} n={n}: vs 50-digit Lagrangian  ours M {wm:.2e} bias {wb:.2e} qacc {wa:.2e} | MuJoCo M {wmm:.2e} bias {wbm:.2e} qacc {wam:.2e}");
    i32::from(wm > 1e-12 || wb > 1e-12)
}

/// Free-run ours on a builder trajectory file (DYNO1, from oracle.py traj) and print
/// max|Δqpos| against MuJoCo's recorded run every `every` steps.
fn cmd_traj(model: &str, refp: &str, every: usize) -> i32 {
    let mut m = load(model).expect("load");
    let r = read_ref(refp);
    m.opt.disable.constraint = true;
    m.opt.integrator = match r["integrator"][0] as i32 {
        0 => forma_dyn::model::Integrator::Euler,
        1 => forma_dyn::model::Integrator::Rk4,
        3 => forma_dyn::model::Integrator::ImplicitFast,
        _ => panic!("integrator"),
    };
    let nstep = r["nstep"][0] as usize;
    let (nq, nv, nu) = (m.nq, m.nv, m.nu);
    let mut d = Data::new(&m);
    d.qpos.copy_from_slice(&r["qpos0"]);
    d.qvel.copy_from_slice(&r["qvel0"]);
    d.act.copy_from_slice(&r["act0"]);
    for k in 0..nstep {
        d.ctrl.copy_from_slice(&r["ctrl"][k * nu..(k + 1) * nu]);
        forward::step(&m, &mut d);
        if (k + 1) % every == 0 || k + 1 == nstep {
            let dq = maxdiff(&d.qpos, &r["qpos"][k * nq..(k + 1) * nq]);
            let dv = maxdiff(&d.qvel, &r["qvel"][k * nv..(k + 1) * nv]);
            println!("{} {:.3e} {:.3e}", k + 1, dq, dv);
        }
    }
    0
}

/// FNV-1a hash of the state bytes after `n` steps with seeded controls (an LCG), for the
/// model's own integrator and constraints (contact is not simulated by this crate).
fn cmd_hash(model: &str, n: usize, integ: &str) -> i32 {
    let mut m = load(model).expect("load");
    m.opt.integrator = match integ {
        "Euler" => forma_dyn::model::Integrator::Euler,
        "RK4" => forma_dyn::model::Integrator::Rk4,
        "implicitfast" => forma_dyn::model::Integrator::ImplicitFast,
        "variational" => forma_dyn::model::Integrator::Variational,
        _ => m.opt.integrator,
    };
    let mut d = Data::new(&m);
    if let Some(k) = m.keyframes.first() {
        d.qpos.copy_from_slice(&k.qpos);
    }
    let mut s: u64 = 0x2545_f491_4f6c_dd1d;
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for k in 0..n {
        if k % 25 == 0 {
            for c in d.ctrl.iter_mut() {
                s = s
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                *c = ((s >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0;
            }
        }
        forward::step(&m, &mut d);
    }
    for b in d.state_bytes() {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    let fin = d.qpos.iter().chain(&d.qvel).all(|x| x.is_finite());
    println!("hash {model} {integ} n={n}: {h:016x} finite={fin}");
    0
}

fn contact_model(model: &str, profile: &str) -> Model {
    use forma_dyn::model::ContactProfile;
    let p = if profile == "mujoco" {
        ContactProfile::mujoco_defaults()
    } else {
        ContactProfile::forma()
    };
    mjcf::load_file_with(model, &p).expect("load")
}

/// Contact trajectory against MuJoCo (`vor.py ctraj`) under the MuJoCo profile in its
/// accuracy setting: teacher-forced q̈ (MuJoCo's state, our narrowphase and solve), contact
/// counts, and the free run against MuJoCo's own one-ulp divergence.
fn cmd_ctraj(model: &str, refp: &str) -> i32 {
    use forma_dyn::contact::reference::ReferenceContacts;
    let mut m = contact_model(model, "mujoco");
    let r = read_ref(refp);
    m.opt.cone = if r["cone"][0] == 1.0 {
        forma_dyn::model::Cone::Elliptic
    } else {
        forma_dyn::model::Cone::Pyramidal
    };
    m.opt.constraint_mode = forma_dyn::model::ConstraintMode::MujocoSoft;
    m.opt.tolerance = 0.0;
    m.opt.iterations = 1000;
    m.opt.ls_iterations = 100;
    let n = r["nstep"][0] as usize;
    let (nq, nv) = (m.nq, m.nv);
    let mut d = Data::new(&m);
    let mut src = ReferenceContacts::new();
    let (mut tf, mut tf_k, mut ncm) = (0.0f64, 0usize, 0usize);
    for k in 0..n {
        d.qpos.copy_from_slice(&r["qpos"][k * nq..(k + 1) * nq]);
        d.qvel.copy_from_slice(&r["qvel"][k * nv..(k + 1) * nv]);
        d.warm_valid = false;
        forward::forward_with(&m, &mut d, &mut src).expect("forward");
        let qa = &r["qacc"][k * nv..(k + 1) * nv];
        let e = maxdiff(&d.qacc, qa) / maxabs(qa).max(1.0);
        if e > tf {
            tf = e;
            tf_k = k;
        }
        if d.contacts.iter().filter(|c| !c.exclude).count() != r["ncon"][k] as usize
            && d.contacts.len() != r["ncon"][k] as usize
        {
            ncm += 1;
        }
    }
    let mut d = Data::new(&m);
    d.qpos.copy_from_slice(&r["qpos"][..nq]);
    d.qvel.copy_from_slice(&r["qvel"][..nv]);
    let mut line = String::new();
    let (mut worst_ratio, mut worst_abs) = (0.0f64, 0.0f64);
    for k in 0..n {
        forward::step_with(&m, &mut d, &mut src).expect("step");
        let e = maxdiff(&d.qpos, &r["qpos"][(k + 1) * nq..(k + 2) * nq]);
        let fl = r["floor"][k];
        worst_abs = worst_abs.max(e);
        worst_ratio = worst_ratio.max(e / (10.0 * fl + 1e-10));
        if (k + 1) % (n / 4).max(1) == 0 {
            line += &format!(
                " t={:.2}s ours {:.2e} / MuJoCo-1ulp {:.2e};",
                (k + 1) as f64 * m.opt.timestep,
                e,
                fl
            );
        }
    }
    println!(
        "ctraj {model} ({:?}): {n} steps; teacher-forced q̈ rel {tf:.2e} (step {tf_k}); contact-count mismatches {ncm}; free run max |Δq| {worst_abs:.2e}, worst ratio to (10·floor + 1e-10) {worst_ratio:.2e};{line} warnings {}",
        m.opt.cone, r["warnings"][0]
    );
    i32::from(tf > 1e-9 || worst_ratio > 1.0)
}

fn chash_run(m: &Model, n: usize) -> u64 {
    use forma_dyn::contact::reference::ReferenceContacts;
    let mut d = Data::new(m);
    if let Some(k) = m.keyframes.first() {
        d.qpos.copy_from_slice(&k.qpos);
    }
    let mut src = ReferenceContacts::new();
    for _ in 0..n {
        forward::step_with(m, &mut d, &mut src).expect("step");
    }
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in d.state_bytes() {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

/// Contact determinism: FNV-1a of the state after `n` steps with the reference narrowphase,
/// once on the calling thread and once on each of `threads` threads (own Data each).
fn cmd_chash(model: &str, n: usize, profile: &str, threads: usize) -> i32 {
    let m = std::sync::Arc::new(contact_model(model, profile));
    let h0 = chash_run(&m, n);
    let hs: Vec<u64> = (0..threads)
        .map(|_| {
            let m = m.clone();
            std::thread::spawn(move || chash_run(&m, n))
        })
        .collect::<Vec<_>>()
        .into_iter()
        .map(|j| j.join().expect("thread"))
        .collect();
    let same = hs.iter().all(|h| *h == h0);
    println!("chash {model} {profile} n={n}: {h0:016x}; {threads} threads equal: {same}");
    i32::from(!same)
}

/// Contact sets against MuJoCo (`vor.py cset`): count, exclusion flags and, point by point
/// in MuJoCo's order (falling back to nearest-point matching), geoms, dist, pos and frame.
fn cmd_cset(model: &str, refp: &str) -> i32 {
    use forma_dyn::contact::{reference::ReferenceContacts, ContactSource};
    let m = contact_model(model, "mujoco");
    let r = read_ref(refp);
    let n = r["n"][0] as usize;
    let nq = m.nq;
    let mut d = Data::new(&m);
    let mut out = Vec::new();
    let mut src = ReferenceContacts::new();
    let (mut count_bad, mut order_bad, mut excl_bad, mut total, mut unsupported) =
        (0usize, 0usize, 0usize, 0usize, 0usize);
    let (mut wd, mut wp, mut wf) = (0.0f64, 0.0f64, 0.0f64);
    let mut first_bad = String::new();
    let mut off = 0usize;
    for s in 0..n {
        let nc = r["ncon"][s] as usize;
        let mj: Vec<&[f64]> = (0..nc)
            .map(|i| &r["con"][(off + i) * 16..(off + i + 1) * 16])
            .collect();
        off += nc;
        d.qpos.copy_from_slice(&r["qpos"][s * nq..(s + 1) * nq]);
        smooth::fwd_position(&m, &mut d);
        if let Err(e) = src.contacts(&m, &d, &mut out) {
            unsupported += 1;
            if first_bad.is_empty() {
                first_bad = format!("pose {s}: {e}");
            }
            continue;
        }
        total += nc;
        if out.len() != nc {
            count_bad += 1;
            if first_bad.is_empty() {
                first_bad = format!("pose {s}: ours {} contacts, MuJoCo {nc}", out.len());
            }
            continue;
        }
        let in_order = out.iter().zip(&mj).all(|(c, x)| {
            c.geom[0] as f64 == x[0] && c.geom[1] as f64 == x[1] && maxdiff(&c.pos, &x[3..6]) < 1e-9
        });
        if !in_order {
            order_bad += 1;
        }
        for x in &mj {
            // the matching contact: same index when in order, else the nearest point of the pair
            let c = out
                .iter()
                .filter(|c| c.geom[0] as f64 == x[0] && c.geom[1] as f64 == x[1])
                .min_by(|a, b| maxdiff(&a.pos, &x[3..6]).total_cmp(&maxdiff(&b.pos, &x[3..6])));
            let Some(c) = c else {
                count_bad += 1;
                continue;
            };
            wd = wd.max((c.dist - x[2]).abs());
            wp = wp.max(maxdiff(&c.pos, &x[3..6]));
            wf = wf.max(maxdiff(&c.frame[..3], &x[6..9]));
            if f64::from(u8::from(c.exclude)) != x[15] {
                excl_bad += 1;
            }
        }
    }
    println!(
        "cset {model}: {n} poses, {total} MuJoCo contacts; count mismatches {count_bad}, out-of-order poses {order_bad}, exclude-flag mismatches {excl_bad}, unsupported {unsupported}; worst |Δdist| {wd:.2e}, |Δpos| {wp:.2e}, |Δnormal| {wf:.2e}{}",
        if first_bad.is_empty() { String::new() } else { format!("; first: {first_bad}") }
    );
    i32::from(count_bad + excl_bad + unsupported > 0 || wd > 1e-12 || wp > 1e-12 || wf > 1e-12)
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let code = match a[1].as_str() {
        "dyn" => cmd_dyn(&a[2], &a[3]),
        "eqres" => cmd_eqres(&a[2], &a[3]),
        "chain" => cmd_chain(&a[2], &a[3]),
        "ctraj" => cmd_ctraj(&a[2], &a[3]),
        "cset" => cmd_cset(&a[2], &a[3]),
        "chash" => cmd_chash(
            &a[2],
            a[3].parse().expect("n"),
            &a[4],
            a[5].parse().expect("threads"),
        ),
        "hash" => cmd_hash(&a[2], a[3].parse().expect("n"), &a[4]),
        "traj" => cmd_traj(&a[2], &a[3], a[4].parse().expect("every")),
        "load" => match load(&a[2]) {
            Ok(m) => {
                println!(
                    "LOADED nq={} nv={} nu={} nbody={} neq={} ignored={}",
                    m.nq,
                    m.nv,
                    m.nu,
                    m.nbody(),
                    m.constraints.len(),
                    m.ignored.len()
                );
                0
            }
            Err(e) => {
                println!("LOAD-ERROR {e}");
                3
            }
        },
        _ => 2,
    };
    std::process::exit(code);
}
