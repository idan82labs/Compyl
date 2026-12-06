//! S5 contact parity against MuJoCo (`oracle.py contacts`): teacher-forced accelerations with
//! MuJoCo's own contacts replayed through [`ContactSource`] (the solve alone), the reference
//! narrowphase's contacts against MuJoCo's at the same states, and a free run with the
//! reference narrowphase against MuJoCo's trajectory and its 1e-12 calibration run.

use forma_dyn::contact::reference::ReferenceContacts;
use forma_dyn::contact::{Contact, ContactKey, ContactSource};
use forma_dyn::model::Cone;
use forma_dyn::{forward, Data, DynError, Model};

use super::{best_of, load, loadavg, maxabs, read_dyno, Fields, Gates};

/// Replays a fixed contact list.
pub struct Replay(pub Vec<Contact>);

impl ContactSource for Replay {
    fn contacts(&mut self, _: &Model, _: &Data, out: &mut Vec<Contact>) -> Result<(), DynError> {
        out.clear();
        out.extend_from_slice(&self.0);
        Ok(())
    }
}

fn contact_from(v: &[f64], slot: u16) -> Contact {
    let g = [v[0] as usize, v[1] as usize];
    let mut frame = [0.0; 9];
    frame.copy_from_slice(&v[5..14]);
    Contact {
        geom: g,
        pos: [v[2], v[3], v[4]],
        frame,
        dist: v[14],
        includemargin: v[15],
        dim: v[16] as usize,
        friction: [v[17], v[18], v[19], v[20], v[21]],
        solref: [v[22], v[23]],
        solreffriction: [v[24], v[25]],
        solimp: [v[26], v[27], v[28], v[29], v[30]],
        exclude: v[31] != 0.0,
        pair: None,
        key: ContactKey {
            geom1: g[0] as u32,
            geom2: g[1] as u32,
            slot,
        },
    }
}

/// Per-step MuJoCo contacts of the oracle.
pub fn oracle_contacts(o: &Fields) -> Vec<Vec<Contact>> {
    let mut out = Vec::new();
    let mut off = 0;
    for &n in &o["ncon"] {
        let n = n as usize;
        out.push(
            (0..n)
                .map(|i| contact_from(&o["contacts"][32 * (off + i)..32 * (off + i + 1)], i as u16))
                .collect(),
        );
        off += n;
    }
    out
}

/// The model in the oracle's setting (cone, accuracy mode).
pub fn oracle_model(xml: &str, o: &Fields) -> Model {
    let mut m = load(xml);
    m.opt.cone = if o["cone"][0] == 1.0 {
        Cone::Elliptic
    } else {
        Cone::Pyramidal
    };
    m.opt.constraint_mode = forma_dyn::model::ConstraintMode::MujocoSoft;
    m.opt.tolerance = 0.0;
    m.opt.iterations = 1000;
    m.opt.ls_iterations = 100;
    m
}

pub fn s5(xml: &str, oracle: &str) -> usize {
    let o = read_dyno(oracle);
    let m = oracle_model(xml, &o);
    let (nq, nv) = (m.nq, m.nv);
    let n = o["nstep"][0] as usize;
    let cons = oracle_contacts(&o);
    let mut g = Gates { fails: 0 };
    println!(
        "S5 contact parity {xml} ({:?} cone, nv {nv}, {n} steps of {} s; max {} contacts)",
        m.opt.cone,
        m.opt.timestep,
        cons.iter().map(Vec::len).max().unwrap_or(0)
    );
    // teacher-forced: MuJoCo's state and contacts, our solve
    let mut d = Data::new(&m);
    let (mut worst, mut worst_k, mut iters, mut mj_iters) = (0.0f64, 0, 0, 0.0f64);
    let mut refsrc = ReferenceContacts::new();
    let (mut ncon_mismatch, mut dist_err, mut checked) = (0usize, 0.0f64, 0usize);
    let mut buf = Vec::new();
    for k in 0..n {
        d.qpos.copy_from_slice(&o["qpos"][k * nq..(k + 1) * nq]);
        d.qvel.copy_from_slice(&o["qvel"][k * nv..(k + 1) * nv]);
        d.warm_valid = false;
        let mut src = Replay(cons[k].clone());
        forward::forward_with(&m, &mut d, &mut src).expect("forward");
        let qa = &o["qacc"][k * nv..(k + 1) * nv];
        let scale = maxabs(qa).max(1.0);
        let e = d
            .qacc
            .iter()
            .zip(qa)
            .fold(0.0f64, |a, (x, y)| a.max((x - y).abs()))
            / scale;
        if e > worst {
            worst = e;
            worst_k = k;
        }
        iters = iters.max(d.efc.stats.iterations);
        mj_iters = mj_iters.max(o["iters"][k]);
        // our reference narrowphase at the same state
        if refsrc.contacts(&m, &d, &mut buf).is_ok() {
            checked += 1;
            if buf.len() != cons[k].len() {
                ncon_mismatch += 1;
            } else {
                let mut a: Vec<f64> = buf.iter().map(|c| c.dist).collect();
                let mut b: Vec<f64> = cons[k].iter().map(|c| c.dist).collect();
                a.sort_by(f64::total_cmp);
                b.sort_by(f64::total_cmp);
                for (x, y) in a.iter().zip(&b) {
                    dist_err = dist_err.max((x - y).abs());
                }
            }
        }
    }
    if std::env::var("S5_DIAG").is_ok() {
        let k = worst_k;
        d.qpos.copy_from_slice(&o["qpos"][k * nq..(k + 1) * nq]);
        d.qvel.copy_from_slice(&o["qvel"][k * nv..(k + 1) * nv]);
        d.warm_valid = false;
        let mut src = Replay(cons[k].clone());
        forward::forward_with(&m, &mut d, &mut src).expect("forward");
        println!(
            "  step {k}: types {:?}\n  state {:?}\n  force {:?}\n  R {:?}\n  aref {:?}\n  qacc {:?}\n  stats {:?}",
            d.efc.typ, d.efc.state, d.efc.force, d.efc.r, d.efc.aref, d.qacc, d.efc.stats
        );
    }
    g.check(
        "teacher-forced qacc, MuJoCo contacts (rel)",
        worst,
        1e-9,
        &format!("worst at step {worst_k}; ≤ {iters} Newton iterations (MuJoCo ≤ {mj_iters})"),
    );
    g.info(
        "reference narrowphase: steps with other count",
        ncon_mismatch as f64,
        &format!("of {checked} steps; max |Δdist| {dist_err:.2e} m where counts agree"),
    );
    // free run with the reference narrowphase
    let mut d = Data::new(&m);
    d.qpos.copy_from_slice(&o["qpos"][..nq]);
    d.qvel.copy_from_slice(&o["qvel"][..nv]);
    let mut src = ReferenceContacts::new();
    let mut ok = true;
    let mut line = String::new();
    for k in 0..n {
        let t = (k as f64) * m.opt.timestep;
        let checkpoint = [0.5, 1.0, 2.0, 3.0]
            .iter()
            .any(|c| ((t - c) / m.opt.timestep).abs() < 0.5);
        if checkpoint || k == n - 1 {
            let mjq = &o["qpos"][k * nq..(k + 1) * nq];
            let cal = &o["calib_qpos"][k * nq..(k + 1) * nq];
            let ours = d
                .qpos
                .iter()
                .zip(mjq)
                .fold(0.0f64, |a, (x, y)| a.max((x - y).abs()));
            let calib = cal
                .iter()
                .zip(mjq)
                .fold(0.0f64, |a, (x, y)| a.max((x - y).abs()));
            let pass = ours <= 10.0 * calib + 1e-10;
            ok &= pass;
            line += &format!(
                " t={t:.2}: {ours:.2e} (calib {calib:.2e}){}",
                if pass { "" } else { " ✗" }
            );
        }
        if let Err(e) = forward::step_with(&m, &mut d, &mut src) {
            println!("  free run stopped at step {k}: {e}");
            ok = false;
            break;
        }
    }
    g.check(
        "free run |Δqpos| ≤ 10× calibration + 1e-10",
        if ok { 0.0 } else { 1.0 },
        0.5,
        &line,
    );
    g.fails
}

/// `s5timing MODEL.xml STATES.dyno [forma]`: contact stepping at the states recorded by
/// `mjc_timing stiming` (MuJoCo's default solver settings, the model's own cone and integrator),
/// with MuJoCo's contacts replayed, so that the figures compare against `mj_step minus
/// mj_collision` and `mj_fwdConstraint`. Each timed call sets qpos, qvel and qacc_warmstart
/// (MuJoCo's previous-step qacc) of the next recorded state, as the C tool does. Where the
/// reference narrowphase covers the model's geoms, a full step with it is timed too.
pub fn s5timing(xml: &str, states: &str, forma: bool) -> usize {
    use forma_dyn::{smooth, solver};
    let o = read_dyno(states);
    let mut m = load(xml);
    m.opt.constraint_mode = forma_dyn::model::ConstraintMode::MujocoSoft;
    m.opt.cone = if o["cone"][0] == 1.0 {
        Cone::Elliptic
    } else {
        Cone::Pyramidal
    };
    let fp = forma_dyn::model::ContactProfile::forma();
    if forma {
        // the Forma contact model on the same states and contact sets: velocity-level rows,
        // impratio and the profile's solref/solimp on every replayed contact (the cone stays
        // the recorded one)
        m.opt.impratio = fp.impratio;
        m.opt.contact_damping = fp.damping;
    }
    let (nq, nv) = (m.nq, m.nv);
    let k_n = o["nstep"][0] as usize;
    let mut cons = oracle_contacts(&o);
    if forma {
        for c in cons.iter_mut().flatten() {
            c.solref = fp.solref;
            c.solimp = fp.solimp;
        }
    }
    let mut reps: Vec<Replay> = cons.iter().map(|c| Replay(c.clone())).collect();
    let mut d = Data::new(&m);
    d.ctrl.copy_from_slice(&o["ctrl"]);
    // warm starts: MuJoCo's previous-step qacc; under the Forma model our own qacc of the
    // previous recorded state (the problem differs from MuJoCo's)
    let mut warm = o["qacc_warmstart"].clone();
    if forma {
        for k in 1..k_n {
            d.qpos.copy_from_slice(&o["qpos"][(k - 1) * nq..k * nq]);
            d.qvel.copy_from_slice(&o["qvel"][(k - 1) * nv..k * nv]);
            d.qacc_warmstart
                .copy_from_slice(&warm[(k - 1) * nv..k * nv]);
            d.warm_valid = true;
            forward::forward_with(&m, &mut d, &mut reps[k - 1]).expect("forward");
            warm[k * nv..(k + 1) * nv].copy_from_slice(&d.qacc);
        }
    }
    let set = |d: &mut Data, k: usize| {
        d.qpos.copy_from_slice(&o["qpos"][k * nq..(k + 1) * nq]);
        d.qvel.copy_from_slice(&o["qvel"][k * nv..(k + 1) * nv]);
        d.qacc_warmstart
            .copy_from_slice(&warm[k * nv..(k + 1) * nv]);
        d.warm_valid = true;
        d.time = 0.0;
    };
    // iterations and rows per state
    let (mut it_sum, mut it_max, mut rows) = (0usize, 0usize, 0usize);
    let (mut sv_sum, mut sv_max, mut ls_sum) = (0usize, 0usize, 0usize);
    for (k, rep) in reps.iter_mut().enumerate() {
        set(&mut d, k);
        forward::forward_with(&m, &mut d, rep).expect("forward");
        it_sum += d.efc.stats.iterations;
        it_max = it_max.max(d.efc.stats.iterations);
        sv_sum += d.efc.stats.solves;
        ls_sum += d.efc.stats.ls_evals;
        sv_max = sv_max.max(d.efc.stats.solves);
        rows += d.efc.nefc;
    }
    if std::env::var("S5T_PROFILE").is_ok() {
        // a fixed workload for an instruction-count profiler
        for _ in 0..5 {
            for (k, rep) in reps.iter_mut().enumerate() {
                set(&mut d, k);
                forward::step_with(&m, &mut d, rep).expect("step");
            }
        }
        return 0;
    }
    let mj_it = o["iters"].iter().sum::<f64>() / k_n as f64;
    let mj_rows = o["nefc"].iter().sum::<f64>() / k_n as f64;
    let la0 = loadavg();
    let calls = 20 * k_n;
    let mut i = 0;
    let t_step = best_of(7, calls, || {
        let k = i % k_n;
        i += 1;
        set(&mut d, k);
        forward::step_with(&m, &mut d, &mut reps[k]).expect("step");
    });
    let t_fwd = best_of(7, calls, || {
        let k = i % k_n;
        i += 1;
        set(&mut d, k);
        forward::forward_with(&m, &mut d, &mut reps[k]).expect("forward");
    });
    let t_set = best_of(7, calls, || {
        let k = i % k_n;
        i += 1;
        set(&mut d, k);
    });
    // solver alone: forward once per state, then the solve repeatedly from the same warm start
    let mut t_solve = 0.0;
    let mut ws = vec![0.0; nv];
    for (k, rep) in reps.iter_mut().enumerate() {
        set(&mut d, k);
        forward::forward_with(&m, &mut d, rep).expect("forward");
        ws.copy_from_slice(&warm[k * nv..(k + 1) * nv]);
        t_solve += best_of(7, 20, || {
            d.qacc_warmstart.copy_from_slice(&ws);
            d.warm_valid = true;
            solver::solve(&m, &mut d);
        });
    }
    t_solve /= k_n as f64;
    // the reference narrowphase, where it covers the model
    let mut refsrc = ReferenceContacts::new();
    let mut buf = Vec::new();
    set(&mut d, 0);
    smooth::fwd_position(&m, &mut d);
    let covered = refsrc.contacts(&m, &d, &mut buf).is_ok();
    let (mut t_ref_step, mut t_ref_col) = (f64::NAN, f64::NAN);
    if covered {
        t_ref_step = best_of(7, calls, || {
            let k = i % k_n;
            i += 1;
            set(&mut d, k);
            forward::step_with(&m, &mut d, &mut refsrc).expect("step");
        });
        let t_pos = best_of(7, calls, || {
            let k = i % k_n;
            i += 1;
            set(&mut d, k);
            smooth::fwd_position(&m, &mut d);
        });
        let t_pos_col = best_of(7, calls, || {
            let k = i % k_n;
            i += 1;
            set(&mut d, k);
            smooth::fwd_position(&m, &mut d);
            refsrc.contacts(&m, &d, &mut buf).expect("contacts");
        });
        t_ref_col = t_pos_col - t_pos;
    }
    let la1 = loadavg();
    println!(
        "contact timing {xml} ({} profile, nv {nv}, {:?} cone, {:?}, {k_n} MuJoCo states; mean rows ours {:.1} / MuJoCo {mj_rows:.1}), µs, best of 7; load {la0} → {la1}",
        if forma { "Forma" } else { "MuJoCo" },
        m.opt.cone,
        m.opt.integrator,
        rows as f64 / k_n as f64
    );
    println!(
        "  {:<48} {:8.3}",
        "step, replayed contacts (minus state copy)",
        t_step - t_set
    );
    println!(
        "  {:<48} {:8.3}",
        "forward, replayed contacts (minus state copy)",
        t_fwd - t_set
    );
    println!(
        "  {:<48} {:8.3}",
        "solver alone (assemble + Newton)", t_solve
    );
    println!(
        "  {:<48} {:8.2} (max {it_max}; MuJoCo {mj_it:.2})",
        "Newton iterations, mean",
        it_sum as f64 / k_n as f64
    );
    println!(
        "  {:<48} {:8.2} (max {sv_max})",
        "convex solves per step, mean",
        sv_sum as f64 / k_n as f64
    );
    println!(
        "  {:<48} {:8.2}",
        "line-search evaluations per step, mean",
        ls_sum as f64 / k_n as f64
    );
    if covered {
        println!(
            "  {:<48} {:8.3}",
            "step, reference narrowphase (minus state copy)",
            t_ref_step - t_set
        );
        println!("  {:<48} {:8.3}", "reference narrowphase alone", t_ref_col);
    } else {
        println!("  reference narrowphase: model has geom pairs it does not cover (meshes)");
    }
    0
}

/// `s5energy CONE H [FRICTION [mujoco]]`: the box of `contact_never_creates_energy` (drop from 0.6 m,
/// tilted, thrown), with a log of every corner activation: the penetration `x₀` at which the
/// corner's contact first acts, the spring energy `U(x₀) = ∫₀^{x₀} d(s)² K s / A ds` that the
/// soft model releases without having stored it (`A = J_n M⁻¹ J_nᵀ`), and the energy excess
/// over touchdown. Corners are identified by the sign pattern of the contact point in the
/// box frame (the narrowphase's slot order is not stable).
pub fn s5energy(cone: &str, h: &str, friction: &str, mujoco: bool) -> usize {
    use forma_dyn::{energy, smooth, solver};
    let xml = format!(
        r#"<mujoco><option cone="{cone}" timestep="{h}"/><worldbody>
<geom name="floor" type="plane" size="0 0 1" friction="0.00001 0.005 0.0001"/>
<body pos="0 0 0.6" quat="0.9 0.3 0.2 0.1"><freejoint/><geom type="box" size="0.1 0.07 0.05" mass="2" friction="{friction}"/></body>
</worldbody></mujoco>"#
    );
    let profile = if mujoco {
        forma_dyn::model::ContactProfile::mujoco_defaults()
    } else {
        forma_dyn::model::ContactProfile::forma()
    };
    let m = forma_dyn::mjcf::load_str_with(&xml, &profile).expect("model");
    let mut d = Data::new(&m);
    d.qvel[..6].copy_from_slice(&[1.0, -0.5, 0.0, 3.0, -2.0, 5.0]);
    let hstep = m.opt.timestep;
    let energy_of = |d: &Data| {
        let mut dd = d.clone();
        smooth::fwd_position(&m, &mut dd);
        let mut s = vec![0.0; m.nv];
        energy::kinetic(&m, &dd, &mut s) + energy::potential(&m, &dd)
    };
    let e0 = energy_of(&d);
    let mut eref = e0;
    let mut src = ReferenceContacts::new();
    let mut prev: Vec<u8> = Vec::new();
    let (mut unpaid, mut excess, mut worst_excess, mut worst_unpaid) =
        (0.0f64, 0.0f64, 0.0f64, 0.0);
    let mut nact = 0;
    let mut work = [0.0f64; 3];
    let n = (3.0 / hstep).round() as usize;
    for k in 0..n {
        forward::step_with(&m, &mut d, &mut src).expect("step");
        let e = energy_of(&d);
        // work of the contact forces over the step, h·fᵢ·(Jᵢ v_next), by row kind (normal,
        // sliding friction, torsional/rolling friction)
        {
            let nv = m.nv;
            let ef = &d.efc;
            for i in 0..ef.nefc {
                let jv: f64 = (0..nv).map(|c| ef.j[i * nv + c] * d.qvel[c]).sum();
                let w = hstep * ef.force[i] * jv;
                let ci = ef.id[i];
                let kind = if m.opt.cone == Cone::Elliptic {
                    match i - ef.efc_adr[ci] {
                        0 => 0,
                        1 | 2 => 1,
                        _ => 2,
                    }
                } else {
                    1
                };
                work[kind] += w;
            }
        }
        if d.contacts.is_empty() {
            if excess > 0.0 || unpaid > 0.0 {
                println!(
                    "  episode end t={:.4}: max excess {:.3e} J, unpaid spring energy {:.3e} J; contact work normal {:.3e} friction {:.3e} torsion/roll {:.3e} J",
                    k as f64 * hstep,
                    excess,
                    unpaid,
                    work[0],
                    work[1],
                    work[2]
                );
            }
            eref = e;
            unpaid = 0.0;
            excess = 0.0;
            work = [0.0; 3];
            prev.clear();
            continue;
        }
        // corners of the contacts used in this step (positions at the start of the step are
        // in d.contacts; the box pose has moved, so classify by the contact point against the
        // pose the contact was found at, recomputed from qpos before the step is not kept:
        // use the contact frame point relative to the current body, adequate for sign tests)
        let b = m.geoms[d.contacts[0].geom[1]].body;
        let (xp, xm) = (d.xpos[b], d.xmat[b]);
        let mut now = Vec::new();
        for (ci, c) in d.contacts.iter().enumerate() {
            let r = [c.pos[0] - xp[0], c.pos[1] - xp[1], c.pos[2] - xp[2]];
            let mut id = 0u8;
            for a in 0..3 {
                let l = xm[a] * r[0] + xm[3 + a] * r[1] + xm[6 + a] * r[2];
                if l > 0.0 {
                    id |= 1 << a;
                }
            }
            now.push(id);
            if !prev.contains(&id) && c.dist < 0.0 {
                // A = J_n M⁻¹ J_nᵀ (J_n: the elliptic normal row, or the mean of a pyramidal pair)
                let adr = d.efc.efc_adr[ci];
                let nv = m.nv;
                let mut jn = vec![0.0; nv];
                if m.opt.cone == Cone::Elliptic {
                    jn.copy_from_slice(&d.efc.j[adr * nv..(adr + 1) * nv]);
                } else {
                    let (r0, r1) = (
                        &d.efc.j[adr * nv..(adr + 1) * nv],
                        &d.efc.j[(adr + 1) * nv..(adr + 2) * nv],
                    );
                    for ((o, a), b) in jn.iter_mut().zip(r0).zip(r1) {
                        *o = 0.5 * (a + b);
                    }
                }
                let mut x = jn.clone();
                smooth::solve_m(&m, &d, &mut x);
                let a: f64 = jn.iter().zip(&x).map(|(p, q)| p * q).sum();
                let (kk, _) = solver::stiffness_damping(&c.solref, &c.solimp, hstep);
                let x0 = -c.dist;
                let steps = 200;
                let mut u = 0.0;
                for s in 0..steps {
                    let xs = (s as f64 + 0.5) / steps as f64 * x0;
                    let di = solver::impedance_at(&c.solimp, -xs);
                    u += di * di * kk * xs / a * (x0 / steps as f64);
                }
                unpaid += u;
                nact += 1;
                worst_unpaid = f64::max(worst_unpaid, unpaid);
                if nact <= 12 {
                    println!(
                        "  t={:.4} corner {id}: x0 {:.3e} m, A {:.3e}, U(x0) {:.3e} J (excess now {:.3e} J)",
                        k as f64 * hstep,
                        x0,
                        a,
                        u,
                        e - eref
                    );
                }
            }
        }
        prev = now;
        excess = excess.max(e - eref);
        worst_excess = f64::max(worst_excess, excess);
    }
    println!(
        "box {cone} h={h} friction {friction}: {nact} activations; worst episode excess {:.3e} J ({:.2e} of |E0|), worst episode unpaid {:.3e} J",
        worst_excess,
        worst_excess / e0.abs(),
        worst_unpaid
    );
    0
}
