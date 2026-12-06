//! `charness stime MODEL.xml STATES.dyno [forma]`: the builder's `dyncore s5timing` workload
//! (MuJoCo's recorded states and contacts from `mjc_timing stiming`, replayed; MuJoCo's default
//! solver settings), with the per-state statistics of the solve (tree mode, iterations, solves).

use forma_dyn::contact::{Contact, ContactKey, ContactSource};
use forma_dyn::model::Cone;
use forma_dyn::{forward, mjcf, solver, Data, DynError, Model};
use std::collections::BTreeMap;
use std::time::Instant;

pub type Fields = BTreeMap<String, Vec<f64>>;

pub fn read_dyno(path: &str) -> Fields {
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
        let v = (0..n)
            .map(|k| f64::from_le_bytes(bytes[off + 8 * k..off + 8 * k + 8].try_into().expect("8")))
            .collect();
        off += 8 * n;
        out.insert(name.to_string(), v);
    }
    out
}

pub struct Replay(pub Vec<Contact>);

impl ContactSource for Replay {
    fn contacts(&mut self, _: &Model, _: &Data, out: &mut Vec<Contact>) -> Result<(), DynError> {
        out.clear();
        out.extend_from_slice(&self.0);
        Ok(())
    }
}

pub fn oracle_contacts(o: &Fields) -> Vec<Vec<Contact>> {
    let mut out = Vec::new();
    let mut off = 0;
    for &n in &o["ncon"] {
        let n = n as usize;
        out.push(
            (0..n)
                .map(|i| {
                    let v = &o["contacts"][32 * (off + i)..32 * (off + i + 1)];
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
                        key: ContactKey { geom1: g[0] as u32, geom2: g[1] as u32, slot: i as u16 },
                    }
                })
                .collect(),
        );
        off += n;
    }
    out
}

pub fn best_of<F: FnMut()>(reps: usize, iters: usize, mut f: F) -> f64 {
    let mut best = f64::INFINITY;
    for _ in 0..reps {
        let t0 = Instant::now();
        for _ in 0..iters {
            f();
        }
        best = best.min(t0.elapsed().as_secs_f64() / iters as f64);
    }
    1e6 * best
}

pub fn loadavg() -> String {
    std::fs::read_to_string("/proc/loadavg")
        .map(|s| s.split_whitespace().take(3).collect::<Vec<_>>().join(" "))
        .unwrap_or_else(|_| "?".into())
}

pub fn stime(a: &[String]) {
    let (xml, states) = (&a[0], &a[1]);
    let forma = a.get(2).is_some_and(|x| x.starts_with("forma"));
    let cone_override = a.get(3).map(String::as_str);
    let o = read_dyno(states);
    let mj = forma_dyn::model::ContactProfile::mujoco_defaults();
    let mut m = mjcf::load_file_with(xml, &mj).expect("model");
    m.opt.constraint_mode = forma_dyn::model::ConstraintMode::MujocoSoft;
    m.opt.cone = if o["cone"][0] == 1.0 { Cone::Elliptic } else { Cone::Pyramidal };
    match cone_override {
        Some("elliptic") => m.opt.cone = Cone::Elliptic,
        Some("pyramidal") => m.opt.cone = Cone::Pyramidal,
        _ => {}
    }
    let fp = forma_dyn::model::ContactProfile::forma();
    if forma {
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
    let mut warm = o["qacc_warmstart"].clone();
    if forma {
        for k in 1..k_n {
            d.qpos.copy_from_slice(&o["qpos"][(k - 1) * nq..k * nq]);
            d.qvel.copy_from_slice(&o["qvel"][(k - 1) * nv..k * nv]);
            d.qacc_warmstart.copy_from_slice(&warm[(k - 1) * nv..k * nv]);
            d.warm_valid = true;
            forward::forward_with(&m, &mut d, &mut reps[k - 1]).expect("forward");
            warm[k * nv..(k + 1) * nv].copy_from_slice(&d.qacc);
        }
    }
    let set = |d: &mut Data, k: usize| {
        d.qpos.copy_from_slice(&o["qpos"][k * nq..(k + 1) * nq]);
        d.qvel.copy_from_slice(&o["qvel"][k * nv..(k + 1) * nv]);
        d.qacc_warmstart.copy_from_slice(&warm[k * nv..(k + 1) * nv]);
        d.warm_valid = true;
        d.time = 0.0;
    };
    let (mut it, mut sv, mut ls, mut rows, mut ncon) = (0, 0, 0, 0, 0);
    let (mut fac, mut reu, mut r1, mut cpl) = (0, 0, 0, 0);
    for (k, rep) in reps.iter_mut().enumerate() {
        set(&mut d, k);
        forward::forward_with(&m, &mut d, rep).expect("forward");
        let st = d.efc.stats;
        it += st.iterations;
        sv += st.solves;
        ls += st.ls_evals;
        fac += st.factorizations;
        reu += st.reuses;
        r1 += st.rank1;
        cpl += usize::from(st.coupled);
        rows += d.efc.nefc;
        ncon += d.contacts.iter().filter(|c| !c.exclude).count();
    }
    if std::env::var("STIME_PROFILE").is_ok() {
        for _ in 0..5 {
            for (k, rep) in reps.iter_mut().enumerate() {
                set(&mut d, k);
                forward::step_with(&m, &mut d, rep).expect("step");
            }
        }
        return;
    }
    let la0 = loadavg();
    let calls = 20 * k_n;
    let mut i = 0;
    let t_step = best_of(9, calls, || {
        let k = i % k_n;
        i += 1;
        set(&mut d, k);
        forward::step_with(&m, &mut d, &mut reps[k]).expect("step");
    });
    let t_set = best_of(9, calls, || {
        let k = i % k_n;
        i += 1;
        set(&mut d, k);
    });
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
    let kf = k_n as f64;
    println!(
        "{} {} profile, {:?} cone, {k_n} states: step (replayed contacts, minus state copy) {:.3} µs; solver alone {:.3} µs; per state: {:.2} contacts, {:.1} rows, {:.2} Newton iterations, {:.2} solves, {:.2} line-search evals, {:.2} factorisations, {:.2} reuses, {:.2} rank-one updates, coupled solve sufficed in {cpl}/{k_n}; load {la0} -> {}",
        xml.rsplit('/').next().unwrap_or(xml),
        if forma { "Forma" } else { "MuJoCo" },
        m.opt.cone,
        t_step - t_set,
        t_solve,
        ncon as f64 / kf,
        rows as f64 / kf,
        it as f64 / kf,
        sv as f64 / kf,
        ls as f64 / kf,
        fac as f64 / kf,
        reu as f64 / kf,
        r1 as f64 / kf,
        loadavg()
    );
}
