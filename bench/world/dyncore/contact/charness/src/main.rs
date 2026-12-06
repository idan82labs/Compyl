//! Contact-track harness (standalone workspace): energy split, timing, contact parity.
//!
//! `charness esplit <xml> <qvel> <ell|pyr>`: steps the scene under the Forma profile and,
//! per step, splits the energy change into the contact-free step from the same state and the
//! contact's difference to it; prints the steps where the verifier's `E_mod` metric rises.

use forma_dyn::contact::reference::ReferenceContacts;
use forma_dyn::model::{Cone, ContactProfile};
use forma_dyn::{energy, forward, mjcf, smooth, Data, Model};

fn total_energy(m: &Model, d: &Data) -> f64 {
    let mut dd = d.clone();
    smooth::fwd_position(m, &mut dd);
    let mut s = vec![0.0; m.nv];
    energy::kinetic(m, &dd, &mut s) + energy::potential(m, &dd)
}

fn half_dv_m_dv(m: &Model, d: &Data, dv: &[f64]) -> f64 {
    let mut dd = d.clone();
    dd.qvel.copy_from_slice(dv);
    smooth::fwd_position(m, &mut dd);
    let mut s = vec![0.0; m.nv];
    energy::kinetic(m, &dd, &mut s)
}

fn esplit(a: &[String]) {
    let xml = std::fs::read_to_string(&a[0]).expect("xml");
    let qv: Vec<f64> = std::fs::read_to_string(&a[1])
        .expect("qvel")
        .trim()
        .trim_matches(|c| c == '[' || c == ']')
        .split(',')
        .map(|x| x.trim().parse().expect("number"))
        .collect();
    let cone = if a[2] == "pyr" { Cone::Pyramidal } else { Cone::Elliptic };
    let base = if a.get(3).is_some_and(|x| x == "mujoco") {
        ContactProfile::mujoco_defaults()
    } else {
        ContactProfile::forma()
    };
    let p = ContactProfile { cone, ..base };
    let m = mjcf::load_str_with(&xml, &p).expect("model");
    let mut mfree = m.clone();
    mfree.opt.disable.contact = true;
    let mut d = Data::new(&m);
    d.qvel.copy_from_slice(&qv);
    let mut src = ReferenceContacts::new();
    let h = m.opt.timestep;
    let e0 = total_energy(&m, &d);
    let (mut corr, mut prev) = (0.0, e0);
    let (mut sum_gain, mut sum_contact, mut n) = (0.0, 0.0, 0);
    let (mut max_contact, mut max_work, mut worst_mod) = (f64::NEG_INFINITY, f64::NEG_INFINITY, 0.0f64);
    let (mut eref, mut up) = (e0, f64::NEG_INFINITY);
    for s in 0..(2.0 / h) as usize {
        let v0 = d.qvel.clone();
        let eb = total_energy(&m, &d);
        let mut dfree = d.clone();
        forward::step_with(&mfree, &mut dfree, &mut src.clone()).expect("free step");
        forward::step_with(&m, &mut d, &mut src).expect("step");
        let (ea, ef) = (total_energy(&m, &d), total_energy(&m, &dfree));
        let nv = m.nv;
        let e = &d.efc;
        let w: f64 = (0..e.nefc)
            .map(|i| e.force[i] * (0..nv).map(|k| e.j[i * nv + k] * d.qvel[k]).sum::<f64>() * h)
            .sum();
        // the verifier's E_mod: free-flight correction for bodies without contact force
        let mut touched = vec![false; m.nbody()];
        for (i, c) in d.contacts.iter().enumerate() {
            if forma_dyn::solver::contact_force(&m, &d, i).iter().any(|f| *f != 0.0) {
                for g in c.geom {
                    touched[m.geoms[g].body] = true;
                }
            }
        }
        for b in 1..m.nbody() {
            if touched[b] {
                continue;
            }
            let ad = m.bodies[b].dofadr;
            let (mut lin, mut ang) = (vec![0.0; nv], vec![0.0; nv]);
            for k in 0..3 {
                lin[ad + k] = d.qvel[ad + k] - v0[ad + k];
                ang[ad + 3 + k] = d.qvel[ad + 3 + k] - v0[ad + 3 + k];
            }
            corr += half_dv_m_dv(&m, &d, &lin) - half_dv_m_dv(&m, &d, &ang);
        }
        let em = ea + corr;
        let forced = (0..d.contacts.len())
            .any(|i| forma_dyn::solver::contact_force(&m, &d, i).iter().any(|f| *f != 0.0));
        if forced {
            up = up.max((em - eref) / e0.abs());
        } else {
            eref = em;
        }
        if em - prev > 1e-9 * e0.abs() {
            n += 1;
            sum_gain += ef - eb;
            sum_contact += ea - ef;
            max_contact = max_contact.max(ea - ef);
            max_work = max_work.max(w);
            worst_mod = worst_mod.max((em - prev) / e0.abs());
            println!(
                "step {s}: E_mod rise {:.3e}·|E0|; contact-free step {:+.3e} J; contact step − free step {:+.3e} J; contact work h·fᵀJv⁺ {:+.3e} J; {} contacts",
                (em - prev) / e0.abs(),
                ef - eb,
                ea - ef,
                w,
                d.contacts.len()
            );
        }
        prev = em;
    }
    println!("E0 {e0:.4} J; verifier metric max (E_mod − E_mod(touchdown))/|E0| = {up:.3e}; {n} steps with an E_mod rise (largest {worst_mod:.2e}·|E0|): Σ contact-free-step change {sum_gain:+.4e} J, Σ contact difference {sum_contact:+.4e} J, largest single contact difference {max_contact:+.3e} J, largest contact work h·fᵀJv⁺ {max_work:+.3e} J");
}

mod cover;
mod dethash;
mod rest;
mod stime;
mod stress;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    match a.get(1).map(String::as_str) {
        Some("esplit") => esplit(&a[2..]),
        Some("stime") => stime::stime(&a[2..]),
        Some("dethash") => dethash::dethash(),
        Some("cover") => cover::cover(&a[2..]),
        Some("rest") => rest::rest(),
        Some("stress") => stress::stress(&a[2..]),
        Some("boxes-xml") => println!("{}", stress::boxes_xml()),
        _ => eprintln!("usage: charness esplit <xml> <qvel> <ell|pyr>"),
    }
}
