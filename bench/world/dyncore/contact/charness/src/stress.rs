//! `charness stress boxes|humanoid [HUMANOID.xml] [SECONDS]`: contact-rich stress runs under
//! the four profile/cone combinations, with the reference narrowphase: mean and worst step time,
//! contacts, Newton iterations and solves per step, and energy behaviour.
//!
//! Energy: `E = kinetic + potential`; reported are `E_end/E0`, the largest single-step rise of
//! `E` (relative to |E0|), and the largest rise above the running minimum. Neither is a proof of
//! passivity (the explicit integrator's own gyroscopic term and the penetration spring's
//! give-back both raise E); the gated energy metrics are the verifier's.

use forma_dyn::contact::reference::ReferenceContacts;
use forma_dyn::model::{Cone, ContactProfile};
use forma_dyn::{energy, forward, mjcf, smooth, Data, Model};
use std::time::Instant;

fn total_energy(m: &Model, d: &Data, scratch: &mut Data, s: &mut [f64]) -> f64 {
    scratch.qpos.copy_from_slice(&d.qpos);
    scratch.qvel.copy_from_slice(&d.qvel);
    smooth::fwd_position(m, scratch);
    energy::kinetic(m, scratch, s) + energy::potential(m, scratch)
}

pub fn boxes_xml() -> String {
    // 100 boxes: a 5 × 5 grid, 4 layers, staggered and rotated (deterministic LCG)
    let mut seed: u64 = 0x2545_f491_4f6c_dd1d;
    let mut u = move || {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        (seed >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut b = String::new();
    for k in 0..100 {
        let (i, j, l) = (k % 5, (k / 5) % 5, k / 25);
        let (x, y) = (-0.5 + 0.25 * i as f64 + 0.04 * (u() - 0.5), -0.5 + 0.25 * j as f64 + 0.04 * (u() - 0.5));
        let z = 0.1 + 0.25 * l as f64 + 0.05 * u();
        let a = 0.6 * (u() - 0.5);
        let s = [0.05 + 0.04 * u(), 0.05 + 0.04 * u(), 0.04 + 0.03 * u()];
        b += &format!(
            r#"<body pos="{x} {y} {z}" quat="{} 0 {} {}"><freejoint/><geom type="box" size="{} {} {}" mass="{}"/></body>"#,
            (a / 2.0).cos(),
            0.3 * (a / 2.0).sin(),
            (a / 2.0).sin(),
            s[0],
            s[1],
            s[2],
            0.2 + 2.0 * u()
        );
    }
    format!(r#"<mujoco><option timestep="0.002"/><worldbody><geom type="plane" size="0 0 1"/>{b}</worldbody></mujoco>"#)
}

pub fn stress(a: &[String]) {
    let what = a[0].as_str();
    let secs: f64 = a.get(2).and_then(|x| x.parse().ok()).unwrap_or(2.0);
    let fp = ContactProfile::forma();
    let mj = ContactProfile::mujoco_defaults();
    let profiles = [
        ("Forma elliptic (default)", ContactProfile { cone: Cone::Elliptic, ..fp }),
        ("Forma pyramidal", ContactProfile { cone: Cone::Pyramidal, ..fp }),
        ("MuJoCo pyramidal", ContactProfile { cone: Cone::Pyramidal, ..mj }),
        ("MuJoCo elliptic", ContactProfile { cone: Cone::Elliptic, ..mj }),
    ];
    for (label, p) in profiles {
        let m = match what {
            "boxes" => mjcf::load_str_with(&boxes_xml(), &p).expect("boxes"),
            _ => mjcf::load_file_with(&a[1], &p).expect("humanoid"),
        };
        let mut m = m;
        if std::env::var("STRESS_NOLIMIT").is_ok() {
            m.opt.disable.limit = true;
        }
        let mut d = Data::new(&m);
        if what != "boxes" {
            // zero controls from the standing default pose: the humanoid falls
            if let Some(k) = m.keyframes.first() {
                d.qpos.copy_from_slice(&k.qpos);
            }
        }
        let mut scratch = d.clone();
        let mut s = vec![0.0; m.nv];
        let mut src = ReferenceContacts::new();
        let e0 = total_energy(&m, &d, &mut scratch, &mut s);
        let (mut prev, mut emin, mut rise_step, mut rise_min) = (e0, e0, 0.0f64, 0.0f64);
        let n = (secs / m.opt.timestep) as usize;
        let (mut tsum, mut tmax, mut cmax, mut csum, mut it, mut sv) = (0.0, 0.0f64, 0, 0, 0, 0);
        for step in 0..n {
            if std::env::var("STRESS_PROGRESS").is_ok() && step % 25 == 0 {
                eprintln!("{label}: step {step}, {:.1} ms/step so far, {} contacts", 1e3 * tsum / (step.max(1) as f64), d.contacts.len());
            }
            let t0 = Instant::now();
            forward::step_with(&m, &mut d, &mut src).expect("step");
            let dt = t0.elapsed().as_secs_f64();
            tsum += dt;
            tmax = tmax.max(dt);
            let nc = d.contacts.iter().filter(|c| !c.exclude).count();
            cmax = cmax.max(nc);
            csum += nc;
            it += d.efc.stats.iterations;
            sv += d.efc.stats.solves.max(1);
            let e = total_energy(&m, &d, &mut scratch, &mut s);
            rise_step = rise_step.max(e - prev);
            emin = emin.min(e);
            rise_min = rise_min.max(e - emin);
            prev = e;
        }
        let ke = {
            scratch.qpos.copy_from_slice(&d.qpos);
            scratch.qvel.copy_from_slice(&d.qvel);
            smooth::fwd_position(&m, &mut scratch);
            energy::kinetic(&m, &scratch, &mut s)
        };
        let nf = n as f64;
        println!(
            "{what} | {label} | nv {} | {n} steps of {} s | step mean {:.1} µs, worst {:.1} µs | contacts mean {:.1}, max {cmax} | Newton it/step {:.2}, solves/step {:.2} | E_end/E0 {:.4}, final KE {:.2e} J | max step rise {:.2e}·|E0|, max rise above running min {:.2e}·|E0| | finite {}",
            m.nv,
            m.opt.timestep,
            1e6 * tsum / nf,
            1e6 * tmax,
            csum as f64 / nf,
            it as f64 / nf,
            sv as f64 / nf,
            prev / e0,
            ke,
            rise_step / e0.abs(),
            rise_min / e0.abs(),
            d.qpos.iter().all(|x| x.is_finite())
        );
    }
}
