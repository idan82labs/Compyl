//! Model-level checks: candidate pairs, allocations per pass, contact bytes (determinism).

use crate::Rng;
use forma_collide::{CollideOptions, Collider, Contact};
use forma_dyn::model::JointType;
use forma_dyn::{mjcf, smooth, Data, Model};
use std::sync::atomic::Ordering;

fn load(path: &str) -> Model {
    mjcf::load_file(path).unwrap_or_else(|e| {
        println!("LOADFAIL {e}");
        std::process::exit(3)
    })
}

/// Candidate pairs as `g1 g2 explicit`, built from the model alone except `filterparent`
/// (which forma-dyn does not carry).
pub fn pairs(path: &str, filterparent: bool) {
    let m = load(path);
    let opts = CollideOptions {
        filterparent,
        ..CollideOptions::default()
    };
    let c = match Collider::new(&m, opts) {
        Ok(c) => c,
        Err(e) => {
            println!("COLLIDERFAIL {e}");
            std::process::exit(4)
        }
    };
    for p in c.candidate_pairs_all() {
        println!("{} {} {}", p.geom1, p.geom2, u8::from(p.pair.is_some()));
    }
}

/// Random configuration within joint limits (unlimited hinges ±π, free bodies near qpos0).
pub fn random_q(m: &Model, rng: &mut Rng) -> Vec<f64> {
    let mut q = m.qpos0.clone();
    for j in &m.joints {
        let a = j.qposadr;
        match j.jtype {
            JointType::Free => {
                for k in 0..3 {
                    q[a + k] += rng.r(-0.05, 0.05);
                }
                let v = [rng.gauss(), rng.gauss(), rng.gauss(), rng.gauss()];
                let l = v.iter().map(|x| x * x).sum::<f64>().sqrt();
                for k in 0..4 {
                    q[a + 3 + k] = v[k] / l;
                }
            }
            JointType::Ball => {
                let v = [rng.gauss(), rng.gauss(), rng.gauss(), rng.gauss()];
                let l = v.iter().map(|x| x * x).sum::<f64>().sqrt();
                for k in 0..4 {
                    q[a + k] = v[k] / l;
                }
            }
            _ => {
                q[a] = if j.limited {
                    rng.r(j.range[0], j.range[1])
                } else {
                    rng.r(-3.14, 3.14)
                };
            }
        }
    }
    q
}

fn configs(m: &Model, n: usize, seed: u64) -> Vec<Vec<f64>> {
    let mut rng = Rng::new(seed);
    let mut v = vec![m.qpos0.clone()];
    for k in &m.keyframes {
        v.push(k.qpos.clone());
    }
    for _ in 0..n {
        v.push(random_q(m, &mut rng));
    }
    v
}

/// Allocations per `collide()` after one warm-up sweep over the same configurations, and after
/// a warm-up on a *different* set (a pass that meets more contacts than any warm-up pass).
pub fn alloc(path: &str, n: usize, seed: u64) {
    let m = load(path);
    let mut c = Collider::new(&m, CollideOptions::default()).expect("collider");
    let mut d = Data::new(&m);
    let mut out: Vec<Contact> = Vec::new();
    let cf = configs(&m, n, seed);
    let mut run = |cf: &[Vec<f64>], c: &mut Collider, out: &mut Vec<Contact>| -> (usize, usize, usize) {
        let mut maxc = 0;
        let mut tot = 0;
        let mut allocs = 0;
        for q in cf {
            d.qpos.copy_from_slice(q);
            smooth::kinematics(&m, &mut d);
            c.update(&d);
            let a0 = crate::ALLOCS.load(Ordering::Relaxed);
            c.collide(out).expect("collide");
            allocs += crate::ALLOCS.load(Ordering::Relaxed) - a0;
            maxc = maxc.max(out.len());
            tot += out.len();
        }
        (allocs, maxc, tot)
    };
    let (a1, mx, tot) = run(&cf, &mut c, &mut out);
    let (a2, _, _) = run(&cf, &mut c, &mut out);
    let cf2 = configs(&m, n, seed + 1000);
    let (a3, mx3, _) = run(&cf2[1 + m.keyframes.len()..], &mut c, &mut out);
    println!(
        "{path}: {} configs, contacts {tot} (max {mx}/pass); allocations: warm-up sweep {a1}, \
         same configurations again {a2}, new configurations {a3} (max {mx3}/pass)",
        cf.len()
    );
}

/// Hash of every contact's bytes over a set of configurations.
pub fn dump(path: &str, n: usize, seed: u64) {
    let m = load(path);
    let mut c = Collider::new(&m, CollideOptions::default()).expect("collider");
    let mut d = Data::new(&m);
    let mut out: Vec<Contact> = Vec::new();
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mut eat = |x: u64| {
        for b in x.to_le_bytes() {
            h ^= b as u64;
            h = h.wrapping_mul(0x100_0000_01b3);
        }
    };
    let mut ncon = 0;
    for q in configs(&m, n, seed) {
        d.qpos.copy_from_slice(&q);
        smooth::kinematics(&m, &mut d);
        c.update(&d);
        c.collide(&mut out).expect("collide");
        for k in &out {
            ncon += 1;
            eat(k.geom[0] as u64);
            eat(k.geom[1] as u64);
            for x in k.pos.iter().chain(k.frame.iter()).chain([k.dist].iter()) {
                eat(x.to_bits());
            }
            for x in k.friction.iter().chain(k.solref.iter()).chain(k.solimp.iter()) {
                eat(x.to_bits());
            }
        }
        // distance queries are part of the public surface too
        if m.nbody() > 2 {
            if let Some(dd) = c.body_distance(1, m.nbody() - 1) {
                eat(dd.dist.to_bits());
            }
        }
    }
    println!("{path}: {ncon} contacts, hash {h:016x}");
}
