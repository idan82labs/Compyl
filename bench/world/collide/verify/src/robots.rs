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
static REPEAT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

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
            // the identical pose once more: allocations here cannot come from growth caused by
            // a new pose's contact count
            let a1 = crate::ALLOCS.load(Ordering::Relaxed);
            c.collide(out).expect("collide");
            let rep = crate::ALLOCS.load(Ordering::Relaxed) - a1;
            if rep > 0 {
                REPEAT.fetch_add(rep, Ordering::Relaxed);
            }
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
         same configurations again {a2}, new configurations {a3} (max {mx3}/pass); \
         immediate repeats of an identical pose {}",
        cf.len(),
        REPEAT.load(Ordering::Relaxed)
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

/// Contacts with their parameters at qpos0 (`solmix` 0 average / 1 series, `fricmix`
/// 0 max / 1 geometric / 2 min, which forma-dyn does not carry).
pub fn mix(path: &str, solmix: u8, fricmix: u8) {
    use forma_collide::params::{FricMix, SolMix};
    let m = load(path);
    let opts = CollideOptions {
        solmix: if solmix == 1 { SolMix::Series } else { SolMix::Average },
        fricmix: match fricmix {
            1 => FricMix::Geometric,
            2 => FricMix::Min,
            _ => FricMix::Max,
        },
        ..CollideOptions::default()
    };
    let mut c = Collider::new(&m, opts).expect("collider");
    let mut d = Data::new(&m);
    smooth::kinematics(&m, &mut d);
    c.update(&d);
    let mut out = Vec::new();
    c.collide(&mut out).expect("collide");
    for k in &out {
        let mut s = format!("{} {} {}", k.geom[0], k.geom[1], k.dim);
        for x in k.friction.iter().chain(k.solref.iter()).chain(k.solreffriction.iter()).chain(k.solimp.iter()) {
            s += &format!(" {x:e}");
        }
        s += &format!(" {:e} {} {:e}", k.includemargin, u8::from(k.exclude), k.dist);
        println!("{s}");
    }
}

/// Ray casts: for every pose record (shape 1 only) and the ray on the same line of RAYS
/// (`ox oy oz dx dy dz`), print `t nx ny nz` or `none`.
pub fn rays(poses: &str, rays: &str) {
    let p = std::fs::read_to_string(poses).expect("poses");
    let r = std::fs::read_to_string(rays).expect("rays");
    for (pl, rl) in p.lines().zip(r.lines()) {
        let Some((a, _, _)) = crate::parse_line(pl) else { continue };
        let v: Vec<f64> = rl.split_whitespace().map(|x| x.parse().expect("num")).collect();
        let s = crate::our_shape(&a);
        match forma_collide::query::ray_shape(&s, &a.pos, &a.mat, &[v[0], v[1], v[2]], &[v[3], v[4], v[5]], 1e9) {
            Some((t, n)) => println!("{t:e} {:e} {:e} {:e}", n[0], n[1], n[2]),
            None => println!("none"),
        }
    }
}

/// Mesh reader outcomes for every file given: `file: OK n vertices bbox` or `file: ERR msg`.
pub fn loaders(files: &[String]) {
    for f in files {
        match forma_collide::mesh::read_vertices(std::path::Path::new(f)) {
            Ok(v) => {
                let mut lo = [f64::INFINITY; 3];
                let mut hi = [f64::NEG_INFINITY; 3];
                for p in &v {
                    for k in 0..3 {
                        lo[k] = lo[k].min(p[k]);
                        hi[k] = hi[k].max(p[k]);
                    }
                }
                let hull = forma_collide::mesh::ConvexHull::new(&v).map(|h| h.verts.len());
                println!("{f}: OK {} vertices, bbox {lo:?}..{hi:?}, hull {hull:?}", v.len());
            }
            Err(e) => println!("{f}: ERR {e}"),
        }
    }
}
