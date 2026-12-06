//! Red-team verification harness for forma-collide. Not part of the engine; shares no code with
//! the track's harness (`crates/forma-collide/examples/collide`).
//!
//! ```text
//! collide-verify pairs MODEL.xml FILTERPARENT(0|1)      candidate pairs, one "g1 g2 explicit" per line
//! collide-verify narrow POSES.txt                      ours (collision pass + convex query) per pose
//! collide-verify referee POSES.txt TOL MAXEVALS        certified signed-distance interval per pose
//! collide-verify fuzz N SEED                           convex certificate vs referee on N random pairs
//! collide-verify alloc MODEL.xml NCONF SEED            allocations per collide() after warm-up
//! collide-verify toi                                   tunnelling tests of time_of_impact
//! collide-verify dump MODEL.xml NCONF SEED             contact bytes hash (determinism)
//! ```
#![allow(clippy::needless_range_loop)]

mod referee;

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

use forma_collide::collider::{narrow_shapes, MAX_CONTACT_PAIR};
use forma_collide::convex::{query, ConvexOptions, Placed};
use forma_collide::mesh::ConvexHull;
use forma_collide::{CollideOptions, PreContact, Shape};
use referee::{signed_distance, Sh, M3, V3};

// ------------------------------------------------------------------ counting allocator
struct Counting;
static ALLOCS: AtomicUsize = AtomicUsize::new(0);
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        ALLOCS.fetch_add(1, Ordering::Relaxed);
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        unsafe { System.dealloc(p, l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        ALLOCS.fetch_add(1, Ordering::Relaxed);
        unsafe { System.realloc(p, l, n) }
    }
}
#[global_allocator]
static GLOBAL: Counting = Counting;

// ------------------------------------------------------------------ rng (splitmix64)
pub struct Rng(u64);
impl Rng {
    pub fn new(s: u64) -> Rng {
        Rng(s ^ 0x5851_F42D_4C95_7F2D)
    }
    pub fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    pub fn u(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn r(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.u()
    }
    pub fn logu(&mut self, a: f64, b: f64) -> f64 {
        (a.ln() + (b.ln() - a.ln()) * self.u()).exp()
    }
    pub fn gauss(&mut self) -> f64 {
        let u1 = self.u().max(1e-300);
        let u2 = self.u();
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    }
    pub fn unit(&mut self) -> V3 {
        loop {
            let v = [self.gauss(), self.gauss(), self.gauss()];
            let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            if l > 1e-6 {
                return [v[0] / l, v[1] / l, v[2] / l];
            }
        }
    }
    pub fn rot(&mut self) -> M3 {
        let q = loop {
            let q = [self.gauss(), self.gauss(), self.gauss(), self.gauss()];
            let l = q.iter().map(|x| x * x).sum::<f64>().sqrt();
            if l > 1e-6 {
                break [q[0] / l, q[1] / l, q[2] / l, q[3] / l];
            }
        };
        quat2mat(&q)
    }
}

pub fn quat2mat(q: &[f64; 4]) -> M3 {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    [
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y - w * z),
        2.0 * (x * z + w * y),
        2.0 * (x * y + w * z),
        1.0 - 2.0 * (x * x + z * z),
        2.0 * (y * z - w * x),
        2.0 * (x * z - w * y),
        2.0 * (y * z + w * x),
        1.0 - 2.0 * (x * x + y * y),
    ]
}

// ------------------------------------------------------------------ pose records
/// One shape of a pose record: MuJoCo type code, size, position, rotation, mesh points.
#[derive(Clone, Debug)]
pub struct Geo {
    pub t: usize,
    pub size: V3,
    pub pos: V3,
    pub mat: M3,
    pub pts: Vec<V3>,
}

pub fn parse_line(line: &str) -> Option<(Geo, Geo, f64)> {
    let v: Vec<f64> = line.split_whitespace().map(|x| x.parse().expect("number")).collect();
    if v.is_empty() {
        return None;
    }
    let mut k = 0;
    let mut take = |n: usize| {
        let s = v[k..k + n].to_vec();
        k += n;
        s
    };
    let mut geo = || {
        let t = take(1)[0] as usize;
        let size: V3 = take(3).try_into().expect("3");
        let pos: V3 = take(3).try_into().expect("3");
        let mat: M3 = take(9).try_into().expect("9");
        let np = take(1)[0] as usize;
        let flat = take(3 * np);
        let pts = (0..np).map(|i| [flat[3 * i], flat[3 * i + 1], flat[3 * i + 2]]).collect();
        Geo {
            t,
            size,
            pos,
            mat,
            pts,
        }
    };
    let a = geo();
    let b = geo();
    let margin = take(1)[0];
    Some((a, b, margin))
}

pub fn fmt_geo(g: &Geo) -> String {
    let mut s = format!("{}", g.t);
    for x in g.size.iter().chain(g.pos.iter()).chain(g.mat.iter()) {
        s += &format!(" {x:e}");
    }
    s += &format!(" {}", g.pts.len());
    for p in &g.pts {
        s += &format!(" {:e} {:e} {:e}", p[0], p[1], p[2]);
    }
    s
}

pub fn our_shape(g: &Geo) -> Shape {
    match g.t {
        0 => Shape::Plane,
        2 => Shape::Sphere { radius: g.size[0] },
        3 => Shape::Capsule {
            radius: g.size[0],
            half_length: g.size[1],
        },
        4 => Shape::Ellipsoid { radii: g.size },
        5 => Shape::Cylinder {
            radius: g.size[0],
            half_length: g.size[1],
        },
        6 => Shape::Box { half: g.size },
        7 => Shape::Convex(Arc::new(ConvexHull::new(&g.pts).expect("hull"))),
        t => panic!("type {t}"),
    }
}

pub fn ref_shape(g: &Geo) -> Sh {
    match g.t {
        2 => Sh::Sphere(g.size[0]),
        3 => Sh::Capsule(g.size[0], g.size[1]),
        4 => Sh::Ellipsoid(g.size),
        5 => Sh::Cylinder(g.size[0], g.size[1]),
        6 => Sh::Box(g.size),
        7 => Sh::Points(g.pts.clone()),
        t => panic!("referee type {t}"),
    }
}

fn read_lines(path: &str) -> Vec<String> {
    std::fs::read_to_string(path)
        .unwrap_or_else(|e| panic!("{path}: {e}"))
        .lines()
        .map(str::to_string)
        .collect()
}

/// Ours on every pose: collision-pass contacts (narrow_shapes at the record's margin) and, for
/// non-plane pairs, the convex query (dist, normal, err).
fn narrow(path: &str) {
    // MJ_BOX=1: MuJoCo's box–box face preference (the reference's behaviour; off by default
    // since the builder's re-work)
    // MANIFOLD=ref: MuJoCo's manifolds (CollideOptions::reference()); default is the crate's
    let base = if std::env::var("MANIFOLD").is_ok_and(|v| v == "ref") {
        CollideOptions::reference()
    } else {
        CollideOptions::default()
    };
    let opts = CollideOptions {
        box_face_override: std::env::var("MJ_BOX").is_ok(),
        ..base
    };
    for line in read_lines(path) {
        let t_start = std::time::Instant::now();
        let Some((a0, b0, margin)) = parse_line(&line) else { continue };
        // the collision table wants type order; the convex query takes either
        let (a, b) = if a0.t > b0.t { (b0, a0) } else { (a0, b0) };
        let (sa, sb) = (our_shape(&a), our_shape(&b));
        let mut con = [PreContact::default(); MAX_CONTACT_PAIR];
        let n = if std::env::var("NARROW_NOPASS").is_ok() {
            0
        } else {
            narrow_shapes(&mut con, margin, &sa, &a.pos, &a.mat, &sb, &b.pos, &b.mat, &opts).expect("narrow")
        };
        let mut s = format!("{n}");
        for c in &con[..n] {
            // the contact frame as the collision pass completes it (normal row normalised)
            let mut f = [0.0; 9];
            f[0..3].copy_from_slice(&c.normal);
            f[3..6].copy_from_slice(&c.tangent);
            forma_collide::math::make_frame(&mut f);
            s += &format!(
                " {:e} {:e} {:e} {:e} {:e} {:e} {:e}",
                c.dist, c.pos[0], c.pos[1], c.pos[2], f[0], f[1], f[2]
            );
        }
        if a.t != 0 && std::env::var("NARROW_NOQ").is_err() {
            let r = query(
                &Placed {
                    shape: &sa,
                    pos: a.pos,
                    mat: a.mat,
                },
                &Placed {
                    shape: &sb,
                    pos: b.pos,
                    mat: b.mat,
                },
                &ConvexOptions::default(),
            );
            s += &format!(
                " Q {:e} {:e} {:e} {:e} {:e}",
                r.dist, r.normal[0], r.normal[1], r.normal[2], r.err
            );
        }
        if std::env::var("NARROW_TIME").is_ok() {
            s += &format!(" T {:e}", t_start.elapsed().as_secs_f64());
        }
        println!("{s}");
    }
}

fn referee_cmd(path: &str, tol: f64, maxe: usize) {
    for line in read_lines(path) {
        let Some((a, b, _)) = parse_line(&line) else { continue };
        let (ra, rb) = (ref_shape(&a), ref_shape(&b));
        let iv = signed_distance(
            &referee::Placed {
                s: &ra,
                p: a.pos,
                m: a.mat,
            },
            &referee::Placed {
                s: &rb,
                p: b.pos,
                m: b.mat,
            },
            tol,
            maxe,
        );
        println!(
            "{:e} {:e} {} {} {:e} {:e} {:e}",
            iv.lo,
            iv.hi,
            u8::from(iv.converged),
            iv.evals,
            iv.n[0],
            iv.n[1],
            iv.n[2]
        );
    }
}

mod fuzz;
mod robots;
mod toi;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let arg = |i: usize| a.get(i).map(String::as_str).unwrap_or("");
    match arg(1) {
        "pairs" => robots::pairs(arg(2), arg(3) == "1"),
        "narrow" => narrow(arg(2)),
        "referee" => referee_cmd(arg(2), arg(3).parse().expect("tol"), arg(4).parse().expect("max")),
        "fuzz" => fuzz::run(
            arg(2).parse().expect("n"),
            arg(3).parse().expect("seed"),
            arg(4),
        ),
        "alloc" => robots::alloc(arg(2), arg(3).parse().expect("n"), arg(4).parse().expect("seed")),
        "dump" => robots::dump(arg(2), arg(3).parse().expect("n"), arg(4).parse().expect("seed")),
        "toi" => toi::run(),
        "toirot" => toi::rotating(),
        "loaders" => robots::loaders(&a[2..]),
        "rays" => robots::rays(arg(2), arg(3)),
        "mix" => robots::mix(arg(2), arg(3).parse().expect("solmix"), arg(4).parse().expect("fricmix")),
        _ => {
            eprintln!("usage: see the module documentation");
            std::process::exit(2);
        }
    }
}
