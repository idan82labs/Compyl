//! Gate harness for forma-collide against MuJoCo oracle files and closed forms (see
//! `bench/world/collide/`).
//!
//! ```text
//! cargo run --release -p forma-collide --example collide -- probe MODEL.xml ORACLE.probe
//! cargo run --release -p forma-collide --example collide -- pairs ORACLE.pairs
//! cargo run --release -p forma-collide --example collide -- closed N SEED
//! cargo run --release -p forma-collide --example collide -- robot MODEL.xml ORACLE.contacts ORACLE.meshes
//! cargo run --release -p forma-collide --example collide -- timing MODEL.xml ORACLE.contacts ORACLE.meshes
//! cargo run --release -p forma-collide --example collide -- scale N SEED
//! cargo run --release -p forma-collide --example collide -- degenerate
//! cargo run --release -p forma-collide --example collide -- ccd
//! ```
//! Each command prints gate lines (measured value, gate, PASS/FAIL) and exits with status 1
//! if any gate fails.

use std::collections::BTreeMap;
use std::sync::Arc;

use forma_collide::collider::{narrow_shapes, MAX_CONTACT_PAIR};
use forma_collide::math::{make_frame, M3, V3};
use forma_collide::mesh::ConvexHull;
use forma_collide::{CollideOptions, Collider, PreContact, Shape};
use forma_dyn::{mjcf, Model};

mod closed;
mod robot;
mod scale;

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
        let mut v = Vec::with_capacity(n);
        for k in 0..n {
            let s = off + 8 * k;
            v.push(f64::from_le_bytes(bytes[s..s + 8].try_into().expect("8 bytes")));
        }
        off += 8 * n;
        out.insert(name.to_string(), v);
    }
    out
}

pub struct Gates {
    pub fails: usize,
}

impl Gates {
    pub fn check(&mut self, what: &str, value: f64, gate: f64, note: &str) {
        let ok = value <= gate;
        if !ok {
            self.fails += 1;
        }
        println!(
            "{:<46} {:>11.3e}  gate {:>8.1e}  {}  {}",
            what,
            value,
            gate,
            if ok { "PASS" } else { "FAIL" },
            note
        );
    }
    pub fn info(&self, what: &str, value: f64, note: &str) {
        println!("{:<46} {:>11.3e}  {:>14}  {}", what, value, "(info)", note);
    }
}

pub fn load(path: &str) -> Model {
    match mjcf::load_file(path) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("load failed: {e}");
            std::process::exit(2);
        }
    }
}

pub fn v3(a: &[f64], i: usize) -> V3 {
    [a[3 * i], a[3 * i + 1], a[3 * i + 2]]
}
pub fn m3(a: &[f64], i: usize) -> M3 {
    let mut m = [0.0; 9];
    m.copy_from_slice(&a[9 * i..9 * i + 9]);
    m
}
pub fn maxd(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).fold(0.0, |m, (x, y)| m.max((x - y).abs()))
}

pub const DSBL_FILTERPARENT: u32 = 1024;
pub const DSBL_MULTICCD: u32 = 524288;

pub fn opts_from_flags(flags: f64) -> CollideOptions {
    let f = flags as u32;
    CollideOptions {
        filterparent: f & DSBL_FILTERPARENT == 0,
        multiccd: f & DSBL_MULTICCD == 0,
        ..CollideOptions::default()
    }
}

// ----------------------------------------------------------------------------------- probe

fn probe(xml: &str, oracle: &str) -> usize {
    let f = read_dyno(oracle);
    let m = load(xml);
    let opts = opts_from_flags(f["disableflags"][0]);
    let c = match Collider::new(&m, opts) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("collider: {e}");
            return 1;
        }
    };
    let mut ours: Vec<(usize, usize, usize)> = c
        .candidate_pairs_all()
        .into_iter()
        .map(|p| (p.geom1, p.geom2, usize::from(p.pair.is_some())))
        .collect();
    ours.sort_unstable();
    ours.dedup();
    let p = &f["pairs"];
    let theirs: Vec<(usize, usize, usize)> =
        (0..p.len() / 3).map(|i| (p[3 * i] as usize, p[3 * i + 1] as usize, p[3 * i + 2] as usize)).collect();
    let mut g = Gates { fails: 0 };
    let missing: Vec<_> = theirs.iter().filter(|x| !ours.contains(x)).collect();
    let extra: Vec<_> = ours.iter().filter(|x| !theirs.contains(x)).collect();
    let name = std::path::Path::new(xml).file_name().and_then(|s| s.to_str()).unwrap_or(xml);
    g.check(
        &format!("candidate pairs {name} ({} ref, {} ours)", theirs.len(), ours.len()),
        (missing.len() + extra.len()) as f64,
        0.0,
        "set difference",
    );
    if f["contactfull"][0] != 0.0 {
        println!("  WARNING: oracle reported contact buffer overflow");
    }
    for x in missing.iter().take(10) {
        println!("  missing (g1, g2, explicit) = {x:?}");
    }
    for x in extra.iter().take(10) {
        println!("  extra   (g1, g2, explicit) = {x:?}");
    }
    g.fails
}

// ----------------------------------------------------------------------------------- pairs

pub fn type_name(t: usize) -> &'static str {
    match t {
        0 => "plane",
        2 => "sphere",
        3 => "capsule",
        4 => "ellipsoid",
        5 => "cylinder",
        6 => "box",
        7 => "mesh",
        _ => "?",
    }
}

pub fn shape_of(t: usize, size: &[f64], hull: Option<Arc<ConvexHull>>) -> Shape {
    match t {
        0 => Shape::Plane,
        2 => Shape::Sphere { radius: size[0] },
        3 => Shape::Capsule { radius: size[0], half_length: size[1] },
        4 => Shape::Ellipsoid { radii: [size[0], size[1], size[2]] },
        5 => Shape::Cylinder { radius: size[0], half_length: size[1] },
        6 => Shape::Box { half: [size[0], size[1], size[2]] },
        _ => Shape::Convex(hull.expect("mesh hull")),
    }
}

/// The reference's analytic or transcribed manifold colliders (count and order identical).
pub fn transcribed(t1: usize, t2: usize) -> bool {
    matches!(
        (t1, t2),
        (0, 2) | (0, 3) | (0, 4) | (0, 5) | (0, 6) | (2, 2) | (2, 3) | (2, 5) | (2, 6) | (3, 3) | (3, 6) | (6, 6)
    )
}

pub struct PairOut {
    pub con: Vec<PreContact>,
    pub frames: Vec<[f64; 9]>,
}

pub fn run_pair(s1: &Shape, p1: &V3, m1: &M3, s2: &Shape, p2: &V3, m2: &M3, margin: f64) -> PairOut {
    let mut con = vec![PreContact::default(); MAX_CONTACT_PAIR];
    let opts = CollideOptions::default();
    let n = narrow_shapes(&mut con, margin, s1, p1, m1, s2, p2, m2, &opts).expect("narrow");
    con.truncate(n);
    let frames = con
        .iter()
        .map(|c| {
            let mut f = [0.0; 9];
            f[0..3].copy_from_slice(&c.normal);
            f[3..6].copy_from_slice(&c.tangent);
            make_frame(&mut f);
            f
        })
        .collect();
    PairOut { con, frames }
}

fn pairs(path: &str) -> usize {
    let f = read_dyno(path);
    let (t1, t2, n) = (f["meta"][0] as usize, f["meta"][1] as usize, f["meta"][2] as usize);
    let label = format!("{}-{}", type_name(t1), type_name(t2));
    // meshes
    let mut hulls: BTreeMap<(usize, usize), Arc<ConvexHull>> = BTreeMap::new();
    let mi = &f["mesh_index"];
    let mv = &f["mesh_verts"];
    let mut off = 0;
    for k in 0..mi.len() / 3 {
        let (it, side, nv) = (mi[3 * k] as usize, mi[3 * k + 1] as usize, mi[3 * k + 2] as usize);
        let pts: Vec<V3> = (0..nv).map(|j| v3(&mv[3 * off..], j)).collect();
        off += nv;
        hulls.insert((it, side), Arc::new(ConvexHull::new(&pts).expect("hull")));
    }
    let ncon = &f["ncon"];
    let mut cbase = 0usize;
    let cgeo = &f["con_pos"];
    let cfr = &f["con_frame"];
    let cd = &f["con_dist"];
    let mut count_miss = Vec::new();
    let (mut epos, mut efr, mut edist) = (0.0f64, 0.0f64, 0.0f64);
    let (mut deep_d, mut deep_n) = (0.0f64, 0.0f64);
    let mut worst_i = 0;
    let mut nref = 0;
    let mut nours = 0;
    for i in 0..n {
        let s1 = shape_of(t1, &f["size1"][3 * i..3 * i + 3], hulls.get(&(i, 0)).cloned());
        let s2 = shape_of(t2, &f["size2"][3 * i..3 * i + 3], hulls.get(&(i, 1)).cloned());
        let out = run_pair(&s1, &v3(&f["xpos1"], i), &m3(&f["xmat1"], i), &s2, &v3(&f["xpos2"], i), &m3(&f["xmat2"], i), 0.0);
        let nr = ncon[i] as usize;
        nref += nr;
        nours += out.con.len();
        if transcribed(t1, t2) {
            if nr != out.con.len() {
                count_miss.push((i, nr, out.con.len()));
            } else {
                for k in 0..nr {
                    let j = cbase + k;
                    let ep = maxd(&out.con[k].pos, &cgeo[3 * j..3 * j + 3]);
                    let ef = maxd(&out.frames[k], &cfr[9 * j..9 * j + 9]);
                    let ed = (out.con[k].dist - cd[j]).abs();
                    if ep.max(ef).max(ed) > epos.max(efr).max(edist) {
                        worst_i = i;
                    }
                    epos = epos.max(ep);
                    efr = efr.max(ef);
                    edist = edist.max(ed);
                }
            }
        } else if nr > 0 && !out.con.is_empty() {
            // deepest point and normal
            let rd = (0..nr).map(|k| cd[cbase + k]).fold(f64::INFINITY, f64::min);
            let od = out.con.iter().map(|c| c.dist).fold(f64::INFINITY, f64::min);
            deep_d = deep_d.max((rd - od).abs());
            let rn = &cfr[9 * cbase..9 * cbase + 3];
            deep_n = deep_n.max(maxd(&out.con[0].normal, rn));
        } else if nr != out.con.len().min(nr.max(out.con.len())) || (nr > 0) != !out.con.is_empty() {
            count_miss.push((i, nr, out.con.len()));
        }
        cbase += nr;
    }
    let mut g = Gates { fails: 0 };
    println!("{label}: {n} poses, {nref} reference contacts, {nours} ours");
    if transcribed(t1, t2) {
        g.check(&format!("{label} count mismatches"), count_miss.len() as f64, 0.0, "poses");
        g.check(&format!("{label} position"), epos, 1e-9, &format!("m (worst pose {worst_i})"));
        g.check(&format!("{label} frame"), efr, 1e-9, "");
        g.check(&format!("{label} distance"), edist, 1e-9, "m");
    } else {
        g.info(&format!("{label} contact/no-contact mismatches"), count_miss.len() as f64, "poses");
        g.info(&format!("{label} deepest distance vs reference"), deep_d, "m");
        g.info(&format!("{label} first normal vs reference"), deep_n, "");
    }
    for (i, a, b) in count_miss.iter().take(8) {
        println!("  pose {i}: reference {a} contacts, ours {b}");
    }
    g.fails
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).map(String::as_str).unwrap_or("");
    let fails = match cmd {
        "probe" => probe(&args[2], &args[3]),
        "pairs" => pairs(&args[2]),
        "closed" => closed::run(args[2].parse().expect("N"), args[3].parse().expect("SEED")),
        "robot" => robot::run(&args[2], &args[3], &args[4]),
        "timing" => robot::timing(&args[2], &args[3], &args[4]),
        "scale" => scale::run(args[2].parse().expect("N"), args[3].parse().expect("SEED")),
        _ => {
            eprintln!("usage: see the module documentation");
            2
        }
    };
    std::process::exit(if fails > 0 { 1 } else { 0 });
}
