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

#![expect(
    clippy::needless_range_loop,
    reason = "gate code indexes oracle arrays and coordinates explicitly"
)]

use std::collections::BTreeMap;
use std::sync::Arc;

use forma_collide::collider::{narrow_shapes, MAX_CONTACT_PAIR};
use forma_collide::math::{make_frame, M3, V3};
use forma_collide::mesh::ConvexHull;
use forma_collide::{CollideOptions, Collider, PreContact, Shape};
use forma_dyn::{mjcf, Model};

mod ccd;
mod certfuzz;
mod closed;
mod coherence;
mod decomp;
mod hfield;
mod robot;
mod scale;
mod sdf;
mod trimesh;
mod wrench;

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
            v.push(f64::from_le_bytes(
                bytes[s..s + 8].try_into().expect("8 bytes"),
            ));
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

/// Options for comparisons with MuJoCo. The collision flags (`filterparent`, `multiccd`,
/// `contact`, `constraint`, `solmix`, `fricmix`) come from the model itself; `flags` (MuJoCo's
/// `opt.disableflags` for the same model) is only checked against them ([`model_flags_match`]).
/// MuJoCo's box–box face preference is switched on so the transcribed colliders can be compared
/// bit for bit (the default reports the exact depth).
pub fn opts_from_flags(_flags: f64) -> CollideOptions {
    let mut convex = forma_collide::convex::ConvexOptions::default();
    if let Ok(t) = std::env::var("COLLIDE_TOL") {
        convex.tol = t.parse().expect("COLLIDE_TOL");
    }
    // MuJoCo's manifolds unless COLLIDE_MANIFOLD selects another mode (timing)
    let manifold = match std::env::var("COLLIDE_MANIFOLD").as_deref() {
        Ok("auto") => forma_collide::patch::ManifoldMode::Auto,
        Ok("patch") => forma_collide::patch::ManifoldMode::Patch,
        _ => forma_collide::patch::ManifoldMode::Reference,
    };
    CollideOptions {
        convex,
        box_face_override: true,
        manifold,
        ..CollideOptions::default()
    }
}

/// Whether the loaded model carries the collision flags MuJoCo compiled for it.
pub fn model_flags_match(m: &Model, flags: f64) -> bool {
    let f = flags as u32;
    let d = &m.opt.disable;
    (f & 1 != 0) == d.constraint
        && (f & 16 != 0) == d.contact
        && (f & DSBL_FILTERPARENT != 0) == d.filterparent
        && (f & DSBL_MULTICCD != 0) == d.multiccd
}

// ----------------------------------------------------------------------------------- probe

fn probe(xml: &str, oracle: &str) -> usize {
    let f = read_dyno(oracle);
    let m = load(xml);
    let opts = opts_from_flags(f["disableflags"][0]);
    if !model_flags_match(&m, f["disableflags"][0]) {
        println!(
            "probe {xml}: FAIL the model's collision flags differ from MuJoCo's ({})",
            f["disableflags"][0]
        );
        return 1;
    }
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
    let theirs: Vec<(usize, usize, usize)> = (0..p.len() / 3)
        .map(|i| {
            (
                p[3 * i] as usize,
                p[3 * i + 1] as usize,
                p[3 * i + 2] as usize,
            )
        })
        .collect();
    let mut g = Gates { fails: 0 };
    let missing: Vec<_> = theirs.iter().filter(|x| !ours.contains(x)).collect();
    let extra: Vec<_> = ours.iter().filter(|x| !theirs.contains(x)).collect();
    let name = std::path::Path::new(xml)
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or(xml);
    g.check(
        &format!(
            "candidate pairs {name} ({} ref, {} ours)",
            theirs.len(),
            ours.len()
        ),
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
        3 => Shape::Capsule {
            radius: size[0],
            half_length: size[1],
        },
        4 => Shape::Ellipsoid {
            radii: [size[0], size[1], size[2]],
        },
        5 => Shape::Cylinder {
            radius: size[0],
            half_length: size[1],
        },
        6 => Shape::Box {
            half: [size[0], size[1], size[2]],
        },
        _ => Shape::Convex(hull.expect("mesh hull")),
    }
}

/// The reference's analytic or transcribed manifold colliders (count and order identical).
pub fn transcribed(t1: usize, t2: usize) -> bool {
    matches!(
        (t1, t2),
        (0, 2)
            | (0, 3)
            | (0, 4)
            | (0, 5)
            | (0, 6)
            | (2, 2)
            | (2, 3)
            | (2, 5)
            | (2, 6)
            | (3, 3)
            | (3, 6)
            | (6, 6)
    )
}

/// Separation along `n` (from shape 1 to shape 2) from support functions alone:
/// `min_b n·b − max_a n·a`, a lower bound on the signed distance for any unit `n`.
pub fn separation(s1: &Shape, p1: &V3, m1: &M3, s2: &Shape, p2: &V3, m2: &M3, n: &V3) -> f64 {
    use forma_collide::math::{add, dot, mul_mtv, mul_mv, scl};
    let h = |s: &Shape, p: &V3, m: &M3, d: &V3| -> f64 {
        let (lp, _) = forma_collide::shape::support_local(s, &mul_mtv(m, d), 0);
        let lp = match s {
            // exhaustive search over hull vertices (independent of the hill climb)
            Shape::Convex(h) => *h
                .verts
                .iter()
                .max_by(|a, b| dot(a, &mul_mtv(m, d)).total_cmp(&dot(b, &mul_mtv(m, d))))
                .unwrap_or(&lp),
            _ => lp,
        };
        dot(&add(&mul_mv(m, &lp), p), d)
    };
    -h(s1, p1, m1, n) - h(s2, p2, m2, &scl(n, -1.0))
}

pub struct PairOut {
    pub con: Vec<PreContact>,
    pub frames: Vec<[f64; 9]>,
}

pub fn run_pair(
    s1: &Shape,
    p1: &V3,
    m1: &M3,
    s2: &Shape,
    p2: &V3,
    m2: &M3,
    margin: f64,
) -> PairOut {
    run_pair_opts(s1, p1, m1, s2, p2, m2, margin, &CollideOptions::reference())
}

#[expect(
    clippy::too_many_arguments,
    reason = "two placed shapes, a margin and options"
)]
pub fn run_pair_opts(
    s1: &Shape,
    p1: &V3,
    m1: &M3,
    s2: &Shape,
    p2: &V3,
    m2: &M3,
    margin: f64,
    opts: &CollideOptions,
) -> PairOut {
    let mut con = vec![PreContact::default(); MAX_CONTACT_PAIR];
    let n = narrow_shapes(&mut con, margin, s1, p1, m1, s2, p2, m2, opts).expect("narrow");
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
    let (t1, t2, n) = (
        f["meta"][0] as usize,
        f["meta"][1] as usize,
        f["meta"][2] as usize,
    );
    let label = format!("{}-{}", type_name(t1), type_name(t2));
    // meshes
    let mut hulls: BTreeMap<(usize, usize), Arc<ConvexHull>> = BTreeMap::new();
    let mi = &f["mesh_index"];
    let mv = &f["mesh_verts"];
    let mut off = 0;
    for k in 0..mi.len() / 3 {
        let (it, side, nv) = (
            mi[3 * k] as usize,
            mi[3 * k + 1] as usize,
            mi[3 * k + 2] as usize,
        );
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
    // exact referee for sphere-X: signed distance of the centre to shape 2, minus the radius
    let (mut ex_ours, mut ex_ref, mut ex_n) = (0.0f64, 0.0f64, 0usize);
    // engine-independent high-precision referee (bench/world/collide/oracle.py referee)
    let referee = std::fs::read(format!("{path}.ref"))
        .ok()
        .map(|_| read_dyno(&format!("{path}.ref"))["sd"].clone());
    let (mut rf_ours, mut rf_ref, mut rf_n) = (0.0f64, 0.0f64, 0usize);
    let (mut rf_below, mut rf_above, mut rf_cert) = (0.0f64, 0.0f64, 0.0f64);
    let mut rf_width = 0.0f64;
    let (mut rf_worse, mut rf_tested) = (0usize, 0usize);
    let (mut rf_ref_out, mut rf_manifold) = (0usize, 0usize);
    let (mut gd_n, mut gd_out, mut gd_err, mut gd_diff) = (0usize, 0usize, 0.0f64, 0.0f64);
    let mut rf_worst = 0;
    let mut nref = 0;
    let mut nours = 0;
    let (mut box_exact_diff, mut box_exact_dev) = (0usize, 0.0f64);
    let trace = std::env::var("COLLIDE_TRACE").is_ok();
    for i in 0..n {
        if trace {
            eprintln!("pose {i}");
        }
        let s1 = shape_of(
            t1,
            &f["size1"][3 * i..3 * i + 3],
            hulls.get(&(i, 0)).cloned(),
        );
        let s2 = shape_of(
            t2,
            &f["size2"][3 * i..3 * i + 3],
            hulls.get(&(i, 1)).cloned(),
        );
        // bit-identity with MuJoCo: its box–box face preference on (the default is exact depth)
        let mj_opts = CollideOptions {
            box_face_override: true,
            ..CollideOptions::reference()
        };
        let out = run_pair_opts(
            &s1,
            &v3(&f["xpos1"], i),
            &m3(&f["xmat1"], i),
            &s2,
            &v3(&f["xpos2"], i),
            &m3(&f["xmat2"], i),
            0.0,
            &mj_opts,
        );
        if t1 == 6 && t2 == 6 {
            let ex = run_pair(
                &s1,
                &v3(&f["xpos1"], i),
                &m3(&f["xmat1"], i),
                &s2,
                &v3(&f["xpos2"], i),
                &m3(&f["xmat2"], i),
                0.0,
            );
            let dmin = |c: &[PreContact]| c.iter().map(|x| x.dist).fold(f64::INFINITY, f64::min);
            if ex.con.len() != out.con.len() || (dmin(&ex.con) - dmin(&out.con)).abs() > 0.0 {
                box_exact_diff += 1;
                box_exact_dev = box_exact_dev.max((dmin(&ex.con) - dmin(&out.con)).abs());
            }
        }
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
        }
        if t1 == 2 && nr > 0 && !out.con.is_empty() {
            let c = v3(&f["xpos1"], i);
            let (p2, m2) = (v3(&f["xpos2"], i), m3(&f["xmat2"], i));
            let q = forma_collide::math::mul_mtv(&m2, &forma_collide::math::sub(&c, &p2));
            let exact = forma_collide::shape::point_distance(&s2, &q) - f["size1"][3 * i];
            ex_ours = ex_ours.max((out.con[0].dist - exact).abs());
            ex_ref = ex_ref.max((cd[cbase] - exact).abs());
            ex_n += 1;
        }
        if !transcribed(t1, t2) && t1 != 0 && nr > 0 {
            let (p1, mm1, p2, mm2) = (
                v3(&f["xpos1"], i),
                m3(&f["xmat1"], i),
                v3(&f["xpos2"], i),
                m3(&f["xmat2"], i),
            );
            let q = forma_collide::convex::query(
                &forma_collide::convex::Placed {
                    shape: &s1,
                    pos: p1,
                    mat: mm1,
                },
                &forma_collide::convex::Placed {
                    shape: &s2,
                    pos: p2,
                    mat: mm2,
                },
                &Default::default(),
            );
            // two-sided certificate: the separation along our own normal, from support
            // functions alone, is a lower bound on the true signed distance; our EPA polytope
            // (or GJK's |v|) gives the upper bound we report
            let lb = separation(&s1, &p1, &mm1, &s2, &p2, &mm2, &q.normal);
            let ours = q.dist;
            rf_width = rf_width.max(ours - lb);
            // per pose: the reference's error is at least its distance to [lb, ours]; ours is
            // at most the interval width
            let r = (0..nr).map(|k| cd[cbase + k]).fold(f64::INFINITY, f64::min);
            let ref_err_lb = (lb - r).max(r - ours).max(0.0);
            if ours - lb > ref_err_lb.max(1e-9) {
                rf_worse += 1;
            }
            rf_tested += 1;
            if ref_err_lb > 1e-6 {
                rf_ref_out += 1;
            }
            // MuJoCo's own solver distance (mj_geomDistance), when the oracle recorded it
            if let Some(gd) = f.get("geomdist") {
                let x = gd[i];
                if x.is_finite() {
                    let e = (lb - x).max(x - ours).max(0.0);
                    gd_n += 1;
                    gd_err = gd_err.max(e);
                    gd_diff = gd_diff.max((x - ours).abs());
                    if e > 1e-6 {
                        gd_out += 1;
                    }
                }
            }
            let od = out.con.iter().map(|c| c.dist).fold(f64::INFINITY, f64::min);
            if (od - r).abs() > 1e-6 && ref_err_lb <= 1e-6 {
                rf_manifold += 1;
            }
        }
        if let Some(sd) = &referee {
            if nr > 0 && sd[i].is_finite() {
                let (ours, oerr) = if t1 == 0 {
                    (
                        out.con.iter().map(|c| c.dist).fold(f64::INFINITY, f64::min),
                        0.0,
                    )
                } else {
                    let q = forma_collide::convex::query(
                        &forma_collide::convex::Placed {
                            shape: &s1,
                            pos: v3(&f["xpos1"], i),
                            mat: m3(&f["xmat1"], i),
                        },
                        &forma_collide::convex::Placed {
                            shape: &s2,
                            pos: v3(&f["xpos2"], i),
                            mat: m3(&f["xmat2"], i),
                        },
                        &Default::default(),
                    );
                    (q.dist, q.err)
                };
                // the referee is a certified lower bound: ours below it by more than our own
                // certificate means ours is wrong; above it means the referee did not converge
                rf_below = rf_below.min(ours + oerr - sd[i]);
                rf_above = rf_above.max(ours - sd[i]);
                rf_cert = rf_cert.max(oerr);
                let theirs = (0..nr).map(|k| cd[cbase + k]).fold(f64::INFINITY, f64::min);
                if (ours - sd[i]).abs() > rf_ours {
                    rf_worst = i;
                }
                rf_ours = rf_ours.max((ours - sd[i]).abs());
                rf_ref = rf_ref.max((theirs - sd[i]).abs());
                rf_n += 1;
            }
        }
        if transcribed(t1, t2) {
        } else if nr > 0 && !out.con.is_empty() {
            // deepest point and normal
            let rd = (0..nr).map(|k| cd[cbase + k]).fold(f64::INFINITY, f64::min);
            let od = out.con.iter().map(|c| c.dist).fold(f64::INFINITY, f64::min);
            if (rd - od).abs() > deep_d {
                worst_i = i;
            }
            deep_d = deep_d.max((rd - od).abs());
            let rn = &cfr[9 * cbase..9 * cbase + 3];
            deep_n = deep_n.max(maxd(&out.con[0].normal, rn));
        } else if nr != out.con.len().min(nr.max(out.con.len())) || (nr > 0) != !out.con.is_empty()
        {
            count_miss.push((i, nr, out.con.len()));
        }
        cbase += nr;
    }
    let mut g = Gates { fails: 0 };
    println!("{label}: {n} poses, {nref} reference contacts, {nours} ours");
    if transcribed(t1, t2) {
        g.check(
            &format!("{label} count mismatches"),
            count_miss.len() as f64,
            0.0,
            "poses",
        );
        g.check(
            &format!("{label} position"),
            epos,
            1e-9,
            &format!("m (worst pose {worst_i})"),
        );
        g.check(&format!("{label} frame"), efr, 1e-9, "");
        g.check(&format!("{label} distance"), edist, 1e-9, "m");
        if t1 == 6 && t2 == 6 {
            g.info(
                &format!("{label} poses where the default (exact axis) differs from MuJoCo's face preference"),
                box_exact_diff as f64,
                &format!("poses; largest deepest-distance change {box_exact_dev:.2e} m (compared above with the preference on)"),
            );
        }
    } else {
        g.info(
            &format!("{label} contact/no-contact mismatches"),
            count_miss.len() as f64,
            "poses",
        );
        g.info(
            &format!("{label} deepest distance vs reference"),
            deep_d,
            &format!("m (worst pose {worst_i})"),
        );
        g.info(&format!("{label} first normal vs reference"), deep_n, "");
    }
    if rf_n > 0 {
        g.info(
            &format!("{label} |ours - referee| ({rf_n} poses)"),
            rf_ours,
            &format!("m (worst pose {rf_worst})"),
        );
        g.info(&format!("{label} |reference - referee|"), rf_ref, "m");
        g.info(
            &format!("{label} min(ours + certificate - referee)"),
            rf_below,
            "m (< 0: ours violates the bound)",
        );
        g.info(
            &format!("{label} max(ours - referee)"),
            rf_above,
            "m (> 0: referee or ours not converged)",
        );
        g.info(
            &format!("{label} our largest certified error"),
            rf_cert,
            "m",
        );

        g.info(
            &format!("{label} referee: ours - reference worst gaps"),
            rf_ours - rf_ref,
            "m",
        );
    }
    if rf_tested > 0 {
        g.info(
            &format!("{label} two-sided certificate width"),
            rf_width,
            "m: ours - separation along our normal",
        );
        g.info(
            &format!("{label} poses with reference > 1e-6 outside our interval"),
            rf_ref_out as f64,
            "reference beyond its own tolerance",
        );
        g.info(
            &format!("{label} poses with deepest points differing > 1e-6 otherwise"),
            rf_manifold as f64,
            "manifold point choice",
        );
        if gd_n > 0 {
            g.info(
                &format!("{label} |ours - mj_geomDistance| max ({gd_n} poses)"),
                gd_diff,
                "m",
            );
            g.info(
                &format!("{label} mj_geomDistance outside our interval, max"),
                gd_err,
                "m",
            );
            g.info(
                &format!("{label} poses with mj_geomDistance > 1e-6 outside"),
                gd_out as f64,
                "reference beyond its tolerance",
            );
        }
        g.check(
            &format!("{label} poses where ours is less accurate ({rf_tested})"),
            rf_worse as f64,
            0.0,
            "certified error > max(1e-9, reference's certified error)",
        );
    }
    if ex_n > 0 {
        g.info(
            &format!("{label} |ours - exact| ({ex_n} contacts)"),
            ex_ours,
            "m, exact point distance",
        );
        g.info(&format!("{label} |reference - exact|"), ex_ref, "m");
    }
    for (i, a, b) in count_miss.iter().take(8) {
        println!("  pose {i}: reference {a} contacts, ours {b}");
    }
    g.fails
}

/// Numbers of a flat JSON key (`"key": [a, b, ...]`), enough for the bench case files.
pub fn json_array(text: &str, key: &str) -> Vec<f64> {
    let k = format!("\"{key}\"");
    let i = text.find(&k).unwrap_or_else(|| panic!("key {key}"));
    let a = text[i..].find('[').expect("[") + i + 1;
    let b = text[a..].find(']').expect("]") + a;
    text[a..b]
        .split(',')
        .map(|x| x.trim().parse::<f64>().expect("number"))
        .collect()
}

/// Iterations and time of the convex solver on a pairs file, at several tolerances.
fn convexstats(path: &str) -> usize {
    let f = read_dyno(path);
    let (t1, t2, n) = (
        f["meta"][0] as usize,
        f["meta"][1] as usize,
        f["meta"][2] as usize,
    );
    let mut hulls: BTreeMap<(usize, usize), Arc<ConvexHull>> = BTreeMap::new();
    let mi = &f["mesh_index"];
    let mv = &f["mesh_verts"];
    let mut off = 0;
    for k in 0..mi.len() / 3 {
        let (it, side, nv) = (
            mi[3 * k] as usize,
            mi[3 * k + 1] as usize,
            mi[3 * k + 2] as usize,
        );
        let pts: Vec<V3> = (0..nv).map(|j| v3(&mv[3 * off..], j)).collect();
        off += nv;
        hulls.insert((it, side), Arc::new(ConvexHull::new(&pts).expect("hull")));
    }
    for (tol, nesterov) in [(1e-12, false), (1e-12, true), (1e-9, false), (1e-9, true)] {
        let opt = forma_collide::convex::ConvexOptions {
            tol,
            nesterov,
            ..Default::default()
        };
        let (mut it_pen, mut n_pen, mut it_sep, mut n_sep) = (0usize, 0usize, 0usize, 0usize);
        let t0 = std::time::Instant::now();
        for i in 0..n {
            let s1 = shape_of(
                t1,
                &f["size1"][3 * i..3 * i + 3],
                hulls.get(&(i, 0)).cloned(),
            );
            let s2 = shape_of(
                t2,
                &f["size2"][3 * i..3 * i + 3],
                hulls.get(&(i, 1)).cloned(),
            );
            let r = forma_collide::convex::query_cutoff(
                &forma_collide::convex::Placed {
                    shape: &s1,
                    pos: v3(&f["xpos1"], i),
                    mat: m3(&f["xmat1"], i),
                },
                &forma_collide::convex::Placed {
                    shape: &s2,
                    pos: v3(&f["xpos2"], i),
                    mat: m3(&f["xmat2"], i),
                },
                &opt,
                0.0,
            );
            if r.dist < 0.0 {
                it_pen += r.iterations;
                n_pen += 1;
            } else {
                it_sep += r.iterations;
                n_sep += 1;
            }
        }
        let dt = t0.elapsed().as_secs_f64() / n as f64;
        println!(
            "{}-{} tol {tol:.0e} nesterov {nesterov}: {:.2} us/query; penetrating {n_pen} x {:.1} iterations, separated {n_sep} x {:.1}",
            type_name(t1),
            type_name(t2),
            dt * 1e6,
            it_pen as f64 / n_pen.max(1) as f64,
            it_sep as f64 / n_sep.max(1) as f64
        );
    }
    0
}

/// Our convex query on poses in the verifier's line format (type, size 3, pos 3, mat 9, n, n
/// points; two geoms per line): signed distance, certified width, iterations, contacts.
fn missdiag(path: &str) -> usize {
    let text = std::fs::read_to_string(path).expect("file");
    for (i, line) in text.lines().filter(|l| !l.trim().is_empty()).enumerate() {
        let v: Vec<f64> = line
            .split_whitespace()
            .map(|x| x.parse().expect("num"))
            .collect();
        let mut k = 0;
        let mut geo = || {
            let t = v[k] as usize;
            let size = [v[k + 1], v[k + 2], v[k + 3]];
            let pos = [v[k + 4], v[k + 5], v[k + 6]];
            let mut mat = [0.0; 9];
            mat.copy_from_slice(&v[k + 7..k + 16]);
            let np = v[k + 16] as usize;
            let pts: Vec<V3> = (0..np)
                .map(|j| [v[k + 17 + 3 * j], v[k + 18 + 3 * j], v[k + 19 + 3 * j]])
                .collect();
            k += 17 + 3 * np;
            let s = match t {
                2 => Shape::Sphere { radius: size[0] },
                3 => Shape::Capsule {
                    radius: size[0],
                    half_length: size[1],
                },
                4 => Shape::Ellipsoid { radii: size },
                5 => Shape::Cylinder {
                    radius: size[0],
                    half_length: size[1],
                },
                6 => Shape::Box { half: size },
                _ => Shape::Convex(Arc::new(ConvexHull::new(&pts).expect("hull"))),
            };
            (t, pos, mat, s)
        };
        let a = geo();
        let b = geo();
        let (a, b) = if a.0 > b.0 { (b, a) } else { (a, b) };
        let r = forma_collide::convex::query(
            &forma_collide::convex::Placed {
                shape: &a.3,
                pos: a.1,
                mat: a.2,
            },
            &forma_collide::convex::Placed {
                shape: &b.3,
                pos: b.1,
                mat: b.2,
            },
            &forma_collide::convex::ConvexOptions {
                max_gjk: std::env::var("MAXGJK").map_or(200, |x| x.parse().expect("n")),
                ..Default::default()
            },
        );
        let mut c = [PreContact::default(); MAX_CONTACT_PAIR];
        let n = narrow_shapes(
            &mut c,
            0.0,
            &a.3,
            &a.1,
            &a.2,
            &b.3,
            &b.1,
            &b.2,
            &CollideOptions::default(),
        )
        .expect("narrow");
        println!(
            "{i}: {}-{} dist {:.6e} err {:.3e} it {} contacts {n} scale {:.3e}",
            type_name(a.0),
            type_name(b.0),
            r.dist,
            r.err,
            r.iterations,
            a.3.rbound() + b.3.rbound()
        );
    }
    0
}

/// Narrow phase alone on a pose set in one manifold mode (`reference`, `patch`, `auto`),
/// for profiling.
fn narrowbench(path: &str, mode: &str, reps: usize) -> usize {
    let f = read_dyno(path);
    let (t1, t2, n) = (
        f["meta"][0] as usize,
        f["meta"][1] as usize,
        f["meta"][2] as usize,
    );
    let mut hulls: BTreeMap<(usize, usize), Arc<ConvexHull>> = BTreeMap::new();
    let mi = &f["mesh_index"];
    let mv = &f["mesh_verts"];
    let mut off = 0;
    for k in 0..mi.len() / 3 {
        let (it, side, nv) = (
            mi[3 * k] as usize,
            mi[3 * k + 1] as usize,
            mi[3 * k + 2] as usize,
        );
        let pts: Vec<V3> = (0..nv).map(|j| v3(&mv[3 * off..], j)).collect();
        off += nv;
        hulls.insert((it, side), Arc::new(ConvexHull::new(&pts).expect("hull")));
    }
    let opts = CollideOptions {
        manifold: match mode {
            "reference" => forma_collide::patch::ManifoldMode::Reference,
            "patch" => forma_collide::patch::ManifoldMode::Patch,
            _ => forma_collide::patch::ManifoldMode::Auto,
        },
        ..CollideOptions::default()
    };
    let shapes: Vec<(Shape, V3, M3, Shape, V3, M3)> = (0..n)
        .map(|i| {
            (
                shape_of(
                    t1,
                    &f["size1"][3 * i..3 * i + 3],
                    hulls.get(&(i, 0)).cloned(),
                ),
                v3(&f["xpos1"], i),
                m3(&f["xmat1"], i),
                shape_of(
                    t2,
                    &f["size2"][3 * i..3 * i + 3],
                    hulls.get(&(i, 1)).cloned(),
                ),
                v3(&f["xpos2"], i),
                m3(&f["xmat2"], i),
            )
        })
        .collect();
    let mut con = [PreContact::default(); MAX_CONTACT_PAIR];
    let mut pts = 0;
    let t0 = std::time::Instant::now();
    for _ in 0..reps {
        for (s1, p1, mm1, s2, p2, mm2) in &shapes {
            pts += narrow_shapes(&mut con, 0.0, s1, p1, mm1, s2, p2, mm2, &opts).expect("narrow");
        }
    }
    println!(
        "{mode}: {:.3} us per pose, {:.2} points",
        t0.elapsed().as_secs_f64() / (reps * n) as f64 * 1e6,
        pts as f64 / (reps * n) as f64
    );
    0
}

/// Wrench equivalence of ours and the reference's manifolds against a dense patch.
fn wrench_gate(path: &str) -> usize {
    let f = read_dyno(path);
    let (t1, t2, n) = (
        f["meta"][0] as usize,
        f["meta"][1] as usize,
        f["meta"][2] as usize,
    );
    let label = format!("{}-{}", type_name(t1), type_name(t2));
    let mut hulls: BTreeMap<(usize, usize), Arc<ConvexHull>> = BTreeMap::new();
    let mi = &f["mesh_index"];
    let mv = &f["mesh_verts"];
    let mut off = 0;
    for k in 0..mi.len() / 3 {
        let (it, side, nv) = (
            mi[3 * k] as usize,
            mi[3 * k + 1] as usize,
            mi[3 * k + 2] as usize,
        );
        let pts: Vec<V3> = (0..nv).map(|j| v3(&mv[3 * off..], j)).collect();
        off += nv;
        hulls.insert((it, side), Arc::new(ConvexHull::new(&pts).expect("hull")));
    }
    let ncon = &f["ncon"];
    let mut cbase = 0usize;
    let mut seed = 0x1234_5678_9abc_def1u64;
    let (mut ours, mut refm, mut pat, mut aut) =
        ([0.0f64; 3], [0.0f64; 3], [0.0f64; 3], [0.0f64; 3]);
    let (mut fail_ours, mut fail_ref, mut fail_pat, mut fail_aut, mut tested) =
        (0usize, 0usize, 0usize, 0usize, 0usize);
    let popts = CollideOptions {
        manifold: forma_collide::patch::ManifoldMode::Patch,
        ..CollideOptions::default()
    };
    let aopts = CollideOptions {
        manifold: forma_collide::patch::ManifoldMode::Auto,
        ..CollideOptions::default()
    };
    let tol = 0.05;
    for i in 0..n {
        let nr = ncon[i] as usize;
        let s1 = shape_of(
            t1,
            &f["size1"][3 * i..3 * i + 3],
            hulls.get(&(i, 0)).cloned(),
        );
        let s2 = shape_of(
            t2,
            &f["size2"][3 * i..3 * i + 3],
            hulls.get(&(i, 1)).cloned(),
        );
        let (p1, mm1, p2, mm2) = (
            v3(&f["xpos1"], i),
            m3(&f["xmat1"], i),
            v3(&f["xpos2"], i),
            m3(&f["xmat2"], i),
        );
        let out = run_pair(&s1, &p1, &mm1, &s2, &p2, &mm2, 0.0);
        let deepest = out.con.iter().map(|c| c.dist).fold(f64::INFINITY, f64::min);
        if nr > 0 && deepest < -1e-6 * (s1.rbound().max(1e-3)) {
            let mut pt = wrench::patch(
                &s1,
                &p1,
                &mm1,
                &s2,
                &p2,
                &mm2,
                &out.con[0].pos,
                &out.con[0].normal,
                64,
            );
            if pt.samples.len() >= 3 {
                tested += 1;
                let rp: Vec<V3> = (0..nr).map(|k| v3(&f["con_pos"], cbase + k)).collect();
                let po = run_pair_opts(&s1, &p1, &mm1, &s2, &p2, &mm2, 0.0, &popts);
                let ao = run_pair_opts(&s1, &p1, &mm1, &s2, &p2, &mm2, 0.0, &aopts);
                for set in [
                    out.con.iter().map(|c| c.pos).collect::<Vec<_>>(),
                    rp.clone(),
                    po.con.iter().map(|c| c.pos).collect(),
                    ao.con.iter().map(|c| c.pos).collect(),
                ] {
                    wrench::augment(&mut pt, &s1, &p1, &mm1, &s2, &p2, &mm2, &set);
                }
                let a = wrench::compare(
                    &pt,
                    &out.con.iter().map(|c| c.pos).collect::<Vec<_>>(),
                    &mut seed,
                );
                let b = wrench::compare(&pt, &rp, &mut seed);
                let c = wrench::compare(
                    &pt,
                    &po.con.iter().map(|c| c.pos).collect::<Vec<_>>(),
                    &mut seed,
                );
                let d = wrench::compare(
                    &pt,
                    &ao.con.iter().map(|c| c.pos).collect::<Vec<_>>(),
                    &mut seed,
                );
                if d.coverage_random > tol || d.soundness > tol {
                    fail_aut += 1;
                    if std::env::var("WRENCH_SHOW").is_ok() {
                        eprintln!(
                            "auto fail pose {i}: cov {:.3} sound {:.3} points {}",
                            d.coverage_random,
                            d.soundness,
                            ao.con.len()
                        );
                        for c in &out.con {
                            eprintln!("  ref  {:?} {:.3e} n {:?}", c.pos, c.dist, c.normal);
                        }
                        for c in &ao.con {
                            eprintln!("  auto {:?} {:.3e}", c.pos, c.dist);
                        }
                        for c in &po.con {
                            eprintln!("  patch {:?} {:.3e}", c.pos, c.dist);
                        }
                        eprintln!("  shapes {s1:?} {p1:?} {mm1:?} | {p2:?} {mm2:?}");
                    }
                }
                for (acc, m) in [
                    (&mut ours, &a),
                    (&mut refm, &b),
                    (&mut pat, &c),
                    (&mut aut, &d),
                ] {
                    acc[0] = acc[0].max(m.coverage_point);
                    acc[1] = acc[1].max(m.coverage_random);
                    acc[2] = acc[2].max(m.soundness);
                }
                if c.coverage_random > tol || c.soundness > tol {
                    fail_pat += 1;
                }
                if a.coverage_random > tol || a.soundness > tol {
                    fail_ours += 1;
                }
                if b.coverage_random > tol || b.soundness > tol {
                    fail_ref += 1;
                }
            }
        }
        cbase += nr;
    }
    // cost of the modes on the same poses: narrow phase only (shapes built beforehand),
    // 20 repetitions per timing, minimum of 5 timings
    let shapes: Vec<(Shape, V3, M3, Shape, V3, M3)> = (0..n)
        .map(|i| {
            (
                shape_of(
                    t1,
                    &f["size1"][3 * i..3 * i + 3],
                    hulls.get(&(i, 0)).cloned(),
                ),
                v3(&f["xpos1"], i),
                m3(&f["xmat1"], i),
                shape_of(
                    t2,
                    &f["size2"][3 * i..3 * i + 3],
                    hulls.get(&(i, 1)).cloned(),
                ),
                v3(&f["xpos2"], i),
                m3(&f["xmat2"], i),
            )
        })
        .collect();
    let mut cost = [0.0f64; 3];
    let mut npts = [0usize; 3];
    let mut con = [forma_collide::PreContact::default(); forma_collide::collider::MAX_CONTACT_PAIR];
    for (k, mode) in [CollideOptions::reference(), popts, aopts]
        .iter()
        .enumerate()
    {
        let mut best = f64::INFINITY;
        for rep in 0..5 {
            let mut pts = 0;
            let t0 = std::time::Instant::now();
            for _ in 0..20 {
                for (s1, p1, mm1, s2, p2, mm2) in &shapes {
                    pts += forma_collide::collider::narrow_shapes(
                        &mut con, 0.0, s1, p1, mm1, s2, p2, mm2, mode,
                    )
                    .expect("narrow");
                }
            }
            best = best.min(t0.elapsed().as_secs_f64());
            if rep == 0 {
                npts[k] = pts;
            }
        }
        cost[k] = best / (20 * n) as f64 * 1e6;
    }
    let per = |k: usize| npts[k] as f64 / (20 * n) as f64;
    println!(
        "wrench {label}: narrow-phase cost per pose (min of 5) reference {:.3} us ({:.1} points), patch {:.3} us ({:.1}), auto {:.3} us ({:.1}); auto/reference {:.2}",
        cost[0],
        per(0),
        cost[1],
        per(1),
        cost[2],
        per(2),
        cost[2] / cost[0]
    );
    println!(
        "wrench {label}: {tested} penetrating poses (point-load coverage, random-pressure coverage, soundness; poses beyond {tol}) reference mode {:.3} {:.3} {:.3} {fail_ours}; MuJoCo {:.3} {:.3} {:.3} {fail_ref}; patch mode {:.3} {:.3} {:.3} {fail_pat}; auto mode {:.3} {:.3} {:.3} {fail_aut}",
        ours[0], ours[1], ours[2], refm[0], refm[1], refm[2], pat[0], pat[1], pat[2], aut[0], aut[1], aut[2]
    );
    usize::from(fail_pat > 0 || fail_aut > 0)
}

/// Our answer on the worst reference case (`bench/world/collide/worst_case.py` has the referee).
fn worstcase() -> usize {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../bench/world/collide/cases/ellipsoid_worst.json"
    );
    let t = std::fs::read_to_string(path).expect("case file");
    let (s1, s2) = (json_array(&t, "size1"), json_array(&t, "size2"));
    let (p1, p2) = (json_array(&t, "xpos1"), json_array(&t, "xpos2"));
    let (m1, m2) = (json_array(&t, "xmat1"), json_array(&t, "xmat2"));
    let e1 = Shape::Ellipsoid {
        radii: [s1[0], s1[1], s1[2]],
    };
    let e2 = Shape::Ellipsoid {
        radii: [s2[0], s2[1], s2[2]],
    };
    let r = forma_collide::convex::query(
        &forma_collide::convex::Placed {
            shape: &e1,
            pos: v3(&p1, 0),
            mat: m3(&m1, 0),
        },
        &forma_collide::convex::Placed {
            shape: &e2,
            pos: v3(&p2, 0),
            mat: m3(&m2, 0),
        },
        &Default::default(),
    );
    let lb = separation(
        &e1,
        &v3(&p1, 0),
        &m3(&m1, 0),
        &e2,
        &v3(&p2, 0),
        &m3(&m2, 0),
        &r.normal,
    );
    println!(
        "ours signed distance {:.17e} (certified interval [{:.17e}, {:.17e}])",
        r.dist, lb, r.dist
    );
    println!("ours normal {:?}", r.normal);
    0
}

/// Contact parameter mixing against MuJoCo on random parameters and options.
fn mixing(path: &str) -> usize {
    use forma_collide::params::{mix, FricMix, GeomParams, SolMix};
    let f = read_dyno(path);
    let nc = f["ncols"][0] as usize;
    let rows = &f["rows"];
    let n = rows.len() / nc;
    let mut g = Gates { fails: 0 };
    let (mut e_dim, mut e_fr, mut e_sr, mut e_si, mut e_m, mut e_ex) =
        (0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0usize);
    let (mut neq, mut nseries, mut ndirect) = (0usize, 0usize, 0usize);
    for r in 0..n {
        let x = &rows[r * nc..(r + 1) * nc];
        let solmix = if x[0] == 1.0 {
            SolMix::Series
        } else {
            SolMix::Average
        };
        let fricmix = match x[1] as usize {
            1 => FricMix::Geometric,
            2 => FricMix::Min,
            _ => FricMix::Max,
        };
        let gp = |o: usize| GeomParams {
            priority: x[o] as i32,
            condim: x[o + 1] as usize,
            friction: [x[o + 2], x[o + 3], x[o + 4]],
            solref: [x[o + 5], x[o + 6]],
            solimp: [x[o + 7], x[o + 8], x[o + 9], x[o + 10], x[o + 11]],
        };
        let (a, b) = (gp(2), gp(16));
        let (m1, gap1, m2, gap2) = (x[14], x[15], x[28], x[29]);
        if a.priority == b.priority {
            neq += 1;
            if solmix == SolMix::Series {
                nseries += 1;
            }
            if a.solref[0] <= 0.0 || b.solref[0] <= 0.0 {
                ndirect += 1;
            }
        }
        let (dim, fr, sr, si) = mix(&a, &b, solmix, fricmix);
        let c = &x[30..];
        e_dim = e_dim.max((dim as f64 - c[0]).abs());
        e_fr = e_fr.max(maxd(&fr, &c[1..6]));
        e_sr = e_sr.max(maxd(&sr, &c[6..8]));
        e_si = e_si.max(maxd(&si, &c[8..13]));
        let includemargin = m1 + m2;
        e_m = e_m.max((includemargin - c[13]).abs());
        let exclude = c[15] >= includemargin;
        if (exclude as u8 as f64) != c[14] {
            e_ex += 1;
        }
        let _ = (gap1, gap2);
    }
    println!("mixing: {n} contacts ({neq} with equal priorities, {nseries} of them series, {ndirect} with a direct solref)");
    g.check("mixing condim", e_dim, 0.0, "");
    g.check("mixing friction (5)", e_fr, 0.0, "");
    g.check("mixing solref", e_sr, 0.0, "");
    g.check("mixing solimp", e_si, 0.0, "");
    g.check("includemargin = margin1 + margin2", e_m, 0.0, "m");
    g.check(
        "exclude = dist >= includemargin",
        e_ex as f64,
        0.0,
        "contacts",
    );
    g.fails
}

/// Our mesh reading and hull against MuJoCo's processed vertices: the support function of both
/// hulls in the file frame (MuJoCo's re-centring undone with mesh_pos / mesh_quat).
fn meshcheck(xml: &str, meshes: &str) -> usize {
    let m = load(xml);
    let mf = read_dyno(meshes);
    let g = Gates { fails: 0 };
    let mut worst = (0.0f64, String::new());
    for (k, asset) in m.meshes.iter().enumerate() {
        if !m
            .geoms
            .iter()
            .any(|gm| gm.mesh == Some(k) && (gm.contype != 0 || gm.conaffinity != 0))
        {
            continue;
        }
        let mut v = forma_collide::mesh::read_vertices(&asset.file).expect("read");
        for p in &mut v {
            for c in 0..3 {
                p[c] *= asset.scale[c];
            }
        }
        let ours = ConvexHull::new(&v).expect("hull");
        let a = mf["mesh_vertadr"][k] as usize;
        let n = mf["mesh_vertnum"][k] as usize;
        let mp = v3(&mf["mesh_pos"], k);
        let mq = [
            mf["mesh_quat"][4 * k],
            mf["mesh_quat"][4 * k + 1],
            mf["mesh_quat"][4 * k + 2],
            mf["mesh_quat"][4 * k + 3],
        ];
        let r = forma_collide::math::quat2mat(&mq);
        let theirs: Vec<V3> = (0..n)
            .map(|j| {
                forma_collide::math::add(
                    &forma_collide::math::mul_mv(&r, &v3(&mf["mesh_vert"], a + j)),
                    &mp,
                )
            })
            .collect();
        let mut e = 0.0f64;
        let mut seed = 12345u64;
        for _ in 0..2000 {
            let mut d = [0.0; 3];
            for c in 0..3 {
                seed = seed
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                d[c] = ((seed >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0;
            }
            let h1 = ours
                .verts
                .iter()
                .map(|p| forma_collide::math::dot(p, &d))
                .fold(f64::MIN, f64::max);
            let h2 = theirs
                .iter()
                .map(|p| forma_collide::math::dot(p, &d))
                .fold(f64::MIN, f64::max);
            e = e.max((h1 - h2).abs());
        }
        if e > worst.0 {
            worst = (
                e,
                format!(
                    "{} ({} file verts, {} hull verts, {} reference verts)",
                    asset.name,
                    v.len(),
                    ours.verts.len(),
                    n
                ),
            );
        }
    }
    g.info(
        "mesh hull support vs MuJoCo vertices (file frame)",
        worst.0,
        &worst.1,
    );
    g.fails
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).map(String::as_str).unwrap_or("");
    let fails = match cmd {
        "probe" => probe(&args[2], &args[3]),
        "pairs" => pairs(&args[2]),
        "pair1" => {
            let f = read_dyno(&args[2]);
            let i: usize = args[3].parse().expect("i");
            let (t1, t2) = (f["meta"][0] as usize, f["meta"][1] as usize);
            let s1 = shape_of(t1, &f["size1"][3 * i..3 * i + 3], None);
            let s2 = shape_of(t2, &f["size2"][3 * i..3 * i + 3], None);
            let (p1, m1, p2, m2) = (
                v3(&f["xpos1"], i),
                m3(&f["xmat1"], i),
                v3(&f["xpos2"], i),
                m3(&f["xmat2"], i),
            );
            println!("s1 {s1:?} p1 {p1:?}\ns2 {s2:?} p2 {p2:?}");
            let r = forma_collide::convex::query(
                &forma_collide::convex::Placed {
                    shape: &s1,
                    pos: p1,
                    mat: m1,
                },
                &forma_collide::convex::Placed {
                    shape: &s2,
                    pos: p2,
                    mat: m2,
                },
                &Default::default(),
            );
            println!("ours {r:?}");
            let o = run_pair(&s1, &p1, &m1, &s2, &p2, &m2, 0.0);
            for c in &o.con {
                println!("narrow dist {} pos {:?} n {:?}", c.dist, c.pos, c.normal);
            }
            let nc = &f["ncon"];
            let base: usize = nc[..i].iter().map(|x| *x as usize).sum();
            for k in 0..nc[i] as usize {
                let j = base + k;
                println!(
                    "ref dist {} pos {:?} n {:?}",
                    f["con_dist"][j],
                    &f["con_pos"][3 * j..3 * j + 3],
                    &f["con_frame"][9 * j..9 * j + 3]
                );
            }
            0
        }
        "meshcheck" => meshcheck(&args[2], &args[3]),
        "mixing" => mixing(&args[2]),
        "worstcase" => worstcase(),
        "wrench" => wrench_gate(&args[2]),
        "batch" => robot::batch(&args[2], &args[3], &args[4]),
        "trimesh" => trimesh::gate(args.get(2).map_or(10_000, |a| a.parse().expect("points"))),
        "hfield" => hfield::gate(args.get(2).map_or(4_000, |a| a.parse().expect("shapes"))),
        "sdf" => sdf::gate(args.get(2).map_or(2_000, |a| a.parse().expect("poses"))),
        "decompose" => decomp::gate(),
        "certfuzz" => certfuzz::run(
            args.get(2).map_or(100_000, |a| a.parse().expect("pairs")),
            args.get(3).map_or(1, |a| a.parse().expect("seed")),
        ),
        "ccd" => ccd::gate(args.get(2).map_or(2_000, |a| a.parse().expect("bullets"))),
        "coherence" => coherence::gate(args.get(2).map_or(10_000, |a| a.parse().expect("steps"))),
        "convexstats" => convexstats(&args[2]),
        "missdiag" => missdiag(&args[2]),
        "narrowbench" => narrowbench(&args[2], &args[3], args[4].parse().expect("reps")),
        "closed" => closed::run(args[2].parse().expect("N"), args[3].parse().expect("SEED")),
        "robot" => robot::run(&args[2], &args[3], &args[4]),
        "timing" => robot::timing(&args[2], &args[3], &args[4]),
        "passes" => robot::passes(
            &args[2],
            &args[3],
            &args[4],
            args.get(5).map(|x| x.parse().expect("reps")).unwrap_or(1),
        ),
        "scale" => scale::run(args[2].parse().expect("N"), args[3].parse().expect("SEED")),
        _ => {
            eprintln!("usage: see the module documentation");
            2
        }
    };
    std::process::exit(if fails > 0 { 1 } else { 0 });
}
