//! Robot gate: contact sets against MuJoCo at keyframes and seeded random configurations, on a
//! plane and against static boxes; plus the timing of a collision pass.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Instant;

use forma_collide::collider::Collider;
use forma_collide::math::{M3, V3};
use forma_collide::mesh::ConvexHull;
use forma_collide::{Contact, Shape};
use forma_dyn::{smooth, Data};

use crate::{
    load, m3, maxd, model_flags_match, opts_from_flags, read_dyno, transcribed, v3, Fields, Gates,
};

/// Hulls from MuJoCo's processed (float32, re-centred) mesh vertices, so both engines collide
/// the same polytopes; returns also MuJoCo's per-mesh frame offset.
pub fn reference_hulls(mf: &Fields, nmesh: usize) -> Vec<Option<Arc<ConvexHull>>> {
    let adr = &mf["mesh_vertadr"];
    let num = &mf["mesh_vertnum"];
    let v = &mf["mesh_vert"];
    (0..nmesh)
        .map(|k| {
            let a = adr[k] as usize;
            let n = num[k] as usize;
            let pts: Vec<V3> = (0..n).map(|j| v3(v, a + j)).collect();
            Some(Arc::new(
                ConvexHull::new(&pts).expect("hull of reference vertices"),
            ))
        })
        .collect()
}

pub struct Conf {
    pub gxpos: Vec<V3>,
    pub gxmat: Vec<M3>,
    pub qpos: Vec<f64>,
}

pub fn configs(cf: &Fields) -> (Vec<Conf>, Vec<usize>) {
    let s = &cf["sizes"];
    let (nc, nq, ng) = (s[0] as usize, s[1] as usize, s[2] as usize);
    let mut out = Vec::new();
    let mut ncon = Vec::new();
    for i in 0..nc {
        out.push(Conf {
            gxpos: (0..ng).map(|g| v3(&cf["gxpos"], i * ng + g)).collect(),
            gxmat: (0..ng).map(|g| m3(&cf["gxmat"], i * ng + g)).collect(),
            qpos: cf["qpos"][i * nq..(i + 1) * nq].to_vec(),
        });
        ncon.push(cf["ncon"][i] as usize);
    }
    (out, ncon)
}

fn type_rank(s: &Shape) -> usize {
    s.type_rank() as usize
}

/// Convex hull (2-D, in the contact plane) of a contact set; Hausdorff distance of two such
/// polygons (vertex-to-polygon, both ways).
fn plane_hausdorff(a: &[V3], b: &[V3], n: &V3) -> f64 {
    let t1 = {
        let mut t = forma_collide::math::cross(n, &[1.0, 0.0, 0.0]);
        if forma_collide::math::norm(&t) < 0.5 {
            t = forma_collide::math::cross(n, &[0.0, 1.0, 0.0]);
        }
        forma_collide::math::normalized(&t)
    };
    let t2 = forma_collide::math::cross(n, &t1);
    let proj = |p: &[V3]| -> Vec<[f64; 2]> {
        p.iter()
            .map(|x| {
                [
                    forma_collide::math::dot(x, &t1),
                    forma_collide::math::dot(x, &t2),
                ]
            })
            .collect()
    };
    let hull = |mut p: Vec<[f64; 2]>| -> Vec<[f64; 2]> {
        p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        p.dedup();
        if p.len() < 3 {
            return p;
        }
        let cr = |o: &[f64; 2], a: &[f64; 2], b: &[f64; 2]| {
            (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
        };
        let mut h: Vec<[f64; 2]> = Vec::new();
        for pass in 0..2 {
            let start = h.len();
            let it: Vec<[f64; 2]> = if pass == 0 {
                p.clone()
            } else {
                p.iter().rev().copied().collect()
            };
            for q in it {
                while h.len() >= start + 2 && cr(&h[h.len() - 2], &h[h.len() - 1], &q) <= 0.0 {
                    h.pop();
                }
                h.push(q);
            }
            h.pop();
        }
        h
    };
    let ha = hull(proj(a));
    let hb = hull(proj(b));
    let dist_pt_poly = |q: &[f64; 2], poly: &[[f64; 2]]| -> f64 {
        if poly.len() == 1 {
            return ((q[0] - poly[0][0]).powi(2) + (q[1] - poly[0][1]).powi(2)).sqrt();
        }
        // inside test (convex, counter-clockwise)
        let n = poly.len();
        let mut inside = n >= 3;
        let mut best = f64::MAX;
        for i in 0..n {
            let a = poly[i];
            let b = poly[(i + 1) % n];
            let e = [b[0] - a[0], b[1] - a[1]];
            let w = [q[0] - a[0], q[1] - a[1]];
            if e[0] * w[1] - e[1] * w[0] < 0.0 {
                inside = false;
            }
            let ee = e[0] * e[0] + e[1] * e[1];
            let t = if ee > 0.0 {
                ((w[0] * e[0] + w[1] * e[1]) / ee).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = ((w[0] - t * e[0]).powi(2) + (w[1] - t * e[1]).powi(2)).sqrt();
            best = best.min(d);
        }
        if inside {
            0.0
        } else {
            best
        }
    };
    let mut h = 0.0f64;
    for q in &ha {
        h = h.max(dist_pt_poly(q, &hb));
    }
    for q in &hb {
        h = h.max(dist_pt_poly(q, &ha));
    }
    h
}

pub fn run(xml: &str, contacts: &str, meshes: &str) -> usize {
    let cf = read_dyno(contacts);
    let mf = read_dyno(meshes);
    let m = load(xml);
    let opts = opts_from_flags(cf["disableflags"][0]);
    let flags_ok = model_flags_match(&m, cf["disableflags"][0]);
    let hulls = reference_hulls(&mf, m.meshes.len());
    let mut col = Collider::with_hulls(&m, &hulls, opts).expect("collider");
    let (confs, ncons) = configs(&cf);
    let name = std::path::Path::new(xml)
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or(xml)
        .to_string();
    let mut g = Gates { fails: 0 };
    g.check(
        &format!("{name} model collision flags differ from MuJoCo's"),
        f64::from(u8::from(!flags_ok)),
        0.0,
        "(filterparent, multiccd, contact, constraint read from the model)",
    );
    let mut out: Vec<Contact> = Vec::new();
    let mut base = 0usize;
    let (mut set_miss, mut cnt_miss, mut par_err) = (0usize, 0usize, 0.0f64);
    let (mut e_pos, mut e_frame, mut e_dist) = (0.0f64, 0.0f64, 0.0f64);
    let (mut cv_dist, mut cv_norm, mut cv_poly, mut cv_n) = (0.0f64, 0.0f64, 0.0f64, 0usize);
    let mut notes: Vec<String> = Vec::new();
    let mut cv_worst = String::new();
    // MuJoCo's solver signed distance per (config, g1, g2)
    let mut ref_sd: BTreeMap<(usize, usize, usize), f64> = BTreeMap::new();
    if let Some(ps) = cf.get("pair_sd") {
        for k in 0..ps.len() / 4 {
            ref_sd.insert(
                (
                    ps[4 * k] as usize,
                    ps[4 * k + 1] as usize,
                    ps[4 * k + 2] as usize,
                ),
                ps[4 * k + 3],
            );
        }
    }
    let (mut sd_err, mut sd_n) = (0.0f64, 0usize);
    // misses beyond the reference tolerance, and those where our certified interval excludes
    // the reference value (the reference is then outside its own tolerance)
    let (mut sd_miss, mut sd_certified) = (0usize, 0usize);
    let mut sd_worst = String::new();
    let mut total_ref = 0;
    let mut total_ours = 0;
    for (ci, conf) in confs.iter().enumerate() {
        col.set_geom_poses(&conf.gxpos, &conf.gxmat);
        col.collide(&mut out).expect("collide");
        let nr = ncons[ci];
        total_ref += nr;
        total_ours += out.len();
        // group reference contacts by geom pair
        let mut rmap: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
        for k in 0..nr {
            let j = base + k;
            let key = (
                cf["con_geom"][2 * j] as usize,
                cf["con_geom"][2 * j + 1] as usize,
            );
            rmap.entry(key).or_default().push(j);
        }
        let mut omap: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
        for (k, c) in out.iter().enumerate() {
            omap.entry((c.geom[0], c.geom[1])).or_default().push(k);
        }
        let keys: std::collections::BTreeSet<_> = rmap.keys().chain(omap.keys()).copied().collect();
        for key in keys {
            let (r, o) = (rmap.get(&key), omap.get(&key));
            let (t1, t2) = (
                type_rank(&col.geoms[key.0].shape),
                type_rank(&col.geoms[key.1].shape),
            );
            let (Some(r), Some(o)) = (r, o) else {
                // a pair in one set only: report with its distance (threshold cases)
                let d = match (r, o) {
                    (Some(r), _) => cf["con_dist"][r[0]],
                    (_, Some(o)) => out[o[0]].dist,
                    _ => 0.0,
                };
                set_miss += 1;
                if notes.len() < 12 {
                    notes.push(format!(
                        "  config {ci}: pair {key:?} ({}-{}) only in {} (dist {d:.3e})",
                        crate::type_name(t1),
                        crate::type_name(t2),
                        if r.is_some() { "reference" } else { "ours" }
                    ));
                }
                continue;
            };
            // parameters
            for (&j, &k) in r.iter().zip(o.iter()) {
                let c = &out[k];
                let mut e: f64 = 0.0;
                e = e.max((c.dim as f64 - cf["con_dim"][j]).abs());
                e = e.max(maxd(&c.friction, &cf["con_friction"][5 * j..5 * j + 5]));
                e = e.max(maxd(&c.solref, &cf["con_solref"][2 * j..2 * j + 2]));
                e = e.max(maxd(
                    &c.solreffriction,
                    &cf["con_solreffriction"][2 * j..2 * j + 2],
                ));
                e = e.max(maxd(&c.solimp, &cf["con_solimp"][5 * j..5 * j + 5]));
                e = e.max((c.includemargin - cf["con_includemargin"][j]).abs());
                if (c.exclude as u8 as f64 - cf["con_exclude"][j]).abs() > 0.0
                    && (c.dist - c.includemargin).abs() > 1e-9
                {
                    e = e.max(1.0);
                }
                par_err = par_err.max(e);
            }
            if transcribed(t1, t2) {
                if r.len() != o.len() {
                    cnt_miss += 1;
                    if notes.len() < 12 {
                        notes.push(format!(
                            "  config {ci}: pair {key:?} count reference {} ours {}",
                            r.len(),
                            o.len()
                        ));
                    }
                    continue;
                }
                for (&j, &k) in r.iter().zip(o.iter()) {
                    let c = &out[k];
                    e_pos = e_pos.max(maxd(&c.pos, &cf["con_pos"][3 * j..3 * j + 3]));
                    e_frame = e_frame.max(maxd(&c.frame, &cf["con_frame"][9 * j..9 * j + 9]));
                    e_dist = e_dist.max((c.dist - cf["con_dist"][j]).abs());
                }
            } else {
                cv_n += 1;
                if let (Some(rs), Some(q)) = (
                    ref_sd.get(&(ci, key.0, key.1)),
                    col.geom_distance(key.0, key.1),
                ) {
                    sd_n += 1;
                    if (rs - q.dist).abs() > sd_err {
                        sd_worst = format!("config {ci} pair {key:?} reference {rs:.12} ours {:.12} (certified ±{:.1e})", q.dist, q.err);
                    }
                    sd_err = sd_err.max((rs - q.dist).abs());
                    if (rs - q.dist).abs() > 1e-6 {
                        sd_miss += 1;
                        if (rs - q.dist).abs() > q.err {
                            sd_certified += 1;
                        }
                    }
                }
                let rd = r
                    .iter()
                    .map(|&j| cf["con_dist"][j])
                    .fold(f64::INFINITY, f64::min);
                let od = o.iter().map(|&k| out[k].dist).fold(f64::INFINITY, f64::min);
                if (rd - od).abs() > cv_dist {
                    let q = col
                        .geom_distance(key.0, key.1)
                        .map(|x| x.dist)
                        .unwrap_or(f64::NAN);
                    cv_worst = format!(
                        "config {ci} pair {key:?} {}-{}: reference {:?} ours {:?} solver {q:.9}",
                        crate::type_name(t1),
                        crate::type_name(t2),
                        r.iter().map(|&j| cf["con_dist"][j]).collect::<Vec<_>>(),
                        o.iter().map(|&k| out[k].dist).collect::<Vec<_>>()
                    );
                }
                cv_dist = cv_dist.max((rd - od).abs());
                let rn: V3 = v3(&cf["con_frame"][9 * r[0]..], 0);
                cv_norm = cv_norm.max(maxd(&out[o[0]].normal(), &rn));
                let rp: Vec<V3> = r.iter().map(|&j| v3(&cf["con_pos"], j)).collect();
                let op: Vec<V3> = o.iter().map(|&k| out[k].pos).collect();
                cv_poly = cv_poly.max(plane_hausdorff(&rp, &op, &rn));
            }
        }
        base += nr;
    }
    println!(
        "{name}: {} configurations, {total_ref} reference contacts, {total_ours} ours",
        confs.len()
    );
    g.check(
        &format!("{name} geom pairs in one set only"),
        set_miss as f64,
        0.0,
        "pair-configurations",
    );
    g.check(
        &format!("{name} analytic count mismatches"),
        cnt_miss as f64,
        0.0,
        "pairs",
    );
    g.check(&format!("{name} analytic position"), e_pos, 1e-9, "m");
    g.check(&format!("{name} analytic frame"), e_frame, 1e-9, "");
    g.check(&format!("{name} analytic distance"), e_dist, 1e-9, "m");
    g.check(
        &format!("{name} parameters (dim, friction, solref, solimp, margin)"),
        par_err,
        1e-15,
        "",
    );
    if cv_n > 0 {
        g.check(
            &format!("{name} convex signed distance vs mj_geomDistance ({sd_n})"),
            sd_err,
            1e-6,
            "m, reference ccd_tolerance",
        );
        println!("  worst signed distance: {sd_worst}");
        println!("  misses beyond 1e-6: {sd_miss}; of these, reference outside our certified interval: {sd_certified}");
        g.info(
            &format!("{name} convex manifold deepest point ({cv_n} pairs)"),
            cv_dist,
            "m",
        );
        g.info(&format!("{name} convex first normal"), cv_norm, "");
        g.info(
            &format!("{name} convex contact polygon Hausdorff"),
            cv_poly,
            "m",
        );
        println!("  worst convex: {cv_worst}");
    }
    for n in notes {
        println!("{n}");
    }
    g.fails + own_path(xml, &cf, &mut col)
}

/// The same configurations through our own kinematics (forma-dyn) and our own mesh files:
/// non-mesh geom poses must equal MuJoCo's, and the contact sets must equal those computed at
/// MuJoCo's poses with MuJoCo's float32 mesh vertices (mesh contacts differ by that rounding).
fn own_path(xml: &str, cf: &Fields, refcol: &mut Collider) -> usize {
    let m = load(xml);
    let opts = opts_from_flags(cf["disableflags"][0]);
    let mut col = match Collider::new(&m, opts) {
        Ok(c) => c,
        Err(e) => {
            println!("  own path: collider from mesh files failed: {e}");
            return 1;
        }
    };
    let (confs, _) = configs(cf);
    let mut d = Data::new(&m);
    let (mut a, mut r) = (Vec::new(), Vec::new());
    let (mut e_pose, mut e_prim, mut e_mesh) = (0.0f64, 0.0f64, 0.0f64);
    let mut set_diff = 0usize;
    // pairs that go through the convex solver (meshes, and cylinder/ellipsoid pairs without a
    // closed form) are compared by solver distance; the rest must agree to rounding
    let is_mesh = |c: &Collider, k: (usize, usize)| {
        !transcribed(
            type_rank(&c.geoms[k.0].shape),
            type_rank(&c.geoms[k.1].shape),
        )
    };
    for conf in &confs {
        refcol.set_geom_poses(&conf.gxpos, &conf.gxmat);
        refcol.collide(&mut r).expect("collide");
        d.qpos.copy_from_slice(&conf.qpos);
        smooth::kinematics(&m, &mut d);
        col.update(&d);
        for gi in 0..m.geoms.len() {
            if !matches!(col.geoms[gi].shape, Shape::Convex(_)) {
                e_pose = e_pose.max(maxd(&col.geom_xpos[gi], &conf.gxpos[gi]));
                e_pose = e_pose.max(maxd(&col.geom_xmat[gi], &conf.gxmat[gi]));
            }
        }
        col.collide(&mut a).expect("collide");
        let deepest = |v: &[Contact]| {
            let mut mp: BTreeMap<(usize, usize), f64> = BTreeMap::new();
            for c in v {
                let e = mp.entry((c.geom[0], c.geom[1])).or_insert(f64::INFINITY);
                *e = e.min(c.dist);
            }
            mp
        };
        let (dr, da) = (deepest(&r), deepest(&a));
        let keys: std::collections::BTreeSet<_> = dr.keys().chain(da.keys()).copied().collect();
        for k in keys {
            match (dr.get(&k), da.get(&k)) {
                (Some(_), Some(y)) if is_mesh(&col, k) => {
                    let sr = refcol
                        .geom_distance(k.0, k.1)
                        .map(|q| q.dist)
                        .unwrap_or(f64::NAN);
                    let so = col
                        .geom_distance(k.0, k.1)
                        .map(|q| q.dist)
                        .unwrap_or(f64::NAN);
                    let _ = y;
                    e_mesh = e_mesh.max((sr - so).abs());
                }
                (Some(x), Some(y)) => {
                    if is_mesh(&col, k) {
                        e_mesh = e_mesh.max((x - y).abs());
                    } else {
                        if (x - y).abs() > e_prim && (x - y).abs() > 1e-9 {
                            println!("  own path primitive: pair {k:?} reference-pose {x} own {y}");
                        }
                        e_prim = e_prim.max((x - y).abs());
                    }
                }
                // a pair at the contact threshold may flip with float32 mesh rounding
                (Some(x), None) | (None, Some(x)) if !(is_mesh(&col, k) && x.abs() < 1e-5) => {
                    set_diff += 1;
                }
                _ => {}
            }
        }
    }
    let mut g = Gates { fails: 0 };
    g.check(
        "  own kinematics: non-mesh geom poses vs MuJoCo",
        e_pose,
        1e-12,
        "",
    );
    g.check(
        "  own path: pairs in one set only (beyond threshold)",
        set_diff as f64,
        0.0,
        "",
    );
    g.check("  own path: analytic deepest distance", e_prim, 1e-9, "m");
    g.info(
        "  own path: convex solver distance (file vs float32 mesh verts)",
        e_mesh,
        "m",
    );
    g.fails
}

/// Collision passes only (for instruction counting under a profiler): `reps` sweeps over the
/// configurations after one warm-up sweep.
pub fn passes(xml: &str, contacts: &str, meshes: &str, reps: usize) -> usize {
    let cf = read_dyno(contacts);
    let mf = read_dyno(meshes);
    let m = load(xml);
    let hulls = reference_hulls(&mf, m.meshes.len());
    let mut col =
        Collider::with_hulls(&m, &hulls, opts_from_flags(cf["disableflags"][0])).expect("collider");
    let (confs, _) = configs(&cf);
    let mut out: Vec<Contact> = Vec::with_capacity(4096);
    let mut n = 0;
    for r in 0..reps + 1 {
        for conf in &confs {
            col.set_geom_poses(&conf.gxpos, &conf.gxmat);
            col.collide(&mut out).expect("collide");
            if r > 0 {
                n += out.len();
            }
        }
    }
    println!("{n} contacts");
    0
}

pub fn timing(xml: &str, contacts: &str, meshes: &str) -> usize {
    let cf = read_dyno(contacts);
    let mf = read_dyno(meshes);
    let m = load(xml);
    let opts = opts_from_flags(cf["disableflags"][0]);
    let hulls = reference_hulls(&mf, m.meshes.len());
    let mut col = Collider::with_hulls(&m, &hulls, opts).expect("collider");
    if let Ok(g) = std::env::var("COLLIDE_GRID_MIN") {
        col.set_grid_min(g.parse().expect("COLLIDE_GRID_MIN"));
    }
    let (confs, _) = configs(&cf);
    let mut out: Vec<Contact> = Vec::with_capacity(4096);
    // warm up
    for conf in &confs {
        col.set_geom_poses(&conf.gxpos, &conf.gxmat);
        col.collide(&mut out).expect("collide");
    }
    let mut best = f64::INFINITY;
    let mut ncon = 0;
    let (mut ntested, mut nsap, mut nbody) = (0usize, 0usize, 0usize);
    for conf in &confs {
        col.set_geom_poses(&conf.gxpos, &conf.gxmat);
        col.collide(&mut out).expect("collide");
        ntested += col.stats.geom_pairs_tested;
        nsap += col.stats.sap_tests;
        nbody += col.stats.body_pairs;
    }
    for _ in 0..7 {
        let t0 = Instant::now();
        ncon = 0;
        for conf in &confs {
            col.set_geom_poses(&conf.gxpos, &conf.gxmat);
            col.collide(&mut out).expect("collide");
            ncon += out.len();
        }
        best = best.min(t0.elapsed().as_secs_f64() / confs.len() as f64);
    }
    // broadphase + filters alone (geom poses, bounds, sweep and prune, pair filters)
    let mut bbest = f64::INFINITY;
    for _ in 0..5 {
        let t0 = Instant::now();
        for conf in &confs {
            col.set_geom_poses(&conf.gxpos, &conf.gxmat);
            let _ = col.candidate_pairs().expect("candidates");
        }
        bbest = bbest.min(t0.elapsed().as_secs_f64() / confs.len() as f64);
    }
    let mut pbest = f64::INFINITY;
    for _ in 0..5 {
        let t0 = Instant::now();
        for conf in &confs {
            col.set_geom_poses(&conf.gxpos, &conf.gxmat);
        }
        pbest = pbest.min(t0.elapsed().as_secs_f64() / confs.len() as f64);
    }
    println!(
        "  broadphase and filters: {:.2} us per pass (of which geom poses and bounds {:.2} us)",
        bbest * 1e6,
        pbest * 1e6
    );
    // where the narrowphase time goes, by geom type pair
    let mut by_type: BTreeMap<(usize, usize), (f64, usize)> = BTreeMap::new();
    let mut pre = vec![forma_collide::PreContact::default(); 8];
    for conf in &confs {
        col.set_geom_poses(&conf.gxpos, &conf.gxmat);
        for c in col.candidate_pairs().expect("candidates") {
            let (m1, g1) = col.margin_gap(c.geom1, c.geom2, c.pair);
            let t0 = Instant::now();
            for _ in 0..5 {
                let _ = col.narrow(&mut pre, c.geom1, c.geom2, m1 + g1);
            }
            let dt = t0.elapsed().as_secs_f64() / 5.0;
            let key = (
                type_rank(&col.geoms[c.geom1].shape),
                type_rank(&col.geoms[c.geom2].shape),
            );
            let e = by_type.entry(key).or_insert((0.0, 0));
            e.0 += dt;
            e.1 += 1;
        }
    }
    let total: f64 = by_type.values().map(|x| x.0).sum();
    for (k, (t, n)) in &by_type {
        println!(
            "  narrowphase {}-{}: {:.2} us/pass over {:.1} calls/pass ({:.0}%)",
            crate::type_name(k.0),
            crate::type_name(k.1),
            1e6 * t / confs.len() as f64,
            *n as f64 / confs.len() as f64,
            100.0 * t / total
        );
    }
    let name = std::path::Path::new(xml)
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or(xml);
    println!(
        "timing {name}: {:.2} us per collision pass (best of 7, mean over {} configurations, {:.1} contacts/pass, {:.1} box tests, {:.1} body pairs, {:.1} narrowphase calls per pass, load {})",
        best * 1e6,
        confs.len(),
        ncon as f64 / confs.len() as f64,
        nsap as f64 / confs.len() as f64,
        nbody as f64 / confs.len() as f64,
        ntested as f64 / confs.len() as f64,
        std::fs::read_to_string("/proc/loadavg").unwrap_or_default().split_whitespace().take(3).collect::<Vec<_>>().join(" ")
    );
    0
}

fn contact_bytes(c: &[Contact]) -> Vec<u8> {
    let mut b = Vec::new();
    for k in c {
        for x in k.pos.iter().chain(k.frame.iter()).chain([k.dist].iter()) {
            b.extend_from_slice(&x.to_bits().to_le_bytes());
        }
        b.extend_from_slice(&(k.geom[0] as u64).to_le_bytes());
        b.extend_from_slice(&(k.geom[1] as u64).to_le_bytes());
    }
    b
}

/// Batched environments of one scene: environment `e` takes recorded configuration
/// `e mod n`; time 1, 64 and 4,096 environments on 1 and all threads; check bit-identical
/// contacts across thread counts and against a single collider.
pub fn batch(xml: &str, contacts: &str, meshes: &str) -> usize {
    let cf = read_dyno(contacts);
    let mf = read_dyno(meshes);
    let m = load(xml);
    let opts = opts_from_flags(cf["disableflags"][0]);
    let hulls = reference_hulls(&mf, m.meshes.len());
    let mut col = Collider::with_hulls(&m, &hulls, opts).expect("collider");
    let (confs, _) = configs(&cf);
    let ng = col.geoms.len();
    let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
    let name = std::path::Path::new(xml)
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or(xml);
    let mut fails = 0;
    for nenv in [1usize, 64, 4096] {
        let mut xpos = Vec::with_capacity(nenv * ng);
        let mut xmat = Vec::with_capacity(nenv * ng);
        for e in 0..nenv {
            let c = &confs[e % confs.len()];
            xpos.extend_from_slice(&c.gxpos);
            xmat.extend_from_slice(&c.gxmat);
        }
        // reference: one collider, environment by environment
        let mut single: Vec<Vec<u8>> = Vec::with_capacity(nenv);
        let mut o = Vec::new();
        for e in 0..nenv {
            col.set_geom_poses(&xpos[e * ng..(e + 1) * ng], &xmat[e * ng..(e + 1) * ng]);
            col.collide(&mut o).expect("collide");
            single.push(contact_bytes(&o));
        }
        let mut line = format!("batch {name} {nenv} environments:");
        for threads in [1, cores] {
            let mut b = forma_collide::batch::Batch::new(&col, threads);
            let mut out: Vec<Vec<Contact>> = vec![Vec::new(); nenv];
            b.collide(&xpos, &xmat, &mut out).expect("warm up");
            let same = out.iter().zip(&single).all(|(a, s)| contact_bytes(a) == *s);
            if !same {
                fails += 1;
            }
            let reps = (4096 / nenv).clamp(3, 200);
            let mut best = f64::INFINITY;
            for _ in 0..5 {
                let t0 = Instant::now();
                for _ in 0..reps {
                    b.collide(&xpos, &xmat, &mut out).expect("pass");
                }
                best = best.min(t0.elapsed().as_secs_f64() / reps as f64);
            }
            let ncon: usize = out.iter().map(Vec::len).sum();
            line += &format!(
                " {threads} thread(s): {:.1} us per batch pass, {:.2} us per environment, {:.0} environment-passes/s, {ncon} contacts, identical to single collider: {same};",
                best * 1e6,
                best * 1e6 / nenv as f64,
                nenv as f64 / best
            );
        }
        println!("{line}");
    }
    usize::from(fails > 0)
}
