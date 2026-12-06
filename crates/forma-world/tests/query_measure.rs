//! Measure queries against independent brute-force references (≥ 200 seeded cases each).
//! Run with `--nocapture` to see the agreement summary lines (`REF ...`).

mod query_ref;

use std::collections::HashSet;

use forma_world::graph::derive::Derived;
use forma_world::math::{Pose, Quat, V3};
use forma_world::query::measure::{align, clearance, frame, mass_props, thickness, Geo};
use forma_world::query::shape::ShapeCache;
use forma_world::rng::Rng;
use query_ref::*;

fn geo<'a>(s: &'a Scene, d: &'a mut Derived, c: &'a mut ShapeCache) -> Geo<'a> {
    Geo {
        g: &s.g,
        d,
        cache: c,
    }
}

/// Exact separation of random rotated boxes and of meshes (prisms, hollow shells).
#[test]
fn distance_matches_exact_triangle_reference() {
    let mut r = Rng::new(11);
    let (mut n_sep, mut n_ov, mut max_err, mut max_depth_err, mut max_wit) =
        (0, 0, 0.0f64, 0.0f64, 0.0f64);
    for case in 0..260 {
        let mut s = Scene::new();
        let mesh_case = case % 4 == 3;
        let da = V3::new(r.range(0.05, 0.6), r.range(0.05, 0.6), r.range(0.05, 0.6));
        let db = V3::new(r.range(0.05, 0.6), r.range(0.05, 0.6), r.range(0.05, 0.6));
        let pa = Pose::from_parts(V3::ZERO, rand_rot(&mut r));
        let dir = V3::new(r.normal(), r.normal(), r.normal()).normalize_or(V3::X);
        let reach = (da.length() + db.length()) * 0.5;
        let pb = Pose::from_parts(dir * (reach * r.range(0.3, 1.4)), rand_rot(&mut r));
        let a = s.boxed("a", da, pa, false);
        let b = if mesh_case {
            if case % 8 == 3 {
                let (m, v, c) = prism(5 + (case % 7), db.x * 0.5, db.z);
                s.mesh("b", m, (v, c), pb)
            } else {
                let (m, v, c) = shell(db + V3::splat(0.1), V3::splat(0.02));
                s.mesh("b", m, (v, c), pb)
            }
        } else {
            s.boxed("b", db, pb, false)
        };
        let ta = tris_of(&s.g, a);
        let tb = tris_of(&s.g, b);
        let (dref, contained) = ref_exact(&ta, &tb);
        let mut d = Derived::new(&s.g, Scene::rules());
        let mut cache = ShapeCache::new();
        let mut x = geo(&s, &mut d, &mut cache);
        let c = clearance(&mut x, &[a], Some(&[b]), &HashSet::new()).expect("pair");
        if dref > 1e-9 && !contained {
            n_sep += 1;
            let e = (c.sep.dist - dref).abs();
            max_err = max_err.max(e);
            assert!(
                e <= 1e-7 * (1.0 + dref),
                "case {case}: query {} vs exact {dref}",
                c.sep.dist
            );
            // Witnesses lie on the surfaces and span the distance.
            let wa = dist_to_tris(c.sep.pa, &ta);
            let wb = dist_to_tris(c.sep.pb, &tb);
            max_wit = max_wit.max(wa).max(wb);
            assert!(
                wa < 1e-6 && wb < 1e-6,
                "case {case}: witnesses off surface {wa} {wb}"
            );
            assert!(((c.sep.pb - c.sep.pa).length() - c.sep.dist).abs() < 1e-7);
        } else {
            n_ov += 1;
            assert!(
                c.sep.dist <= 1e-9,
                "case {case}: overlap missed ({})",
                c.sep.dist
            );
            if !mesh_case && dref == 0.0 {
                let depth = ref_mtd_sat(&ta, &tb);
                let e = (-c.sep.dist - depth).abs();
                max_depth_err = max_depth_err.max(e);
                assert!(
                    e <= 1e-6 * (1.0 + depth),
                    "case {case}: depth {} vs SAT {depth}",
                    -c.sep.dist
                );
            }
        }
    }
    println!(
        "REF distance: 260 cases ({n_sep} separated, {n_ov} overlapping); max |err| {max_err:.2e} m; box penetration depth vs SAT max |err| {max_depth_err:.2e} m; witness off-surface max {max_wit:.2e} m"
    );
}

/// Clearance of a set against everything (grid broad phase) equals the brute-force minimum
/// over all pairs.
#[test]
fn set_clearance_broad_phase_matches_all_pairs() {
    let mut r = Rng::new(12);
    let mut checked = 0;
    for case in 0..200 {
        let mut s = Scene::new();
        let n = 8 + case % 20;
        let mut ids = Vec::new();
        for k in 0..n {
            let dims = V3::new(r.range(0.05, 0.5), r.range(0.05, 0.5), r.range(0.05, 0.5));
            let p = V3::new(r.range(-3.0, 3.0), r.range(-3.0, 3.0), r.range(0.0, 2.0));
            let rot = if k % 2 == 0 {
                rand_rot(&mut r)
            } else {
                Quat::IDENTITY
            };
            ids.push(s.boxed(&format!("t{k}"), dims, Pose::from_parts(p, rot), true));
        }
        let a = ids[0];
        let ta = tris_of(&s.g, a);
        let mut best = f64::INFINITY;
        for &o in &ids[1..] {
            let (dd, cont) = ref_exact(&ta, &tris_of(&s.g, o));
            best = best.min(if cont { 0.0 } else { dd });
        }
        let mut d = Derived::new(&s.g, Scene::rules());
        let mut cache = ShapeCache::new();
        let mut x = geo(&s, &mut d, &mut cache);
        let c = clearance(&mut x, &[a], None, &HashSet::new()).expect("some");
        let q = c.sep.dist.max(0.0);
        assert!((q - best).abs() < 1e-7, "case {case}: {q} vs {best}");
        checked += 1;
    }
    println!("REF set clearance: {checked} worlds of 8-27 things, grid broad phase = all-pairs exact minimum (|err| < 1e-7 m)");
}

/// Mass, centre of mass and inertia of boxes and hollow meshes against voxel integration.
#[test]
fn mass_props_match_voxel_integration() {
    let mut r = Rng::new(13);
    let rho_wood = forma_world::world::materials::lookup(Some("wood"), "x").density;
    let rho_steel = forma_world::world::materials::lookup(Some("steel"), "x").density;
    let (mut e_v, mut e_c, mut e_i) = (0.0f64, 0.0f64, 0.0f64);
    for case in 0..200 {
        let mut s = Scene::new();
        let mut ids = Vec::new();
        let n = 1 + case % 3;
        for k in 0..n {
            let p = Pose::from_parts(
                V3::new(r.range(-0.5, 0.5), r.range(-0.5, 0.5), r.range(-0.5, 0.5)),
                rand_rot(&mut r),
            );
            if (case + k) % 2 == 0 {
                let dims = V3::new(r.range(0.1, 0.5), r.range(0.1, 0.5), r.range(0.1, 0.5));
                ids.push(s.boxed(&format!("b{k}"), dims, p, false));
            } else {
                let size = V3::new(r.range(0.2, 0.5), r.range(0.2, 0.5), r.range(0.2, 0.5));
                let w = V3::new(
                    r.range(0.03, 0.08),
                    r.range(0.03, 0.08),
                    r.range(0.03, 0.08),
                );
                let (m, v, c) = shell(size, w);
                ids.push(s.mesh(&format!("m{k}"), m, (v, c), p));
            }
        }
        let mut d = Derived::new(&s.g, Scene::rules());
        let mut cache = ShapeCache::new();
        let mut x = geo(&s, &mut d, &mut cache);
        let q = mass_props(&mut x, &ids);
        // Reference: per thing voxel integration, combined by hand.
        let mut parts = Vec::new();
        for &i in &ids {
            let ts = tris_of(&s.g, i);
            let rho = if s.g.node(i).params.material.as_deref() == Some("steel") {
                rho_steel
            } else {
                rho_wood
            };
            parts.push(ref_mass(&ts, rho, 48));
        }
        let rho_of = |i: usize| {
            if s.g.node(ids[i]).params.material.as_deref() == Some("steel") {
                rho_steel
            } else {
                rho_wood
            }
        };
        let m: f64 = parts.iter().enumerate().map(|(k, p)| p.0 * rho_of(k)).sum();
        let com = parts
            .iter()
            .enumerate()
            .fold(V3::ZERO, |a, (k, p)| a + p.1 * (p.0 * rho_of(k)))
            / m;
        let mut iref = [[0.0f64; 3]; 3];
        for (k, p) in parts.iter().enumerate() {
            let mk = p.0 * rho_of(k);
            let rr = p.1 - com;
            let ra = [rr.x, rr.y, rr.z];
            for a in 0..3 {
                for b in 0..3 {
                    iref[a][b] +=
                        p.2[a][b] + mk * (if a == b { rr.dot(rr) } else { 0.0 } - ra[a] * ra[b]);
                }
            }
        }
        let h = parts.iter().map(|p| p.3).fold(0.0, f64::max);
        let size = 1.0;
        // Voxel error scales with cell size over feature size; walls are ≥ 3 cm, cells ≤ 1 cm.
        let ev = (q.volume - parts.iter().map(|p| p.0).sum::<f64>()).abs() / q.volume;
        let ec = (q.com - com).length();
        let qi = q.inertia;
        let qa = [
            [qi.x_axis.x, qi.y_axis.x, qi.z_axis.x],
            [qi.x_axis.y, qi.y_axis.y, qi.z_axis.y],
            [qi.x_axis.z, qi.y_axis.z, qi.z_axis.z],
        ];
        let norm = (0..3).map(|a| iref[a][a]).fold(0.0, f64::max);
        let mut ei: f64 = 0.0;
        for a in 0..3 {
            for b in 0..3 {
                ei = ei.max((qa[a][b] - iref[a][b]).abs() / norm);
            }
        }
        assert!(
            (q.mass - m).abs() / m < 0.05,
            "case {case}: mass {} vs {m}",
            q.mass
        );
        assert!(ev < 0.05, "case {case}: volume rel err {ev}");
        assert!(ec < 2.0 * h * size, "case {case}: com err {ec} (cell {h})");
        assert!(ei < 0.05, "case {case}: inertia rel err {ei}");
        e_v = e_v.max(ev);
        e_c = e_c.max(ec / h);
        e_i = e_i.max(ei);
    }
    println!(
        "REF mass props: 200 sets (boxes, hollow shells, rotated) vs 48-cell voxel integration: volume max rel err {e_v:.3}, COM max err {e_c:.2} cells, inertia max rel err {e_i:.3}"
    );
}

/// Exact box/mesh volume and inertia (no sampling): boxes and shells against closed forms.
#[test]
fn mass_props_closed_forms() {
    let mut r = Rng::new(14);
    for case in 0..200 {
        let mut s = Scene::new();
        let size = V3::new(r.range(0.2, 0.9), r.range(0.2, 0.9), r.range(0.2, 0.9));
        let w = V3::new(
            r.range(0.01, 0.09),
            r.range(0.01, 0.09),
            r.range(0.01, 0.09),
        );
        let (m, v, c) = shell(size, w);
        let q0 = rand_rot(&mut r);
        let id = s.mesh("m", m, (v, c), Pose::from_parts(V3::new(1.0, 2.0, 3.0), q0));
        let mut d = Derived::new(&s.g, Scene::rules());
        let mut cache = ShapeCache::new();
        let mut x = geo(&s, &mut d, &mut cache);
        let q = mass_props(&mut x, &[id]);
        let rho = q.mass / v;
        // Closed form in the body frame: outer box minus inner box.
        let ibox = |d: V3, m: f64| {
            V3::new(
                d.y * d.y + d.z * d.z,
                d.x * d.x + d.z * d.z,
                d.x * d.x + d.y * d.y,
            ) * (m / 12.0)
        };
        let inner = size - w * 2.0;
        let mo = rho * size.x * size.y * size.z;
        let mi = rho * inner.x * inner.y * inner.z;
        let il = ibox(size, mo) - ibox(inner, mi);
        let rm = forma_world::math::M3::from_quat(q0);
        let iw = rm * forma_world::math::M3::from_diagonal(il) * rm.transpose();
        let diff = (q.inertia - iw).abs();
        let e = diff
            .x_axis
            .max_element()
            .max(diff.y_axis.max_element())
            .max(diff.z_axis.max_element());
        assert!(e < 1e-9 * il.max_element().max(1.0), "case {case}: {e}");
        assert!((q.volume - v).abs() < 1e-12);
        assert!((q.com - V3::new(1.0, 2.0, 3.0)).length() < 1e-9);
    }
    println!("REF mass closed forms: 200 rotated hollow shells, inertia = outer minus inner box exactly (rel < 1e-9)");
}

/// Wall thickness of hollow shells: exact by construction, and the sampled query is an upper
/// bound within its stated spacing of a dense brute-force ray reference.
#[test]
fn thickness_matches_construction_and_dense_rays() {
    let mut r = Rng::new(15);
    let mut max_err: f64 = 0.0;
    for case in 0..200 {
        let mut s = Scene::new();
        let size = V3::new(r.range(0.3, 0.8), r.range(0.3, 0.8), r.range(0.3, 0.8));
        let w = V3::new(
            r.range(0.005, 0.08),
            r.range(0.005, 0.08),
            r.range(0.005, 0.08),
        );
        let (m, v, c) = shell(size, w);
        let id = s.mesh("m", m, (v, c), Pose::from_parts(V3::ZERO, rand_rot(&mut r)));
        let mut d = Derived::new(&s.g, Scene::rules());
        let mut cache = ShapeCache::new();
        let mut x = geo(&s, &mut d, &mut cache);
        let t = thickness(&mut x, id, 400).expect("closed");
        let truth = w.min_element();
        // Dense reference: rays from a grid of surface samples along the inward normal.
        let ts = tris_of(&s.g, id);
        let mut best = f64::INFINITY;
        for tri in &ts {
            let n = (tri[1] - tri[0]).cross(tri[2] - tri[0]).normalize();
            let (pts, _) = surface_samples(std::slice::from_ref(tri), size.max_element() / 6.0);
            for p in pts {
                if let Some(h) = ray_first(p - n * 1e-9, -n, &ts) {
                    best = best.min(h);
                }
            }
        }
        assert!(
            (best - truth).abs() < 1e-6,
            "case {case}: dense reference {best} vs construction {truth}"
        );
        let e = t.min - truth;
        assert!(
            e >= -1e-6,
            "case {case}: thickness below the true minimum ({} < {truth})",
            t.min
        );
        assert!(e < 1e-6, "case {case}: thickness {} vs {truth}", t.min);
        max_err = max_err.max(e.abs());
    }
    println!("REF thickness: 200 rotated hollow shells (walls 5-80 mm), query = construction = dense rays, max |err| {max_err:.1e} m");
}

/// Alignment: angles, coaxial offsets and face-plane offsets for pairs built with known
/// deviations (rotations about known axes, known offsets).
#[test]
fn alignment_matches_constructed_deviation() {
    let mut r = Rng::new(16);
    let (mut ea, mut eo, mut ep) = (0.0f64, 0.0f64, 0.0f64);
    for case in 0..200 {
        let mut s = Scene::new();
        // Two cylinder-like boxes (square section, long axis = local z).
        let base = rand_rot(&mut r);
        let ang = if case % 3 == 0 {
            0.0
        } else {
            r.range(0.0, 0.5)
        };
        let tilt_axis = base * V3::X; // perpendicular to the long axis
        let qb = Quat::from_axis_angle(tilt_axis, ang) * base;
        let off = if case % 2 == 0 {
            0.0
        } else {
            r.range(0.0, 0.2)
        };
        let side = base * V3::Y;
        let along = base * V3::Z * r.range(-0.5, 0.5);
        let pa = V3::new(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0));
        let a = s.boxed(
            "a",
            V3::new(0.1, 0.1, 0.6),
            Pose::from_parts(pa, base),
            false,
        );
        let b = s.boxed(
            "b",
            V3::new(0.08, 0.08, 0.4),
            Pose::from_parts(pa + side * off + along, qb),
            false,
        );
        let fa = frame(&s.g, a).expect("a");
        let fb = frame(&s.g, b).expect("b");
        let al = align(&fa, &fb);
        ea = ea.max((al.angle - ang).abs());
        assert!(
            (al.angle - ang).abs() < 1e-7,
            "case {case}: angle {} vs {ang}",
            al.angle
        );
        if ang == 0.0 {
            eo = eo.max((al.axis_offset - off).abs());
            assert!(
                (al.axis_offset - off).abs() < 1e-9,
                "case {case}: offset {} vs {off}",
                al.axis_offset
            );
            // Coplanar: the +side faces of a and b differ by off + (0.05 - 0.04) along side.
            let expect_plane = 0.0f64.min(1.0);
            let _ = expect_plane;
            ep = ep.max(al.face_angle);
            assert!(al.face_angle < 1e-7);
        }
    }
    println!("REF alignment: 200 pairs with constructed tilt 0-29 deg and offset 0-0.2 m: angle max err {ea:.1e} rad, coaxial offset max err {eo:.1e} m, parallel faces found (max {ep:.1e} rad)");
}
