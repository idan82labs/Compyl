//! Relation queries against independent references (≥ 200 seeded cases each): load shares
//! on supports, between, walkway corridors, door swings, reach, inside.
//! Run with `--nocapture` for the `REF` summary lines.

mod query_ref;

use std::collections::HashSet;

use forma_world::graph::derive::Derived;
use forma_world::math::{Pose, Quat, V3};
use forma_world::query::measure::Geo;
use forma_world::query::relate;
use forma_world::query::shape::{solid, ShapeCache};
use forma_world::rng::Rng;
use query_ref::*;

fn solve3(m: [[f64; 3]; 3], b: [f64; 3]) -> [f64; 3] {
    // Gaussian elimination with partial pivoting.
    let mut a = [[0.0; 4]; 3];
    for i in 0..3 {
        a[i][..3].copy_from_slice(&m[i]);
        a[i][3] = b[i];
    }
    for c in 0..3 {
        let p = (c..3)
            .max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))
            .expect("rows");
        a.swap(c, p);
        let pivot = a[c];
        for (r, row) in a.iter_mut().enumerate() {
            if r != c && pivot[c].abs() > 1e-300 {
                let f = row[c] / pivot[c];
                for k in c..4 {
                    row[k] -= f * pivot[k];
                }
            }
        }
    }
    [a[0][3] / a[0][0], a[1][3] / a[1][1], a[2][3] / a[2][2]]
}

/// Reference load shares: elastic foundation by midpoint integration over each patch.
fn ref_shares(patches: &[([f64; 2], [f64; 2])], q: [f64; 2], k: usize) -> Vec<f64> {
    let mut active: Vec<bool> = vec![true; patches.len()];
    loop {
        let mut pts: Vec<(usize, f64, f64, f64)> = Vec::new();
        for (i, (lo, hi)) in patches.iter().enumerate() {
            if !active[i] {
                continue;
            }
            let (dx, dy) = ((hi[0] - lo[0]) / k as f64, (hi[1] - lo[1]) / k as f64);
            for a in 0..k {
                for b in 0..k {
                    pts.push((
                        i,
                        lo[0] + (a as f64 + 0.5) * dx - q[0],
                        lo[1] + (b as f64 + 0.5) * dy - q[1],
                        dx * dy,
                    ));
                }
            }
        }
        let mut m = [[0.0; 3]; 3];
        for &(_, x, y, w) in &pts {
            let f = [1.0, x, y];
            for r in 0..3 {
                for c in 0..3 {
                    m[r][c] += w * f[r] * f[c];
                }
            }
        }
        let c = solve3(m, [1.0, 0.0, 0.0]);
        let mut f = vec![0.0; patches.len()];
        for &(i, x, y, w) in &pts {
            f[i] += w * (c[0] + c[1] * x + c[2] * y);
        }
        let neg: Vec<usize> = (0..patches.len())
            .filter(|&i| active[i] && f[i] < -1e-9)
            .collect();
        if neg.is_empty() {
            return f;
        }
        for i in neg {
            active[i] = false;
        }
    }
}

/// Load point inside the convex hull of the patch corners, by support functions over many
/// directions: returns the minimum of (max_corner n·p − n·q) (positive inside).
fn ref_hull_margin(patches: &[([f64; 2], [f64; 2])], q: [f64; 2]) -> f64 {
    let mut m = f64::INFINITY;
    for k in 0..7200 {
        let a = 2.0 * std::f64::consts::PI * k as f64 / 7200.0;
        let n = [a.cos(), a.sin()];
        let s = patches
            .iter()
            .flat_map(|(lo, hi)| {
                [
                    [lo[0], lo[1]],
                    [hi[0], lo[1]],
                    [hi[0], hi[1]],
                    [lo[0], hi[1]],
                ]
            })
            .map(|p| n[0] * p[0] + n[1] * p[1])
            .fold(f64::NEG_INFINITY, f64::max);
        m = m.min(s - (n[0] * q[0] + n[1] * q[1]));
    }
    m
}

#[test]
fn load_shares_match_elastic_foundation_reference() {
    let mut r = Rng::new(21);
    let (mut n_stable, mut n_tip, mut n_band, mut max_e) = (0, 0, 0, 0.0f64);
    for case in 0..240 {
        let mut s = Scene::new();
        s.based(
            "floor",
            V3::new(10.0, 10.0, 0.2),
            V3::new(0.0, 0.0, -0.2),
            false,
        );
        let h = 0.8;
        let np = 1 + case % 5;
        let plank = V3::new(r.range(1.0, 2.5), r.range(0.3, 0.8), 0.05);
        let pc = V3::new(r.range(-0.3, 0.3), r.range(-0.3, 0.3), h);
        let mut pillars = Vec::new();
        for k in 0..np {
            let d = V3::new(r.range(0.05, 0.25), r.range(0.05, 0.25), h);
            let at = V3::new(
                pc.x + r.range(-0.5, 0.5) * plank.x,
                pc.y + r.range(-0.45, 0.45) * plank.y,
                0.0,
            );
            pillars.push((s.based(&format!("pillar_{k}"), d, at, false), d, at));
        }
        let p = s.based("plank", plank, pc, true);
        let mut d = Derived::new(&s.g, Scene::rules());
        let mut cache = ShapeCache::new();
        let mut x = Geo {
            g: &s.g,
            d: &mut d,
            cache: &mut cache,
        };
        let (steps, _prov, stable) = relate::load_path(&mut x, p, 0.0);
        // Reference patches from raw geometry.
        let (plo, phi) = (pc - plank * 0.5, pc + plank * 0.5);
        let mut patches = Vec::new();
        let mut owners = Vec::new();
        for (id, dd, at) in &pillars {
            let (lo, hi) = (*at - *dd * 0.5, *at + *dd * 0.5);
            let a = [plo.x.max(lo.x), plo.y.max(lo.y)];
            let b = [phi.x.min(hi.x), phi.y.min(hi.y)];
            if b[0] > a[0] && b[1] > a[1] {
                patches.push((a, b));
                owners.push(*id);
            }
        }
        let q = [pc.x, pc.y];
        let margin = if patches.is_empty() {
            -1.0
        } else {
            ref_hull_margin(&patches, q)
        };
        if margin.abs() < 0.01 {
            n_band += 1;
            continue;
        }
        if margin < 0.0 {
            n_tip += 1;
            assert!(
                !stable,
                "case {case}: load outside supports by {margin} but reported stable"
            );
            continue;
        }
        n_stable += 1;
        assert!(
            stable,
            "case {case}: stable by {margin} but reported unstable"
        );
        let f = ref_shares(&patches, q, 40);
        let w = steps[0].kg;
        for (k, id) in owners.iter().enumerate() {
            let got = steps
                .iter()
                .find(|st| st.depth == 1 && st.node == *id)
                .map_or(0.0, |st| st.kg)
                / w;
            let e = (got - f[k]).abs();
            max_e = max_e.max(e);
            assert!(
                e < 2e-3,
                "case {case}: pillar {k} share {got} vs reference {}",
                f[k]
            );
        }
        // Load reaches the ground through the floor, all of it.
        let to_ground: f64 = steps.iter().filter(|st| st.ground).map(|st| st.kg).sum();
        assert!(
            (to_ground - w).abs() < 1e-6 * w,
            "case {case}: {to_ground} of {w} kg reach the ground"
        );
    }
    println!("REF load shares: 240 planks on 1-5 pillars: {n_stable} stable (shares vs 40x40 elastic-foundation integration max |err| {max_e:.1e}), {n_tip} tipping detected, {n_band} within 1 cm of the support edge not graded");
}

/// Axis-aligned box hull membership of a point: ∃ t ∈ [0,1] with p ∈ (1−t)A + tB.
fn in_hull_aabb(p: V3, a: (V3, V3), b: (V3, V3)) -> bool {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for k in 0..3 {
        // lo(t) = a.lo + t (b.lo − a.lo) <= p  and  hi(t) = a.hi + t (b.hi − a.hi) >= p
        for (base, slope, ge) in [
            (a.0[k], b.0[k] - a.0[k], false),
            (a.1[k], b.1[k] - a.1[k], true),
        ] {
            // ge=false: base + slope t <= p ; ge=true: base + slope t >= p
            let rhs = p[k] - base;
            let (s, r) = if ge { (-slope, -rhs) } else { (slope, rhs) };
            // s t <= r
            if s.abs() < 1e-15 {
                if r < 0.0 {
                    return false;
                }
            } else if s > 0.0 {
                t1 = t1.min(r / s);
            } else {
                t0 = t0.max(r / s);
            }
        }
    }
    t0 <= t1
}

#[test]
fn between_matches_hull_reference() {
    let mut r = Rng::new(22);
    let (mut yes, mut no, mut band) = (0, 0, 0);
    for case in 0..240 {
        let mut s = Scene::new();
        let da = V3::new(r.range(0.2, 0.6), r.range(0.2, 0.6), r.range(0.2, 0.6));
        let db = V3::new(r.range(0.2, 0.6), r.range(0.2, 0.6), r.range(0.2, 0.6));
        let pa = V3::new(-1.5, r.range(-0.5, 0.5), r.range(0.0, 0.5));
        let pb = V3::new(1.5, r.range(-0.5, 0.5), r.range(0.0, 0.5));
        let a = s.boxed("a", da, Pose::from_translation(pa), false);
        let b = s.boxed("b", db, Pose::from_translation(pb), false);
        let dc = V3::new(r.range(0.05, 0.3), r.range(0.05, 0.3), r.range(0.05, 0.3));
        let pcn = V3::new(r.range(-1.0, 1.0), r.range(-1.2, 1.2), r.range(-0.6, 1.0));
        let c = s.boxed("c", dc, Pose::from_translation(pcn), false);
        // Reference: sample C (grown / shrunk by 1 cm) against the exact hull membership.
        let ab = (pa - da * 0.5, pa + da * 0.5);
        let bb = (pb - db * 0.5, pb + db * 0.5);
        let any_in = |half: V3| {
            let n = 7;
            (0..n * n * n).any(|k| {
                let (i, j, l) = (k % n, (k / n) % n, k / (n * n));
                let f = |t: usize| t as f64 / (n - 1) as f64 * 2.0 - 1.0;
                in_hull_aabb(
                    pcn + V3::new(half.x * f(i), half.y * f(j), half.z * f(l)),
                    ab,
                    bb,
                )
            })
        };
        let shrunk = any_in((dc * 0.5 - V3::splat(0.01)).max(V3::ZERO));
        let grown = any_in(dc * 0.5 + V3::splat(0.01));
        let mut d = Derived::new(&s.g, Scene::rules());
        let mut cache = ShapeCache::new();
        let mut x = Geo {
            g: &s.g,
            d: &mut d,
            cache: &mut cache,
        };
        let got = relate::between(&mut x, &[a], &[b], 0.005);
        let found = got.iter().any(|g| g.0 == c);
        if shrunk {
            yes += 1;
            assert!(found, "case {case}: c clearly between, not reported");
        } else if !grown {
            no += 1;
            assert!(!found, "case {case}: c clearly outside, reported");
        } else {
            band += 1;
        }
    }
    println!("REF between: 240 cases vs exact hull membership of samples: {yes} between, {no} not, {band} within the 1 cm band not graded");
}

#[test]
fn corridor_and_door_match_sat_reference() {
    let mut r = Rng::new(23);
    let (mut yes, mut no, mut band) = (0, 0, 0);
    for case in 0..220 {
        let mut s = Scene::new();
        s.based(
            "floor",
            V3::new(20.0, 20.0, 0.2),
            V3::new(0.0, 0.0, -0.2),
            false,
        );
        let a = s.based("a", V3::new(0.4, 0.4, 0.8), V3::new(-3.0, 0.0, 0.0), false);
        let ang = r.range(-0.6, 0.6);
        let end = V3::new(3.0 * ang.cos() * 1.0 + 0.0, 3.0 * ang.sin(), 0.0);
        let b = s.based("b", V3::new(0.4, 0.4, 0.8), end, false);
        let dc = V3::new(r.range(0.1, 0.6), r.range(0.1, 0.6), r.range(0.1, 1.0));
        let cpos = V3::new(
            r.range(-2.0, 2.0),
            r.range(-1.5, 1.5),
            dc.z * 0.5 + r.range(0.0, 0.3),
        );
        let c = s.boxed(
            "c",
            dc,
            Pose::from_parts(cpos, Quat::from_rotation_z(r.range(0.0, 3.0))),
            false,
        );
        let width = r.range(0.6, 1.2);
        let mut d = Derived::new(&s.g, Scene::rules());
        let mut cache = ShapeCache::new();
        let mut x = Geo {
            g: &s.g,
            d: &mut d,
            cache: &mut cache,
        };
        let pts = [V3::new(-3.0, 0.0, 0.0), end];
        let ex: HashSet<_> = [a, b].into_iter().collect();
        let got = relate::corridor(&mut x, &pts, width, 2.0, &ex);
        let found = got.iter().any(|g| g.id == c);
        // Reference corridor box: from a's centre to b's centre (horizontal), 2 cm above the
        // floor, 2 m high, as an oriented box; SAT depth against c.
        let (p0, p1) = (V3::new(-3.0, 0.0, 0.0), end);
        let axis = (p1 - p0).normalize();
        let side = V3::Z.cross(axis);
        let mid = (p0 + p1) * 0.5 + V3::new(0.0, 0.0, 1.02);
        let half = V3::new((p1 - p0).length() * 0.5, width * 0.5, 1.0);
        let rot = Quat::from_mat3(&forma_world::math::M3::from_cols(axis, side, V3::Z));
        let mut s2 = Scene::new();
        let corr = s2.boxed("k", half * 2.0, Pose::from_parts(mid, rot), false);
        let depth = ref_mtd_sat(&tris_of(&s2.g, corr), &tris_of(&s.g, c));
        if depth > 0.005 {
            yes += 1;
            assert!(found, "case {case}: c intrudes {depth} m, not reported");
        } else if depth < -0.005 {
            no += 1;
            assert!(!found, "case {case}: c outside by {} m, reported", -depth);
        } else {
            band += 1;
        }
    }
    println!("REF corridor: 220 cases vs exact SAT on the corridor box: {yes} blocking, {no} clear, {band} within 5 mm not graded");

    // Door: one wall with a doorway and a leaf; things placed around; reference swings the leaf
    // every 0.25 deg and uses SAT depth.
    let (mut dy, mut dn, mut db) = (0, 0, 0);
    for case in 0..200 {
        let mut s = Scene::new();
        s.based(
            "floor",
            V3::new(20.0, 20.0, 0.2),
            V3::new(0.0, 0.0, -0.2),
            false,
        );
        let door = s.based(
            "door",
            V3::new(0.9, 0.05, 2.0),
            V3::new(0.0, 0.0, 0.0),
            false,
        );
        s.based(
            "wall_a",
            V3::new(2.0, 0.1, 2.5),
            V3::new(-1.45, 0.0, 0.0),
            false,
        );
        s.based(
            "wall_b",
            V3::new(2.0, 0.1, 2.5),
            V3::new(1.45, 0.0, 0.0),
            false,
        );
        let dc = V3::new(r.range(0.1, 0.5), r.range(0.1, 0.5), r.range(0.3, 1.0));
        let cpos = V3::new(r.range(-1.2, 1.2), r.range(-1.2, 1.2), 0.0);
        if cpos.y.abs() < dc.y * 0.5 + 0.06 {
            continue;
        }
        let c = s.based("c", dc, cpos, false);
        let mut d = Derived::new(&s.g, Scene::rules());
        let mut cache = ShapeCache::new();
        let mut x = Geo {
            g: &s.g,
            d: &mut d,
            cache: &mut cache,
        };
        let step = 2f64.to_radians();
        let (sw, chord) =
            relate::door_swing(&mut x, door, std::f64::consts::FRAC_PI_2, step).expect("leaf");
        let leaf = tris_of(&s.g, door);
        let ct = tris_of(&s.g, c);
        for sg in &sw {
            let hinge = V3::new(if sg.hinge_plus { 0.45 } else { -0.45 }, 0.0, 0.0);
            let side = if sg.side_plus { 1.0 } else { -1.0 };
            let mut best = f64::NEG_INFINITY;
            // Far from the hinge circle: clear without sweeping (horizontal box distance).
            let cl = (cpos.x - dc.x / 2.0 - hinge.x)
                .max(hinge.x - cpos.x - dc.x / 2.0)
                .max(0.0);
            let cw = (cpos.y.abs() - dc.y / 2.0).max(0.0);
            let far = (cl * cl + cw * cw).sqrt() - 0.9 - 0.04;
            if far > 0.01 {
                best = -far;
            }
            for k in (0..=360).filter(|_| far <= 0.01) {
                let a0 = std::f64::consts::FRAC_PI_2 * k as f64 / 360.0;
                // Rotation that moves the free end towards `side`.
                let free = V3::new(-hinge.x.signum(), 0.0, 0.0);
                let sg_ = if V3::Z.cross(free).y * side >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                let rot = Quat::from_rotation_z(sg_ * a0);
                let lt: Vec<Tri> = leaf
                    .iter()
                    .map(|t| t.map(|p| hinge + rot * (p - hinge)))
                    .collect();
                best = best.max(ref_mtd_sat(&lt, &ct));
            }
            let found = sg.blocks.iter().any(|b| b.id == c);
            if best > chord + 0.002 {
                dy += 1;
                assert!(
                    found,
                    "case {case}: door swing hits c by {best} m, not reported"
                );
            } else if best < -0.002 {
                dn += 1;
                assert!(
                    !found,
                    "case {case}: door swing clears c by {} m, reported",
                    -best
                );
            } else {
                db += 1;
            }
        }
    }
    println!("REF door swing: {} swings vs 0.25 deg SAT sweep: {dy} blocked, {dn} clear, {db} within the chord band not graded", dy + dn + db);
}

#[test]
fn reach_matches_sampled_reference() {
    let mut r = Rng::new(24);
    let mut max_e: f64 = 0.0;
    for case in 0..220 {
        let mut s = Scene::new();
        s.based(
            "floor",
            V3::new(20.0, 20.0, 0.2),
            V3::new(0.0, 0.0, -0.2),
            false,
        );
        let region = s.based(
            "mat",
            V3::new(r.range(0.2, 1.0), r.range(0.2, 1.0), 0.01),
            V3::ZERO,
            false,
        );
        let dt = V3::new(r.range(0.05, 0.4), r.range(0.05, 0.4), r.range(0.05, 0.4));
        let pt = V3::new(r.range(-1.5, 1.5), r.range(-1.5, 1.5), r.range(0.0, 2.5));
        let t = s.boxed("t", dt, Pose::from_parts(pt, rand_rot(&mut r)), false);
        let mut d = Derived::new(&s.g, Scene::rules());
        let (lo, hi) = forma_world::query::shape::world_bounds(&d, region).expect("mat");
        let mut cache = ShapeCache::new();
        let mut x = Geo {
            g: &s.g,
            d: &mut d,
            cache: &mut cache,
        };
        let (m, _, _) = relate::reach(&mut x, t, lo, hi, 1.45, 0.7).expect("reach");
        // Reference: shoulder grid over the region at floor + 1.45 m, exact distance to the
        // target's triangles; the grid spacing bounds the error.
        let ts = tris_of(&s.g, t);
        let n = 30;
        let mut best = f64::INFINITY;
        for i in 0..=n {
            for j in 0..=n {
                let p = V3::new(
                    lo.x + (hi.x - lo.x) * i as f64 / n as f64,
                    lo.y + (hi.y - lo.y) * j as f64 / n as f64,
                    lo.z + 1.45,
                );
                let inside_t = inside(p, &ts);
                best = best.min(if inside_t { 0.0 } else { dist_to_tris(p, &ts) });
            }
        }
        let spacing = ((hi.x - lo.x).powi(2) + (hi.y - lo.y).powi(2)).sqrt() / n as f64;
        let qd = 0.7 - m;
        let e = best - qd.max(0.0);
        assert!(
            e >= -1e-7 && e <= spacing + 1e-7,
            "case {case}: query {qd} vs grid {best} (spacing {spacing})"
        );
        max_e = max_e.max(e / spacing.max(1e-12));
    }
    println!("REF reach: 220 targets vs exact distance from a 31x31 shoulder grid: query within the grid bound (max {max_e:.2} of the spacing)");
}

#[test]
fn inside_matches_ray_reference() {
    let mut r = Rng::new(25);
    let (mut full, mut part, mut out) = (0, 0, 0);
    for case in 0..200 {
        let mut s = Scene::new();
        let size = V3::new(r.range(0.6, 1.2), r.range(0.6, 1.2), r.range(0.6, 1.2));
        let (m, v, c) = shell(size, V3::splat(0.03));
        let cab = s.mesh("cabinet", m, (v, c), Pose::from_translation(V3::ZERO));
        let dt = V3::new(r.range(0.05, 0.3), r.range(0.05, 0.3), r.range(0.05, 0.3));
        let pt = V3::new(r.range(-0.9, 0.9), r.range(-0.9, 0.9), r.range(-0.9, 0.9)) * 0.6;
        let t = s.boxed("t", dt, Pose::from_translation(pt), false);
        let mut d = Derived::new(&s.g, Scene::rules());
        let mut cache = ShapeCache::new();
        let so = solid(&s.g, &mut cache, cab).expect("cab");
        let si = solid(&s.g, &mut cache, t).expect("t");
        let _ = &mut d;
        let f = relate::inside_frac(&si, &so).expect("closed");
        // Reference: the 8 corners against the outer box (cavity counts as inside).
        let h = size * 0.5;
        let corners: Vec<V3> = (0..8)
            .map(|k| {
                pt + V3::new(
                    if k & 1 == 0 { -dt.x } else { dt.x },
                    if k & 2 == 0 { -dt.y } else { dt.y },
                    if k & 4 == 0 { -dt.z } else { dt.z },
                ) * 0.5
            })
            .collect();
        let k = corners
            .iter()
            .filter(|p| p.x.abs() <= h.x && p.y.abs() <= h.y && p.z.abs() <= h.z)
            .count();
        assert!(
            (f - k as f64 / 8.0).abs() < 1e-12,
            "case {case}: {f} vs {}",
            k as f64 / 8.0
        );
        match k {
            8 => full += 1,
            0 => out += 1,
            _ => part += 1,
        }
    }
    println!("REF inside: 200 boxes vs a hollow cabinet (cavity counts): {full} fully inside, {part} partly, {out} outside, all equal to the corner reference");
}
