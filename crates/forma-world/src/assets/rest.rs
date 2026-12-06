//! Stable resting poses, found by the physics engine.
//!
//! 1. **Candidates** (quasi-static): facets of the convex hull (coplanar hull triangles
//!    merged within 0.5°) whose plane contains the projection of the centre of mass with a
//!    margin > 1 mm. The as-authored pose is always tested.
//! 2. **Static test** (no simulation): the hull points within [`CONTACT_BAND`] of the floor
//!    span a contact polygon; when the centre of mass projects ≥ [`STATIC_MARGIN`] inside it
//!    and the tipping angle is ≥ [`STATIC_TIP_DEG`], the pose is stable and is not
//!    simulated (`how = static:margin=…,tip_deg=…`).
//! 3. **Confirmation** (only when the static test fails): each candidate (≤ 6 by margin ÷ COM height, plus the default),
//!    perturbed by [`PERTURB_DEG`] about a seeded horizontal axis, is placed 1 mm above a
//!    static floor and simulated with the `accurate` profile until at
//!    rest (≥ 0.5 s, speed < 5 mm/s for 0.25 s) or 3 s. It is stable when the down
//!    direction in the asset frame moved by ≤ [`TOL_DEG`].
//! 4. **Drops**: [`DROPS`] seeded random orientations are dropped from 3 cm and simulated
//!    to rest; final down directions within 8° of a pose count for it, others form new
//!    poses (`[simulated]`). The share of drops per pose is reported.
//!
//! Collisions use the convex hull of the mesh (on a flat floor the contact region of any
//! rigid body is a hull facet, so this is exact for the test; placement settles with the
//! same shape), with [`settle_profile`]; mass properties are the record's (density prior), friction the category
//! material against wood.

use std::sync::Arc;

use super::body::{asset_body, static_box};
use super::record::{arr, r, r3, v3, AssetRecord, RestPose, RestRec};
use crate::math::{Pose, Quat, V3};
use crate::rng::Rng;
use crate::sim::engine::{Engine, SimProfile};
use crate::types::{BodyKind, TriMeshData, World, WorldRules};
use crate::world::mass::hull_integrals;

/// Allowed change of the down direction for a stable pose, degrees.
pub const TOL_DEG: f64 = 2.0;
/// Seeded drops per asset.
pub const DROPS: usize = 12;
/// Seed of the drop orientations.
pub const SEED: u64 = 7;
/// Hull points within this of the lowest point (along the down direction) count as
/// touching the floor, metres.
pub const CONTACT_BAND: f64 = 1e-3;
/// Static test: the centre of mass must project this far inside the contact polygon,
/// metres (same as placement).
pub const STATIC_MARGIN: f64 = 5e-3;
/// Static test: and the tipping angle `atan(margin / COM height)` must be at least this,
/// degrees (a 2 m mirror on its 2.6 cm edge is balanced but not at rest in any real room).
pub const STATIC_TIP_DEG: f64 = 5.0;

/// Whether a static margin and COM height pass the static test.
pub fn statically_stable(margin: f64, com_h: f64) -> bool {
    margin >= STATIC_MARGIN && libm::atan2(margin, com_h.max(0.0)).to_degrees() >= STATIC_TIP_DEG
}

/// Static test on a flat floor for the rest with `down` (asset frame) pointing down:
/// signed distance of the projected centre of mass inside the convex hull of the touching
/// hull points (≥ 3 non-collinear, else −∞), and the COM height above the floor. No
/// simulation.
pub fn static_margin(hull: &[V3], com: V3, down: V3) -> (f64, f64) {
    use crate::oracle::poly2::{self, P2};
    let d = down.normalize();
    let low = hull.iter().map(|p| p.dot(d)).fold(f64::MIN, f64::max);
    let u = d.any_orthonormal_vector();
    let w = d.cross(u);
    let c: Vec<P2> = hull
        .iter()
        .filter(|p| p.dot(d) >= low - CONTACT_BAND)
        .map(|p| P2::new(p.dot(u), p.dot(w)))
        .collect();
    let poly = poly2::convex_hull(&c);
    let com_h = low - com.dot(d);
    if poly.len() < 3 || poly2::area(&poly).abs() < 1e-9 {
        return (f64::NEG_INFINITY, com_h);
    }
    (
        poly2::signed_distance(P2::new(com.dot(u), com.dot(w)), &poly).0,
        com_h,
    )
}

fn static_how(m: f64, h: f64) -> String {
    format!(
        "static:margin={},tip_deg={}",
        r(m, 4),
        r(libm::atan2(m, h).to_degrees(), 2)
    )
}

/// A face of the convex hull (coplanar triangles merged) with the centre of mass's margin
/// inside it and its height above it.
pub struct Facet {
    /// Outward normal (asset frame): the down direction when resting on this facet.
    pub normal: V3,
    pub margin: f64,
    pub com_h: f64,
}

/// Hull facets of `points` with their static margins for `com`.
pub fn facets(points: &[V3], com: V3) -> Vec<Facet> {
    let Some((_, hp, ht)) = hull_integrals(points) else {
        return Vec::new();
    };
    let cos_merge = 0.5f64.to_radians().cos();
    let mut groups: Vec<(V3, Vec<V3>)> = Vec::new();
    for t in &ht {
        let (a, b, c) = (hp[t[0] as usize], hp[t[1] as usize], hp[t[2] as usize]);
        let n = (b - a).cross(c - a);
        if n.length() <= 1e-15 {
            continue;
        }
        let n = n.normalize();
        match groups.iter_mut().find(|g| g.0.dot(n) >= cos_merge) {
            Some(g) => g.1.extend([a, b, c]),
            None => groups.push((n, vec![a, b, c])),
        }
    }
    let mut out = Vec::new();
    for (n, pts) in groups {
        let d = pts.iter().map(|p| p.dot(n)).fold(f64::MIN, f64::max);
        let com_h = d - com.dot(n);
        let u = n.any_orthonormal_vector();
        let w = n.cross(u);
        let p2: Vec<crate::oracle::poly2::P2> = pts
            .iter()
            .map(|p| crate::oracle::poly2::P2::new(p.dot(u), p.dot(w)))
            .collect();
        let hull = crate::oracle::poly2::convex_hull(&p2);
        let c2 = crate::oracle::poly2::P2::new(com.dot(u), com.dot(w));
        let (margin, _) = crate::oracle::poly2::signed_distance(c2, &hull);
        out.push(Facet {
            normal: n,
            margin,
            com_h,
        });
    }
    out
}

fn uniform_quat(rng: &mut Rng) -> Quat {
    let (u1, u2, u3) = (rng.uniform(), rng.uniform(), rng.uniform());
    let tau = std::f64::consts::TAU;
    Quat::from_xyzw(
        (1.0 - u1).sqrt() * (tau * u2).sin(),
        (1.0 - u1).sqrt() * (tau * u2).cos(),
        u1.sqrt() * (tau * u3).sin(),
        u1.sqrt() * (tau * u3).cos(),
    )
    .normalize()
}

/// Solver settings for asset settling: the `accurate` profile (dt 1/240 s, 4 substeps) with
/// the solver's default contact stiffness (30 Hz, static 60 Hz). Measured: with `accurate`'s
/// 60/120 Hz contacts a 0.49 kg lamp on a level base (5 cm stability margin) crept 7.2° in
/// 3 s and never slept; with 30/60 Hz it stayed within 0.02° (also with dt 1/60, 8
/// substeps); 8 substeps or dt 1/480 at 60/120 Hz did not help.
pub fn settle_profile() -> SimProfile {
    let mut p = SimProfile::accurate();
    p.contact_hz = Some(30.0);
    p.static_contact_hz = Some(60.0);
    p
}

/// Simulates the asset from orientation `q0`, its lowest proxy point `lift` above a floor.
/// Returns the final orientation, or `None` if the engine could not be built.
pub fn settle(rec: &AssetRecord, hull: &[V3], q0: Quat, lift: f64) -> Option<Quat> {
    let pts = hull;
    let low = pts.iter().map(|p| (q0 * *p).z).fold(f64::MAX, f64::min);
    if !low.is_finite() {
        return None;
    }
    let size = rec.dims.aabb.iter().fold(0.5f64, |a, &b| a.max(b)) * 4.0;
    let floor = static_box(
        "floor",
        V3::new(-size, -size, -0.1),
        V3::new(size, size, 0.0),
        "wood",
    );
    let pose = Pose::from_parts(V3::new(0.0, 0.0, lift - low), q0);
    let mut body = asset_body(
        "asset",
        rec,
        Arc::new(TriMeshData::default()),
        pose,
        BodyKind::Dynamic,
    );
    // On a flat floor the contact region of any rigid body is a facet of its convex hull,
    // so the hull is the exact collision shape for this test (and is what placement uses).
    body.collider = crate::types::ColliderShape::Convex {
        points: hull.to_vec(),
    };
    let world = World {
        rules: WorldRules::default(),
        bodies: vec![floor, body],
        characters: Vec::new(),
        fps: 24.0,
        frame_start: 1,
    };
    let prof = settle_profile();
    let mut eng = Engine::new(&world, &prof).ok()?;
    let i = eng.index_of("asset")?;
    let dt = eng.profile().dt;
    let mut quiet = 0.0;
    let mut t = 0.0;
    while t < 3.0 {
        eng.step(&[]);
        t += dt;
        let speed = eng.linvel(i).length() + eng.angvel(i).length() * 0.1;
        quiet = if speed < 5e-3 { quiet + dt } else { 0.0 };
        if t >= 0.5 && quiet >= 0.25 {
            break;
        }
    }
    Some(eng.pose(i).rotation)
}

fn down_of(q: Quat) -> V3 {
    q.inverse() * V3::new(0.0, 0.0, -1.0)
}

fn angle(a: V3, b: V3) -> f64 {
    libm::atan2(a.cross(b).length(), a.dot(b)).to_degrees()
}

/// Rotation that makes `down` (asset frame) point to −Z, yaw chosen so that the result is
/// the shortest arc.
/// Perturbation applied to every confirmation run: 1° about a seeded horizontal axis, so a
/// perfectly symmetric start cannot stay balanced on an unstable equilibrium (a light bulb
/// on its rounded tip); a true resting facet rolls back onto itself.
pub const PERTURB_DEG: f64 = 1.0;

fn perturb(q: Quat, k: u64) -> Quat {
    let mut r = Rng::stream(SEED, 1000 + k);
    let a = r.range(0.0, std::f64::consts::TAU);
    let axis = V3::new(a.cos(), a.sin(), 0.0);
    (Quat::from_axis_angle(axis, PERTURB_DEG.to_radians()) * q).normalize()
}

fn rest_quat(down: V3) -> Quat {
    Quat::from_rotation_arc(down.normalize(), V3::new(0.0, 0.0, -1.0))
}

/// Finds the stable resting poses of an asset whose record already has its collision
/// proxy and mass properties.
pub fn rest_poses(rec: &AssetRecord, hull: &[V3]) -> RestRec {
    let pts: Vec<V3> = hull.to_vec();
    let com = v3(rec.com);
    let mut cands = facets(&pts, com);
    cands.retain(|f| f.margin > 1e-3);
    cands.sort_by(|a, b| {
        (b.margin / b.com_h.max(1e-6))
            .total_cmp(&(a.margin / a.com_h.max(1e-6)))
            .then(a.normal.z.total_cmp(&b.normal.z))
    });
    let all = facets(&pts, com);
    let facet_for = |down: V3| {
        all.iter()
            .max_by(|a, b| a.normal.dot(down).total_cmp(&b.normal.dot(down)))
            .map_or((0.0, 0.0), |f| (f.margin, f.com_h))
    };
    let mut poses: Vec<RestPose> = Vec::new();
    // Default pose first.
    let down0 = V3::new(0.0, 0.0, -1.0);
    let (m0, h0) = facet_for(down0);
    // Statically stable (centre of mass well inside the contact polygon): no simulation.
    let (sm0, sh0) = static_margin(&pts, com, down0);
    let (tilt0, how0) = if statically_stable(sm0, sh0) {
        (0.0, static_how(sm0, sh0))
    } else {
        let q_def = settle(rec, hull, perturb(Quat::IDENTITY, 0), 1e-3);
        (
            q_def.map_or(180.0, |q| angle(down_of(q), down0)),
            format!("simulated:seed=0,dt={}", r(1.0 / 240.0, 6)),
        )
    };
    let default_stable = tilt0 <= TOL_DEG;
    poses.push(RestPose {
        name: "default".into(),
        down: arr(down0),
        quat: [0.0, 0.0, 0.0, 1.0],
        com_height: r(h0, 4),
        margin: r(m0, 4),
        settle_tilt_deg: r(tilt0, 2),
        drop_share: 0.0,
        how: how0,
    });
    for f in cands.iter().take(6) {
        let down = f.normal;
        if angle(down, down0) <= 8.0 {
            continue;
        }
        let q = rest_quat(down);
        let (sm, sh) = static_margin(&pts, com, down);
        let (tilt, how) = if statically_stable(sm, sh) {
            (0.0, static_how(sm, sh))
        } else {
            let Some(q1) = settle(rec, hull, perturb(q, 1 + poses.len() as u64), 1e-3) else {
                continue;
            };
            (
                angle(down_of(q1), down),
                format!("simulated:seed=0,dt={}", r(1.0 / 240.0, 6)),
            )
        };
        if tilt > TOL_DEG {
            continue;
        }
        poses.push(RestPose {
            name: String::new(),
            down: r3(arr(down), 5),
            quat: [r(q.x, 6), r(q.y, 6), r(q.z, 6), r(q.w, 6)],
            com_height: r(f.com_h, 4),
            margin: r(f.margin, 4),
            settle_tilt_deg: r(tilt, 2),
            drop_share: 0.0,
            how,
        });
    }
    let mut rng = Rng::stream(SEED, 0);
    let mut counts = vec![0usize; poses.len()];
    // Drops resting on a hull facet join that facet's pose; drops resting on a curved
    // region (no facet within 5 deg) form rolling families merged within 20 deg.
    let mut extra: Vec<(V3, usize, bool)> = Vec::new();
    for _ in 0..DROPS {
        let q = uniform_quat(&mut rng);
        let Some(q1) = settle(rec, hull, q, 0.03) else {
            continue;
        };
        let d = down_of(q1);
        let facet = all
            .iter()
            .filter(|f| f.margin > 0.0)
            .max_by(|a, b| a.normal.dot(d).total_cmp(&b.normal.dot(d)))
            .filter(|f| angle(f.normal, d) <= 5.0)
            .map(|f| f.normal);
        let (key, flat, tol): (V3, bool, f64) = match facet {
            Some(n) => (n, true, 5.0),
            None => (d, false, 20.0),
        };
        if let Some(k) = (0..poses.len()).find(|&k| angle(v3(poses[k].down), key) <= tol.max(8.0)) {
            counts[k] += 1;
        } else if let Some(e) = extra
            .iter_mut()
            .find(|e| e.2 == flat && angle(e.0, key) <= tol)
        {
            e.1 += 1;
        } else {
            extra.push((key, 1, flat));
        }
    }
    for (k, c) in counts.iter().enumerate() {
        poses[k].drop_share = r(*c as f64 / DROPS as f64, 3);
    }
    for (d, c, flat) in extra {
        let (m, h) = facet_for(d);
        let q = rest_quat(d);
        poses.push(RestPose {
            name: String::new(),
            down: r3(arr(d), 5),
            quat: [r(q.x, 6), r(q.y, 6), r(q.z, 6), r(q.w, 6)],
            com_height: r(h, 4),
            margin: r(m, 4),
            settle_tilt_deg: 0.0,
            drop_share: r(c as f64 / DROPS as f64, 3),
            how: format!(
                "simulated:seed={SEED},dt={}{}",
                r(1.0 / 240.0, 6),
                if flat { "" } else { ",rolls" }
            ),
        });
    }
    // Rolling families: single-linkage merge (20 deg) of non-default poses, keeping the
    // pose with the largest drop share (then margin) and summing shares.
    let mut merged: Vec<RestPose> = vec![poses[0].clone()];
    let mut rest: Vec<RestPose> = poses[1..].to_vec();
    rest.sort_by(|a, b| {
        b.drop_share
            .total_cmp(&a.drop_share)
            .then(b.margin.total_cmp(&a.margin))
    });
    let mut used = vec![false; rest.len()];
    for i in 0..rest.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut fam = vec![i];
        let mut k = 0;
        while k < fam.len() {
            let a = v3(rest[fam[k]].down);
            for j in 0..rest.len() {
                if !used[j] && angle(a, v3(rest[j].down)) <= 20.0 {
                    used[j] = true;
                    fam.push(j);
                }
            }
            k += 1;
        }
        let mut p = rest[i].clone();
        p.drop_share = r(fam.iter().map(|&j| rest[j].drop_share).sum(), 3);
        if fam.len() > 2 && !p.how.contains("rolls") {
            p.how.push_str(",rolls");
        }
        merged.push(p);
    }
    let mut poses = merged;
    // Unstable default stays listed (its tilt says so); others are named p1, p2, … by share.
    let (head, tail) = poses.split_at_mut(1);
    tail.sort_by(|a, b| {
        b.drop_share
            .total_cmp(&a.drop_share)
            .then(b.margin.total_cmp(&a.margin))
    });
    for (k, p) in tail.iter_mut().enumerate() {
        p.name = format!("p{}", k + 1);
    }
    let _ = head;
    RestRec {
        poses,
        default_stable,
        tol_deg: TOL_DEG,
        drops: DROPS,
        seed: SEED,
    }
}
