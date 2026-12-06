//! Measure queries: distance and clearance (with witness points), angle and alignment,
//! wall thickness, mass, centre of mass, inertia, volume, bounding and oriented sizes.
//!
//! Every result carries a [`Prov`]: closed forms on boxes and separated meshes are exact;
//! ray-sampled wall thickness states its sampling; penetration depth of meshes is estimated.

use std::collections::HashSet;

use super::fmt::Prov;
use super::shape::{
    aabb_gap, flat_things, near_box, sep, solid, world_bounds, Form, Sep, ShapeCache, Solid,
};
use crate::graph::derive::{is_thing, Derived};
use crate::graph::store::{Graph, NodeId};
use crate::math::{Pose, M3, V3};
use crate::rng::Rng;

/// The geometric context of a query.
pub struct Geo<'a> {
    pub g: &'a Graph,
    pub d: &'a mut Derived,
    pub cache: &'a mut ShapeCache,
}

impl Geo<'_> {
    pub fn solid(&mut self, id: NodeId) -> Option<Solid> {
        solid(self.g, self.cache, id)
    }
}

/// Minimum separation between two sets, with its witnesses.
#[derive(Clone, Copy, Debug)]
pub struct Clear {
    pub a: NodeId,
    pub b: NodeId,
    pub sep: Sep,
    /// Exact pair evaluations done (broad phase pruned the rest).
    pub pairs: usize,
}

/// Brute-force pair limit before switching to the grid broad phase.
const PAIR_LIMIT: usize = 4096;

/// Clearance between `a` and `b` (sets of things). With `b = None`, against every other
/// thing in the world except members of `a` and the things in `skip`.
pub fn clearance(
    x: &mut Geo,
    a: &[NodeId],
    b: Option<&[NodeId]>,
    skip: &HashSet<NodeId>,
) -> Option<Clear> {
    let a_set: HashSet<NodeId> = a.iter().copied().collect();
    let sa: Vec<Solid> = a.iter().filter_map(|&i| x.solid(i)).collect();
    if sa.is_empty() {
        return None;
    }
    let mut best: Option<Clear> = None;
    let mut pairs = 0usize;
    match b {
        Some(b) if a.len().saturating_mul(b.len()) <= PAIR_LIMIT => {
            let sb: Vec<Solid> = b
                .iter()
                .filter(|i| !a_set.contains(i) && !skip.contains(i))
                .filter_map(|&i| x.solid(i))
                .collect();
            let ab: Vec<(V3, V3)> = sa.iter().map(Solid::aabb).collect();
            let bb: Vec<(V3, V3)> = sb.iter().map(Solid::aabb).collect();
            let mut cand: Vec<(f64, usize, usize)> = Vec::new();
            for (i, ba) in ab.iter().enumerate() {
                for (j, bj) in bb.iter().enumerate() {
                    cand.push((aabb_gap(*ba, *bj), i, j));
                }
            }
            cand.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.cmp(&q.1)).then(p.2.cmp(&q.2)));
            for (lb, i, j) in cand {
                if best.is_some_and(|c| lb > c.sep.dist.max(0.0)) {
                    break;
                }
                let s = sep(&sa[i], &sb[j]);
                pairs += 1;
                if best.is_none_or(|c| s.dist < c.sep.dist) {
                    best = Some(Clear {
                        a: sa[i].id,
                        b: sb[j].id,
                        sep: s,
                        pairs: 0,
                    });
                }
            }
        }
        _ => {
            let filter: Option<HashSet<NodeId>> = b.map(|v| v.iter().copied().collect());
            let flat = flat_things(x.g, x.d);
            for s in &sa {
                let ab = s.aabb();
                let mut r: f64 = 0.25;
                loop {
                    let bound = best.map_or(f64::INFINITY, |c| c.sep.dist);
                    let rr = r.min(bound.max(0.0) + 1e-6).max(1e-6);
                    let mut near = near_box(x.d, ab.0, ab.1, rr);
                    near.extend(
                        flat.iter()
                            .filter(|(_, bb)| aabb_gap(ab, *bb) <= rr)
                            .map(|f| f.0),
                    );
                    near.sort();
                    near.dedup();
                    let mut cand: Vec<(f64, NodeId)> = near
                        .into_iter()
                        .filter(|i| {
                            !a_set.contains(i)
                                && !skip.contains(i)
                                && filter.as_ref().is_none_or(|f| f.contains(i))
                        })
                        .filter_map(|i| world_bounds(x.d, i).map(|bb| (aabb_gap(ab, bb), i)))
                        .collect();
                    cand.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.cmp(&q.1)));
                    for (lb, i) in cand {
                        if best.is_some_and(|c| lb > c.sep.dist.max(0.0)) {
                            break;
                        }
                        let Some(o) = x.solid(i) else { continue };
                        let sp = sep(s, &o);
                        pairs += 1;
                        if best.is_none_or(|c| sp.dist < c.sep.dist) {
                            best = Some(Clear {
                                a: s.id,
                                b: i,
                                sep: sp,
                                pairs: 0,
                            });
                        }
                    }
                    let bound = best.map_or(f64::INFINITY, |c| c.sep.dist);
                    // Everything nearer than `r` was examined; done when the best is within.
                    if bound <= r || r > 1e4 {
                        break;
                    }
                    r *= 4.0;
                }
            }
        }
    }
    best.map(|mut c| {
        c.pairs = pairs;
        c
    })
}

/// An oriented frame of a thing: centre, unit axes, half extents along them.
#[derive(Clone, Copy, Debug)]
pub struct Frame3 {
    pub c: V3,
    pub axes: [V3; 3],
    pub half: V3,
}

/// The thing's own-frame box (part geometry bounds, scaled, posed).
pub fn frame(g: &Graph, id: NodeId) -> Option<Frame3> {
    let ge = g.geom(id)?;
    let p = &g.node(id).params;
    let s = p.scale;
    let c = p.pose.transform_point((ge.lo + ge.hi) * 0.5 * s);
    let q = p.pose.rotation;
    Some(Frame3 {
        c,
        axes: [q * V3::X, q * V3::Y, q * V3::Z],
        half: ((ge.hi - ge.lo) * 0.5 * s).abs(),
    })
}

/// The principal axis of a frame: the axis whose extent differs most from the other two
/// (a cylinder's axis, a rod's length). `unique` when the other two agree within 2 %.
pub fn principal_axis(f: &Frame3) -> (V3, bool) {
    let h = [f.half.x, f.half.y, f.half.z];
    let mut best = (0usize, -1.0f64, false);
    for k in 0..3 {
        let (a, b) = (h[(k + 1) % 3], h[(k + 2) % 3]);
        let pair = (a - b).abs() <= 0.02 * a.max(b).max(1e-12);
        let diff = ((h[k] - a).abs()).min((h[k] - b).abs());
        let score = diff + if pair { 1e6 } else { 0.0 };
        if score > best.1 {
            best = (k, score, pair);
        }
    }
    (f.axes[best.0], best.2)
}

/// Alignment of two things.
#[derive(Clone, Copy, Debug)]
pub struct Align {
    /// Angle between principal axes, 0..90 deg (rad).
    pub angle: f64,
    /// Deviation from parallel and from perpendicular (rad).
    pub par_dev: f64,
    pub perp_dev: f64,
    /// Distance between the two principal axis lines (m) — coaxial when ~0 and parallel.
    pub axis_offset: f64,
    /// Closest point on b's axis line to a's centre minus a's centre, projected off-axis:
    /// moving b by `-coax_fix` makes the axes coincide (when parallel).
    pub coax_fix: V3,
    /// Best pair of same-direction faces: angle between normals and plane offset.
    pub face_angle: f64,
    pub plane_offset: f64,
    /// Unit normal of that face of a.
    pub face_normal: V3,
}

pub fn align(fa: &Frame3, fb: &Frame3) -> Align {
    let (ua, _) = principal_axis(fa);
    let (ub, _) = principal_axis(fb);
    let c = ua.dot(ub).abs().min(1.0);
    let angle = c.acos();
    let par_dev = angle;
    let perp_dev = (std::f64::consts::FRAC_PI_2 - angle).abs();
    // Distance between the lines (ca + t ua) and (cb + s ub).
    let w = fb.c - fa.c;
    let n = ua.cross(ub);
    let (axis_offset, coax_fix) = if n.length() < 1e-9 {
        let off = w - ua * w.dot(ua);
        (off.length(), off)
    } else {
        let nn = n.normalize();
        (w.dot(nn).abs(), nn * w.dot(nn))
    };
    // Faces: normals ±axes; pick same-direction pair with smallest angle, then offset.
    let mut best = (f64::INFINITY, f64::INFINITY, V3::Z);
    for i in 0..3 {
        for sa in [-1.0, 1.0] {
            let na = fa.axes[i] * sa;
            let pa = fa.c + na * fa.half[i];
            for j in 0..3 {
                for sb in [-1.0, 1.0] {
                    let nb = fb.axes[j] * sb;
                    let ang = na.dot(nb).clamp(-1.0, 1.0).acos();
                    let pb = fb.c + nb * fb.half[j];
                    let off = (na.dot(pb) - na.dot(pa)).abs();
                    if ang < best.0 - 1e-9 || ((ang - best.0).abs() <= 1e-9 && off < best.1) {
                        best = (ang, off, na);
                    }
                }
            }
        }
    }
    Align {
        angle,
        par_dev,
        perp_dev,
        axis_offset,
        coax_fix,
        face_angle: best.0,
        plane_offset: best.1,
        face_normal: best.2,
    }
}

/// Minimum wall thickness of a thing and where.
#[derive(Clone, Debug)]
pub struct Thick {
    pub min: f64,
    pub at: V3,
    /// Direction across the wall at `at`.
    pub dir: V3,
    pub rays: usize,
    pub prov: Prov,
}

/// Wall thickness: exact for boxes (the smallest dimension); for closed meshes the shortest
/// inward ray from `n` area-weighted seeded surface samples (an upper bound of the true
/// minimum; the sample spacing is reported as the error scale).
pub fn thickness(x: &mut Geo, id: NodeId, n: usize) -> Result<Thick, String> {
    let s = x
        .solid(id)
        .ok_or_else(|| format!("{} has no geometry", x.g.path(id)))?;
    match &s.form {
        Form::Box { half } => {
            let h = [half.x, half.y, half.z];
            let k = (0..3).min_by(|&i, &j| h[i].total_cmp(&h[j])).unwrap_or(0);
            let mut e = V3::ZERO;
            e[k] = 1.0;
            let dir = s.pose.rotation * e;
            Ok(Thick {
                min: 2.0 * h[k],
                at: s.pose.translation,
                dir,
                rays: 0,
                prov: Prov::Exact,
            })
        }
        Form::Mesh { closed, .. } => {
            if !closed {
                return Err(format!(
                    "{} is an open mesh: thickness needs a closed solid",
                    x.g.path(id)
                ));
            }
            let tris = s.tris();
            let areas: Vec<f64> = tris
                .iter()
                .map(|t| 0.5 * (t[1] - t[0]).cross(t[2] - t[0]).length())
                .collect();
            let total: f64 = areas.iter().sum();
            if total <= 0.0 {
                return Err("degenerate mesh".into());
            }
            let ge_hash = x.g.geom(id).map_or(0, |g| g.hash);
            let mut rng = Rng::stream(ge_hash, 0x7417);
            let mut cum = Vec::with_capacity(areas.len());
            let mut acc = 0.0;
            for a in &areas {
                acc += a;
                cum.push(acc);
            }
            let mut best = (f64::INFINITY, V3::ZERO, V3::Z);
            let diag = {
                let (lo, hi) = s.aabb();
                (hi - lo).length()
            };
            let probe = |p: V3, nrm: V3, best: &mut (f64, V3, V3)| {
                let o = p - nrm * (1e-7 * diag.max(1e-3));
                if let Some(t) = s.ray(o, -nrm, diag * 2.0) {
                    if t > 1e-9 && t < best.0 {
                        *best = (t, p, -nrm);
                    }
                }
            };
            // Every triangle centroid first (no thin feature is skipped entirely), then
            // area-weighted random points.
            for t in &tris {
                let nrm = (t[1] - t[0]).cross(t[2] - t[0]).normalize_or(V3::Z);
                probe((t[0] + t[1] + t[2]) / 3.0, nrm, &mut best);
            }
            for _ in 0..n {
                let u = rng.uniform() * total;
                let k = cum.partition_point(|c| *c < u).min(tris.len() - 1);
                let t = tris[k];
                let (mut r1, mut r2) = (rng.uniform(), rng.uniform());
                if r1 + r2 > 1.0 {
                    r1 = 1.0 - r1;
                    r2 = 1.0 - r2;
                }
                let p = t[0] + (t[1] - t[0]) * r1 + (t[2] - t[0]) * r2;
                let nrm = (t[1] - t[0]).cross(t[2] - t[0]).normalize_or(V3::Z);
                probe(p, nrm, &mut best);
            }
            let spacing = (total / (n + tris.len()) as f64).sqrt();
            Ok(Thick {
                min: best.0,
                at: best.1,
                dir: best.2,
                rays: n + tris.len(),
                prov: Prov::Sampled {
                    err: spacing,
                    unit: "m",
                },
            })
        }
    }
}

/// Mass properties of a set of things about their common centre of mass (world axes).
#[derive(Clone, Debug)]
pub struct MassProps {
    pub mass: f64,
    pub com: V3,
    pub inertia: M3,
    pub volume: f64,
    pub prov: Prov,
    pub n: usize,
}

/// Unit-density mass properties of a closed triangle mesh (local frame): volume, centroid,
/// inertia about the centroid. Signed tetrahedra from the origin (exact for closed,
/// consistently oriented meshes).
pub fn mesh_unit_props(tris: &[[V3; 3]]) -> (f64, V3, M3) {
    let mut vol = 0.0;
    let mut c = V3::ZERO;
    // Second moments ∫xx, ∫yy, ∫zz, ∫xy, ∫yz, ∫zx about the origin.
    let (mut xx, mut yy, mut zz, mut xy, mut yz, mut zx) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for t in tris {
        let (a, b, d) = (t[0], t[1], t[2]);
        let v = a.dot(b.cross(d)) / 6.0;
        vol += v;
        c += (a + b + d) * (v / 4.0);
        // ∫ x_i x_j over the tetrahedron (0,a,b,d) = v/20 (Σ_k p_ki p_kj + (Σp_i)(Σp_j)).
        let s = a + b + d;
        let f =
            |i: usize, j: usize| v / 20.0 * (a[i] * a[j] + b[i] * b[j] + d[i] * d[j] + s[i] * s[j]);
        xx += f(0, 0);
        yy += f(1, 1);
        zz += f(2, 2);
        xy += f(0, 1);
        yz += f(1, 2);
        zx += f(2, 0);
    }
    if vol.abs() < 1e-18 {
        return (0.0, V3::ZERO, M3::ZERO);
    }
    let c = c / vol;
    // About the origin, then shift to the centroid.
    let io = M3::from_cols(
        V3::new(yy + zz, -xy, -zx),
        V3::new(-xy, xx + zz, -yz),
        V3::new(-zx, -yz, xx + yy),
    );
    let ic = io - shift(vol, c);
    (vol, c, ic)
}

/// Parallel-axis term `m (|r|² I − r rᵀ)`.
pub fn shift(m: f64, r: V3) -> M3 {
    let rr = r.dot(r);
    M3::from_cols(
        V3::new(rr - r.x * r.x, -r.x * r.y, -r.x * r.z),
        V3::new(-r.y * r.x, rr - r.y * r.y, -r.y * r.z),
        V3::new(-r.z * r.x, -r.z * r.y, rr - r.z * r.z),
    ) * m
}

fn rotate(i: M3, q: crate::math::Quat) -> M3 {
    let r = M3::from_quat(q);
    r * i * r.transpose()
}

/// Mass, COM, inertia and volume of things (density from the memo layer's materials).
pub fn mass_props(x: &mut Geo, ids: &[NodeId]) -> MassProps {
    let mut items: Vec<(f64, V3, M3, f64)> = Vec::new();
    let mut prov = Prov::Exact;
    for &id in ids {
        if !is_thing(x.g, id) {
            continue;
        }
        let (m, est) = {
            let l = x.d.local(x.g, id);
            (l.mass, l.mass_est)
        };
        if est {
            prov = prov.and(Prov::Est("material density"));
        }
        let Some(s) = x.solid(id) else { continue };
        let (vol, com, iw) = match &s.form {
            Form::Box { half } => {
                let (a, b, c) = (2.0 * half.x, 2.0 * half.y, 2.0 * half.z);
                let v = a * b * c;
                let il = M3::from_diagonal(V3::new(b * b + c * c, a * a + c * c, a * a + b * b))
                    * (m / 12.0);
                (v, s.pose.translation, rotate(il, s.pose.rotation))
            }
            Form::Mesh { mesh, closed } => {
                if !closed {
                    prov = prov.and(Prov::Est("open mesh"));
                }
                let lt: Vec<[V3; 3]> = mesh
                    .indices()
                    .iter()
                    .map(|t| {
                        let v = mesh.vertices();
                        [v[t[0] as usize], v[t[1] as usize], v[t[2] as usize]]
                    })
                    .collect();
                let (v, c, i1) = mesh_unit_props(&lt);
                let rho = if v.abs() > 1e-18 { m / v } else { 0.0 };
                (
                    v.abs(),
                    s.pose.transform_point(c),
                    rotate(i1 * rho, s.pose.rotation),
                )
            }
        };
        items.push((m, com, iw, vol));
    }
    let mass: f64 = items.iter().map(|t| t.0).sum();
    let com = if mass > 0.0 {
        items.iter().fold(V3::ZERO, |a, t| a + t.1 * t.0) / mass
    } else {
        V3::ZERO
    };
    let mut inertia = M3::ZERO;
    for (m, c, i, _) in &items {
        inertia += *i + shift(*m, *c - com);
    }
    MassProps {
        mass,
        com,
        inertia,
        volume: items.iter().map(|t| t.3).sum(),
        prov,
        n: items.len(),
    }
}

/// Sizes: world axis-aligned and own-frame (oriented) extents of a thing; for a set, the
/// world box of all.
pub fn sizes(x: &mut Geo, ids: &[NodeId]) -> Option<((V3, V3), Option<V3>)> {
    let mut lo = V3::splat(f64::INFINITY);
    let mut hi = V3::splat(f64::NEG_INFINITY);
    let mut any = false;
    for &id in ids {
        if let Some(s) = x.solid(id) {
            let (a, b) = s.aabb();
            lo = lo.min(a);
            hi = hi.max(b);
            any = true;
        }
    }
    if !any {
        return None;
    }
    let own = if ids.len() == 1 {
        frame(x.g, ids[0]).map(|f| f.half * 2.0)
    } else {
        None
    };
    Some(((lo, hi), own))
}

/// Pose of a frame's box (for re-use in relation queries).
pub fn frame_pose(f: &Frame3) -> Pose {
    let m = M3::from_cols(f.axes[0], f.axes[1], f.axes[2]);
    Pose::from_parts(f.c, crate::math::Quat::from_mat3(&m))
}
