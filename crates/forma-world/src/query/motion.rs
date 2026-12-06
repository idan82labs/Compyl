//! Motions for "over a motion" questions, and the interface the `mech` track plugs into.
//!
//! A [`Motion`] maps a scalar parameter (a crank angle, a door angle, a slide distance) to
//! poses of the things it moves, and bounds how fast any point of a moved thing can travel
//! per unit of the parameter. The bound turns a sampled sweep into a rigorous one: between
//! two samples `Δt` apart, the distance between two solids changes by at most
//! `(v_a + v_b) Δt / 2` from the nearer sample, so the reported lower bound is safe.
//!
//! Built in: [`Hinge`] (a door leaf, a lid) and [`Slide`]. `mech` registers its drives as
//! named motions in [`Motions`] (`docs/world/expect.md` §8 lists the trait it implements).

use std::collections::BTreeMap;

use super::measure::Geo;
use super::shape::{sep, Sep, Solid};
use crate::graph::store::{Graph, NodeId};
use crate::math::{Pose, Quat, V3};

/// A one-parameter motion of some things.
pub trait Motion: Send + Sync {
    /// Short name used in replies (`crank`, `swing door_1`).
    fn label(&self) -> String;
    /// Parameter range and its unit word (`deg` values are radians internally).
    fn range(&self) -> (f64, f64);
    fn unit(&self) -> &'static str;
    /// Things the motion moves.
    fn moved(&self) -> Vec<NodeId>;
    /// World pose of a moved thing at parameter `t` (`None` when it does not move).
    fn pose_at(&self, g: &Graph, id: NodeId, t: f64) -> Option<Pose>;
    /// Upper bound of the speed (m per unit parameter) of any point of `id`.
    fn speed_bound(&self, g: &Graph, d: &crate::graph::derive::Derived, id: NodeId) -> f64;
}

/// Rotation about a fixed axis line.
pub struct Hinge {
    pub nodes: Vec<NodeId>,
    pub origin: V3,
    pub axis: V3,
    pub from: f64,
    pub to: f64,
    pub name: String,
}

impl Motion for Hinge {
    fn label(&self) -> String {
        self.name.clone()
    }
    fn range(&self) -> (f64, f64) {
        (self.from, self.to)
    }
    fn unit(&self) -> &'static str {
        "deg"
    }
    fn moved(&self) -> Vec<NodeId> {
        self.nodes.clone()
    }
    fn pose_at(&self, g: &Graph, id: NodeId, t: f64) -> Option<Pose> {
        if !self.nodes.contains(&id) {
            return None;
        }
        let r = Pose::from_parts(self.origin, Quat::from_axis_angle(self.axis.normalize(), t))
            * Pose::from_translation(-self.origin);
        Some(r * g.node(id).params.pose)
    }
    fn speed_bound(&self, _g: &Graph, d: &crate::graph::derive::Derived, id: NodeId) -> f64 {
        if !self.nodes.contains(&id) {
            return 0.0;
        }
        // Farthest point of the thing's box from the axis line (m per rad).
        let Some((lo, hi)) = super::shape::world_bounds(d, id) else {
            return 0.0;
        };
        let ax = self.axis.normalize();
        super::shape::corners((hi - lo) * 0.5)
            .iter()
            .map(|c| {
                let p = (lo + hi) * 0.5 + *c - self.origin;
                (p - ax * p.dot(ax)).length()
            })
            .fold(0.0, f64::max)
    }
}

/// Translation along a fixed direction.
pub struct Slide {
    pub nodes: Vec<NodeId>,
    pub dir: V3,
    pub from: f64,
    pub to: f64,
    pub name: String,
}

impl Motion for Slide {
    fn label(&self) -> String {
        self.name.clone()
    }
    fn range(&self) -> (f64, f64) {
        (self.from, self.to)
    }
    fn unit(&self) -> &'static str {
        "m"
    }
    fn moved(&self) -> Vec<NodeId> {
        self.nodes.clone()
    }
    fn pose_at(&self, g: &Graph, id: NodeId, t: f64) -> Option<Pose> {
        if !self.nodes.contains(&id) {
            return None;
        }
        Some(Pose::from_translation(self.dir.normalize() * t) * g.node(id).params.pose)
    }
    fn speed_bound(&self, _g: &Graph, _d: &crate::graph::derive::Derived, id: NodeId) -> f64 {
        if self.nodes.contains(&id) {
            1.0
        } else {
            0.0
        }
    }
}

/// Named motions (the registry `mech` fills with its drives).
#[derive(Default)]
pub struct Motions {
    pub named: BTreeMap<String, Box<dyn Motion>>,
}

impl Motions {
    pub fn get(&self, name: &str) -> Option<&dyn Motion> {
        self.named.get(name).map(|b| &**b)
    }
}

/// Re-poses a thing's solid for a new thing pose.
pub fn posed(s: &Solid, old: &Pose, new: &Pose) -> Solid {
    let mut o = s.clone();
    o.pose = *new * old.inverse() * s.pose;
    o
}

/// Result of a sweep.
#[derive(Clone, Copy, Debug)]
pub struct Sweep {
    /// Smallest separation found and where (parameter).
    pub min: Sep,
    pub a: NodeId,
    pub b: NodeId,
    pub t: f64,
    /// Proven lower bound of the separation over the whole range.
    pub lower: f64,
    /// First parameter where the penetration exceeds the tolerance, when there is one.
    pub first_contact: Option<f64>,
    /// Evaluations made (uniform, adaptive and refinement samples).
    pub samples: usize,
    /// Penetration beyond the tolerance is ruled out over the whole range (Lipschitz bound
    /// on every final interval).
    pub proven: bool,
}

/// Sweeps the separation between sets `a` and `b` over a motion: `n` uniform samples, a
/// golden-section refinement around the minimum, and the Lipschitz lower bound.
pub fn sweep(
    x: &mut Geo,
    m: &dyn Motion,
    a: &[NodeId],
    b: &[NodeId],
    n: usize,
    tol: f64,
) -> Option<Sweep> {
    let sa: Vec<Solid> = a.iter().filter_map(|&i| x.solid(i)).collect();
    let sb: Vec<Solid> = b.iter().filter_map(|&i| x.solid(i)).collect();
    if sa.is_empty() || sb.is_empty() {
        return None;
    }
    let (t0, t1) = m.range();
    let n = n.max(2);
    let va: f64 = a
        .iter()
        .map(|&i| m.speed_bound(x.g, x.d, i))
        .fold(0.0, f64::max);
    let vb: f64 = b
        .iter()
        .map(|&i| m.speed_bound(x.g, x.d, i))
        .fold(0.0, f64::max);
    let g = x.g;
    let at = |t: f64| -> (Sep, NodeId, NodeId) {
        let pa: Vec<Solid> = sa
            .iter()
            .map(|s| match m.pose_at(g, s.id, t) {
                Some(p) => posed(s, &g.node(s.id).params.pose, &p),
                None => s.clone(),
            })
            .collect();
        let pb: Vec<Solid> = sb
            .iter()
            .map(|s| match m.pose_at(g, s.id, t) {
                Some(p) => posed(s, &g.node(s.id).params.pose, &p),
                None => s.clone(),
            })
            .collect();
        let mut best: Option<(Sep, NodeId, NodeId)> = None;
        for p in &pa {
            let ba = p.aabb();
            for q in &pb {
                if p.id == q.id {
                    continue;
                }
                if let Some(bb) = best {
                    if super::shape::aabb_gap(ba, q.aabb()) > bb.0.dist {
                        continue;
                    }
                }
                let s = sep(p, q);
                if best.is_none_or(|b| s.dist < b.0.dist) {
                    best = Some((s, p.id, q.id));
                }
            }
        }
        best.unwrap_or((
            Sep {
                dist: f64::INFINITY,
                pa: V3::ZERO,
                pb: V3::ZERO,
                normal: V3::Z,
                exact: true,
            },
            sa[0].id,
            sb[0].id,
        ))
    };
    let dt = (t1 - t0) / (n - 1) as f64;
    let v = va + vb;
    let mut vals: Vec<(f64, (Sep, NodeId, NodeId))> = Vec::with_capacity(n);
    for k in 0..n {
        let t = t0 + dt * k as f64;
        vals.push((t, at(t)));
    }
    // Adaptive refinement: an interval whose Lipschitz bound cannot rule out penetration
    // beyond `tol` is split until a sample shows it or the bound clears (or the budget of
    // evaluations runs out; then `proven` is false).
    let mut evals = n;
    let budget = 40_000usize;
    let mut proven = true;
    let mut stack: Vec<(usize, usize)> = (0..n - 1).map(|k| (k, k + 1)).collect();
    let mut extra: Vec<(f64, (Sep, NodeId, NodeId))> = Vec::new();
    let mut ends: Vec<(f64, f64, f64, f64)> = Vec::new();
    // Work on (t, d) pairs; samples live in `vals` and `extra`.
    let mut segs: Vec<((f64, f64), (f64, f64))> = stack
        .drain(..)
        .map(|(i, j)| {
            (
                (vals[i].0, vals[i].1 .0.dist),
                (vals[j].0, vals[j].1 .0.dist),
            )
        })
        .collect();
    while let Some(((ta, da), (tb, db))) = segs.pop() {
        let w = (tb - ta).abs();
        let bound = 0.5 * (da + db) - v * w / 2.0;
        if bound >= -tol || da < -tol || db < -tol {
            ends.push((ta, da, tb, db));
            continue;
        }
        if evals >= budget || w < 1e-9 * (t1 - t0).abs().max(1e-12) {
            proven = false;
            ends.push((ta, da, tb, db));
            continue;
        }
        let tm = 0.5 * (ta + tb);
        let fm = at(tm);
        evals += 1;
        let dm = fm.0.dist;
        extra.push((tm, fm));
        segs.push(((ta, da), (tm, dm)));
        segs.push(((tm, dm), (tb, db)));
    }
    vals.extend(extra);
    vals.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (kbest, _) = vals
        .iter()
        .enumerate()
        .min_by(|p, q| p.1 .1 .0.dist.total_cmp(&q.1 .1 .0.dist))?;
    let mut best = (vals[kbest].0, vals[kbest].1);
    // Golden-section refinement around the best sample (its neighbours bracket it).
    let lo_t = if kbest > 0 {
        vals[kbest - 1].0
    } else {
        vals[kbest].0
    };
    let hi_t = if kbest + 1 < vals.len() {
        vals[kbest + 1].0
    } else {
        vals[kbest].0
    };
    let (mut lo, mut hi) = (lo_t.min(hi_t), lo_t.max(hi_t));
    let gr = 0.618_033_988_749_895;
    for _ in 0..24 {
        let c = hi - gr * (hi - lo);
        let d = lo + gr * (hi - lo);
        let (fc, fd) = (at(c), at(d));
        if fc.0.dist < fd.0.dist {
            hi = d;
            if fc.0.dist < best.1 .0.dist {
                best = (c, fc);
            }
        } else {
            lo = c;
            if fd.0.dist < best.1 .0.dist {
                best = (d, fd);
            }
        }
    }
    evals += 48;
    let lower = ends
        .iter()
        .map(|&(ta, da, tb, db)| {
            (0.5 * (da + db) - v * (tb - ta).abs() / 2.0)
                .min(da)
                .min(db)
        })
        .fold(f64::INFINITY, f64::min)
        .min(best.1 .0.dist);
    // First contact: the first sample beyond the tolerance, refined by bisection.
    let mut first_contact = None;
    if let Some(k) = vals.iter().position(|v| v.1 .0.dist < -tol) {
        if k == 0 {
            first_contact = Some(t0);
        } else {
            let (mut a0, mut b0) = (vals[k - 1].0, vals[k].0);
            for _ in 0..40 {
                let mid = 0.5 * (a0 + b0);
                if at(mid).0.dist < -tol {
                    b0 = mid;
                } else {
                    a0 = mid;
                }
            }
            first_contact = Some(a0);
        }
    }
    let _ = proven;
    Some(Sweep {
        min: best.1 .0,
        a: best.1 .1,
        b: best.1 .2,
        t: best.0,
        lower: lower.min(best.1 .0.dist),
        first_contact,
        samples: evals,
        proven: proven && first_contact.is_none() && lower >= -tol,
    })
}
