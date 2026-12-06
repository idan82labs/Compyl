//! Range-of-motion sweep: interference and clearance between every pair of parts over the
//! whole motion, on the real triangle meshes.
//!
//! Method:
//! 1. Pairs whose relative pose never changes (static parts, parts fastened together) are
//!    judged once. Pairs joined by a fixed mate to a threaded fastener are skipped (thread
//!    engagement is modelled as overlap).
//! 2. Broad phase: per interval between frames, each body's swept box is the union of its
//!    world boxes at both ends, grown by a bound on how far any of its points can bulge off
//!    the chord ((|Δp| + R·|Δθ|)/4, R = the body's radius about its origin). Only pairs whose
//!    swept boxes overlap (grown by the report distance) go on.
//! 3. Narrow phase at each sample: penetration depth = deepest vertex of one mesh inside the
//!    other (point projection on the other's oriented mesh, the same measure as the
//!    independent checker); when nothing is inside, the exact mesh–mesh distance.
//! 4. Between frames, conservative advancement: when the smaller end clearance does not
//!    exceed the most any point of either body can move in the interval
//!    (|Δp| + R·|Δθ| summed over the pair, or the same measure of one body's motion in the
//!    other's frame when that is smaller), the interval is subdivided so that no point moves
//!    more than `step` per substep, with poses re-solved by the kinematic solver at the
//!    fractional frames. A contact deeper than `step` that exists strictly between samples is
//!    therefore found, provided the motion inside a substep is smooth (no point moves more
//!    than its endpoint displacement bound).
//!
//! Every finding names both parts, the frame and drive value, the depth and direction, and
//! says what to change.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::Arc;
use std::time::Instant;

use rapier3d_f64::parry::query::{distance, PointQuery};
use rapier3d_f64::parry::shape::{TriMesh, TriMeshFlags};

use super::kin::finding;
use crate::math::{Pose, V3};
use crate::types::{Finding, Severity, TriMeshData};

/// Poses and z scales of every body at a fractional frame (`None`: interpolate instead).
pub type Between<'a> = &'a dyn Fn(f64) -> Option<(Vec<Pose>, Vec<f64>)>;

/// Extra bodies' poses and instance z scales at a fractional frame, from the instance poses.
pub type ExtraAt<'a> = &'a dyn Fn(f64, &[Pose]) -> (Vec<Pose>, Vec<(usize, f64)>);

/// Poses and axial scales of every body at one time.
type PoseSet = (Vec<Pose>, Vec<f64>);

/// Deepest sample per pair, bucketed by time.
type Buckets = BTreeMap<(usize, usize), BTreeMap<i64, (f64, f64)>>;

/// What to sweep: bodies with meshes and poses at each frame.
pub struct SweepInput<'a> {
    pub names: Vec<String>,
    pub meshes: Vec<Arc<TriMeshData>>,
    /// Frame numbers of the samples (ascending).
    pub frames: Vec<f64>,
    /// `poses[k][body]` at frame `frames[k]`.
    pub poses: Vec<Vec<Pose>>,
    /// Axial (local z) scale per frame for deforming members (springs); empty = rigid.
    pub scale_z: Vec<Vec<f64>>,
    /// Pairs never judged (body indices, smaller first), e.g. a bolt and the part it threads into.
    pub skip: BTreeSet<(usize, usize)>,
    /// Poses (and z scales) at a fractional frame, for substeps; `None` → interpolate.
    pub between: Option<Between<'a>>,
    /// Human label of a time, e.g. "frame 50.5 (crank 367.5°)".
    pub label: &'a dyn Fn(f64) -> String,
}

/// Tolerances and limits.
#[derive(Clone, Copy, Debug)]
pub struct SweepOpts {
    /// Penetration below this is touching, not interference (m).
    pub tol: f64,
    /// Pairs closer than this are reported as near misses (m).
    pub report_below: f64,
    /// Largest point motion per substep (m).
    pub step: f64,
    /// Deepest bisection level between two frames (2^level substeps at most).
    pub max_depth: usize,
}

impl Default for SweepOpts {
    fn default() -> Self {
        Self {
            tol: 0.05e-3,
            report_below: 2e-3,
            step: 0.1e-3,
            max_depth: 12,
        }
    }
}

/// Deepest interference of a pair.
#[derive(Clone, Debug)]
pub struct Contact {
    pub a: String,
    pub b: String,
    pub depth: f64,
    pub frame: f64,
    pub at: V3,
    /// Direction to move `a` (or relieve `b`) to separate them.
    pub push: V3,
}

/// Smallest clearance of a pair that never interferes.
#[derive(Clone, Debug)]
pub struct Clearance {
    pub a: String,
    pub b: String,
    pub min: f64,
    pub frame: f64,
}

#[derive(Clone, Debug, Default)]
pub struct SweepReport {
    pub bodies: usize,
    pub frames: usize,
    pub pairs_total: usize,
    pub pairs_static: usize,
    pub pairs_skipped: usize,
    /// Moving pairs that survived the broad phase in at least one interval.
    pub pairs_narrow: usize,
    /// Pair evaluations (narrow phase) and extra substep samples.
    pub evaluations: usize,
    pub substeps: usize,
    pub contacts: Vec<Contact>,
    pub clearances: Vec<Clearance>,
    pub findings: Vec<Finding>,
    pub seconds: f64,
}

struct Geo {
    mesh: TriMesh,
    verts: Vec<V3>,
    lo: V3,
    hi: V3,
    radius: f64,
}

fn geo(d: &TriMeshData) -> Option<Geo> {
    if d.tris.is_empty() {
        return None;
    }
    let mesh = TriMesh::with_flags(
        d.verts.clone(),
        d.tris.clone(),
        TriMeshFlags::ORIENTED | TriMeshFlags::MERGE_DUPLICATE_VERTICES,
    )
    .ok()
    .or_else(|| TriMesh::new(d.verts.clone(), d.tris.clone()).ok())?;
    let mut lo = V3::splat(f64::INFINITY);
    let mut hi = V3::splat(f64::NEG_INFINITY);
    let mut radius = 0.0f64;
    for v in &d.verts {
        lo = lo.min(*v);
        hi = hi.max(*v);
        radius = radius.max(v.length());
    }
    Some(Geo {
        mesh,
        verts: d.verts.clone(),
        lo,
        hi,
        radius,
    })
}

#[derive(Clone, Copy)]
struct Bx {
    lo: V3,
    hi: V3,
}

impl Bx {
    fn grow(self, d: f64) -> Bx {
        Bx {
            lo: self.lo - V3::splat(d),
            hi: self.hi + V3::splat(d),
        }
    }
    fn union(self, o: Bx) -> Bx {
        Bx {
            lo: self.lo.min(o.lo),
            hi: self.hi.max(o.hi),
        }
    }
    fn overlaps(&self, o: &Bx) -> bool {
        self.lo.x <= o.hi.x
            && o.lo.x <= self.hi.x
            && self.lo.y <= o.hi.y
            && o.lo.y <= self.hi.y
            && self.lo.z <= o.hi.z
            && o.lo.z <= self.hi.z
    }
    fn contains(&self, p: V3) -> bool {
        p.x >= self.lo.x
            && p.x <= self.hi.x
            && p.y >= self.lo.y
            && p.y <= self.hi.y
            && p.z >= self.lo.z
            && p.z <= self.hi.z
    }
    fn gap(&self, o: &Bx) -> f64 {
        let dx = (o.lo.x - self.hi.x).max(self.lo.x - o.hi.x).max(0.0);
        let dy = (o.lo.y - self.hi.y).max(self.lo.y - o.hi.y).max(0.0);
        let dz = (o.lo.z - self.hi.z).max(self.lo.z - o.hi.z).max(0.0);
        (dx * dx + dy * dy + dz * dz).sqrt()
    }
}

fn scaled(v: V3, s: f64) -> V3 {
    V3::new(v.x, v.y, v.z * s)
}

fn world_box(g: &Geo, p: &Pose, s: f64) -> Bx {
    let mut lo = V3::splat(f64::INFINITY);
    let mut hi = V3::splat(f64::NEG_INFINITY);
    for i in 0..8 {
        let c = V3::new(
            if i & 1 == 0 { g.lo.x } else { g.hi.x },
            if i & 2 == 0 { g.lo.y } else { g.hi.y },
            if i & 4 == 0 { g.lo.z } else { g.hi.z },
        );
        let w = p.transform_point(scaled(c, s));
        lo = lo.min(w);
        hi = hi.max(w);
    }
    Bx { lo, hi }
}

/// How far any point of a body (radius r) can move between two poses.
fn travel(a: &Pose, b: &Pose, r: f64) -> f64 {
    let dq = (b.rotation * a.rotation.inverse()).normalize();
    let ang = 2.0 * dq.w.abs().min(1.0).acos();
    (b.translation - a.translation).length() + r * ang
}

/// Bound on how much the distance between two bodies can change over a path through `m`
/// (from `s` to `e`): the smallest of three valid bounds — both bodies' own travel summed,
/// B's travel in A's frame, A's travel in B's frame (bodies moving together, such as
/// neighbouring chain links, change their distance far less than either moves) — plus the
/// growth of any axially scaled body.
fn pair_travel(s: &PosePair, m: &PosePair, e: &PosePair, ra: f64, rb: f64) -> f64 {
    let own = travel(&s.0, &m.0, ra)
        + travel(&m.0, &e.0, ra)
        + travel(&s.1, &m.1, rb)
        + travel(&m.1, &e.1, rb);
    let ab = |p: &PosePair| p.0.inverse() * p.1;
    let ba = |p: &PosePair| p.1.inverse() * p.0;
    let b_in_a = travel(&ab(s), &ab(m), rb) + travel(&ab(m), &ab(e), rb);
    let a_in_b = travel(&ba(s), &ba(m), ra) + travel(&ba(m), &ba(e), ra);
    own.min(b_in_a).min(a_in_b)
        + ((s.2 - m.2).abs() + (m.2 - e.2).abs()) * ra
        + ((s.3 - m.3).abs() + (m.3 - e.3).abs()) * rb
}

/// Deepest vertex of A (pose pa, z scale sa) inside B; returns (depth, vertex, push dir).
fn vertex_depth(
    ga: &Geo,
    pa: &Pose,
    sa: f64,
    gb: &Geo,
    pb: &Pose,
    sb: f64,
    region: &Bx,
) -> (f64, V3, V3) {
    // region (world) → A's local box, to filter A's vertices cheaply
    let inv = pa.inverse();
    let mut llo = V3::splat(f64::INFINITY);
    let mut lhi = V3::splat(f64::NEG_INFINITY);
    for i in 0..8 {
        let c = V3::new(
            if i & 1 == 0 { region.lo.x } else { region.hi.x },
            if i & 2 == 0 { region.lo.y } else { region.hi.y },
            if i & 4 == 0 { region.lo.z } else { region.hi.z },
        );
        let l = inv.transform_point(c);
        let l = V3::new(l.x, l.y, l.z / sa);
        llo = llo.min(l);
        lhi = lhi.max(l);
    }
    let lb = Bx { lo: llo, hi: lhi };
    let binv = pb.inverse();
    let mut best = (0.0, V3::ZERO, V3::ZERO);
    for v in &ga.verts {
        if !lb.contains(*v) {
            continue;
        }
        let w = pa.transform_point(scaled(*v, sa));
        // into B's unscaled local frame
        let lbp = binv.transform_point(w);
        let lbp = V3::new(lbp.x, lbp.y, lbp.z / sb);
        let pr = gb.mesh.project_local_point(lbp, false);
        if pr.is_inside {
            let q = pb.transform_point(scaled(pr.point, sb));
            let d = (q - w).length();
            if d > best.0 {
                best = (d, w, (q - w) / d.max(1e-300));
            }
        }
    }
    best
}

struct Eval {
    depth: f64,
    at: V3,
    push: V3,
    clear: f64,
}

fn evaluate(ga: &Geo, pa: &Pose, sa: f64, gb: &Geo, pb: &Pose, sb: f64, want_clear: f64) -> Eval {
    let ba = world_box(ga, pa, sa);
    let bb = world_box(gb, pb, sb);
    let gap = ba.gap(&bb);
    if gap > want_clear {
        return Eval {
            depth: 0.0,
            at: V3::ZERO,
            push: V3::ZERO,
            clear: gap,
        };
    }
    let region = Bx {
        lo: ba.lo.max(bb.lo),
        hi: ba.hi.min(bb.hi),
    }
    .grow(1e-9);
    let (d1, w1, n1) = vertex_depth(ga, pa, sa, gb, pb, sb, &region);
    let (d2, w2, n2) = vertex_depth(gb, pb, sb, ga, pa, sa, &region);
    if d1 > 0.0 || d2 > 0.0 {
        return if d1 >= d2 {
            Eval {
                depth: d1,
                at: w1,
                push: n1,
                clear: 0.0,
            }
        } else {
            Eval {
                depth: d2,
                at: w2,
                push: -n2,
                clear: 0.0,
            }
        };
    }
    // nothing inside: exact distance (rigid shapes; deforming members use the unscaled mesh
    // when their scale is 1 and the box gap otherwise)
    let clear = if (sa - 1.0).abs() < 1e-12 && (sb - 1.0).abs() < 1e-12 {
        distance(pa, &ga.mesh, pb, &gb.mesh).map_or(gap, |d| d.distance)
    } else {
        gap
    };
    Eval {
        depth: 0.0,
        at: V3::ZERO,
        push: V3::ZERO,
        clear,
    }
}

fn axis_words(v: V3) -> String {
    let a = [v.x.abs(), v.y.abs(), v.z.abs()];
    let (i, _) = a
        .iter()
        .enumerate()
        .fold((0, 0.0), |b, (i, &x)| if x > b.1 { (i, x) } else { b });
    let s = [v.x, v.y, v.z][i];
    let name = ["x", "y", "z"][i];
    let sign = if s >= 0.0 { "+" } else { "−" };
    if a[i] > 0.95 {
        format!("{sign}{name}")
    } else {
        format!("({:.2}, {:.2}, {:.2})", v.x, v.y, v.z)
    }
}

/// Sweeps every pair over the motion.
pub fn sweep(inp: &SweepInput, opts: &SweepOpts) -> SweepReport {
    let t0 = Instant::now();
    let nb = inp.names.len();
    let nf = inp.frames.len();
    let mut rep = SweepReport {
        bodies: nb,
        frames: nf,
        ..Default::default()
    };
    // shared geometry per mesh
    let mut by_ptr: BTreeMap<usize, usize> = BTreeMap::new();
    let mut geos: Vec<Option<Geo>> = Vec::new();
    let mut gi = vec![0usize; nb];
    for (b, m) in inp.meshes.iter().enumerate() {
        let key = Arc::as_ptr(m) as usize;
        let k = *by_ptr.entry(key).or_insert_with(|| {
            geos.push(geo(m));
            geos.len() - 1
        });
        gi[b] = k;
    }
    let sc = |b: usize, k: usize| -> f64 {
        inp.scale_z
            .get(b)
            .and_then(|v| v.get(k))
            .copied()
            .unwrap_or(1.0)
    };
    let boxes: Vec<Vec<Option<Bx>>> = (0..nf)
        .map(|k| {
            (0..nb)
                .map(|b| {
                    geos[gi[b]]
                        .as_ref()
                        .map(|g| world_box(g, &inp.poses[k][b], sc(b, k)))
                })
                .collect()
        })
        .collect();
    let radius: Vec<f64> = (0..nb)
        .map(|b| geos[gi[b]].as_ref().map_or(0.0, |g| g.radius))
        .collect();
    // poses at any time: re-solved when the caller can, interpolated otherwise
    let lerp_at = |t: f64| -> (Vec<Pose>, Vec<f64>) {
        let k = inp
            .frames
            .partition_point(|&f| f <= t)
            .saturating_sub(1)
            .min(nf.saturating_sub(2));
        let span = (inp.frames[k + 1] - inp.frames[k]).max(1e-300);
        let u = ((t - inp.frames[k]) / span).clamp(0.0, 1.0);
        let p = (0..nb)
            .map(|b| lerp_pose(&inp.poses[k][b], &inp.poses[k + 1][b], u))
            .collect();
        let s = (0..nb)
            .map(|b| sc(b, k) + u * (sc(b, k + 1) - sc(b, k)))
            .collect();
        (p, s)
    };
    let poses_at = |t: f64| -> Option<(Vec<Pose>, Vec<f64>)> {
        if nf < 2 {
            return None;
        }
        match inp.between {
            Some(f) => f(t).or_else(|| Some(lerp_at(t))),
            None => Some(lerp_at(t)),
        }
    };
    // poses at fractional frames are the same for every pair (the bisection times are the
    // same dyadic points): each is solved once and kept, up to a bounded number of times
    let pose_cache: RefCell<HashMap<u64, Option<PoseSet>>> = RefCell::new(HashMap::new());
    let pair_at = |t: f64, a: usize, b: usize| -> Option<PosePair> {
        if let Some(v) = pose_cache.borrow().get(&t.to_bits()) {
            return v.as_ref().map(|(p, s)| pick_pair(p, s, a, b));
        }
        let v = poses_at(t);
        let r = v.as_ref().map(|(p, s)| pick_pair(p, s, a, b));
        let mut c = pose_cache.borrow_mut();
        if c.len() >= POSE_CACHE_MAX {
            c.clear();
        }
        c.insert(t.to_bits(), v);
        r
    };
    // per interval: poses at the middle, travel bound per body (path through the middle, so
    // a reversal inside the interval is not lost), and swept boxes
    let mids: Vec<(Vec<Pose>, Vec<f64>)> = (0..nf.saturating_sub(1))
        .map(|k| {
            poses_at(0.5 * (inp.frames[k] + inp.frames[k + 1]))
                .unwrap_or_else(|| (inp.poses[k].clone(), vec![1.0; nb]))
        })
        .collect();
    let trav: Vec<Vec<f64>> = (0..nf.saturating_sub(1))
        .map(|k| {
            (0..nb)
                .map(|b| {
                    let sm = mids[k].1.get(b).copied().unwrap_or(1.0);
                    let ds = ((sm - sc(b, k)).abs() + (sc(b, k + 1) - sm).abs()) * radius[b];
                    travel(&inp.poses[k][b], &mids[k].0[b], radius[b])
                        + travel(&mids[k].0[b], &inp.poses[k + 1][b], radius[b])
                        + ds
                })
                .collect()
        })
        .collect();
    let mid_boxes: Vec<Vec<Option<Bx>>> = (0..nf.saturating_sub(1))
        .map(|k| {
            (0..nb)
                .map(|b| {
                    geos[gi[b]].as_ref().map(|g| {
                        world_box(g, &mids[k].0[b], mids[k].1.get(b).copied().unwrap_or(1.0))
                    })
                })
                .collect()
        })
        .collect();
    let rel_const = |a: usize, b: usize| -> bool {
        let r0 = inp.poses[0][a].inverse() * inp.poses[0][b];
        (1..nf).all(|k| {
            let r = inp.poses[k][a].inverse() * inp.poses[k][b];
            (r.translation - r0.translation).length() < 1e-12
                && (r.rotation.dot(r0.rotation).abs() - 1.0).abs() < 1e-14
                && sc(a, k) == sc(a, 0)
                && sc(b, k) == sc(b, 0)
        })
    };
    let mut worst: BTreeMap<(usize, usize), Contact> = BTreeMap::new();
    let mut nearest: BTreeMap<(usize, usize), Clearance> = BTreeMap::new();
    // best score (depth, or −clearance) per pair per half-frame, to refine every local extreme
    let mut buckets: Buckets = BTreeMap::new();
    let note = |a: usize,
                b: usize,
                t: f64,
                e: &Eval,
                worst: &mut BTreeMap<(usize, usize), Contact>,
                nearest: &mut BTreeMap<(usize, usize), Clearance>,
                buckets: &mut Buckets| {
        let score = if e.depth > 0.0 { e.depth } else { -e.clear };
        if e.depth > 0.0 || e.clear < opts.report_below {
            let bk = buckets
                .entry((a, b))
                .or_default()
                .entry((t * 2.0).floor() as i64)
                .or_insert((f64::NEG_INFINITY, t));
            if score > bk.0 {
                *bk = (score, t);
            }
        }
        if e.depth > 0.0 {
            let w = worst.entry((a, b)).or_insert(Contact {
                a: inp.names[a].clone(),
                b: inp.names[b].clone(),
                depth: 0.0,
                frame: t,
                at: e.at,
                push: e.push,
            });
            if e.depth > w.depth {
                *w = Contact {
                    a: inp.names[a].clone(),
                    b: inp.names[b].clone(),
                    depth: e.depth,
                    frame: t,
                    at: e.at,
                    push: e.push,
                };
            }
        } else if e.clear < opts.report_below {
            let c = nearest.entry((a, b)).or_insert(Clearance {
                a: inp.names[a].clone(),
                b: inp.names[b].clone(),
                min: f64::INFINITY,
                frame: t,
            });
            if e.clear < c.min {
                c.min = e.clear;
                c.frame = t;
            }
        }
    };
    for a in 0..nb {
        for b in (a + 1)..nb {
            let (Some(ga), Some(gb)) = (geos[gi[a]].as_ref(), geos[gi[b]].as_ref()) else {
                continue;
            };
            rep.pairs_total += 1;
            if inp.skip.contains(&(a, b)) {
                rep.pairs_skipped += 1;
                continue;
            }
            if nf == 0 {
                continue;
            }
            if nf == 1 || rel_const(a, b) {
                rep.pairs_static += 1;
                let (Some(ba), Some(bb)) = (boxes[0][a], boxes[0][b]) else {
                    continue;
                };
                if ba.gap(&bb) > opts.report_below {
                    continue;
                }
                rep.evaluations += 1;
                let e = evaluate(
                    ga,
                    &inp.poses[0][a],
                    sc(a, 0),
                    gb,
                    &inp.poses[0][b],
                    sc(b, 0),
                    opts.report_below,
                );
                note(
                    a,
                    b,
                    inp.frames[0],
                    &e,
                    &mut worst,
                    &mut nearest,
                    &mut buckets,
                );
                continue;
            }
            // moving pair: per-interval broad phase, samples at frames, adaptive bisection
            // between frames where the clearance does not exceed the possible travel
            let mut narrow = false;
            let mut cache: BTreeMap<usize, f64> = BTreeMap::new();
            for k in 0..nf {
                let (Some(ba), Some(bb)) = (boxes[k][a], boxes[k][b]) else {
                    continue;
                };
                let hit_now = ba.grow(opts.report_below).overlaps(&bb);
                let next = if k + 1 < nf {
                    let (Some(na), Some(nbx)) = (boxes[k + 1][a], boxes[k + 1][b]) else {
                        continue;
                    };
                    let (Some(ma), Some(mb)) = (mid_boxes[k][a], mid_boxes[k][b]) else {
                        continue;
                    };
                    let bulge = 0.25 * (trav[k][a] + trav[k][b]);
                    ba.union(na)
                        .union(ma)
                        .grow(bulge + opts.report_below)
                        .overlaps(&bb.union(nbx).union(mb).grow(bulge))
                } else {
                    false
                };
                if !hit_now && !next {
                    continue;
                }
                narrow = true;
                let mut at_frame = |k: usize, rep: &mut SweepReport| -> f64 {
                    if let Some(&c) = cache.get(&k) {
                        return c;
                    }
                    rep.evaluations += 1;
                    let e = evaluate(
                        ga,
                        &inp.poses[k][a],
                        sc(a, k),
                        gb,
                        &inp.poses[k][b],
                        sc(b, k),
                        opts.report_below,
                    );
                    note(
                        a,
                        b,
                        inp.frames[k],
                        &e,
                        &mut worst,
                        &mut nearest,
                        &mut buckets,
                    );
                    let c = if e.depth > 0.0 { -e.depth } else { e.clear };
                    cache.insert(k, c);
                    c
                };
                let c0 = at_frame(k, &mut rep);
                if !next {
                    continue;
                }
                let c1 = at_frame(k + 1, &mut rep);
                let pa0 = (inp.poses[k][a], inp.poses[k][b], sc(a, k), sc(b, k));
                let pa1 = (
                    inp.poses[k + 1][a],
                    inp.poses[k + 1][b],
                    sc(a, k + 1),
                    sc(b, k + 1),
                );
                let mut stack = vec![(inp.frames[k], c0, pa0, inp.frames[k + 1], c1, pa1, 0usize)];
                while let Some((ta, ca, sa_, tb, cb, sb_, lvl)) = stack.pop() {
                    let tm = 0.5 * (ta + tb);
                    let Some(pm) = pair_at(tm, a, b) else {
                        continue;
                    };
                    let mv = pair_travel(&sa_, &pm, &sb_, radius[a], radius[b]);
                    if ca.min(cb) > mv {
                        continue;
                    }
                    rep.substeps += 1;
                    rep.evaluations += 1;
                    let e = evaluate(ga, &pm.0, pm.2, gb, &pm.1, pm.3, opts.report_below);
                    note(a, b, tm, &e, &mut worst, &mut nearest, &mut buckets);
                    let cm = if e.depth > 0.0 { -e.depth } else { e.clear };
                    if mv <= opts.step || lvl >= opts.max_depth {
                        continue;
                    }
                    stack.push((tm, cm, pm, tb, cb, sb_, lvl + 1));
                    stack.push((ta, ca, sa_, tm, cm, pm, lvl + 1));
                }
            }
            if narrow {
                rep.pairs_narrow += 1;
            }
        }
    }
    // refine the time of each deepest contact and each smallest clearance (golden section
    // over half a frame either side of the best sample)
    let eval_at = |a: usize, b: usize, t: f64| -> Option<Eval> {
        let (Some(ga), Some(gb)) = (geos[gi[a]].as_ref(), geos[gi[b]].as_ref()) else {
            return None;
        };
        let pm = pair_at(t, a, b)?;
        Some(evaluate(
            ga,
            &pm.0,
            pm.2,
            gb,
            &pm.1,
            pm.3,
            opts.report_below,
        ))
    };
    let (fmin, fmax) = (
        inp.frames.first().copied().unwrap_or(0.0),
        inp.frames.last().copied().unwrap_or(0.0),
    );
    if nf >= 2 {
        let score_at = |a: usize, b: usize, t: f64| {
            eval_at(a, b, t).map_or(f64::NEG_INFINITY, |e| {
                if e.depth > 0.0 {
                    e.depth
                } else {
                    -e.clear
                }
            })
        };
        for (key, bs) in &buckets {
            // local maxima of the bucketed scores, best three
            let v: Vec<(f64, f64)> = bs.values().copied().collect();
            let mut peaks: Vec<(f64, f64)> = (0..v.len())
                .filter(|&i| {
                    (i == 0 || v[i].0 >= v[i - 1].0) && (i + 1 == v.len() || v[i].0 >= v[i + 1].0)
                })
                .map(|i| v[i])
                .collect();
            peaks.sort_by(|x, y| y.0.total_cmp(&x.0));
            peaks.truncate(3);
            let mut best = peaks.first().copied().unwrap_or((f64::NEG_INFINITY, 0.0));
            for &(_, t0) in &peaks {
                let (t, val) = golden(
                    |t| score_at(key.0, key.1, t),
                    (t0 - 0.5).max(fmin),
                    (t0 + 0.5).min(fmax),
                    40,
                    true,
                );
                rep.evaluations += 42;
                if val > best.0 {
                    best = (val, t);
                }
            }
            if best.0 > 0.0 {
                if let Some(e) = eval_at(key.0, key.1, best.1) {
                    let w = worst.entry(*key).or_insert(Contact {
                        a: inp.names[key.0].clone(),
                        b: inp.names[key.1].clone(),
                        depth: 0.0,
                        frame: best.1,
                        at: e.at,
                        push: e.push,
                    });
                    if e.depth > w.depth {
                        *w = Contact {
                            a: inp.names[key.0].clone(),
                            b: inp.names[key.1].clone(),
                            depth: e.depth,
                            frame: best.1,
                            at: e.at,
                            push: e.push,
                        };
                    }
                }
            } else if let Some(c) = nearest.get_mut(key) {
                if -best.0 < c.min {
                    c.min = -best.0;
                    c.frame = best.1;
                }
            }
        }
    }
    for c in worst.into_values() {
        if c.depth <= opts.tol {
            continue;
        }
        let mm = c.depth * 1e3;
        let fix_mm = (c.depth + 0.2e-3) * 1e3;
        let mut f = finding(
            "ASM_INTERFERENCE",
            Severity::Fail,
            &c.a,
            c.depth,
            opts.tol,
            "m",
            format!("{} meets {} at {}, {:.2} mm deep at ({:.1}, {:.1}, {:.1}) mm", c.a, c.b, (inp.label)(c.frame), mm, c.at.x * 1e3, c.at.y * 1e3, c.at.z * 1e3),
            Some(format!("move {} {:.1} mm along {} (or relieve {} there), or change the mate or drive that brings them together", c.a, fix_mm, axis_words(c.push), c.b)),
        );
        f.frames = Some((c.frame.floor() as i32, c.frame.ceil() as i32));
        rep.findings.push(f);
        rep.contacts.push(c);
    }
    for (_, c) in nearest {
        if c.min.is_finite() {
            rep.clearances.push(c);
        }
    }
    rep.clearances.sort_by(|x, y| x.min.total_cmp(&y.min));
    rep.contacts.sort_by(|x, y| y.depth.total_cmp(&x.depth));
    rep.findings.sort_by(|x, y| y.value.total_cmp(&x.value));
    rep.seconds = t0.elapsed().as_secs_f64();
    rep
}

/// Golden-section search for the maximum (or minimum) of a unimodal function on [lo, hi].
fn golden(f: impl Fn(f64) -> f64, lo: f64, hi: f64, iters: usize, maximize: bool) -> (f64, f64) {
    let g = 0.5 * (5f64.sqrt() - 1.0);
    let sgn = if maximize { -1.0 } else { 1.0 };
    let (mut a, mut b) = (lo, hi);
    let mut c = b - g * (b - a);
    let mut d = a + g * (b - a);
    let mut fc = sgn * f(c);
    let mut fd = sgn * f(d);
    for _ in 0..iters {
        if fc < fd {
            b = d;
            d = c;
            fd = fc;
            c = b - g * (b - a);
            fc = sgn * f(c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + g * (b - a);
            fd = sgn * f(d);
        }
    }
    let t = 0.5 * (a + b);
    (t, sgn * fc.min(fd))
}

type PosePair = (Pose, Pose, f64, f64);

/// Fractional-frame pose sets kept by the sweep (about 11 kB each for the inline four).
const POSE_CACHE_MAX: usize = 8192;

fn pick_pair(p: &[Pose], s: &[f64], a: usize, b: usize) -> PosePair {
    (
        p[a],
        p[b],
        s.get(a).copied().unwrap_or(1.0),
        s.get(b).copied().unwrap_or(1.0),
    )
}

fn lerp_pose(a: &Pose, b: &Pose, u: f64) -> Pose {
    Pose::from_parts(
        a.translation + (b.translation - a.translation) * u,
        a.rotation.slerp(b.rotation, u),
    )
}

/// Builds the sweep input for a solved assembly (instances only; members are appended by
/// the caller) and runs it. Substeps re-solve the mechanism at fractional frames.
pub fn sweep_assembly(
    asm: &super::Assembly,
    model: &super::kin::Model,
    solved: &super::kin::Solved,
    extra: Option<Extra>,
    opts: &SweepOpts,
) -> SweepReport {
    let mut names: Vec<String> = asm.instances.iter().map(|i| i.name.clone()).collect();
    let mut meshes: Vec<Arc<TriMeshData>> = asm
        .instances
        .iter()
        .map(|i| Arc::clone(&asm.parts[i.part].mesh))
        .collect();
    let frames: Vec<f64> = solved.frames.iter().map(|&f| f64::from(f)).collect();
    let mut poses = solved.poses.clone();
    let ni = names.len();
    let mut scale_z: Vec<Vec<f64>> = vec![Vec::new(); ni];
    let mut skip = BTreeSet::new();
    for m in &asm.mates {
        if !matches!(m.kind, super::MateKind::Fixed) {
            continue;
        }
        let (Some(a), Some(b)) = (
            asm.instance_index(&m.a.instance),
            asm.instance_index(&m.b.instance),
        ) else {
            continue;
        };
        let threaded = |i: usize| {
            matches!(
                asm.parts[asm.instances[i].part].source.generator.as_str(),
                "hex_bolt"
            )
        };
        if threaded(a) || threaded(b) {
            skip.insert((a.min(b), a.max(b)));
        }
    }
    let ex = extra.as_ref();
    if let Some(e) = ex {
        for (i, sc) in &e.inst_scale {
            scale_z[*i] = sc.clone();
        }
        for (k, nm) in e.names.iter().enumerate() {
            names.push(nm.clone());
            meshes.push(Arc::clone(&e.meshes[k]));
            scale_z.push(Vec::new());
        }
        for (fi, p) in poses.iter_mut().enumerate() {
            p.extend(e.poses[fi].iter().copied());
        }
    }
    let n_drive = asm.drives.len();
    let label = |t: f64| -> String {
        if n_drive == 0 {
            return format!("frame {t:.1}");
        }
        let dv = super::kin::drive_values(asm, t);
        let d = &asm.drives[0];
        let is_ang = asm
            .mate_index(&d.coord.mate)
            .map(|mi| {
                asm.mates[mi]
                    .kind
                    .is_angle(d.coord.dof.unwrap_or_else(|| asm.mates[mi].kind.primary()))
            })
            .unwrap_or(false);
        if is_ang {
            format!("frame {t:.1} ({} {:.1}°)", d.coord.mate, dv[0].to_degrees())
        } else {
            format!("frame {t:.1} ({} {:.2} mm)", d.coord.mate, dv[0] * 1e3)
        }
    };
    let f0 = solved.frames.first().copied().unwrap_or(0);
    let between = |t: f64| -> Option<(Vec<Pose>, Vec<f64>)> {
        let k = ((t - f64::from(f0)).floor().max(0.0) as usize)
            .min(solved.frames.len().saturating_sub(1));
        let st = super::kin::state_at(solved, k);
        let s = super::kin::solve_at(asm, model, &st, t)?;
        let mut p = s.poses;
        let mut sc = vec![1.0; p.len()];
        if let Some(e) = ex {
            let (ep, es) = (e.at)(t, &p);
            for (i, v) in es {
                sc[i] = v;
            }
            p.extend(ep);
            sc.resize(p.len(), 1.0);
        }
        Some((p, sc))
    };
    let inp = SweepInput {
        names,
        meshes,
        frames,
        poses,
        scale_z,
        skip,
        between: Some(&between),
        label: &label,
    };
    sweep(&inp, opts)
}

/// Extra swept bodies that are not instances (chain links), axial scales of instances that
/// deform (springs), and a function giving both at a fractional frame from the instance poses.
pub struct Extra<'a> {
    pub names: Vec<String>,
    pub meshes: Vec<Arc<TriMeshData>>,
    pub poses: Vec<Vec<Pose>>,
    pub inst_scale: Vec<(usize, Vec<f64>)>,
    pub at: ExtraAt<'a>,
}
