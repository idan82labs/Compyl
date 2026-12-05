//! Relation solver: find a rest pose for one body that satisfies a list of relations.
//!
//! The body keeps its tilt (rotation about horizontal axes) and only yaws. For each of
//! `samples` seeded candidates (`Rng::stream(seed, k)`, candidate 0 analytic):
//! 1. **Seed** a horizontal position: on `on`/`in` targets, an area-weighted point of the
//!    target's upward faces; for `against`, a point on the target's side faces pushed out by
//!    the margin; otherwise around the first relation's target, or anywhere in bounds.
//! 2. **Project** analytically `refine_steps` times: `facing` sets the yaw, `aligned` the yaw
//!    and the line, `against` the yaw (back to the face) and the gap (plus 1 mm clearance),
//!    `near`/`beside` move toward or away along the line between centres. A step that would
//!    break the `on`/`in` relation is reverted.
//! 3. **Drop** along gravity from just above the support target (or above everything) onto
//!    the first surface below, leaving `rest_gap`.
//! 4. **Hard rules**: no penetration deeper than `pen_tol` with any body, statically
//!    supported (margin > 0, or a point/line support with the COM over it), inside the
//!    horizontal bounds of the static bodies, and the `on`/`in` relations hold.
//! 5. **Score** soft relations: fewest unmet first, then smallest summed violation.
//!
//! The best candidate wins; the search stops early when every relation holds. If no
//! candidate meets the hard rules, the error states for each rule how many candidates failed
//! it and the best value reached. Other bodies are never moved.

use crate::math::{Pose, Quat, V3};
use crate::oracle::poly2::P2;
use crate::oracle::statics::{analyze_geo, gap_below, penetration_between};
use crate::oracle::{body_index, BodyGeo, Frame, WorldGeo};
use crate::relations::{
    eval, mesh_distance, to_finding, wrap, yaw_of, Eval, Relation, RelationParams,
};
use crate::rng::Rng;
use crate::types::{BodyKind, Report, Severity, World};
use crate::{Result, WorldError};

/// Extra gap left by the `against` projection, metres.
const AGAINST_CLEARANCE: f64 = 1e-3;

#[derive(Clone, Copy, Debug)]
pub struct PlaceParams {
    pub samples: usize,
    pub refine_steps: usize,
    /// Gap left under the dropped body, metres (below `StaticParams::contact_tol`).
    pub rest_gap: f64,
    pub relation: RelationParams,
}

impl Default for PlaceParams {
    fn default() -> Self {
        Self {
            samples: 300,
            refine_steps: 3,
            rest_gap: 2e-4,
            relation: RelationParams::default(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Placement {
    /// New rest pose (`world_from_local`) of the body.
    pub pose: Pose,
    /// One finding per relation at that pose: `Pass` when it holds, `Warn` for an unmet
    /// soft relation.
    pub report: Report,
    /// Candidates evaluated.
    pub samples_tried: usize,
}

/// Places `body` to satisfy `rels`, deterministic in `seed`.
pub fn place(world: &World, body: &str, rels: &[Relation], seed: u64) -> Result<Placement> {
    place_with(world, body, rels, seed, &PlaceParams::default())
}

struct Solver<'a> {
    w: World,
    geo: WorldGeo,
    i: usize,
    p: &'a PlaceParams,
    fr: Frame,
    tilt: Quat,
    support: Option<usize>,
    bounds: Option<(P2, P2)>,
}

#[derive(Default)]
struct Stats {
    no_ground: usize,
    penetrating: usize,
    best_pen: f64,
    unsupported: usize,
    best_margin: f64,
    out_of_bounds: usize,
    hard_rel: usize,
    best_hard: f64,
    hard_unit: &'static str,
    hard_text: String,
}

impl Solver<'_> {
    fn rot(&self, yaw: f64) -> Quat {
        Quat::from_axis_angle(self.fr.up, yaw) * self.tilt
    }

    fn com_local(&self) -> V3 {
        self.w.bodies[self.i].mass.com_local
    }

    /// Pose with COM at `c` and the given yaw.
    fn pose_at(&self, c: V3, yaw: f64) -> Pose {
        let r = self.rot(yaw);
        Pose::from_parts(c - r * self.com_local(), r)
    }

    fn set(&mut self, pose: Pose) {
        self.w.bodies[self.i].rest = pose;
        self.geo.bodies[self.i] = BodyGeo::new(&self.w.bodies[self.i], pose);
    }

    fn com(&self) -> V3 {
        let b = &self.w.bodies[self.i];
        b.rest.transform_point(b.mass.com_local)
    }

    fn com_of(&self, j: usize) -> V3 {
        let b = &self.w.bodies[j];
        b.rest.transform_point(b.mass.com_local)
    }

    /// Drops the body (COM horizontal position `c`, yaw) onto what is below. Returns false
    /// when nothing is below.
    fn drop_at(&mut self, c: V3, yaw: f64) -> bool {
        let fr = self.fr;
        let r = self.rot(yaw);
        let cl = self.com_local();
        let mesh = std::sync::Arc::clone(&self.w.bodies[self.i].mesh);
        let low = mesh
            .verts
            .iter()
            .map(|v| (r * (*v - cl)).dot(fr.up))
            .fold(f64::MAX, f64::min);
        let start = match self.support {
            Some(t) => self.geo.bodies[t]
                .verts
                .iter()
                .map(|v| fr.height(*v))
                .fold(f64::MIN, f64::max),
            None => self
                .geo
                .bodies
                .iter()
                .enumerate()
                .filter(|(j, _)| *j != self.i)
                .flat_map(|(_, g)| g.verts.iter().map(|v| fr.height(*v)))
                .fold(f64::MIN, f64::max),
        } + 1e-3;
        let ch = fr.horizontal(c);
        let pc = ch + fr.up * (start - low);
        self.set(self.pose_at(pc, yaw));
        match gap_below(self.i, &self.geo) {
            Some((g, _)) => {
                let down = (g - self.p.rest_gap).max(0.0);
                self.set(self.pose_at(pc - fr.up * down, yaw));
                true
            }
            None => false,
        }
    }

    fn yaw(&self) -> f64 {
        yaw_of(&self.fr, &self.w.bodies[self.i].rest)
    }

    /// Applies the analytic projections of the soft relations once.
    fn project(&mut self, rels: &[Relation]) -> Result<()> {
        let fr = self.fr;
        for r in rels {
            let j = body_index(&self.w, r.target())?;
            let mut c = self.com();
            let mut yaw = self.yaw();
            match r {
                Relation::Facing { offset, .. } => {
                    let to = fr.horizontal(self.com_of(j) - c);
                    if to.length() > 1e-9 {
                        let phi = to.dot(fr.e2).atan2(to.dot(fr.e1));
                        yaw = phi - offset + std::f64::consts::FRAC_PI_2;
                    }
                }
                Relation::Aligned { axis, .. } => {
                    let yt = yaw_of(&fr, &self.w.bodies[j].rest);
                    let q = std::f64::consts::FRAC_PI_2;
                    yaw = yt + (wrap(yaw - yt) / q).round() * q;
                    let a_loc = match axis {
                        crate::relations::Axis::X => V3::X,
                        crate::relations::Axis::Y => V3::Y,
                    };
                    let a = fr
                        .horizontal(self.w.bodies[j].rest.rotation * a_loc)
                        .normalize_or_zero();
                    let cj = self.com_of(j);
                    let off = fr.horizontal(c - cj);
                    c -= off - a * off.dot(a);
                }
                Relation::Against { margin, .. } => {
                    if let Some((d, tri)) =
                        mesh_distance(&self.geo.bodies[self.i], &self.geo.bodies[j])
                    {
                        let mut n = self.geo.bodies[j]
                            .normals
                            .get(tri)
                            .copied()
                            .unwrap_or(V3::ZERO);
                        if n.dot(c - self.com_of(j)) < 0.0 {
                            n = -n;
                        }
                        let nh = fr.horizontal(n).normalize_or_zero();
                        if nh.length() > 0.5 {
                            let back = -nh;
                            yaw = back.dot(fr.e2).atan2(back.dot(fr.e1))
                                - std::f64::consts::FRAC_PI_2;
                            // 1 mm of clearance so the drop does not catch the
                            // target's top edge; within `dist_tol` of the margin.
                            c += nh * (margin - d + AGAINST_CLEARANCE);
                        }
                    }
                }
                Relation::Near { min, max, .. } => {
                    if let Some((d, _)) =
                        mesh_distance(&self.geo.bodies[self.i], &self.geo.bodies[j])
                    {
                        let dir = fr.horizontal(c - self.com_of(j)).normalize_or_zero();
                        let mid = 0.5 * (min + max);
                        if d < *min || d > *max {
                            c += dir * (mid - d);
                        }
                    }
                }
                Relation::Beside { max_gap, .. } => {
                    let e = eval(&self.w, &self.geo, self.i, r, &self.p.relation)?;
                    if e.value.is_finite() && e.value > *max_gap {
                        let dir = fr.horizontal(self.com_of(j) - c).normalize_or_zero();
                        c += dir * (e.value - 0.5 * max_gap);
                    }
                }
                Relation::On(_) | Relation::In(_) => continue,
            }
            // A soft projection must not undo the hard relation: revert the step if it
            // drops the body off its support target.
            let saved = self.w.bodies[self.i].rest;
            let landed = self.drop_at(c, yaw);
            let keeps_hard = landed
                && match rels.iter().find(|r| r.is_hard()) {
                    Some(h) => eval(&self.w, &self.geo, self.i, h, &self.p.relation)?.ok,
                    None => true,
                };
            if !keeps_hard {
                self.set(saved);
            }
        }
        Ok(())
    }

    fn in_bounds(&self) -> bool {
        let Some((lo, hi)) = self.bounds else {
            return true;
        };
        self.geo.bodies[self.i].verts.iter().all(|v| {
            let q = self.fr.to2(*v);
            q.x >= lo.x - 1e-6 && q.y >= lo.y - 1e-6 && q.x <= hi.x + 1e-6 && q.y <= hi.y + 1e-6
        })
    }

    /// Hard rules. Returns false (and records why) when violated.
    fn hard_ok(&self, rels: &[Relation], st: &mut Stats) -> Result<bool> {
        let sp = &self.p.relation.statics;
        let gi = &self.geo.bodies[self.i];
        let mut pen = 0.0f64;
        for (j, gj) in self.geo.bodies.iter().enumerate() {
            if j == self.i {
                continue;
            }
            if let Some(pe) = penetration_between(gi, j, gj, &self.fr, sp) {
                pen = pen.max(pe.depth);
            }
        }
        if pen > sp.pen_tol {
            st.penetrating += 1;
            st.best_pen = if st.penetrating == 1 {
                pen
            } else {
                st.best_pen.min(pen)
            };
            return Ok(false);
        }
        let a = analyze_geo(&self.w, &self.geo, sp, Some(self.i));
        let supported = a.body(self.i).and_then(|s| {
            s.margin.map(|m| {
                let ok = m > 0.0 || (s.polygon.len() < 3 && m >= -sp.contact_tol);
                (ok, m)
            })
        });
        match supported {
            Some((true, _)) => {}
            Some((false, m)) => {
                st.unsupported += 1;
                st.best_margin = if st.unsupported == 1 {
                    m
                } else {
                    st.best_margin.max(m)
                };
                return Ok(false);
            }
            None => {
                st.unsupported += 1;
                return Ok(false);
            }
        }
        if !self.in_bounds() {
            st.out_of_bounds += 1;
            return Ok(false);
        }
        for r in rels.iter().filter(|r| r.is_hard()) {
            let e = eval(&self.w, &self.geo, self.i, r, &self.p.relation)?;
            if !e.ok {
                st.hard_rel += 1;
                let v = if e.value.is_finite() {
                    e.value
                } else {
                    f64::NEG_INFINITY
                };
                if st.hard_rel == 1 || v > st.best_hard {
                    st.best_hard = v;
                    st.hard_unit = e.unit;
                    st.hard_text = format!("{}: {}", r.text(), e.message);
                }
                return Ok(false);
            }
        }
        Ok(true)
    }

    fn soft_score(&self, rels: &[Relation]) -> Result<(usize, f64)> {
        let mut unmet = 0;
        let mut viol = 0.0;
        for r in rels.iter().filter(|r| !r.is_hard()) {
            let e = eval(&self.w, &self.geo, self.i, r, &self.p.relation)?;
            if !e.ok {
                unmet += 1;
                viol += violation(r, &e);
            }
        }
        Ok((unmet, viol))
    }
}

fn violation(r: &Relation, e: &Eval) -> f64 {
    if !e.value.is_finite() {
        return 1e3;
    }
    match r {
        Relation::Near { min, max, .. } => (min - e.value).max(e.value - max).max(0.0),
        Relation::Facing { .. } => e.value.abs() / 180.0,
        Relation::Beside { max_gap, .. } => (e.value - max_gap).max(0.0) + 0.1,
        _ => e.value.abs() / 100.0 + 0.01,
    }
}

/// Area-weighted sampler over a body's faces selected by `keep(normal)`.
struct FaceSampler {
    tris: Vec<([V3; 3], V3)>,
    cum: Vec<f64>,
}

impl FaceSampler {
    fn new(g: &BodyGeo, keep: impl Fn(V3) -> bool) -> Self {
        let mut tris = Vec::new();
        let mut cum = Vec::new();
        let mut acc = 0.0;
        for (k, t) in g.tris.iter().enumerate() {
            if g.areas[k] > 0.0 && keep(g.normals[k]) {
                acc += g.areas[k];
                tris.push((*t, g.normals[k]));
                cum.push(acc);
            }
        }
        Self { tris, cum }
    }
    fn sample(&self, rng: &mut Rng) -> Option<(V3, V3)> {
        let total = *self.cum.last()?;
        let x = rng.uniform() * total;
        let k = self
            .cum
            .partition_point(|c| *c < x)
            .min(self.tris.len() - 1);
        let (t, n) = self.tris[k];
        let (mut u, mut v) = (rng.uniform(), rng.uniform());
        if u + v > 1.0 {
            u = 1.0 - u;
            v = 1.0 - v;
        }
        Some((t[0] + (t[1] - t[0]) * u + (t[2] - t[0]) * v, n))
    }
    fn centroid(&self) -> Option<V3> {
        let total = *self.cum.last()?;
        let mut prev = 0.0;
        let mut s = V3::ZERO;
        for ((t, _), c) in self.tris.iter().zip(&self.cum) {
            s += (t[0] + t[1] + t[2]) / 3.0 * (c - prev);
            prev = *c;
        }
        Some(s / total)
    }
}

pub fn place_with(
    world: &World,
    body: &str,
    rels: &[Relation],
    seed: u64,
    p: &PlaceParams,
) -> Result<Placement> {
    let i = body_index(world, body)?;
    for r in rels {
        if body_index(world, r.target())? == i {
            return Err(WorldError::Invalid(format!(
                "{} relates {body} to itself",
                r.text()
            )));
        }
    }
    let geo = WorldGeo::new(world);
    let fr = geo.frame;
    let rest = world.bodies[i].rest;
    let y0 = yaw_of(&fr, &rest);
    let tilt = Quat::from_axis_angle(fr.up, -y0) * rest.rotation;
    let support = rels
        .iter()
        .find(|r| r.is_hard())
        .map(|r| body_index(world, r.target()))
        .transpose()?;
    let mut bounds: Option<(P2, P2)> = None;
    for (j, b) in world.bodies.iter().enumerate() {
        if j == i || b.kind != BodyKind::Static {
            continue;
        }
        for v in &geo.bodies[j].verts {
            let q = fr.to2(*v);
            bounds = Some(match bounds {
                None => (q, q),
                Some((lo, hi)) => (lo.min(q), hi.max(q)),
            });
        }
    }
    let mut s = Solver {
        w: world.clone(),
        geo,
        i,
        p,
        fr,
        tilt,
        support,
        bounds,
    };

    // Position samplers.
    let cs = 30f64.to_radians().cos();
    let up_faces = support.map(|t| FaceSampler::new(&s.geo.bodies[t], |n| n.dot(fr.up) >= cs));
    let against = rels.iter().find_map(|r| match r {
        Relation::Against { target, margin } => Some((target.clone(), *margin)),
        _ => None,
    });
    let side_faces = match &against {
        Some((t, _)) => {
            let j = body_index(world, t)?;
            Some(FaceSampler::new(&s.geo.bodies[j], |n| {
                n.dot(fr.up).abs() < 0.3
            }))
        }
        None => None,
    };
    let anchor = rels
        .first()
        .map(|r| body_index(world, r.target()))
        .transpose()?;
    let body_r = {
        let g = &s.geo.bodies[i];
        fr.horizontal(g.hi - g.lo).length() * 0.5
    };

    let mut st = Stats::default();
    let mut best: Option<((usize, f64), Pose)> = None;
    let mut tried = 0;
    for k in 0..p.samples {
        tried = k + 1;
        let mut rng = Rng::stream(seed, k as u64);
        let mut yaw = if k == 0 {
            y0
        } else if rng.uniform() < 0.5 {
            y0 + (rng.uniform() * 4.0).floor() * std::f64::consts::FRAC_PI_2
        } else {
            rng.range(-std::f64::consts::PI, std::f64::consts::PI)
        };
        let c: V3 = if let Some(fs) = &up_faces {
            let q = if k == 0 {
                fs.centroid()
            } else {
                fs.sample(&mut rng).map(|x| x.0)
            };
            match q {
                Some(q) => q,
                None => break,
            }
        } else if let (Some(fs), Some((_, margin))) = (&side_faces, &against) {
            let Some((q, n)) = fs.sample(&mut rng) else {
                break;
            };
            let nh = fr.horizontal(n).normalize_or_zero();
            let back = -nh;
            yaw = back.dot(fr.e2).atan2(back.dot(fr.e1)) - std::f64::consts::FRAC_PI_2;
            let r = s.rot(yaw);
            let cl = s.com_local();
            let ext = s.w.bodies[i]
                .mesh
                .verts
                .iter()
                .map(|v| (r * (*v - cl)).dot(back))
                .fold(0.0f64, f64::max);
            q + nh * (margin + ext)
        } else if let Some(a) = anchor {
            let g = &s.geo.bodies[a];
            let near_max = rels
                .iter()
                .find_map(|r| match r {
                    Relation::Near { max, .. } => Some(*max),
                    _ => None,
                })
                .unwrap_or(1.0);
            let rad = near_max + body_r + fr.horizontal(g.hi - g.lo).length() * 0.5;
            let ca = s.com_of(a);
            let (ang, rr) = (
                rng.range(0.0, std::f64::consts::TAU),
                rad * rng.uniform().sqrt(),
            );
            ca + (fr.e1 * ang.cos() + fr.e2 * ang.sin()) * rr
        } else if let Some((lo, hi)) = bounds {
            fr.from2(P2::new(rng.range(lo.x, hi.x), rng.range(lo.y, hi.y)), 0.0)
        } else {
            s.com()
        };
        if !s.drop_at(c, yaw) {
            st.no_ground += 1;
            continue;
        }
        for _ in 0..p.refine_steps {
            s.project(rels)?;
        }
        if !s.hard_ok(rels, &mut st)? {
            continue;
        }
        let score = s.soft_score(rels)?;
        let better = best
            .as_ref()
            .is_none_or(|(b, _)| score.0 < b.0 || (score.0 == b.0 && score.1 < b.1));
        if better {
            best = Some((score, s.w.bodies[i].rest));
        }
        if score.0 == 0 {
            break;
        }
    }

    let Some((_, pose)) = best else {
        let mut why = Vec::new();
        if st.hard_rel > 0 {
            why.push(format!(
                "{} samples failed {} (best {:.1} {})",
                st.hard_rel, st.hard_text, st.best_hard, st.hard_unit
            ));
        }
        if st.penetrating > 0 {
            why.push(format!(
                "{} samples penetrate another body (shallowest {:.1} cm)",
                st.penetrating,
                st.best_pen * 100.0
            ));
        }
        if st.unsupported > 0 {
            why.push(format!(
                "{} samples unsupported (best margin {:.1} cm)",
                st.unsupported,
                st.best_margin * 100.0
            ));
        }
        if st.out_of_bounds > 0 {
            why.push(format!("{} samples out of bounds", st.out_of_bounds));
        }
        if st.no_ground > 0 {
            why.push(format!("{} samples had nothing below", st.no_ground));
        }
        return Err(WorldError::Invalid(format!(
            "place {body}: no pose met the hard rules in {tried} samples; {}",
            why.join("; ")
        )));
    };
    s.set(pose);
    let mut findings = Vec::new();
    for r in rels {
        let e = eval(&s.w, &s.geo, i, r, &p.relation)?;
        let sev = if e.ok { Severity::Pass } else { Severity::Warn };
        findings.push(to_finding(&s.w, i, r, &e, sev));
    }
    Ok(Placement {
        pose,
        report: Report { findings },
        samples_tried: tried,
    })
}
