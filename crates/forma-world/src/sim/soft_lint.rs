//! Findings and queries for soft objects (same [`Finding`] shape as the rest).
//!
//! | code | severity | value / limit | meaning |
//! |---|---|---|---|
//! | `SOFT_PENETRATION` | fail | deepest particle inside a rigid collider, m / 0.1 mm | the surface went through a body |
//! | `SOFT_SELF_INTERSECT` | fail | intersecting triangle pairs / 0 | the cloth passes through itself |
//! | `SOFT_OVERSTRETCH` | fail | largest edge strain / material's working strain | the load would tear the fabric, or the solver under-resolves it (resolution too low) |
//! | `SOFT_NOT_SETTLED` | warn | fastest particle at the end, m/s / settle speed | still moving when the budget ran out |
//! | `SOFT_FALLING` | fail | drop below the lowest body, m / 0.1 m | nothing holds it: it falls for ever |
//!
//! Overstretch is told apart by the edge force: if the solver's force on the worst edge
//! reaches what the material carries at its working strain (`k·ε_max·l₀`, `k` from its tensile
//! rigidity), the load is real ("tears" when past the break strain); otherwise the stretch is
//! solver compliance (too few particles/iterations for the load path: "resolution too low").
//!
//! Every finding is `Provenance::Simulated { seed, dt }`; the solver settings of each object are
//! in `SoftObjectInfo::settings` (label in [`SoftAnswer::solver`]).
//!
//! The self-intersection check here is an edge-through-triangle test over a uniform grid; the
//! tests use an independent triangle–triangle interval test.

use std::collections::BTreeMap;

use super::soft::{SoftKind, SoftSim};
use crate::math::{up_of, V3};
use crate::types::{Finding, Provenance, Report, Severity};

/// Deepest allowed particle penetration into a rigid collider, m (numerical tolerance).
pub const PENETRATION_LIMIT: f64 = 1e-4;
/// Fall below the lowest body that counts as falling for ever, m.
pub const FALL_MARGIN: f64 = 0.1;

/// An answer with its provenance and the solver settings that produced it.
#[derive(Clone, Debug, PartialEq)]
pub struct SoftAnswer<T> {
    pub value: T,
    pub how: Provenance,
    pub solver: String,
}

fn answer<T>(sim: &SoftSim, k: usize, value: T) -> SoftAnswer<T> {
    SoftAnswer {
        value,
        how: sim.how(),
        solver: sim.objects()[k].settings.label(),
    }
}

/// Deepest penetration of `points` into any engine body's collider: `(depth, body index,
/// point index)`; depth 0 when none is inside.
pub fn penetration(sim: &SoftSim, points: &[V3]) -> (f64, usize, usize) {
    let phys = sim.engine().physics();
    let mut best = (0.0, usize::MAX, usize::MAX);
    for (bi, eb) in sim.engine().bodies().iter().enumerate() {
        let Some(co) = phys.colliders.get(eb.collider) else {
            continue;
        };
        let aabb = co.compute_aabb();
        for (pi, p) in points.iter().enumerate() {
            if p.cmplt(aabb.mins).any() || p.cmpgt(aabb.maxs).any() {
                continue;
            }
            let proj = co.shape().project_point(co.position(), *p, true);
            if proj.is_inside {
                let surf = co.shape().project_point(co.position(), *p, false);
                let d = (surf.point - *p).length();
                if d > best.0 {
                    best = (d, bi, pi);
                }
            }
        }
    }
    best
}

/// Smallest distance from any of `points` to body `bi`'s collider surface (0 when inside).
pub fn min_distance(sim: &SoftSim, points: &[V3], bi: usize) -> f64 {
    let phys = sim.engine().physics();
    let Some(co) = sim
        .engine()
        .bodies()
        .get(bi)
        .and_then(|eb| phys.colliders.get(eb.collider))
    else {
        return f64::INFINITY;
    };
    points
        .iter()
        .map(|p| co.shape().distance_to_point(co.position(), *p, true))
        .fold(f64::INFINITY, f64::min)
}

/// Does soft object `k` touch body `body` (some particle within its skin + `eps`)?
pub fn touches(sim: &SoftSim, k: usize, body: &str, eps: f64) -> Option<SoftAnswer<bool>> {
    let bi = sim.engine().index_of(body)?;
    let d = min_distance(sim, &sim.positions(k), bi);
    Some(answer(sim, k, d <= sim.objects()[k].settings.skin + eps))
}

/// Largest drop of object `k` below its supports, m: for a rope, below the chord between its
/// ends; for a cloth or prop, below the lowest held particle (or its starting top when nothing
/// holds it).
pub fn max_sag(sim: &SoftSim, k: usize) -> SoftAnswer<f64> {
    let up = up_of(sim.engine().rules().gravity);
    let x = sim.positions(k);
    let o = &sim.objects()[k];
    let sag = if o.kind == SoftKind::Rope && x.len() >= 2 {
        let (a, b) = (x[0], x[x.len() - 1]);
        let d = b - a;
        let horiz = d - up * d.dot(up);
        let hl = horiz.length();
        x.iter()
            .map(|p| {
                let s = if hl > 1e-12 {
                    ((*p - a).dot(horiz) / (hl * hl)).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let chord = a + d * s;
                (chord - *p).dot(up)
            })
            .fold(0.0, f64::max)
    } else {
        let held: Vec<f64> = o
            .pinned
            .iter()
            .chain(o.attached.iter().map(|a| &a.0))
            .map(|&i| x[i as usize].dot(up))
            .collect();
        let top = if held.is_empty() {
            x.iter().map(|p| p.dot(up)).fold(f64::MIN, f64::max)
        } else {
            held.iter().copied().fold(f64::MAX, f64::min)
        };
        let low = x.iter().map(|p| p.dot(up)).fold(f64::MAX, f64::min);
        (top - low).max(0.0)
    };
    answer(sim, k, sag)
}

/// Is object `k` at rest (asleep, or fastest particle under the settle speed)?
pub fn is_settled(sim: &SoftSim, k: usize) -> SoftAnswer<bool> {
    let v = sim.max_speed(k);
    answer(sim, k, sim.is_sleeping(k) || v < settle_speed(sim))
}

/// The settle speed: the rigid bodies' sleep speed `sleep_accel·|g|·0.5 s`.
pub fn settle_speed(sim: &SoftSim) -> f64 {
    let p = sim.engine().profile();
    (p.sleep_accel * sim.engine().rules().gravity.length() * 0.5).max(1e-3)
}

/// Largest structural-edge strain of object `k` at `points`: `(strain, edge index)`.
pub fn max_strain(sim: &SoftSim, k: usize, points: &[V3]) -> (f64, usize) {
    sim.objects()[k]
        .edges
        .iter()
        .enumerate()
        .map(|(j, (e, l0, _))| {
            let l = (points[e[0] as usize] - points[e[1] as usize]).length();
            (l / l0.max(1e-12) - 1.0, j)
        })
        .fold((0.0, 0), |a, b| if b.0 > a.0 { b } else { a })
}

/// Number of intersecting non-adjacent triangle pairs of a mesh, and the first pair found
/// (in index order). Edge-through-triangle test over a uniform grid.
pub fn self_intersections(x: &[V3], tris: &[[u32; 3]]) -> (usize, Option<(usize, usize)>) {
    if tris.is_empty() {
        return (0, None);
    }
    let mean = tris
        .iter()
        .map(|t| (x[t[0] as usize] - x[t[1] as usize]).length())
        .sum::<f64>()
        / tris.len() as f64;
    let cell = (2.0 * mean).max(1e-6);
    let key = |p: V3| {
        (
            (p.x / cell).floor() as i64,
            (p.y / cell).floor() as i64,
            (p.z / cell).floor() as i64,
        )
    };
    let mut grid: BTreeMap<(i64, i64, i64), Vec<usize>> = BTreeMap::new();
    for (ti, t) in tris.iter().enumerate() {
        let p = t.map(|i| x[i as usize]);
        let lo = key(p[0].min(p[1]).min(p[2]));
        let hi = key(p[0].max(p[1]).max(p[2]));
        for i in lo.0..=hi.0 {
            for j in lo.1..=hi.1 {
                for k in lo.2..=hi.2 {
                    grid.entry((i, j, k)).or_default().push(ti);
                }
            }
        }
    }
    let mut pairs = std::collections::BTreeSet::new();
    for list in grid.values() {
        for (ai, &a) in list.iter().enumerate() {
            for &b in &list[ai + 1..] {
                let (ta, tb) = (tris[a], tris[b]);
                if ta.iter().any(|v| tb.contains(v)) {
                    continue;
                }
                let key = (a.min(b), a.max(b));
                if pairs.contains(&key) {
                    continue;
                }
                let pa = ta.map(|i| x[i as usize]);
                let pb = tb.map(|i| x[i as usize]);
                if tris_cross(&pa, &pb) {
                    pairs.insert(key);
                }
            }
        }
    }
    (pairs.len(), pairs.iter().next().copied())
}

/// Whether some edge of either triangle passes through the other (closed segment vs open
/// triangle, exact orientation signs in floating point).
fn tris_cross(a: &[V3; 3], b: &[V3; 3]) -> bool {
    (0..3).any(|k| seg_tri(a[k], a[(k + 1) % 3], b))
        || (0..3).any(|k| seg_tri(b[k], b[(k + 1) % 3], a))
}

fn seg_tri(p: V3, q: V3, t: &[V3; 3]) -> bool {
    let n = (t[1] - t[0]).cross(t[2] - t[0]);
    let dp = (p - t[0]).dot(n);
    let dq = (q - t[0]).dot(n);
    if (dp > 0.0 && dq > 0.0) || (dp < 0.0 && dq < 0.0) || dp == dq {
        return false;
    }
    let s = dp / (dp - dq);
    let r = p + (q - p) * s;
    let c0 = (t[1] - t[0]).cross(r - t[0]).dot(n);
    let c1 = (t[2] - t[1]).cross(r - t[1]).dot(n);
    let c2 = (t[0] - t[2]).cross(r - t[2]).dot(n);
    (c0 > 0.0 && c1 > 0.0 && c2 > 0.0) || (c0 < 0.0 && c1 < 0.0 && c2 < 0.0)
}

#[derive(Clone, Debug, Default)]
struct Worst {
    value: f64,
    frame: usize,
    detail: usize,
    first: Option<usize>,
    last: usize,
    extra: f64,
}

impl Worst {
    fn see(&mut self, value: f64, frame: usize, detail: usize, over: bool) {
        if over {
            self.first.get_or_insert(frame);
            self.last = frame;
        }
        if value > self.value {
            self.value = value;
            self.frame = frame;
            self.detail = detail;
        }
    }
}

/// Collects per-frame observations of a run and turns them into findings.
pub struct RunWatch {
    pen: Vec<Worst>,
    selfx: Vec<Worst>,
    strain: Vec<Worst>,
}

impl RunWatch {
    pub fn new(sim: &SoftSim) -> Self {
        let n = sim.objects().len();
        Self {
            pen: vec![Worst::default(); n],
            selfx: vec![Worst::default(); n],
            strain: vec![Worst::default(); n],
        }
    }

    /// Observes output frame `f` (positions of every object).
    pub fn observe_frame(&mut self, sim: &SoftSim, f: usize, positions: &[Vec<V3>]) {
        for (k, x) in positions.iter().enumerate() {
            let o = &sim.objects()[k];
            let (d, bi, _) = penetration(sim, x);
            self.pen[k].see(d, f, bi, d > PENETRATION_LIMIT);
            if o.kind == SoftKind::Cloth {
                let (n, _) = self_intersections(x, &o.tris);
                self.selfx[k].see(n as f64, f, 0, n > 0);
            }
            let (s, j) = max_strain(sim, k, x);
            let over = s > o.material.max_strain.value;
            if s > self.strain[k].value {
                // Edge force at the current step (the frame was sampled from it).
                let force = if o.kind == SoftKind::Prop {
                    0.0
                } else {
                    sim.edge_force(k, j)
                };
                self.strain[k].extra = force;
            }
            self.strain[k].see(s, f, j, over);
        }
    }

    /// Findings of the run, frames counted from `frame_start`.
    pub fn finish(&self, sim: &SoftSim, frame_start: i32) -> Report {
        let how = sim.how();
        let mut out = Vec::new();
        let fr = |w: &Worst| {
            w.first
                .map(|a| (frame_start + a as i32, frame_start + w.last as i32))
        };
        let up = up_of(sim.engine().rules().gravity);
        let floor = {
            let phys = sim.engine().physics();
            sim.engine()
                .bodies()
                .iter()
                .filter_map(|eb| phys.colliders.get(eb.collider))
                .map(|co| {
                    let a = co.compute_aabb();
                    // Lowest corner along `up`.
                    let mut lo = f64::MAX;
                    for c in 0..8 {
                        let p = V3::new(
                            if c & 1 == 0 { a.mins.x } else { a.maxs.x },
                            if c & 2 == 0 { a.mins.y } else { a.maxs.y },
                            if c & 4 == 0 { a.mins.z } else { a.maxs.z },
                        );
                        lo = lo.min(p.dot(up));
                    }
                    lo
                })
                .fold(f64::MAX, f64::min)
        };
        for (k, o) in sim.objects().iter().enumerate() {
            let subject = o.name.clone();
            let p = &self.pen[k];
            if p.value > PENETRATION_LIMIT {
                let body = sim
                    .engine()
                    .bodies()
                    .get(p.detail)
                    .map_or("?", |b| b.name.as_str());
                out.push(Finding {
                    code: "SOFT_PENETRATION".into(),
                    severity: Severity::Fail,
                    subject: subject.clone(),
                    frames: fr(p),
                    value: p.value,
                    limit: PENETRATION_LIMIT,
                    unit: "m",
                    message: format!("{:.1} mm inside '{body}'", p.value * 1e3),
                    fix: Some(
                        "raise fidelity (finer cloth, smaller steps) or slow the motion".into(),
                    ),
                    how: how.clone(),
                });
            }
            let s = &self.selfx[k];
            if s.value > 0.0 {
                out.push(Finding {
                    code: "SOFT_SELF_INTERSECT".into(),
                    severity: Severity::Fail,
                    subject: subject.clone(),
                    frames: fr(s),
                    value: s.value,
                    limit: 0.0,
                    unit: "pairs",
                    message: format!("{} triangle pairs pass through each other", s.value),
                    fix: Some(if o.settings.self_contacts {
                        "raise fidelity or drop it from lower".into()
                    } else {
                        "enable self-collision".into()
                    }),
                    how: how.clone(),
                });
            }
            let st = &self.strain[k];
            let lim = o.material.max_strain.value;
            if st.value > lim {
                let (e, l0, kk) = o
                    .edges
                    .get(st.detail)
                    .copied()
                    .unwrap_or(([0, 0], 0.0, 0.0));
                let _ = e;
                let carry = kk * lim * l0;
                let real = kk > 0.0 && st.extra >= carry;
                let tears = real && st.value > o.material.break_strain.value;
                out.push(Finding {
                    code: "SOFT_OVERSTRETCH".into(),
                    severity: Severity::Fail,
                    subject: subject.clone(),
                    frames: fr(st),
                    value: st.value,
                    limit: lim,
                    unit: "strain",
                    message: if tears {
                        format!(
                            "stretched {:.0} %: the load would tear the {}",
                            st.value * 100.0,
                            o.material.name
                        )
                    } else if real {
                        format!(
                            "stretched {:.1} %: load beyond the {}'s working range",
                            st.value * 100.0,
                            o.material.name
                        )
                    } else {
                        format!(
                            "stretched {:.1} % by the solver: resolution too low for this load",
                            st.value * 100.0
                        )
                    },
                    fix: Some(if real {
                        "lighten the load or choose a stronger material".into()
                    } else {
                        "raise fidelity".into()
                    }),
                    how: how.clone(),
                });
            }
            let x = sim.positions(k);
            let v = sim.max_speed(k);
            if !sim.is_sleeping(k) && v >= settle_speed(sim) {
                out.push(Finding {
                    code: "SOFT_NOT_SETTLED".into(),
                    severity: Severity::Warn,
                    subject: subject.clone(),
                    frames: None,
                    value: v,
                    limit: settle_speed(sim),
                    unit: "m/s",
                    message: format!("still moving at {v:.3} m/s at the end"),
                    fix: Some("simulate longer or add air drag".into()),
                    how: how.clone(),
                });
            }
            if !o.is_held() && floor < f64::MAX {
                let low = x.iter().map(|p| p.dot(up)).fold(f64::MAX, f64::min);
                if low < floor - FALL_MARGIN {
                    out.push(Finding {
                        code: "SOFT_FALLING".into(),
                        severity: Severity::Fail,
                        subject,
                        frames: None,
                        value: floor - low,
                        limit: FALL_MARGIN,
                        unit: "m",
                        message: "unpinned and below every body: it falls for ever".into(),
                        fix: Some("pin it or put something under it".into()),
                        how: how.clone(),
                    });
                }
            }
        }
        Report { findings: out }
    }
}
