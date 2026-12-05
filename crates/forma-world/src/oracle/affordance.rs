//! Affordances: where things can be put, sat on, stood on and climbed.
//!
//! **Support surfaces.** Triangles whose normal is within `max_tilt_deg` of up (opposite to
//! gravity) are clustered per body into connected patches (shared welded vertex) at the same
//! height (within `height_merge`). Each patch reports its height, exact area, convex 2D
//! outline in the frame perpendicular to gravity, minimum-area rectangle size, the height
//! above the first *other* body below its centroid ("ground"), and its free area (fraction
//! of a deterministic area-weighted sample grid with no body within `clearance` above it
//! and not inside a closed body, `Estimated { GRID_SAMPLED }`).
//!
//! **Classification** (first match):
//! - `Floor`: area ≥ `floor_min_area` and nothing of another body below it.
//! - `Step`: member of a staircase (below).
//! - `Seat`: height above ground in `seat_range` (default 0.30–0.60 m; pass a character's
//!   knee height to tailor it), short side ≥ `seat_min_width`.
//! - `Tabletop`: height above ground in `table_range` (default 0.60–1.20 m), area ≥
//!   `table_min_area`, short side ≥ `table_min_width`.
//! - `Other`.
//!
//! **Staircases.** A chain of ≥ 3 surfaces ordered by height where each riser is in
//! `riser_range` (default 0.10–0.25 m), consecutive outlines are within `step_gap`
//! horizontally and do not overlap, and each step advances within 45° of the previous
//! step's direction. Tread depth is the outline's extent along the ascent direction.

use std::collections::HashMap;

use super::poly2::{self, P2};
use super::{Frame, WorldGeo};
use crate::math::V3;
use crate::types::{Provenance, World};

#[derive(Clone, Copy, Debug)]
pub struct AffordanceParams {
    pub max_tilt_deg: f64,
    pub height_merge: f64,
    pub min_area: f64,
    pub floor_min_area: f64,
    pub seat_range: (f64, f64),
    pub seat_min_width: f64,
    pub table_range: (f64, f64),
    pub table_min_area: f64,
    pub table_min_width: f64,
    pub riser_range: (f64, f64),
    pub tread_min: f64,
    pub step_gap: f64,
    pub clearance: f64,
    /// Approximate number of free-area samples per surface.
    pub samples: usize,
}

impl Default for AffordanceParams {
    fn default() -> Self {
        Self {
            max_tilt_deg: 10.0,
            height_merge: 0.01,
            min_area: 0.005,
            floor_min_area: 1.0,
            seat_range: (0.30, 0.60),
            seat_min_width: 0.25,
            table_range: (0.60, 1.20),
            table_min_area: 0.15,
            table_min_width: 0.30,
            riser_range: (0.10, 0.25),
            tread_min: 0.20,
            step_gap: 0.05,
            clearance: 0.10,
            samples: 400,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfaceKind {
    Floor,
    Step,
    Seat,
    Tabletop,
    Other,
}

#[derive(Clone, Debug)]
pub struct Surface {
    pub body: String,
    pub kind: SurfaceKind,
    /// Height along up (world origin at 0), metres.
    pub height: f64,
    /// Height above the first other body below the centroid (0 if none).
    pub height_above_ground: f64,
    /// Exact area of the patch, m².
    pub area: f64,
    /// Convex outline in `(e1, e2)` coordinates (see [`Frame`]), counter-clockwise.
    pub outline: Vec<P2>,
    pub centroid: V3,
    /// Minimum-area rectangle: `(long side, short side)`, metres.
    pub size: (f64, f64),
    /// Area with no body within `clearance` above, m² (`free_how`).
    pub free_area: f64,
    pub free_how: Provenance,
}

#[derive(Clone, Debug)]
pub struct Staircase {
    /// Indices into [`Affordances::surfaces`], bottom to top.
    pub steps: Vec<usize>,
    /// Mean riser height, metres.
    pub riser: f64,
    /// Mean tread depth along `direction`, metres (top step excluded: it may be a landing).
    pub tread: f64,
    /// Horizontal unit ascent direction.
    pub direction: V3,
}

#[derive(Clone, Debug, Default)]
pub struct Affordances {
    pub surfaces: Vec<Surface>,
    pub stairs: Vec<Staircase>,
}

impl Affordances {
    pub fn of_kind(&self, k: SurfaceKind) -> impl Iterator<Item = &Surface> {
        self.surfaces.iter().filter(move |s| s.kind == k)
    }
    pub fn seats(&self) -> impl Iterator<Item = &Surface> {
        self.of_kind(SurfaceKind::Seat)
    }
    pub fn tabletops(&self) -> impl Iterator<Item = &Surface> {
        self.of_kind(SurfaceKind::Tabletop)
    }
    pub fn floors(&self) -> impl Iterator<Item = &Surface> {
        self.of_kind(SurfaceKind::Floor)
    }
    /// Surfaces owned by `body`.
    pub fn of_body<'a>(&'a self, body: &'a str) -> impl Iterator<Item = &'a Surface> {
        self.surfaces.iter().filter(move |s| s.body == body)
    }
}

fn find(parent: &mut [usize], x: usize) -> usize {
    let mut r = x;
    while parent[r] != r {
        r = parent[r];
    }
    let mut y = x;
    while parent[y] != r {
        let nx = parent[y];
        parent[y] = r;
        y = nx;
    }
    r
}

/// Minimum-area enclosing rectangle of a convex polygon: `(long, short, long-side axis)`.
pub fn min_rect(hull: &[P2]) -> (f64, f64, P2) {
    let n = hull.len();
    if n < 2 {
        return (0.0, 0.0, P2::new(1.0, 0.0));
    }
    let mut best = (f64::MAX, 0.0, 0.0, P2::new(1.0, 0.0));
    for i in 0..n {
        let d = hull[(i + 1) % n] - hull[i];
        let l = d.length();
        if l <= 0.0 {
            continue;
        }
        let u = d / l;
        let v = P2::new(-u.y, u.x);
        let (mut a0, mut a1, mut b0, mut b1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
        for p in hull {
            let (a, b) = (p.dot(u), p.dot(v));
            a0 = a0.min(a);
            a1 = a1.max(a);
            b0 = b0.min(b);
            b1 = b1.max(b);
        }
        let (w, h) = (a1 - a0, b1 - b0);
        if w * h < best.0 {
            best = if w >= h {
                (w * h, w, h, u)
            } else {
                (w * h, h, w, v)
            };
        }
    }
    (best.1, best.2, best.3)
}

struct Patch {
    body: usize,
    tris: Vec<[V3; 3]>,
    area: f64,
    height: f64,
}

fn patches(geo: &WorldGeo, p: &AffordanceParams) -> Vec<Patch> {
    let up = geo.frame.up;
    let ct = p.max_tilt_deg.to_radians().cos();
    let mut out = Vec::new();
    for (bi, g) in geo.bodies.iter().enumerate() {
        let ids: Vec<usize> = (0..g.tris.len())
            .filter(|&k| g.areas[k] > 0.0 && g.normals[k].dot(up) >= ct)
            .collect();
        if ids.is_empty() {
            continue;
        }
        let q = (g.hi - g.lo).length().max(1e-9) * 1e-9;
        let key = |v: V3| {
            (
                (v.x / q).round() as i64,
                (v.y / q).round() as i64,
                (v.z / q).round() as i64,
            )
        };
        let h: Vec<f64> = ids
            .iter()
            .map(|&k| {
                let t = &g.tris[k];
                ((t[0] + t[1] + t[2]) / 3.0).dot(up)
            })
            .collect();
        let mut parent: Vec<usize> = (0..ids.len()).collect();
        let mut by_vert: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
        for (li, &k) in ids.iter().enumerate() {
            for v in g.tris[k] {
                by_vert.entry(key(v)).or_default().push(li);
            }
        }
        let mut keys: Vec<_> = by_vert.keys().copied().collect();
        keys.sort_unstable();
        for kk in keys {
            let list = &by_vert[&kk];
            for w in list.windows(2) {
                let (a, b) = (w[0], w[1]);
                if (h[a] - h[b]).abs() <= p.height_merge {
                    let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
                    if ra != rb {
                        parent[ra.max(rb)] = ra.min(rb);
                    }
                }
            }
        }
        let mut groups: Vec<(usize, Vec<usize>)> = Vec::new();
        for li in 0..ids.len() {
            let r = find(&mut parent, li);
            match groups.iter_mut().find(|g| g.0 == r) {
                Some(gr) => gr.1.push(li),
                None => groups.push((r, vec![li])),
            }
        }
        for (_, members) in groups {
            let area: f64 = members.iter().map(|&li| g.areas[ids[li]]).sum();
            if area < p.min_area {
                continue;
            }
            let height = members
                .iter()
                .map(|&li| h[li] * g.areas[ids[li]])
                .sum::<f64>()
                / area;
            out.push(Patch {
                body: bi,
                tris: members.iter().map(|&li| g.tris[ids[li]]).collect(),
                area,
                height,
            });
        }
    }
    out
}

fn free_area(pa: &Patch, geo: &WorldGeo, p: &AffordanceParams) -> f64 {
    let up = geo.frame.up;
    let s2 = (pa.area / p.samples.max(1) as f64).max(1e-12);
    let mut free = 0.0;
    for t in &pa.tris {
        let a = 0.5 * (t[1] - t[0]).cross(t[2] - t[0]).length();
        let k = ((a / s2).sqrt().ceil() as usize).max(1);
        let w = a / (k * k) as f64;
        let kf = k as f64;
        let mut test = |u: f64, v: f64| {
            let q = t[0] + (t[1] - t[0]) * u + (t[2] - t[0]) * v + up * 1e-4;
            if geo.raycast(q, up, p.clearance, |_| false).is_none()
                && !geo.inside_closed(q, |_| false)
            {
                free += w;
            }
        };
        // k² sub-triangles: k(k+1)/2 upright and k(k-1)/2 inverted, sampled at centroids.
        for i in 0..k {
            for j in 0..k - i {
                test((i as f64 + 1.0 / 3.0) / kf, (j as f64 + 1.0 / 3.0) / kf);
                if i + j + 2 <= k {
                    test((i as f64 + 2.0 / 3.0) / kf, (j as f64 + 2.0 / 3.0) / kf);
                }
            }
        }
    }
    free
}

/// All support surfaces and staircases of the world at rest.
pub fn affordances(world: &World, p: &AffordanceParams) -> Affordances {
    let geo = WorldGeo::new(world);
    affordances_geo(world, &geo, p)
}

pub fn affordances_geo(world: &World, geo: &WorldGeo, p: &AffordanceParams) -> Affordances {
    let fr: Frame = geo.frame;
    let pats = patches(geo, p);
    let min_h = pats.iter().map(|q| q.height).fold(f64::MAX, f64::min);
    let mut surfaces: Vec<Surface> = Vec::new();
    for pa in &pats {
        let pts: Vec<P2> = pa.tris.iter().flatten().map(|v| fr.to2(*v)).collect();
        let outline = poly2::convex_hull(&pts);
        let c = pa
            .tris
            .iter()
            .map(|t| {
                let a = 0.5 * (t[1] - t[0]).cross(t[2] - t[0]).length();
                (t[0] + t[1] + t[2]) / 3.0 * a
            })
            .fold(V3::ZERO, |s, v| s + v)
            / pa.area;
        let below = geo.raycast(c - fr.up * 1e-4, -fr.up, 1e4, |j| j == pa.body);
        let above_ground = match below {
            Some((_, _, hp, _)) => pa.height - fr.height(hp),
            None if pa.height - min_h <= p.height_merge => 0.0,
            None => pa.height - min_h,
        };
        let (long, short, _) = min_rect(&outline);
        surfaces.push(Surface {
            body: world.bodies[pa.body].name.clone(),
            kind: SurfaceKind::Other,
            height: pa.height,
            height_above_ground: above_ground,
            area: pa.area,
            outline,
            centroid: c,
            size: (long, short),
            free_area: free_area(pa, geo, p),
            free_how: Provenance::Estimated {
                reason: "GRID_SAMPLED".into(),
            },
        });
    }
    let stairs = find_stairs(&surfaces, &fr, p);
    for s in &mut surfaces {
        let h = s.height_above_ground;
        s.kind = if s.area >= p.floor_min_area && h <= p.height_merge {
            SurfaceKind::Floor
        } else if h >= p.seat_range.0 && h <= p.seat_range.1 && s.size.1 >= p.seat_min_width {
            SurfaceKind::Seat
        } else if h >= p.table_range.0
            && h <= p.table_range.1
            && s.area >= p.table_min_area
            && s.size.1 >= p.table_min_width
        {
            SurfaceKind::Tabletop
        } else {
            SurfaceKind::Other
        };
    }
    for st in &stairs {
        for &i in &st.steps {
            if surfaces[i].kind != SurfaceKind::Floor {
                surfaces[i].kind = SurfaceKind::Step;
            }
        }
    }
    Affordances { surfaces, stairs }
}

fn extent_along(outline: &[P2], d: P2) -> f64 {
    let (lo, hi) = outline.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| {
        (lo.min(p.dot(d)), hi.max(p.dot(d)))
    });
    if lo > hi {
        0.0
    } else {
        hi - lo
    }
}

fn find_stairs(s: &[Surface], fr: &Frame, p: &AffordanceParams) -> Vec<Staircase> {
    let mut order: Vec<usize> = (0..s.len()).filter(|&i| s[i].outline.len() >= 3).collect();
    order.sort_by(|&a, &b| s[a].height.total_cmp(&s[b].height).then(a.cmp(&b)));
    let n = order.len();
    // Edge i → j when j is a plausible next step above i.
    let link = |i: usize, j: usize| -> bool {
        let (a, b) = (&s[i], &s[j]);
        let r = b.height - a.height;
        if r < p.riser_range.0 || r > p.riser_range.1 {
            return false;
        }
        if poly2::distance(&a.outline, &b.outline) > p.step_gap {
            return false;
        }
        let ov = poly2::area(&poly2::clip(&a.outline, &b.outline)).abs();
        ov <= 0.05 * a.area.min(b.area)
    };
    // Longest chain by dynamic programming over height order.
    let mut best_len = vec![1usize; n];
    let mut prev = vec![usize::MAX; n];
    for jj in 0..n {
        for ii in 0..jj {
            let (i, j) = (order[ii], order[jj]);
            if best_len[ii] + 1 > best_len[jj] && link(i, j) {
                let dir_ok = if prev[ii] == usize::MAX {
                    true
                } else {
                    let k = order[prev[ii]];
                    let d1 = fr
                        .horizontal(s[i].centroid - s[k].centroid)
                        .normalize_or_zero();
                    let d2 = fr
                        .horizontal(s[j].centroid - s[i].centroid)
                        .normalize_or_zero();
                    d1.dot(d2) >= std::f64::consts::FRAC_1_SQRT_2
                };
                if dir_ok {
                    best_len[jj] = best_len[ii] + 1;
                    prev[jj] = ii;
                }
            }
        }
    }
    let mut used = vec![false; n];
    let mut ends: Vec<usize> = (0..n).collect();
    ends.sort_by(|&a, &b| best_len[b].cmp(&best_len[a]).then(a.cmp(&b)));
    let mut out = Vec::new();
    for e in ends {
        if best_len[e] < 3 || used[e] {
            continue;
        }
        let mut chain = Vec::new();
        let mut k = e;
        loop {
            chain.push(k);
            if prev[k] == usize::MAX {
                break;
            }
            k = prev[k];
        }
        if chain.iter().any(|&c| used[c]) {
            continue;
        }
        chain.reverse();
        for &c in &chain {
            used[c] = true;
        }
        let steps: Vec<usize> = chain.iter().map(|&c| order[c]).collect();
        let dir = fr
            .horizontal(s[steps[steps.len() - 1]].centroid - s[steps[0]].centroid)
            .normalize_or_zero();
        let d2 = fr.to2(dir);
        let risers: Vec<f64> = steps
            .windows(2)
            .map(|w| s[w[1]].height - s[w[0]].height)
            .collect();
        let treads: Vec<f64> = steps[..steps.len() - 1]
            .iter()
            .map(|&i| extent_along(&s[i].outline, d2))
            .collect();
        let tread = treads.iter().sum::<f64>() / treads.len() as f64;
        if tread < p.tread_min {
            continue;
        }
        out.push(Staircase {
            riser: risers.iter().sum::<f64>() / risers.len() as f64,
            tread,
            direction: dir,
            steps,
        });
    }
    out
}
