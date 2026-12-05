//! Stage understanding (R3 §2.3 steps 1–2): a walkability grid sampled from the static stage by
//! ray casts along −up, step-height and slope limits scaled by the character's leg length,
//! obstacle inflation by the body radius, a deterministic shortest-path search, string
//! pulling, and resolution of named targets (`near(table)`, `on(chair)`).

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::math::V3;
use crate::types::World;

use super::frame::{Ground, Stage};

/// Walkability limits for one character.
#[derive(Clone, Copy, Debug)]
pub struct NavLimits {
    /// Largest step up/down between neighbouring cells, m (0.30·L).
    pub step_max: f64,
    /// Steepest walkable slope, rad (min(atan μ, 30°)).
    pub slope_max: f64,
    /// Body radius for obstacle inflation, m.
    pub radius: f64,
    /// Cell size, m.
    pub cell: f64,
}

impl NavLimits {
    pub fn for_character(leg_length: f64, height: f64) -> Self {
        Self {
            step_max: 0.30 * leg_length,
            slope_max: 30f64.to_radians(),
            radius: 0.22 * height / 1.75,
            cell: 0.05,
        }
    }
}

const FREE: u8 = 2;
const NEAR: u8 = 1;
const BLOCKED: u8 = 0;

/// Height map of the walkable stage, ground frame.
pub struct WalkGrid {
    pub x0: f64,
    pub y0: f64,
    pub cell: f64,
    pub nx: usize,
    pub ny: usize,
    /// Surface height per cell (NaN = nothing there).
    pub h: Vec<f64>,
    /// 2 = free, 1 = walkable but within the body radius of an edge (allowed, penalized), 0 = not walkable.
    pub class: Vec<u8>,
    pub body: Vec<usize>,
    pub limits: NavLimits,
}

impl WalkGrid {
    /// Sample the stage over `[lo, hi]` (ground x/y).
    pub fn build(stage: &Stage, lo: (f64, f64), hi: (f64, f64), limits: NavLimits) -> Self {
        let cell = limits.cell;
        let nx = (((hi.0 - lo.0) / cell).ceil() as usize).clamp(1, 1200);
        let ny = (((hi.1 - lo.1) / cell).ceil() as usize).clamp(1, 1200);
        let mut h = vec![f64::NAN; nx * ny];
        let mut walk = vec![false; nx * ny];
        let mut body = vec![usize::MAX; nx * ny];
        let cos_max = limits.slope_max.cos();
        for j in 0..ny {
            for i in 0..nx {
                let (x, y) = (
                    lo.0 + (i as f64 + 0.5) * cell,
                    lo.1 + (j as f64 + 0.5) * cell,
                );
                if let Some(hit) = stage.surface(x, y) {
                    let k = j * nx + i;
                    h[k] = hit.h;
                    body[k] = hit.body;
                    let mu = stage.friction(hit.body);
                    let slope_ok = hit.n.z >= cos_max
                        && (1.0 - hit.n.z * hit.n.z).max(0.0).sqrt() <= mu * hit.n.z + 1e-9;
                    walk[k] = slope_ok;
                }
            }
        }
        // Edge cells: a 4-neighbour drop/rise beyond the step limit, or a non-walkable neighbour.
        let mut edge = vec![false; nx * ny];
        for j in 0..ny {
            for i in 0..nx {
                let k = j * nx + i;
                if !walk[k] {
                    edge[k] = true;
                    continue;
                }
                let nb = [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)];
                for (di, dj) in nb {
                    let (ii, jj) = (i as i64 + di, j as i64 + dj);
                    if ii < 0 || jj < 0 || ii >= nx as i64 || jj >= ny as i64 {
                        continue;
                    }
                    let kk = jj as usize * nx + ii as usize;
                    if !walk[kk] || (h[kk] - h[k]).abs() > limits.step_max {
                        edge[k] = true;
                    }
                }
            }
        }
        let r = limits.radius;
        let rc = (r / cell).ceil() as i64;
        let mut class = vec![BLOCKED; nx * ny];
        for j in 0..ny {
            for i in 0..nx {
                let k = j * nx + i;
                if !walk[k] {
                    continue;
                }
                let mut near = false;
                'outer: for dj in -rc..=rc {
                    for di in -rc..=rc {
                        let (ii, jj) = (i as i64 + di, j as i64 + dj);
                        if ii < 0 || jj < 0 || ii >= nx as i64 || jj >= ny as i64 {
                            continue;
                        }
                        let d = ((di * di + dj * dj) as f64).sqrt() * cell;
                        if d > r {
                            continue;
                        }
                        let kk = jj as usize * nx + ii as usize;
                        if edge[kk]
                            && (h[kk].is_nan()
                                || !walk[kk]
                                || h[kk] >= h[k] - limits.step_max
                                || (h[kk] - h[k]).abs() > limits.step_max)
                        {
                            near = true;
                            break 'outer;
                        }
                    }
                }
                class[k] = if near { NEAR } else { FREE };
            }
        }
        Self {
            x0: lo.0,
            y0: lo.1,
            cell,
            nx,
            ny,
            h,
            class,
            body,
            limits,
        }
    }

    pub fn cell_of(&self, x: f64, y: f64) -> Option<usize> {
        let i = ((x - self.x0) / self.cell).floor();
        let j = ((y - self.y0) / self.cell).floor();
        if i < 0.0 || j < 0.0 || i >= self.nx as f64 || j >= self.ny as f64 {
            return None;
        }
        Some(j as usize * self.nx + i as usize)
    }

    pub fn center(&self, k: usize) -> (f64, f64) {
        let (i, j) = (k % self.nx, k / self.nx);
        (
            self.x0 + (i as f64 + 0.5) * self.cell,
            self.y0 + (j as f64 + 0.5) * self.cell,
        )
    }

    pub fn is_free(&self, k: usize) -> bool {
        self.class[k] == FREE
    }

    /// True when every cell within `r` of cell `k` is walkable at `k`'s level (within the
    /// step limit): a stance there keeps the feet and shins `r` clear of edges and overhangs.
    pub fn clear_within(&self, k: usize, r: f64) -> bool {
        if !self.is_walkable(k) {
            return false;
        }
        let rc = (r / self.cell).ceil() as i64;
        let (i, j) = ((k % self.nx) as i64, (k / self.nx) as i64);
        for dj in -rc..=rc {
            for di in -rc..=rc {
                if ((di * di + dj * dj) as f64).sqrt() * self.cell > r {
                    continue;
                }
                let (ii, jj) = (i + di, j + dj);
                if ii < 0 || jj < 0 || ii >= self.nx as i64 || jj >= self.ny as i64 {
                    return false;
                }
                let kk = jj as usize * self.nx + ii as usize;
                if !self.is_walkable(kk) || (self.h[kk] - self.h[k]).abs() > self.limits.step_max {
                    return false;
                }
            }
        }
        true
    }

    pub fn is_walkable(&self, k: usize) -> bool {
        self.class[k] != BLOCKED
    }

    /// Deterministic Dijkstra from `start` over walkable cells. Cells within the body radius of
    /// an edge cost 6× (so paths use them only when they must, e.g. to approach a seat).
    pub fn dijkstra(&self, start: usize) -> (Vec<f64>, Vec<usize>) {
        let n = self.nx * self.ny;
        let mut dist = vec![f64::INFINITY; n];
        let mut prev = vec![usize::MAX; n];
        let mut heap = BinaryHeap::new();
        dist[start] = 0.0;
        heap.push(Reverse((0u64, start)));
        let key = |d: f64| (d * 1.0e6).round() as u64;
        while let Some(Reverse((dk, k))) = heap.pop() {
            if dk > key(dist[k]) {
                continue;
            }
            let (i, j) = ((k % self.nx) as i64, (k / self.nx) as i64);
            for (di, dj) in [
                (1i64, 0i64),
                (-1, 0),
                (0, 1),
                (0, -1),
                (1, 1),
                (1, -1),
                (-1, 1),
                (-1, -1),
            ] {
                let (ii, jj) = (i + di, j + dj);
                if ii < 0 || jj < 0 || ii >= self.nx as i64 || jj >= self.ny as i64 {
                    continue;
                }
                let kk = jj as usize * self.nx + ii as usize;
                if !self.is_walkable(kk) {
                    continue;
                }
                let dh = (self.h[kk] - self.h[k]).abs();
                if dh > self.limits.step_max || dh.is_nan() {
                    continue;
                }
                if di != 0 && dj != 0 {
                    let a = j as usize * self.nx + ii as usize;
                    let b = jj as usize * self.nx + i as usize;
                    if !self.is_walkable(a) || !self.is_walkable(b) {
                        continue;
                    }
                }
                let len = if di != 0 && dj != 0 {
                    std::f64::consts::SQRT_2
                } else {
                    1.0
                } * self.cell;
                let pen = if self.is_free(kk) { 1.0 } else { 6.0 };
                let nd = dist[k] + len * pen + 2.0 * dh;
                if nd < dist[kk] - 1e-12 {
                    dist[kk] = nd;
                    prev[kk] = k;
                    heap.push(Reverse((key(nd), kk)));
                }
            }
        }
        (dist, prev)
    }

    /// Cell path from the Dijkstra tree.
    pub fn trace(&self, prev: &[usize], goal: usize) -> Vec<usize> {
        let mut out = vec![goal];
        let mut k = goal;
        while prev[k] != usize::MAX {
            k = prev[k];
            out.push(k);
        }
        out.reverse();
        out
    }

    /// Whether the straight segment between two ground points stays on walkable cells of at
    /// least `min_class` with no step beyond the limit.
    fn clear(&self, a: (f64, f64), b: (f64, f64), min_class: u8) -> bool {
        let d = ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt();
        let n = ((d / (0.4 * self.cell)).ceil() as usize).max(1);
        let mut last: Option<f64> = None;
        for s in 0..=n {
            let u = s as f64 / n as f64;
            let (x, y) = (a.0 + (b.0 - a.0) * u, a.1 + (b.1 - a.1) * u);
            let Some(k) = self.cell_of(x, y) else {
                return false;
            };
            if self.class[k] < min_class {
                return false;
            }
            if let Some(h) = last {
                if (self.h[k] - h).abs() > self.limits.step_max {
                    return false;
                }
            }
            last = Some(self.h[k]);
        }
        true
    }

    /// String-pull a cell path into a polyline from `start` to `goal` (ground points with
    /// surface heights).
    pub fn smooth(&self, cells: &[usize], start: (f64, f64), goal: (f64, f64)) -> Vec<V3> {
        let mut pts: Vec<(f64, f64)> = vec![start];
        for &k in cells.iter().skip(1).take(cells.len().saturating_sub(2)) {
            pts.push(self.center(k));
        }
        pts.push(goal);
        let class_at = |p: (f64, f64)| self.cell_of(p.0, p.1).map_or(BLOCKED, |k| self.class[k]);
        let mut out = vec![pts[0]];
        let mut i = 0;
        while i + 1 < pts.len() {
            let mut best = i + 1;
            let mut min_c = FREE;
            for (jj, p) in pts.iter().enumerate().skip(i + 1) {
                min_c = min_c.min(class_at(*p));
                if self.clear(pts[i], *p, min_c.max(NEAR)) {
                    best = jj;
                }
            }
            out.push(pts[best]);
            i = best;
        }
        out.iter()
            .map(|p| {
                let h = self.cell_of(p.0, p.1).map_or(0.0, |k| self.h[k]);
                V3::new(p.0, p.1, if h.is_nan() { 0.0 } else { h })
            })
            .collect()
    }
}

/// Ground-frame vertices of a body at rest.
pub fn body_points(world: &World, ground: &Ground, idx: usize) -> Vec<V3> {
    let b = &world.bodies[idx];
    b.mesh
        .verts
        .iter()
        .map(|v| ground.to_ground(b.rest.transform_point(*v)))
        .collect()
}

/// 2D convex hull (counter-clockwise) of ground points.
pub fn hull2(pts: &[V3]) -> Vec<(f64, f64)> {
    let mut p: Vec<(f64, f64)> = pts.iter().map(|v| (v.x, v.y)).collect();
    p.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    p.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-12 && (a.1 - b.1).abs() < 1e-12);
    if p.len() < 3 {
        return p;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut lower: Vec<(f64, f64)> = Vec::new();
    for &q in &p {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], q) <= 0.0 {
            lower.pop();
        }
        lower.push(q);
    }
    let mut upper: Vec<(f64, f64)> = Vec::new();
    for &q in p.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], q) <= 0.0 {
            upper.pop();
        }
        upper.push(q);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// Signed distance from a point to a convex CCW polygon (negative inside).
pub fn poly_dist(poly: &[(f64, f64)], p: (f64, f64)) -> f64 {
    if poly.is_empty() {
        return f64::INFINITY;
    }
    if poly.len() == 1 {
        return ((p.0 - poly[0].0).powi(2) + (p.1 - poly[0].1).powi(2)).sqrt();
    }
    let mut inside = poly.len() >= 3;
    let mut best = f64::INFINITY;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let (ex, ey) = (b.0 - a.0, b.1 - a.1);
        let (px, py) = (p.0 - a.0, p.1 - a.1);
        let l2 = ex * ex + ey * ey;
        let t = if l2 > 0.0 {
            ((px * ex + py * ey) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let (dx, dy) = (px - t * ex, py - t * ey);
        best = best.min((dx * dx + dy * dy).sqrt());
        if ex * py - ey * px < 0.0 {
            inside = false;
        }
    }
    if inside {
        -best
    } else {
        best
    }
}

/// The highest up-facing surface of a body: centre, height, normal and outline.
#[derive(Clone, Debug)]
pub struct TopSurface {
    pub center: V3,
    pub normal: V3,
    pub outline: Vec<(f64, f64)>,
}

/// Find the top surface of a body (triangles facing within 30° of up, at the highest level).
pub fn top_surface(world: &World, ground: &Ground, idx: usize) -> Option<TopSurface> {
    let b = &world.bodies[idx];
    let pts = body_points(world, ground, idx);
    let cos30 = 30f64.to_radians().cos();
    let mut tris: Vec<(f64, V3, V3, f64)> = Vec::new();
    for t in &b.mesh.tris {
        let (a, bb, c) = (pts[t[0] as usize], pts[t[1] as usize], pts[t[2] as usize]);
        let n = (bb - a).cross(c - a);
        let area = 0.5 * n.length();
        if area < 1e-9 {
            continue;
        }
        let nn = n / (2.0 * area);
        let nn = if nn.z < 0.0 && b.mesh.watertight {
            continue;
        } else if nn.z < 0.0 {
            -nn
        } else {
            nn
        };
        if nn.z < cos30 {
            continue;
        }
        let cz = (a.z + bb.z + c.z) / 3.0;
        tris.push((cz, (a + bb + c) / 3.0, nn, area));
    }
    let top = tris.iter().map(|t| t.0).fold(f64::NEG_INFINITY, f64::max);
    if !top.is_finite() {
        return None;
    }
    let level: Vec<&(f64, V3, V3, f64)> = tris.iter().filter(|t| t.0 > top - 0.02).collect();
    let area: f64 = level.iter().map(|t| t.3).sum();
    let center = level.iter().fold(V3::ZERO, |s, t| s + t.1 * t.3) / area;
    let normal = level
        .iter()
        .fold(V3::ZERO, |s, t| s + t.2 * t.3)
        .normalize_or(V3::Z);
    let outline = hull2(
        &pts.iter()
            .copied()
            .filter(|p| p.z > top - 0.02)
            .collect::<Vec<_>>(),
    );
    Some(TopSurface {
        center,
        normal,
        outline,
    })
}

/// The up-facing surface of a body to sit on: of its up-facing levels (triangles within 30° of
/// up, grouped by height within 2 cm) whose height above `floor` lies in `range`, the one with
/// the largest area (a seat rather than an armrest); the highest level when none is in range
/// (the caller then reports the height). The seat-height affordance of
/// `oracle::affordance` classifies seats the same way, by height range.
pub fn seat_surface(
    world: &World,
    ground: &Ground,
    idx: usize,
    floor: f64,
    range: (f64, f64),
) -> Option<TopSurface> {
    let b = &world.bodies[idx];
    let pts = body_points(world, ground, idx);
    let cos30 = 30f64.to_radians().cos();
    // (height, centroid, normal, area, vertex indices)
    let mut tris: Vec<(f64, V3, V3, f64, [usize; 3])> = Vec::new();
    for t in &b.mesh.tris {
        let ix = [t[0] as usize, t[1] as usize, t[2] as usize];
        let (a, bb, c) = (pts[ix[0]], pts[ix[1]], pts[ix[2]]);
        let n = (bb - a).cross(c - a);
        let area = 0.5 * n.length();
        if area < 1e-9 {
            continue;
        }
        let mut nn = n / (2.0 * area);
        if nn.z < 0.0 {
            if b.mesh.watertight {
                continue;
            }
            nn = -nn;
        }
        if nn.z < cos30 {
            continue;
        }
        tris.push(((a.z + bb.z + c.z) / 3.0, (a + bb + c) / 3.0, nn, area, ix));
    }
    if tris.is_empty() {
        return None;
    }
    tris.sort_by(|a, b| b.0.total_cmp(&a.0));
    // Levels, highest first.
    let mut levels: Vec<Vec<usize>> = Vec::new();
    for (i, t) in tris.iter().enumerate() {
        match levels.last_mut() {
            Some(l) if tris[l[0]].0 - t.0 <= 0.02 => l.push(i),
            _ => levels.push(vec![i]),
        }
    }
    let area = |l: &[usize]| l.iter().map(|&i| tris[i].3).sum::<f64>();
    let in_range = |l: &[usize]| {
        let h = tris[l[0]].0 - floor;
        h >= range.0 && h <= range.1
    };
    let pick = levels
        .iter()
        .filter(|l| in_range(l))
        .max_by(|a, b| area(a).total_cmp(&area(b)))
        .or(levels.first())?;
    let a = area(pick);
    let center = pick
        .iter()
        .fold(V3::ZERO, |s, &i| s + tris[i].1 * tris[i].3)
        / a;
    let normal = pick
        .iter()
        .fold(V3::ZERO, |s, &i| s + tris[i].2 * tris[i].3)
        .normalize_or(V3::Z);
    let verts: Vec<V3> = pick
        .iter()
        .flat_map(|&i| tris[i].4.map(|k| pts[k]))
        .collect();
    Some(TopSurface {
        center,
        normal,
        outline: hull2(&verts),
    })
}

/// Index of a body by name.
pub fn body_index(world: &World, name: &str) -> Option<usize> {
    world.bodies.iter().position(|b| b.name == name)
}
