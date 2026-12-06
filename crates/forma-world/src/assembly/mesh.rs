//! Mesh builders for standard parts: revolve, extrude (with rounded edges), tube sweep,
//! polygon triangulation with holes, and CSG through `forma-core`'s boolean (called, never
//! changed). Every builder makes closed, outward-oriented shells; detail follows a chordal
//! tolerance so the same part can be a few hundred or a few hundred thousand triangles.

use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

use crate::math::{Pose, V3};
use crate::types::TriMeshData;

/// A growing triangle mesh.
#[derive(Clone, Debug, Default)]
pub struct MeshB {
    pub v: Vec<V3>,
    pub t: Vec<[u32; 3]>,
}

impl MeshB {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn vert(&mut self, p: V3) -> u32 {
        self.v.push(p);
        (self.v.len() - 1) as u32
    }
    pub fn tri(&mut self, a: u32, b: u32, c: u32) {
        if a != b && b != c && a != c {
            self.t.push([a, b, c]);
        }
    }
    pub fn quad(&mut self, a: u32, b: u32, c: u32, d: u32) {
        self.tri(a, b, c);
        self.tri(a, c, d);
    }
    /// Appends `o` transformed by `p`.
    pub fn append(&mut self, o: &MeshB, p: &Pose) {
        let base = self.v.len() as u32;
        self.v.extend(o.v.iter().map(|x| p.transform_point(*x)));
        self.t
            .extend(o.t.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
    }
    pub fn transformed(mut self, p: &Pose) -> Self {
        for x in &mut self.v {
            *x = p.transform_point(*x);
        }
        self
    }
    /// Signed volume (positive for outward-facing closed shells).
    pub fn volume(&self) -> f64 {
        self.t
            .iter()
            .map(|t| {
                let (a, b, c) = (
                    self.v[t[0] as usize],
                    self.v[t[1] as usize],
                    self.v[t[2] as usize],
                );
                a.dot(b.cross(c)) / 6.0
            })
            .sum()
    }
    pub fn flip(&mut self) {
        for t in &mut self.t {
            t.swap(1, 2);
        }
    }
    /// Flips a single-shell mesh whose signed volume is negative.
    pub fn orient(mut self) -> Self {
        if self.volume() < 0.0 {
            self.flip();
        }
        self
    }
    pub fn into_data(self) -> TriMeshData {
        TriMeshData {
            verts: self.v,
            tris: self.t,
            watertight: true,
        }
    }
    pub fn from_data(d: &TriMeshData) -> Self {
        Self {
            v: d.verts.clone(),
            t: d.tris.clone(),
        }
    }
    pub fn aabb(&self) -> (V3, V3) {
        let mut lo = V3::splat(f64::INFINITY);
        let mut hi = V3::splat(f64::NEG_INFINITY);
        for p in &self.v {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        (lo, hi)
    }
}

/// Segments for a full circle of radius `r` at chordal tolerance `tol` (12…720, multiple of 4).
pub fn segs(r: f64, tol: f64) -> usize {
    if r <= 0.0 || tol <= 0.0 {
        return 12;
    }
    let x = (1.0 - (tol / r).min(1.0)).clamp(-1.0, 1.0).acos();
    let n = if x > 1e-9 {
        (PI / x).ceil() as usize
    } else {
        720
    };
    n.clamp(12, 720).div_ceil(4) * 4
}

/// Revolves a profile of (r, z) points about +Z. An open profile must start and end on the
/// axis (r = 0) to be closed; a closed profile (`closed`) makes a ring. `n` segments.
pub fn revolve(profile: &[(f64, f64)], n: usize, closed: bool) -> MeshB {
    let mut m = MeshB::new();
    let np = profile.len();
    let mut ring: Vec<Vec<u32>> = Vec::with_capacity(np);
    for &(r, z) in profile {
        if r.abs() < 1e-12 {
            let i = m.vert(V3::new(0.0, 0.0, z));
            ring.push(vec![i; n]);
        } else {
            let mut row = Vec::with_capacity(n);
            for k in 0..n {
                let a = TAU * k as f64 / n as f64;
                row.push(m.vert(V3::new(r * a.cos(), r * a.sin(), z)));
            }
            ring.push(row);
        }
    }
    let last = if closed { np } else { np - 1 };
    for i in 0..last {
        let (a, b) = (&ring[i], &ring[(i + 1) % np]);
        for k in 0..n {
            let k2 = (k + 1) % n;
            m.quad(a[k], a[k2], b[k2], b[k]);
        }
    }
    m.orient()
}

/// A polyline with each listed corner rounded: `round[i]` is the fillet radius at point i
/// (0 = sharp), `steps` arc segments per fillet.
pub fn fillet_path(
    pts: &[(f64, f64)],
    round: &[f64],
    steps: usize,
    closed: bool,
) -> Vec<(f64, f64)> {
    let n = pts.len();
    let mut out = Vec::new();
    for i in 0..n {
        let rr = round.get(i).copied().unwrap_or(0.0);
        let first_or_last = !closed && (i == 0 || i == n - 1);
        if rr <= 0.0 || first_or_last {
            out.push(pts[i]);
            continue;
        }
        let p = pts[i];
        let a = pts[(i + n - 1) % n];
        let b = pts[(i + 1) % n];
        let da = norm2((a.0 - p.0, a.1 - p.1));
        let db = norm2((b.0 - p.0, b.1 - p.1));
        let cosang = (da.0 * db.0 + da.1 * db.1).clamp(-1.0, 1.0);
        let ang = cosang.acos();
        if ang < 1e-6 || (PI - ang) < 1e-6 {
            out.push(p);
            continue;
        }
        let la = ((a.0 - p.0).powi(2) + (a.1 - p.1).powi(2)).sqrt();
        let lb = ((b.0 - p.0).powi(2) + (b.1 - p.1).powi(2)).sqrt();
        let t = (rr / (ang / 2.0).tan()).min(0.45 * la.min(lb));
        let r_eff = t * (ang / 2.0).tan();
        let pa = (p.0 + da.0 * t, p.1 + da.1 * t);
        let pb = (p.0 + db.0 * t, p.1 + db.1 * t);
        let bis = norm2((da.0 + db.0, da.1 + db.1));
        let dc = r_eff / (ang / 2.0).sin();
        let c = (p.0 + bis.0 * dc, p.1 + bis.1 * dc);
        let a0 = (pa.1 - c.1).atan2(pa.0 - c.0);
        let a1r = (pb.1 - c.1).atan2(pb.0 - c.0);
        let mut d = a1r - a0;
        while d > PI {
            d -= TAU;
        }
        while d < -PI {
            d += TAU;
        }
        let a1 = a0 + d;
        for s in 0..=steps {
            let u = a0 + (a1 - a0) * s as f64 / steps as f64;
            out.push((c.0 + r_eff * u.cos(), c.1 + r_eff * u.sin()));
        }
    }
    out
}

fn norm2(v: (f64, f64)) -> (f64, f64) {
    let l = (v.0 * v.0 + v.1 * v.1).sqrt();
    if l < 1e-300 {
        (0.0, 0.0)
    } else {
        (v.0 / l, v.1 / l)
    }
}

/// Signed area (positive counter-clockwise).
pub fn area2(p: &[[f64; 2]]) -> f64 {
    let n = p.len();
    (0..n)
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % n]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum::<f64>()
        / 2.0
}

/// Circle polygon (counter-clockwise), `n` points, starting at angle `a0`.
pub fn circle(c: [f64; 2], r: f64, n: usize, a0: f64) -> Vec<[f64; 2]> {
    (0..n)
        .map(|k| {
            let a = a0 + TAU * k as f64 / n as f64;
            [c[0] + r * a.cos(), c[1] + r * a.sin()]
        })
        .collect()
}

/// Rounded rectangle centred at c (counter-clockwise).
pub fn rounded_rect(c: [f64; 2], w: f64, h: f64, r: f64, steps: usize) -> Vec<[f64; 2]> {
    let (hw, hh) = (w / 2.0, h / 2.0);
    let r = r.min(hw).min(hh);
    let mut out = Vec::new();
    let corners = [
        (hw - r, -hh + r, -PI / 2.0),
        (hw - r, hh - r, 0.0),
        (-hw + r, hh - r, PI / 2.0),
        (-hw + r, -hh + r, PI),
    ];
    for (x, y, a0) in corners {
        if r <= 0.0 {
            out.push([c[0] + x, c[1] + y]);
            continue;
        }
        for s in 0..=steps {
            let a = a0 + PI / 2.0 * s as f64 / steps as f64;
            out.push([c[0] + x + r * a.cos(), c[1] + y + r * a.sin()]);
        }
    }
    out
}

/// Offsets a closed polygon by `d` along its vertex bisectors (positive = outwards of the
/// region the loop encloses, whichever its orientation). Miter length capped at 3·|d|.
pub fn offset_loop(p: &[[f64; 2]], d: f64) -> Vec<[f64; 2]> {
    let n = p.len();
    let ccw = area2(p) >= 0.0;
    let s = if ccw { 1.0 } else { -1.0 };
    (0..n)
        .map(|i| {
            let a = p[(i + n - 1) % n];
            let b = p[i];
            let c = p[(i + 1) % n];
            let e1 = norm2((b[0] - a[0], b[1] - a[1]));
            let e2 = norm2((c[0] - b[0], c[1] - b[1]));
            let n1 = (e1.1 * s, -e1.0 * s);
            let n2 = (e2.1 * s, -e2.0 * s);
            let m = norm2((n1.0 + n2.0, n1.1 + n2.1));
            let cosh = (m.0 * n1.0 + m.1 * n1.1).max(1.0 / 3.0);
            let l = d / cosh;
            [b[0] + m.0 * l, b[1] + m.1 * l]
        })
        .collect()
}

// ---------------------------------------------------------------------------------------
// Triangulation
// ---------------------------------------------------------------------------------------

fn cross3(o: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

fn in_tri(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    cross3(a, b, p) >= 0.0 && cross3(b, c, p) >= 0.0 && cross3(c, a, p) >= 0.0
}

fn seg_cross(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let d1 = cross3(c, d, a);
    let d2 = cross3(c, d, b);
    let d3 = cross3(a, b, c);
    let d4 = cross3(a, b, d);
    (d1 > 0.0) != (d2 > 0.0)
        && (d3 > 0.0) != (d4 > 0.0)
        && d1 != 0.0
        && d2 != 0.0
        && d3 != 0.0
        && d4 != 0.0
}

/// Triangulates a polygon (outer loop, any orientation) with holes. Returns triangles as
/// indices into the concatenation `outer ++ holes[0] ++ holes[1] …`, counter-clockwise.
pub fn triangulate(outer: &[[f64; 2]], holes: &[Vec<[f64; 2]>]) -> Vec<[u32; 3]> {
    let mut pts: Vec<[f64; 2]> = outer.to_vec();
    let mut poly: Vec<usize> = (0..outer.len()).collect();
    if area2(outer) < 0.0 {
        poly.reverse();
    }
    let mut hole_lists: Vec<Vec<usize>> = Vec::new();
    for h in holes {
        let base = pts.len();
        pts.extend_from_slice(h);
        let mut idx: Vec<usize> = (base..base + h.len()).collect();
        if area2(h) > 0.0 {
            idx.reverse();
        }
        hole_lists.push(idx);
    }
    hole_lists.sort_by(|a, b| {
        let ma = a
            .iter()
            .map(|&i| pts[i][0])
            .fold(f64::NEG_INFINITY, f64::max);
        let mb = b
            .iter()
            .map(|&i| pts[i][0])
            .fold(f64::NEG_INFINITY, f64::max);
        mb.total_cmp(&ma)
    });
    for hk in 0..hole_lists.len() {
        let h = hole_lists[hk].clone();
        let Some((hi_pos, &m)) = h
            .iter()
            .enumerate()
            .max_by(|a, b| pts[*a.1][0].total_cmp(&pts[*b.1][0]))
        else {
            continue;
        };
        let mp = pts[m];
        let mut cand: Vec<usize> = (0..poly.len()).collect();
        cand.sort_by(|&a, &b| {
            let pa = pts[poly[a]];
            let pb = pts[poly[b]];
            let wa = u8::from(pa[0] < mp[0]);
            let wb = u8::from(pb[0] < mp[0]);
            let da = (pa[0] - mp[0]).powi(2) + (pa[1] - mp[1]).powi(2);
            let db = (pb[0] - mp[0]).powi(2) + (pb[1] - mp[1]).powi(2);
            wa.cmp(&wb).then(da.total_cmp(&db))
        });
        let mut chosen = None;
        'c: for &ci in &cand {
            let p = pts[poly[ci]];
            let n = poly.len();
            for e in 0..n {
                let (a, b) = (pts[poly[e]], pts[poly[(e + 1) % n]]);
                if seg_cross(mp, p, a, b) {
                    continue 'c;
                }
            }
            for h2 in &hole_lists[hk..] {
                let n2 = h2.len();
                for e in 0..n2 {
                    let (a, b) = (pts[h2[e]], pts[h2[(e + 1) % n2]]);
                    if seg_cross(mp, p, a, b) {
                        continue 'c;
                    }
                }
            }
            let prev = pts[poly[(ci + n - 1) % n]];
            let next = pts[poly[(ci + 1) % n]];
            let convex = cross3(prev, p, next) >= 0.0;
            let inside = if convex {
                cross3(prev, p, mp) >= 0.0 && cross3(p, next, mp) >= 0.0
            } else {
                !(cross3(prev, p, mp) < 0.0 && cross3(p, next, mp) < 0.0)
            };
            if inside {
                chosen = Some(ci);
                break;
            }
        }
        let ci = chosen.unwrap_or(cand[0]);
        let mut merged = Vec::with_capacity(poly.len() + h.len() + 2);
        merged.extend_from_slice(&poly[..=ci]);
        for k in 0..=h.len() {
            merged.push(h[(hi_pos + k) % h.len()]);
        }
        merged.push(poly[ci]);
        merged.extend_from_slice(&poly[ci + 1..]);
        poly = merged;
    }
    ear_clip(&pts, poly)
}

fn ear_clip(pts: &[[f64; 2]], mut poly: Vec<usize>) -> Vec<[u32; 3]> {
    let mut out = Vec::new();
    let mut start = 0usize;
    while poly.len() > 3 {
        let n = poly.len();
        let mut clipped = false;
        for s in 0..n {
            let i = (start + s) % n;
            let (ia, ib, ic) = (poly[(i + n - 1) % n], poly[i], poly[(i + 1) % n]);
            let (a, b, c) = (pts[ia], pts[ib], pts[ic]);
            if cross3(a, b, c) <= 0.0 {
                continue;
            }
            let mut ok = true;
            for &j in &poly {
                if j == ia || j == ib || j == ic {
                    continue;
                }
                let p = pts[j];
                if p == a || p == b || p == c {
                    continue;
                }
                if in_tri(p, a, b, c) {
                    ok = false;
                    break;
                }
            }
            if ok {
                out.push([ia as u32, ib as u32, ic as u32]);
                poly.remove(i);
                start = i.saturating_sub(1);
                clipped = true;
                break;
            }
        }
        if !clipped {
            let n = poly.len();
            let f = |i: usize| {
                cross3(
                    pts[poly[(i + n - 1) % n]],
                    pts[poly[i]],
                    pts[poly[(i + 1) % n]],
                )
            };
            let i = (0..n).max_by(|&x, &y| f(x).total_cmp(&f(y))).unwrap_or(0);
            out.push([
                poly[(i + n - 1) % n] as u32,
                poly[i] as u32,
                poly[(i + 1) % n] as u32,
            ]);
            poly.remove(i);
        }
    }
    if poly.len() == 3 {
        out.push([poly[0] as u32, poly[1] as u32, poly[2] as u32]);
    }
    out
}

/// Triangulates the region between two loops that are both star-shaped about the origin
/// (gear outline and bore): a zip in angle order, linear time. Both loops counter-clockwise;
/// indices are into `outer ++ inner`.
pub fn zip_annulus(outer: &[[f64; 2]], inner: &[[f64; 2]]) -> Vec<[u32; 3]> {
    let no = outer.len();
    let ni = inner.len();
    let ang = |p: [f64; 2]| {
        let a = p[1].atan2(p[0]);
        if a < 0.0 {
            a + TAU
        } else {
            a
        }
    };
    let so = (0..no)
        .min_by(|&a, &b| ang(outer[a]).total_cmp(&ang(outer[b])))
        .unwrap_or(0);
    let si = (0..ni)
        .min_by(|&a, &b| ang(inner[a]).total_cmp(&ang(inner[b])))
        .unwrap_or(0);
    let unwrap = |pts: &[[f64; 2]], s: usize| -> Vec<f64> {
        let n = pts.len();
        let mut v = Vec::with_capacity(n + 1);
        let mut prev = ang(pts[s]);
        let mut acc = prev;
        v.push(acc);
        for k in 1..=n {
            let a = ang(pts[(s + k) % n]);
            let mut d = a - prev;
            if d < -PI {
                d += TAU;
            }
            acc += d;
            v.push(acc);
            prev = a;
        }
        v
    };
    let ao = unwrap(outer, so);
    let ai = unwrap(inner, si);
    let mut out = Vec::new();
    let (mut i, mut j) = (0usize, 0usize);
    let idx_o = |k: usize| ((so + k) % no) as u32;
    let idx_i = |k: usize| (no + (si + k) % ni) as u32;
    while i < no || j < ni {
        let adv_o = if i >= no {
            false
        } else if j >= ni {
            true
        } else {
            ao[i + 1] <= ai[j + 1]
        };
        if adv_o {
            out.push([idx_o(i), idx_o(i + 1), idx_i(j)]);
            i += 1;
        } else {
            out.push([idx_o(i), idx_i(j + 1), idx_i(j)]);
            j += 1;
        }
    }
    out
}

// ---------------------------------------------------------------------------------------
// Extrusion with rounded edges
// ---------------------------------------------------------------------------------------

/// How to triangulate the caps of an extrusion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Caps {
    /// General polygon with holes (ear clipping).
    General,
    /// Outline and a single hole both star-shaped about the origin (gears, sprockets, cams).
    Star,
}

/// Extrudes `outer` (with `holes`) from z0 to z1 along +Z. Edges at both caps are rounded
/// with radius `r` (quarter circle in `steps` steps; 0 = sharp).
pub fn extrude(
    outer: &[[f64; 2]],
    holes: &[Vec<[f64; 2]>],
    z0: f64,
    z1: f64,
    r: f64,
    steps: usize,
    caps: Caps,
) -> MeshB {
    let mut m = MeshB::new();
    let mut r = r.min((z1 - z0) * 0.45).max(0.0);
    let mut loops: Vec<Vec<[f64; 2]>> = vec![orient_ccw(outer)];
    for h in holes {
        let mut hh = orient_ccw(h);
        hh.reverse();
        loops.push(hh);
    }
    // The rounded edge insets every loop by up to r. Where that would collapse or fold a
    // loop (a corner rounder than r, a slot narrower than 2r), halve r until it does not:
    // a folded inset makes a self-intersecting solid that point-in-solid tests misjudge.
    // (offset_loop moves outwards of the region a loop encloses for either orientation, so
    // the outline is offset by −inset and holes by +inset: both shrink the solid.)
    let sign = |li: usize| if li == 0 { -1.0 } else { 1.0 };
    while r > 0.0
        && loops
            .iter()
            .enumerate()
            .any(|(li, lp)| !inset_ok(lp, sign(li) * r))
    {
        r = if r > 1e-5 { r * 0.5 } else { 0.0 };
    }
    let steps = if r > 0.0 { steps.max(1) } else { 0 };
    let mut levels: Vec<(f64, f64)> = Vec::new();
    if steps == 0 {
        levels = vec![(z0, 0.0), (z1, 0.0)];
    } else {
        // bottom edge from the cap (z0, inset r) up to the full outline (z0 + r, inset 0),
        // then the top edge from (z1 − r, 0) up to the cap (z1, r): z rises monotonically
        for s in (0..=steps).rev() {
            let a = PI / 2.0 * s as f64 / steps as f64;
            levels.push((z0 + r - r * a.sin(), r - r * a.cos()));
        }
        for s in 0..=steps {
            let a = PI / 2.0 * s as f64 / steps as f64;
            levels.push((z1 - r + r * a.sin(), r - r * a.cos()));
        }
    }
    let mut ring_ids: Vec<Vec<Vec<u32>>> = Vec::new();
    for (li, lp) in loops.iter().enumerate() {
        let mut per_level = Vec::new();
        for &(z, inset) in &levels {
            let o = if inset > 0.0 {
                offset_loop(lp, sign(li) * inset)
            } else {
                lp.clone()
            };
            per_level.push(
                o.iter()
                    .map(|p| m.vert(V3::new(p[0], p[1], z)))
                    .collect::<Vec<u32>>(),
            );
        }
        ring_ids.push(per_level);
    }
    for rings in &ring_ids {
        for l in 0..rings.len() - 1 {
            let (a, b) = (&rings[l], &rings[l + 1]);
            let n = a.len();
            for k in 0..n {
                let k2 = (k + 1) % n;
                m.quad(a[k], a[k2], b[k2], b[k]);
            }
        }
    }
    let last = levels.len() - 1;
    for (lvl, top) in [(0usize, false), (last, true)] {
        let mut ids = Vec::new();
        let mut o = Vec::new();
        let mut hs: Vec<Vec<[f64; 2]>> = Vec::new();
        for (li, rings) in ring_ids.iter().enumerate() {
            let pts: Vec<[f64; 2]> = rings[lvl]
                .iter()
                .map(|&i| [m.v[i as usize].x, m.v[i as usize].y])
                .collect();
            ids.extend_from_slice(&rings[lvl]);
            if li == 0 {
                o = pts;
            } else {
                hs.push(pts);
            }
        }
        let tris: Vec<[u32; 3]> = if caps == Caps::Star && hs.len() == 1 {
            let mut inner = hs[0].clone();
            inner.reverse();
            let no = o.len() as u32;
            let ni = inner.len() as u32;
            zip_annulus(&o, &inner)
                .into_iter()
                .map(|tr| tr.map(|x| if x < no { x } else { no + (ni - 1 - (x - no)) }))
                .collect()
        } else {
            triangulate(&o, &hs)
        };
        for tr in tris {
            let (a, b, c) = (
                ids[tr[0] as usize],
                ids[tr[1] as usize],
                ids[tr[2] as usize],
            );
            if top {
                m.tri(a, b, c);
            } else {
                m.tri(a, c, b);
            }
        }
    }
    m
}

/// `true` when offsetting the loop by `d` keeps every edge pointing the same way with a
/// length of at least a fifth of the original (no collapsed corner, no fold).
fn inset_ok(lp: &[[f64; 2]], d: f64) -> bool {
    let o = offset_loop(lp, d);
    let n = lp.len();
    (0..n).all(|i| {
        let j = (i + 1) % n;
        let e = (lp[j][0] - lp[i][0], lp[j][1] - lp[i][1]);
        let f = (o[j][0] - o[i][0], o[j][1] - o[i][1]);
        let le = (e.0 * e.0 + e.1 * e.1).sqrt();
        le < 1e-12 || (e.0 * f.0 + e.1 * f.1) >= 0.2 * le * le
    })
}

fn orient_ccw(p: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut v = p.to_vec();
    if area2(&v) < 0.0 {
        v.reverse();
    }
    v
}

/// A tube of radius `rw` along a polyline (closed loop or open with flat caps), `n` sides.
pub fn tube(path: &[V3], rw: f64, n: usize, closed: bool) -> MeshB {
    let mut m = MeshB::new();
    let np = path.len();
    if np < 2 {
        return m;
    }
    let tangent = |i: usize| -> V3 {
        let a = if i == 0 {
            if closed {
                path[np - 1]
            } else {
                path[0]
            }
        } else {
            path[i - 1]
        };
        let b = if i + 1 == np {
            if closed {
                path[0]
            } else {
                path[np - 1]
            }
        } else {
            path[i + 1]
        };
        (b - a).normalize_or(V3::Z)
    };
    let mut nrm = tangent(0).any_orthonormal_vector();
    let mut rings = Vec::with_capacity(np);
    let mut prev_t = tangent(0);
    for (i, &pi) in path.iter().enumerate() {
        let t = tangent(i);
        let axis = prev_t.cross(t);
        if axis.length() > 1e-12 {
            let ang = prev_t.dot(t).clamp(-1.0, 1.0).acos();
            nrm = crate::math::Quat::from_axis_angle(axis.normalize(), ang) * nrm;
        }
        nrm = (nrm - t * nrm.dot(t)).normalize_or(t.any_orthonormal_vector());
        let bin = t.cross(nrm);
        prev_t = t;
        let row: Vec<u32> = (0..n)
            .map(|k| {
                let a = TAU * k as f64 / n as f64;
                m.vert(pi + (nrm * a.cos() + bin * a.sin()) * rw)
            })
            .collect();
        rings.push(row);
    }
    let segs_n = if closed { np } else { np - 1 };
    for i in 0..segs_n {
        let (a, b) = (&rings[i], &rings[(i + 1) % np]);
        for k in 0..n {
            let k2 = (k + 1) % n;
            m.quad(a[k], b[k], b[k2], a[k2]);
        }
    }
    if !closed {
        let c0 = m.vert(path[0]);
        let c1 = m.vert(path[np - 1]);
        for k in 0..n {
            let k2 = (k + 1) % n;
            m.tri(c0, rings[0][k2], rings[0][k]);
            m.tri(c1, rings[np - 1][k], rings[np - 1][k2]);
        }
    }
    m.orient()
}

/// Axis-aligned box with rounded edges (all twelve), centred at `c`.
pub fn rbox(c: V3, size: V3, r: f64, tol: f64) -> MeshB {
    let r = r.min(size.x.min(size.y).min(size.z) * 0.45).max(0.0);
    let steps = if r > 0.0 {
        (segs(r, tol) / 4).clamp(1, 6)
    } else {
        0
    };
    let outline = rounded_rect([c.x, c.y], size.x, size.y, r, steps.max(1));
    extrude(
        &outline,
        &[],
        c.z - size.z / 2.0,
        c.z + size.z / 2.0,
        r,
        steps,
        Caps::General,
    )
}

/// Parts are unions of overlapping closed shells (a slab, a boss, a rib). Where two shells
/// share a plane, point-in-solid tests that count ray crossings or read the nearest face's
/// normal (ours and any checker's) see one crossing where there are two. Each shell after
/// the first is moved by a few micrometres — (1 + k mod 7) · 2 µm along a fixed oblique
/// direction — so no two shells of a part are coplanar or touch exactly; the largest shift
/// (14 µm) is far below every clearance and tolerance in use. Returns the shell count.
pub fn separate_shells(d: &mut TriMeshData) -> usize {
    let n = d.verts.len();
    let mut par: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for t in &d.tris {
        for k in 1..3 {
            let (a, b) = (find(&mut par, t[0] as usize), find(&mut par, t[k] as usize));
            if a != b {
                par[a.max(b)] = a.min(b);
            }
        }
    }
    // shells numbered by first appearance in the triangle list
    let mut id: BTreeMap<usize, usize> = BTreeMap::new();
    for t in &d.tris {
        let r = find(&mut par, t[0] as usize);
        let next = id.len();
        id.entry(r).or_insert(next);
    }
    if id.len() <= 1 {
        return id.len();
    }
    let u = V3::new(0.48, 0.57, 0.67).normalize();
    let mut moved = vec![false; n];
    for t in &d.tris {
        for &vi in t {
            let vi = vi as usize;
            if moved[vi] {
                continue;
            }
            moved[vi] = true;
            let k = id[&find(&mut par, vi)];
            if k > 0 {
                d.verts[vi] += u * (2e-6 * (1 + k % 7) as f64);
            }
        }
    }
    id.len()
}

/// Rotation taking +Z to `axis` (shortest arc).
pub fn z_to(axis: V3) -> crate::math::Quat {
    crate::math::Quat::from_rotation_arc(V3::Z, axis.normalize_or(V3::Z))
}

// ---------------------------------------------------------------------------------------
// CSG through forma-core
// ---------------------------------------------------------------------------------------

/// Boolean operation kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Csg {
    Union,
    Difference,
    Intersect,
}

fn to_poly(m: &MeshB) -> forma_core::PolyMesh {
    let mut p = forma_core::PolyMesh::new();
    for v in &m.v {
        p.add_vert(forma_core::math::Vec3::new(v.x, v.y, v.z));
    }
    for t in &m.t {
        p.add_face(vec![t[0] as usize, t[1] as usize, t[2] as usize], 0, None);
    }
    p
}

fn from_poly(p: &forma_core::PolyMesh) -> MeshB {
    let mut m = MeshB::new();
    for v in &p.verts {
        m.vert(V3::new(v.x, v.y, v.z));
    }
    for fi in 0..p.faces.len() {
        for t in p.triangulate_face(fi) {
            m.tri(t[0] as u32, t[1] as u32, t[2] as u32);
        }
    }
    m
}

/// `a op b` through the kernel's boolean. Errors carry the kernel's message.
pub fn csg(a: &MeshB, b: &MeshB, op: Csg) -> Result<MeshB, String> {
    let k = match op {
        Csg::Union => forma_core::boolean::BoolOp::Union,
        Csg::Difference => forma_core::boolean::BoolOp::Difference,
        Csg::Intersect => forma_core::boolean::BoolOp::Intersect,
    };
    let r = forma_core::boolean::boolean_op(&to_poly(a), &to_poly(b), k, None, 0)?;
    Ok(from_poly(&r))
}

/// Subtracts every cutter in turn (stops at the first failure).
pub fn cut_all(mut a: MeshB, cutters: &[MeshB]) -> Result<MeshB, String> {
    for c in cutters {
        a = csg(&a, c, Csg::Difference)?;
    }
    Ok(a)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn revolve_and_extrude_are_closed_with_right_volume() {
        let r = 0.05;
        let n = 256;
        let cyl = revolve(&[(0.0, 0.0), (r, 0.0), (r, 0.1), (0.0, 0.1)], n, false);
        let v = cyl.volume();
        let exact = PI * r * r * 0.1;
        assert!((v - exact).abs() / exact < 1e-3, "{v} {exact}");
        let sq = [[0.0, 0.0], [0.1, 0.0], [0.1, 0.1], [0.0, 0.1]];
        let hole = circle([0.05, 0.05], 0.02, 64, 0.0);
        let ex = extrude(&sq, &[hole], 0.0, 0.01, 0.0, 0, Caps::General);
        let v = ex.volume();
        let want = (0.01 - area2(&circle([0.05, 0.05], 0.02, 64, 0.0))) * 0.01;
        assert!((v - want).abs() < 1e-9, "{v} {want}");
    }
}
