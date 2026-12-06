//! Constant-radius rounded fillet of selected edges on a closed polygon mesh.
//!
//! Algorithm (offset-line fillet with conic end profiles, after the vertex-split bevel of
//! common modellers):
//!
//! 1. Each selected edge `e` between faces `f0`, `f1` with unit normals `n0`, `n1` turns by
//!    `phi = acos(n0·n1)`. A ball of radius `r` touching both face planes touches them at the
//!    in-face distance `t = r·tan(phi/2)` from the edge (convex and concave alike).
//! 2. In every face, each selected edge is replaced by its offset line at distance `t`.
//!    Where two selected edges of a face meet at a vertex, the new corner is the intersection
//!    of their offset lines. Where a selected edge meets an unselected one, the corner slides
//!    along the unselected edge until it is `t` away from the selected edge (one common slide
//!    point per unselected edge end, the larger of the two faces' needs).
//! 3. Each selected edge becomes a strip of `segs` quads. Its cross-section at each end is a
//!    rational quadratic Bézier from the corner on `f0` to the corner on `f1` with weight
//!    `cos(phi/2)`. With the control point on the original edge (both corners are offset
//!    intersections) that is the exact circular arc of radius `r`; when a corner slid along
//!    an unselected edge the control point is the original vertex and the section is the
//!    exact mitre ellipse of the rolling-ball cylinder (an affine image of the arc).
//! 4. Each vertex with a selected edge gets a corner patch bounded by the section ends and
//!    the trimmed face corners: a spherical patch around the mitre centre when every edge at
//!    the vertex is selected and they all turn the same way (exact ball corner for three
//!    faces), otherwise a fan from the vertex or a ring fill toward the boundary centroid
//!    (approximate; reported).
//!
//! The result is checked: every face polygon must stay simple and keep its orientation, and
//! the surface must be closed and 2-manifold. Where this cannot hold (radius too large for a
//! face, an unselected edge too short for its slide, an open or non-manifold input) the
//! operation fails with the place and the largest radius that would fit. It never
//! substitutes a chamfer.

use crate::math::Vec3;
use crate::mesh::{edge_key, PolyMesh};
use smallvec::SmallVec;
use std::collections::{BTreeMap, HashMap, HashSet};

/// An unselected edge that leaves a filleted corner at less than this cosine to the offset
/// direction (nearly along the selected edge) cannot carry the corner's slide: the face folds
/// back. Internal diagonals of planar regions are merged away first
/// ([`merge_coplanar_slides`]), so this only fires on real folds.
const MIN_SLIDE_COS: f64 = 0.05;
/// Edges turning less than this (degrees) are treated as flat and skipped.
const MIN_TURN_DEG: f64 = 1.0;
/// Edges turning more than this cannot be filleted (the tangent distance diverges).
const MAX_TURN_DEG: f64 = 170.0;

/// What `fillet_edges` did, beyond the mesh.
#[derive(Debug, Clone, Default)]
pub struct FilletReport {
    pub edges: usize,
    pub corners_exact: usize,
    pub corners_approx: usize,
    /// Edges dropped because they were flat (turn < 1°).
    pub flat_skipped: usize,
    pub notes: Vec<String>,
}

#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Debug)]
enum Key {
    /// Original vertex kept.
    Orig(usize),
    /// Offset intersection inside face `f` at vertex `w`.
    X(usize, usize),
    /// Slide point on unselected edge `(a,b)` (sorted key) near end `w`.
    P((usize, usize), usize),
    /// Interior profile point `k` of selected edge (sorted key) at end `w`.
    Prof((usize, usize), usize, usize),
    /// Patch interior point.
    Patch(usize, usize),
}

fn fmt_p(p: Vec3) -> String {
    format!("({:.4}, {:.4}, {:.4})", p.x, p.y, p.z)
}

struct Builder {
    out: PolyMesh,
    ids: HashMap<Key, usize>,
}

impl Builder {
    fn id(&mut self, k: Key, p: Vec3) -> usize {
        if let Some(&i) = self.ids.get(&k) {
            return i;
        }
        let i = self.out.add_vert(p);
        self.ids.insert(k, i);
        i
    }
}

fn rational_bezier(a: Vec3, q: Vec3, b: Vec3, w: f64, s: f64) -> Vec3 {
    let b0 = (1.0 - s) * (1.0 - s);
    let b1 = 2.0 * w * s * (1.0 - s);
    let b2 = s * s;
    let den = b0 + b1 + b2;
    (a * b0 + q * b1 + b * b2) / den
}

/// Bézier parameter at which the arc of total turn `phi` (weight `cos(phi/2)`) has swept
/// the fraction `f` of its angle, so section points are evenly spaced on the circle (and on
/// its affine images, the mitre ellipses).
fn uniform_angle_param(phi: f64, f: f64) -> f64 {
    let a = 0.5 * phi;
    let w = a.cos();
    let canon = |s: f64| {
        let (b0, b1, b2) = ((1.0 - s) * (1.0 - s), 2.0 * w * s * (1.0 - s), s * s);
        let den = b0 + b1 + b2;
        let x = (a.cos() * (b0 + b2) + b1 / a.cos()) / den;
        let y = a.sin() * (b2 - b0) / den;
        y.atan2(x)
    };
    let target = -a + 2.0 * a * f;
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if canon(mid) < target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// Signed area of a polygon projected on the plane with normal `n`.
fn signed_area(pts: &[Vec3], n: Vec3) -> f64 {
    let m = pts.len();
    if m < 3 {
        return 0.0;
    }
    let mut acc = Vec3::ZERO;
    for i in 0..m {
        acc += pts[i].cross(pts[(i + 1) % m]);
    }
    0.5 * acc.dot(n)
}

/// The unselected edge that corner `i` of a face slides along when exactly one of the corner's
/// two edges is selected (directed as in the face).
fn slide_edge(
    face: &[usize],
    i: usize,
    is_sel: &dyn Fn(usize, usize) -> bool,
) -> Option<(usize, usize)> {
    let n = face.len();
    let w = face[i];
    let a = face[(i + n - 1) % n];
    let b = face[(i + 1) % n];
    match (is_sel(a, w), is_sel(w, b)) {
        (true, false) => Some((w, b)),
        (false, true) => Some((a, w)),
        _ => None,
    }
}

/// Merges coplanar faces across the unselected edges that filleted corners slide along, while
/// the union stays a convex polygon. A triangulated planar region (a shelled rim, a wall split
/// along a diagonal) then slides its corners along the region's real boundary (the mitre of a
/// rim, the next wall), so the fillet ends are the exact sections and not skewed along an
/// internal diagonal. Merging coplanar faces does not move the surface. Returns `None` when
/// nothing merged, so meshes without such diagonals are untouched.
fn merge_coplanar_slides(
    mesh: &PolyMesh,
    is_sel: &dyn Fn(usize, usize) -> bool,
) -> Option<PolyMesh> {
    let mut out = mesh.clone();
    let mut merged_any = false;
    let scale = {
        let bb = mesh.aabb();
        (bb.max - bb.min).len().max(1e-300)
    };
    'restart: for _ in 0..mesh.faces.len() {
        let mut dir_face: HashMap<(usize, usize), usize> = HashMap::new();
        for (fi, f) in out.faces.iter().enumerate() {
            let n = f.verts.len();
            for i in 0..n {
                dir_face.insert((f.verts[i], f.verts[(i + 1) % n]), fi);
            }
        }
        for fi in 0..out.faces.len() {
            let nrm = out.face_normal(fi);
            let verts: Vec<usize> = out.faces[fi].verts.to_vec();
            for i in 0..verts.len() {
                let Some((p, q)) = slide_edge(&verts, i, is_sel) else {
                    continue;
                };
                let Some(&g) = dir_face.get(&(q, p)) else {
                    continue;
                };
                if g == fi || out.face_normal(g).dot(nrm) < 1.0 - 1e-12 {
                    continue;
                }
                // fi runs p→q; start it at q so it ends at p, then append g from after p to
                // before q.
                let fv = &out.faces[fi].verts;
                let gv = &out.faces[g].verts;
                let kq = fv.iter().position(|&v| v == q)?;
                let kp = gv.iter().position(|&v| v == p)?;
                let mut poly: Vec<usize> = (0..fv.len()).map(|k| fv[(kq + k) % fv.len()]).collect();
                poly.extend((1..gv.len() - 1).map(|k| gv[(kp + k) % gv.len()]));
                let m = poly.len();
                let convex = (0..m).all(|k| {
                    let a = out.verts[poly[k]];
                    let b = out.verts[poly[(k + 1) % m]];
                    let c = out.verts[poly[(k + 2) % m]];
                    (b - a).cross(c - b).dot(nrm) > 1e-9 * scale * scale
                });
                if !convex {
                    continue;
                }
                let (lo, hi) = (fi.min(g), fi.max(g));
                let keep = out.faces[fi].clone();
                let mut face = keep;
                face.verts = poly.into_iter().collect();
                face.uvs.clear();
                out.faces[lo] = face;
                out.faces.remove(hi);
                merged_any = true;
                continue 'restart;
            }
        }
        break;
    }
    merged_any.then_some(out)
}

/// Section points of a fillet strip at one end, with their keys.
type Section = Vec<(Key, Vec3)>;

/// Rolls a ball of `radius` along every selected edge. `segs` is the number of strips across
/// each fillet (1 = an exact-offset chamfer). Returns the new mesh and a report.
pub fn fillet_edges(
    mesh: &PolyMesh,
    selected: &[(usize, usize)],
    radius: f64,
    segs: usize,
    op_id: u32,
) -> Result<(PolyMesh, FilletReport), String> {
    if !(radius.is_finite() && radius > 0.0) {
        return Err(format!(
            "fillet: radius must be > 0 (got {radius}); fix: pass a positive radius"
        ));
    }
    let segs = segs.clamp(1, 16);
    let raw: HashSet<(usize, usize)> = selected.iter().map(|&(u, v)| edge_key(u, v)).collect();
    let merged = merge_coplanar_slides(mesh, &|a, b| raw.contains(&edge_key(a, b)));
    let mesh = merged.as_ref().unwrap_or(mesh);
    let nf = mesh.faces.len();
    // Directed edge -> face, and manifold check.
    let mut dir_face: HashMap<(usize, usize), usize> = HashMap::new();
    for (fi, f) in mesh.faces.iter().enumerate() {
        let n = f.verts.len();
        for i in 0..n {
            let a = f.verts[i];
            let b = f.verts[(i + 1) % n];
            if dir_face.insert((a, b), fi).is_some() {
                return Err(format!(
                    "fillet: the surface is not 2-manifold at edge {}–{} (a directed edge is used twice); fix: run | remesh() or rebuild the part as one closed solid",
                    fmt_p(mesh.verts[a]),
                    fmt_p(mesh.verts[b])
                ));
            }
        }
    }
    for &(a, b) in dir_face.keys() {
        if !dir_face.contains_key(&(b, a)) {
            return Err(format!(
                "fillet: the surface is open at edge {}–{}; fix: fillet needs a closed solid (close it, or use shell after filleting)",
                fmt_p(mesh.verts[a]),
                fmt_p(mesh.verts[b])
            ));
        }
    }
    let normals: Vec<Vec3> = (0..nf).map(|fi| mesh.face_normal(fi)).collect();
    let bb = mesh.aabb();
    let scale = (bb.max - bb.min).len().max(1e-9);
    let tol = scale * 1e-9;

    // Selected edges with their turn and tangent distance.
    let mut report = FilletReport::default();
    let mut sel: HashMap<(usize, usize), (f64, f64)> = HashMap::new(); // key -> (phi, t)
    for &(u, v) in selected {
        let k = edge_key(u, v);
        if sel.contains_key(&k) {
            continue;
        }
        let (Some(&f0), Some(&f1)) = (dir_face.get(&(u, v)), dir_face.get(&(v, u))) else {
            continue;
        };
        let c = normals[f0].dot(normals[f1]).clamp(-1.0, 1.0);
        let phi = c.acos();
        if phi.to_degrees() < MIN_TURN_DEG {
            report.flat_skipped += 1;
            continue;
        }
        if phi.to_degrees() > MAX_TURN_DEG {
            return Err(format!(
                "fillet: edge {}–{} folds back ({:.0}° turn), a ball cannot roll along it; fix: select fewer edges (e.g. sharp:60) or rebuild that region",
                fmt_p(mesh.verts[u]),
                fmt_p(mesh.verts[v]),
                phi.to_degrees()
            ));
        }
        sel.insert(k, (phi, radius * (phi * 0.5).tan()));
    }
    if sel.is_empty() {
        return Err(
            "fillet: no selected edge turns (all are flat); fix: select edges with a real corner, e.g. sharp or sharp:20"
                .into(),
        );
    }
    report.edges = sel.len();
    let is_sel = |a: usize, b: usize| sel.contains_key(&edge_key(a, b));

    // Per (face, corner) classification and slides.
    // slide[(edge_key, w)] = distance from w along the unselected edge.
    let mut slide: HashMap<((usize, usize), usize), f64> = HashMap::new();
    let mut xpts: HashMap<(usize, usize), Vec3> = HashMap::new(); // (f, w) -> X
    let dir = |a: usize, b: usize| (mesh.verts[b] - mesh.verts[a]).normalized();
    for (fi, f) in mesh.faces.iter().enumerate() {
        let n = f.verts.len();
        let nrm = normals[fi];
        for i in 0..n {
            let w = f.verts[i];
            let a = f.verts[(i + n - 1) % n];
            let b = f.verts[(i + 1) % n];
            let in_s = is_sel(a, w);
            let out_s = is_sel(w, b);
            if !in_s && !out_s {
                continue;
            }
            let pw = mesh.verts[w];
            let d_in = dir(a, w);
            let d_out = dir(w, b);
            let m_in = nrm.cross(d_in).normalized();
            let m_out = nrm.cross(d_out).normalized();
            if in_s && out_s {
                let t_in = sel[&edge_key(a, w)].1;
                let t_out = sel[&edge_key(w, b)].1;
                let den = d_in.dot(m_out);
                let x = if den.abs() < 1e-9 {
                    pw + m_in * t_in
                } else {
                    let s = (t_out - t_in * m_in.dot(m_out)) / den;
                    pw + m_in * t_in + d_in * s
                };
                xpts.insert((fi, w), x);
            } else if in_s {
                // slide along out edge (w,b)
                let t_in = sel[&edge_key(a, w)].1;
                let c = d_out.dot(m_in);
                if c < MIN_SLIDE_COS {
                    return Err(format!(
                        "fillet: at {} the face folds back along the unselected edge toward {}; fix: also select that edge, or fillet a smaller set",
                        fmt_p(pw),
                        fmt_p(mesh.verts[b])
                    ));
                }
                let s = t_in / c;
                let e = slide.entry((edge_key(w, b), w)).or_insert(0.0);
                *e = e.max(s);
            } else {
                let t_out = sel[&edge_key(w, b)].1;
                let c = -d_in.dot(m_out);
                if c < MIN_SLIDE_COS {
                    return Err(format!(
                        "fillet: at {} the face folds back along the unselected edge toward {}; fix: also select that edge, or fillet a smaller set",
                        fmt_p(pw),
                        fmt_p(mesh.verts[a])
                    ));
                }
                let s = t_out / c;
                let e = slide.entry((edge_key(a, w), w)).or_insert(0.0);
                *e = e.max(s);
            }
        }
    }
    // Slide limits on unselected edges.
    let mut worst_ratio: f64 = 0.0;
    let mut worst_at = Vec3::ZERO;
    for (&(k, w), &s) in &slide {
        let len = (mesh.verts[k.0] - mesh.verts[k.1]).len();
        let other = if k.0 == w { k.1 } else { k.0 };
        let s_other = slide.get(&(k, other)).copied().unwrap_or(0.0);
        let ratio = (s + s_other) / (0.98 * len).max(1e-300);
        if ratio > worst_ratio {
            worst_ratio = ratio;
            worst_at = mesh.verts[w];
        }
    }
    let unit_note = "in model units";
    if worst_ratio > 1.0 {
        return Err(format!(
            "fillet: radius {radius} needs more room along a short unselected edge near {}; largest radius that fits there ≈ {:.4} ({unit_note}); fix: use a smaller radius, or also select the short edges",
            fmt_p(worst_at),
            radius / worst_ratio
        ));
    }

    let pos_slide = |k: (usize, usize), w: usize, s: f64| -> Vec3 {
        let other = if k.0 == w { k.1 } else { k.0 };
        let pw = mesh.verts[w];
        pw + (mesh.verts[other] - pw).normalized() * s
    };

    let mut bld = Builder {
        out: PolyMesh::new(),
        ids: HashMap::new(),
    };
    bld.out.materials = mesh.materials.clone();
    bld.out.smooth_angle_deg = mesh.smooth_angle_deg;
    bld.out.weighted_normals = mesh.weighted_normals;

    // Corner chain of face fi at its local index i, as (key, pos), in face winding order.
    let chain = |fi: usize, i: usize| -> SmallVec<[(Key, Vec3); 3]> {
        let f = &mesh.faces[fi];
        let n = f.verts.len();
        let w = f.verts[i];
        let a = f.verts[(i + n - 1) % n];
        let b = f.verts[(i + 1) % n];
        let in_s = is_sel(a, w);
        let out_s = is_sel(w, b);
        let mut c: SmallVec<[(Key, Vec3); 3]> = SmallVec::new();
        if in_s && out_s {
            c.push((Key::X(fi, w), xpts[&(fi, w)]));
        } else if in_s {
            let k = edge_key(w, b);
            let s = slide[&(k, w)];
            c.push((Key::P(k, w), pos_slide(k, w, s)));
        } else if out_s {
            let k = edge_key(a, w);
            let s = slide[&(k, w)];
            c.push((Key::P(k, w), pos_slide(k, w, s)));
        } else {
            let ka = edge_key(a, w);
            if let Some(&s) = slide.get(&(ka, w)) {
                c.push((Key::P(ka, w), pos_slide(ka, w, s)));
            }
            c.push((Key::Orig(w), mesh.verts[w]));
            let kb = edge_key(w, b);
            if let Some(&s) = slide.get(&(kb, w)) {
                c.push((Key::P(kb, w), pos_slide(kb, w, s)));
            }
        }
        c
    };

    // 1. Trimmed faces, with simplicity / orientation checks.
    for (fi, f) in mesh.faces.iter().enumerate() {
        let n = f.verts.len();
        let mut loop_k: Vec<(Key, Vec3)> = Vec::with_capacity(n + 2);
        for i in 0..n {
            for kp in chain(fi, i) {
                if loop_k.last().map(|x| x.0) != Some(kp.0) {
                    loop_k.push(kp);
                }
            }
        }
        if loop_k.len() > 1 && loop_k.first().map(|x| x.0) == loop_k.last().map(|x| x.0) {
            loop_k.pop();
        }
        let orig_pts: Vec<Vec3> = f.verts.iter().map(|&v| mesh.verts[v]).collect();
        let a0 = signed_area(&orig_pts, normals[fi]);
        let pts: Vec<Vec3> = loop_k.iter().map(|x| x.1).collect();
        let a1 = signed_area(&pts, normals[fi]);
        let changed = loop_k.iter().any(|x| !matches!(x.0, Key::Orig(_)));
        if changed && (a1 <= 0.02 * a0.abs() || !polygon_simple(&pts, normals[fi])) {
            // Largest radius estimate: shrink until this face survives.
            let fit = fit_radius_for_face(mesh, fi, &sel, radius, &normals);
            return Err(format!(
                "fillet: radius {radius} is too large for the face at {} (its trimmed outline would turn inside out); largest radius that fits there ≈ {:.4} ({unit_note}); fix: use a smaller radius",
                fmt_p(mesh.face_centroid(fi)),
                fit
            ));
        }
        let vids: SmallVec<[usize; 4]> = loop_k.iter().map(|&(k, p)| bld.id(k, p)).collect();
        if vids.len() >= 3 {
            let nfi = bld
                .out
                .add_face_with_tags(vids, op_id, Some(f.lineage), &f.tags);
            bld.out.faces[nfi].mat_id = f.mat_id;
        }
    }

    // Helper: locate a vertex in a face.
    let idx_in = |fi: usize, w: usize| -> Option<usize> {
        mesh.faces[fi].verts.iter().position(|&x| x == w)
    };

    // Profile of selected edge k at end w: points from the corner on face `from` to the corner
    // on face `to` (both incident to k), endpoints included.
    let mut profile_cache: HashMap<((usize, usize), usize), Section> = HashMap::new();
    // Interior section points already made at each vertex: coincident points (two strips that
    // meet in an exact mitre) share one vertex.
    let mut at_w: HashMap<usize, Vec<(Key, Vec3)>> = HashMap::new();
    let weld_tol = scale * 1e-7;
    let mut profile =
        |bld: &mut Builder, k: (usize, usize), w: usize, f0: usize| -> Vec<(Key, Vec3)> {
            // canonical orientation: from the face holding directed edge (k.0 -> k.1)
            let fa = dir_face[&(k.0, k.1)];
            let fb = dir_face[&(k.1, k.0)];
            let pts = profile_cache.entry((k, w)).or_insert_with(|| {
                let ia = idx_in(fa, w).unwrap_or(0);
                let ib = idx_in(fb, w).unwrap_or(0);
                let ca = chain(fa, ia)[0];
                let cb = chain(fb, ib)[0];
                let (phi, _) = sel[&k];
                // A point slid along an edge between coplanar faces (the mitre of a shelled
                // rim) is a mitre point of the merged plane, like `X`.
                let mitre_like = |k: &Key| match *k {
                    Key::X(..) => true,
                    Key::P(e, _) => match (dir_face.get(&(e.0, e.1)), dir_face.get(&(e.1, e.0))) {
                        (Some(&f0), Some(&f1)) => normals[f0].dot(normals[f1]) >= 1.0 - 1e-9,
                        _ => false,
                    },
                    _ => false,
                };
                let both_x = mitre_like(&ca.0) && mitre_like(&cb.0);
                let q = if both_x {
                    let p0 = mesh.verts[k.0];
                    let d = (mesh.verts[k.1] - p0).normalized();
                    let pa = p0 + d * (ca.1 - p0).dot(d);
                    let pb = p0 + d * (cb.1 - p0).dot(d);
                    (pa + pb) * 0.5
                } else {
                    mesh.verts[w]
                };
                // Turn angle of the section from its own end tangents (the lines from the
                // control point to both ends): equal to the dihedral `phi` for an exact arc,
                // and identical for the two edges of a smooth chain that share the slid ends
                // at `w`, so their sections coincide and weld instead of leaving slivers.
                let (ta, tb) = ((ca.1 - q).normalized(), (cb.1 - q).normalized());
                let turn = if (ca.1 - q).len() > weld_tol && (cb.1 - q).len() > weld_tol {
                    std::f64::consts::PI - ta.dot(tb).clamp(-1.0, 1.0).acos()
                } else {
                    phi
                };
                let wgt = (turn * 0.5).cos();
                let mut v = Vec::with_capacity(segs + 1);
                v.push(ca);
                let made = at_w.entry(w).or_default();
                for j in 1..segs {
                    let s = uniform_angle_param(turn, j as f64 / segs as f64);
                    let p = rational_bezier(ca.1, q, cb.1, wgt, s);
                    let key = made
                        .iter()
                        .find(|(_, x)| (*x - p).len() <= weld_tol)
                        .map_or(Key::Prof(k, w, j), |(kk, _)| *kk);
                    if key == Key::Prof(k, w, j) {
                        made.push((key, p));
                    }
                    v.push((key, p));
                }
                v.push(cb);
                v
            });
            let mut out = pts.clone();
            if f0 != fa {
                out.reverse();
            }
            for p in &mut out {
                let _ = bld.id(p.0, p.1);
            }
            out
        };

    // 2. Strips.
    let mut sel_keys: Vec<(usize, usize)> = sel.keys().copied().collect();
    sel_keys.sort_unstable();
    for &k in &sel_keys {
        let f0 = dir_face[&(k.0, k.1)];
        let pu = profile(&mut bld, k, k.0, f0);
        let pv = profile(&mut bld, k, k.1, f0);
        let mat = mesh.faces[f0].mat_id;
        for j in 0..segs {
            let q: SmallVec<[usize; 4]> = [pu[j].0, pu[j + 1].0, pv[j + 1].0, pv[j].0]
                .iter()
                .map(|kk| bld.ids[kk])
                .collect();
            let mut dedup: SmallVec<[usize; 4]> = SmallVec::new();
            for x in q {
                if !dedup.contains(&x) {
                    dedup.push(x);
                }
            }
            if dedup.len() >= 3 {
                let fi = bld.out.add_face(dedup, op_id, Some("fillet"));
                bld.out.faces[fi].mat_id = mat;
            }
        }
    }

    // 3. Corner patches.
    let mut verts_with_sel: BTreeMap<usize, ()> = BTreeMap::new();
    for &k in &sel_keys {
        verts_with_sel.insert(k.0, ());
        verts_with_sel.insert(k.1, ());
    }
    let mut v_faces: HashMap<usize, Vec<usize>> = HashMap::new();
    for (fi, f) in mesh.faces.iter().enumerate() {
        for &v in &f.verts {
            v_faces.entry(v).or_default().push(fi);
        }
    }
    for &w in verts_with_sel.keys() {
        let inc = &v_faces[&w];
        // Fan order: f -> face holding directed (b, w) where b = next(w) in f.
        let mut fan: Vec<usize> = Vec::with_capacity(inc.len());
        let start = inc[0];
        let mut cur = start;
        let mut guard = 0;
        loop {
            fan.push(cur);
            let i = idx_in(cur, w).unwrap_or(0);
            let n = mesh.faces[cur].verts.len();
            let b = mesh.faces[cur].verts[(i + 1) % n];
            let Some(&nx) = dir_face.get(&(b, w)) else {
                return Err(format!(
                    "fillet: open fan at {}; fix: close the solid first",
                    fmt_p(mesh.verts[w])
                ));
            };
            cur = nx;
            guard += 1;
            if cur == start || guard > inc.len() + 1 {
                break;
            }
        }
        if fan.len() != inc.len() {
            return Err(format!(
                "fillet: the faces around {} do not form one fan (the solid touches itself at a vertex); fix: separate the touching parts, or fillet elsewhere",
                fmt_p(mesh.verts[w])
            ));
        }
        let mut lp: Vec<(Key, Vec3)> = Vec::new();
        let mut all_sel = true;
        let mut turn_sign = 0i32;
        let mut mixed = false;
        for (j, &fi) in fan.iter().enumerate() {
            let i = idx_in(fi, w).unwrap_or(0);
            for kp in chain(fi, i) {
                lp.push(kp);
            }
            let n = mesh.faces[fi].verts.len();
            let b = mesh.faces[fi].verts[(i + 1) % n];
            let k = edge_key(w, b);
            if sel.contains_key(&k) {
                let pr = profile(&mut bld, k, w, fi);
                lp.extend(pr);
                // convexity of this edge
                let fnext = fan[(j + 1) % fan.len()];
                let other_c = mesh.face_centroid(fnext);
                let s = if (other_c - mesh.verts[w]).dot(normals[fi]) < 0.0 {
                    1
                } else {
                    -1
                };
                if turn_sign == 0 {
                    turn_sign = s;
                } else if turn_sign != s {
                    mixed = true;
                }
            } else {
                // An unselected edge between coplanar faces (the mitre of a shelled rim) does
                // not bound the ball: the corner is still an exact ball corner.
                let fnext = fan[(j + 1) % fan.len()];
                if normals[fi].dot(normals[fnext]) < 1.0 - 1e-9 {
                    all_sel = false;
                }
            }
        }
        // Dedupe consecutive keys (cyclic) and collapse spikes a,b,a.
        let mut ks: Vec<(Key, Vec3)> = Vec::new();
        for kp in lp {
            if ks.last().map(|x| x.0) != Some(kp.0) {
                ks.push(kp);
            }
        }
        while ks.len() > 1 && ks.first().map(|x| x.0) == ks.last().map(|x| x.0) {
            ks.pop();
        }
        let mut changed = true;
        while changed && ks.len() >= 3 {
            changed = false;
            let m = ks.len();
            for i in 0..m {
                let a = ks[(i + m - 1) % m].0;
                let c = ks[(i + 1) % m].0;
                if a == c {
                    // remove ks[i] and ks[i+1]
                    let i1 = (i + 1) % m;
                    let (lo, hi) = if i < i1 { (i, i1) } else { (i1, i) };
                    ks.remove(hi);
                    ks.remove(lo);
                    changed = true;
                    break;
                }
            }
            while ks.len() > 1 && ks.first().map(|x| x.0) == ks.last().map(|x| x.0) {
                ks.pop();
            }
        }
        // Also collapse geometrically coincident profiles (exact mitres): if two boundary
        // points coincide, weld them by reusing the first id.
        if ks.len() < 3 {
            continue;
        }
        // Patch is traversed opposite to the faces' chains.
        ks.reverse();
        let ids: Vec<usize> = ks.iter().map(|&(k, p)| bld.id(k, p)).collect();
        let pts: Vec<Vec3> = ks.iter().map(|x| x.1).collect();
        let mat = mesh.faces[fan[0]].mat_id;
        let has_orig = ks.iter().position(|x| x.0 == Key::Orig(w));
        if let Some(oi) = has_orig {
            // Fan from the original vertex.
            let m = ids.len();
            for j in 1..m - 1 {
                let a = ids[(oi + j) % m];
                let b = ids[(oi + j + 1) % m];
                let tri: SmallVec<[usize; 4]> = SmallVec::from_slice(&[ids[oi], a, b]);
                let fi = bld.out.add_face(tri, op_id, Some("fillet_corner"));
                bld.out.faces[fi].mat_id = mat;
            }
            report.corners_approx += 1;
            continue;
        }
        if ids.len() == 3 && !all_sel {
            let fi = bld
                .out
                .add_face(SmallVec::from_slice(&ids), op_id, Some("fillet_corner"));
            bld.out.faces[fi].mat_id = mat;
            report.corners_approx += 1;
            continue;
        }
        // Ring fill toward an apex.
        let centroid = pts.iter().fold(Vec3::ZERO, |a, &b| a + b) / pts.len() as f64;
        let exact = all_sel && !mixed;
        let (centre, apex) = if exact {
            // mitre centre: n_f·(c - w) = -s·r for every incident face (s = +1 convex).
            let target = -(turn_sign as f64) * radius;
            let c = solve_mitre(
                mesh.verts[w],
                &fan.iter().map(|&f| normals[f]).collect::<Vec<_>>(),
                target,
            );
            let mut dsum = Vec3::ZERO;
            let mut rsum = 0.0;
            for &p in &pts {
                dsum += (p - c).normalized();
                rsum += (p - c).len();
            }
            let rad = rsum / pts.len() as f64;
            (Some(c), c + dsum.normalized() * rad)
        } else {
            (None, centroid)
        };
        if exact {
            report.corners_exact += 1;
        } else {
            report.corners_approx += 1;
        }
        let rings = segs.max(1);
        let m = ids.len();
        let mut prev_ring = ids.clone();
        for r_i in 1..rings {
            let s = r_i as f64 / rings as f64;
            let mut ring = Vec::with_capacity(m);
            for (j, &p) in pts.iter().enumerate() {
                let q = match centre {
                    Some(c) => {
                        let d0 = p - c;
                        let d1 = apex - c;
                        let dir = (d0.normalized() * (1.0 - s) + d1.normalized() * s).normalized();
                        let rr = d0.len() * (1.0 - s) + d1.len() * s;
                        c + dir * rr
                    }
                    None => p.lerp(apex, s),
                };
                ring.push(bld.id(Key::Patch(w, r_i * 4096 + j), q));
            }
            for j in 0..m {
                let quad: SmallVec<[usize; 4]> = SmallVec::from_slice(&[
                    prev_ring[j],
                    prev_ring[(j + 1) % m],
                    ring[(j + 1) % m],
                    ring[j],
                ]);
                let fi = bld.out.add_face(quad, op_id, Some("fillet_corner"));
                bld.out.faces[fi].mat_id = mat;
            }
            prev_ring = ring;
        }
        let apex_id = bld.id(Key::Patch(w, usize::MAX), apex);
        for j in 0..m {
            let tri: SmallVec<[usize; 4]> =
                SmallVec::from_slice(&[prev_ring[j], prev_ring[(j + 1) % m], apex_id]);
            let fi = bld.out.add_face(tri, op_id, Some("fillet_corner"));
            bld.out.faces[fi].mat_id = mat;
        }
    }

    // Weld coincident points (exact mitres produce coincident profiles) and verify closure.
    let mut out = bld.out;
    out.weld_and_clean(tol.max(1e-12));
    let mut seen: HashSet<(usize, usize)> = HashSet::new();
    let mut bad: Option<(usize, usize)> = None;
    for f in &out.faces {
        let n = f.verts.len();
        for i in 0..n {
            let e = (f.verts[i], f.verts[(i + 1) % n]);
            if !seen.insert(e) {
                bad = Some(e);
            }
        }
    }
    if bad.is_none() {
        for &(a, b) in &seen {
            if !seen.contains(&(b, a)) {
                bad = Some((a, b));
                break;
            }
        }
    }
    if let Some((a, b)) = bad {
        return Err(format!(
            "fillet: could not close the surface near {} (corner configuration not supported); fix: use a smaller radius or select fewer edges around that corner",
            fmt_p((out.verts[a] + out.verts[b]) * 0.5)
        ));
    }
    if report.corners_approx > 0 {
        report.notes.push(format!(
            "fillet: {} corner patch(es) approximated (edges ending at unfilleted corners or mixed convex/concave); {} exact ball corner(s)",
            report.corners_approx, report.corners_exact
        ));
    }
    Ok((out, report))
}

/// Least-squares point `c` with `n_f·(c - p) = target` for every normal (a mitre centre).
fn solve_mitre(p: Vec3, ns: &[Vec3], target: f64) -> Vec3 {
    // Normal equations A^T A x = A^T b, 3x3, with a tiny Tikhonov term.
    let mut ata = [[0.0f64; 3]; 3];
    let mut atb = [0.0f64; 3];
    let mut seen: Vec<Vec3> = Vec::new();
    for &n in ns {
        if seen.iter().any(|s| s.dot(n) > 0.9999) {
            continue;
        }
        seen.push(n);
        let a = [n.x, n.y, n.z];
        for r in 0..3 {
            for c in 0..3 {
                ata[r][c] += a[r] * a[c];
            }
            atb[r] += a[r] * target;
        }
    }
    for (r, row) in ata.iter_mut().enumerate() {
        row[r] += 1e-12;
    }
    let det = |m: &[[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det(&ata);
    if d.abs() < 1e-18 {
        let avg = ns.iter().fold(Vec3::ZERO, |a, &b| a + b).normalized();
        return p + avg * target;
    }
    let mut x = [0.0f64; 3];
    for (col, xc) in x.iter_mut().enumerate() {
        let mut m = ata;
        for r in 0..3 {
            m[r][col] = atb[r];
        }
        *xc = det(&m) / d;
    }
    p + Vec3::new(x[0], x[1], x[2])
}

fn polygon_simple(pts: &[Vec3], n: Vec3) -> bool {
    let m = pts.len();
    if m < 4 {
        return true;
    }
    let u = if n.x.abs() < 0.9 {
        n.cross(Vec3::X).normalized()
    } else {
        n.cross(Vec3::Y).normalized()
    };
    let v = n.cross(u);
    let p2: Vec<(f64, f64)> = pts.iter().map(|p| (p.dot(u), p.dot(v))).collect();
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    for i in 0..m {
        let a = p2[i];
        let b = p2[(i + 1) % m];
        for j in (i + 2)..m {
            if (j + 1) % m == i {
                continue;
            }
            let c = p2[j];
            let d = p2[(j + 1) % m];
            let d1 = cross(a, b, c);
            let d2 = cross(a, b, d);
            let d3 = cross(c, d, a);
            let d4 = cross(c, d, b);
            if ((d1 > 1e-15 && d2 < -1e-15) || (d1 < -1e-15 && d2 > 1e-15))
                && ((d3 > 1e-15 && d4 < -1e-15) || (d3 < -1e-15 && d4 > 1e-15))
            {
                return false;
            }
        }
    }
    true
}

/// Bisection for the largest radius at which face `fi`'s trimmed outline stays simple.
fn fit_radius_for_face(
    mesh: &PolyMesh,
    fi: usize,
    sel: &HashMap<(usize, usize), (f64, f64)>,
    radius: f64,
    normals: &[Vec3],
) -> f64 {
    let f = &mesh.faces[fi];
    let n = f.verts.len();
    let ok = |r: f64| -> bool {
        let scale = r / radius;
        let mut pts = Vec::with_capacity(n);
        for i in 0..n {
            let w = f.verts[i];
            let a = f.verts[(i + n - 1) % n];
            let b = f.verts[(i + 1) % n];
            let pw = mesh.verts[w];
            let d_in = (pw - mesh.verts[a]).normalized();
            let d_out = (mesh.verts[b] - pw).normalized();
            let m_in = normals[fi].cross(d_in).normalized();
            let m_out = normals[fi].cross(d_out).normalized();
            let t_in = sel.get(&edge_key(a, w)).map_or(0.0, |x| x.1 * scale);
            let t_out = sel.get(&edge_key(w, b)).map_or(0.0, |x| x.1 * scale);
            let den = d_in.dot(m_out);
            let p = if den.abs() < 1e-9 {
                pw + m_in * t_in.max(t_out)
            } else {
                let s = (t_out - t_in * m_in.dot(m_out)) / den;
                pw + m_in * t_in + d_in * s
            };
            pts.push(p);
        }
        let orig: Vec<Vec3> = f.verts.iter().map(|&v| mesh.verts[v]).collect();
        let a0 = signed_area(&orig, normals[fi]);
        signed_area(&pts, normals[fi]) > 0.02 * a0.abs() && polygon_simple(&pts, normals[fi])
    };
    let (mut lo, mut hi) = (0.0, radius);
    for _ in 0..30 {
        let mid = 0.5 * (lo + hi);
        if ok(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}
