//! Mass properties of triangle meshes, with provenance.
//!
//! **Exact path.** For a closed, consistently oriented mesh the volume, first and second
//! moments are surface integrals evaluated in closed form per triangle (Mirtich 1996,
//! "Fast and Accurate Computation of Polyhedral Mass Properties", JGT 1(2); in the
//! compact form of Eberly, "Polyhedral Mass Properties (Revisited)", Geometric Tools).
//! The only error is floating-point rounding. Uniform density is assumed.
//!
//! **Fallbacks.** When the mesh is open, non-manifold, inconsistently wound or encloses no
//! positive volume, the same integrals are evaluated on the 3D convex hull of its vertices
//! (`<CAUSE>_HULL`), and if the hull is degenerate, on the axis-aligned bounding box
//! (`<CAUSE>_BBOX`). Bounding boxes with no volume give zero mass (`<CAUSE>_FLAT`).
//! Every fallback is labelled [`Provenance::Estimated`] with that reason code;
//! [`Provenance::Exact`] is returned only when [`check_mesh`] finds the mesh watertight and
//! its shells do not overlap.
//!
//! **Overlapping shells.** The integrals sum every closed shell, so two shells that overlap
//! (or a shell crossing another) count the shared volume twice: a watertight mesh is not
//! enough for exactness. [`check_mesh`] splits the mesh into edge-connected shells and, for
//! every pair whose bounding boxes overlap with positive volume, runs two tests: (1) the
//! generalised winding number of the whole mesh at probe points just inside and just outside
//! sampled faces of both shells (a valid solid has winding 0 or 1 everywhere, a cavity
//! included; overlapping material gives 2); (2) whether any edge of one shell properly
//! crosses a triangle of the other (the surfaces intersect). Either one makes the mass
//! `Estimated { SELF_OVERLAP_HULL }` (convex-hull fallback). Solids welded into one shell
//! through non-manifold edges (a duplicated surface, boxes glued along an edge) get test (1)
//! on their own. Shells that only touch (shared faces, stacked boxes) and cavities stay
//! exact. Self-intersection *within* one manifold shell is not detected.

use std::collections::HashMap;

use rapier3d_f64::parry::math::SymmetricEigen3;
use rapier3d_f64::parry::transformation::try_convex_hull;

use crate::math::{Quat, M3, V3};
use crate::types::{MassProps, Provenance, TriMeshData};

/// Result of the watertightness/orientation check.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshCheck {
    pub triangles: usize,
    /// Triangles with (near) zero area. They are ignored for the edge test.
    pub degenerate_tris: usize,
    /// Undirected edges used by exactly one triangle.
    pub boundary_edges: usize,
    /// Undirected edges used by more than two triangles.
    pub non_manifold_edges: usize,
    /// Non-manifold edges whose two directions are used a different number of times (the
    /// surface is not a closed oriented cycle there). Balanced non-manifold edges, as where
    /// two closed solids share a face or an edge, keep the integrals exact.
    pub unbalanced_edges: usize,
    /// Edges used twice in the same direction (the two faces disagree on winding).
    pub misoriented_edges: usize,
    /// Signed enclosed volume (positive for outward winding).
    pub signed_volume: f64,
    /// Closed, edge-manifold, consistently wound and enclosing a positive volume after the
    /// winding is made outward. Inward-wound closed meshes count as watertight (`inward`).
    pub watertight: bool,
    /// Closed and consistent, but wound inward (volume < 0); integrals are negated.
    pub inward: bool,
    /// Edge-connected shells (computed for watertight meshes only).
    pub shells: usize,
    /// Shell pairs found overlapping or crossing, plus shells glued through non-manifold
    /// edges whose own probes find overlapping material (see the module docs); the
    /// integrals of a watertight mesh are exact only when this is zero.
    pub overlapping_shells: usize,
}

impl MeshCheck {
    /// Short machine code for why the mesh is not watertight, or `None`.
    pub fn cause(&self) -> Option<&'static str> {
        if self.watertight {
            None
        } else if self.triangles == 0 || self.triangles == self.degenerate_tris {
            Some("EMPTY_MESH")
        } else if self.boundary_edges > 0 {
            Some("OPEN_MESH")
        } else if self.unbalanced_edges > 0 {
            Some("NON_MANIFOLD")
        } else if self.misoriented_edges > 0 {
            Some("BAD_WINDING")
        } else {
            Some("ZERO_VOLUME")
        }
    }
}

/// Raw polyhedral integrals for unit density.
#[derive(Clone, Copy, Debug)]
pub struct Integrals {
    /// Signed volume.
    pub volume: f64,
    /// Centre of mass (undefined when `volume == 0`).
    pub com: V3,
    /// Inertia tensor about `com`, per unit density.
    pub inertia_unit: M3,
}

/// Mass properties plus the check that decided their provenance.
#[derive(Clone, Debug)]
pub struct MassReport {
    pub props: MassProps,
    pub check: MeshCheck,
    /// Machine-readable notes, e.g. `MASS_EST OPEN_MESH_HULL`.
    pub notes: Vec<String>,
}

fn bbox(verts: &[V3]) -> Option<(V3, V3)> {
    let first = *verts.first()?;
    Some(
        verts
            .iter()
            .fold((first, first), |(lo, hi), v| (lo.min(*v), hi.max(*v))),
    )
}

/// Welds vertices that coincide to within `1e-9 ×` the bounding-box diagonal, so meshes with
/// split seams (UV or normal seams) are still recognised as closed. Returns a vertex map.
fn weld_map(verts: &[V3]) -> Vec<usize> {
    let Some((lo, hi)) = bbox(verts) else {
        return Vec::new();
    };
    let q = ((hi - lo).length() * 1e-9).max(1e-12);
    let mut seen: HashMap<(i64, i64, i64), usize> = HashMap::new();
    verts
        .iter()
        .enumerate()
        .map(|(i, v)| {
            let k = (
                ((v.x - lo.x) / q).round() as i64,
                ((v.y - lo.y) / q).round() as i64,
                ((v.z - lo.z) / q).round() as i64,
            );
            *seen.entry(k).or_insert(i)
        })
        .collect()
}

/// Closedness, winding and volume check.
///
/// Watertight means: after welding coincident vertices, every undirected edge is used equally
/// often in both directions (no boundary, no misoriented pair, no unbalanced non-manifold
/// edge) and the enclosed volume is non-zero. That is exactly the condition under which the
/// divergence-theorem integrals are exact. Balanced non-manifold edges (two solids touching
/// along an edge or face) are counted in `non_manifold_edges` and noted, but stay exact.
/// For a watertight mesh, overlapping or crossing shells are counted in
/// `overlapping_shells` (see the module docs); self-intersection within one shell is not
/// detected.
pub fn check_mesh(mesh: &TriMeshData) -> MeshCheck {
    let mut c = MeshCheck {
        triangles: mesh.tris.len(),
        ..Default::default()
    };
    let n = mesh.verts.len();
    if mesh.tris.iter().any(|t| t.iter().any(|&i| i as usize >= n)) {
        // Out-of-range indices: treat the whole mesh as unusable.
        c.degenerate_tris = c.triangles;
        return c;
    }
    let map = weld_map(&mesh.verts);
    let scale = bbox(&mesh.verts).map_or(0.0, |(lo, hi)| (hi - lo).length());
    let area_eps = (scale * scale * 1e-14).max(1e-30);
    // Directed edge counts keyed by the undirected (lo, hi) pair: (forward, backward).
    let mut edges: HashMap<(usize, usize), (u32, u32)> = HashMap::new();
    for t in &mesh.tris {
        let ids = [map[t[0] as usize], map[t[1] as usize], map[t[2] as usize]];
        let [a, b, cc] = [
            mesh.verts[t[0] as usize],
            mesh.verts[t[1] as usize],
            mesh.verts[t[2] as usize],
        ];
        if ids[0] == ids[1]
            || ids[1] == ids[2]
            || ids[0] == ids[2]
            || (b - a).cross(cc - a).length() * 0.5 <= area_eps
        {
            c.degenerate_tris += 1;
            continue;
        }
        for k in 0..3 {
            let (u, v) = (ids[k], ids[(k + 1) % 3]);
            let e = edges.entry((u.min(v), u.max(v))).or_insert((0, 0));
            if u < v {
                e.0 += 1;
            } else {
                e.1 += 1;
            }
        }
    }
    for &(f, b) in edges.values() {
        match f + b {
            1 => c.boundary_edges += 1,
            2 => {
                if f != 1 {
                    c.misoriented_edges += 1;
                }
            }
            _ => {
                c.non_manifold_edges += 1;
                if f != b {
                    c.unbalanced_edges += 1;
                }
            }
        }
    }
    c.signed_volume = integrals(&mesh.verts, &mesh.tris).map_or(0.0, |i| i.volume);
    let closed = c.triangles > c.degenerate_tris
        && c.boundary_edges == 0
        && c.unbalanced_edges == 0
        && c.misoriented_edges == 0;
    let vol_eps = scale.powi(3) * 1e-12;
    c.watertight = closed && c.signed_volume.abs() > vol_eps;
    c.inward = c.watertight && c.signed_volume < 0.0;
    if c.watertight {
        let (shells, joined) = shells_of(mesh, &map, area_eps);
        c.shells = shells.len();
        c.overlapping_shells = overlapping_shells(mesh, &shells, &joined, scale, c.signed_volume);
    }
    c
}

/// Triangle index lists of the edge-connected components (degenerate triangles skipped),
/// and per component whether it contains a non-manifold edge (solids glued along an edge or
/// a face, or a duplicated surface: such a component may hold more than one solid).
fn shells_of(mesh: &TriMeshData, map: &[usize], area_eps: f64) -> (Vec<Vec<usize>>, Vec<bool>) {
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    let n = mesh.tris.len();
    let mut parent: Vec<usize> = (0..n).collect();
    let mut first: HashMap<(usize, usize), usize> = HashMap::new();
    let mut uses: HashMap<(usize, usize), usize> = HashMap::new();
    let mut live = vec![false; n];
    for (k, t) in mesh.tris.iter().enumerate() {
        let ids = [map[t[0] as usize], map[t[1] as usize], map[t[2] as usize]];
        let [a, b, cc] = [
            mesh.verts[t[0] as usize],
            mesh.verts[t[1] as usize],
            mesh.verts[t[2] as usize],
        ];
        if ids[0] == ids[1]
            || ids[1] == ids[2]
            || ids[0] == ids[2]
            || (b - a).cross(cc - a).length() * 0.5 <= area_eps
        {
            continue;
        }
        live[k] = true;
        for e in 0..3 {
            let (u, v) = (ids[e], ids[(e + 1) % 3]);
            let key = (u.min(v), u.max(v));
            *uses.entry(key).or_default() += 1;
            match first.get(&key) {
                Some(&o) => {
                    let (ra, rb) = (find(&mut parent, k), find(&mut parent, o));
                    if ra != rb {
                        parent[ra.max(rb)] = ra.min(rb);
                    }
                }
                None => {
                    first.insert(key, k);
                }
            }
        }
    }
    let mut groups: HashMap<usize, Vec<usize>> = HashMap::new();
    for k in (0..n).filter(|&k| live[k]) {
        let r = find(&mut parent, k);
        groups.entry(r).or_default().push(k);
    }
    let mut out: Vec<Vec<usize>> = groups.into_values().collect();
    out.sort_by_key(|g| g[0]);
    let joined = out
        .iter()
        .map(|g| {
            g.iter().any(|&k| {
                let t = mesh.tris[k];
                let ids = [map[t[0] as usize], map[t[1] as usize], map[t[2] as usize]];
                (0..3).any(|e| {
                    let (u, v) = (ids[e], ids[(e + 1) % 3]);
                    uses.get(&(u.min(v), u.max(v))).is_some_and(|&c| c > 2)
                })
            })
        })
        .collect();
    (out, joined)
}

/// Probe faces sampled per shell for the winding test.
const PROBE_FACES: usize = 24;
/// Cap on edge–triangle pairs examined per shell pair for the crossing test.
const CROSS_BUDGET: usize = 4_000_000;

/// Number of shell pairs that overlap or cross, plus glued shells (`joined`: containing a
/// non-manifold edge) whose own probes find overlapping material (see the module docs).
fn overlapping_shells(
    mesh: &TriMeshData,
    shells: &[Vec<usize>],
    joined: &[bool],
    scale: f64,
    total_volume: f64,
) -> usize {
    if shells.len() < 2 && !joined.iter().any(|&j| j) {
        return 0;
    }
    let tri = |k: usize| {
        let t = mesh.tris[k];
        [
            mesh.verts[t[0] as usize],
            mesh.verts[t[1] as usize],
            mesh.verts[t[2] as usize],
        ]
    };
    let boxes: Vec<(V3, V3)> = shells
        .iter()
        .map(|g| {
            g.iter().fold(
                (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
                |(lo, hi), &k| {
                    let [a, b, c] = tri(k);
                    (lo.min(a).min(b).min(c), hi.max(a).max(b).max(c))
                },
            )
        })
        .collect();
    let tol = scale * 1e-9;
    let sign = if total_volume < 0.0 { -1.0 } else { 1.0 };
    let all: Vec<usize> = shells.iter().flatten().copied().collect();
    // Whole-mesh winding number at `p`, oriented so that material is +1.
    let winding = |p: V3| {
        sign * all.iter().map(|&k| solid_angle(p, tri(k))).sum::<f64>()
            / (4.0 * std::f64::consts::PI)
    };
    let eps = scale * 1e-6;
    // Winding outside [0, 1] just inside or outside sampled faces of shell `s`.
    let probes_bad = |s: usize| {
        let g = &shells[s];
        let stride = g.len().div_ceil(PROBE_FACES).max(1);
        g.iter().step_by(stride).any(|&k| {
            let [a, b, c] = tri(k);
            let n = (b - a).cross(c - a).normalize_or_zero();
            let m = (a + b + c) / 3.0;
            [m + n * eps, m - n * eps]
                .iter()
                .any(|&q| !(-0.5..=1.5).contains(&winding(q)))
        })
    };
    // Solids glued into one edge-connected shell through non-manifold edges (a duplicated
    // surface, two boxes sharing an edge) are not separated above: probe them on their own.
    let mut count = (0..shells.len())
        .filter(|&s| joined[s] && probes_bad(s))
        .count();
    for i in 0..shells.len() {
        for j in (i + 1)..shells.len() {
            let (lo, hi) = (boxes[i].0.max(boxes[j].0), boxes[i].1.min(boxes[j].1));
            let ext = hi - lo;
            if ext.x <= tol || ext.y <= tol || ext.z <= tol {
                continue;
            }
            if probes_bad(i)
                || probes_bad(j)
                || shells_cross(&shells[i], &shells[j], &tri, (lo, hi), tol)
            {
                count += 1;
            }
        }
    }
    count
}

/// Signed solid angle of triangle `t` seen from `p` (Van Oosterom & Strackee).
fn solid_angle(p: V3, t: [V3; 3]) -> f64 {
    let (a, b, c) = (t[0] - p, t[1] - p, t[2] - p);
    let (la, lb, lc) = (a.length(), b.length(), c.length());
    let num = a.dot(b.cross(c));
    let den = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
    2.0 * num.atan2(den)
}

/// Does any edge of one shell properly cross a triangle of the other inside `region`?
fn shells_cross(
    s1: &[usize],
    s2: &[usize],
    tri: &dyn Fn(usize) -> [V3; 3],
    region: (V3, V3),
    tol: f64,
) -> bool {
    let inside = |lo: V3, hi: V3| {
        lo.x <= region.1.x + tol
            && hi.x >= region.0.x - tol
            && lo.y <= region.1.y + tol
            && hi.y >= region.0.y - tol
            && lo.z <= region.1.z + tol
            && hi.z >= region.0.z - tol
    };
    let near = |s: &[usize]| -> Vec<[V3; 3]> {
        s.iter()
            .map(|&k| tri(k))
            .filter(|t| inside(t[0].min(t[1]).min(t[2]), t[0].max(t[1]).max(t[2])))
            .collect()
    };
    let (t1, t2) = (near(s1), near(s2));
    if t1.len().saturating_mul(t2.len()).saturating_mul(3) > CROSS_BUDGET {
        return false;
    }
    let crosses = |edges_of: &[[V3; 3]], tris: &[[V3; 3]]| {
        edges_of.iter().any(|e| {
            (0..3).any(|k| {
                let (p, q) = (e[k], e[(k + 1) % 3]);
                tris.iter().any(|t| segment_crosses(p, q, t, tol))
            })
        })
    };
    crosses(&t1, &t2) || crosses(&t2, &t1)
}

/// Segment `pq` passes strictly through the interior of triangle `t` (endpoints strictly on
/// opposite sides of its plane, crossing point strictly inside): touching or coplanar
/// contact is not a crossing.
fn segment_crosses(p: V3, q: V3, t: &[V3; 3], tol: f64) -> bool {
    let n = (t[1] - t[0]).cross(t[2] - t[0]);
    let nl = n.length();
    if nl == 0.0 {
        return false;
    }
    let n = n / nl;
    let (dp, dq) = ((p - t[0]).dot(n), (q - t[0]).dot(n));
    if !((dp > tol && dq < -tol) || (dp < -tol && dq > tol)) {
        return false;
    }
    let x = p + (q - p) * (dp / (dp - dq));
    (0..3).all(|k| {
        let (a, b) = (t[k], t[(k + 1) % 3]);
        let e = b - a;
        e.cross(x - a).dot(n) > tol * e.length()
    })
}

/// Polyhedral integrals (Eberly's form of Mirtich's algorithm) over the triangles, for unit
/// density. Coordinates are shifted to the bounding-box centre first to limit cancellation.
/// Returns `None` for an empty mesh or out-of-range indices.
pub fn integrals(verts: &[V3], tris: &[[u32; 3]]) -> Option<Integrals> {
    let (lo, hi) = bbox(verts)?;
    if tris.is_empty()
        || tris
            .iter()
            .any(|t| t.iter().any(|&i| i as usize >= verts.len()))
    {
        return None;
    }
    let o = (lo + hi) * 0.5;
    // [1, x, y, z, x², y², z², xy, yz, zx]
    let mut s = [0.0f64; 10];
    let sub = |w0: f64, w1: f64, w2: f64| {
        let t0 = w0 + w1;
        let f1 = t0 + w2;
        let t1 = w0 * w0;
        let t2 = t1 + w1 * t0;
        let f2 = t2 + w2 * f1;
        let f3 = w0 * t1 + w1 * t2 + w2 * f2;
        let g0 = f2 + w0 * (f1 + w0);
        let g1 = f2 + w1 * (f1 + w1);
        let g2 = f2 + w2 * (f1 + w2);
        (f1, f2, f3, g0, g1, g2)
    };
    for t in tris {
        let p0 = verts[t[0] as usize] - o;
        let p1 = verts[t[1] as usize] - o;
        let p2 = verts[t[2] as usize] - o;
        let d = (p1 - p0).cross(p2 - p0);
        let (f1x, f2x, f3x, g0x, g1x, g2x) = sub(p0.x, p1.x, p2.x);
        let (_, f2y, f3y, g0y, g1y, g2y) = sub(p0.y, p1.y, p2.y);
        let (_, f2z, f3z, g0z, g1z, g2z) = sub(p0.z, p1.z, p2.z);
        s[0] += d.x * f1x;
        s[1] += d.x * f2x;
        s[2] += d.y * f2y;
        s[3] += d.z * f2z;
        s[4] += d.x * f3x;
        s[5] += d.y * f3y;
        s[6] += d.z * f3z;
        s[7] += d.x * (p0.y * g0x + p1.y * g1x + p2.y * g2x);
        s[8] += d.y * (p0.z * g0y + p1.z * g1y + p2.z * g2y);
        s[9] += d.z * (p0.x * g0z + p1.x * g1z + p2.x * g2z);
    }
    s[0] /= 6.0;
    for v in &mut s[1..4] {
        *v /= 24.0;
    }
    for v in &mut s[4..7] {
        *v /= 60.0;
    }
    for v in &mut s[7..10] {
        *v /= 120.0;
    }
    let vol = s[0];
    if vol == 0.0 {
        return Some(Integrals {
            volume: 0.0,
            com: o,
            inertia_unit: M3::ZERO,
        });
    }
    let c = V3::new(s[1], s[2], s[3]) / vol;
    // Second moments about the (shifted) origin, then parallel-axis to the COM.
    let ixx = s[5] + s[6] - vol * (c.y * c.y + c.z * c.z);
    let iyy = s[4] + s[6] - vol * (c.z * c.z + c.x * c.x);
    let izz = s[4] + s[5] - vol * (c.x * c.x + c.y * c.y);
    let ixy = -(s[7] - vol * c.x * c.y);
    let iyz = -(s[8] - vol * c.y * c.z);
    let ixz = -(s[9] - vol * c.z * c.x);
    let inertia = M3::from_cols(
        V3::new(ixx, ixy, ixz),
        V3::new(ixy, iyy, iyz),
        V3::new(ixz, iyz, izz),
    );
    Some(Integrals {
        volume: vol,
        com: c + o,
        inertia_unit: inertia,
    })
}

fn negate(i: Integrals) -> Integrals {
    Integrals {
        volume: -i.volume,
        com: i.com,
        inertia_unit: i.inertia_unit * -1.0,
    }
}

/// Exact integrals of the convex hull of `verts` (`None` when the hull is degenerate).
pub fn hull_integrals(verts: &[V3]) -> Option<(Integrals, Vec<V3>, Vec<[u32; 3]>)> {
    if verts.len() < 4 {
        return None;
    }
    let (hv, ht) = try_convex_hull(verts).ok()?;
    let i = integrals(&hv, &ht)?;
    let i = if i.volume < 0.0 { negate(i) } else { i };
    let (lo, hi) = bbox(&hv)?;
    if i.volume <= (hi - lo).length().powi(3) * 1e-12 {
        return None;
    }
    Some((i, hv, ht))
}

/// Solid-box integrals for the axis-aligned bounding box.
fn bbox_integrals(verts: &[V3]) -> Option<Integrals> {
    let (lo, hi) = bbox(verts)?;
    let s = hi - lo;
    let v = s.x * s.y * s.z;
    Some(Integrals {
        volume: v,
        com: (lo + hi) * 0.5,
        inertia_unit: M3::from_diagonal(V3::new(
            v * (s.y * s.y + s.z * s.z) / 12.0,
            v * (s.x * s.x + s.z * s.z) / 12.0,
            v * (s.x * s.x + s.y * s.y) / 12.0,
        )),
    })
}

fn props(i: &Integrals, density: f64, how: Provenance) -> MassProps {
    MassProps {
        mass: density * i.volume,
        volume: i.volume,
        com_local: i.com,
        inertia_local: i.inertia_unit * density,
        how,
    }
}

/// Mass properties at uniform `density` (kg/m³) with the fallback chain described in the
/// module docs. The mesh's own `watertight` flag is ignored; [`check_mesh`] decides.
pub fn mass_properties(mesh: &TriMeshData, density: f64) -> MassReport {
    let check = check_mesh(mesh);
    let mut notes = Vec::new();
    if check.watertight && check.overlapping_shells == 0 {
        if let Some(i) = integrals(&mesh.verts, &mesh.tris) {
            let i = if check.inward {
                notes.push("MESH_INWARD_WINDING".to_string());
                negate(i)
            } else {
                i
            };
            if check.non_manifold_edges > 0 {
                notes.push(format!(
                    "MESH_NON_MANIFOLD_BALANCED {} edges",
                    check.non_manifold_edges
                ));
            }
            return MassReport {
                props: props(&i, density, Provenance::Exact),
                check,
                notes,
            };
        }
    }
    let cause = if check.watertight {
        notes.push(format!(
            "MESH_SELF_OVERLAP {} overlaps among {} shells",
            check.overlapping_shells, check.shells
        ));
        "SELF_OVERLAP"
    } else {
        check.cause().unwrap_or("ZERO_VOLUME")
    };
    let (i, suffix) = if let Some((i, _, _)) = hull_integrals(&mesh.verts) {
        (i, "HULL")
    } else {
        match bbox_integrals(&mesh.verts) {
            Some(i) if i.volume > 0.0 => (i, "BBOX"),
            Some(i) => (i, "FLAT"),
            None => (
                Integrals {
                    volume: 0.0,
                    com: V3::ZERO,
                    inertia_unit: M3::ZERO,
                },
                "FLAT",
            ),
        }
    };
    let reason = format!("{cause}_{suffix}");
    notes.push(format!("MASS_EST {reason}"));
    MassReport {
        props: props(&i, density, Provenance::Estimated { reason }),
        check,
        notes,
    }
}

/// Rescales `p` to a declared total mass, keeping the shape-derived COM and the inertia
/// distribution (uniform density). A zero-volume shape gets a point mass at its COM and
/// `DECLARED_MASS_NO_VOLUME`.
pub fn with_declared_mass(p: &MassProps, mass: f64) -> MassProps {
    if p.volume > 0.0 && p.mass > 0.0 {
        let k = mass / p.mass;
        MassProps {
            mass,
            volume: p.volume,
            com_local: p.com_local,
            inertia_local: p.inertia_local * k,
            how: p.how.clone(),
        }
    } else {
        MassProps {
            mass,
            volume: p.volume,
            com_local: p.com_local,
            inertia_local: M3::ZERO,
            how: Provenance::Estimated {
                reason: "DECLARED_MASS_NO_VOLUME".into(),
            },
        }
    }
}

/// Principal moments (ascending) and the rotation whose columns are the principal axes
/// (right-handed).
pub fn principal_axes(inertia: M3) -> (V3, Quat) {
    let e = SymmetricEigen3::new(inertia);
    let mut cols = [
        (e.eigenvalues.x, e.eigenvectors.x_axis),
        (e.eigenvalues.y, e.eigenvectors.y_axis),
        (e.eigenvalues.z, e.eigenvectors.z_axis),
    ];
    cols.sort_by(|a, b| a.0.total_cmp(&b.0));
    let x = cols[0].1.normalize_or_zero();
    let y = cols[1].1.normalize_or_zero();
    let z = x.cross(y);
    if x.length() < 0.5 || y.length() < 0.5 || z.length() < 0.5 {
        return (V3::new(cols[0].0, cols[1].0, cols[2].0), Quat::IDENTITY);
    }
    let r = M3::from_cols(x, y, z.normalize());
    (
        V3::new(cols[0].0, cols[1].0, cols[2].0),
        Quat::from_mat3(&r).normalize(),
    )
}

/// Expresses an inertia tensor given in a body's local axes in world axes.
pub fn rotate_inertia(inertia_local: M3, rot: Quat) -> M3 {
    let r = M3::from_quat(rot);
    r * inertia_local * r.transpose()
}
