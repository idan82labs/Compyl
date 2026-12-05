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
//! [`Provenance::Exact`] is returned only when [`check_mesh`] finds the mesh watertight.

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
/// Self-intersection is not detected: overlapping closed shells are summed.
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
    c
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
    if check.watertight {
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
    let cause = check.cause().unwrap_or("ZERO_VOLUME");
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
