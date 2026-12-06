//! Geometric facts of one asset: frame normalisation, dimensions, solid volume and mass,
//! support surfaces, containers, grasp regions, collision proxy and LOD chain. Physics facts
//! (resting poses) are in [`super::rest`].

use std::collections::HashMap;

use rapier3d_f64::parry::query::{PointQuery, Ray, RayCast};
use rapier3d_f64::parry::shape::{ConvexPolyhedron, TriMesh};
use rapier3d_f64::parry::transformation::vhacd::{VHACDParameters, VHACD};

use super::priors::{self, prior};
use super::record::{
    arr, r, r3, CollisionRec, ContainerRec, DimsRec, Fact, FrameRec, GraspRec, MeshRec, SurfaceRec,
};
use super::source::{SourceMesh, UpAxis};
use super::voxel::{Grid, INTERIOR, SURFACE};
use crate::math::{Quat, M3, V3};
use crate::oracle::affordance::min_rect;
use crate::oracle::poly2::{self, P2};
use crate::types::TriMeshData;
use crate::world::mass::{check_mesh, hull_integrals, integrals, principal_axes};

/// Normalised geometry plus the derived grid, kept for later stages.
pub struct Geometry {
    pub verts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    pub tri_normals: Vec<V3>,
    pub mesh: TriMesh,
    pub grid: Grid,
    /// Solid volume, COM and unit-density inertia actually used.
    pub volume: f64,
    pub volume_err: f64,
    pub com: V3,
    pub inertia_unit: M3,
    pub exact: bool,
    pub surface_voxels: usize,
    pub interior_voxels: usize,
}

/// Rotates source coordinates into the engine frame (Z up, front −Y).
pub fn up_rotate(p: V3, up: UpAxis) -> V3 {
    match up {
        // glTF: +Y up, front +Z  →  engine: +Z up, front −Y.
        UpAxis::Y => V3::new(p.x, -p.z, p.y),
        UpAxis::Z => p,
    }
}

/// Normalises the source mesh: up axis, base centred at the origin, lowest point at z = 0.
/// Drops zero-area triangles. Returns the frame record.
pub fn normalise(src: &SourceMesh, up: UpAxis) -> Option<(Vec<V3>, Vec<[u32; 3]>, FrameRec)> {
    let v: Vec<V3> = src.verts.iter().map(|p| up_rotate(*p, up)).collect();
    let (lo, hi) = crate::world::aabb(&v)?;
    let off = V3::new(-(lo.x + hi.x) * 0.5, -(lo.y + hi.y) * 0.5, -lo.z);
    let verts: Vec<V3> = v.iter().map(|p| *p + off).collect();
    let tris: Vec<[u32; 3]> = src
        .tris
        .iter()
        .copied()
        .filter(|t| {
            let (a, b, c) = (
                verts[t[0] as usize],
                verts[t[1] as usize],
                verts[t[2] as usize],
            );
            (b - a).cross(c - a).length() > 1e-18
        })
        .collect();
    if tris.is_empty() {
        return None;
    }
    Some((
        verts,
        tris,
        FrameRec {
            up_from: match up {
                UpAxis::Y => "y".into(),
                UpAxis::Z => "z".into(),
            },
            offset: r3(arr(off), 6),
            front: match up {
                UpAxis::Y => "-y (glTF +Z front convention of the source; not verified)".into(),
                UpAxis::Z => "-y (source convention; not verified)".into(),
            },
            front_measured: None,
        },
    ))
}

/// Edge-connected components after welding coincident vertices.
pub fn components(verts: &[V3], tris: &[[u32; 3]]) -> usize {
    let Some((lo, hi)) = crate::world::aabb(verts) else {
        return 0;
    };
    let q = ((hi - lo).length() * 1e-7).max(1e-12);
    let mut ids: HashMap<(i64, i64, i64), usize> = HashMap::new();
    let map: Vec<usize> = verts
        .iter()
        .map(|v| {
            let k = (
                ((v.x - lo.x) / q).round() as i64,
                ((v.y - lo.y) / q).round() as i64,
                ((v.z - lo.z) / q).round() as i64,
            );
            let n = ids.len();
            *ids.entry(k).or_insert(n)
        })
        .collect();
    let mut parent: Vec<usize> = (0..ids.len()).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for t in tris {
        let a = find(&mut parent, map[t[0] as usize]);
        for &k in &t[1..] {
            let b = find(&mut parent, map[k as usize]);
            if a != b {
                parent[b] = a;
            }
        }
    }
    let used: std::collections::BTreeSet<usize> = tris
        .iter()
        .map(|t| find(&mut parent, map[t[0] as usize]))
        .collect();
    used.len()
}

/// Builds the normalised geometry and solid properties.
pub fn geometry(verts: Vec<V3>, tris: Vec<[u32; 3]>) -> Option<(Geometry, MeshRec)> {
    let mesh = TriMesh::new(verts.clone(), tris.clone()).ok()?;
    let tri_normals = tris
        .iter()
        .map(|t| {
            let (a, b, c) = (
                verts[t[0] as usize],
                verts[t[1] as usize],
                verts[t[2] as usize],
            );
            (b - a).cross(c - a).normalize_or_zero()
        })
        .collect();
    let data = TriMeshData {
        verts: verts.clone(),
        tris: tris.clone(),
        watertight: false,
    };
    let chk = check_mesh(&data);
    let mut grid = Grid::surface(&verts, &tris)?;
    grid.fill();
    let sp = grid.props();
    let exact_i = if chk.watertight && chk.overlapping_shells == 0 {
        integrals(&verts, &tris).filter(|i| i.volume.abs() > 0.0)
    } else {
        None
    };
    let (volume, volume_err, com, inertia_unit, exact) = match exact_i {
        Some(i) => {
            let s = if i.volume < 0.0 { -1.0 } else { 1.0 };
            (i.volume * s, 0.0, i.com, i.inertia_unit * s, true)
        }
        None => (sp.volume, sp.volume_err, sp.com, sp.inertia_unit, false),
    };
    let cause = if exact {
        None
    } else if chk.watertight {
        Some("SELF_OVERLAP".to_string())
    } else {
        chk.cause().map(str::to_string)
    };
    let mrec = MeshRec {
        verts: verts.len(),
        tris: tris.len(),
        watertight: chk.watertight,
        boundary_edges: chk.boundary_edges,
        non_manifold_edges: chk.non_manifold_edges,
        overlapping_shells: chk.overlapping_shells,
        cause,
        components: components(&verts, &tris),
    };
    Some((
        Geometry {
            verts,
            tris,
            tri_normals,
            mesh,
            grid,
            volume,
            volume_err,
            com,
            inertia_unit,
            exact,
            surface_voxels: sp.surface_voxels,
            interior_voxels: sp.interior_voxels,
        },
        mrec,
    ))
}

/// Exact dimensions: axis-aligned and upright minimum-area oriented box.
pub fn dims(g: &Geometry, source_dims: Option<[f64; 3]>) -> DimsRec {
    let (lo, hi) = crate::world::aabb(&g.verts).unwrap_or((V3::ZERO, V3::ZERO));
    let e = hi - lo;
    let pts: Vec<P2> = g.verts.iter().map(|v| P2::new(v.x, v.y)).collect();
    let hull = poly2::convex_hull(&pts);
    let (long, short, axis) = min_rect(&hull);
    let mut yaw = libm::atan2(axis.y, axis.x).to_degrees();
    if yaw < 0.0 {
        yaw += 180.0;
    }
    if yaw >= 180.0 {
        yaw -= 180.0;
    }
    let diff = source_dims.map(|s| {
        let mut a = [e.x, e.y, e.z];
        let mut b = s;
        a.sort_by(f64::total_cmp);
        b.sort_by(f64::total_cmp);
        r(
            (0..3).map(|i| (a[i] - b[i]).abs()).fold(0.0, f64::max) * 1000.0,
            2,
        )
    });
    DimsRec {
        aabb: r3(arr(e), 5),
        obb: r3([long, short, e.z], 5),
        obb_yaw_deg: r(yaw, 2),
        source_dims,
        source_dims_diff_mm: diff,
        parts: parts(&g.verts, &g.tris),
    }
}

/// Connected parts after welding coincident vertices (1 µm): AABB of each, largest extent
/// first, at most 8.
pub fn parts(verts: &[V3], tris: &[[u32; 3]]) -> Vec<[f64; 6]> {
    let key = |v: V3| {
        (
            (v.x * 1e6).round() as i64,
            (v.y * 1e6).round() as i64,
            (v.z * 1e6).round() as i64,
        )
    };
    let mut id: HashMap<(i64, i64, i64), usize> = HashMap::new();
    let w: Vec<usize> = verts
        .iter()
        .map(|v| {
            let n = id.len();
            *id.entry(key(*v)).or_insert(n)
        })
        .collect();
    let mut parent: Vec<usize> = (0..id.len()).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for t in tris {
        let a = find(&mut parent, w[t[0] as usize]);
        for k in [t[1], t[2]] {
            let b = find(&mut parent, w[k as usize]);
            if a != b {
                parent[b] = a;
            }
        }
    }
    let mut boxes: HashMap<usize, [f64; 6]> = HashMap::new();
    for t in tris {
        let root = find(&mut parent, w[t[0] as usize]);
        let bx = boxes.entry(root).or_insert([
            f64::MAX,
            f64::MAX,
            f64::MAX,
            f64::MIN,
            f64::MIN,
            f64::MIN,
        ]);
        for k in t {
            let v = verts[*k as usize];
            for (i, c) in [v.x, v.y, v.z].into_iter().enumerate() {
                bx[i] = bx[i].min(c);
                bx[i + 3] = bx[i + 3].max(c);
            }
        }
    }
    let mut out: Vec<[f64; 6]> = boxes.into_values().collect();
    let mx = |b: &[f64; 6]| (b[3] - b[0]).max(b[4] - b[1]).max(b[5] - b[2]);
    // Total order (largest first, then the box itself): identical legs must not tie.
    out.sort_by(|a, b| {
        mx(b).total_cmp(&mx(a)).then_with(|| {
            a.iter()
                .zip(b)
                .fold(std::cmp::Ordering::Equal, |o, (x, y)| {
                    o.then(x.total_cmp(y))
                })
        })
    });
    out.truncate(8);
    out.into_iter().map(|b| b.map(|x| r(x, 5))).collect()
}

/// Material hints from the asset's own name and tags, checked before the category prior:
/// (keyword, wall thickness m (0 = solid), density kg/m³, basis).
pub const DENSITY_HINTS: &[(&str, f64, f64, &str)] = &[
    (
        "cardboard",
        0.003,
        170.0,
        "corrugated board 3 mm, ~0.5 kg/m2",
    ),
    ("styrofoam", 0.0, 30.0, "expanded polystyrene"),
    ("cushion", 0.0, 40.0, "fibre/foam fill"),
    ("pillow", 0.0, 40.0, "fibre/foam fill"),
    ("balloon", 0.0, 5.0, "air-filled"),
];

/// Total triangle area, m².
pub fn surface_area(g: &Geometry) -> f64 {
    g.tris
        .iter()
        .map(|t| {
            let (a, b, c) = (
                g.verts[t[0] as usize],
                g.verts[t[1] as usize],
                g.verts[t[2] as usize],
            );
            0.5 * (b - a).cross(c - a).length()
        })
        .sum()
}

/// Most boundary loops a scan may have for its holes to be filled.
pub const MAX_HOLES: usize = 200;

/// An open shell closed by filling each boundary loop with a fan from its centroid: the
/// closed volume and the summed bound `(2/3)·A·r` (`r = √(A/π)`) per hole — a hemispherical
/// bulge or dent over each filled disc. `None` when the loops do not close it into one
/// watertight, non-overlapping solid (open sheets, non-manifold borders).
pub fn hole_filled_volume(verts: &[V3], tris: &[[u32; 3]]) -> Option<(f64, f64, usize)> {
    use std::collections::HashMap;
    // Weld coincident vertices.
    let key = |v: V3| {
        (
            (v.x * 1e6).round() as i64,
            (v.y * 1e6).round() as i64,
            (v.z * 1e6).round() as i64,
        )
    };
    let mut id: HashMap<(i64, i64, i64), u32> = HashMap::new();
    let mut vs: Vec<V3> = Vec::new();
    let remap: Vec<u32> = verts
        .iter()
        .map(|v| {
            *id.entry(key(*v)).or_insert_with(|| {
                vs.push(*v);
                (vs.len() - 1) as u32
            })
        })
        .collect();
    let mut ts: Vec<[u32; 3]> = tris
        .iter()
        .map(|t| {
            [
                remap[t[0] as usize],
                remap[t[1] as usize],
                remap[t[2] as usize],
            ]
        })
        .filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2])
        .collect();
    // Directed edges; a boundary edge has no reverse twin.
    let mut count: HashMap<(u32, u32), usize> = HashMap::new();
    for t in &ts {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            *count.entry((a, b)).or_insert(0) += 1;
        }
    }
    let mut next: HashMap<u32, u32> = HashMap::new();
    for (&(a, b), &c) in &count {
        if c != 1 {
            return None;
        }
        if !count.contains_key(&(b, a)) {
            // Fill runs opposite to the boundary edge: b -> a.
            if next.insert(b, a).is_some() {
                return None; // a vertex on two boundary loops: not a simple hole
            }
        }
    }
    if next.is_empty() || next.len() > 20_000 {
        return None;
    }
    // Many separate holes are not a scan missing its underside but a kit of open sheets
    // (foliage, fabric); filling them would not give the object's volume.
    let mut loop_starts = 0usize;
    {
        let mut seen: std::collections::HashSet<u32> = std::collections::HashSet::new();
        for &s0 in next.keys() {
            if seen.insert(s0) {
                loop_starts += 1;
                let mut cur = next[&s0];
                while cur != s0 && seen.insert(cur) {
                    cur = *next.get(&cur)?;
                }
            }
            if loop_starts > MAX_HOLES {
                return None;
            }
        }
    }
    let mut seen: std::collections::HashSet<u32> = std::collections::HashSet::new();
    let mut starts: Vec<u32> = next.keys().copied().collect();
    starts.sort_unstable();
    let mut bound = 0.0;
    let mut loops = 0usize;
    for s0 in starts {
        if seen.contains(&s0) {
            continue;
        }
        let mut lp = vec![s0];
        seen.insert(s0);
        let mut cur = *next.get(&s0)?;
        while cur != s0 {
            if !seen.insert(cur) {
                return None;
            }
            lp.push(cur);
            cur = *next.get(&cur)?;
        }
        if lp.len() < 3 {
            return None;
        }
        let c = lp.iter().fold(V3::ZERO, |a, &k| a + vs[k as usize]) / lp.len() as f64;
        vs.push(c);
        let ci = (vs.len() - 1) as u32;
        let mut a_loop = 0.0;
        for k in 0..lp.len() {
            let (a, b) = (lp[k], lp[(k + 1) % lp.len()]);
            ts.push([a, b, ci]);
            a_loop += 0.5 * (vs[a as usize] - c).cross(vs[b as usize] - c).length();
        }
        let r_loop = (a_loop / std::f64::consts::PI).sqrt();
        bound += 2.0 / 3.0 * a_loop * r_loop;
        loops += 1;
    }
    let data = TriMeshData {
        verts: vs.clone(),
        tris: ts.clone(),
        watertight: false,
    };
    let chk = check_mesh(&data);
    if !chk.watertight || chk.overlapping_shells > 0 {
        return None;
    }
    let i = integrals(&vs, &ts)?;
    let v = i.volume.abs();
    (v > 0.0).then_some((v, bound, loops))
}

/// Volume, mass and principal inertia, plus the scale from unit-density inertia to the
/// asset's. Mass = ρ · min(V_solid, A/2 · t) (see [`super::priors`]). Open shells without
/// a liquid basin are closed by filling their holes ([`hole_filled_volume`]) or, when that
/// fails, reported as `unknown` with the interval from the shell-only voxel volume to the
/// convex hull.
pub fn mass_facts(
    g: &Geometry,
    category: &str,
    words: &[String],
    _collision: &CollisionRec,
    has_basin: bool,
) -> (Fact, Fact, [f64; 3], f64) {
    let shell_like = !g.exact && g.interior_voxels < g.surface_voxels && !has_basin;
    let hull_vol = hull_integrals(&g.verts).map_or(0.0, |h| h.0.volume.abs());
    let (value, err, how, method) = if g.exact {
        (
            g.volume,
            0.0,
            "exact".to_string(),
            "polyhedral integrals of the closed mesh".to_string(),
        )
    } else if shell_like {
        // Open scan: close its holes when they are simple loops (volume ± a bulge bound per
        // hole); otherwise the volume is unknown and the interval runs from the shell-only
        // voxel volume to the convex hull (the object cannot be larger than its hull).
        match hole_filled_volume(&g.verts, &g.tris) {
            Some((v, b, loops)) => (
                v,
                b,
                "estimated:HOLES_FILLED".to_string(),
                format!(
                    "open shell closed by fan-filling {loops} boundary loop(s); bound = sum of \
                     (2/3)·A·r per hole (a hemispherical bulge or dent over each fill)"
                ),
            ),
            None => {
                let (lo, hi) = (g.volume.min(hull_vol), hull_vol.max(g.volume));
                (
                    0.5 * (lo + hi),
                    0.5 * (hi - lo),
                    "unknown:OPEN_SHELL".to_string(),
                    format!(
                        "open shell that does not close: interval from the shell-only voxel \
                         volume {lo:.4} m3 to the convex hull {hi:.4} m3; value = its middle"
                    ),
                )
            }
        }
    } else {
        (
            g.volume,
            g.volume_err,
            "estimated:VOXEL_SOLID".to_string(),
            format!(
                "voxel solid proxy, h={:.1} mm, closing r=2, surface voxels at half weight",
                g.grid.h * 1000.0
            ),
        )
    };
    let vol = Fact {
        value: r(value, 9),
        err: r(err, 9),
        how,
        method,
    };
    let hint = DENSITY_HINTS
        .iter()
        .find(|(k, _, _, _)| words.iter().any(|w| w.contains(k)));
    let (wall, rho, basis, src) = match hint {
        Some((k, t, d, b)) => (*t, *d, *b, format!("DENSITY_HINT {k}")),
        None => {
            let (t, d, b) = prior(category)
                .map_or((0.0, 500.0, "no prior: generic 500 kg/m3"), |p| {
                    (p.wall, p.density, p.density_basis)
                });
            (t, d, b, format!("DENSITY_PRIOR {category}"))
        }
    };
    let area = surface_area(g);
    let shell = 0.5 * area * wall;
    let capped = wall > 0.0 && shell < value;
    let v_mass = if capped { shell } else { value };
    let m = v_mass * rho;
    let mass = Fact {
        value: r(m, 4),
        err: r(if capped { 0.0 } else { err * rho }, 4),
        how: format!("estimated:{src}"),
        method: if capped {
            format!(
                "shell cap: area {area:.3} m2 / 2 x wall {wall} m x {rho} kg/m3 ({basis}); \
                 true mass unknown"
            )
        } else {
            format!("volume x {rho} kg/m3 ({basis}); true mass unknown")
        },
    };
    let scale_i = if g.volume > 0.0 { m / g.volume } else { 0.0 };
    let (moments, _) = principal_axes(g.inertia_unit * scale_i);
    let mut i = [moments.x, moments.y, moments.z];
    i.sort_by(f64::total_cmp);
    (vol, mass, r3(i, 6), scale_i)
}

struct Hit {
    z: f64,
    up: bool,
    headroom: Option<f64>,
}

fn vertical_hits(g: &Geometry, x: f64, y: f64, top: f64, bottom: f64, cos_tilt: f64) -> Vec<Hit> {
    let n = g.tris.len();
    let mut out: Vec<Hit> = Vec::new();
    let mut z = top;
    let mut prev: Option<f64> = None;
    for _ in 0..64 {
        let ray = Ray::new(V3::new(x, y, z), V3::new(0.0, 0.0, -1.0));
        let Some(hit) = g
            .mesh
            .cast_local_ray_and_get_normal(&ray, z - bottom, false)
        else {
            break;
        };
        let hz = z - hit.time_of_impact;
        let tri = hit.subshape as usize % n.max(1);
        let nz = g.tri_normals.get(tri).map_or(0.0, |nn| nn.z);
        let headroom = prev.map(|p| p - hz);
        out.push(Hit {
            z: hz,
            up: nz >= cos_tilt && headroom.is_none_or(|h| h > 0.003),
            headroom,
        });
        prev = Some(hz);
        z = hz - 1e-5;
        if z <= bottom {
            break;
        }
    }
    out
}

/// Least share of its convex outline a support patch must fill.
pub const MIN_FILL: f64 = 0.5;

/// Support surfaces: upward patches found by vertical ray stacks on a grid (every layer, so
/// shelves under shelves are found), merged by 4-neighbour continuity within 6 mm.
pub fn surfaces(g: &Geometry, category: &str, containers: &[ContainerRec]) -> Vec<SurfaceRec> {
    let (lo, hi) = crate::world::aabb(&g.verts).unwrap_or((V3::ZERO, V3::ZERO));
    let ext = hi - lo;
    let c = (ext.x.max(ext.y) / 96.0).clamp(0.002, 0.02);
    let (nx, ny) = (
        ((ext.x / c).ceil() as usize).max(1),
        ((ext.y / c).ceil() as usize).max(1),
    );
    let cos_tilt = 15f64.to_radians().cos();
    // nodes: (cell, z, headroom)
    let mut nodes: Vec<(usize, usize, f64, Option<f64>)> = Vec::new();
    let mut by_cell: Vec<Vec<usize>> = vec![Vec::new(); nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let x = lo.x + (i as f64 + 0.5) * c;
            let y = lo.y + (j as f64 + 0.5) * c;
            for h in vertical_hits(g, x, y, hi.z + 0.01, lo.z - 0.01, cos_tilt) {
                if h.up {
                    by_cell[j * nx + i].push(nodes.len());
                    nodes.push((i, j, h.z, h.headroom));
                }
            }
        }
    }
    let mut parent: Vec<usize> = (0..nodes.len()).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for (k, &(i, j, z, _)) in nodes.iter().enumerate() {
        for (di, dj) in [(1usize, 0usize), (0, 1)] {
            let (ii, jj) = (i + di, j + dj);
            if ii >= nx || jj >= ny {
                continue;
            }
            for &m in &by_cell[jj * nx + ii] {
                if (nodes[m].2 - z).abs() <= 0.006 {
                    let (a, b) = (find(&mut parent, k), find(&mut parent, m));
                    if a != b {
                        parent[a.max(b)] = a.min(b);
                    }
                }
            }
        }
    }
    let mut groups: std::collections::BTreeMap<usize, Vec<usize>> = Default::default();
    for k in 0..nodes.len() {
        let r0 = find(&mut parent, k);
        groups.entry(r0).or_default().push(k);
    }
    // Ignore slivers: at least 6 cells, 4x4 cm, and 2 % of the footprint.
    let min_area = (6.0 * c * c).max(0.0016).max(0.02 * ext.x * ext.y);
    let mut out: Vec<SurfaceRec> = Vec::new();
    for members in groups.values() {
        let area = members.len() as f64 * c * c;
        if area < min_area {
            continue;
        }
        let mut zs: Vec<f64> = members.iter().map(|&k| nodes[k].2).collect();
        zs.sort_by(f64::total_cmp);
        let zmed = zs[zs.len() / 2];
        let rms = (zs.iter().map(|z| (z - zmed).powi(2)).sum::<f64>() / zs.len() as f64).sqrt();
        // Upholstered seats are domed: 2.5 cm RMS on seating, 1 cm elsewhere.
        let max_rms = if matches!(category, "chair" | "sofa" | "bench" | "stool" | "ottoman") {
            0.025
        } else {
            0.01
        };
        if rms > max_rms {
            continue;
        }
        // Outline through the cell centres: up to half a cell inside the true edge, so an
        // item placed within it never reaches into a wall or panel bounding the surface.
        let pts: Vec<P2> = members
            .iter()
            .map(|&k| {
                let (i, j) = (nodes[k].0 as f64, nodes[k].1 as f64);
                P2::new(lo.x + (i + 0.5) * c, lo.y + (j + 0.5) * c)
            })
            .collect();
        let hull = poly2::convex_hull(&pts);
        let (long, short, axis) = min_rect(&hull);
        if short < 0.03 {
            continue;
        }
        let perp = P2::new(-axis.y, axis.x);
        let (mut a0, mut a1, mut b0, mut b1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
        for p in &hull {
            a0 = a0.min(p.dot(axis));
            a1 = a1.max(p.dot(axis));
            b0 = b0.min(p.dot(perp));
            b1 = b1.max(p.dot(perp));
        }
        let cen = axis * (0.5 * (a0 + a1)) + perp * (0.5 * (b0 + b1));
        let mut heads: Vec<f64> = members.iter().filter_map(|&k| nodes[k].3).collect();
        heads.sort_by(f64::total_cmp);
        let headroom = if heads.len() * 2 > members.len() {
            Some(heads[heads.len() / 10])
        } else {
            None
        };
        // Nothing useful fits under 3 cm of headroom (gaps under seats, plinth recesses).
        if headroom.is_some_and(|h| h < 0.03) {
            continue;
        }
        // Enclosed compartments (shelves behind doors): the air just above the patch is
        // sealed inside the solid, so nothing can be put there from outside.
        if let Some(h) = headroom {
            let gp = &g.grid;
            let probe = V3::new(cen.x, cen.y, zmed + (0.5 * h).min(2.0 * gp.h));
            let q = (probe - gp.lo) / gp.h;
            if q.x >= 0.0 && q.y >= 0.0 && q.z >= 0.0 {
                let (x, y, z) = (q.x as usize, q.y as usize, q.z as usize);
                if x < gp.n[0] && y < gp.n[1] && z < gp.n[2] && gp.cell[gp.idx(x, y, z)] == INTERIOR
                {
                    continue;
                }
            }
        }
        // A ring, rim or frame of bars: its convex outline covers empty space (a cake pan's
        // rim read as an "inside" 4 cm above the pan's floor), so placing on the outline
        // would float. Kept only when the patch fills at least half its outline.
        let hull_area = crate::oracle::poly2::area(&hull).abs();
        if hull_area > 0.0 && area < MIN_FILL * hull_area {
            continue;
        }
        let step = hull.len().div_ceil(16).max(1);
        let mut yaw = libm::atan2(axis.y, axis.x).to_degrees();
        if yaw < 0.0 {
            yaw += 180.0;
        }
        if yaw >= 180.0 {
            yaw -= 180.0;
        }
        out.push(SurfaceRec {
            name: String::new(),
            height: r(zmed, 4),
            area: r(area, 5),
            size: [r(long, 4), r(short, 4)],
            center: [r(cen.x, 4), r(cen.y, 4)],
            yaw_deg: r(yaw, 2),
            outline: hull
                .iter()
                .step_by(step)
                .map(|p| [r(p.x, 4), r(p.y, 4)])
                .collect(),
            headroom: headroom.map(|h| r(h, 4)),
            flat_rms: r(rms, 5),
            load: String::new(),
            how: format!("exact:RAY_GRID c={:.1}mm", c * 1000.0),
        });
    }
    name_surfaces(&mut out, category, containers);
    let load = prior(category).map_or("unknown", |p| p.load);
    for x in &mut out {
        x.load = if x.name == "seat" || x.name.starts_with("top") || x.name.starts_with("shelf") {
            load.to_string()
        } else if x.name.starts_with("inside") {
            "contents only".into()
        } else {
            "not rated".into()
        };
    }
    out
}

fn name_surfaces(s: &mut [SurfaceRec], category: &str, containers: &[ContainerRec]) {
    let seating = matches!(category, "chair" | "sofa" | "stool" | "bench" | "ottoman");
    // Inside a container: centre within an opening, near its floor.
    for x in s.iter_mut() {
        if containers.iter().any(|b| {
            (x.center[0] - b.center[0]).abs() <= b.opening[0] * 0.5
                && (x.center[1] - b.center[1]).abs() <= b.opening[1] * 0.5
                && x.height < b.rim_height
        }) {
            x.name = "inside".into();
        }
    }
    if seating {
        // Seat heights: 0.25-0.65 m; counter and bar stools to 0.90 m (bar seats 0.75-0.85 m,
        // Neufert), whose round seats can be under 0.04 m² once domed edges are dropped.
        let (hi, min_area) = if category == "stool" {
            (0.90, 0.025)
        } else {
            (0.65, 0.04)
        };
        if let Some(i) = (0..s.len())
            .filter(|&i| {
                s[i].name.is_empty() && (0.25..=hi).contains(&s[i].height) && s[i].area >= min_area
            })
            .max_by(|&a, &b| s[a].area.total_cmp(&s[b].area).then(b.cmp(&a)))
        {
            s[i].name = "seat".into();
        }
    }
    if let Some(i) = (0..s.len())
        .filter(|&i| s[i].name.is_empty() && s[i].headroom.is_none())
        .max_by(|&a, &b| {
            (s[a].area * (1.0 + s[a].height))
                .total_cmp(&(s[b].area * (1.0 + s[b].height)))
                .then(b.cmp(&a))
        })
    {
        s[i].name = "top".into();
    }
    let mut shelves: Vec<usize> = (0..s.len())
        .filter(|&i| s[i].name.is_empty() && s[i].headroom.is_some())
        .collect();
    shelves.sort_by(|&a, &b| s[a].height.total_cmp(&s[b].height).then(a.cmp(&b)));
    for (k, &i) in shelves.iter().enumerate() {
        s[i].name = format!("shelf_{}", k + 1);
    }
    let mut rest: Vec<usize> = (0..s.len()).filter(|&i| s[i].name.is_empty()).collect();
    rest.sort_by(|&a, &b| s[b].height.total_cmp(&s[a].height).then(a.cmp(&b)));
    for (k, &i) in rest.iter().enumerate() {
        s[i].name = format!("surf_{}", k + 1);
    }
    let mut seen: HashMap<String, usize> = HashMap::new();
    for x in s.iter_mut() {
        let n = seen.entry(x.name.clone()).or_insert(0);
        *n += 1;
        if *n > 1 {
            x.name = format!("{}_{}", x.name, n);
        }
    }
    s.sort_by(|a, b| b.height.total_cmp(&a.height).then(a.name.cmp(&b.name)));
}

/// Containers: liquid-holding basins of the voxel solid.
pub fn containers(g: &Geometry) -> Vec<ContainerRec> {
    let (lo, hi) = crate::world::aabb(&g.verts).unwrap_or((V3::ZERO, V3::ZERO));
    let e = hi - lo;
    let min_vol = (e.x * e.y * e.z * 0.01).max(5e-6);
    let min_depth = (2.0 * g.grid.h).max(0.01);
    g.grid
        .basins(min_depth, min_vol)
        .into_iter()
        .take(4)
        .enumerate()
        .map(|(k, b)| ContainerRec {
            name: if k == 0 {
                "inside".into()
            } else {
                format!("inside_{}", k + 1)
            },
            capacity_l: r(b.capacity * 1000.0, 4),
            err_l: r(b.opening_area * g.grid.h * 1000.0, 4),
            rim_height: r(b.rim, 4),
            floor_height: r(b.floor, 4),
            opening: [
                r(b.opening[2] - b.opening[0], 4),
                r(b.opening[3] - b.opening[1], 4),
            ],
            opening_area: r(b.opening_area, 5),
            center: [
                r(0.5 * (b.opening[0] + b.opening[2]), 4),
                r(0.5 * (b.opening[1] + b.opening[3]), 4),
            ],
            how: format!("estimated:VOXEL_FILL h={:.1}mm", g.grid.h * 1000.0),
        })
        .collect()
}

/// Tunnels (through-loops) of the voxel solid: components − Euler characteristic, the
/// solid's cavities having been filled. Counted on the cubical complex of solid voxels.
pub fn tunnels(grid: &Grid) -> i64 {
    use std::collections::HashSet;
    let solid = |c: u8| c == SURFACE || c == INTERIOR;
    let n = grid.n;
    let (mut vs, mut es, mut fs) = (HashSet::new(), HashSet::new(), HashSet::new());
    let mut cubes = 0i64;
    // Doubled lattice coordinates: cube (x,y,z) has centre (2x+1, 2y+1, 2z+1).
    for (k, &c) in grid.cell.iter().enumerate() {
        if !solid(c) {
            continue;
        }
        cubes += 1;
        let [x, y, z] = grid.coords(k);
        let (cx, cy, cz) = (2 * x as i64 + 1, 2 * y as i64 + 1, 2 * z as i64 + 1);
        for dx in -1..=1i64 {
            for dy in -1..=1i64 {
                for dz in -1..=1i64 {
                    let odd = (dx != 0) as u8 + (dy != 0) as u8 + (dz != 0) as u8;
                    let key = (cx + dx, cy + dy, cz + dz);
                    match odd {
                        3 => {
                            vs.insert(key);
                        }
                        2 => {
                            es.insert(key);
                        }
                        1 => {
                            fs.insert(key);
                        }
                        _ => {}
                    }
                }
            }
        }
    }
    let chi = vs.len() as i64 - es.len() as i64 + fs.len() as i64 - cubes;
    // Components of the closed-cube complex: cubes sharing a face, edge or corner (26).
    let mut seen = vec![false; grid.cell.len()];
    let mut comps = 0i64;
    for s in 0..grid.cell.len() {
        if seen[s] || !solid(grid.cell[s]) {
            continue;
        }
        comps += 1;
        let mut st = vec![s];
        seen[s] = true;
        while let Some(k) = st.pop() {
            let [x, y, z] = grid.coords(k);
            for (dx, dy, dz) in (-1i64..=1)
                .flat_map(|a| (-1i64..=1).flat_map(move |b| (-1i64..=1).map(move |c| (a, b, c))))
                .filter(|d| *d != (0, 0, 0))
            {
                let (a, b, c) = (x as i64 + dx, y as i64 + dy, z as i64 + dz);
                if a < 0
                    || b < 0
                    || c < 0
                    || a >= n[0] as i64
                    || b >= n[1] as i64
                    || c >= n[2] as i64
                {
                    continue;
                }
                let m = grid.idx(a as usize, b as usize, c as usize);
                if !seen[m] && solid(grid.cell[m]) {
                    seen[m] = true;
                    st.push(m);
                }
            }
        }
    }
    // Enclosed air was filled, so the complex has no cavities: β1 = β0 − χ.
    (comps - chi).max(0)
}

/// Maximum power-grasp span used for `whole` grasps, metres (Garrett 1971, "The adult
/// human hand", Human Factors 13(2): grip breadth; 5th-percentile female ≈ 8.5 cm).
pub const GRASP_SPAN: f64 = 0.085;

/// Grasp regions.
pub fn grasp(g: &Geometry, d: &DimsRec, category: &str, mass: f64) -> Vec<GraspRec> {
    let mut out = Vec::new();
    let portable = d.aabb.iter().fold(0.0f64, |a, &b| a.max(b)) <= 0.8 && mass <= 15.0;
    if !portable {
        return out;
    }
    let yaw = d.obb_yaw_deg.to_radians();
    let long_axis = V3::new(yaw.cos(), yaw.sin(), 0.0);
    let short_axis = V3::new(-yaw.sin(), yaw.cos(), 0.0);
    let (short, height) = (d.obb[1], d.obb[2]);
    let com = g.com;
    if short <= GRASP_SPAN {
        out.push(GraspRec {
            kind: "whole".into(),
            width: r(short, 4),
            axis: r3(arr(short_axis), 4),
            at: r3(arr(com), 4),
            how: "exact:OBB_SPAN".into(),
        });
    } else if height <= GRASP_SPAN {
        out.push(GraspRec {
            kind: "whole".into(),
            width: r(height, 4),
            axis: [0.0, 0.0, 1.0],
            at: r3(arr(com), 4),
            how: "exact:OBB_SPAN".into(),
        });
    } else if d.obb[0] <= GRASP_SPAN {
        out.push(GraspRec {
            kind: "whole".into(),
            width: r(d.obb[0], 4),
            axis: r3(arr(long_axis), 4),
            at: r3(arr(com), 4),
            how: "exact:OBB_SPAN".into(),
        });
    }
    let t = tunnels(&g.grid);
    // Furniture frames (legs, stretchers, open sides) make tunnels that are not handles.
    let frame = matches!(
        category,
        "chair"
            | "sofa"
            | "bench"
            | "stool"
            | "ottoman"
            | "side_table"
            | "coffee_table"
            | "dining_table"
            | "desk"
            | "cabinet"
            | "shelving"
            | "bed"
            | "rack"
            | "cart"
            | "ladder"
    );
    if t > 0 && !frame {
        out.push(GraspRec {
            kind: format!("loop x{t}"),
            width: 0.0,
            axis: [0.0, 0.0, 0.0],
            at: r3(arr(com), 4),
            how: format!(
                "estimated:VOXEL_TOPOLOGY h={:.1}mm (location not resolved)",
                g.grid.h * 1000.0
            ),
        });
    }
    out
}

fn hull_volume(points: &[V3]) -> f64 {
    hull_integrals(points).map_or(0.0, |h| h.0.volume.abs())
}

/// Collision proxy: the convex hull when it inflates the solid by ≤ 15 %, else a VHACD
/// decomposition (resolution 64, ≤ 32 parts). Errors are measured, not assumed.
pub fn collision(g: &Geometry) -> CollisionRec {
    let hull = hull_integrals(&g.verts);
    let hv = hull.as_ref().map_or(0.0, |h| h.0.volume.abs());
    let (kind, parts, method): (&str, Vec<Vec<V3>>, String) = if hv > 0.0 && hv <= 1.15 * g.volume {
        let pts = hull.map(|h| h.1).unwrap_or_default();
        ("hull", vec![pts], "convex hull (inflation <= 15 %)".into())
    } else {
        let params = VHACDParameters {
            resolution: 64,
            max_convex_hulls: 32,
            ..VHACDParameters::default()
        };
        let (v, t) = (g.verts.clone(), g.tris.clone());
        let parts = std::panic::catch_unwind(move || {
            VHACD::decompose(&params, &v, &t, false).compute_convex_hulls(4)
        })
        .ok()
        .map(|p| {
            p.into_iter()
                .map(|(pts, _)| pts)
                .filter(|p| p.len() >= 4 && hull_volume(p) > 0.0)
                .collect::<Vec<_>>()
        })
        .unwrap_or_default();
        if parts.is_empty() {
            let pts = hull.map(|h| h.1).unwrap_or_default();
            (
                "hull",
                vec![pts],
                "convex hull (decomposition failed)".into(),
            )
        } else {
            (
                "decomposition",
                parts,
                "VHACD (parry), resolution 64, <= 32 parts".into(),
            )
        }
    };
    // Errors.
    let mut out_err = 0.0f64;
    let mut polys = Vec::new();
    let mut pv = 0.0;
    for p in &parts {
        pv += hull_volume(p);
        for q in p {
            let d = (g.mesh.project_local_point(*q, false).point - *q).length();
            out_err = out_err.max(d);
        }
        if let Some(cp) = ConvexPolyhedron::from_convex_hull(p) {
            polys.push(cp);
        }
    }
    let step = (g.verts.len() / 3000).max(1);
    let mut in_err = 0.0f64;
    for v in g.verts.iter().step_by(step) {
        let d = polys
            .iter()
            .map(|cp| {
                let pr = cp.project_local_point(*v, true);
                if pr.is_inside {
                    0.0
                } else {
                    (pr.point - *v).length()
                }
            })
            .fold(f64::MAX, f64::min);
        if d.is_finite() {
            in_err = in_err.max(d);
        }
    }
    CollisionRec {
        kind: kind.into(),
        parts: parts
            .iter()
            .map(|p| p.iter().map(|q| r3(arr(*q), 4)).collect())
            .collect(),
        out_err: r(out_err, 5),
        in_err: r(in_err, 5),
        volume_ratio: r(if g.volume > 0.0 { pv / g.volume } else { 0.0 }, 4),
        method,
    }
}

/// Size verdict from independent evidence (never changes the asset): see [`super::scale`].
pub fn scale(
    category: &str,
    name: &str,
    tags: &[String],
    d: &DimsRec,
    listing: Option<[Option<f64>; 3]>,
    surfaces: &[SurfaceRec],
) -> priors::ScaleVerdict {
    let h = |n: &str| {
        surfaces
            .iter()
            .filter(|s| s.name == n)
            .map(|s| s.height)
            .fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| a.max(b))))
    };
    super::scale::judge(&super::scale::Inputs {
        category,
        name,
        tags,
        aabb: d.aabb,
        parts: &d.parts,
        listing,
        seat: h("seat"),
        top: h("top"),
        shelf_pitch: {
            let mut z: Vec<f64> = surfaces
                .iter()
                .filter(|s| s.name.starts_with("shelf"))
                .map(|s| s.height)
                .collect();
            z.sort_by(f64::total_cmp);
            // Levels at least 5 cm apart; three levels give two gaps.
            z.dedup_by(|a, b| (*a - *b).abs() < 0.05);
            let mut g: Vec<f64> = z.windows(2).map(|w| w[1] - w[0]).collect();
            g.sort_by(f64::total_cmp);
            (g.len() >= 2).then(|| g[g.len() / 2])
        },
    })
}

/// Unit rotation taking `a` onto `b` (both unit).
pub fn rot_between(a: V3, b: V3) -> Quat {
    Quat::from_rotation_arc(a.normalize(), b.normalize())
}
