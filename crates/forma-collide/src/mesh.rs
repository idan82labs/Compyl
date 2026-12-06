//! Mesh files and convex hulls.
//!
//! The reference collides a mesh geom with the convex hull of the mesh's vertices (scaled by
//! the asset's `scale`), so that is what this module builds: [`read_vertices`] reads OBJ, STL
//! (binary or ASCII) and MuJoCo's binary MSH and fails loudly on anything malformed;
//! [`ConvexHull::new`] computes the hull with a deterministic quickhull and merges coplanar
//! triangles into polygons (used by the multi-point manifolds).

use crate::math::{add, cross, dot, norm, scl, sub, M3, V3};
use crate::CollideError;
use std::path::Path;

/// Read the vertices of a mesh file; the format is chosen by extension (`.obj`, `.stl`,
/// `.msh`, case-insensitive). Only vertices referenced by at least one face are kept when the
/// file has faces (OBJ, MSH); STL vertices are deduplicated exactly.
pub fn read_vertices(path: &Path) -> Result<Vec<V3>, CollideError> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .map(|e| e.to_ascii_lowercase())
        .unwrap_or_default();
    let bytes =
        std::fs::read(path).map_err(|e| CollideError::Io(format!("{}: {e}", path.display())))?;
    let v = match ext.as_str() {
        "obj" => read_obj(&bytes),
        "stl" => read_stl(&bytes),
        "msh" => read_msh(&bytes),
        other => Err(format!(
            "unsupported mesh format '.{other}' (OBJ, STL, MSH only)"
        )),
    }
    .map_err(|e| CollideError::Mesh(format!("{}: {e}", path.display())))?;
    if v.is_empty() {
        return Err(CollideError::Mesh(format!(
            "{}: no vertices",
            path.display()
        )));
    }
    if v.iter().any(|p| p.iter().any(|x| !x.is_finite())) {
        return Err(CollideError::Mesh(format!(
            "{}: non-finite vertex",
            path.display()
        )));
    }
    Ok(v)
}

fn parse_f(tok: Option<&str>, line: usize) -> Result<f64, String> {
    tok.ok_or_else(|| format!("line {line}: missing coordinate"))?
        .parse::<f64>()
        .map_err(|e| format!("line {line}: {e}"))
}

/// Wavefront OBJ: `v x y z [w]` and `f` records (vertex references may be `i`, `i/t`, `i//n`,
/// `i/t/n`, negative = relative; checked). All `v` records are returned, as MuJoCo uses them
/// all for the hull. Everything else is ignored.
pub fn read_obj(bytes: &[u8]) -> Result<Vec<V3>, String> {
    let text = std::str::from_utf8(bytes).map_err(|e| format!("not UTF-8: {e}"))?;
    let mut verts = Vec::new();
    for (ln, raw) in text.lines().enumerate() {
        let line = ln + 1;
        let l = raw.trim();
        let mut it = l.split_whitespace();
        match it.next() {
            Some("v") => {
                let x = parse_f(it.next(), line)?;
                let y = parse_f(it.next(), line)?;
                let z = parse_f(it.next(), line)?;
                verts.push([x, y, z]);
            }
            Some("f") => {
                let mut n = 0;
                for t in it {
                    let idx = t.split('/').next().unwrap_or("");
                    let i: i64 = idx
                        .parse()
                        .map_err(|e| format!("line {line}: bad face index '{t}': {e}"))?;
                    let k = if i > 0 {
                        i - 1
                    } else if i < 0 {
                        verts.len() as i64 + i
                    } else {
                        return Err(format!("line {line}: face index 0"));
                    };
                    if k < 0 || k as usize >= verts.len() {
                        return Err(format!("line {line}: face index {i} out of range"));
                    }
                    n += 1;
                }
                if n < 3 {
                    return Err(format!("line {line}: face with {n} vertices"));
                }
            }
            _ => {}
        }
    }
    // every vertex is kept, referenced by a face or not: MuJoCo 4.1 builds the collision hull
    // from all of them (verified: a vertex without faces enlarges its hull)
    Ok(verts)
}

fn dedup_exact(v: Vec<V3>) -> Vec<V3> {
    let mut keyed: Vec<([u64; 3], usize)> = v
        .iter()
        .enumerate()
        .map(|(i, p)| ([p[0].to_bits(), p[1].to_bits(), p[2].to_bits()], i))
        .collect();
    keyed.sort();
    keyed.dedup_by(|a, b| a.0 == b.0);
    let mut idx: Vec<usize> = keyed.into_iter().map(|(_, i)| i).collect();
    idx.sort_unstable();
    idx.into_iter().map(|i| v[i]).collect()
}

/// STL, binary or ASCII (ASCII is recognised by a leading `solid` and a `facet` keyword).
pub fn read_stl(bytes: &[u8]) -> Result<Vec<V3>, String> {
    let is_ascii = bytes.len() >= 5
        && bytes[..5].eq_ignore_ascii_case(b"solid")
        && std::str::from_utf8(bytes)
            .map(|t| t.contains("facet"))
            .unwrap_or(false);
    if is_ascii {
        let text = std::str::from_utf8(bytes).map_err(|e| e.to_string())?;
        let mut v = Vec::new();
        for (ln, raw) in text.lines().enumerate() {
            let mut it = raw.split_whitespace();
            if it.next() == Some("vertex") {
                let x = parse_f(it.next(), ln + 1)?;
                let y = parse_f(it.next(), ln + 1)?;
                let z = parse_f(it.next(), ln + 1)?;
                v.push([x, y, z]);
            }
        }
        if v.len() % 3 != 0 {
            return Err("ASCII STL vertex count is not a multiple of 3".into());
        }
        return Ok(dedup_exact(v));
    }
    if bytes.len() < 84 {
        return Err(format!("binary STL too short ({} bytes)", bytes.len()));
    }
    let n = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    let need = 84 + n * 50;
    if bytes.len() != need {
        return Err(format!(
            "binary STL size {} does not match {} triangles ({need})",
            bytes.len(),
            n
        ));
    }
    let mut v = Vec::with_capacity(3 * n);
    for t in 0..n {
        let base = 84 + 50 * t + 12;
        for k in 0..3 {
            let mut p = [0.0; 3];
            for c in 0..3 {
                let o = base + 12 * k + 4 * c;
                p[c] =
                    f32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]) as f64;
            }
            v.push(p);
        }
    }
    Ok(dedup_exact(v))
}

/// MuJoCo's legacy binary MSH: four `int32` counts (vertices, normals, texcoords, faces), then
/// `float32` vertices, normals, texcoords and `int32` faces; the size must match exactly.
pub fn read_msh(bytes: &[u8]) -> Result<Vec<V3>, String> {
    if bytes.len() < 16 {
        return Err("MSH header truncated".into());
    }
    let rd = |o: usize| i32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]);
    let (nv, nn, nt, nf) = (rd(0), rd(4), rd(8), rd(12));
    if nv < 1 || nn < 0 || nt < 0 || nf < 0 {
        return Err(format!("MSH bad counts {nv} {nn} {nt} {nf}"));
    }
    let (nv, nn, nt, nf) = (nv as usize, nn as usize, nt as usize, nf as usize);
    let need = 16 + 4 * (3 * nv + 3 * nn + 2 * nt + 3 * nf);
    if bytes.len() != need {
        return Err(format!(
            "MSH size {} does not match header ({need})",
            bytes.len()
        ));
    }
    let mut v = Vec::with_capacity(nv);
    for i in 0..nv {
        let mut p = [0.0; 3];
        for c in 0..3 {
            let o = 16 + 4 * (3 * i + c);
            p[c] = f32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]) as f64;
        }
        v.push(p);
    }
    if nf > 0 {
        let fo = 16 + 4 * (3 * nv + 3 * nn + 2 * nt);
        let mut used = vec![false; nv];
        for k in 0..3 * nf {
            let i = rd(fo + 4 * k);
            if i < 0 || i as usize >= nv {
                return Err(format!("MSH face index {i} out of range"));
            }
            used[i as usize] = true;
        }
        v = v
            .into_iter()
            .zip(used)
            .filter(|(_, u)| *u)
            .map(|(p, _)| p)
            .collect();
    }
    Ok(v)
}

/// A convex polytope in its own frame: hull vertices, outward triangles and merged polygons.
#[derive(Clone, Debug)]
pub struct ConvexHull {
    /// Hull vertices (only vertices on the hull).
    pub verts: Vec<V3>,
    /// Triangles, counter-clockwise seen from outside.
    pub tris: Vec<[u32; 3]>,
    /// Exact outward unit normal and offset of each triangle's plane.
    pub tri_normals: Vec<V3>,
    pub tri_offsets: Vec<f64>,
    /// Polygons (coplanar triangles merged), counter-clockwise seen from outside.
    pub polys: Vec<Vec<u32>>,
    /// Unit outward normal of each polygon.
    pub poly_normals: Vec<V3>,
    /// Plane offset of each polygon (`n·x = d` on the face).
    pub poly_offsets: Vec<f64>,
    /// Hull edges per vertex (sorted), for hill-climbing support queries.
    pub neighbors: Vec<Vec<u32>>,
    /// Polygons incident on each vertex.
    pub vert_polys: Vec<Vec<u32>>,
    /// Largest distance of a vertex from the frame origin.
    pub rbound: f64,
    /// Axis-aligned bounds in the hull frame: centre and half-sizes.
    pub aabb: (V3, V3),
    /// Volume and centroid of the solid hull.
    pub volume: f64,
    pub centroid: V3,
    /// Support vertices in 26 fixed directions.
    pub starts: Vec<u32>,
    /// Support vertex for each cell of a cube map of directions (6 faces × 8 × 8): the
    /// starting point of the hill climb.
    pub cube: Vec<u32>,
    /// Bounding-volume hierarchy over the triangles (local queries on large hulls).
    pub tri_bvh: TriBvh,
}

/// Axis-aligned bounding-volume hierarchy over a triangle list (median splits, leaves of at
/// most [`TriBvh::LEAF`] triangles).
#[derive(Clone, Debug, Default)]
pub struct TriBvh {
    /// Nodes: bounds, first index into `order`, count (0: inner node, children at
    /// `first` and `first + 1` in `nodes`).
    nodes: Vec<([V3; 2], u32, u32)>,
    order: Vec<u32>,
}

impl TriBvh {
    pub const LEAF: usize = 4;

    pub fn new(verts: &[V3], tris: &[[u32; 3]]) -> TriBvh {
        let mut t = TriBvh {
            nodes: Vec::new(),
            order: (0..tris.len() as u32).collect(),
        };
        if tris.is_empty() {
            return t;
        }
        let bounds: Vec<[V3; 2]> = tris
            .iter()
            .map(|tr| {
                let mut lo = verts[tr[0] as usize];
                let mut hi = lo;
                for &i in &tr[1..] {
                    for k in 0..3 {
                        lo[k] = lo[k].min(verts[i as usize][k]);
                        hi[k] = hi[k].max(verts[i as usize][k]);
                    }
                }
                [lo, hi]
            })
            .collect();
        t.nodes.push(([[0.0; 3]; 2], 0, 0));
        // (node, start, end) to build
        let mut work = vec![(0usize, 0usize, tris.len())];
        while let Some((node, a, b)) = work.pop() {
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            for &i in &t.order[a..b] {
                for k in 0..3 {
                    lo[k] = lo[k].min(bounds[i as usize][0][k]);
                    hi[k] = hi[k].max(bounds[i as usize][1][k]);
                }
            }
            if b - a <= Self::LEAF {
                t.nodes[node] = ([lo, hi], a as u32, (b - a) as u32);
                continue;
            }
            let ax = (0..3)
                .max_by(|&x, &y| (hi[x] - lo[x]).total_cmp(&(hi[y] - lo[y])))
                .unwrap_or(0);
            let mid = (a + b) / 2;
            let key = |i: u32| bounds[i as usize][0][ax] + bounds[i as usize][1][ax];
            t.order[a..b].sort_unstable_by(|&x, &y| key(x).total_cmp(&key(y)).then(x.cmp(&y)));
            let c = t.nodes.len();
            t.nodes.push(([[0.0; 3]; 2], 0, 0));
            t.nodes.push(([[0.0; 3]; 2], 0, 0));
            t.nodes[node] = ([lo, hi], c as u32, 0);
            work.push((c, a, mid));
            work.push((c + 1, mid, b));
        }
        t
    }

    /// Triangles whose bounds may overlap the oriented box with centre `c`, axes the rows of
    /// `axes` and half-sizes `half` (separating-axis test on the six face axes: conservative),
    /// appended to `out`; `stack` is scratch.
    pub fn overlapping(
        &self,
        c: &V3,
        axes: &M3,
        half: &V3,
        out: &mut Vec<u32>,
        stack: &mut Vec<u32>,
    ) {
        if self.nodes.is_empty() {
            return;
        }
        let row = |k: usize| [axes[3 * k], axes[3 * k + 1], axes[3 * k + 2]];
        // the box's extent along each world axis
        let ext = [
            half[0] * axes[0].abs() + half[1] * axes[3].abs() + half[2] * axes[6].abs(),
            half[0] * axes[1].abs() + half[1] * axes[4].abs() + half[2] * axes[7].abs(),
            half[0] * axes[2].abs() + half[1] * axes[5].abs() + half[2] * axes[8].abs(),
        ];
        let hit = |b: &[V3; 2]| {
            for k in 0..3 {
                if c[k] - ext[k] > b[1][k] || c[k] + ext[k] < b[0][k] {
                    return false;
                }
            }
            let m = [
                0.5 * (b[0][0] + b[1][0]),
                0.5 * (b[0][1] + b[1][1]),
                0.5 * (b[0][2] + b[1][2]),
            ];
            let h = [
                0.5 * (b[1][0] - b[0][0]),
                0.5 * (b[1][1] - b[0][1]),
                0.5 * (b[1][2] - b[0][2]),
            ];
            let d = sub(&m, c);
            for k in 0..3 {
                let u = row(k);
                let r = h[0] * u[0].abs() + h[1] * u[1].abs() + h[2] * u[2].abs();
                if dot(&d, &u).abs() > r + half[k] {
                    return false;
                }
            }
            true
        };
        stack.clear();
        stack.push(0);
        while let Some(n) = stack.pop() {
            let (b, first, count) = &self.nodes[n as usize];
            if !hit(b) {
                continue;
            }
            if *count > 0 {
                out.extend_from_slice(&self.order[*first as usize..(*first + *count) as usize]);
            } else {
                stack.push(*first + 1);
                stack.push(*first);
            }
        }
    }
}

const CUBE_RES: usize = 8;

/// Cube-map cell of a direction: dominant axis and sign, then the two other components
/// divided by the dominant one, binned on `[-1, 1]`.
fn cube_bin(d: &V3) -> usize {
    let (ax, ay, az) = (d[0].abs(), d[1].abs(), d[2].abs());
    let (k, a) = if ax >= ay && ax >= az {
        (0, ax)
    } else if ay >= az {
        (1, ay)
    } else {
        (2, az)
    };
    if a.is_nan() || a <= 0.0 {
        return 0;
    }
    let face = 2 * k + usize::from(d[k] < 0.0);
    let (i, j) = ((k + 1) % 3, (k + 2) % 3);
    let q = |x: f64| (((x / a + 1.0) * 0.5 * CUBE_RES as f64) as usize).min(CUBE_RES - 1);
    (face * CUBE_RES + q(d[i])) * CUBE_RES + q(d[j])
}

/// Centre direction of a cube-map cell.
fn cube_dir(bin: usize) -> V3 {
    let face = bin / (CUBE_RES * CUBE_RES);
    let (u, v) = ((bin / CUBE_RES) % CUBE_RES, bin % CUBE_RES);
    let k = face / 2;
    let sgn = if face % 2 == 1 { -1.0 } else { 1.0 };
    let c = |x: usize| ((x as f64 + 0.5) / CUBE_RES as f64) * 2.0 - 1.0;
    let mut d = [0.0; 3];
    d[k] = sgn;
    d[(k + 1) % 3] = c(u);
    d[(k + 2) % 3] = c(v);
    d
}

/// "No warm-start vertex" for [`ConvexHull::support_index`].
pub const NO_HINT: usize = usize::MAX;

/// Cosine of the angle within which adjacent hull triangles are merged into one polygon
/// (0.01 rad, the reference's polygon angle tolerance).
const POLY_COS: f64 = 0.999_950_000_416_665_3;

impl ConvexHull {
    /// Hull of a point set (at least 4 points not coplanar). Fails loudly on degenerate input.
    pub fn new(points: &[V3]) -> Result<ConvexHull, CollideError> {
        let tris = quickhull(points).map_err(CollideError::Mesh)?;
        // compact to hull vertices, in order of first use
        let mut map = vec![u32::MAX; points.len()];
        let mut verts = Vec::new();
        let mut ctris = Vec::with_capacity(tris.len());
        for t in &tris {
            let mut ct = [0u32; 3];
            for k in 0..3 {
                let i = t[k] as usize;
                if map[i] == u32::MAX {
                    map[i] = verts.len() as u32;
                    verts.push(points[i]);
                }
                ct[k] = map[i];
            }
            ctris.push(ct);
        }
        Ok(Self::from_triangles(verts, ctris))
    }

    /// Build from hull vertices and outward triangles (assumed convex and closed).
    pub fn from_triangles(verts: Vec<V3>, tris: Vec<[u32; 3]>) -> ConvexHull {
        let nv = verts.len();
        let tri_n: Vec<V3> = tris
            .iter()
            .map(|t| {
                let a = verts[t[0] as usize];
                let n = cross(
                    &sub(&verts[t[1] as usize], &a),
                    &sub(&verts[t[2] as usize], &a),
                );
                let l = norm(&n);
                if l > 0.0 {
                    scl(&n, 1.0 / l)
                } else {
                    [0.0; 3]
                }
            })
            .collect();
        // edge -> triangle map for adjacency
        let mut edges: Vec<(u32, u32, u32)> = Vec::with_capacity(3 * tris.len());
        for (f, t) in tris.iter().enumerate() {
            for k in 0..3 {
                edges.push((t[k], t[(k + 1) % 3], f as u32));
            }
        }
        edges.sort_unstable();
        let find = |a: u32, b: u32| -> Option<u32> {
            edges
                .binary_search_by(|e| (e.0, e.1).cmp(&(a, b)))
                .ok()
                .map(|i| edges[i].2)
        };
        // union-find merge of coplanar neighbours
        let mut parent: Vec<usize> = (0..tris.len()).collect();
        fn root(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        for (f, t) in tris.iter().enumerate() {
            for k in 0..3 {
                if let Some(g) = find(t[(k + 1) % 3], t[k]) {
                    let g = g as usize;
                    if dot(&tri_n[f], &tri_n[g]) > POLY_COS {
                        let (rf, rg) = (root(&mut parent, f), root(&mut parent, g));
                        if rf != rg {
                            parent[rf.max(rg)] = rf.min(rg);
                        }
                    }
                }
            }
        }
        // collect boundary loops of each group
        let mut groups: Vec<Vec<usize>> = vec![Vec::new(); tris.len()];
        for f in 0..tris.len() {
            let r = root(&mut parent, f);
            groups[r].push(f);
        }
        let mut polys = Vec::new();
        let mut poly_normals = Vec::new();
        let mut poly_offsets = Vec::new();
        for g in groups.iter().filter(|g| !g.is_empty()) {
            // boundary half-edges: those whose twin is outside the group
            let in_group = |f: u32| g.binary_search(&(f as usize)).is_ok();
            let mut next: Vec<(u32, u32)> = Vec::new();
            for &f in g {
                let t = tris[f];
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    let twin = find(b, a);
                    if twin.map(|tw| !in_group(tw)).unwrap_or(true) {
                        next.push((a, b));
                    }
                }
            }
            next.sort_unstable();
            if next.is_empty() {
                continue;
            }
            let start = next[0].0;
            let mut poly = vec![start];
            let mut cur = next[0].1;
            let mut guard = 0;
            while cur != start && guard <= next.len() {
                poly.push(cur);
                let i = next.partition_point(|e| e.0 < cur);
                if i >= next.len() || next[i].0 != cur {
                    break;
                }
                cur = next[i].1;
                guard += 1;
            }
            // area-weighted normal
            let mut n = [0.0; 3];
            for &f in g {
                let t = tris[f];
                let a = verts[t[0] as usize];
                let c = cross(
                    &sub(&verts[t[1] as usize], &a),
                    &sub(&verts[t[2] as usize], &a),
                );
                n = add(&n, &c);
            }
            let l = norm(&n);
            let n = if l > 0.0 {
                scl(&n, 1.0 / l)
            } else {
                tri_n[g[0]]
            };
            let d = poly
                .iter()
                .map(|&i| dot(&n, &verts[i as usize]))
                .fold(f64::MIN, f64::max);
            polys.push(poly);
            poly_normals.push(n);
            poly_offsets.push(d);
        }
        let mut neighbors = vec![Vec::new(); nv];
        for t in &tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                neighbors[a as usize].push(b);
                neighbors[b as usize].push(a);
            }
        }
        for n in &mut neighbors {
            n.sort_unstable();
            n.dedup();
        }
        let mut vert_polys = vec![Vec::new(); nv];
        for (p, poly) in polys.iter().enumerate() {
            for &v in poly {
                vert_polys[v as usize].push(p as u32);
            }
        }
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN; 3];
        let mut rbound: f64 = 0.0;
        for v in &verts {
            for c in 0..3 {
                lo[c] = lo[c].min(v[c]);
                hi[c] = hi[c].max(v[c]);
            }
            rbound = rbound.max(norm(v));
        }
        let aabb = (scl(&add(&lo, &hi), 0.5), scl(&sub(&hi, &lo), 0.5));
        // volume and centroid by tetrahedra from the first vertex
        let o = verts[0];
        let mut vol = 0.0;
        let mut c = [0.0; 3];
        for t in &tris {
            let (a, b, cc) = (
                verts[t[0] as usize],
                verts[t[1] as usize],
                verts[t[2] as usize],
            );
            let v6 = dot(&sub(&a, &o), &cross(&sub(&b, &o), &sub(&cc, &o)));
            vol += v6;
            let s = add(&add(&a, &b), &add(&cc, &o));
            c = add(&c, &scl(&s, v6));
        }
        let volume = vol / 6.0;
        let centroid = if vol.abs() > 0.0 {
            scl(&c, 1.0 / (4.0 * vol))
        } else {
            o
        };
        let tri_offsets: Vec<f64> = tris
            .iter()
            .zip(&tri_n)
            .map(|(t, n)| dot(n, &verts[t[0] as usize]))
            .collect();
        let mut starts = Vec::with_capacity(26);
        for dx in [-1.0f64, 0.0, 1.0] {
            for dy in [-1.0f64, 0.0, 1.0] {
                for dz in [-1.0f64, 0.0, 1.0] {
                    if dx == 0.0 && dy == 0.0 && dz == 0.0 {
                        continue;
                    }
                    let d = [dx, dy, dz];
                    let mut best = 0usize;
                    let mut bd = f64::MIN;
                    for (i, v) in verts.iter().enumerate() {
                        let x = dot(v, &d);
                        if x > bd {
                            bd = x;
                            best = i;
                        }
                    }
                    starts.push(best as u32);
                }
            }
        }
        starts.sort_unstable();
        starts.dedup();
        let mut cube = vec![0u32; 6 * CUBE_RES * CUBE_RES];
        for (bin, slot) in cube.iter_mut().enumerate() {
            let d = cube_dir(bin);
            let mut best = 0usize;
            let mut bd = f64::MIN;
            for (i, v) in verts.iter().enumerate() {
                let x = dot(v, &d);
                if x > bd {
                    bd = x;
                    best = i;
                }
            }
            *slot = best as u32;
        }
        let tri_bvh = TriBvh::new(&verts, &tris);
        ConvexHull {
            tri_bvh,
            cube,
            starts,
            verts,
            tris,
            tri_normals: tri_n,
            tri_offsets,
            polys,
            poly_normals,
            poly_offsets,
            neighbors,
            vert_polys,
            rbound,
            aabb,
            volume,
            centroid,
        }
    }

    /// Index of the vertex with the largest projection on `dir`, by hill climbing (exact on a
    /// convex hull) from `start`, or — when `start` is [`NO_HINT`] — from the best of 26
    /// precomputed extreme vertices.
    pub fn support_index(&self, dir: &V3, start: usize) -> usize {
        if self.verts.len() <= 32 {
            let mut best = 0;
            let mut bd = dot(&self.verts[0], dir);
            for (i, v) in self.verts.iter().enumerate().skip(1) {
                let d = dot(v, dir);
                if d > bd {
                    bd = d;
                    best = i;
                }
            }
            return best;
        }
        // seed: the cube-map entry for this direction (and the warm hint if better)
        let mut cur = self.cube[cube_bin(dir)] as usize;
        let mut cd = dot(&self.verts[cur], dir);
        if start < self.verts.len() {
            let d = dot(&self.verts[start], dir);
            if d > cd {
                cd = d;
                cur = start;
            }
        }
        loop {
            let mut moved = false;
            for &n in &self.neighbors[cur] {
                let d = dot(&self.verts[n as usize], dir);
                if d > cd || (d == cd && (n as usize) < cur) {
                    cd = d;
                    cur = n as usize;
                    moved = true;
                }
            }
            if !moved {
                return cur;
            }
        }
    }
}

/// Deterministic quickhull; returns outward counter-clockwise triangles over input indices.
///
/// Points closer than `1e-10 × extent` to the current hull are treated as inside (the hull is
/// exact to that tolerance); the visible region of each new point is grown by breadth-first
/// search from the face it was assigned to, so the horizon is always a single closed loop.
fn quickhull(p: &[V3]) -> Result<Vec<[u32; 3]>, String> {
    use std::collections::HashMap;
    let n = p.len();
    if n < 4 {
        return Err(format!("{n} vertices: a convex hull needs at least 4"));
    }
    let mut lo = [f64::MAX; 3];
    let mut hi = [f64::MIN; 3];
    for v in p {
        for c in 0..3 {
            lo[c] = lo[c].min(v[c]);
            hi[c] = hi[c].max(v[c]);
        }
    }
    let ext = norm(&sub(&hi, &lo));
    let mag = hi
        .iter()
        .chain(lo.iter())
        .fold(0.0f64, |a, b| a.max(b.abs()));
    let eps = 1e-10 * ext.max(mag).max(f64::MIN_POSITIVE);
    // initial simplex: extreme pair, farthest from line, farthest from plane
    let mut i0 = 0;
    let mut i1 = 0;
    let mut best = -1.0;
    for c in 0..3 {
        let (mut a, mut b) = (0, 0);
        for i in 0..n {
            if p[i][c] < p[a][c] {
                a = i;
            }
            if p[i][c] > p[b][c] {
                b = i;
            }
        }
        let d = norm(&sub(&p[b], &p[a]));
        if d > best {
            best = d;
            i0 = a;
            i1 = b;
        }
    }
    if best <= eps {
        return Err("vertices are colocated: cannot compute a convex hull".into());
    }
    let u = sub(&p[i1], &p[i0]);
    let mut i2 = n;
    let mut bd = 0.0;
    for i in 0..n {
        let d = norm(&cross(&u, &sub(&p[i], &p[i0])));
        if d > bd {
            bd = d;
            i2 = i;
        }
    }
    if i2 == n || bd <= eps * best {
        return Err("vertices are collinear: cannot compute a convex hull".into());
    }
    let nrm = cross(&u, &sub(&p[i2], &p[i0]));
    let mut i3 = n;
    let mut bd = 0.0;
    for i in 0..n {
        let d = dot(&nrm, &sub(&p[i], &p[i0])).abs();
        if d > bd {
            bd = d;
            i3 = i;
        }
    }
    if i3 == n || bd <= eps * norm(&nrm) {
        return Err("vertices are coplanar: cannot compute a convex hull".into());
    }

    struct Face {
        v: [usize; 3],
        n: V3,
        d: f64,
        outside: Vec<usize>,
        alive: bool,
    }
    let mk = |a: usize, b: usize, c: usize| -> Face {
        let mut nn = cross(&sub(&p[b], &p[a]), &sub(&p[c], &p[a]));
        let l = norm(&nn);
        if l > 0.0 {
            nn = scl(&nn, 1.0 / l);
        }
        // plane through the centroid of the three points (symmetric rounding)
        let c3 = scl(&add(&add(&p[a], &p[b]), &p[c]), 1.0 / 3.0);
        Face {
            v: [a, b, c],
            n: nn,
            d: dot(&nn, &c3),
            outside: Vec::new(),
            alive: true,
        }
    };
    let mut faces: Vec<Face> = Vec::new();
    let mut emap: HashMap<(usize, usize), usize> = HashMap::new();
    let add_face =
        |faces: &mut Vec<Face>, emap: &mut HashMap<(usize, usize), usize>, f: Face| -> usize {
            let id = faces.len();
            for k in 0..3 {
                emap.insert((f.v[k], f.v[(k + 1) % 3]), id);
            }
            faces.push(f);
            id
        };
    let (a, b, c, d) = (i0, i1, i2, i3);
    let above = dot(&nrm, &sub(&p[d], &p[a])) > 0.0;
    let init = if above {
        [(a, c, b), (a, b, d), (b, c, d), (c, a, d)]
    } else {
        [(a, b, c), (a, d, b), (b, d, c), (c, d, a)]
    };
    for (x, y, z) in init {
        let f = mk(x, y, z);
        add_face(&mut faces, &mut emap, f);
    }
    for i in 0..n {
        if i == a || i == b || i == c || i == d {
            continue;
        }
        let mut bf = usize::MAX;
        let mut bdist = eps;
        for (f, face) in faces.iter().enumerate() {
            let dd = dot(&face.n, &p[i]) - face.d;
            if dd > bdist {
                bdist = dd;
                bf = f;
            }
        }
        if bf != usize::MAX {
            faces[bf].outside.push(i);
        }
    }
    let mut pending: Vec<usize> = (0..faces.len())
        .filter(|&f| !faces[f].outside.is_empty())
        .collect();
    let mut iter = 0usize;
    let mut visible: Vec<usize> = Vec::new();
    let mut stack: Vec<usize> = Vec::new();
    let mut mark: Vec<u32> = Vec::new();
    while let Some(fi) = pending.pop() {
        if !faces[fi].alive || faces[fi].outside.is_empty() {
            continue;
        }
        iter += 1;
        if iter > 8 * n + 64 {
            return Err("quickhull did not converge".into());
        }
        let mut ep = faces[fi].outside[0];
        let mut ed = f64::MIN;
        for &i in &faces[fi].outside {
            let dd = dot(&faces[fi].n, &p[i]) - faces[fi].d;
            if dd > ed {
                ed = dd;
                ep = i;
            }
        }
        // connected visible region by BFS across edges
        mark.resize(faces.len(), 0);
        let tag = iter as u32;
        visible.clear();
        stack.clear();
        stack.push(fi);
        mark[fi] = tag;
        while let Some(f) = stack.pop() {
            visible.push(f);
            let v = faces[f].v;
            for k in 0..3 {
                if let Some(&g) = emap.get(&(v[(k + 1) % 3], v[k])) {
                    if faces[g].alive
                        && mark[g] != tag
                        && dot(&faces[g].n, &p[ep]) - faces[g].d > eps
                    {
                        mark[g] = tag;
                        stack.push(g);
                    }
                }
            }
        }
        // horizon: edges of visible faces whose twin face is not visible
        let mut horizon: Vec<(usize, usize)> = Vec::new();
        for &f in &visible {
            let v = faces[f].v;
            for k in 0..3 {
                let (x, y) = (v[k], v[(k + 1) % 3]);
                let twin = emap.get(&(y, x)).copied();
                if twin.map(|g| mark[g] != tag).unwrap_or(true) {
                    horizon.push((x, y));
                }
            }
        }
        horizon.sort_unstable();
        let mut orphans: Vec<usize> = Vec::new();
        for &f in &visible {
            faces[f].alive = false;
            let v = faces[f].v;
            for k in 0..3 {
                if emap.get(&(v[k], v[(k + 1) % 3])) == Some(&f) {
                    emap.remove(&(v[k], v[(k + 1) % 3]));
                }
            }
            orphans.append(&mut faces[f].outside);
        }
        orphans.sort_unstable();
        let first_new = faces.len();
        for &(x, y) in &horizon {
            let f = mk(x, y, ep);
            add_face(&mut faces, &mut emap, f);
        }
        for i in orphans {
            if i == ep {
                continue;
            }
            let mut bf = usize::MAX;
            let mut bdist = eps;
            for f in first_new..faces.len() {
                let dd = dot(&faces[f].n, &p[i]) - faces[f].d;
                if dd > bdist {
                    bdist = dd;
                    bf = f;
                }
            }
            if bf != usize::MAX {
                faces[bf].outside.push(i);
            }
        }
        for f in first_new..faces.len() {
            if !faces[f].outside.is_empty() {
                pending.push(f);
            }
        }
    }
    let out: Vec<[u32; 3]> = faces
        .iter()
        .filter(|f| f.alive)
        .map(|f| [f.v[0] as u32, f.v[1] as u32, f.v[2] as u32])
        .collect();
    // closedness check: every directed edge has its twin
    let mut e: Vec<(u32, u32)> = Vec::new();
    for t in &out {
        for k in 0..3 {
            e.push((t[k], t[(k + 1) % 3]));
        }
    }
    e.sort_unstable();
    for &(x, y) in &e {
        if e.binary_search(&(y, x)).is_err() {
            return Err("quickhull produced an open surface (degenerate input)".into());
        }
    }
    Ok(out)
}
