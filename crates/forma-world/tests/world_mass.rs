//! Mass properties against closed forms.
//!
//! Exact polyhedra (boxes, a regular prism, a hollow shell, a two-box compound, an L-shape)
//! must match to ≤ 1e-9 relative. Curved shapes (sphere, cylinder) are tessellated; their
//! bound is derived from the mesh itself: the polyhedron lies between the inscribed and the
//! circumscribed exact solid, so volume and inertia lie between the two closed forms.

use std::f64::consts::PI;

use forma_world::math::{Pose, Quat, M3, V3};
use forma_world::types::{Provenance, TriMeshData};
use forma_world::world::mass::{check_mesh, mass_properties, rotate_inertia};
use forma_world::world::{box_mesh, box_mesh_between, merge_meshes};

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-300)
}

fn mat_rel(a: M3, b: M3) -> f64 {
    let d = a - b;
    let n = |m: M3| {
        (m.x_axis.length_squared() + m.y_axis.length_squared() + m.z_axis.length_squared()).sqrt()
    };
    n(d) / n(b)
}

fn box_inertia(m: f64, s: V3) -> M3 {
    M3::from_diagonal(V3::new(
        m * (s.y * s.y + s.z * s.z) / 12.0,
        m * (s.x * s.x + s.z * s.z) / 12.0,
        m * (s.x * s.x + s.y * s.y) / 12.0,
    ))
}

/// Inertia of a point-mass-shifted body: I_com + m (|d|² 1 − d dᵀ).
fn shift(i: M3, m: f64, d: V3) -> M3 {
    let dd = M3::from_cols(d * d.x, d * d.y, d * d.z);
    i + (M3::IDENTITY * d.length_squared() - dd) * m
}

fn transform(mesh: &TriMeshData, pose: &Pose) -> TriMeshData {
    TriMeshData {
        verts: mesh
            .verts
            .iter()
            .map(|v| pose.transform_point(*v))
            .collect(),
        tris: mesh.tris.clone(),
        watertight: mesh.watertight,
    }
}

fn flip(mesh: &TriMeshData) -> TriMeshData {
    TriMeshData {
        verts: mesh.verts.clone(),
        tris: mesh.tris.iter().map(|t| [t[0], t[2], t[1]]).collect(),
        watertight: mesh.watertight,
    }
}

/// Closed prism: extrude a simple CCW polygon (fan-triangulated about `fan_centre`, which
/// must see every edge) from z0 to z1.
fn prism(poly: &[(f64, f64)], fan_centre: (f64, f64), z0: f64, z1: f64) -> TriMeshData {
    let n = poly.len() as u32;
    let mut verts = Vec::new();
    for &(x, y) in poly {
        verts.push(V3::new(x, y, z0));
    }
    for &(x, y) in poly {
        verts.push(V3::new(x, y, z1));
    }
    verts.push(V3::new(fan_centre.0, fan_centre.1, z0));
    verts.push(V3::new(fan_centre.0, fan_centre.1, z1));
    let cb = 2 * n;
    let ct = 2 * n + 1;
    let mut tris = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        tris.push([cb, j, i]);
        tris.push([ct, n + i, n + j]);
        tris.push([i, j, n + j]);
        tris.push([i, n + j, n + i]);
    }
    TriMeshData {
        verts,
        tris,
        watertight: true,
    }
}

fn regular_polygon(r: f64, n: usize) -> Vec<(f64, f64)> {
    (0..n)
        .map(|k| {
            let a = 2.0 * PI * k as f64 / n as f64;
            (r * a.cos(), r * a.sin())
        })
        .collect()
}

/// Icosphere of radius r with `level` subdivisions, vertices on the sphere.
fn icosphere(r: f64, level: u32) -> TriMeshData {
    let t = (1.0 + 5f64.sqrt()) / 2.0;
    let mut verts: Vec<V3> = [
        (-1.0, t, 0.0),
        (1.0, t, 0.0),
        (-1.0, -t, 0.0),
        (1.0, -t, 0.0),
        (0.0, -1.0, t),
        (0.0, 1.0, t),
        (0.0, -1.0, -t),
        (0.0, 1.0, -t),
        (t, 0.0, -1.0),
        (t, 0.0, 1.0),
        (-t, 0.0, -1.0),
        (-t, 0.0, 1.0),
    ]
    .iter()
    .map(|&(x, y, z)| V3::new(x, y, z).normalize())
    .collect();
    let mut tris: Vec<[u32; 3]> = vec![
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ];
    for _ in 0..level {
        let mut mid = std::collections::HashMap::new();
        let mut next = Vec::new();
        let mut midpoint = |a: u32, b: u32, verts: &mut Vec<V3>| -> u32 {
            let key = (a.min(b), a.max(b));
            *mid.entry(key).or_insert_with(|| {
                verts.push(((verts[a as usize] + verts[b as usize]) * 0.5).normalize());
                (verts.len() - 1) as u32
            })
        };
        for tr in &tris {
            let ab = midpoint(tr[0], tr[1], &mut verts);
            let bc = midpoint(tr[1], tr[2], &mut verts);
            let ca = midpoint(tr[2], tr[0], &mut verts);
            next.push([tr[0], ab, ca]);
            next.push([tr[1], bc, ab]);
            next.push([tr[2], ca, bc]);
            next.push([ab, bc, ca]);
        }
        tris = next;
    }
    TriMeshData {
        verts: verts.into_iter().map(|v| v * r).collect(),
        tris,
        watertight: true,
    }
}

/// Smallest distance from the origin to any triangle's plane (inscribed-ball radius for a
/// star-shaped convex mesh around the origin).
fn min_face_distance(m: &TriMeshData) -> f64 {
    m.tris
        .iter()
        .map(|t| {
            let a = m.verts[t[0] as usize];
            let b = m.verts[t[1] as usize];
            let c = m.verts[t[2] as usize];
            let n = (b - a).cross(c - a).normalize();
            a.dot(n).abs()
        })
        .fold(f64::MAX, f64::min)
}

#[test]
fn box_matches_closed_form() {
    let s = V3::new(0.4, 1.3, 2.1);
    let rho = 780.0;
    let mesh = box_mesh_between(V3::new(1.0, -2.0, 0.5), V3::new(1.0, -2.0, 0.5) + s);
    let r = mass_properties(&mesh, rho);
    assert_eq!(r.props.how, Provenance::Exact);
    assert!(r.check.watertight);
    let v = s.x * s.y * s.z;
    assert!(rel(r.props.volume, v) <= 1e-9);
    assert!(rel(r.props.mass, rho * v) <= 1e-9);
    let c = V3::new(1.0, -2.0, 0.5) + s * 0.5;
    assert!((r.props.com_local - c).length() <= 1e-9 * c.length());
    let e = mat_rel(r.props.inertia_local, box_inertia(rho * v, s));
    assert!(e <= 1e-9, "box inertia rel err {e:e}");
}

#[test]
fn regular_prism_is_exact_and_cylinder_within_tessellation_bound() {
    let (r, h, n) = (0.3, 1.1, 64usize);
    let mesh = prism(&regular_polygon(r, n), (0.0, 0.0), -0.2, -0.2 + h);
    let mp = mass_properties(&mesh, 1.0);
    assert_eq!(mp.props.how, Provenance::Exact);
    // Regular N-gon (circumradius r): A = N/2 r² sin(2π/N), polar J = A r² (2 + cos(2π/N)) / 6.
    let a = n as f64 / 2.0 * r * r * (2.0 * PI / n as f64).sin();
    let j = a * r * r * (2.0 + (2.0 * PI / n as f64).cos()) / 6.0;
    let v = a * h;
    let izz = h * j;
    let ixx = h * j / 2.0 + v * h * h / 12.0;
    let refi = M3::from_diagonal(V3::new(ixx, ixx, izz));
    assert!(rel(mp.props.volume, v) <= 1e-9);
    assert!((mp.props.com_local - V3::new(0.0, 0.0, -0.2 + h / 2.0)).length() <= 1e-12);
    let e = mat_rel(mp.props.inertia_local, refi);
    assert!(e <= 1e-9, "prism inertia rel err {e:e}");

    // Against the true cylinder: the prism is inscribed in the radius-r cylinder and contains
    // the radius r·cos(π/N) cylinder, so the volume error is at most 1 − cos²(π/N) and the
    // polar inertia error at most 1 − cos⁴(π/N) (5.0e-3 for N = 64).
    let c = (PI / n as f64).cos();
    let vcyl = PI * r * r * h;
    assert!(mp.props.volume <= vcyl && mp.props.volume >= vcyl * c * c);
    let izz_cyl = 0.5 * vcyl * r * r;
    let bound = 1.0 - c.powi(4);
    assert!(rel(mp.props.inertia_local.z_axis.z, izz_cyl) <= bound);
    assert!(bound < 5.0e-3);
}

#[test]
fn sphere_within_tessellation_bound() {
    let r = 0.25;
    let mesh = icosphere(r, 5); // 20 480 triangles
    let mp = mass_properties(&mesh, 1000.0);
    assert_eq!(mp.props.how, Provenance::Exact);
    let rin = min_face_distance(&mesh);
    let k = rin / r;
    // Inscribed in the r-ball, contains the r_in-ball.
    let v_out = 4.0 / 3.0 * PI * r.powi(3);
    let v_in = v_out * k.powi(3);
    assert!(mp.props.volume <= v_out && mp.props.volume >= v_in);
    let i_out = 0.4 * 1000.0 * v_out * r * r; // 8/15 π ρ r⁵
    let i_in = i_out * k.powi(5);
    for d in [
        mp.props.inertia_local.x_axis.x,
        mp.props.inertia_local.y_axis.y,
        mp.props.inertia_local.z_axis.z,
    ] {
        assert!(d <= i_out && d >= i_in, "{d} not in [{i_in}, {i_out}]");
    }
    let bound_v = 1.0 - k.powi(3);
    let bound_i = 1.0 - k.powi(5);
    assert!(rel(mp.props.volume, v_out) <= bound_v);
    // State the bound: level 5 gives ≤ 0.12% volume and ≤ 0.2% inertia error.
    assert!(bound_v < 1.2e-3 && bound_i < 2.0e-3, "{bound_v} {bound_i}");
    // Symmetric mesh: COM at the centre, off-diagonals vanish.
    assert!(mp.props.com_local.length() < 1e-12);
    assert!(mp.props.inertia_local.x_axis.y.abs() < 1e-12 * i_out);
}

#[test]
fn hollow_shell_is_exact() {
    let (a, b) = (1.0, 0.8);
    let outer = box_mesh(V3::splat(a / 2.0));
    let inner = flip(&box_mesh(V3::splat(b / 2.0)));
    let shell = merge_meshes(&[outer, inner]);
    let mp = mass_properties(&shell, 2.0);
    assert_eq!(mp.props.how, Provenance::Exact);
    let v = a.powi(3) - b.powi(3);
    assert!(rel(mp.props.volume, v) <= 1e-9);
    let iref =
        box_inertia(2.0 * a.powi(3), V3::splat(a)) - box_inertia(2.0 * b.powi(3), V3::splat(b));
    let e = mat_rel(mp.props.inertia_local, iref);
    assert!(e <= 1e-9, "{e:e}");
    assert!(mp.props.com_local.length() < 1e-12);
}

#[test]
fn off_centre_compound_is_exact() {
    let s1 = V3::new(1.0, 0.5, 0.2);
    let s2 = V3::new(0.2, 0.2, 0.9);
    let c1 = V3::new(-0.3, 0.1, 0.1);
    let c2 = V3::new(1.7, -0.6, 2.2);
    let m = merge_meshes(&[
        box_mesh_between(c1 - s1 / 2.0, c1 + s1 / 2.0),
        box_mesh_between(c2 - s2 / 2.0, c2 + s2 / 2.0),
    ]);
    let mp = mass_properties(&m, 1.0);
    assert_eq!(mp.props.how, Provenance::Exact);
    let (v1, v2) = (s1.x * s1.y * s1.z, s2.x * s2.y * s2.z);
    let c = (c1 * v1 + c2 * v2) / (v1 + v2);
    let iref = shift(box_inertia(v1, s1), v1, c1 - c) + shift(box_inertia(v2, s2), v2, c2 - c);
    assert!(rel(mp.props.volume, v1 + v2) <= 1e-9);
    assert!((mp.props.com_local - c).length() <= 1e-9 * c.length());
    let e = mat_rel(mp.props.inertia_local, iref);
    assert!(e <= 1e-9, "{e:e}");
}

fn l_shape() -> (TriMeshData, f64, V3, M3) {
    // L in XY: [0,2]x[0,0.5] ∪ [0,0.5]x[0.5,1.5], extruded 0..0.3. Fan centre (0.25, 0.25)
    // sees every edge.
    let poly = [
        (0.0, 0.0),
        (2.0, 0.0),
        (2.0, 0.5),
        (0.5, 0.5),
        (0.5, 1.5),
        (0.0, 1.5),
    ];
    let mesh = prism(&poly, (0.25, 0.25), 0.0, 0.3);
    let s1 = V3::new(2.0, 0.5, 0.3);
    let s2 = V3::new(0.5, 1.0, 0.3);
    let c1 = V3::new(1.0, 0.25, 0.15);
    let c2 = V3::new(0.25, 1.0, 0.15);
    let (v1, v2) = (s1.x * s1.y * s1.z, s2.x * s2.y * s2.z);
    let c = (c1 * v1 + c2 * v2) / (v1 + v2);
    let i = shift(box_inertia(v1, s1), v1, c1 - c) + shift(box_inertia(v2, s2), v2, c2 - c);
    (mesh, v1 + v2, c, i)
}

#[test]
fn l_shape_is_exact() {
    let (mesh, v, c, i) = l_shape();
    let mp = mass_properties(&mesh, 1.0);
    assert_eq!(mp.props.how, Provenance::Exact);
    assert!(rel(mp.props.volume, v) <= 1e-9);
    assert!((mp.props.com_local - c).length() <= 1e-9 * c.length());
    let e = mat_rel(mp.props.inertia_local, i);
    assert!(e <= 1e-9, "{e:e}");
    assert!(i.x_axis.y.abs() > 0.01, "L-shape has a product of inertia");
}

#[test]
fn translation_and_rotation_invariance() {
    let (mesh, v, c, i) = l_shape();
    let q = Quat::from_axis_angle(V3::new(0.3, -0.5, 0.8).normalize(), 1.234);
    let pose = Pose::from_parts(V3::new(3.0, -7.0, 2.0), q);
    let moved = transform(&mesh, &pose);
    let mp = mass_properties(&moved, 1.0);
    assert_eq!(mp.props.how, Provenance::Exact);
    assert!(rel(mp.props.volume, v) <= 1e-9);
    let cw = pose.transform_point(c);
    assert!((mp.props.com_local - cw).length() <= 1e-9 * cw.length());
    let e = mat_rel(mp.props.inertia_local, rotate_inertia(i, q));
    assert!(e <= 1e-9, "{e:e}");
}

#[test]
fn agrees_with_parry() {
    use rapier3d_f64::parry::mass_properties::MassProperties;
    let (mesh, _, _, _) = l_shape();
    let ours = mass_properties(&mesh, 640.0).props;
    let theirs = MassProperties::from_trimesh(640.0, &mesh.verts, &mesh.tris);
    assert!(rel(ours.mass, theirs.mass()) <= 1e-9);
    assert!((ours.com_local - theirs.local_com).length() <= 1e-9);
    let e = mat_rel(ours.inertia_local, theirs.reconstruct_inertia_matrix());
    assert!(e <= 1e-6, "vs parry {e:e}");
}

#[test]
fn open_mesh_is_estimated_from_hull() {
    let mut m = box_mesh(V3::new(0.5, 0.5, 0.5));
    m.tris.truncate(10); // drop two triangles: one face open
    let c = check_mesh(&m);
    assert!(!c.watertight && c.boundary_edges > 0);
    let mp = mass_properties(&m, 1.0);
    assert_eq!(
        mp.props.how,
        Provenance::Estimated {
            reason: "OPEN_MESH_HULL".into()
        }
    );
    assert!(
        rel(mp.props.volume, 1.0) <= 1e-9,
        "hull of an open box is the box"
    );
    assert!(mp.notes.iter().any(|n| n.starts_with("MASS_EST")));
}

#[test]
fn flat_and_broken_meshes_are_labelled() {
    let quad = TriMeshData {
        verts: vec![
            V3::new(0.0, 0.0, 0.0),
            V3::new(1.0, 0.0, 0.0),
            V3::new(1.0, 1.0, 0.0),
            V3::new(0.0, 1.0, 0.0),
        ],
        tris: vec![[0, 1, 2], [0, 2, 3]],
        watertight: false,
    };
    let mp = mass_properties(&quad, 1.0);
    assert_eq!(
        mp.props.how,
        Provenance::Estimated {
            reason: "OPEN_MESH_FLAT".into()
        }
    );
    assert_eq!(mp.props.mass, 0.0);

    // One face flipped: closed but inconsistently wound.
    let mut bad = box_mesh(V3::splat(0.5));
    bad.tris[2] = [4, 6, 5];
    bad.tris[3] = [4, 7, 6];
    let mp = mass_properties(&bad, 1.0);
    assert_eq!(
        mp.props.how,
        Provenance::Estimated {
            reason: "BAD_WINDING_HULL".into()
        }
    );

    // Whole mesh inward: still exact, integrals negated.
    let inward = flip(&box_mesh(V3::splat(0.5)));
    let mp = mass_properties(&inward, 1.0);
    assert_eq!(mp.props.how, Provenance::Exact);
    assert!(rel(mp.props.volume, 1.0) <= 1e-12);
    assert!(mp.notes.iter().any(|n| n == "MESH_INWARD_WINDING"));

    // Split seams (duplicated vertices) still count as closed.
    let b = box_mesh(V3::splat(0.5));
    let mut split = TriMeshData::default();
    for t in &b.tris {
        let base = split.verts.len() as u32;
        for &i in t {
            split.verts.push(b.verts[i as usize]);
        }
        split.tris.push([base, base + 1, base + 2]);
    }
    assert!(check_mesh(&split).watertight);
}
