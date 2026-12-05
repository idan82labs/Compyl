//! Hand-built bodies with exact analytic mass properties for the sim tests.
#![allow(dead_code, reason = "each test binary uses a subset")]

use std::sync::Arc;

use forma_world::math::{up_of, Pose, Quat, M3, V3};
use forma_world::types::{
    Body, BodyKind, ColliderShape, MassProps, PhysMaterial, Provenance, TriMeshData, World,
    WorldRules,
};

pub const G: f64 = forma_world::math::G_EARTH;

pub fn mat(mu: f64, e: f64) -> PhysMaterial {
    PhysMaterial {
        name: "test".into(),
        density: 1000.0,
        friction: mu,
        restitution: e,
        how: Provenance::Exact,
    }
}

fn props(mass: f64, inertia: V3) -> MassProps {
    MassProps {
        mass,
        volume: 0.0,
        com_local: V3::ZERO,
        inertia_local: M3::from_diagonal(inertia),
        how: Provenance::Exact,
    }
}

/// Solid box, exact inertia `m/3 (h_y² + h_z²)` etc. (half extents).
pub fn dyn_box(name: &str, half: V3, mass: f64, pose: Pose, mu: f64, e: f64) -> Body {
    let (x, y, z) = (half.x * half.x, half.y * half.y, half.z * half.z);
    Body {
        name: name.into(),
        kind: BodyKind::Dynamic,
        mesh: Arc::new(TriMeshData::default()),
        rest: pose,
        collider: ColliderShape::Box { half },
        mass: props(mass, V3::new(y + z, x + z, x + y) * (mass / 3.0)),
        material: mat(mu, e),
        notes: vec![],
    }
}

/// Solid sphere, exact inertia `2/5 m r²`.
pub fn dyn_sphere(name: &str, r: f64, mass: f64, pose: Pose, mu: f64, e: f64) -> Body {
    Body {
        name: name.into(),
        kind: BodyKind::Dynamic,
        mesh: Arc::new(TriMeshData::default()),
        rest: pose,
        collider: ColliderShape::Sphere { r },
        mass: props(mass, V3::splat(0.4 * mass * r * r)),
        material: mat(mu, e),
        notes: vec![],
    }
}

pub fn fixed_box(name: &str, half: V3, pose: Pose, mu: f64, e: f64) -> Body {
    Body {
        name: name.into(),
        kind: BodyKind::Static,
        mesh: Arc::new(TriMeshData::default()),
        rest: pose,
        collider: ColliderShape::Box { half },
        mass: props(0.0, V3::ZERO),
        material: mat(mu, e),
        notes: vec![],
    }
}

pub fn kin_box(name: &str, half: V3, pose: Pose, mu: f64) -> Body {
    Body {
        kind: BodyKind::Kinematic,
        ..fixed_box(name, half, pose, mu, 0.0)
    }
}

pub fn world(gravity: V3, bodies: Vec<Body>) -> World {
    World {
        rules: WorldRules {
            gravity,
            ..WorldRules::default()
        },
        bodies,
        characters: vec![],
        fps: 24.0,
        frame_start: 1,
    }
}

/// Earth gravity along -Z.
pub fn g_earth() -> V3 {
    V3::new(0.0, 0.0, -G)
}

/// A unit vector perpendicular to `u`.
pub fn perp(u: V3) -> V3 {
    let a = if u.x.abs() < 0.9 { V3::X } else { V3::Y };
    (a - u * a.dot(u)).normalize()
}

/// Incline frame for gravity `g` and slope angle `theta`: rotation taking local X to the
/// downhill direction and local Z to the plane normal, plus `(normal, downhill)`.
pub fn incline(g: V3, theta: f64) -> (Quat, V3, V3) {
    let up = up_of(g);
    let a = perp(up);
    let n = up * libm::cos(theta) + a * libm::sin(theta);
    let down = a * libm::cos(theta) - up * libm::sin(theta);
    let y = n.cross(down);
    let q = Quat::from_mat3(&M3::from_cols(down, y, n)).normalize();
    (q, n, down)
}

/// Closed hemispherical bowl, rim at z = 0, opening +Z, outward winding (libm trig).
pub fn bowl_mesh(ro: f64, ri: f64, nphi: usize, nth: usize) -> TriMeshData {
    use std::f64::consts::PI;
    let mut v = vec![V3::new(0.0, 0.0, -ro)];
    let ring = |rad: f64, j: usize, k: usize| {
        let phi = (j as f64 / nphi as f64) * (PI / 2.0);
        let th = (k as f64 / nth as f64) * 2.0 * PI;
        V3::new(
            rad * libm::sin(phi) * libm::cos(th),
            rad * libm::sin(phi) * libm::sin(th),
            -rad * libm::cos(phi),
        )
    };
    for j in 1..=nphi {
        for k in 0..nth {
            v.push(ring(ro, j, k));
        }
    }
    let inner0 = v.len() as u32;
    v.push(V3::new(0.0, 0.0, -ri));
    for j in 1..=nphi {
        for k in 0..nth {
            v.push(ring(ri, j, k));
        }
    }
    let o = |j: usize, k: usize| -> u32 {
        if j == 0 {
            0
        } else {
            (1 + (j - 1) * nth + (k % nth)) as u32
        }
    };
    let i = |j: usize, k: usize| -> u32 {
        if j == 0 {
            inner0
        } else {
            inner0 + (1 + (j - 1) * nth + (k % nth)) as u32
        }
    };
    let mut t = Vec::new();
    for j in 0..nphi {
        for k in 0..nth {
            if j == 0 {
                t.push([o(0, 0), o(1, k + 1), o(1, k)]);
                t.push([i(0, 0), i(1, k), i(1, k + 1)]);
            } else {
                t.push([o(j, k), o(j, k + 1), o(j + 1, k + 1)]);
                t.push([o(j, k), o(j + 1, k + 1), o(j + 1, k)]);
                t.push([i(j, k), i(j + 1, k + 1), i(j, k + 1)]);
                t.push([i(j, k), i(j + 1, k), i(j + 1, k + 1)]);
            }
        }
    }
    for k in 0..nth {
        t.push([o(nphi, k), i(nphi, k), i(nphi, k + 1)]);
        t.push([o(nphi, k), i(nphi, k + 1), o(nphi, k + 1)]);
    }
    TriMeshData {
        verts: v,
        tris: t,
        watertight: true,
    }
}

/// Signed volume of a closed mesh (positive when wound outward).
pub fn mesh_volume(m: &TriMeshData) -> f64 {
    m.tris
        .iter()
        .map(|t| {
            let (a, b, c) = (
                m.verts[t[0] as usize],
                m.verts[t[1] as usize],
                m.verts[t[2] as usize],
            );
            a.dot(b.cross(c)) / 6.0
        })
        .sum()
}

pub fn fixed_mesh(name: &str, mesh: TriMeshData, pose: Pose, mu: f64, e: f64) -> Body {
    Body {
        name: name.into(),
        kind: BodyKind::Static,
        mesh: Arc::new(mesh),
        rest: pose,
        collider: ColliderShape::TriMesh,
        mass: props(0.0, V3::ZERO),
        material: mat(mu, e),
        notes: vec![],
    }
}

/// One validation row, printed in a fixed format and collected by the report.
pub fn row(name: &str, measured: f64, analytic: f64, tol: &str, pass: bool) {
    println!(
        "VALIDATION | {name} | measured {measured:.6e} | analytic {analytic:.6e} | tol {tol} | {}",
        if pass { "PASS" } else { "FAIL" }
    );
}
