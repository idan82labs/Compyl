//! Soft objects (cloth, rope, soft props) as deforming [`FrameMesh`]es.
//!
//! * **Cloth** is one two-sided sheet through the particle centres: the renderer shades both
//!   faces (its normals flip toward the incoming ray), so no back face is emitted. Thickness is
//!   **not** extruded: it only sets the collision skin, so the sheet floats `skin` above what it
//!   rests on (a few millimetres at preview fidelity, see `SolverSettings::skin`).
//! * **Rope** is a tube of [`TUBE_SIDES`] sides swept along the particle polyline with
//!   parallel-transport frames (no twist flips), radius = collision skin, capped ends.
//! * **Soft props** draw their closed surface.
//!
//! Normals are smooth (area-weighted vertex normals). The topology of each mesh is fixed for
//! the whole run, so `topology_key` is equal on every frame and `deforming` is `true`.
//!
//! Hook: [`append`] adds the meshes and one material per object to a [`FrameScene`] built by
//! the rest of `film_build` (or by hand); nothing else in `film_build` changes.

use std::sync::Arc;

use super::mesh::topology_key;
use crate::film::{FrameMesh, FrameScene, SurfaceMaterial};
use crate::math::V3;
use crate::sim::soft::{SoftKind, SoftObjectInfo};
use crate::types::Provenance;

/// Sides of a rope tube.
pub const TUBE_SIDES: usize = 8;
/// Object IDs of soft meshes start here (keeps clear of rigid/skinned IDs).
pub const OBJECT_ID_BASE: u32 = 0x5000;

/// Default appearance of a soft material: `(linear base colour, roughness)`.
pub fn default_look(material: &str) -> ([f32; 3], f32) {
    match material {
        "cotton" => ([0.78, 0.76, 0.70], 0.9),
        "denim" => ([0.10, 0.16, 0.32], 0.85),
        "silk" => ([0.60, 0.08, 0.10], 0.35),
        "wool" => ([0.35, 0.30, 0.22], 0.95),
        "polyester" => ([0.10, 0.35, 0.55], 0.6),
        "nylon_rope" => ([0.75, 0.60, 0.10], 0.6),
        "hemp_rope" => ([0.50, 0.38, 0.22], 0.9),
        "rubber" => ([0.05, 0.05, 0.05], 0.7),
        "foam" => ([0.85, 0.80, 0.55], 0.95),
        _ => ([0.7, 0.7, 0.7], 0.7),
    }
}

/// The mesh of one soft object at particle positions `x`.
pub fn soft_mesh(o: &SoftObjectInfo, x: &[V3], object_id: u32, material: u32) -> FrameMesh {
    let (positions, tris, key) = match o.kind {
        SoftKind::Rope => {
            let (p, t) = tube(x, o.settings.skin, TUBE_SIDES);
            let key = topology_key(p.len(), &t);
            (p, Arc::new(t), key)
        }
        SoftKind::Cloth | SoftKind::Prop => (
            x.to_vec(),
            Arc::clone(&o.tris),
            topology_key(x.len(), &o.tris),
        ),
    };
    let normals = smooth_normals(&positions, &tris);
    FrameMesh {
        name: o.name.clone(),
        object_id,
        positions: Arc::new(positions.iter().map(|p| to_f32(*p)).collect()),
        tris,
        normals: Some(Arc::new(normals)),
        tri_material: Arc::new(vec![material]),
        topology_key: key,
        deforming: true,
        surface: None,
    }
}

/// Appends every soft object (positions `frame[k]`) to `scene`, one material each.
pub fn append(scene: &mut FrameScene, objects: &[SoftObjectInfo], frame: &[Vec<V3>]) {
    for (k, (o, x)) in objects.iter().zip(frame).enumerate() {
        let m = scene.materials.len() as u32;
        let (base_color, roughness) = default_look(&o.material.name);
        scene.materials.push(SurfaceMaterial {
            name: format!("soft:{}", o.material.name),
            base_color,
            metallic: 0.0,
            roughness,
            emission: [0.0; 3],
            how: Provenance::Estimated {
                reason: "default look of the soft material table".into(),
            },
            inputs: None,
        });
        scene
            .meshes
            .push(soft_mesh(o, x, OBJECT_ID_BASE + k as u32, m));
    }
}

fn to_f32(p: V3) -> [f32; 3] {
    [p.x as f32, p.y as f32, p.z as f32]
}

/// Area-weighted vertex normals (unit; `+Z` for isolated vertices).
pub fn smooth_normals(x: &[V3], tris: &[[u32; 3]]) -> Vec<[f32; 3]> {
    let mut n = vec![V3::ZERO; x.len()];
    for t in tris {
        let [a, b, c] = t.map(|i| x[i as usize]);
        let f = (b - a).cross(c - a);
        for &i in t {
            n[i as usize] += f;
        }
    }
    n.iter().map(|v| to_f32(v.normalize_or(V3::Z))).collect()
}

/// A capped tube of `sides` sides and radius `r` along polyline `x` (parallel transport).
pub fn tube(x: &[V3], r: f64, sides: usize) -> (Vec<V3>, Vec<[u32; 3]>) {
    let n = x.len();
    if n < 2 || sides < 3 {
        return (Vec::new(), Vec::new());
    }
    let tangent = |i: usize| -> V3 {
        let a = x[i.saturating_sub(1)];
        let b = x[(i + 1).min(n - 1)];
        (b - a).normalize_or(V3::Z)
    };
    let mut t = tangent(0);
    let seed = if t.x.abs() < 0.9 { V3::X } else { V3::Y };
    let mut u = (seed - t * seed.dot(t)).normalize_or(V3::Y);
    let mut pos = Vec::with_capacity(n * sides + 2);
    for (i, &xi) in x.iter().enumerate() {
        let ti = tangent(i);
        // Parallel transport: rotate u by the rotation taking t to ti.
        let axis = t.cross(ti);
        let s = axis.length();
        if s > 1e-12 {
            let c = t.dot(ti).clamp(-1.0, 1.0);
            let k = axis / s;
            u = u * c + k.cross(u) * s + k * k.dot(u) * (1.0 - c);
        }
        u = (u - ti * u.dot(ti)).normalize_or(u);
        t = ti;
        let w = ti.cross(u);
        for j in 0..sides {
            let a = std::f64::consts::TAU * j as f64 / sides as f64;
            pos.push(xi + (u * a.cos() + w * a.sin()) * r);
        }
    }
    let mut tris = Vec::with_capacity(2 * (n - 1) * sides + 2 * sides);
    let id = |i: usize, j: usize| (i * sides + j % sides) as u32;
    for i in 0..n - 1 {
        for j in 0..sides {
            tris.push([id(i, j), id(i, j + 1), id(i + 1, j + 1)]);
            tris.push([id(i, j), id(i + 1, j + 1), id(i + 1, j)]);
        }
    }
    let c0 = pos.len() as u32;
    pos.push(x[0]);
    let c1 = pos.len() as u32;
    pos.push(x[n - 1]);
    for j in 0..sides {
        tris.push([c0, id(0, j + 1), id(0, j)]);
        tris.push([c1, id(n - 1, j), id(n - 1, j + 1)]);
    }
    (pos, tris)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tube_is_closed_and_has_the_radius() {
        let x: Vec<V3> = (0..5)
            .map(|i| V3::new(i as f64 * 0.1, 0.0, (i as f64 * 0.7).sin() * 0.05))
            .collect();
        let (p, t) = tube(&x, 0.01, TUBE_SIDES);
        assert_eq!(p.len(), 5 * TUBE_SIDES + 2);
        // Closed: every edge used by exactly two triangles.
        let mut count = std::collections::BTreeMap::new();
        for tri in &t {
            for k in 0..3 {
                let (a, b) = (tri[k], tri[(k + 1) % 3]);
                *count.entry((a.min(b), a.max(b))).or_insert(0) += 1;
            }
        }
        assert!(count.values().all(|&c| c == 2));
        for i in 0..5 {
            for j in 0..TUBE_SIDES {
                let d = (p[i * TUBE_SIDES + j] - x[i]).length();
                assert!((d - 0.01).abs() < 1e-12, "{d}");
            }
        }
    }
}
