//! Part structure kept alongside the meshes: parameters, per-part frames, parents, finishes,
//! named connectors and attachment relations, recorded as data after they are solved.
//!
//! A relation is never only a moved mesh: it stays `{kind, part_a, connector_a, part_b,
//! connector_b, params}`, with the free axis and range of any degree of freedom it leaves
//! (`hinge`, `coaxial`, `slide`), so critics, `look`, exports and an assembly solver can read
//! it. Everything here is in the scene's model unit and degrees.

use crate::math::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// A named frame on a part: origin, primary axis (unit) and reference direction (unit,
/// perpendicular to the axis).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Connector {
    pub origin: [f64; 3],
    pub axis: [f64; 3],
    pub ref_dir: [f64; 3],
    /// `auto` (from the part's bounds) or `user` (declared with `| connector(...)`).
    pub source: String,
}

impl Connector {
    pub fn new(origin: Vec3, axis: Vec3, ref_dir: Vec3, source: &str) -> Self {
        let a = axis.normalized();
        let mut r = ref_dir - a * ref_dir.dot(a);
        if r.len_sq() < 1e-18 {
            r = if a.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
            r = r - a * r.dot(a);
        }
        Self {
            origin: origin.to_array(),
            axis: a.to_array(),
            ref_dir: r.normalized().to_array(),
            source: source.to_string(),
        }
    }
    pub fn o(&self) -> Vec3 {
        Vec3::from_array(self.origin)
    }
    pub fn a(&self) -> Vec3 {
        Vec3::from_array(self.axis)
    }
    pub fn r(&self) -> Vec3 {
        Vec3::from_array(self.ref_dir)
    }
    /// The same frame after a rigid motion `p -> rot(p) + t` (rotation given as a 3×3 row matrix).
    pub fn moved(&self, m: &[[f64; 3]; 3], t: Vec3) -> Self {
        let o = self.o().mul_mat3(m) + t;
        Self {
            origin: o.to_array(),
            axis: self.a().mul_mat3(m).normalized().to_array(),
            ref_dir: self.r().mul_mat3(m).normalized().to_array(),
            source: self.source.clone(),
        }
    }
}

/// An attachment relation, after solving.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RelationRec {
    /// `on`, `flush`, `coaxial`, `through`, `hinge`, `attach`, `on_surface`, `slide`.
    pub kind: String,
    pub part_a: String,
    pub connector_a: String,
    pub part_b: String,
    pub connector_b: String,
    /// Numeric arguments as given (`gap`, `az`, `z`, `depth`, …), model units / degrees.
    pub params: BTreeMap<String, f64>,
    /// A degree of freedom the relation leaves open: origin and unit axis (world, model units).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub free_axis: Option<([f64; 3], [f64; 3])>,
    /// `rotate` (degrees) or `slide` (model units) for the free axis.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub free_kind: Option<String>,
    /// Stated range of the free coordinate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub range: Option<(f64, f64)>,
    /// Whether the parts are meant to touch (`true`) or may interpenetrate (`through`).
    pub contact: String,
    /// Source line of the statement that declared it.
    pub line: usize,
}

/// A named finish with its knob values (0..1) and seed.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FinishSpec {
    pub name: String,
    pub knobs: BTreeMap<String, f64>,
    pub seed: u64,
    /// Colour of a tintable finish (linear RGB), when the program set one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<[f32; 3]>,
}

/// What the model knows about one part beyond its mesh.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PartInfo {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parent: Option<String>,
    /// `world_from_local` of the part's frame: translation then a 3×3 row-major rotation.
    pub frame_t: [f64; 3],
    pub frame_r: [[f64; 3]; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finish: Option<FinishSpec>,
    pub connectors: BTreeMap<String, Connector>,
    /// Source line of the statement that defined the part.
    pub line: usize,
}

/// A declared parameter: value in model units, its unit as written and its allowed range.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParamRec {
    pub value: f64,
    pub unit: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub range: Option<(f64, f64)>,
    pub line: usize,
}

/// A stated liquid capacity of a container part.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CapacityRec {
    /// Volume in model units cubed.
    pub volume: f64,
    /// Fill level (world z, model units); `None` = the lowest spill point.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fill_z: Option<f64>,
    pub line: usize,
}

/// Parts, relations and parameters of a scene.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ModelInfo {
    pub parts: BTreeMap<String, PartInfo>,
    pub relations: Vec<RelationRec>,
    pub params: BTreeMap<String, ParamRec>,
    pub capacities: BTreeMap<String, CapacityRec>,
}

impl ModelInfo {
    pub fn is_empty(&self) -> bool {
        self.parts.is_empty()
            && self.relations.is_empty()
            && self.params.is_empty()
            && self.capacities.is_empty()
    }
    /// Drops everything a statement defining `part` recorded (before it is re-evaluated).
    pub fn forget_part(&mut self, part: &str) {
        self.parts.remove(part);
        self.relations.retain(|r| r.part_a != part);
        self.capacities.remove(part);
    }
    /// JSON sidecar: the structure that travels with the meshes (one entry per part, relations
    /// as data, connectors as frames, parameters with units and ranges).
    pub fn to_json(&self, unit: &str) -> serde_json::Value {
        serde_json::json!({
            "schema": "forma.model/1",
            "unit": unit,
            "parts": self.parts,
            "relations": self.relations,
            "params": self.params,
            "capacities": self.capacities,
        })
    }
}

/// Automatic connectors from a part's bounds: `top`, `bottom`, `center`, `axis`, `+x`, `-x`,
/// `+y`, `-y` (face centres of the box, axis = outward normal; `axis` is the vertical axis
/// through the centre).
pub fn auto_connectors(min: Vec3, max: Vec3) -> BTreeMap<String, Connector> {
    let c = (min + max) * 0.5;
    let mut m = BTreeMap::new();
    let mut put = |n: &str, o: Vec3, a: Vec3, r: Vec3| {
        m.insert(n.to_string(), Connector::new(o, a, r, "auto"));
    };
    put("top", Vec3::new(c.x, c.y, max.z), Vec3::Z, Vec3::X);
    put("bottom", Vec3::new(c.x, c.y, min.z), -Vec3::Z, Vec3::X);
    put("center", c, Vec3::Z, Vec3::X);
    put("axis", Vec3::new(c.x, c.y, min.z), Vec3::Z, Vec3::X);
    put("+x", Vec3::new(max.x, c.y, c.z), Vec3::X, Vec3::Z);
    put("-x", Vec3::new(min.x, c.y, c.z), -Vec3::X, Vec3::Z);
    put("+y", Vec3::new(c.x, max.y, c.z), Vec3::Y, Vec3::Z);
    put("-y", Vec3::new(c.x, min.y, c.z), -Vec3::Y, Vec3::Z);
    m
}

/// 3×3 rotation helpers (column-vector convention of [`Vec3::mul_mat3`]: `v' = M·v`).
pub type Mat3 = [[f64; 3]; 3];

pub const IDENTITY: Mat3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// `a·b` (apply `b` first, then `a`).
pub fn mat_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut r = [[0.0; 3]; 3];
    for (i, row) in r.iter_mut().enumerate() {
        for (j, x) in row.iter_mut().enumerate() {
            *x = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    r
}

fn mat_from_cols(c0: Vec3, c1: Vec3, c2: Vec3) -> Mat3 {
    [[c0.x, c1.x, c2.x], [c0.y, c1.y, c2.y], [c0.z, c1.z, c2.z]]
}

fn transpose(m: &Mat3) -> Mat3 {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

/// The rotation taking frame (axis `a_from`, reference `r_from`) onto (`a_to`, `r_to`).
/// References are made perpendicular to their axes first.
pub fn rot_align(a_from: Vec3, r_from: Vec3, a_to: Vec3, r_to: Vec3) -> Mat3 {
    let f = Connector::new(Vec3::ZERO, a_from, r_from, "");
    let t = Connector::new(Vec3::ZERO, a_to, r_to, "");
    let s = mat_from_cols(f.a(), f.r(), f.a().cross(f.r()));
    let d = mat_from_cols(t.a(), t.r(), t.a().cross(t.r()));
    mat_mul(&d, &transpose(&s))
}

/// The smallest rotation taking unit direction `a` onto unit direction `b`.
pub fn rot_between(a: Vec3, b: Vec3) -> Mat3 {
    let (a, b) = (a.normalized(), b.normalized());
    let c = a.dot(b);
    if c > 1.0 - 1e-12 {
        return IDENTITY;
    }
    if c < -1.0 + 1e-12 {
        let p = if a.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        let axis = a.cross(p).normalized();
        return rot_axis_deg(axis, 180.0);
    }
    let axis = a.cross(b).normalized();
    rot_axis_deg(axis, c.clamp(-1.0, 1.0).acos().to_degrees())
}

/// Rotation by `deg` about the unit `axis` through the origin (right-hand rule).
pub fn rot_axis_deg(axis: Vec3, deg: f64) -> Mat3 {
    let k = axis.normalized();
    let (s, c) = deg.to_radians().sin_cos();
    let v = 1.0 - c;
    [
        [
            c + k.x * k.x * v,
            k.x * k.y * v - k.z * s,
            k.x * k.z * v + k.y * s,
        ],
        [
            k.y * k.x * v + k.z * s,
            c + k.y * k.y * v,
            k.y * k.z * v - k.x * s,
        ],
        [
            k.z * k.x * v - k.y * s,
            k.z * k.y * v + k.x * s,
            c + k.z * k.z * v,
        ],
    ]
}

/// Farthest intersection of the ray `o + s·d` (s > 0) with the mesh: the outer surface seen
/// from inside a hollow body. Returns the point and the face's outward normal.
pub fn ray_far_hit(mesh: &crate::PolyMesh, o: Vec3, d: Vec3) -> Option<(Vec3, Vec3)> {
    let d = d.normalized();
    let mut best: Option<(f64, Vec3, Vec3)> = None;
    for f in &mesh.faces {
        let n = f.verts.len();
        if n < 3 {
            continue;
        }
        let p0 = mesh.verts[f.verts[0]];
        for k in 1..n - 1 {
            let (p1, p2) = (mesh.verts[f.verts[k]], mesh.verts[f.verts[k + 1]]);
            let (e1, e2) = (p1 - p0, p2 - p0);
            let h = d.cross(e2);
            let det = e1.dot(h);
            if det.abs() < 1e-14 {
                continue;
            }
            let inv = 1.0 / det;
            let sv = o - p0;
            let u = sv.dot(h) * inv;
            if !(-1e-9..=1.0 + 1e-9).contains(&u) {
                continue;
            }
            let q = sv.cross(e1);
            let v = d.dot(q) * inv;
            if v < -1e-9 || u + v > 1.0 + 1e-9 {
                continue;
            }
            let s = e2.dot(q) * inv;
            if s > 1e-12 && best.as_ref().is_none_or(|b| s > b.0) {
                let nrm = e1.cross(e2).normalized();
                best = Some((s, o + d * s, nrm));
            }
        }
    }
    best.map(|(_, p, n)| (p, n))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn align_maps_frames() {
        let m = rot_align(Vec3::Z, Vec3::X, -Vec3::X, Vec3::Y);
        let a = Vec3::Z.mul_mat3(&m);
        let r = Vec3::X.mul_mat3(&m);
        assert!((a - (-Vec3::X)).len() < 1e-12 && (r - Vec3::Y).len() < 1e-12);
        let b = rot_between(Vec3::Z, Vec3::Y);
        assert!((Vec3::Z.mul_mat3(&b) - Vec3::Y).len() < 1e-12);
        let q = rot_axis_deg(Vec3::Z, 90.0);
        assert!((Vec3::X.mul_mat3(&q) - Vec3::Y).len() < 1e-12);
        let c = mat_mul(&q, &q);
        assert!((Vec3::X.mul_mat3(&c) + Vec3::X).len() < 1e-12);
    }
}
