//! An asset scene: an optional room (floor, four walls, a door) and named instances of
//! library assets at rest poses. Persisted as JSON; rebuilt into a [`World`] for physics.
//!
//! Frames: the room floor top is z = 0; the room spans x ∈ [−w/2, w/2], y ∈ [−d/2, d/2];
//! `wall_n` is the inner face y = +d/2, `wall_s` y = −d/2, `wall_e` x = +w/2, `wall_w`
//! x = −w/2. An instance pose is `world_from_asset` (asset frame: base centred on the
//! origin, Z up, front −Y).

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use rapier3d_f64::parry::query::PointQuery;
use rapier3d_f64::parry::shape::TriMesh;
use serde::{Deserialize, Serialize};

use super::body::{asset_body, static_box};
use super::record::{self, AssetRecord};
use super::voxel::{Grid, INTERIOR, SURFACE};
use crate::math::{Pose, Quat, V3};
use crate::types::{BodyKind, TriMeshData, World, WorldRules};
use crate::{Result, WorldError};

pub const SCENE_SCHEMA: &str = "forma.asset_scene/1";
pub const SCENE_FILE: &str = "asset_scene.json";

/// Wall thickness of generated rooms, metres.
pub const WALL_T: f64 = 0.1;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Door {
    /// `n`, `e`, `s` or `w`.
    pub wall: String,
    /// Offset of the door centre along the wall from the wall centre, metres.
    pub offset: f64,
    pub width: f64,
    pub height: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Room {
    pub w: f64,
    pub d: f64,
    pub h: f64,
    #[serde(default)]
    pub doors: Vec<Door>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Item {
    pub name: String,
    pub asset: String,
    /// `[x, y, z, qx, qy, qz, qw]`, `world_from_asset`.
    pub pose: [f64; 7],
    /// Rest pose used (`default`, `p1`, …).
    pub rest: String,
    /// The statement that placed it.
    pub how: String,
    /// Support it rests on (`floor`, `item`, `item.surface`), and whether `inside`.
    #[serde(default)]
    pub support: String,
    #[serde(default)]
    pub inside: bool,
    /// Wall it was put against and the requested gap, metres.
    #[serde(default)]
    pub against_wall: Option<(String, f64)>,
    /// Horizontal drift while settling, metres.
    #[serde(default)]
    pub drift: f64,
    /// Why it was settled by simulation (its geometric rest was not statically stable);
    /// `None` = placed statically, no simulation.
    #[serde(default)]
    pub settled: Option<String>,
    /// Relations the statement asked for, re-verified on the final pose.
    #[serde(default)]
    pub rel: Rel,
}

/// Relations of an item besides its support and wall (see `place::relation_errors`).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Rel {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub facing: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub near: Option<(String, f64)>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub centred: bool,
    /// Previous member of the row, centre-to-centre pitch (m), direction (x, y).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub row_after: Option<(String, f64, [f64; 2])>,
}

impl Item {
    pub fn pose(&self) -> Pose {
        let p = self.pose;
        Pose::from_parts(
            V3::new(p[0], p[1], p[2]),
            Quat::from_xyzw(p[3], p[4], p[5], p[6]).normalize(),
        )
    }
}

pub fn pose_arr(p: &Pose) -> [f64; 7] {
    let (t, q) = (p.translation, p.rotation);
    let r = |x: f64| record::r(x, 7);
    [r(t.x), r(t.y), r(t.z), r(q.x), r(q.y), r(q.z), r(q.w)]
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Scene {
    pub schema: String,
    pub room: Option<Room>,
    pub items: Vec<Item>,
    pub rev: u32,
}

impl Default for Scene {
    fn default() -> Self {
        Scene {
            schema: SCENE_SCHEMA.into(),
            room: None,
            items: Vec::new(),
            rev: 0,
        }
    }
}

impl Scene {
    pub fn load(dir: &Path) -> Result<Self> {
        let p = dir.join(SCENE_FILE);
        if !p.exists() {
            return Ok(Scene::default());
        }
        let s: Scene = serde_json::from_slice(&std::fs::read(&p)?)?;
        if s.schema != SCENE_SCHEMA {
            return Err(WorldError::Invalid(format!(
                "{}: schema {}",
                p.display(),
                s.schema
            )));
        }
        Ok(s)
    }

    pub fn save(&self, dir: &Path) -> Result<()> {
        std::fs::create_dir_all(dir)?;
        let mut t = serde_json::to_string_pretty(self)?;
        t.push('\n');
        std::fs::write(dir.join(SCENE_FILE), t)?;
        Ok(())
    }

    pub fn item(&self, name: &str) -> Option<&Item> {
        self.items.iter().find(|i| i.name == name)
    }
}

/// Measured geometry of one asset, kept in memory.
pub struct AssetGeom {
    pub rec: AssetRecord,
    pub mesh: Arc<TriMeshData>,
    pub tri: TriMesh,
    pub normals: Vec<V3>,
    pub grid: Grid,
    /// Convex-hull points (the settling proxy: contains the mesh, so the mesh can never
    /// sink into a support the hull rests on).
    pub hull: Vec<V3>,
}

impl AssetGeom {
    /// Signed penetration depth of a local point inside this asset's solid: distance to the
    /// surface when the point is inside the voxel solid's interior, or in its surface band,
    /// behind the closest face and with winding number > ½; 0 otherwise.
    pub fn depth(&self, p: V3) -> f64 {
        let g = &self.grid;
        let q = (p - g.lo) / g.h;
        if q.x < 0.0 || q.y < 0.0 || q.z < 0.0 {
            return 0.0;
        }
        let (x, y, z) = (q.x as usize, q.y as usize, q.z as usize);
        if x >= g.n[0] || y >= g.n[1] || z >= g.n[2] {
            return 0.0;
        }
        let c = g.cell[g.idx(x, y, z)];
        if c != SURFACE && c != INTERIOR {
            return 0.0;
        }
        let (proj, feat) = self.tri.project_local_point_and_get_feature(p);
        let d = (proj.point - p).length();
        if c == INTERIOR {
            return d;
        }
        let tri = match feat {
            rapier3d_f64::parry::shape::FeatureId::Face(i) => {
                i as usize % self.normals.len().max(1)
            }
            _ => {
                // Edge or vertex: decide by the nearest triangle found by a tiny offset.
                let pr = self
                    .tri
                    .project_local_point_and_get_feature(p + V3::splat(1e-7))
                    .1;
                match pr {
                    rapier3d_f64::parry::shape::FeatureId::Face(i) => {
                        i as usize % self.normals.len().max(1)
                    }
                    _ => return 0.0,
                }
            }
        };
        let n = self.normals.get(tri).copied().unwrap_or(V3::ZERO);
        // Behind the nearest face: confirm with the generalized winding number, which is
        // robust to duplicated or oppositely wound faces (double-sided shelf tops) that make
        // the nearest-face normal ambiguous.
        if (p - proj.point).dot(n) < 0.0 && self.winding(p) > 0.5 {
            d
        } else {
            0.0
        }
    }

    /// Generalized winding number of the mesh at `p` (Jacobson et al. 2013): the sum of the
    /// signed solid angles of all triangles over 4π (≈ 1 inside a closed solid, ≈ 0 outside).
    pub fn winding(&self, p: V3) -> f64 {
        let v = &self.mesh.verts;
        let mut w = 0.0;
        for t in &self.mesh.tris {
            let a = v[t[0] as usize] - p;
            let b = v[t[1] as usize] - p;
            let c = v[t[2] as usize] - p;
            let (la, lb, lc) = (a.length(), b.length(), c.length());
            let num = a.dot(b.cross(c));
            let den = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
            w += 2.0 * libm::atan2(num, den);
        }
        w / (4.0 * std::f64::consts::PI)
    }
}

/// The library on disk plus an in-memory cache of geometry.
pub struct Library {
    pub dir: PathBuf,
    recs: HashMap<String, AssetRecord>,
    geoms: HashMap<String, Arc<AssetGeom>>,
}

impl Library {
    pub fn open(dir: &Path) -> Self {
        Library {
            dir: dir.to_path_buf(),
            recs: HashMap::new(),
            geoms: HashMap::new(),
        }
    }

    pub fn record(&mut self, id: &str) -> Result<&AssetRecord> {
        if !self.recs.contains_key(id) {
            let p = self.dir.join(format!("{id}.json"));
            let r = record::read(&p).map_err(|_| WorldError::NotFound(format!("asset {id}")))?;
            self.recs.insert(id.to_string(), r);
        }
        self.recs
            .get(id)
            .ok_or_else(|| WorldError::NotFound(format!("asset {id}")))
    }

    pub fn geom(&mut self, id: &str) -> Result<Arc<AssetGeom>> {
        if let Some(g) = self.geoms.get(id) {
            return Ok(Arc::clone(g));
        }
        let rec = self.record(id)?.clone();
        let (verts, tris) = record::read_mesh(&self.dir.join(format!("{id}.mesh")))?;
        let tri = TriMesh::new(verts.clone(), tris.clone())
            .map_err(|e| WorldError::Invalid(format!("{id}: {e:?}")))?;
        let normals = tris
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
        let mut grid = Grid::surface(&verts, &tris)
            .ok_or_else(|| WorldError::Invalid(format!("{id}: empty mesh")))?;
        grid.fill();
        let hull = crate::world::mass::hull_integrals(&verts)
            .map(|h| h.1)
            .unwrap_or_else(|| verts.clone());
        let g = Arc::new(AssetGeom {
            rec,
            mesh: Arc::new(TriMeshData {
                verts,
                tris,
                watertight: false,
            }),
            tri,
            normals,
            grid,
            hull,
        });
        self.geoms.insert(id.to_string(), Arc::clone(&g));
        Ok(g)
    }
}

/// Room statics: floor and four walls (doors are openings in the wall boxes).
pub fn room_bodies(room: &Room) -> Vec<crate::types::Body> {
    let (hw, hd, h, t) = (room.w * 0.5, room.d * 0.5, room.h, WALL_T);
    let mut out = vec![static_box(
        "floor",
        V3::new(-hw - t, -hd - t, -t),
        V3::new(hw + t, hd + t, 0.0),
        "wood",
    )];
    let walls = [
        (
            "wall_n",
            V3::new(-hw - t, hd, 0.0),
            V3::new(hw + t, hd + t, h),
        ),
        (
            "wall_s",
            V3::new(-hw - t, -hd - t, 0.0),
            V3::new(hw + t, -hd, h),
        ),
        ("wall_e", V3::new(hw, -hd, 0.0), V3::new(hw + t, hd, h)),
        ("wall_w", V3::new(-hw - t, -hd, 0.0), V3::new(-hw, hd, h)),
    ];
    for (name, lo, hi) in walls {
        let side = &name[5..];
        let doors: Vec<&Door> = room.doors.iter().filter(|d| d.wall == side).collect();
        if doors.is_empty() {
            out.push(static_box(name, lo, hi, "concrete"));
            continue;
        }
        // Split the wall around each door (along x for n/s, along y for e/w).
        let along_x = side == "n" || side == "s";
        let (a0, a1) = if along_x { (lo.x, hi.x) } else { (lo.y, hi.y) };
        let mut cuts: Vec<(f64, f64, f64)> = doors
            .iter()
            .map(|d| (d.offset - d.width * 0.5, d.offset + d.width * 0.5, d.height))
            .collect();
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut start = a0;
        let mut k = 0;
        let mk = |s: f64, e: f64, z0: f64, z1: f64| {
            if along_x {
                (V3::new(s, lo.y, z0), V3::new(e, hi.y, z1))
            } else {
                (V3::new(lo.x, s, z0), V3::new(hi.x, e, z1))
            }
        };
        for (c0, c1, dh) in cuts {
            if c0 > start {
                let (l, u) = mk(start, c0, 0.0, h);
                out.push(static_box(&format!("{name}_{k}"), l, u, "concrete"));
                k += 1;
            }
            if dh < h {
                let (l, u) = mk(c0, c1, dh, h);
                out.push(static_box(&format!("{name}_{k}"), l, u, "concrete"));
                k += 1;
            }
            start = c1;
        }
        if start < a1 {
            let (l, u) = mk(start, a1, 0.0, h);
            out.push(static_box(&format!("{name}_{k}"), l, u, "concrete"));
        }
    }
    out
}

/// Builds the physics world: room statics, items static (exact triangles) except those in
/// `dynamic`, which use their convex hull.
pub fn world_of(scene: &Scene, lib: &mut Library, dynamic: &[&str]) -> Result<World> {
    let mut bodies = Vec::new();
    if let Some(r) = &scene.room {
        bodies.extend(room_bodies(r));
    } else {
        bodies.push(static_box(
            "floor",
            V3::new(-50.0, -50.0, -0.1),
            V3::new(50.0, 50.0, 0.0),
            "wood",
        ));
    }
    for it in &scene.items {
        let g = lib.geom(&it.asset)?;
        let dynamic_item = dynamic.contains(&it.name.as_str());
        let mut b = asset_body(
            &it.name,
            &g.rec,
            Arc::clone(&g.mesh),
            it.pose(),
            if dynamic_item {
                BodyKind::Dynamic
            } else {
                BodyKind::Static
            },
        );
        if dynamic_item {
            b.collider = crate::types::ColliderShape::Convex {
                points: g.hull.clone(),
            };
        }
        bodies.push(b);
    }
    Ok(World {
        rules: WorldRules::default(),
        bodies,
        characters: Vec::new(),
        fps: 24.0,
        frame_start: 1,
    })
}

/// Deepest mutual penetration between two placed assets, metres (vertex-sampled, both
/// ways; see [`AssetGeom::depth`]).
pub fn penetration(a: &AssetGeom, pa: &Pose, b: &AssetGeom, pb: &Pose) -> f64 {
    let one = |x: &AssetGeom, px: &Pose, y: &AssetGeom, py: &Pose| {
        let inv = py.inverse();
        let (lo, hi) = crate::world::aabb(
            &y.mesh
                .verts
                .iter()
                .map(|v| py.transform_point(*v))
                .collect::<Vec<_>>(),
        )
        .unwrap_or((V3::ZERO, V3::ZERO));
        let mut best = 0.0f64;
        for v in &x.mesh.verts {
            let w = px.transform_point(*v);
            if w.x < lo.x || w.y < lo.y || w.z < lo.z || w.x > hi.x || w.y > hi.y || w.z > hi.z {
                continue;
            }
            best = best.max(y.depth(inv.transform_point(w)));
        }
        best
    };
    one(a, pa, b, pb).max(one(b, pb, a, pa))
}
