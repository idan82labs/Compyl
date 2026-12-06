//! The collision pass: filtering exactly as MuJoCo 4.1's `mj_collision`, a sweep-and-prune
//! broadphase, narrowphase dispatch in MuJoCo's geom-type order, and contact parameters.

use crate::boxes;
use crate::broadphase::Sap;
use crate::contact::{Contact, ContactKey, PreContact};
use crate::convex::ConvexOptions;
use crate::manifold;
use crate::math::{add, col, dot, make_frame, mul_mv, mul_quat, quat2mat, sqrt, sub, Quat, M3, V3};
use crate::mesh::{read_vertices, ConvexHull};
use crate::params::{clamp_friction, mix, FricMix, GeomParams, SolMix};
use crate::primitive::{self, GeomFrame};
use crate::shape::Shape;
use crate::CollideError;
use forma_dyn::geom::GeomType;
use forma_dyn::{Data, Model};
use std::sync::Arc;

/// Options that MuJoCo keeps in `mjOption` and the dynamics model does not carry.
#[derive(Clone, Copy, Debug)]
pub struct CollideOptions {
    /// MuJoCo's `filterparent` flag (default on): skip contacts between a body and its parent
    /// (after welding), except with the world.
    pub filterparent: bool,
    pub solmix: SolMix,
    pub fricmix: FricMix,
    /// MuJoCo's `multiccd` (default on): multi-point manifolds for convex pairs with faces.
    pub multiccd: bool,
    pub convex: ConvexOptions,
    /// Manifold construction (default: [`crate::patch::ManifoldMode::Auto`], closed-form
    /// patches where they exist; `Reference` reproduces MuJoCo's manifolds exactly).
    pub manifold: crate::patch::ManifoldMode,
    /// MuJoCo's box–box face preference (see [`crate::boxes::box_box`]): `true` is
    /// bit-identical to MuJoCo, `false` (default) reports the exact separating-axis depth.
    pub box_face_override: bool,
}

impl CollideOptions {
    /// MuJoCo's manifolds, reproduced exactly (every other option at its default).
    pub fn reference() -> Self {
        CollideOptions {
            manifold: crate::patch::ManifoldMode::Reference,
            ..Self::default()
        }
    }
    /// Fast mode: convex pairs certified to 1e-9 m instead of 1e-12 m.
    pub fn fast() -> Self {
        CollideOptions {
            convex: ConvexOptions::fast(),
            ..Self::default()
        }
    }
}

impl Default for CollideOptions {
    fn default() -> Self {
        CollideOptions {
            filterparent: true,
            solmix: SolMix::Average,
            fricmix: FricMix::Max,
            multiccd: true,
            convex: ConvexOptions::default(),
            manifold: crate::patch::ManifoldMode::Auto,
            box_face_override: false,
        }
    }
}

/// A geom as the collision layer sees it.
#[derive(Clone, Debug)]
pub struct CGeom {
    pub shape: Shape,
    pub body: usize,
    /// Pose in the body frame.
    pub pos: V3,
    pub quat: Quat,
    pub contype: i32,
    pub conaffinity: i32,
    pub params: GeomParams,
    pub margin: f64,
    pub gap: f64,
}

/// An explicit pair, resolved.
#[derive(Clone, Debug)]
pub struct CPair {
    pub geom1: usize,
    pub geom2: usize,
    pub signature: u32,
    pub condim: usize,
    pub friction: [f64; 5],
    pub solref: [f64; 2],
    pub solreffriction: [f64; 2],
    pub solimp: [f64; 5],
    pub margin: f64,
    pub gap: f64,
}

/// A candidate geom pair (MuJoCo order: `geom1` has the smaller type).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Candidate {
    pub geom1: usize,
    pub geom2: usize,
    /// Index into the explicit pairs, or `None` for a dynamic pair.
    pub pair: Option<usize>,
}

/// Counters of the last pass.
#[derive(Clone, Copy, Debug, Default)]
pub struct PassStats {
    pub sap_tests: usize,
    pub body_pairs: usize,
    pub geom_pairs_tested: usize,
    pub narrow_calls: usize,
    pub contacts: usize,
}

/// The collision layer for one model: geometry, filters and per-pass scratch.
#[derive(Clone)]
pub struct Collider {
    pub geoms: Vec<CGeom>,
    pub pairs: Vec<CPair>,
    pub opts: CollideOptions,
    /// MuJoCo's `contact` or `constraint` disable flag: no collision at all.
    disabled: bool,
    nbody: usize,
    body_geoms: Vec<(usize, usize)>,
    weld: Vec<usize>,
    weldparent: Vec<usize>,
    welddof: Vec<usize>,
    excludes: Vec<u32>,
    // per-pass world poses
    pub geom_xpos: Vec<V3>,
    pub geom_xmat: Vec<M3>,
    geom_lo: Vec<V3>,
    geom_hi: Vec<V3>,
    // broadphase proxies: (body, first geom, geom count)
    proxies: Vec<(usize, usize, usize)>,
    always: Vec<usize>,
    proxy_lo: Vec<V3>,
    proxy_hi: Vec<V3>,
    sap: Sap,
    sap_out: Vec<(u32, u32)>,
    cand: Vec<(u32, usize, usize)>,
    cand_raw: Vec<(u32, usize, usize)>,
    pre: Vec<PreContact>,
    pub stats: PassStats,
}

/// Body pose → geom pose as MuJoCo's `mj_kinematics`: position `xpos + xmat·pos`, rotation
/// from the quaternion product `xquat ⊗ quat`.
pub fn geom_pose(xpos: &V3, xmat: &M3, xquat: &Quat, pos: &V3, quat: &Quat) -> (V3, M3) {
    (
        add(&mul_mv(xmat, pos), xpos),
        quat2mat(&mul_quat(xquat, quat)),
    )
}

impl Collider {
    /// Build from a dynamics model, reading mesh files for mesh geoms.
    pub fn new(model: &Model, opts: CollideOptions) -> Result<Collider, CollideError> {
        let mut hulls: Vec<Option<Arc<ConvexHull>>> = vec![None; model.meshes.len()];
        for g in &model.geoms {
            if g.gtype == GeomType::Mesh {
                let mi = g
                    .mesh
                    .ok_or_else(|| CollideError::Invalid("mesh geom without mesh".into()))?;
                if hulls[mi].is_none() {
                    let asset = &model.meshes[mi];
                    let mut v = read_vertices(&asset.file)?;
                    for p in &mut v {
                        for c in 0..3 {
                            p[c] *= asset.scale[c];
                        }
                    }
                    if asset.maxhullvert >= 0 {
                        return Err(CollideError::Unsupported(format!(
                            "mesh '{}': maxhullvert (a reduced hull) is not implemented",
                            asset.name
                        )));
                    }
                    let h = ConvexHull::new(&v)
                        .map_err(|e| CollideError::Mesh(format!("mesh '{}': {e}", asset.name)))?;
                    hulls[mi] = Some(Arc::new(h));
                }
            }
        }
        Self::with_hulls(model, &hulls, opts)
    }

    /// Build with mesh hulls supplied by the caller (index = `Model::meshes`); used to collide
    /// with exactly the vertices another engine uses.
    pub fn with_hulls(
        model: &Model,
        hulls: &[Option<Arc<ConvexHull>>],
        opts: CollideOptions,
    ) -> Result<Collider, CollideError> {
        let nbody = model.nbody();
        let mut geoms = Vec::with_capacity(model.geoms.len());
        for (i, g) in model.geoms.iter().enumerate() {
            let shape = match g.gtype {
                GeomType::Plane => Shape::Plane,
                GeomType::Sphere => Shape::Sphere { radius: g.size[0] },
                GeomType::Capsule => Shape::Capsule {
                    radius: g.size[0],
                    half_length: g.size[1],
                },
                GeomType::Ellipsoid => Shape::Ellipsoid { radii: g.size },
                GeomType::Cylinder => Shape::Cylinder {
                    radius: g.size[0],
                    half_length: g.size[1],
                },
                GeomType::Box => Shape::Box { half: g.size },
                GeomType::Mesh => {
                    let mi = g
                        .mesh
                        .ok_or_else(|| CollideError::Invalid(format!("geom {i}: mesh index")))?;
                    let h = hulls.get(mi).and_then(|h| h.clone()).ok_or_else(|| {
                        CollideError::Invalid(format!("geom {i}: no hull for mesh {mi}"))
                    })?;
                    Shape::Convex(h)
                }
            };
            geoms.push(CGeom {
                shape,
                body: g.body,
                pos: g.pos,
                quat: g.quat,
                contype: g.contype,
                conaffinity: g.conaffinity,
                params: GeomParams {
                    priority: g.priority,
                    condim: g.condim,
                    friction: g.friction,
                    solref: g.solref,
                    solimp: g.solimp,
                },
                margin: g.margin,
                gap: g.gap,
            });
        }
        // weld structure: a body without joints is welded to its parent
        let mut weld = vec![0usize; nbody];
        for b in 1..nbody {
            weld[b] = if model.bodies[b].jntnum > 0 {
                b
            } else {
                weld[model.bodies[b].parent]
            };
        }
        let weldparent: Vec<usize> = (0..nbody)
            .map(|b| weld[model.bodies[weld[b]].parent])
            .collect();
        let welddof: Vec<usize> = (0..nbody).map(|b| model.bodies[weld[b]].dofnum).collect();
        let pairs = model
            .contact_pairs
            .iter()
            .map(|p| {
                let (condim, friction, solref, solreffriction, solimp, margin, gap) = p.resolved();
                let (b1, b2) = (model.geoms[p.geom1].body, model.geoms[p.geom2].body);
                CPair {
                    geom1: p.geom1,
                    geom2: p.geom2,
                    signature: ((b1 as u32) << 16) + b2 as u32,
                    condim,
                    friction,
                    solref,
                    solreffriction,
                    solimp,
                    margin,
                    gap,
                }
            })
            .collect();
        let mut excludes: Vec<u32> = model
            .contact_excludes
            .iter()
            .map(|e| ((e.body1 as u32) << 16) + e.body2 as u32)
            .collect();
        excludes.sort_unstable();
        let ng = geoms.len();
        // the model's own flags (MuJoCo's `opt.disableflags`, `opt.solmix`, `opt.fricmix`)
        let d = &model.opt.disable;
        let opts = CollideOptions {
            filterparent: !d.filterparent,
            multiccd: !d.multiccd,
            solmix: if model.opt.solmix == forma_dyn::model::SOLMIX_SERIES {
                SolMix::Series
            } else {
                SolMix::Average
            },
            fricmix: match model.opt.fricmix {
                forma_dyn::model::FRICMIX_GEOMETRIC => FricMix::Geometric,
                forma_dyn::model::FRICMIX_MIN => FricMix::Min,
                _ => FricMix::Max,
            },
            ..opts
        };
        let mut c = Collider {
            geoms,
            pairs,
            opts,
            disabled: d.contact || d.constraint,
            nbody,
            body_geoms: model.body_geoms.clone(),
            weld,
            weldparent,
            welddof,
            excludes,
            geom_xpos: vec![[0.0; 3]; ng],
            geom_xmat: vec![crate::math::IDENTITY; ng],
            geom_lo: vec![[0.0; 3]; ng],
            geom_hi: vec![[0.0; 3]; ng],
            proxies: Vec::new(),
            always: Vec::new(),
            proxy_lo: Vec::new(),
            proxy_hi: Vec::new(),
            sap: Sap::default(),
            sap_out: Vec::new(),
            cand: Vec::new(),
            cand_raw: Vec::new(),
            pre: vec![PreContact::default(); 64],
            stats: PassStats::default(),
        };
        c.build_proxies();
        Ok(c)
    }

    fn geom_collidable(&self, g: usize) -> bool {
        self.geoms[g].contype != 0 || self.geoms[g].conaffinity != 0
    }

    fn build_proxies(&mut self) {
        self.proxies.clear();
        self.always.clear();
        for b in 0..self.nbody {
            let (adr, num) = self.body_geoms[b];
            let coll: Vec<usize> = (adr..adr + num)
                .filter(|&g| self.geom_collidable(g))
                .collect();
            if coll.is_empty() {
                continue;
            }
            let unbounded = coll
                .iter()
                .any(|&g| self.geoms[g].shape.local_aabb().is_none());
            let is_static = self.welddof[b] == 0;
            if is_static {
                // static geometry: one proxy per bounded geom; unbounded geoms always collide
                for &g in &coll {
                    if self.geoms[g].shape.local_aabb().is_none() {
                        self.always.push(self.proxies.len());
                    }
                    self.proxies.push((b, g, 1));
                }
            } else {
                if unbounded {
                    self.always.push(self.proxies.len());
                }
                self.proxies.push((b, adr, num));
            }
        }
    }

    /// Set geom world poses from body poses (`xpos`, `xquat`, `xmat` per body).
    pub fn set_body_poses(&mut self, xpos: &[V3], xquat: &[Quat], xmat: &[M3]) {
        for (i, g) in self.geoms.iter().enumerate() {
            let (p, m) = geom_pose(
                &xpos[g.body],
                &xmat[g.body],
                &xquat[g.body],
                &g.pos,
                &g.quat,
            );
            self.geom_xpos[i] = p;
            self.geom_xmat[i] = m;
        }
        self.update_bounds();
    }

    /// Set geom world poses from forward kinematics (`Data::xpos`, `xquat`, `xmat`).
    pub fn update(&mut self, d: &Data) {
        self.set_body_poses(&d.xpos, &d.xquat, &d.xmat);
    }

    /// Set geom world poses directly (e.g. MuJoCo's `geom_xpos`, `geom_xmat`).
    pub fn set_geom_poses(&mut self, xpos: &[V3], xmat: &[M3]) {
        self.geom_xpos.copy_from_slice(xpos);
        self.geom_xmat.copy_from_slice(xmat);
        self.update_bounds();
    }

    fn update_bounds(&mut self) {
        for i in 0..self.geoms.len() {
            let g = &self.geoms[i];
            let infl = g.margin + g.gap;
            let m = &self.geom_xmat[i];
            let p = &self.geom_xpos[i];
            let (c, h) = match &g.shape {
                Shape::Plane | Shape::HeightField(_) | Shape::Sdf(_) => {
                    self.geom_lo[i] = [f64::NEG_INFINITY; 3];
                    self.geom_hi[i] = [f64::INFINITY; 3];
                    continue;
                }
                Shape::Sphere { radius } => (*p, [*radius; 3]),
                Shape::Capsule {
                    radius,
                    half_length,
                } => {
                    let a = col(m, 2);
                    (
                        *p,
                        [
                            a[0].abs() * half_length + radius,
                            a[1].abs() * half_length + radius,
                            a[2].abs() * half_length + radius,
                        ],
                    )
                }
                Shape::Cylinder {
                    radius,
                    half_length,
                } => {
                    let a = col(m, 2);
                    let f = |x: f64| x.abs() * half_length + radius * sqrt((1.0 - x * x).max(0.0));
                    (*p, [f(a[0]), f(a[1]), f(a[2])])
                }
                Shape::Ellipsoid { radii } => {
                    let mut h = [0.0; 3];
                    for r in 0..3 {
                        let s = (m[3 * r] * radii[0]).powi(2)
                            + (m[3 * r + 1] * radii[1]).powi(2)
                            + (m[3 * r + 2] * radii[2]).powi(2);
                        h[r] = sqrt(s);
                    }
                    (*p, h)
                }
                Shape::Box { half } => (*p, abs_rot(m, half)),
                Shape::Convex(hull) => (add(&mul_mv(m, &hull.aabb.0), p), abs_rot(m, &hull.aabb.1)),
                Shape::Poly(poly) => {
                    let (c, h) = poly.aabb();
                    (add(&mul_mv(m, &c), p), abs_rot(m, &h))
                }
            };
            for k in 0..3 {
                // a relative pad of a few ulps keeps the bounds conservative under rounding
                let hk = h[k] + infl + 1e-12 * (h[k] + c[k].abs());
                self.geom_lo[i][k] = c[k] - hk;
                self.geom_hi[i][k] = c[k] + hk;
            }
        }
    }

    /// MuJoCo's `filterBodyPair` (1: discard). `b1 != b2` are body indices.
    pub fn filter_body_pair(&self, b1: usize, b2: usize) -> bool {
        let (w1, w2) = (self.weld[b1], self.weld[b2]);
        if w1 == w2 {
            return true;
        }
        if self.welddof[b1] == 0 && self.welddof[b2] == 0 {
            return true;
        }
        if self.opts.filterparent && w1 != 0 && w2 != 0 {
            let (p1, p2) = (self.weldparent[b1], self.weldparent[b2]);
            if w1 == p2 || w2 == p1 {
                return true;
            }
        }
        false
    }

    fn excluded(&self, sig: u32) -> bool {
        self.excludes.binary_search(&sig).is_ok()
    }

    fn bitmask_ok(&self, g1: usize, g2: usize) -> bool {
        let (a, b) = (&self.geoms[g1], &self.geoms[g2]);
        (a.contype & b.conaffinity) != 0 || (b.contype & a.conaffinity) != 0
    }

    fn has_function(&self, g1: usize, g2: usize) -> bool {
        let (r1, r2) = (
            self.geoms[g1].shape.type_rank(),
            self.geoms[g2].shape.type_rank(),
        );
        // planes and height fields never collide with each other (no reference function)
        !(r1 <= 1 && r2 <= 1)
    }

    fn pair_merged(&self, g1: usize, g2: usize, sig: u32) -> bool {
        self.pairs.iter().any(|p| {
            p.signature == sig
                && ((p.geom1 == g1 && p.geom2 == g2) || (p.geom1 == g2 && p.geom2 == g1))
        })
    }

    fn order(&self, g1: usize, g2: usize) -> (usize, usize) {
        if self.geoms[g1].shape.type_rank() > self.geoms[g2].shape.type_rank() {
            (g2, g1)
        } else {
            (g1, g2)
        }
    }

    /// Every geom pair that can ever produce a contact under the model's filters (pose
    /// independent): explicit pairs, then dynamic pairs, each in MuJoCo's geom order.
    pub fn candidate_pairs_all(&self) -> Vec<Candidate> {
        let mut out = Vec::new();
        for (k, p) in self.pairs.iter().enumerate() {
            if self.has_function(p.geom1, p.geom2) {
                let (a, b) = self.order(p.geom1, p.geom2);
                out.push(Candidate {
                    geom1: a,
                    geom2: b,
                    pair: Some(k),
                });
            }
        }
        for b1 in 0..self.nbody {
            for b2 in b1 + 1..self.nbody {
                let sig = ((b1 as u32) << 16) + b2 as u32;
                if self.filter_body_pair(b1, b2) || self.excluded(sig) {
                    continue;
                }
                let (a1, n1) = self.body_geoms[b1];
                let (a2, n2) = self.body_geoms[b2];
                for g1 in a1..a1 + n1 {
                    for g2 in a2..a2 + n2 {
                        if self.dynamic_ok(g1, g2, sig) {
                            let (a, b) = self.order(g1, g2);
                            out.push(Candidate {
                                geom1: a,
                                geom2: b,
                                pair: None,
                            });
                        }
                    }
                }
            }
        }
        out
    }

    fn dynamic_ok(&self, g1: usize, g2: usize, sig: u32) -> bool {
        self.bitmask_ok(g1, g2) && self.has_function(g1, g2) && !self.pair_merged(g1, g2, sig)
    }

    /// MuJoCo's static bounding-sphere filter (1: discard), with `margin` = margin + gap.
    fn sphere_filter(&self, g1: usize, g2: usize, margin: f64) -> bool {
        let r1 = self.geoms[g1].shape.rbound();
        let r2 = self.geoms[g2].shape.rbound();
        let p1 = &self.geom_xpos[g1];
        let p2 = &self.geom_xpos[g2];
        if r1 > 0.0 && r2 > 0.0 {
            let bound = r1 + r2 + margin;
            let d = sub(p2, p1);
            return dot(&d, &d) > bound * bound;
        }
        if self.geoms[g1].shape.type_rank() == 0 && r2 > 0.0 {
            return dot(&sub(p2, p1), &col(&self.geom_xmat[g1], 2)) > margin + r2;
        }
        if self.geoms[g2].shape.type_rank() == 0 && r1 > 0.0 {
            return dot(&sub(p1, p2), &col(&self.geom_xmat[g2], 2)) > margin + r1;
        }
        false
    }

    /// Oriented-box separating-axis test of the two geoms' local bounding boxes, inflated by
    /// `margin` (MuJoCo's midphase leaf test does the same with its OBBs). `true`: may touch.
    fn obb_overlap(&self, g1: usize, g2: usize, margin: f64) -> bool {
        let (Some((c1l, h1)), Some((c2l, h2))) = (
            self.geoms[g1].shape.local_aabb(),
            self.geoms[g2].shape.local_aabb(),
        ) else {
            return true;
        };
        let (m1, m2) = (&self.geom_xmat[g1], &self.geom_xmat[g2]);
        let c1 = add(&mul_mv(m1, &c1l), &self.geom_xpos[g1]);
        let c2 = add(&mul_mv(m2, &c2l), &self.geom_xpos[g2]);
        let t = sub(&c2, &c1);
        // rotation of box 2 in box 1's frame, with a small epsilon against parallel edges
        let r = crate::math::mul_mtm(m1, m2);
        let mut ar = [0.0; 9];
        for k in 0..9 {
            ar[k] = r[k].abs() + 1e-12;
        }
        let tl = crate::math::mul_mtv(m1, &t);
        let slack = margin + 1e-9 * (h1[0] + h1[1] + h1[2] + h2[0] + h2[1] + h2[2]);
        for i in 0..3 {
            let ra = h1[i];
            let rb = h2[0] * ar[3 * i] + h2[1] * ar[3 * i + 1] + h2[2] * ar[3 * i + 2];
            if tl[i].abs() > ra + rb + slack {
                return false;
            }
        }
        for j in 0..3 {
            let ra = h1[0] * ar[j] + h1[1] * ar[3 + j] + h1[2] * ar[6 + j];
            let rb = h2[j];
            let tj = tl[0] * r[j] + tl[1] * r[3 + j] + tl[2] * r[6 + j];
            if tj.abs() > ra + rb + slack {
                return false;
            }
        }
        for i in 0..3 {
            for j in 0..3 {
                let (i1, i2) = ((i + 1) % 3, (i + 2) % 3);
                let (j1, j2) = ((j + 1) % 3, (j + 2) % 3);
                let ra = h1[i1] * ar[3 * i2 + j] + h1[i2] * ar[3 * i1 + j];
                let rb = h2[j1] * ar[3 * i + j2] + h2[j2] * ar[3 * i + j1];
                let tt = tl[i2] * r[3 * i1 + j] - tl[i1] * r[3 * i2 + j];
                // the cross-product axis is not unit length; scale the slack by its norm
                let ax = (r[3 * i1 + j] * r[3 * i1 + j] + r[3 * i2 + j] * r[3 * i2 + j]).sqrt();
                if tt.abs() > ra + rb + slack * ax.max(1e-6) {
                    return false;
                }
            }
        }
        true
    }

    fn aabb_overlap(&self, g1: usize, g2: usize) -> bool {
        let (l1, h1, l2, h2) = (
            &self.geom_lo[g1],
            &self.geom_hi[g1],
            &self.geom_lo[g2],
            &self.geom_hi[g2],
        );
        (0..3).all(|k| l1[k] <= h2[k] && l2[k] <= h1[k])
    }

    /// Candidate geom pairs at the current pose, after the broadphase and bounding filters, in
    /// processing order.
    /// Number of broadphase boxes from which the uniform grid replaces sweep and prune
    /// ([`crate::broadphase::GRID_MIN`] by default; `usize::MAX`: never).
    pub fn set_grid_min(&mut self, n: usize) {
        self.sap.grid_min = n;
    }

    pub fn candidate_pairs(&mut self) -> Result<Vec<Candidate>, CollideError> {
        self.gather()?;
        Ok(self
            .cand
            .iter()
            .map(|&(_, g, p)| self.cand_to_pair(g, p))
            .collect())
    }

    fn cand_to_pair(&self, packed: usize, p: usize) -> Candidate {
        let g1 = packed >> 32;
        let g2 = packed & 0xffff_ffff;
        Candidate {
            geom1: g1,
            geom2: g2,
            pair: if p == usize::MAX { None } else { Some(p) },
        }
    }

    /// Broadphase + filters: fills `self.cand` with `(signature, packed geoms, pair index)`.
    fn gather(&mut self) -> Result<(), CollideError> {
        if self.disabled {
            // MuJoCo's mj_collision returns before the broadphase
            self.cand.clear();
            self.stats = PassStats::default();
            return Ok(());
        }
        // proxy bounds
        let np = self.proxies.len();
        self.proxy_lo.resize(np, [0.0; 3]);
        self.proxy_hi.resize(np, [0.0; 3]);
        for (k, &(_, g0, n)) in self.proxies.iter().enumerate() {
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            for g in g0..g0 + n {
                if self.geoms[g].contype == 0 && self.geoms[g].conaffinity == 0 {
                    continue;
                }
                for c in 0..3 {
                    lo[c] = lo[c].min(self.geom_lo[g][c]);
                    hi[c] = hi[c].max(self.geom_hi[g][c]);
                }
            }
            self.proxy_lo[k] = lo;
            self.proxy_hi[k] = hi;
        }
        // always-colliding proxies are given empty boxes for the sweep and paired explicitly
        let mut lo = std::mem::take(&mut self.proxy_lo);
        let mut hi = std::mem::take(&mut self.proxy_hi);
        for &a in &self.always {
            lo[a] = [f64::INFINITY; 3];
            hi[a] = [f64::NEG_INFINITY; 3];
        }
        let mut out = std::mem::take(&mut self.sap_out);
        self.sap.pairs(&lo, &hi, &mut out);
        for &a in &self.always {
            for k in 0..np {
                if k != a {
                    out.push(if a < k {
                        (a as u32, k as u32)
                    } else {
                        (k as u32, a as u32)
                    });
                }
            }
        }
        self.stats.sap_tests = self.sap.tests;
        self.proxy_lo = lo;
        self.proxy_hi = hi;
        // geom pairs of overlapping proxies
        let mut cand = std::mem::take(&mut self.cand_raw);
        cand.clear();
        let mut nbodypairs = 0;
        for &(i, j) in &out {
            let (bi, gi0, ni) = self.proxies[i as usize];
            let (bj, gj0, nj) = self.proxies[j as usize];
            if bi == bj {
                continue;
            }
            let (b1, b2, g10, n1, g20, n2) = if bi < bj {
                (bi, bj, gi0, ni, gj0, nj)
            } else {
                (bj, bi, gj0, nj, gi0, ni)
            };
            let sig = ((b1 as u32) << 16) + b2 as u32;
            if self.filter_body_pair(b1, b2) || self.excluded(sig) {
                continue;
            }
            nbodypairs += 1;
            for g1 in g10..g10 + n1 {
                if !self.geom_collidable(g1) {
                    continue;
                }
                for g2 in g20..g20 + n2 {
                    if !self.dynamic_ok(g1, g2, sig) {
                        continue;
                    }
                    let (a, b) = self.order(g1, g2);
                    cand.push((sig, (g1 << 32) | g2, (a << 32) | b));
                }
            }
        }
        // MuJoCo order: by body signature, then geom index; dedup (a pair can come from two
        // proxies of static geometry only once, but be safe)
        cand.sort_unstable();
        cand.dedup();
        let mut ordered = std::mem::take(&mut self.cand);
        ordered.clear();
        let mut pa = 0;
        let npair = self.pairs.len();
        let mut k = 0;
        while k < cand.len() || pa < npair {
            let sig = if k < cand.len() { cand[k].0 } else { u32::MAX };
            while pa < npair && (self.pairs[pa].signature <= sig || k >= cand.len()) {
                let p = &self.pairs[pa];
                let margin = p.margin + p.gap;
                if self.has_function(p.geom1, p.geom2)
                    && !self.sphere_filter(p.geom1, p.geom2, margin)
                    && self.obb_overlap(p.geom1, p.geom2, margin)
                {
                    let (a, b) = self.order(p.geom1, p.geom2);
                    ordered.push((p.signature, (a << 32) | b, pa));
                }
                pa += 1;
            }
            if k >= cand.len() {
                break;
            }
            let packed = cand[k].2;
            let (g1, g2) = (packed >> 32, packed & 0xffff_ffff);
            let margin = self.geoms[g1].margin
                + self.geoms[g2].margin
                + self.geoms[g1].gap
                + self.geoms[g2].gap;
            if !self.sphere_filter(g1, g2, margin)
                && self.aabb_overlap(g1, g2)
                && self.obb_overlap(g1, g2, margin)
            {
                ordered.push((sig, packed, usize::MAX));
            }
            k += 1;
        }
        self.stats.body_pairs = nbodypairs;
        self.stats.geom_pairs_tested = ordered.len();
        self.cand = ordered;
        self.cand_raw = cand;
        self.sap_out = out;
        Ok(())
    }

    /// One collision pass: contacts appended to `out` (cleared first), in MuJoCo's processing
    /// order. No allocation after warm-up.
    pub fn collide(&mut self, out: &mut Vec<Contact>) -> Result<(), CollideError> {
        out.clear();
        self.gather()?;
        let cand = std::mem::take(&mut self.cand);
        let mut ncalls = 0;
        for &(_, packed, p) in &cand {
            let (g1, g2) = (packed >> 32, packed & 0xffff_ffff);
            let ipair = if p == usize::MAX { None } else { Some(p) };
            ncalls += 1;
            self.collide_pair(g1, g2, ipair, out)?;
        }
        self.cand = cand;
        self.stats.narrow_calls = ncalls;
        self.stats.contacts = out.len();
        Ok(())
    }

    /// Margin and gap of a candidate pair (MuJoCo's `getMargin`, `getGap`).
    pub fn margin_gap(&self, g1: usize, g2: usize, ipair: Option<usize>) -> (f64, f64) {
        match ipair {
            Some(k) => (self.pairs[k].margin, self.pairs[k].gap),
            None => (
                self.geoms[g1].margin + self.geoms[g2].margin,
                self.geoms[g1].gap + self.geoms[g2].gap,
            ),
        }
    }

    /// Narrowphase on one ordered pair; contacts with parameters appended to `out`.
    pub fn collide_pair(
        &mut self,
        g1: usize,
        g2: usize,
        ipair: Option<usize>,
        out: &mut Vec<Contact>,
    ) -> Result<usize, CollideError> {
        let (margin, gap) = self.margin_gap(g1, g2, ipair);
        let mut pre = std::mem::take(&mut self.pre);
        let n = self.narrow(&mut pre, g1, g2, margin + gap);
        let n = match n {
            Ok(n) => n,
            Err(e) => {
                self.pre = pre;
                return Err(e);
            }
        };
        let (condim, friction, solref, solreffriction, solimp) = match ipair {
            Some(k) => {
                let p = &self.pairs[k];
                (
                    p.condim,
                    clamp_friction(&p.friction),
                    p.solref,
                    p.solreffriction,
                    p.solimp,
                )
            }
            None => {
                let (c, f, sr, si) = mix(
                    &self.geoms[g1].params,
                    &self.geoms[g2].params,
                    self.opts.solmix,
                    self.opts.fricmix,
                );
                (c, f, sr, [0.0, 0.0], si)
            }
        };
        for (slot, pc) in pre.iter().take(n).enumerate() {
            let mut frame = [0.0; 9];
            frame[0..3].copy_from_slice(&pc.normal);
            frame[3..6].copy_from_slice(&pc.tangent);
            make_frame(&mut frame);
            out.push(Contact {
                geom: [g1, g2],
                pos: pc.pos,
                frame,
                dist: pc.dist,
                includemargin: margin,
                dim: condim,
                friction,
                solref,
                solreffriction,
                solimp,
                exclude: pc.dist >= margin,
                pair: ipair,
                key: ContactKey {
                    geom1: g1 as u32,
                    geom2: g2 as u32,
                    slot: slot as u16,
                },
            });
        }
        self.pre = pre;
        Ok(n)
    }

    /// Raw narrowphase: MuJoCo's collision table on type-ordered geoms.
    pub fn narrow(
        &self,
        con: &mut [PreContact],
        g1: usize,
        g2: usize,
        margin: f64,
    ) -> Result<usize, CollideError> {
        narrow_shapes(
            con,
            margin,
            &self.geoms[g1].shape,
            &self.geom_xpos[g1],
            &self.geom_xmat[g1],
            &self.geoms[g2].shape,
            &self.geom_xpos[g2],
            &self.geom_xmat[g2],
            &self.opts,
        )
        .map_err(|e| CollideError::Unsupported(format!("geoms {g1}, {g2}: {e}")))
    }
}

/// MuJoCo's collision table on two placed shapes, `type(s1) <= type(s2)`; writes up to
/// [`MAX_CONTACT_PAIR`] contacts with normals from shape 1 to shape 2.
#[expect(
    clippy::too_many_arguments,
    reason = "two placed shapes, margin and options"
)]
pub fn narrow_shapes(
    con: &mut [PreContact],
    margin: f64,
    s1: &Shape,
    pos1: &V3,
    mat1: &M3,
    s2: &Shape,
    pos2: &V3,
    mat2: &M3,
    opts: &CollideOptions,
) -> Result<usize, CollideError> {
    let sz1 = s1.size();
    let sz2 = s2.size();
    let f1 = GeomFrame {
        pos: pos1,
        mat: mat1,
        size: &sz1,
    };
    let f2 = GeomFrame {
        pos: pos2,
        mat: mat2,
        size: &sz2,
    };
    let (r1, r2) = (s1.type_rank(), s2.type_rank());
    if r1 > r2 {
        return Err(CollideError::Invalid("shapes not in type order".into()));
    }
    if let Shape::HeightField(hf) = s1 {
        return match s2 {
            Shape::Plane | Shape::HeightField(_) => Ok(0),
            Shape::Sdf(_) => Err(CollideError::Unsupported(
                "height field–SDF collision".into(),
            )),
            _ => Ok(crate::hfield::collide(
                con,
                margin,
                hf.as_ref(),
                pos1,
                mat1,
                s2,
                pos2,
                mat2,
                &opts.convex,
            )),
        };
    }
    if let Shape::Sdf(f) = s2 {
        return match s1 {
            Shape::Plane | Shape::Sdf(_) => Err(CollideError::Unsupported(
                "plane–SDF and SDF–SDF collision".into(),
            )),
            _ => Ok(crate::sdf::collide(
                con,
                margin,
                s1,
                pos1,
                mat1,
                f.as_ref(),
                pos2,
                mat2,
            )),
        };
    }
    let mo = manifold::Ctx { opts };
    // default mode, box or mesh on a plane: the closed form replaces the reference manifold
    // where the solid penetrates the plane
    if opts.manifold == crate::patch::ManifoldMode::Auto
        && matches!(
            (s1, s2),
            (Shape::Plane, Shape::Box { .. } | Shape::Convex(_))
        )
    {
        if let Some(k) = crate::exact::plane_polytope(con, margin, pos1, mat1, s2, pos2, mat2) {
            crate::exact::activate(con, k, s1, pos1, mat1, s2, pos2, mat2);
            return Ok(k);
        }
    }
    let n = match (r1, r2) {
        (0, 0) => 0,
        (0, 2) => primitive::plane_sphere(con, margin, f1, f2),
        (0, 3) => primitive::plane_capsule(con, margin, f1, f2),
        (0, 5) => primitive::plane_cylinder(con, margin, f1, f2),
        (0, 6) => primitive::plane_box(con, margin, f1, f2),
        (0, 4) | (0, 7) => manifold::plane_convex(con, margin, f1, s2, f2),
        (2, 2) => primitive::sphere_sphere(con, margin, f1, f2),
        (2, 3) => primitive::sphere_capsule(con, margin, f1, f2),
        (2, 5) => primitive::sphere_cylinder(con, margin, f1, f2),
        (2, 6) => boxes::sphere_box(con, margin, f1, f2),
        (3, 3) => primitive::capsule_capsule(con, margin, f1, f2),
        (3, 6) => boxes::capsule_box(con, margin, f1, f2),
        (6, 6) => boxes::box_box(con, margin, f1, f2, opts.box_face_override),
        _ => mo.convex(con, margin, s1, f1, s2, f2, 0.0),
    };
    Ok(match opts.manifold {
        crate::patch::ManifoldMode::Reference => n,
        crate::patch::ManifoldMode::Patch => {
            crate::patch::patch_manifold(con, n, s1, pos1, mat1, s2, pos2, mat2)
        }
        crate::patch::ManifoldMode::Auto => {
            let closed = matches!(
                (s1, s2),
                (
                    Shape::Plane,
                    Shape::Capsule { .. }
                        | Shape::Cylinder { .. }
                        | Shape::Box { .. }
                        | Shape::Convex(_)
                ) | (Shape::Box { .. }, Shape::Box { .. } | Shape::Convex(_))
                    | (Shape::Convex(_), Shape::Convex(_))
            );
            if !closed {
                n
            } else {
                match crate::exact::exact_manifold(con, n, s1, pos1, mat1, s2, pos2, mat2) {
                    Some(k) => {
                        if k > n || con[..k].iter().any(|c| c.dist == 0.0) {
                            crate::exact::activate(con, k, s1, pos1, mat1, s2, pos2, mat2);
                        }
                        k
                    }
                    // beyond the closed forms' scratch sizes: the general construction
                    None => crate::patch::patch_manifold(con, n, s1, pos1, mat1, s2, pos2, mat2),
                }
            }
        }
    })
}

/// Largest number of contacts any pair produces: 8 in the reference mode (box–box), up to
/// 8 reference points plus [`crate::patch::PATCH_POINTS`] in patch mode (MuJoCo's own bound,
/// `mjMAXCONPAIR`, is 50).
pub const MAX_CONTACT_PAIR: usize = 24;

fn abs_rot(m: &M3, h: &V3) -> V3 {
    [
        m[0].abs() * h[0] + m[1].abs() * h[1] + m[2].abs() * h[2],
        m[3].abs() * h[0] + m[4].abs() * h[1] + m[5].abs() * h[2],
        m[6].abs() * h[0] + m[7].abs() * h[1] + m[8].abs() * h[2],
    ]
}
