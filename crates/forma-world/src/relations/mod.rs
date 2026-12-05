//! Spatial relations: one published predicate each, shared by the checker and the solver.
//!
//! Conventions: up is opposite to gravity; "horizontal" means perpendicular to up; a body's
//! **front** is its local −Y axis (Blender's convention, the mannequin faces −Y) and its
//! yaw is the angle of its local +X axis about up. Distances between bodies are exact
//! minimum distances between their triangle meshes (0 when touching or overlapping). Default
//! tolerances are in [`RelationParams`].
//!
//! | Relation | Holds when (exactly as evaluated) | Reported value |
//! |---|---|---|
//! | `on(T)` | the body is in support contact from above with `T` (see [`crate::oracle::statics`]: anti-parallel faces or vertex–face within `contact_tol`) **and** the projection along gravity of the body's COM lies strictly inside the convex polygon of its contact points with `T` | stability margin, cm |
//! | `in(T)` | the body's COM is inside the 3D convex hull of `T` **and** the body is in support contact with `T` | signed depth of the COM inside the hull, cm |
//! | `against(T, m)` | mesh distance `d` satisfies `|d − m| ≤ dist_tol`, a principal axis of the body (local ±X, ±Y, ±Z) is within `parallel_deg` of the normal of `T`'s closest triangle, and the body's extent along the horizontal tangent of that face lies within `T`'s extent (no overhang) | `d − m`, cm |
//! | `near(T, min, max)` | `min ≤ d ≤ max` | `d`, m |
//! | `facing(T, θ)` | the signed horizontal angle from the body's front to the direction from its COM to `T`'s COM equals `θ` (counter-clockwise about up positive) within `facing_deg` | deviation, deg |
//! | `aligned(T, axis)` | yaws equal modulo 90° within `parallel_deg` **and** the body's COM lies on the horizontal line through `T`'s COM along `T`'s local `axis`, within `dist_tol` | perpendicular offset, cm |
//! | `beside(T, gap)` | the footprints (convex hulls of the vertices projected along gravity) do not overlap, their distance is ≤ `gap`, and the vertical extents overlap | footprint distance, m |
//!
//! `on` and `in` are hard relations for [`place`]; the others are soft.

pub mod place;

pub use place::{place, place_with, PlaceParams, Placement};

use rapier3d_f64::parry::query::{distance, PointQuery};
use rapier3d_f64::parry::shape::ConvexPolyhedron;

use crate::math::{Pose, V3};
use crate::oracle::poly2::{self, P2};
use crate::oracle::statics::{contacts_between, StaticParams};
use crate::oracle::{body_index, dir_text, BodyGeo, Frame, WorldGeo};
use crate::types::{Finding, Provenance, Report, Severity, World};
use crate::{Result, WorldError};

/// Horizontal axis of the target's local frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    X,
    Y,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Relation {
    On(String),
    In(String),
    Against {
        target: String,
        margin: f64,
    },
    Near {
        target: String,
        min: f64,
        max: f64,
    },
    /// `offset` in radians.
    Facing {
        target: String,
        offset: f64,
    },
    Aligned {
        target: String,
        axis: Axis,
    },
    Beside {
        target: String,
        max_gap: f64,
    },
}

impl Relation {
    pub fn target(&self) -> &str {
        match self {
            Relation::On(t) | Relation::In(t) => t,
            Relation::Against { target, .. }
            | Relation::Near { target, .. }
            | Relation::Facing { target, .. }
            | Relation::Aligned { target, .. }
            | Relation::Beside { target, .. } => target,
        }
    }
    /// Stable finding code.
    pub fn code(&self) -> &'static str {
        match self {
            Relation::On(_) => "REL_ON",
            Relation::In(_) => "REL_IN",
            Relation::Against { .. } => "REL_AGAINST",
            Relation::Near { .. } => "REL_NEAR",
            Relation::Facing { .. } => "REL_FACING",
            Relation::Aligned { .. } => "REL_ALIGNED",
            Relation::Beside { .. } => "REL_BESIDE",
        }
    }
    /// Hard relations define the support and are enforced by [`place`].
    pub fn is_hard(&self) -> bool {
        matches!(self, Relation::On(_) | Relation::In(_))
    }
    pub fn text(&self) -> String {
        match self {
            Relation::On(t) => format!("on({t})"),
            Relation::In(t) => format!("in({t})"),
            Relation::Against { target, margin } => format!("against({target}, {margin})"),
            Relation::Near { target, min, max } => format!("near({target}, {min}, {max})"),
            Relation::Facing { target, offset } => {
                format!("facing({target}, {:.0}°)", offset.to_degrees())
            }
            Relation::Aligned { target, axis } => format!("aligned({target}, {axis:?})"),
            Relation::Beside { target, max_gap } => format!("beside({target}, {max_gap})"),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RelationParams {
    /// Distance tolerance for `against` and `aligned`, metres.
    pub dist_tol: f64,
    /// Angle tolerance for parallel faces and equal yaw, degrees.
    pub parallel_deg: f64,
    /// Angle tolerance for `facing`, degrees.
    pub facing_deg: f64,
    pub statics: StaticParams,
}

impl Default for RelationParams {
    fn default() -> Self {
        Self {
            dist_tol: 0.01,
            parallel_deg: 2.0,
            facing_deg: 10.0,
            statics: StaticParams::default(),
        }
    }
}

/// Outcome of one predicate.
#[derive(Clone, Debug)]
pub struct Eval {
    pub ok: bool,
    pub value: f64,
    pub limit: f64,
    pub unit: &'static str,
    pub message: String,
    pub fix: Option<String>,
}

fn com_of(world: &World, i: usize) -> V3 {
    let b = &world.bodies[i];
    b.rest.transform_point(b.mass.com_local)
}

/// Yaw of a pose about up: angle of its local +X projected on the horizontal plane.
pub fn yaw_of(frame: &Frame, pose: &Pose) -> f64 {
    let x = pose.rotation * V3::X;
    let mut h = frame.horizontal(x);
    if h.length() < 1e-9 {
        h = frame.horizontal(pose.rotation * V3::Y);
        let a = h.dot(frame.e2).atan2(h.dot(frame.e1));
        return a - std::f64::consts::FRAC_PI_2;
    }
    h.dot(frame.e2).atan2(h.dot(frame.e1))
}

/// Front (local −Y) direction, horizontal, unit.
pub fn front_of(frame: &Frame, pose: &Pose) -> V3 {
    frame
        .horizontal(pose.rotation * V3::NEG_Y)
        .normalize_or_zero()
}

/// Wraps an angle to (−π, π].
pub fn wrap(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    let mut x = a % t;
    if x > std::f64::consts::PI {
        x -= t;
    } else if x <= -std::f64::consts::PI {
        x += t;
    }
    x
}

fn signed_angle(frame: &Frame, from: V3, to: V3) -> f64 {
    let (a, b) = (frame.to2(from), frame.to2(to));
    (a.x * b.y - a.y * b.x).atan2(a.dot(b))
}

/// Exact mesh distance between two bodies and the target's triangle index at the closest
/// point.
pub fn mesh_distance(ga: &BodyGeo, gb: &BodyGeo) -> Option<(f64, usize)> {
    let (ma, mb) = (ga.mesh.as_ref()?, gb.mesh.as_ref()?);
    let d = distance(&Pose::IDENTITY, ma, &Pose::IDENTITY, mb).ok()?;
    Some((d.distance, d.subshape2 as usize))
}

fn footprint(frame: &Frame, g: &BodyGeo) -> Vec<P2> {
    let pts: Vec<P2> = g.verts.iter().map(|v| frame.to2(*v)).collect();
    poly2::convex_hull(&pts)
}

fn vertical(frame: &Frame, g: &BodyGeo) -> (f64, f64) {
    g.verts.iter().fold((f64::MAX, f64::MIN), |(lo, hi), v| {
        let h = frame.height(*v);
        (lo.min(h), hi.max(h))
    })
}

fn interval(dir: V3, vs: &[V3]) -> (f64, f64) {
    vs.iter().fold((f64::MAX, f64::MIN), |(lo, hi), v| {
        (lo.min(v.dot(dir)), hi.max(v.dot(dir)))
    })
}

/// Margin of body `i` over target `j` alone, from support contacts with `j`.
pub fn on_margin(
    world: &World,
    geo: &WorldGeo,
    i: usize,
    j: usize,
    p: &StaticParams,
) -> Option<(f64, V3)> {
    let c = contacts_between(&geo.bodies[i], j, &geo.bodies[j], &geo.frame, p)?;
    let fr = &geo.frame;
    let pts: Vec<P2> = c.points.iter().map(|q| fr.to2(*q)).collect();
    let hull = poly2::convex_hull(&pts);
    let c2 = fr.to2(com_of(world, i));
    let (m, near) = poly2::signed_distance(c2, &hull);
    let d = near - c2;
    let toward = (fr.e1 * d.x + fr.e2 * d.y) * if m >= 0.0 { -1.0 } else { 1.0 };
    Some((m, toward.normalize_or_zero()))
}

/// Signed depth of `p` inside the convex hull of `g` (negative outside).
pub fn hull_depth(g: &BodyGeo, p: V3) -> Option<f64> {
    let hull = ConvexPolyhedron::from_convex_hull(&g.verts)?;
    let pr = hull.project_point(&Pose::IDENTITY, p, false);
    let d = (pr.point - p).length();
    Some(if pr.is_inside { d } else { -d })
}

/// Evaluates one relation for body `i` against the geometry in `geo`.
pub fn eval(
    world: &World,
    geo: &WorldGeo,
    i: usize,
    rel: &Relation,
    p: &RelationParams,
) -> Result<Eval> {
    let j = body_index(world, rel.target())?;
    if i == j {
        return Err(WorldError::Invalid(format!(
            "{} relates a body to itself",
            rel.text()
        )));
    }
    let fr = &geo.frame;
    let (ga, gb) = (&geo.bodies[i], &geo.bodies[j]);
    let tname = &world.bodies[j].name;
    let ci = com_of(world, i);
    let cj = com_of(world, j);
    let ev = |ok: bool,
              value: f64,
              limit: f64,
              unit: &'static str,
              message: String,
              fix: Option<String>| Eval {
        ok,
        value,
        limit,
        unit,
        message,
        fix,
    };
    Ok(match rel {
        Relation::On(_) => match on_margin(world, geo, i, j, &p.statics) {
            Some((m, toward)) => ev(
                m > 0.0,
                m * 100.0,
                0.0,
                "cm",
                if m > 0.0 {
                    format!("on {tname}, margin {:.1} cm", m * 100.0)
                } else {
                    format!(
                        "touches {tname} but COM is {:.1} cm outside the contact",
                        -m * 100.0
                    )
                },
                (m <= 0.0)
                    .then(|| format!("move ≥{:.1} cm toward {}", -m * 100.0, dir_text(toward))),
            ),
            None => ev(
                false,
                f64::NAN,
                0.0,
                "cm",
                format!("not in contact with {tname} from above"),
                Some(format!("place it on {tname}")),
            ),
        },
        Relation::In(_) => {
            let depth = hull_depth(gb, ci).unwrap_or(f64::NEG_INFINITY);
            let touching = contacts_between(ga, j, gb, fr, &p.statics).is_some();
            ev(
                depth > 0.0 && touching,
                depth * 100.0,
                0.0,
                "cm",
                format!(
                    "COM {:.1} cm {} {tname}'s hull, {}",
                    depth.abs() * 100.0,
                    if depth > 0.0 { "inside" } else { "outside" },
                    if touching {
                        "resting on it"
                    } else {
                        "not resting on it"
                    }
                ),
                None,
            )
        }
        Relation::Against { margin, .. } => {
            let Some((d, tri)) = mesh_distance(ga, gb) else {
                return Err(WorldError::Invalid(format!("{}: no mesh", rel.text())));
            };
            let mut n = gb.normals.get(tri).copied().unwrap_or(V3::ZERO);
            if n.dot(ci - cj) < 0.0 {
                n = -n;
            }
            let axes = [V3::X, V3::Y, V3::Z].map(|a| world.bodies[i].rest.rotation * a);
            let par = axes.iter().map(|a| a.dot(n).abs()).fold(0.0, f64::max);
            let parallel = par >= p.parallel_deg.to_radians().cos();
            let t = fr.up.cross(n).normalize_or_zero();
            let overhang = if t.length() > 0.5 {
                let (blo, bhi) = interval(t, &ga.verts);
                let (tlo, thi) = interval(t, &gb.verts);
                ((tlo - blo).max(0.0)).max((bhi - thi).max(0.0))
            } else {
                0.0
            };
            let err = d - margin;
            let ok = err.abs() <= p.dist_tol && parallel && overhang <= p.dist_tol;
            ev(
                ok,
                err * 100.0,
                p.dist_tol * 100.0,
                "cm",
                format!(
                    "gap {:.1} cm (want {:.1}), {:.1}° off parallel, overhang {:.1} cm",
                    d * 100.0,
                    margin * 100.0,
                    par.clamp(-1.0, 1.0).acos().to_degrees(),
                    overhang * 100.0
                ),
                (err.abs() > p.dist_tol).then(|| {
                    format!(
                        "move {:.1} cm toward {}",
                        err.abs() * 100.0,
                        dir_text(if err > 0.0 { -n } else { n })
                    )
                }),
            )
        }
        Relation::Near { min, max, .. } => {
            let d = mesh_distance(ga, gb).map_or(f64::NAN, |x| x.0);
            let ok = d >= *min && d <= *max;
            ev(
                ok,
                d,
                if d < *min { *min } else { *max },
                "m",
                format!("distance to {tname} {d:.2} m, want {min:.2}–{max:.2}"),
                (!ok).then(|| {
                    let dir = fr.horizontal(cj - ci).normalize_or_zero();
                    if d < *min {
                        format!("move {:.2} m toward {}", min - d, dir_text(-dir))
                    } else {
                        format!("move {:.2} m toward {}", d - max, dir_text(dir))
                    }
                }),
            )
        }
        Relation::Facing { offset, .. } => {
            let f = front_of(fr, &world.bodies[i].rest);
            let to = fr.horizontal(cj - ci);
            let dev = wrap(signed_angle(fr, f, to) - offset);
            ev(
                dev.abs() <= p.facing_deg.to_radians(),
                dev.to_degrees(),
                p.facing_deg,
                "deg",
                format!("front is {:.0}° off {tname}", dev.to_degrees()),
                (dev.abs() > p.facing_deg.to_radians())
                    .then(|| format!("turn {:.0}° about up", dev.to_degrees())),
            )
        }
        Relation::Aligned { axis, .. } => {
            let yb = yaw_of(fr, &world.bodies[i].rest);
            let yt = yaw_of(fr, &world.bodies[j].rest);
            // Yaw difference modulo 90°, in (−45°, 45°].
            let dyaw = wrap(4.0 * (yb - yt)) / 4.0;
            let a_loc = match axis {
                Axis::X => V3::X,
                Axis::Y => V3::Y,
            };
            let a = fr
                .horizontal(world.bodies[j].rest.rotation * a_loc)
                .normalize_or_zero();
            let off = fr.horizontal(ci - cj);
            let perp = off - a * off.dot(a);
            let ok = perp.length() <= p.dist_tol && dyaw.abs() <= p.parallel_deg.to_radians();
            ev(
                ok,
                perp.length() * 100.0,
                p.dist_tol * 100.0,
                "cm",
                format!(
                    "{:.1} cm off {tname}'s {axis:?} axis, yaw {:.1}° off",
                    perp.length() * 100.0,
                    dyaw.to_degrees()
                ),
                (perp.length() > p.dist_tol).then(|| {
                    format!(
                        "move {:.1} cm toward {}",
                        perp.length() * 100.0,
                        dir_text(-perp)
                    )
                }),
            )
        }
        Relation::Beside { max_gap, .. } => {
            let (fa, fb) = (footprint(fr, ga), footprint(fr, gb));
            let overlap = if fa.len() >= 3 && fb.len() >= 3 {
                poly2::area(&poly2::clip(&fa, &fb)).abs()
            } else {
                0.0
            };
            let d = poly2::distance(&fa, &fb);
            let (alo, ahi) = vertical(fr, ga);
            let (blo, bhi) = vertical(fr, gb);
            let vert = alo <= bhi && blo <= ahi;
            let ok = overlap <= 1e-9 && d <= *max_gap && vert;
            ev(
                ok,
                d,
                *max_gap,
                "m",
                format!(
                    "footprint gap {d:.2} m (≤ {max_gap:.2}), overlap {overlap:.3} m², heights {}",
                    if vert { "overlap" } else { "disjoint" }
                ),
                None,
            )
        }
    })
}

/// Evaluates each relation for `body` in the world as posed. One finding per relation:
/// `Pass` when it holds, `Fail` when not. `Report::fails() == 0` means all hold.
pub fn check(world: &World, body: &str, rels: &[Relation]) -> Result<Report> {
    check_with(world, body, rels, &RelationParams::default())
}

pub fn check_with(
    world: &World,
    body: &str,
    rels: &[Relation],
    p: &RelationParams,
) -> Result<Report> {
    let i = body_index(world, body)?;
    let geo = WorldGeo::new(world);
    let mut findings = Vec::new();
    for r in rels {
        let e = eval(world, &geo, i, r, p)?;
        findings.push(to_finding(
            world,
            i,
            r,
            &e,
            if e.ok { Severity::Pass } else { Severity::Fail },
        ));
    }
    Ok(Report { findings })
}

pub(crate) fn to_finding(
    world: &World,
    i: usize,
    r: &Relation,
    e: &Eval,
    sev: Severity,
) -> Finding {
    let how = if world.bodies[i].mass.how == Provenance::Exact {
        Provenance::Exact
    } else {
        Provenance::Estimated {
            reason: format!("MASS_ESTIMATED {}", world.bodies[i].name),
        }
    };
    Finding {
        code: r.code().into(),
        severity: sev,
        subject: world.bodies[i].name.clone(),
        frames: None,
        value: e.value,
        limit: e.limit,
        unit: e.unit,
        message: format!("{}: {}", r.text(), e.message),
        fix: e.fix.clone(),
        how,
    }
}
