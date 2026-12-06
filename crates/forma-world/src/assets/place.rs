//! Placement by relation: one statement puts an asset on a named support surface, against
//! a wall, facing something, centred, in a row, inside a container or scattered — no
//! coordinates. Resolution uses the measured facts; the result is settled by the physics
//! engine and verified (no penetration over [`PEN_TOL`], supported, drift from the stated
//! relation reported). Impossible requests are refused with the limiting number.
//!
//! Steps (deterministic in the seed):
//! 1. **Orientation**: the asset's default pose when it is stable, else its most frequent
//!    stable pose; yaw from `against` (back to the wall/target), `facing` (front −Y towards
//!    the target) or the support's long side.
//! 2. **Support**: `floor`, `<item>` (its `top`, else `seat`, else largest surface),
//!    `<item>.<surface>`, or `inside <item>` (its container floor). Fit checks: footprint
//!    inside the surface outline, height within the headroom.
//! 3. **Position**: `against` → touching the wall plane plus `gap`, free intervals along the
//!    wall; `centred` → surface centre; `near` → closest free spot; otherwise the free spot
//!    nearest the surface centre. Candidates are 2 cm grid points; a candidate is free when
//!    its rotated footprint hull does not overlap another item's at an overlapping height
//!    and keeps out of door swing zones.
//! 4. **Settle**: the new item (convex hull: it contains the mesh, so the mesh cannot sink
//!    into the support) is dropped from 2 mm onto exact-triangle statics and simulated to
//!    rest ([`super::rest::settle_profile`], ≤ 4 s).
//! 5. **Verify**: penetration with every other item and the room (vertex depth into the
//!    other solid, both ways), support ([`rests_on`]: lowest point within [`SUPPORT_TOL`] of
//!    the support, centre of mass over the support and over the item's own contact polygon),
//!    and drift (settled vs resolved pose).

use crate::math::{Pose, Quat, V3};
use crate::oracle::affordance::min_rect;
use crate::oracle::poly2::{self, P2};
use crate::rng::Rng;
use crate::sim::engine::Engine;

use super::record::{v3, AssetRecord};
use super::scene::{penetration, pose_arr, world_of, Item, Library, Rel, Room, Scene, WALL_T};
use crate::{Result, WorldError};

/// Largest allowed penetration after settling, metres.
pub const PEN_TOL: f64 = 1e-3;
/// Lowest point within this of the support counts as supported, metres.
pub const SUPPORT_TOL: f64 = 2e-3;
/// Largest drift from the resolved pose before a warning, metres.
pub const DRIFT_TOL: f64 = 5e-3;
/// Relation tolerances, checked on the final poses (a violation refuses the statement):
/// facing — angle between the item's front and the direction to the target, degrees;
pub const FACING_TOL_DEG: f64 = 10.0;
/// centred — footprint centre to the support's centre, metres;
pub const CENTRED_TOL: f64 = 0.01;
/// row — centre-to-centre pitch error, metres; against a wall — back-gap error, metres.
pub const ROW_TOL: f64 = 5e-3;
pub const WALL_TOL: f64 = 5e-3;
/// Depth of the keep-clear zone in front of a door, metres.
pub const DOOR_ZONE: f64 = 0.9;
/// Footprints keep this far inside a support outline, metres (settling moves items by up to
/// a few millimetres).
pub const EDGE_MARGIN: f64 = 3e-3;

/// A relation as parsed from a statement.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Spec {
    pub on: Option<String>,
    pub inside: Option<String>,
    pub against: Option<String>,
    pub gap: f64,
    pub facing: Option<String>,
    pub near: Option<(String, f64)>,
    pub centred: bool,
    pub row: Option<(usize, f64)>,
    pub pose: Option<String>,
    pub seed: u64,
}

/// Outcome of one placement.
#[derive(Clone, Debug)]
pub struct Placed {
    pub name: String,
    pub asset: String,
    /// Rest pose used (`default` unless the as-authored pose tips).
    pub rest: String,
    pub pose: Pose,
    pub drift: f64,
    pub tilt_deg: f64,
    pub penetration: f64,
    pub support_gap: f64,
    pub supported: bool,
    pub relation_err: f64,
    /// Settled by simulation because the geometric rest was not statically stable.
    pub dynamic: bool,
    pub notes: Vec<String>,
}

/// A refusal with its limiting number.
#[derive(Clone, Debug)]
pub struct Refusal {
    pub code: String,
    pub message: String,
    pub need: f64,
    pub have: f64,
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} {}", self.code, self.message)
    }
}

fn refuse(code: &str, message: String, need: f64, have: f64) -> Refusal {
    Refusal {
        code: code.into(),
        message,
        need,
        have,
    }
}

/// Edge margin for a support: none on the room floor (its edges are the exact wall planes
/// and `against` keeps its own clearance), [`EDGE_MARGIN`] on measured surfaces.
fn edge_margin(s: &Support) -> f64 {
    if s.owner == "floor" {
        0.0
    } else {
        EDGE_MARGIN
    }
}

/// A support region in world coordinates.
#[derive(Clone, Debug)]
pub struct Support {
    pub owner: String,
    pub z: f64,
    /// Convex outline, counter-clockwise.
    pub poly: Vec<P2>,
    pub headroom: Option<f64>,
    /// Long-side yaw of the region, radians.
    pub yaw: f64,
}

fn yaw_quat(yaw: f64) -> Quat {
    Quat::from_rotation_z(yaw)
}

fn rect(c: P2, half: P2, yaw: f64) -> Vec<P2> {
    let (s, co) = yaw.sin_cos();
    let rot = |x: f64, y: f64| P2::new(c.x + co * x - s * y, c.y + s * x + co * y);
    vec![
        rot(-half.x, -half.y),
        rot(half.x, -half.y),
        rot(half.x, half.y),
        rot(-half.x, half.y),
    ]
}

/// Inner floor polygon of a room (or a large default floor).
pub fn floor_support(room: Option<&Room>) -> Support {
    let (hw, hd) = room.map_or((50.0, 50.0), |r| (r.w * 0.5, r.d * 0.5));
    Support {
        owner: "floor".into(),
        z: 0.0,
        poly: rect(P2::new(0.0, 0.0), P2::new(hw, hd), 0.0),
        headroom: room.map(|r| r.h),
        yaw: 0.0,
    }
}

/// The world support of `target` (`floor`, `item`, `item.surface`, or a container with
/// `inside`).
pub fn support_of(
    scene: &Scene,
    lib: &mut Library,
    target: &str,
    inside: bool,
) -> std::result::Result<Support, Refusal> {
    if target == "floor" {
        return Ok(floor_support(scene.room.as_ref()));
    }
    let (iname, sname) = match target.split_once('.') {
        Some((a, b)) => (a, Some(b)),
        None => (target, None),
    };
    let it = scene.item(iname).ok_or_else(|| {
        let names: Vec<&str> = scene
            .items
            .iter()
            .map(|i| i.name.as_str())
            .take(8)
            .collect();
        refuse(
            "UNKNOWN_TARGET",
            format!("no item '{iname}'; items: {}", names.join(" ")),
            0.0,
            0.0,
        )
    })?;
    let rec = lib
        .record(&it.asset)
        .map_err(|e| refuse("NO_ASSET", e.to_string(), 0.0, 0.0))?
        .clone();
    let pose = it.pose();
    if inside {
        let c = rec.containers.first().ok_or_else(|| {
            refuse(
                "NOT_A_CONTAINER",
                format!(
                    "{iname} ({}) holds nothing (no liquid-tight basin found)",
                    rec.id
                ),
                0.0,
                0.0,
            )
        })?;
        let inner = rec.surface("inside");
        let (z_local, poly_local, head) = match inner {
            Some(s) => (
                s.height,
                s.outline
                    .iter()
                    .map(|p| P2::new(p[0], p[1]))
                    .collect::<Vec<_>>(),
                c.rim_height - s.height,
            ),
            None => (
                c.floor_height,
                rect(
                    P2::new(c.center[0], c.center[1]),
                    P2::new(c.opening[0] * 0.4, c.opening[1] * 0.4),
                    0.0,
                ),
                c.rim_height - c.floor_height,
            ),
        };
        return Ok(world_support(
            iname,
            &pose,
            z_local,
            &poly_local,
            Some(head + 1.0),
        ));
    }
    let s = match sname {
        Some(n) => rec.surface(n).ok_or_else(|| {
            let names: Vec<&str> = rec.surfaces.iter().map(|s| s.name.as_str()).collect();
            refuse(
                "UNKNOWN_SURFACE",
                format!(
                    "{iname} has no surface '{n}'; surfaces: {}",
                    names.join(" ")
                ),
                0.0,
                0.0,
            )
        })?,
        None => rec
            .surface("top")
            .or_else(|| rec.surface("seat"))
            .or_else(|| {
                rec.surfaces
                    .iter()
                    .filter(|s| !s.name.starts_with("inside"))
                    .max_by(|a, b| a.area.total_cmp(&b.area))
            })
            .ok_or_else(|| {
                refuse(
                    "NO_SURFACE",
                    format!("{iname} ({}) has no support surface", rec.id),
                    0.0,
                    0.0,
                )
            })?,
    };
    let poly: Vec<P2> = s.outline.iter().map(|p| P2::new(p[0], p[1])).collect();
    Ok(world_support(target, &pose, s.height, &poly, s.headroom))
}

fn world_support(
    owner: &str,
    pose: &Pose,
    z_local: f64,
    poly_local: &[P2],
    headroom: Option<f64>,
) -> Support {
    let pts: Vec<P2> = poly_local
        .iter()
        .map(|p| {
            let w = pose.transform_point(V3::new(p.x, p.y, z_local));
            P2::new(w.x, w.y)
        })
        .collect();
    let poly = poly2::convex_hull(&pts);
    let (_, _, axis) = min_rect(&poly);
    let z = pose.transform_point(V3::new(
        poly_local.first().map_or(0.0, |p| p.x),
        poly_local.first().map_or(0.0, |p| p.y),
        z_local,
    ));
    Support {
        owner: owner.to_string(),
        z: z.z,
        poly,
        headroom,
        yaw: libm::atan2(axis.y, axis.x),
    }
}

/// Orientation of an asset at rest: (pose name, rotation).
pub fn rest_rotation(rec: &AssetRecord, want: Option<&str>) -> (String, Quat) {
    let pick = |name: &str| {
        rec.rest.poses.iter().find(|p| p.name == name).map(|p| {
            (
                p.name.clone(),
                Quat::from_xyzw(p.quat[0], p.quat[1], p.quat[2], p.quat[3]).normalize(),
            )
        })
    };
    if let Some(w) = want.and_then(pick) {
        return w;
    }
    // The as-authored pose is kept when it is stable or only rocks onto a nearby resting
    // pose (≤ 10°, uneven feet): settling then finds the true contact.
    let rocks = rec
        .rest
        .poses
        .first()
        .is_some_and(|p| p.settle_tilt_deg <= 10.0);
    if rec.rest.default_stable || rocks {
        return ("default".into(), Quat::IDENTITY);
    }
    rec.rest
        .poses
        .iter()
        .skip(1)
        .max_by(|a, b| {
            a.drop_share
                .total_cmp(&b.drop_share)
                .then(b.name.cmp(&a.name))
        })
        .map(|p| {
            (
                p.name.clone(),
                Quat::from_xyzw(p.quat[0], p.quat[1], p.quat[2], p.quat[3]).normalize(),
            )
        })
        .unwrap_or(("default".into(), Quat::IDENTITY))
}

/// Footprint of the (rotated) asset: hull in world xy relative to the origin, z range.
fn footprint(verts: &[V3], q: Quat) -> (Vec<P2>, f64, f64) {
    let pts: Vec<V3> = verts.iter().map(|v| q * *v).collect();
    let z0 = pts.iter().map(|p| p.z).fold(f64::MAX, f64::min);
    let z1 = pts.iter().map(|p| p.z).fold(f64::MIN, f64::max);
    let hull = poly2::convex_hull(&pts.iter().map(|p| P2::new(p.x, p.y)).collect::<Vec<_>>());
    (hull, z0, z1)
}

fn shift(poly: &[P2], d: P2) -> Vec<P2> {
    poly.iter().map(|p| *p + d).collect()
}

fn inside_poly(inner: &[P2], outer: &[P2], margin: f64) -> f64 {
    inner
        .iter()
        .map(|p| poly2::signed_distance(*p, outer).0)
        .fold(f64::MAX, f64::min)
        - margin
}

/// Clearance kept between neighbouring footprints, metres: items set exactly edge to edge
/// catch each other's feet while settling (measured: a rug against a chair's glide ended
/// tilted 1.1°).
pub const CLEARANCE: f64 = 5e-3;

/// Whether footprint `a`, grown by [`CLEARANCE`], overlaps `b`.
fn overlap(a: &[P2], b: &[P2]) -> bool {
    let grown: Vec<P2> = a
        .iter()
        .flat_map(|p| {
            [
                *p + P2::new(CLEARANCE, 0.0),
                *p - P2::new(CLEARANCE, 0.0),
                *p + P2::new(0.0, CLEARANCE),
                *p - P2::new(0.0, CLEARANCE),
            ]
        })
        .collect();
    poly2::area(&poly2::clip(&poly2::convex_hull(&grown), b)).abs() > 1e-6
}

/// Occupied regions: (footprint polygon, z range, owner).
type Occupancy = Vec<(Vec<P2>, f64, f64, String)>;

/// Occupied regions of the scene, excluding `skip` and the support owner.
fn occupancy(scene: &Scene, lib: &mut Library, skip: &str, owner: &str) -> Result<Occupancy> {
    // The support's owner is left out: the item sits within its outline by construction
    // (shelves inside a case, fruit inside a bowl); headroom and the final penetration
    // check cover the rest of the owner.
    let owner = owner.split('.').next().unwrap_or(owner);
    let mut out = Vec::new();
    for it in &scene.items {
        if it.name == skip || it.name == owner {
            continue;
        }
        let g = lib.geom(&it.asset)?;
        let p = it.pose();
        let (h, z0, z1) = footprint(&g.hull, p.rotation);
        out.push((
            shift(&h, P2::new(p.translation.x, p.translation.y)),
            p.translation.z + z0,
            p.translation.z + z1,
            it.name.clone(),
        ));
    }
    if let Some(r) = &scene.room {
        for d in &r.doors {
            let (hw, hd) = (r.w * 0.5, r.d * 0.5);
            let (c, half, yaw) = match d.wall.as_str() {
                "n" => (
                    P2::new(d.offset, hd - DOOR_ZONE * 0.5),
                    P2::new(d.width * 0.5, DOOR_ZONE * 0.5),
                    0.0,
                ),
                "s" => (
                    P2::new(d.offset, -hd + DOOR_ZONE * 0.5),
                    P2::new(d.width * 0.5, DOOR_ZONE * 0.5),
                    0.0,
                ),
                "e" => (
                    P2::new(hw - DOOR_ZONE * 0.5, d.offset),
                    P2::new(DOOR_ZONE * 0.5, d.width * 0.5),
                    0.0,
                ),
                _ => (
                    P2::new(-hw + DOOR_ZONE * 0.5, d.offset),
                    P2::new(DOOR_ZONE * 0.5, d.width * 0.5),
                    0.0,
                ),
            };
            out.push((
                rect(c, half, yaw),
                0.0,
                d.height,
                format!("door_{}", d.wall),
            ));
        }
    }
    Ok(out)
}

/// Wall geometry: (inner point, inward normal, along-wall unit, half length).
fn wall_frame(room: &Room, w: &str) -> Option<(P2, P2, P2, f64)> {
    let (hw, hd) = (room.w * 0.5, room.d * 0.5);
    match w.trim_start_matches("wall_") {
        "n" => Some((P2::new(0.0, hd), P2::new(0.0, -1.0), P2::new(1.0, 0.0), hw)),
        "s" => Some((P2::new(0.0, -hd), P2::new(0.0, 1.0), P2::new(1.0, 0.0), hw)),
        "e" => Some((P2::new(hw, 0.0), P2::new(-1.0, 0.0), P2::new(0.0, 1.0), hd)),
        "w" => Some((P2::new(-hw, 0.0), P2::new(1.0, 0.0), P2::new(0.0, 1.0), hd)),
        _ => None,
    }
}

fn item_center(scene: &Scene, lib: &mut Library, name: &str) -> Option<V3> {
    if let Some(r) = &scene.room {
        if let Some((p, n, _, _)) = wall_frame(r, name) {
            let _ = n;
            return Some(V3::new(p.x, p.y, r.h * 0.5));
        }
    }
    let it = scene.item(name.split('.').next().unwrap_or(name))?;
    let g = lib.geom(&it.asset).ok()?;
    Some(it.pose().transform_point(v3(g.rec.com)))
}

/// Candidate resolution: rotation, position and the support used.
struct Resolved {
    q: Quat,
    pos: V3,
    support: Support,
    rest: String,
    /// Row direction and centre-to-centre pitch (rows only).
    row: Option<(P2, f64)>,
}

/// Member 0 of a row: its position, the row direction and pitch.
type RowStart = (V3, P2, f64);

fn resolve(
    scene: &Scene,
    lib: &mut Library,
    asset: &str,
    name: &str,
    spec: &Spec,
    k_in_row: usize,
    row0: Option<RowStart>,
) -> std::result::Result<Resolved, Refusal> {
    let g = lib
        .geom(asset)
        .map_err(|e| refuse("NO_ASSET", e.to_string(), 0.0, 0.0))?;
    let (rest, q_rest) = rest_rotation(&g.rec, spec.pose.as_deref());
    let target = spec
        .inside
        .clone()
        .or_else(|| spec.on.clone())
        .unwrap_or_else(|| "floor".into());
    let support = support_of(scene, lib, &target, spec.inside.is_some())?;
    // Yaw.
    let mut yaw_free = true;
    let mut yaw = support.yaw;
    let mut wall: Option<(P2, P2, P2, f64)> = None;
    let mut against_item: Option<P2> = None;
    if let Some(a) = &spec.against {
        if let Some(r) = &scene.room {
            wall = wall_frame(r, a);
        }
        match wall {
            Some((_, n, _, _)) => {
                // front (−Y) along the inward normal: R(yaw)·(0,−1) = (sin yaw, −cos yaw) = n.
                yaw = libm::atan2(n.x, -n.y);
                yaw_free = false;
            }
            None => {
                let c = item_center(scene, lib, a).ok_or_else(|| {
                    refuse("UNKNOWN_TARGET", format!("nothing called '{a}'"), 0.0, 0.0)
                })?;
                // Back to the item: front points from the item towards the support centre.
                let c0 = poly2_centroid(&support.poly);
                let d = c0 - P2::new(c.x, c.y);
                if d.length() > 1e-9 {
                    yaw = libm::atan2(d.x, -d.y);
                    yaw_free = false;
                }
                against_item = Some(P2::new(c.x, c.y));
            }
        }
    }
    let q_of = |yaw: f64| (yaw_quat(yaw) * q_rest).normalize();
    let (fp0, z0, z1) = footprint(&g.hull, q_of(yaw));
    let height = z1 - z0;
    if let Some(h) = support.headroom {
        if height > h + 1e-9 {
            return Err(refuse(
                "NO_HEADROOM",
                format!(
                    "does not fit: needs {:.3} m height, headroom on {} is {:.3} m",
                    height, support.owner, h
                ),
                height,
                h,
            ));
        }
    }
    // Fit (ignoring other items) at the chosen yaw, or the better of yaw / yaw+90 when free.
    let fits_at = |fp: &[P2]| -> (f64, f64, f64) {
        let (fl, fs, _) = min_rect(fp);
        let (sl, ss, _) = min_rect(&support.poly);
        (fl, fs, (sl - fl).min(ss - fs) - 2.0 * edge_margin(&support))
    };
    let mut fp = fp0.clone();
    if yaw_free {
        let (_, _, m0) = fits_at(&fp0);
        if m0 < 0.0 {
            let (fp90, _, _) = footprint(&g.hull, q_of(yaw + std::f64::consts::FRAC_PI_2));
            if fits_at(&fp90).2 > m0 {
                yaw += std::f64::consts::FRAC_PI_2;
                fp = fp90;
            }
        }
    }
    let (fl, fs, margin) = fits_at(&fp);
    if margin < -1e-9 {
        let (sl, ss, _) = min_rect(&support.poly);
        let (need, have) = if fl - sl > fs - ss {
            (fl, sl)
        } else {
            (fs, ss)
        };
        return Err(refuse(
            "DOES_NOT_FIT",
            format!(
                "does not fit: needs {need:.2} m, {} is {have:.2} m",
                support.owner
            ),
            need,
            have,
        ));
    }
    // Facing: the yaw is computed from each candidate position (below); here only the
    // target is resolved.
    let face_at: Option<P2> = match &spec.facing {
        Some(f) => {
            let c = item_center(scene, lib, f).ok_or_else(|| {
                refuse(
                    "UNKNOWN_TARGET",
                    format!("nothing called '{f}' to face"),
                    0.0,
                    0.0,
                )
            })?;
            Some(P2::new(c.x, c.y))
        }
        None => None,
    };
    let occ = occupancy(scene, lib, name, &support.owner)
        .map_err(|e| refuse("NO_ASSET", e.to_string(), 0.0, 0.0))?;
    let zb = support.z - z0;
    let free_fp = |fp: &[P2], p: P2| -> bool {
        let poly = shift(fp, p);
        if inside_poly(&poly, &support.poly, edge_margin(&support)) < -1e-9 {
            return false;
        }
        !occ.iter().any(|(o, a, b, _)| {
            let (lo, hi) = (zb + z0, zb + z1);
            lo < *b - 1e-3 && hi > *a + 1e-3 && overlap(&poly, o)
        })
    };
    // Yaw and footprint at a candidate footprint centre `c` (facing turns towards the
    // target from there; otherwise the yaw found above).
    let at = |c: P2| -> (f64, Vec<P2>) {
        match face_at {
            Some(t) if (t - c).length() > 1e-9 => {
                let d = t - c;
                let y = libm::atan2(d.x, -d.y);
                (y, footprint(&g.hull, q_of(y)).0)
            }
            _ => (yaw, fp.clone()),
        }
    };
    let n_row = spec.row.map_or(1, |r| r.0.max(1));
    let row_dir_pitch = |y: f64, fp: &[P2]| -> (P2, f64) {
        let t = match wall {
            Some((_, _, t, _)) => t,
            None => P2::new(y.cos(), y.sin()),
        };
        let ext = fp.iter().map(|p| p.dot(t)).fold(f64::MIN, f64::max)
            - fp.iter().map(|p| p.dot(t)).fold(f64::MAX, f64::min);
        (t, ext + spec.row.map_or(0.0, |r| r.1.max(0.0)))
    };
    // Candidate footprint centres, best first.
    let mut cands: Vec<P2> = Vec::new();
    let fc0 = poly2_centroid(&fp);
    if let Some((p0, t, pitch)) = row0 {
        // Later members of a row: exactly one slot.
        cands.push(P2::new(p0.x, p0.y) + fc0 + t * (k_in_row as f64 * pitch));
    } else if let Some((wp, n, t, half)) = wall {
        // Back touching the wall + gap: the footprint's extent against the normal.
        let back = fp.iter().map(|p| -(p.dot(n))).fold(f64::MIN, f64::max);
        let base = wp + n * (back + spec.gap.max(0.0) + 1e-3);
        let along_w = fp.iter().map(|p| p.dot(t)).fold(f64::MIN, f64::max)
            - fp.iter().map(|p| p.dot(t)).fold(f64::MAX, f64::min);
        let want = if let Some((row_n, spacing)) = spec.row {
            let total = row_n as f64 * along_w + (row_n as f64 - 1.0) * spacing;
            -total * 0.5 + along_w * 0.5
        } else if let Some((nm, _)) = &spec.near {
            item_center(scene, lib, nm).map_or(0.0, |c| P2::new(c.x, c.y).dot(t) - wp.dot(t))
        } else {
            0.0
        };
        let steps = ((half * 2.0) / 0.02) as i64;
        let mut s: Vec<f64> = (-steps..=steps).map(|k| k as f64 * 0.02).collect();
        s.push(want);
        s.sort_by(|a, b| {
            (a - want)
                .abs()
                .total_cmp(&(b - want).abs())
                .then(a.total_cmp(b))
        });
        cands.extend(s.into_iter().map(|u| base + t * u + fc0));
        let whole = |c: P2| -> bool {
            let (y, f) = at(c);
            let (rt, pitch) = row_dir_pitch(y, &f);
            let fc = poly2_centroid(&f);
            (0..n_row).all(|k| free_fp(&f, c - fc + rt * (k as f64 * pitch)))
        };
        if !cands.iter().any(|c| whole(*c)) {
            // Limiting number: largest free interval along the wall.
            let mut occ1: Vec<(f64, f64)> = occ
                .iter()
                .filter(|(o, _, _, _)| {
                    o.iter().map(|p| (*p - wp).dot(n)).fold(f64::MAX, f64::min)
                        < back * 2.0 + spec.gap + 0.01
                })
                .map(|(o, _, _, _)| {
                    let a = o.iter().map(|p| p.dot(t)).fold(f64::MAX, f64::min) - wp.dot(t);
                    let b = o.iter().map(|p| p.dot(t)).fold(f64::MIN, f64::max) - wp.dot(t);
                    (a, b)
                })
                .collect();
            occ1.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut gap_best = 0.0f64;
            let mut cur = -half;
            for (a, b) in occ1 {
                gap_best = gap_best.max(a - cur);
                cur = cur.max(b);
            }
            gap_best = gap_best.max(half - cur);
            let need = if let Some((row_n, spacing)) = spec.row {
                row_n as f64 * along_w + (row_n as f64 - 1.0) * spacing
            } else {
                along_w
            };
            return Err(refuse(
                "DOES_NOT_FIT",
                format!(
                    "does not fit against {}: needs {need:.2} m, largest gap is {:.2} m",
                    spec.against.clone().unwrap_or_default(),
                    gap_best.max(0.0)
                ),
                need,
                gap_best.max(0.0),
            ));
        }
    } else {
        let c0 = poly2_centroid(&support.poly);
        let mut anchor = if let Some(a) = against_item {
            a
        } else if let Some((nm, _)) = &spec.near {
            item_center(scene, lib, nm).map_or(c0, |c| P2::new(c.x, c.y))
        } else {
            c0
        };
        if n_row > 1 {
            // Centre the row on the anchor.
            let (rt, pitch) = row_dir_pitch(yaw, &fp);
            anchor = anchor - rt * ((n_row - 1) as f64 * pitch * 0.5);
        }
        let (lo, hi) = support.poly.iter().fold(
            (P2::new(f64::MAX, f64::MAX), P2::new(f64::MIN, f64::MIN)),
            |(a, b), p| {
                (
                    P2::new(a.x.min(p.x), a.y.min(p.y)),
                    P2::new(b.x.max(p.x), b.y.max(p.y)),
                )
            },
        );
        let step = 0.02;
        let nx = ((hi.x - lo.x) / step) as i64 + 1;
        let ny = ((hi.y - lo.y) / step) as i64 + 1;
        let mut grid: Vec<P2> = Vec::new();
        for i in 0..=nx {
            for j in 0..=ny {
                grid.push(P2::new(lo.x + i as f64 * step, lo.y + j as f64 * step));
            }
        }
        grid.push(anchor);
        let mut rng = Rng::stream(spec.seed, 0x5eed);
        let jit: Vec<f64> = grid.iter().map(|_| rng.uniform() * 1e-9).collect();
        let mut idx: Vec<usize> = (0..grid.len()).collect();
        idx.sort_by(|&x, &y| {
            ((grid[x] - anchor).length() + jit[x])
                .total_cmp(&((grid[y] - anchor).length() + jit[y]))
        });
        cands.extend(idx.into_iter().map(|k| grid[k]));
        if spec.centred && n_row == 1 {
            cands.retain(|c| (*c - anchor).length() <= CENTRED_TOL);
        }
        if let Some((nm, max)) = &spec.near {
            // Within `max` of the target's centre.
            let tc = item_center(scene, lib, nm).map_or(anchor, |c| P2::new(c.x, c.y));
            cands.retain(|c| (*c - tc).length() <= *max);
        }
    }
    // First candidate whose footprint (at its own yaw) is free — for member 0 of a row,
    // every slot of the row must be free.
    let pick = cands.into_iter().find_map(|c| {
        let (y, f) = at(c);
        let fc = poly2_centroid(&f);
        let p = c - fc;
        let ok = if row0.is_none() && n_row > 1 {
            let (rt, pitch) = row_dir_pitch(y, &f);
            (0..n_row).all(|k| free_fp(&f, p + rt * (k as f64 * pitch)))
        } else {
            free_fp(&f, p)
        };
        ok.then_some((p, y, f))
    });
    let Some((pos, yaw_c, fp_c)) = pick else {
        if row0.is_some() {
            return Err(refuse(
                "NO_FREE_SPOT",
                format!(
                    "row member {} does not fit at its slot (spacing {:.3} m)",
                    k_in_row + 1,
                    spec.row.map_or(0.0, |r| r.1)
                ),
                0.0,
                0.0,
            ));
        }
        let used: f64 = occ
            .iter()
            .map(|(o, _, _, _)| poly2::area(&poly2::clip(o, &support.poly)).abs())
            .sum();
        let have = (poly2::area(&support.poly).abs() - used).max(0.0);
        let need = poly2::area(&fp).abs() * n_row as f64;
        return Err(refuse(
            "NO_FREE_SPOT",
            format!(
                "no free spot on {}: footprint needs {need:.3} m2, {have:.3} m2 is free but not in one piece",
                support.owner
            ),
            need,
            have,
        ));
    };
    let row = (n_row > 1).then(|| row_dir_pitch(yaw_c, &fp_c));
    Ok(Resolved {
        q: q_of(yaw_c),
        pos: V3::new(pos.x, pos.y, zb),
        support,
        rest,
        row,
    })
}

fn poly2_centroid(p: &[P2]) -> P2 {
    if p.is_empty() {
        return P2::new(0.0, 0.0);
    }
    let s = p.iter().fold(P2::new(0.0, 0.0), |a, b| a + *b);
    s / p.len() as f64
}

/// Settles the named items together (others static) and returns their final poses.
pub fn settle(scene: &Scene, lib: &mut Library, names: &[&str]) -> Result<Vec<Pose>> {
    let world = world_of(scene, lib, names)?;
    let mut eng = Engine::new(&world, &super::rest::settle_profile())?;
    let idx: Vec<usize> = names
        .iter()
        .map(|n| {
            eng.index_of(n)
                .ok_or_else(|| WorldError::NotFound(n.to_string()))
        })
        .collect::<Result<_>>()?;
    let dt = eng.profile().dt;
    let (mut t, mut quiet) = (0.0, 0.0);
    while t < 4.0 {
        eng.step(&[]);
        t += dt;
        let moving = idx
            .iter()
            .any(|&i| eng.linvel(i).length() + eng.angvel(i).length() * 0.1 > 3e-3);
        quiet = if moving { 0.0 } else { quiet + dt };
        if t >= 0.3 && quiet >= 0.2 {
            break;
        }
    }
    Ok(idx.iter().map(|&i| eng.pose(i)).collect())
}

/// Penetration of an item into the room's floor and walls, metres.
pub fn room_penetration(room: Option<&Room>, verts: &[V3], pose: &Pose) -> f64 {
    let mut d = 0.0f64;
    for v in verts {
        let w = pose.transform_point(*v);
        d = d.max(-w.z);
        if let Some(r) = room {
            let (hw, hd) = (r.w * 0.5, r.d * 0.5);
            if w.z < r.h && w.z > 0.0 {
                let in_door = |wall: &str, u: f64| {
                    r.doors.iter().any(|dd| {
                        dd.wall == wall && (u - dd.offset).abs() < dd.width * 0.5 && w.z < dd.height
                    })
                };
                if w.y > hd && w.y < hd + WALL_T && !in_door("n", w.x) {
                    d = d.max(w.y - hd);
                }
                if w.y < -hd && w.y > -hd - WALL_T && !in_door("s", w.x) {
                    d = d.max(-hd - w.y);
                }
                if w.x > hw && w.x < hw + WALL_T && !in_door("e", w.y) {
                    d = d.max(w.x - hw);
                }
                if w.x < -hw && w.x > -hw - WALL_T && !in_door("w", w.y) {
                    d = d.max(-hw - w.x);
                }
            }
        }
    }
    d
}

/// Verifies one placed item against the scene: (penetration, support gap, supported).
pub fn verify(
    scene: &Scene,
    lib: &mut Library,
    name: &str,
    support: &Support,
) -> Result<(f64, f64, bool)> {
    let it = scene
        .item(name)
        .ok_or_else(|| WorldError::NotFound(name.into()))?
        .clone();
    let g = lib.geom(&it.asset)?;
    let p = it.pose();
    let mut pen = room_penetration(scene.room.as_ref(), &g.mesh.verts, &p);
    for o in &scene.items {
        if o.name == name {
            continue;
        }
        let go = lib.geom(&o.asset)?;
        pen = pen.max(penetration(&g, &p, &go, &o.pose()));
    }
    let (gap, ok) = rests_on(scene, lib, &g, &p, support);
    Ok((pen, gap, ok))
}

/// Contact of an item at a pose with its support, measured on the support's exact
/// geometry: the room floor plane, or the owner item's triangles (vertical rays under each
/// hull vertex of the item).
#[derive(Clone, Debug)]
pub struct ContactState {
    /// Smallest vertical clearance between the item's hull and the surface below it, metres
    /// (negative = the item is below the surface there).
    pub gap: f64,
    /// Hull vertices within [`CONTACT_TOL`] of the surface, projected.
    pub contacts: Vec<P2>,
    /// Steepest support slope under a contact, radians.
    pub slope: f64,
    /// Signed distance of the projected centre of mass inside the contact polygon, metres.
    pub com_margin: f64,
    /// Whether the centre of mass is over the support outline.
    pub over_support: bool,
}

/// A hull vertex counts as touching within this, metres.
pub const CONTACT_TOL: f64 = 1e-3;
/// Static test: the centre of mass must be this far inside the contact polygon, metres
/// (and the tipping angle at least [`super::rest::STATIC_TIP_DEG`]).
pub const STATIC_MARGIN: f64 = super::rest::STATIC_MARGIN;

/// Height of the support surface under `(x, y)` below `z_from`, and its upward normal.
fn surface_below(
    scene: &Scene,
    lib: &mut Library,
    support: &Support,
    x: f64,
    y: f64,
    z_from: f64,
) -> Option<(f64, V3)> {
    let owner = support.owner.split('.').next().unwrap_or("floor");
    if owner == "floor" {
        return Some((0.0, V3::Z));
    }
    let it = scene.item(owner)?;
    let g = lib.geom(&it.asset).ok()?;
    let p = it.pose();
    let inv = p.inverse();
    let o = inv.transform_point(V3::new(x, y, z_from));
    let d = inv.rotation * V3::new(0.0, 0.0, -1.0);
    use rapier3d_f64::parry::query::{Ray, RayCast};
    let hit = g
        .tri
        .cast_local_ray_and_get_normal(&Ray::new(o, d), 10.0, false)?;
    let z = z_from - hit.time_of_impact;
    let mut n = p.rotation * hit.normal;
    if n.z < 0.0 {
        n = -n;
    }
    Some((z, n.normalize_or_zero()))
}

/// Contact state of an item at pose `p` on `support`.
pub fn contact_state(
    scene: &Scene,
    lib: &mut Library,
    g: &super::scene::AssetGeom,
    p: &Pose,
    support: &Support,
) -> ContactState {
    let pts: Vec<V3> = g.hull.iter().map(|v| p.transform_point(*v)).collect();
    let top = pts.iter().map(|q| q.z).fold(f64::MIN, f64::max) + 0.01;
    let mut gaps: Vec<(P2, f64, V3)> = Vec::new();
    for q in &pts {
        if let Some((h, n)) = surface_below(scene, lib, support, q.x, q.y, top.max(q.z + 0.01)) {
            gaps.push((P2::new(q.x, q.y), q.z - h, n));
        }
    }
    let gap = gaps.iter().map(|g| g.1).fold(f64::MAX, f64::min);
    let contacts: Vec<P2> = gaps
        .iter()
        .filter(|g| g.1 <= gap.max(0.0) + CONTACT_TOL)
        .map(|g| g.0)
        .collect();
    let slope = gaps
        .iter()
        .filter(|g| g.1 <= gap.max(0.0) + CONTACT_TOL)
        .map(|g| libm::acos(g.2.z.clamp(-1.0, 1.0)))
        .fold(0.0, f64::max);
    let com = p.transform_point(v3(g.rec.com));
    let c2 = P2::new(com.x, com.y);
    let hull = poly2::convex_hull(&contacts);
    let com_margin = if hull.len() >= 3 {
        poly2::signed_distance(c2, &hull).0
    } else {
        f64::NEG_INFINITY
    };
    ContactState {
        gap: if gaps.is_empty() { f64::INFINITY } else { gap },
        contacts,
        slope,
        com_margin,
        over_support: poly2::signed_distance(c2, &support.poly).0 >= -STATIC_MARGIN,
    }
}

/// Whether a placed item rests on `support` (final verification, both placement paths):
/// within [`SUPPORT_TOL`] of the support's exact surface, centre of mass over the support
/// outline and over its own contact polygon (5 mm margin). Returns the gap and the verdict.
pub fn rests_on(
    scene: &Scene,
    lib: &mut Library,
    g: &super::scene::AssetGeom,
    p: &Pose,
    support: &Support,
) -> (f64, bool) {
    let c = contact_state(scene, lib, g, p, support);
    let ok = c.gap.abs() <= SUPPORT_TOL && c.over_support && c.com_margin >= -STATIC_MARGIN;
    (c.gap, ok)
}

/// Friction coefficient between an item's category material and its support.
fn support_friction(scene: &Scene, lib: &mut Library, category: &str, support: &Support) -> f64 {
    let a = super::body::surface_material(category);
    let owner = support.owner.split('.').next().unwrap_or("floor");
    let b = if owner == "floor" {
        crate::world::materials::find("wood")
            .unwrap_or_else(crate::world::materials::assumed_default)
    } else {
        scene
            .item(owner)
            .and_then(|it| lib.record(&it.asset).ok().map(|r| r.category.clone()))
            .map_or_else(crate::world::materials::assumed_default, |c| {
                super::body::surface_material(&c)
            })
    };
    crate::world::materials::pair_friction(&a, &b)
}

/// Outcome of the geometric (no simulation) rest.
struct StaticRest {
    pose: Pose,
    /// `None` when statically stable; otherwise why a dynamic settle is needed.
    unstable: Option<String>,
}

/// Drops the item along gravity onto the support's exact surface (zero penetration at the
/// first contact) and tests static stability: ≥ 3 contacts, centre of mass ≥
/// [`STATIC_MARGIN`] inside the contact polygon, every contact slope within the friction
/// cone (`tan θ ≤ μ`).
fn static_rest(
    scene: &Scene,
    lib: &mut Library,
    g: &super::scene::AssetGeom,
    pose: Pose,
    support: &Support,
    mu: f64,
) -> StaticRest {
    let mut p = pose;
    let c0 = contact_state(scene, lib, g, &p, support);
    if c0.gap.is_finite() {
        p.translation.z -= c0.gap;
    }
    let c = contact_state(scene, lib, g, &p, support);
    let low = g
        .hull
        .iter()
        .map(|v| p.transform_point(*v).z)
        .fold(f64::MAX, f64::min);
    let com_h = p.transform_point(v3(g.rec.com)).z - low;
    let unstable = if !c.gap.is_finite() {
        Some("no support surface under it".to_string())
    } else if c.contacts.len() < 3 || c.com_margin == f64::NEG_INFINITY {
        Some(format!("{} contact point(s)", c.contacts.len()))
    } else if !super::rest::statically_stable(c.com_margin, com_h) {
        Some(format!(
            "centre of mass {:.1} mm inside its contact, tipping angle {:.1} deg (needs {:.0} mm and {:.0} deg)",
            c.com_margin * 1000.0,
            libm::atan2(c.com_margin, com_h).to_degrees(),
            STATIC_MARGIN * 1000.0,
            super::rest::STATIC_TIP_DEG
        ))
    } else if c.slope.tan() > mu {
        Some(format!(
            "support slope {:.1} deg exceeds friction (mu {mu:.2})",
            c.slope.to_degrees()
        ))
    } else {
        None
    };
    // Rocking: on a level support, an item whose contact band misses its centre of mass
    // (uneven legs, a base off by a degree) tips quasi-statically about its contact edge
    // until it rests; done geometrically when the tilt stays within ROCK_DEG.
    if unstable.is_some() && c.gap.is_finite() && c.slope < 1f64.to_radians() {
        if let Some(p2) = rock(g, &p) {
            let mut q = p2;
            let c1 = contact_state(scene, lib, g, &q, support);
            if c1.gap.is_finite() {
                q.translation.z -= c1.gap;
                let c2 = contact_state(scene, lib, g, &q, support);
                let low = g
                    .hull
                    .iter()
                    .map(|v| q.transform_point(*v).z)
                    .fold(f64::MAX, f64::min);
                let h = q.transform_point(v3(g.rec.com)).z - low;
                if c2.contacts.len() >= 3
                    && super::rest::statically_stable(c2.com_margin, h)
                    && c2.slope.tan() <= mu
                {
                    return StaticRest {
                        pose: q,
                        unstable: None,
                    };
                }
            }
        }
    }
    StaticRest { pose: p, unstable }
}

/// Largest tilt the geometric rock may apply, degrees.
pub const ROCK_DEG: f64 = 5.0;

/// The pose after quasi-static tipping on a level plane: while the centre of mass is not
/// over the contact polygon (hull points within 0.1 mm of the lowest), the body turns about
/// the contact edge or point nearest the centre of mass, toward it, until the next hull
/// point touches. `None` when the total tilt would exceed [`ROCK_DEG`] (then it is
/// simulated). The first pivot keeps its world position.
fn rock(g: &super::scene::AssetGeom, p: &Pose) -> Option<Pose> {
    let com = v3(g.rec.com);
    let mut d = (p.rotation.inverse() * V3::new(0.0, 0.0, -1.0)).normalize();
    let d0 = d;
    let mut pivot_local: Option<V3> = None;
    for _ in 0..32 {
        let low = g.hull.iter().map(|v| v.dot(d)).fold(f64::MIN, f64::max);
        let u = d.any_orthonormal_vector();
        let w = d.cross(u);
        let to2 = |v: V3| P2::new(v.dot(u), v.dot(w));
        let c: Vec<P2> = g
            .hull
            .iter()
            .filter(|v| v.dot(d) >= low - 1e-4)
            .map(|v| to2(*v))
            .collect();
        let poly = poly2::convex_hull(&c);
        let c2 = to2(com);
        let (m, q2) = if poly.is_empty() {
            (f64::NEG_INFINITY, c2)
        } else {
            poly2::signed_distance(c2, &poly)
        };
        if poly.len() >= 3 && m >= 0.0 {
            break;
        }
        let tv = c2 - q2;
        if tv.length() < 1e-9 {
            return None;
        }
        let tv = tv / tv.length();
        let t = (u * tv.x + w * tv.y).normalize();
        let q3 = u * q2.x + w * q2.y + d * low;
        if pivot_local.is_none() {
            pivot_local = Some(q3);
        }
        // Smallest tip angle that brings another hull point down to the plane.
        let mut best = f64::MAX;
        for v in &g.hull {
            let r = (*v - q3).dot(t);
            let h = low - v.dot(d);
            if r > 1e-6 && h > 1e-6 {
                best = best.min(libm::atan2(h, r));
            }
        }
        if !best.is_finite() || best == f64::MAX {
            return None;
        }
        d = (d * best.cos() + t * best.sin()).normalize();
        if libm::acos(d.dot(d0).clamp(-1.0, 1.0)).to_degrees() > ROCK_DEG {
            return None;
        }
    }
    let pivot_local = pivot_local?;
    let delta = Quat::from_rotation_arc(p.rotation * d, V3::new(0.0, 0.0, -1.0));
    let rot = (delta * p.rotation).normalize();
    let a = p.transform_point(pivot_local);
    let mut q = Pose::from_parts(p.translation, rot);
    let b2 = q.transform_point(pivot_local);
    q.translation.x += a.x - b2.x;
    q.translation.y += a.y - b2.y;
    Some(q)
}

/// Places one asset (or a row of them) and settles; the scene is changed only on success.
pub fn add(
    scene: &mut Scene,
    lib: &mut Library,
    asset: &str,
    name: &str,
    spec: &Spec,
    text: &str,
) -> std::result::Result<Vec<Placed>, Refusal> {
    let n = spec.row.map_or(1, |r| r.0.max(1));
    let names: Vec<String> = if n == 1 {
        vec![name.to_string()]
    } else {
        (1..=n).map(|k| format!("{name}_{k}")).collect()
    };
    for nm in &names {
        if scene.item(nm).is_some() {
            return Err(refuse(
                "NAME_TAKEN",
                format!("'{nm}' already exists"),
                0.0,
                0.0,
            ));
        }
    }
    let mut trial = scene.clone();
    let mut resolved = Vec::new();
    let mut row0: Option<RowStart> = None;
    for (k, nm) in names.iter().enumerate() {
        let r = resolve(&trial, lib, asset, nm, spec, k, row0)?;
        if k == 0 {
            row0 = r.row.map(|(t, pitch)| (r.pos, t, pitch));
        }
        let rel = Rel {
            facing: spec.facing.clone(),
            near: spec.near.clone(),
            centred: spec.centred && n == 1,
            row_after: match (k, row0) {
                (1.., Some((_, t, pitch))) => Some((names[k - 1].clone(), pitch, [t.x, t.y])),
                _ => None,
            },
        };
        trial.items.push(Item {
            name: nm.clone(),
            asset: asset.to_string(),
            pose: pose_arr(&Pose::from_parts(r.pos + V3::new(0.0, 0.0, 2e-3), r.q)),
            rest: r.rest.clone(),
            how: text.to_string(),
            support: spec
                .inside
                .clone()
                .or_else(|| spec.on.clone())
                .unwrap_or_else(|| "floor".into()),
            inside: spec.inside.is_some(),
            against_wall: spec
                .against
                .as_ref()
                .filter(|a| a.starts_with("wall_"))
                .map(|a| (a.clone(), spec.gap.max(0.0))),
            drift: 0.0,
            settled: None,
            rel,
        });
        resolved.push(r);
    }
    settle_and_check(scene, trial, lib, &names, &resolved)
}

fn settle_and_check(
    scene: &mut Scene,
    mut trial: Scene,
    lib: &mut Library,
    names: &[String],
    resolved: &[Resolved],
) -> std::result::Result<Vec<Placed>, Refusal> {
    // 1. Geometric rest for every item (in order: later items may stand on earlier ones).
    let mut poses: Vec<Pose> = Vec::new();
    let mut reasons: Vec<Option<String>> = Vec::new();
    for (nm, r) in names.iter().zip(resolved) {
        let asset = trial.item(nm).map(|i| i.asset.clone()).unwrap_or_default();
        let g = lib
            .geom(&asset)
            .map_err(|e| refuse("NO_ASSET", e.to_string(), 0.0, 0.0))?;
        let mu = support_friction(&trial, lib, &g.rec.category, &r.support);
        let st = static_rest(
            &trial,
            lib,
            &g,
            Pose::from_parts(r.pos, r.q),
            &r.support,
            mu,
        );
        let mut pose = st.pose;
        // Wall contact by projection along the wall normal (a rock can move the back).
        if st.unstable.is_none() {
            let wall = trial.item(nm).and_then(|i| i.against_wall.clone());
            if let (Some((w, want)), Some(room)) = (wall, trial.room.as_ref()) {
                if let Some((wp, n, _, _)) = wall_frame(room, &w) {
                    let back = g
                        .hull
                        .iter()
                        .map(|v| {
                            let q = pose.transform_point(*v);
                            (P2::new(q.x, q.y) - wp).dot(n)
                        })
                        .fold(f64::MAX, f64::min);
                    let shift = want + 1e-3 - back;
                    pose.translation.x += n.x * shift;
                    pose.translation.y += n.y * shift;
                }
            }
        }
        if let Some(it) = trial.items.iter_mut().find(|i| &i.name == nm) {
            it.pose = pose_arr(&pose);
        }
        poses.push(pose);
        reasons.push(st.unstable);
    }
    // 2. Dynamic settle only for the statically unstable ones (the rest stay fixed).
    let dyn_names: Vec<&str> = names
        .iter()
        .zip(&reasons)
        .filter(|(_, r)| r.is_some())
        .map(|(n, _)| n.as_str())
        .collect();
    let mut snaps = vec![0.0; names.len()];
    if !dyn_names.is_empty() {
        for (k, nm) in names.iter().enumerate() {
            if reasons[k].is_some() {
                if let Some(it) = trial.items.iter_mut().find(|i| &i.name == nm) {
                    let mut p = poses[k];
                    p.translation.z += 2e-3;
                    it.pose = pose_arr(&p);
                }
            }
        }
        let settled = settle(&trial, lib, &dyn_names)
            .map_err(|e| refuse("SETTLE_FAILED", e.to_string(), 0.0, 0.0))?;
        let mut it_settled = settled.into_iter();
        for (k, nm) in names.iter().enumerate() {
            if reasons[k].is_none() {
                continue;
            }
            let Some(mut p) = it_settled.next() else {
                break;
            };
            // Remove the solver's vertical contact slop against the exact support.
            let asset = trial.item(nm).map(|i| i.asset.clone()).unwrap_or_default();
            let g = lib
                .geom(&asset)
                .map_err(|e| refuse("NO_ASSET", e.to_string(), 0.0, 0.0))?;
            let c = contact_state(&trial, lib, &g, &p, &resolved[k].support);
            if c.gap.is_finite() && c.gap < 0.0 {
                p.translation.z -= c.gap;
                snaps[k] = -c.gap;
            }
            poses[k] = p;
            if let Some(it) = trial.items.iter_mut().find(|i| &i.name == nm) {
                it.pose = pose_arr(&p);
            }
        }
    }
    let mut out = Vec::new();
    for ((((nm, r), p), snap), why) in names
        .iter()
        .zip(resolved)
        .zip(&poses)
        .zip(&snaps)
        .zip(&reasons)
    {
        let (pen, gap, supported) = verify(&trial, lib, nm, &r.support)
            .map_err(|e| refuse("VERIFY_FAILED", e.to_string(), 0.0, 0.0))?;
        let drift = (V3::new(p.translation.x, p.translation.y, 0.0)
            - V3::new(r.pos.x, r.pos.y, 0.0))
        .length();
        let tilt = {
            let a = r.q * V3::Z;
            let b = p.rotation * V3::Z;
            libm::atan2(a.cross(b).length(), a.dot(b)).to_degrees()
        };
        if pen > PEN_TOL {
            return Err(refuse(
                "PENETRATES",
                format!("{nm} would penetrate {:.1} mm after settling", pen * 1000.0),
                PEN_TOL,
                pen,
            ));
        }
        if !supported {
            return Err(refuse(
                "UNSUPPORTED",
                format!(
                    "{nm} does not rest on {} (gap {:.1} mm or centre of mass off it)",
                    r.support.owner,
                    gap * 1000.0
                ),
                SUPPORT_TOL,
                gap.abs(),
            ));
        }
        let violated = match trial.item(nm).cloned() {
            Some(it) => relation_errors(&trial, lib, &it)
                .map_err(|e| refuse("VERIFY_FAILED", e.to_string(), 0.0, 0.0))?,
            None => Vec::new(),
        };
        if !violated.is_empty() {
            return Err(refuse(
                "RELATION_VIOLATED",
                format!("{nm}: {}", violated.join("; ")),
                0.0,
                0.0,
            ));
        }
        if let Some(it) = trial.items.iter_mut().find(|i| &i.name == nm) {
            it.drift = crate::assets::record::r(drift, 6);
            it.settled = why.clone();
        }
        let mut notes = Vec::new();
        if *snap > 0.0 {
            notes.push(format!("snap {:.2} mm", snap * 1000.0));
        }
        match why {
            None if tilt > 0.05 => {
                notes.push(format!("static, rocked {tilt:.1} deg onto its base"))
            }
            None => notes.push("static".into()),
            Some(w) => notes.push(format!(
                "MOVED {:.1} mm, {tilt:.1} deg while settling: {w}",
                drift * 1000.0
            )),
        }
        out.push(Placed {
            name: nm.clone(),
            asset: trial.item(nm).map(|i| i.asset.clone()).unwrap_or_default(),
            rest: r.rest.clone(),
            pose: *p,
            drift,
            tilt_deg: tilt,
            penetration: pen,
            support_gap: gap,
            supported,
            relation_err: drift,
            dynamic: why.is_some(),
            notes,
        });
    }
    trial.rev += 1;
    *scene = trial;
    Ok(out)
}

/// Stochastic dressing: `n` assets (cycled from `assets`, chosen per seed) at uniform
/// random positions and yaws on a support, non-overlapping footprints, settled together.
#[expect(clippy::too_many_arguments, reason = "one statement maps to one call")]
pub fn scatter(
    scene: &mut Scene,
    lib: &mut Library,
    assets: &[String],
    n: usize,
    target: &str,
    inside: bool,
    prefix: &str,
    seed: u64,
    text: &str,
) -> std::result::Result<Vec<Placed>, Refusal> {
    if assets.is_empty() || n == 0 {
        return Err(refuse("NOTHING_TO_SCATTER", "no assets".into(), 0.0, 0.0));
    }
    let support = support_of(scene, lib, target, inside)?;
    // Keep only assets that can fit the surface at some yaw and under its headroom.
    let (sl, ss, _) = min_rect(&support.poly);
    let mut pool = Vec::new();
    let mut limit = (f64::MAX, String::new(), 0.0, 0.0);
    for a in assets {
        let g = lib
            .geom(a)
            .map_err(|e| refuse("NO_ASSET", e.to_string(), 0.0, 0.0))?;
        let (_, q_rest) = rest_rotation(&g.rec, None);
        let (fp, z0, z1) = footprint(&g.hull, q_rest);
        let (fl, fs, _) = min_rect(&fp);
        let short_by = (fl - sl).max(fs - ss);
        let head_by = support.headroom.map_or(f64::MIN, |h| (z1 - z0) - h);
        if short_by <= 0.0 && head_by <= 0.0 {
            pool.push(a.clone());
        } else if short_by.max(head_by) < limit.0 {
            limit = if head_by > short_by {
                (
                    head_by,
                    format!(
                        "{a} needs {:.2} m height, headroom is {:.2} m",
                        z1 - z0,
                        support.headroom.unwrap_or(0.0)
                    ),
                    z1 - z0,
                    support.headroom.unwrap_or(0.0),
                )
            } else if fl - sl > fs - ss {
                (
                    short_by,
                    format!("{a} needs {fl:.2} m, {} is {sl:.2} m", support.owner),
                    fl,
                    sl,
                )
            } else {
                (
                    short_by,
                    format!("{a} needs {fs:.2} m, {} is {ss:.2} m", support.owner),
                    fs,
                    ss,
                )
            };
        }
    }
    if pool.is_empty() {
        return Err(refuse(
            "DOES_NOT_FIT",
            format!("does not fit: {}", limit.1),
            limit.2,
            limit.3,
        ));
    }
    let assets = &pool;
    let mut rng = Rng::stream(seed, 0x5ca7);
    let mut trial = scene.clone();
    let mut names = Vec::new();
    let mut resolved = Vec::new();
    let (lo, hi) = support.poly.iter().fold(
        (P2::new(f64::MAX, f64::MAX), P2::new(f64::MIN, f64::MIN)),
        |(a, b), p| {
            (
                P2::new(a.x.min(p.x), a.y.min(p.y)),
                P2::new(b.x.max(p.x), b.y.max(p.y)),
            )
        },
    );
    let mut k = 1;
    for i in 0..n {
        let asset = &assets[(rng.next_u64() % assets.len() as u64) as usize];
        let g = lib
            .geom(asset)
            .map_err(|e| refuse("NO_ASSET", e.to_string(), 0.0, 0.0))?;
        let (rest, q_rest) = rest_rotation(&g.rec, None);
        while scene.item(&format!("{prefix}_{k}")).is_some() {
            k += 1;
        }
        let name = format!("{prefix}_{k}");
        k += 1;
        let occ = occupancy(&trial, lib, &name, &support.owner)
            .map_err(|e| refuse("NO_ASSET", e.to_string(), 0.0, 0.0))?;
        let mut placed = None;
        for _ in 0..400 {
            let quarter = (rng.next_u64() % 4) as f64 * std::f64::consts::FRAC_PI_2;
            let yaw = support.yaw + quarter + rng.range(-0.26, 0.26);
            let q = (yaw_quat(yaw) * q_rest).normalize();
            let (fp, z0, z1) = footprint(&g.hull, q);
            if let Some(h) = support.headroom {
                if z1 - z0 > h {
                    return Err(refuse(
                        "NO_HEADROOM",
                        format!(
                            "does not fit: needs {:.3} m height, headroom is {h:.3} m",
                            z1 - z0
                        ),
                        z1 - z0,
                        h,
                    ));
                }
            }
            let c = P2::new(rng.range(lo.x, hi.x), rng.range(lo.y, hi.y));
            let poly = shift(&fp, c);
            if inside_poly(&poly, &support.poly, edge_margin(&support)) < 0.0 {
                continue;
            }
            let zb = support.z - z0;
            if occ
                .iter()
                .any(|(o, a, b, _)| zb + z0 < *b - 1e-3 && zb + z1 > *a + 1e-3 && overlap(&poly, o))
            {
                continue;
            }
            placed = Some((q, V3::new(c.x, c.y, zb)));
            break;
        }
        let Some((q, pos)) = placed else {
            return Err(refuse(
                "NO_FREE_SPOT",
                format!(
                    "placed {i} of {n}: no free spot left on {} after 400 seeded tries",
                    support.owner
                ),
                n as f64,
                i as f64,
            ));
        };
        trial.items.push(Item {
            name: name.clone(),
            asset: asset.clone(),
            pose: pose_arr(&Pose::from_parts(pos + V3::new(0.0, 0.0, 2e-3), q)),
            rest: rest.clone(),
            how: text.to_string(),
            support: target.to_string(),
            inside,
            against_wall: None,
            drift: 0.0,
            settled: None,
            rel: Rel::default(),
        });
        resolved.push(Resolved {
            q,
            pos,
            support: support.clone(),
            rest,
            row: None,
        });
        names.push(name);
    }
    settle_and_check(scene, trial, lib, &names, &resolved)
}

/// Centre of an item's footprint (its convex hull projected), world xy.
fn footprint_centre(g: &super::scene::AssetGeom, p: &Pose) -> P2 {
    let pts: Vec<P2> = g
        .hull
        .iter()
        .map(|v| {
            let q = p.transform_point(*v);
            P2::new(q.x, q.y)
        })
        .collect();
    poly2_centroid(&poly2::convex_hull(&pts))
}

/// Relations of `it` that its final pose violates, each with the measured number.
pub fn relation_errors(scene: &Scene, lib: &mut Library, it: &Item) -> Result<Vec<String>> {
    let g = lib.geom(&it.asset)?;
    let p = it.pose();
    let c = footprint_centre(&g, &p);
    let front = p.rotation * V3::new(0.0, -1.0, 0.0);
    let f2 = P2::new(front.x, front.y);
    let ang = |a: P2, b: P2| {
        libm::atan2(a.x * b.y - a.y * b.x, a.dot(b))
            .to_degrees()
            .abs()
    };
    let mut out = Vec::new();
    if let (Some((w, want)), Some(room)) = (&it.against_wall, &scene.room) {
        if let Some((wp, n, _, _)) = wall_frame(room, w) {
            let back = g
                .hull
                .iter()
                .map(|v| {
                    let q = p.transform_point(*v);
                    (P2::new(q.x, q.y) - wp).dot(n)
                })
                .fold(f64::MAX, f64::min);
            let e = (back - want - 1e-3).abs();
            if e > WALL_TOL {
                out.push(format!("against {w}: back gap off by {:.1} mm", e * 1000.0));
            }
            let a = ang(f2, n);
            if a > FACING_TOL_DEG {
                out.push(format!("against {w}: front {a:.0} deg from the room"));
            }
        }
    }
    if let Some(f) = &it.rel.facing {
        if let Some(t) = item_center(scene, lib, f) {
            let d = P2::new(t.x, t.y) - c;
            if d.length() > 1e-6 {
                let a = ang(f2, d);
                if a > FACING_TOL_DEG {
                    out.push(format!("facing {f}: {a:.0} deg off"));
                }
            }
        }
    }
    if let Some((nm, max)) = &it.rel.near {
        if let Some(t) = item_center(scene, lib, nm) {
            let d = (P2::new(t.x, t.y) - c).length();
            if d > max + 1e-3 {
                out.push(format!("near {nm}: {d:.2} m (max {max:.2} m)"));
            }
        }
    }
    if it.rel.centred {
        if let Ok(sup) = support_of(scene, lib, &it.support, it.inside) {
            let d = (poly2_centroid(&sup.poly) - c).length();
            if d > CENTRED_TOL {
                out.push(format!("centred: {:.1} cm off", d * 100.0));
            }
        }
    }
    if let Some((prev, pitch, dir)) = &it.rel.row_after {
        if let Some(pi) = scene.item(prev) {
            let gp = lib.geom(&pi.asset)?;
            let cp = footprint_centre(&gp, &pi.pose());
            let d = c - cp;
            let along = d.dot(P2::new(dir[0], dir[1]));
            let across = (d - P2::new(dir[0], dir[1]) * along).length();
            if (along - pitch).abs() > ROW_TOL || across > ROW_TOL {
                out.push(format!(
                    "row after {prev}: pitch {along:.3} m (wanted {pitch:.3}), {:.1} mm out of line",
                    across * 1000.0
                ));
            }
        }
    }
    Ok(out)
}

/// One item's verification in a finished scene.
#[derive(Clone, Debug, serde::Serialize)]
pub struct Check {
    pub name: String,
    pub asset: String,
    pub support: String,
    pub penetration: f64,
    /// With what the deepest penetration is.
    pub with: String,
    pub support_gap: f64,
    pub supported: bool,
    pub drift: f64,
    /// Why it was settled by simulation (`None` = static placement).
    pub settled: Option<String>,
    /// Relations its final pose violates (empty = all hold).
    pub relation_violations: Vec<String>,
    /// |measured back-to-wall gap − requested gap − 1 mm clearance|, metres.
    pub wall_gap_err: Option<f64>,
}

/// Re-verifies every item of a scene against all others and the room.
pub fn check_scene(scene: &Scene, lib: &mut Library) -> Result<Vec<Check>> {
    let mut out = Vec::new();
    for it in &scene.items {
        let g = lib.geom(&it.asset)?;
        let p = it.pose();
        let mut pen = room_penetration(scene.room.as_ref(), &g.mesh.verts, &p);
        let mut with = if pen > 0.0 {
            "room".to_string()
        } else {
            String::new()
        };
        for o in &scene.items {
            if o.name == it.name {
                continue;
            }
            let go = lib.geom(&o.asset)?;
            let d = penetration(&g, &p, &go, &o.pose());
            if d > pen {
                pen = d;
                with = o.name.clone();
            }
        }
        let (gap, supported) = match support_of(scene, lib, &it.support, it.inside) {
            Ok(sup) => rests_on(scene, lib, &g, &p, &sup),
            Err(_) => (f64::NAN, false),
        };
        let wall_gap_err = match (&it.against_wall, &scene.room) {
            (Some((w, want)), Some(r)) => wall_frame(r, w).map(|(wp, n, _, _)| {
                let back = g
                    .hull
                    .iter()
                    .map(|v| {
                        let q = p.transform_point(*v);
                        (P2::new(q.x, q.y) - wp).dot(n)
                    })
                    .fold(f64::MAX, f64::min);
                (back - want - 1e-3).abs()
            }),
            _ => None,
        };
        out.push(Check {
            name: it.name.clone(),
            asset: it.asset.clone(),
            support: it.support.clone(),
            penetration: pen,
            with,
            support_gap: gap,
            supported,
            drift: it.drift,
            settled: it.settled.clone(),
            relation_violations: relation_errors(scene, lib, it)?,
            wall_gap_err,
        });
    }
    Ok(out)
}
