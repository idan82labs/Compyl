//! Placement helpers shared by `make`, `put` and `pattern`: bounds, things carried along,
//! moves, and the free-spot search (the graph session's `put … in` search, generalised to
//! things that do not exist yet).

use std::collections::BTreeSet;

use crate::graph::derive::{is_thing, Derived};
use crate::graph::journal::{pose_arr, Op};
use crate::graph::store::{stem, Graph, NodeId};
use crate::math::V3;

/// Up-frame bounds of a node (aggregate for containers).
pub fn bounds(g: &Graph, d: &mut Derived, id: NodeId) -> Option<(V3, V3)> {
    d.agg(g, id).bounds
}

/// Things moved along with `id` (resting on it, transitively).
pub fn carried(g: &Graph, d: &mut Derived, id: NodeId) -> Vec<NodeId> {
    let mut out = vec![id];
    let mut k = 0;
    while k < out.len() {
        let x = out[k];
        k += 1;
        if out.len() > 10_000 {
            break;
        }
        for c in d.local(g, x).carried.clone() {
            if !out.contains(&c) {
                out.push(c);
            }
        }
    }
    out
}

/// Pose ops moving `targets` (and what rests on them; a container moves all its things)
/// by a world vector.
pub fn move_ops(g: &Graph, d: &mut Derived, targets: &[NodeId], delta: V3) -> Vec<Op> {
    let mut set: Vec<NodeId> = Vec::new();
    for &t in targets {
        if is_thing(g, t) {
            for c in carried(g, d, t) {
                if !set.contains(&c) {
                    set.push(c);
                }
            }
        } else {
            for c in g.descendants(t) {
                if is_thing(g, c) && !set.contains(&c) {
                    set.push(c);
                }
            }
        }
    }
    set.into_iter()
        .map(|x| {
            let mut p = g.node(x).params.pose;
            p.translation += delta;
            Op::SetPose {
                path: g.path(x),
                pose: pose_arr(&p),
            }
        })
        .collect()
}

/// The world move that puts `x` (up-frame bounds `xlo..xhi`) on top of `y`: centred over it
/// when they overlap in plan, else at the nearest place on its top.
pub fn on_delta(d: &Derived, xlo: V3, xhi: V3, ylo: V3, yhi: V3) -> V3 {
    let half = (xhi - xlo) * 0.5;
    let c = (xlo + xhi) * 0.5;
    let clamp = |v: f64, lo: f64, hi: f64, h: f64| {
        if hi - lo <= 2.0 * h {
            (lo + hi) * 0.5
        } else {
            v.clamp(lo + h, hi - h)
        }
    };
    let over = xlo.x < yhi.x && xhi.x > ylo.x && xlo.y < yhi.y && xhi.y > ylo.y;
    let (nx, ny) = if over {
        (c.x, c.y)
    } else {
        (
            clamp(c.x, ylo.x, yhi.x, half.x),
            clamp(c.y, ylo.y, yhi.y, half.y),
        )
    };
    d.rules.from_up(V3::new(nx - c.x, ny - c.y, yhi.z - xlo.z))
}

/// A free spot inside container `room` for a box of up-frame bounds `xlo..xhi`, nearest to
/// its current centre: standing on the surface its peers (same name stem) stand on, or on
/// the floor; touching nothing; outside door zones. Returns the world move. `x` is the thing
/// being moved (`None` for a thing about to be made, named `name`).
pub fn free_spot(
    g: &Graph,
    d: &mut Derived,
    x: Option<NodeId>,
    name: &str,
    room: NodeId,
    xlo: V3,
    xhi: V3,
) -> Result<V3, String> {
    let ext = d
        .group_memo(g, room)
        .extent
        .or(d.agg(g, room).bounds)
        .ok_or_else(|| format!("{} has no extent", g.label(room)))?;
    let half = (xhi - xlo) * 0.5;
    let c = (xlo + xhi) * 0.5;
    let step = 0.25;
    let (x0, x1) = (ext.0.x + half.x + 0.05, ext.1.x - half.x - 0.05);
    let (y0, y1) = (ext.0.y + half.y + 0.05, ext.1.y - half.y - 0.05);
    if x1 < x0 || y1 < y0 {
        return Err(format!("{name} does not fit in {}", g.label(room)));
    }
    let tx = c.x.clamp(x0, x1);
    let ty = c.y.clamp(y0, y1);
    let axis = |t: f64, lo: f64, hi: f64| -> Vec<f64> {
        let mut v = vec![t, lo, hi];
        for k in 1..=200 {
            let a = t - step * k as f64;
            let b = t + step * k as f64;
            if a >= lo {
                v.push(a);
            }
            if b <= hi {
                v.push(b);
            }
            if a < lo && b > hi {
                break;
            }
        }
        v
    };
    let mut cands = Vec::new();
    for (i, px) in axis(tx, x0, x1).into_iter().enumerate() {
        for (j, py) in axis(ty, y0, y1).into_iter().enumerate() {
            cands.push(((px - tx).powi(2) + (py - ty).powi(2), i, j, px, py));
        }
    }
    cands.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
    let carried = match x {
        Some(x) => carried(g, d, x),
        None => Vec::new(),
    };
    let w = d.rules.door_clear;
    let st = stem(name).to_string();
    let mut surfaces: BTreeSet<NodeId> = BTreeSet::new();
    for k in g.descendants(room) {
        if Some(k) != x && is_thing(g, k) && stem(&g.node(k).name) == st && !carried.contains(&k) {
            for sp in d.local(g, k).supports.clone() {
                if !carried.contains(&sp) && Some(sp) != x {
                    surfaces.insert(sp);
                }
            }
        }
    }
    let ground = d.rules.ground;
    for (_, _, _, px, py) in cands.into_iter().take(4000) {
        let top = if surfaces.is_empty() {
            ext.0.z + 0.5
        } else {
            ext.1.z
        };
        let flo = V3::new(px - half.x + 0.01, py - half.y + 0.01, ext.0.z - 0.5);
        let fhi = V3::new(px + half.x - 0.01, py + half.y - 0.01, top);
        let mut best: Option<(V3, V3)> = None;
        for k in d.in_box(flo, fhi) {
            if carried.contains(&k) || (!surfaces.is_empty() && !surfaces.contains(&k)) {
                continue;
            }
            if let Some((klo, khi)) = d.bounds(k) {
                if khi.z <= top && best.is_none_or(|b| khi.z > b.1.z) {
                    best = Some((klo, khi));
                }
            }
        }
        let fz = match best {
            Some((klo, khi)) => {
                if px - half.x < klo.x - 1e-6
                    || px + half.x > khi.x + 1e-6
                    || py - half.y < klo.y - 1e-6
                    || py + half.y > khi.y + 1e-6
                {
                    continue;
                }
                khi.z
            }
            // A new thing in a place without a slab stands on the ground.
            None if x.is_none() && surfaces.is_empty() && (ext.0.z - ground).abs() < 0.01 => ground,
            None => continue,
        };
        let lo = V3::new(px - half.x, py - half.y, fz + 0.001);
        let hi = V3::new(px + half.x, py + half.y, fz + 2.0 * half.z);
        if d.in_box(lo, hi).iter().any(|h| !carried.contains(h)) {
            continue;
        }
        let near = d.in_box(lo - V3::new(w, w, 0.0), hi + V3::new(w, w, 0.0));
        let blocked = near
            .iter()
            .any(|&k| matches!(stem(&g.node(k).name), "door" | "doorway"));
        if blocked {
            continue;
        }
        let du = V3::new(px - c.x, py - c.y, fz - xlo.z);
        return Ok(d.rules.from_up(du));
    }
    Err(format!("no free spot for {name} in {}", g.label(room)))
}

/// A free spot on the top of thing `y` for a box of half extents `half` (up frame), nearest
/// to the top's centre, touching nothing. Returns the up-frame base centre.
pub fn spot_on_top(g: &Graph, d: &mut Derived, y: NodeId, half: V3) -> Option<V3> {
    spot_on_top_ignoring(g, d, y, half, &[])
}

/// [`spot_on_top`], not counting `ignore` (the thing being moved and what it carries).
pub fn spot_on_top_ignoring(
    g: &Graph,
    d: &mut Derived,
    y: NodeId,
    half: V3,
    ignore: &[NodeId],
) -> Option<V3> {
    let (ylo, yhi) = bounds(g, d, y)?;
    let (x0, x1) = (ylo.x + half.x, yhi.x - half.x);
    let (y0, y1) = (ylo.y + half.y, yhi.y - half.y);
    let cx = (ylo.x + yhi.x) * 0.5;
    let cy = (ylo.y + yhi.y) * 0.5;
    if x1 < x0 - 1e-9 || y1 < y0 - 1e-9 {
        return None;
    }
    let step = (half.x.min(half.y) * 0.5).max(0.01);
    let mut cands = Vec::new();
    let nx = (((x1 - x0) / step).floor() as i64).clamp(0, 400);
    let ny = (((y1 - y0) / step).floor() as i64).clamp(0, 400);
    for i in 0..=nx {
        for j in 0..=ny {
            let px = x0 + step * i as f64;
            let py = y0 + step * j as f64;
            cands.push(((px - cx).powi(2) + (py - cy).powi(2), i, j, px, py));
        }
    }
    cands.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
    for (_, _, _, px, py) in cands.into_iter().take(20_000) {
        let lo = V3::new(px - half.x, py - half.y, yhi.z + 0.001);
        let hi = V3::new(px + half.x, py + half.y, yhi.z + 2.0 * half.z);
        if d.in_box(lo, hi).iter().all(|k| ignore.contains(k)) {
            return Some(V3::new(px, py, yhi.z));
        }
    }
    None
}
