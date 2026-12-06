//! View queries (screen share, visibility, occluders) against an independent per-pixel
//! ray-cast id buffer at twice the resolution (own ray–triangle test; the camera model is the
//! shared `film::FilmCamera` contract). The Blender id-buffer referee is
//! `bench/world/expect/view_blender.py` (needs Blender as a module).

mod query_ref;

use std::collections::BTreeMap;

use forma_world::film::FilmCamera;
use forma_world::graph::derive::Derived;
use forma_world::graph::store::NodeId;
use forma_world::math::{Pose, Quat, V3};
use forma_world::query::measure::Geo;
use forma_world::query::shape::ShapeCache;
use forma_world::query::view;
use forma_world::rng::Rng;
use query_ref::*;

fn ray_aabb(o: V3, d: V3, lo: V3, hi: V3) -> bool {
    let (mut t0, mut t1) = (0.0f64, f64::INFINITY);
    for k in 0..3 {
        if d[k].abs() < 1e-15 {
            if o[k] < lo[k] || o[k] > hi[k] {
                return false;
            }
        } else {
            let (a, b) = ((lo[k] - o[k]) / d[k], (hi[k] - o[k]) / d[k]);
            t0 = t0.max(a.min(b));
            t1 = t1.min(a.max(b));
        }
    }
    t0 <= t1
}

/// Per-pixel nearest hit at the camera's resolution × k.
fn ref_ids(
    cam: &FilmCamera,
    things: &[(NodeId, Vec<Tri>, (V3, V3))],
    only: Option<NodeId>,
    k: u32,
) -> (Vec<Option<NodeId>>, usize) {
    let mut c = cam.clone();
    c.resolution = [cam.resolution[0] * k, cam.resolution[1] * k];
    let (w, h) = (c.resolution[0], c.resolution[1]);
    let mut out = Vec::with_capacity((w * h) as usize);
    for y in 0..h {
        for x in 0..w {
            let (o, d) = c.ray(f64::from(x) + 0.5, f64::from(y) + 0.5);
            let mut best: Option<(f64, NodeId)> = None;
            for (id, ts, bb) in things {
                if only.is_some_and(|q| q != *id) || !ray_aabb(o, d, bb.0, bb.1) {
                    continue;
                }
                if let Some(t) = ray_first(o, d, ts) {
                    // Distance along the view axis is monotone in t along one ray.
                    if best.is_none_or(|b| t < b.0) {
                        best = Some((t, *id));
                    }
                }
            }
            out.push(best.map(|b| b.1));
        }
    }
    let n = out.len();
    (out, n)
}

#[test]
fn shares_and_visibility_match_ray_cast_reference() {
    let mut r = Rng::new(31);
    let (mut graded, mut within, mut worst) = (0usize, 0usize, 0.0f64);
    let (mut vis_graded, mut vis_within) = (0usize, 0usize);
    for case in 0..200 {
        let mut s = Scene::new();
        s.based(
            "floor",
            V3::new(8.0, 8.0, 0.1),
            V3::new(0.0, 0.0, -0.1),
            false,
        );
        let n = 5 + case % 6;
        for k in 0..n {
            let dims = V3::new(r.range(0.2, 1.0), r.range(0.2, 1.0), r.range(0.2, 1.2));
            let at = V3::new(r.range(-2.0, 2.0), r.range(-2.0, 2.0), dims.z * 0.5);
            if k % 4 == 3 {
                let (m, v, c) = prism(7, dims.x * 0.5, dims.z);
                s.mesh(
                    &format!("p{k}"),
                    m,
                    (v, c),
                    Pose::from_parts(at, Quat::IDENTITY),
                );
            } else {
                s.boxed(
                    &format!("b{k}"),
                    dims,
                    Pose::from_parts(at, Quat::from_rotation_z(r.range(0.0, 3.1))),
                    false,
                );
            }
        }
        let ang = r.range(0.0, std::f64::consts::TAU);
        let dist = r.range(4.0, 9.0);
        let eye = V3::new(dist * ang.cos(), dist * ang.sin(), r.range(0.8, 4.0));
        let target = V3::new(r.range(-0.5, 0.5), r.range(-0.5, 0.5), 0.4);
        let lens = r.range(20.0, 70.0);
        let base = FilmCamera::look_at(eye, target, [160, 90]);
        let cam_id = s.camera("cam", base.world_from_camera, lens, (1920, 1080));
        let mut d = Derived::new(&s.g, Scene::rules());
        let mut cache = ShapeCache::new();
        let mut x = Geo {
            g: &s.g,
            d: &mut d,
            cache: &mut cache,
        };
        let cam = view::camera(&s.g, cam_id, 160).expect("camera");
        let seen = view::sees(&mut x, &cam);
        let things: Vec<(NodeId, Vec<Tri>, (V3, V3))> = forma_world::query::all_things(&s.g)
            .into_iter()
            .map(|i| {
                let ts = tris_of(&s.g, i);
                let bb = aabb(&ts);
                (i, ts, bb)
            })
            .collect();
        let (ids, tot) = ref_ids(&cam, &things, None, 2);
        let mut cnt: BTreeMap<NodeId, usize> = BTreeMap::new();
        for i in ids.iter().flatten() {
            *cnt.entry(*i).or_insert(0) += 1;
        }
        for (k, (id, q)) in seen.shares.iter().enumerate() {
            let rf = cnt.get(id).copied().unwrap_or(0) as f64 / tot as f64;
            let e = (q - rf).abs();
            // Stated bound: boundary/2 of the query, plus the reference's own (a quarter of
            // it at twice the resolution), plus one pixel.
            let bound = seen.err[k] * 1.25 + 1.0 / seen.px as f64;
            graded += 1;
            if e <= bound {
                within += 1;
            }
            worst = worst.max(e / bound);
        }
        // Visibility of the largest thing.
        if let Some(&(subject, _)) = seen
            .shares
            .iter()
            .find(|(i, _)| s.g.node(*i).name != "floor")
        {
            let vis = view::visibility(&mut x, &cam, subject);
            let (alone, _) = ref_ids(&cam, &things, Some(subject), 2);
            let a_px = alone.iter().filter(|v| v.is_some()).count() as f64;
            let v_px = ids
                .iter()
                .zip(&alone)
                .filter(|(f, a)| a.is_some() && **f == Some(subject))
                .count() as f64;
            if a_px > 50.0 {
                let rv = v_px / a_px;
                let rel = vis.err / vis.share.max(1e-9);
                vis_graded += 1;
                if (vis.visible - rv).abs() <= 1.25 * rel + 2.0 / a_px {
                    vis_within += 1;
                }
            }
        }
    }
    let frac = within as f64 / graded as f64;
    let vfrac = vis_within as f64 / vis_graded.max(1) as f64;
    println!(
        "REF view: 200 scenes, 160x90 id buffer vs 320x180 ray cast: {within}/{graded} shares within the stated error ({:.1}%), worst error/bound {worst:.2}; visible fraction within bound {vis_within}/{vis_graded} ({:.1}%)",
        frac * 100.0,
        vfrac * 100.0
    );
    assert!(
        frac >= 0.95,
        "only {:.1}% of shares within their stated error",
        frac * 100.0
    );
    assert!(
        vfrac >= 0.95,
        "only {:.1}% of visibilities within their stated error",
        vfrac * 100.0
    );
}
