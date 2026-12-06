//! View queries without a picture: what a named camera sees by screen share, what hides a
//! thing, whether it is in frame, how much of it is visible. A low-resolution id buffer is
//! rasterised from the things' exact triangles (z-buffer, near-plane clipping, Blender's
//! camera model from `film::FilmCamera`); the error of a share is stated from the number of
//! boundary pixels (half of them may flip at a finer resolution).

use std::collections::BTreeMap;

use super::measure::Geo;
use super::shape::{things_of, Solid};
use crate::film::{FilmCamera, Projection, SensorFit};
use crate::graph::derive::is_thing;
use crate::graph::store::{Graph, Kind, NodeId};
use crate::math::V3;

/// Builds the film camera of a camera node (`lens_mm`, `projection`, `sensor_mm`, `res`
/// from its text; Blender defaults otherwise) at a raster width of `width` pixels.
pub fn camera(g: &Graph, id: NodeId, width: u32) -> Result<FilmCamera, String> {
    let n = g.node(id);
    if n.kind != Kind::Camera {
        return Err(format!(
            "{} is a {}, not a camera",
            g.path(id),
            n.kind.word()
        ));
    }
    let t = &n.params.text;
    let lens = t
        .get("lens_mm")
        .and_then(|v| v.parse::<f64>().ok())
        .unwrap_or(50.0);
    let sensor = t
        .get("sensor_mm")
        .and_then(|v| v.parse::<f64>().ok())
        .unwrap_or(36.0);
    let (rx, ry) = t
        .get("res")
        .and_then(|r| r.split_once('x'))
        .and_then(|(a, b)| Some((a.parse::<u32>().ok()?, b.parse::<u32>().ok()?)))
        .unwrap_or((1920, 1080));
    let h = ((f64::from(width) * f64::from(ry) / f64::from(rx.max(1))).round() as u32).max(1);
    let projection = match t.get("projection").map(|s| s.to_ascii_lowercase()) {
        Some(p) if p.starts_with("ortho") => Projection::Orthographic(
            t.get("ortho_scale")
                .and_then(|v| v.parse::<f64>().ok())
                .unwrap_or(6.0),
        ),
        _ => Projection::Perspective,
    };
    Ok(FilmCamera {
        world_from_camera: n.params.pose,
        projection,
        lens_mm: lens,
        sensor_width_mm: sensor,
        sensor_height_mm: sensor * 2.0 / 3.0,
        sensor_fit: SensorFit::Auto,
        shift: [0.0, 0.0],
        clip: [0.01, 1000.0],
        resolution: [width, h],
        pixel_aspect: 1.0,
    })
}

/// The same view with a canvas `k` times wider and taller at the same pixel size.
pub fn widened(c: &FilmCamera, k: u32) -> FilmCamera {
    let mut o = c.clone();
    o.resolution = [c.resolution[0] * k, c.resolution[1] * k];
    match c.projection {
        Projection::Perspective => {
            o.sensor_width_mm *= f64::from(k);
            o.sensor_height_mm *= f64::from(k);
        }
        Projection::Orthographic(s) => o.projection = Projection::Orthographic(s * f64::from(k)),
    }
    o
}

/// An id buffer: per pixel, the index into `things` (or `NONE`).
pub struct IdBuf {
    pub w: u32,
    pub h: u32,
    pub ids: Vec<u32>,
    pub depth: Vec<f64>,
    pub things: Vec<NodeId>,
}

pub const NONE: u32 = u32::MAX;

impl IdBuf {
    /// Pixel counts per thing.
    pub fn counts(&self) -> BTreeMap<NodeId, usize> {
        let mut m = BTreeMap::new();
        for &i in &self.ids {
            if i != NONE {
                *m.entry(self.things[i as usize]).or_insert(0) += 1;
            }
        }
        m
    }
    pub fn total(&self) -> usize {
        self.ids.len()
    }
    /// Pixels of `id` that have a 4-neighbour of another id (or the frame edge).
    pub fn boundary(&self, id: NodeId) -> usize {
        let Some(k) = self.things.iter().position(|t| *t == id) else {
            return 0;
        };
        let k = k as u32;
        let (w, h) = (self.w as i64, self.h as i64);
        let mut n = 0;
        for y in 0..h {
            for x in 0..w {
                if self.ids[(y * w + x) as usize] != k {
                    continue;
                }
                let edge =
                    [(x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)]
                        .iter()
                        .any(|&(a, b)| {
                            a < 0
                                || b < 0
                                || a >= w
                                || b >= h
                                || self.ids[(b * w + a) as usize] != k
                        });
                if edge {
                    n += 1;
                }
            }
        }
        n
    }
}

/// Camera-space point: (x, y, depth) with depth along the view axis.
fn to_cam(c: &FilmCamera, p: V3) -> V3 {
    let q = c.world_from_camera.rotation.inverse() * (p - c.world_from_camera.translation);
    V3::new(q.x, q.y, -q.z)
}

fn to_px(c: &FilmCamera, v: V3) -> (f64, f64) {
    let vp = c.view_plane();
    let (x, y) = match c.projection {
        Projection::Perspective => (v.x / v.z, v.y / v.z),
        Projection::Orthographic(_) => (v.x, v.y),
    };
    (
        (x - vp.centre[0]) / vp.per_pixel[0] + 0.5 * f64::from(c.resolution[0]),
        0.5 * f64::from(c.resolution[1]) - (y - vp.centre[1]) / vp.per_pixel[1],
    )
}

/// Clips a camera-space triangle against the near plane `depth >= near`.
fn clip_near(t: [V3; 3], near: f64) -> Vec<V3> {
    let mut out = Vec::with_capacity(4);
    for i in 0..3 {
        let (a, b) = (t[i], t[(i + 1) % 3]);
        let (ia, ib) = (a.z >= near, b.z >= near);
        if ia {
            out.push(a);
        }
        if ia != ib {
            let s = (near - a.z) / (b.z - a.z);
            out.push(a + (b - a) * s);
        }
    }
    out
}

/// Whether a thing's box can appear in the view (cheap frustum test on its corners).
fn maybe_visible(c: &FilmCamera, lo: V3, hi: V3) -> bool {
    let w = f64::from(c.resolution[0]);
    let h = f64::from(c.resolution[1]);
    let mut all_behind = true;
    let (mut left, mut right, mut top, mut bottom) = (true, true, true, true);
    for k in 0..8 {
        let p = V3::new(
            if k & 1 == 0 { lo.x } else { hi.x },
            if k & 2 == 0 { lo.y } else { hi.y },
            if k & 4 == 0 { lo.z } else { hi.z },
        );
        let v = to_cam(c, p);
        if v.z > c.clip[0] {
            all_behind = false;
            let (px, py) = to_px(c, v);
            left &= px < 0.0;
            right &= px > w;
            top &= py < 0.0;
            bottom &= py > h;
        } else {
            // A corner behind the eye: the box may straddle; keep it.
            left = false;
            right = false;
            top = false;
            bottom = false;
        }
    }
    !(all_behind || left || right || top || bottom)
}

/// Rasterises the things (or `only` these) into an id buffer.
pub fn render(x: &mut Geo, c: &FilmCamera, only: Option<&[NodeId]>) -> IdBuf {
    let (w, h) = (c.resolution[0], c.resolution[1]);
    let n = (w as usize) * (h as usize);
    let mut buf = IdBuf {
        w,
        h,
        ids: vec![NONE; n],
        depth: vec![f64::INFINITY; n],
        things: Vec::new(),
    };
    let cand: Vec<NodeId> = match only {
        Some(v) => v.to_vec(),
        None => (0..x.g.nodes.len() as u32)
            .map(NodeId)
            .filter(|&i| is_thing(x.g, i))
            .collect(),
    };
    let near = c.clip[0];
    for id in cand {
        let Some((lo, hi)) = super::shape::world_bounds(x.d, id) else {
            continue;
        };
        if !maybe_visible(c, lo, hi) {
            continue;
        }
        let Some(s) = x.solid(id) else { continue };
        let k = buf.things.len() as u32;
        buf.things.push(id);
        raster_solid(c, &s, k, near, &mut buf);
    }
    buf
}

fn raster_solid(c: &FilmCamera, s: &Solid, k: u32, near: f64, buf: &mut IdBuf) {
    let (w, h) = (buf.w as i64, buf.h as i64);
    let persp = matches!(c.projection, Projection::Perspective);
    for t in s.tris() {
        let ct = [to_cam(c, t[0]), to_cam(c, t[1]), to_cam(c, t[2])];
        let poly = clip_near(ct, near);
        if poly.len() < 3 {
            continue;
        }
        let sp: Vec<(f64, f64, f64)> = poly
            .iter()
            .map(|v| {
                let (px, py) = to_px(c, *v);
                // Perspective-correct depth: interpolate 1/z in screen space.
                (px, py, if persp { 1.0 / v.z } else { v.z })
            })
            .collect();
        for i in 1..sp.len() - 1 {
            tri(buf, k, [sp[0], sp[i], sp[i + 1]], w, h, persp);
        }
    }
}

fn tri(buf: &mut IdBuf, k: u32, v: [(f64, f64, f64); 3], w: i64, h: i64, persp: bool) {
    let area = (v[1].0 - v[0].0) * (v[2].1 - v[0].1) - (v[1].1 - v[0].1) * (v[2].0 - v[0].0);
    if area.abs() < 1e-14 {
        return;
    }
    let minx = v
        .iter()
        .map(|p| p.0)
        .fold(f64::INFINITY, f64::min)
        .floor()
        .max(0.0) as i64;
    let maxx = (v
        .iter()
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max)
        .ceil() as i64)
        .min(w - 1);
    let miny = v
        .iter()
        .map(|p| p.1)
        .fold(f64::INFINITY, f64::min)
        .floor()
        .max(0.0) as i64;
    let maxy = (v
        .iter()
        .map(|p| p.1)
        .fold(f64::NEG_INFINITY, f64::max)
        .ceil() as i64)
        .min(h - 1);
    for y in miny..=maxy {
        for x in minx..=maxx {
            let (px, py) = (x as f64 + 0.5, y as f64 + 0.5);
            let e = |a: (f64, f64, f64), b: (f64, f64, f64)| {
                (b.0 - a.0) * (py - a.1) - (b.1 - a.1) * (px - a.0)
            };
            let (w0, w1, w2) = (e(v[1], v[2]), e(v[2], v[0]), e(v[0], v[1]));
            let inside = if area > 0.0 {
                w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0
            } else {
                w0 <= 0.0 && w1 <= 0.0 && w2 <= 0.0
            };
            if !inside {
                continue;
            }
            let (b0, b1, b2) = (w0 / area, w1 / area, w2 / area);
            let z = b0 * v[0].2 + b1 * v[1].2 + b2 * v[2].2;
            let depth = if persp { 1.0 / z } else { z };
            let i = (y * w + x) as usize;
            if depth < buf.depth[i] {
                buf.depth[i] = depth;
                buf.ids[i] = k;
            }
        }
    }
}

/// What a camera sees: screen share per thing (and the background), largest first.
pub struct Seen {
    pub shares: Vec<(NodeId, f64)>,
    pub background: f64,
    /// Share error per thing: boundary pixels / 2 over the total.
    pub err: Vec<f64>,
    pub px: usize,
}

pub fn sees(x: &mut Geo, c: &FilmCamera) -> Seen {
    let b = render(x, c, None);
    let tot = b.total() as f64;
    let mut v: Vec<(NodeId, usize)> = b.counts().into_iter().collect();
    v.sort_by(|a, q| q.1.cmp(&a.1).then(a.0.cmp(&q.0)));
    let bg = b.ids.iter().filter(|&&i| i == NONE).count() as f64 / tot;
    let err = v
        .iter()
        .map(|(id, _)| b.boundary(*id) as f64 * 0.5 / tot)
        .collect();
    Seen {
        shares: v.into_iter().map(|(i, n)| (i, n as f64 / tot)).collect(),
        background: bg,
        err,
        px: b.total(),
    }
}

/// Visibility of a thing (or a group's things) in a camera.
#[derive(Clone, Debug)]
pub struct Vis {
    /// Share of the frame it covers (visible pixels / frame pixels).
    pub share: f64,
    /// Fraction of its projection that falls inside the frame.
    pub in_frame: f64,
    /// Fraction of its in-frame projection that is not hidden.
    pub visible: f64,
    /// Occluders and the share of the subject's in-frame pixels each covers.
    pub hidden_by: Vec<(NodeId, f64)>,
    /// Error of `share` (boundary pixels / 2 over the frame).
    pub err: f64,
    pub px: usize,
    /// Subject's own pixels in frame (rendered alone).
    pub alone_px: usize,
}

pub fn visibility(x: &mut Geo, c: &FilmCamera, subject: NodeId) -> Vis {
    let ids = things_of(x.g, subject);
    let set: std::collections::HashSet<NodeId> = ids.iter().copied().collect();
    // Only things between the eye and the subject can cover it: those meeting the box of
    // the eye and the subject's bounds (exact culling, not an approximation).
    let mut lo = c.world_from_camera.translation;
    let mut hi = lo;
    for &i in &ids {
        if let Some((a, b)) = super::shape::world_bounds(x.d, i) {
            lo = lo.min(a);
            hi = hi.max(b);
        }
    }
    let cand = super::shape::near_box(x.d, lo, hi, 1e-6);
    let full = render(x, c, Some(&cand));
    let alone = render(x, c, Some(&ids));
    let wide = render(x, &widened(c, 3), Some(&ids));
    let tot = full.total() as f64;
    let mut vis_px = 0usize;
    let mut alone_px = 0usize;
    let mut occ: BTreeMap<NodeId, usize> = BTreeMap::new();
    for i in 0..full.ids.len() {
        let a = alone.ids[i];
        if a == NONE {
            continue;
        }
        alone_px += 1;
        let f = full.ids[i];
        if f != NONE && set.contains(&full.things[f as usize]) {
            vis_px += 1;
        } else if f != NONE {
            *occ.entry(full.things[f as usize]).or_insert(0) += 1;
        }
    }
    let wide_px = wide.ids.iter().filter(|&&i| i != NONE).count();
    let mut hidden_by: Vec<(NodeId, f64)> = occ
        .into_iter()
        .map(|(k, n)| (k, n as f64 / alone_px.max(1) as f64))
        .collect();
    hidden_by.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
    let boundary: usize = ids.iter().map(|&i| full.boundary(i)).sum();
    Vis {
        share: vis_px as f64 / tot,
        in_frame: if wide_px == 0 {
            0.0
        } else {
            (alone_px as f64 / wide_px as f64).min(1.0)
        },
        visible: if alone_px == 0 {
            0.0
        } else {
            vis_px as f64 / alone_px as f64
        },
        hidden_by,
        err: boundary as f64 * 0.5 / tot,
        px: full.total(),
        alone_px,
    }
}
