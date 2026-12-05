//! Dependency-free z-buffered triangle rasteriser: [`FrameScene`] → object-ID and depth
//! images through Blender's camera model ([`FilmCamera`]).
//!
//! It answers "where is everything in this shot" in milliseconds, without a renderer:
//! one sample at each pixel centre, no back-face culling (Blender renders both sides),
//! triangles clipped in camera space against `clip_start`/`clip_end` (Sutherland–Hodgman),
//! perspective-correct depth. Projection is the same arithmetic as
//! [`FilmCamera::project`] (tested to agree to 1e-9 px).

use crate::film::{FilmCamera, FrameMesh, FrameScene, Projection, ViewPlane};
use crate::math::{Pose, V3};

/// Object-ID and depth images. Pixel `(x, y)` is at index `y * width + x`, `(0, 0)` top-left.
#[derive(Clone, Debug)]
pub struct IdImage {
    pub width: u32,
    pub height: u32,
    /// `FrameMesh::object_id` of the nearest surface, `0` for none.
    pub ids: Vec<u32>,
    /// Camera depth (metres along the view axis) of the nearest surface, `+∞` for none.
    pub depth: Vec<f32>,
}

impl IdImage {
    /// Per-pixel mask of one object.
    pub fn mask(&self, id: u32) -> Vec<bool> {
        self.ids.iter().map(|&v| v == id).collect()
    }

    /// Pixels covered by `id`.
    pub fn coverage(&self, id: u32) -> usize {
        self.ids.iter().filter(|&&v| v == id).count()
    }

    /// Binary PGM (P5) of the ID image, IDs spread over 0..255 (for quick inspection).
    pub fn to_pgm(&self) -> Vec<u8> {
        let max = self.ids.iter().copied().max().unwrap_or(0).max(1);
        let mut out = format!("P5\n{} {}\n255\n", self.width, self.height).into_bytes();
        out.extend(self.ids.iter().map(|&v| {
            if v == 0 {
                0
            } else {
                (55 + (200 * u64::from(v) / u64::from(max))) as u8
            }
        }));
        out
    }
}

/// Camera-space → image projection, identical to [`FilmCamera::project`].
#[derive(Clone, Copy, Debug)]
pub struct Projector {
    camera_from_world: Pose,
    vp: ViewPlane,
    half: [f64; 2],
    ortho: bool,
    pub near: f64,
    pub far: f64,
}

impl Projector {
    pub fn new(cam: &FilmCamera) -> Self {
        Self {
            camera_from_world: cam.world_from_camera.inverse(),
            vp: cam.view_plane(),
            half: [
                0.5 * f64::from(cam.resolution[0]),
                0.5 * f64::from(cam.resolution[1]),
            ],
            ortho: matches!(cam.projection, Projection::Orthographic(_)),
            near: cam.clip[0],
            far: cam.clip[1],
        }
    }

    /// World → camera space (camera looks down `-Z`).
    #[inline]
    pub fn to_camera(&self, p: V3) -> V3 {
        self.camera_from_world.transform_point(p)
    }

    /// Camera-space point → (pixel x, pixel y, depth). Perspective points must have
    /// positive depth.
    #[inline]
    pub fn image(&self, c: V3) -> [f64; 3] {
        let depth = -c.z;
        let (x, y) = if self.ortho {
            (c.x, c.y)
        } else {
            (c.x / depth, c.y / depth)
        };
        [
            (x - self.vp.centre[0]) / self.vp.per_pixel[0] + self.half[0],
            self.half[1] - (y - self.vp.centre[1]) / self.vp.per_pixel[1],
            depth,
        ]
    }
}

/// Clip a camera-space polygon to `lo <= depth <= hi`.
fn clip_depth(poly: &[V3], lo: f64, hi: f64) -> Vec<V3> {
    let mut cur: Vec<V3> = poly.to_vec();
    for (bound, keep_greater) in [(lo, true), (hi, false)] {
        if cur.is_empty() {
            break;
        }
        let inside = |v: &V3| {
            let d = -v.z;
            if keep_greater {
                d >= bound
            } else {
                d <= bound
            }
        };
        let mut out = Vec::with_capacity(cur.len() + 2);
        for i in 0..cur.len() {
            let a = cur[i];
            let b = cur[(i + 1) % cur.len()];
            let (ia, ib) = (inside(&a), inside(&b));
            if ia {
                out.push(a);
            }
            if ia != ib {
                let (da, db) = (-a.z, -b.z);
                let t = (bound - da) / (db - da);
                out.push(a + (b - a) * t);
            }
        }
        cur = out;
    }
    cur
}

/// Rasterise every mesh of a frame through its camera.
pub fn rasterize(scene: &FrameScene) -> IdImage {
    rasterize_with(&scene.camera, &scene.meshes)
}

/// Rasterise `meshes` through `cam`.
pub fn rasterize_with(cam: &FilmCamera, meshes: &[FrameMesh]) -> IdImage {
    let (w, h) = (cam.resolution[0], cam.resolution[1]);
    let n = (w as usize) * (h as usize);
    let mut img = IdImage {
        width: w,
        height: h,
        ids: vec![0; n],
        depth: vec![f32::INFINITY; n],
    };
    if n == 0 {
        return img;
    }
    let pj = Projector::new(cam);
    let mut cam_pts: Vec<V3> = Vec::new();
    for m in meshes {
        cam_pts.clear();
        cam_pts.extend(
            m.positions
                .iter()
                .map(|p| pj.to_camera(V3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2])))),
        );
        for t in m.tris.iter() {
            let Some(tri) = t
                .iter()
                .map(|&i| cam_pts.get(i as usize).copied())
                .collect::<Option<Vec<V3>>>()
            else {
                continue;
            };
            let d = [-tri[0].z, -tri[1].z, -tri[2].z];
            let all_in = d.iter().all(|&x| x >= pj.near && x <= pj.far);
            if all_in {
                let s = [pj.image(tri[0]), pj.image(tri[1]), pj.image(tri[2])];
                fill(&mut img, &s, m.object_id, pj.ortho);
                continue;
            }
            if d.iter().all(|&x| x < pj.near) || d.iter().all(|&x| x > pj.far) {
                continue;
            }
            let poly = clip_depth(&tri, pj.near, pj.far);
            if poly.len() < 3 {
                continue;
            }
            let s: Vec<[f64; 3]> = poly.iter().map(|&c| pj.image(c)).collect();
            for k in 1..s.len() - 1 {
                fill(&mut img, &[s[0], s[k], s[k + 1]], m.object_id, pj.ortho);
            }
        }
    }
    img
}

/// Fill one screen-space triangle (`[x, y, depth]` per corner), sampling pixel centres.
fn fill(img: &mut IdImage, s: &[[f64; 3]; 3], id: u32, ortho: bool) {
    let (w, h) = (f64::from(img.width), f64::from(img.height));
    let area =
        (s[1][0] - s[0][0]) * (s[2][1] - s[0][1]) - (s[2][0] - s[0][0]) * (s[1][1] - s[0][1]);
    if !area.is_finite() || area.abs() < 1e-12 {
        return;
    }
    let minx = s.iter().map(|v| v[0]).fold(f64::INFINITY, f64::min);
    let maxx = s.iter().map(|v| v[0]).fold(f64::NEG_INFINITY, f64::max);
    let miny = s.iter().map(|v| v[1]).fold(f64::INFINITY, f64::min);
    let maxy = s.iter().map(|v| v[1]).fold(f64::NEG_INFINITY, f64::max);
    // Pixel centres x + 0.5 inside [minx, maxx].
    let x0 = (minx - 0.5).ceil().max(0.0);
    let x1 = (maxx - 0.5).floor().min(w - 1.0);
    let y0 = (miny - 0.5).ceil().max(0.0);
    let y1 = (maxy - 0.5).floor().min(h - 1.0);
    if x0 > x1 || y0 > y1 {
        return;
    }
    let inv_area = 1.0 / area;
    // Depth attribute: 1/z (perspective-correct) or z (orthographic), linear on screen.
    let attr = |d: f64| if ortho { d } else { 1.0 / d };
    let a = [attr(s[0][2]), attr(s[1][2]), attr(s[2][2])];
    let width = img.width as usize;
    let mut y = y0;
    while y <= y1 {
        let py = y + 0.5;
        let mut x = x0;
        while x <= x1 {
            let px = x + 0.5;
            let e0 = ((s[2][0] - s[1][0]) * (py - s[1][1]) - (s[2][1] - s[1][1]) * (px - s[1][0]))
                * inv_area;
            let e1 = ((s[0][0] - s[2][0]) * (py - s[2][1]) - (s[0][1] - s[2][1]) * (px - s[2][0]))
                * inv_area;
            let e2 = 1.0 - e0 - e1;
            if e0 >= 0.0 && e1 >= 0.0 && e2 >= 0.0 {
                let v = e0 * a[0] + e1 * a[1] + e2 * a[2];
                let depth = if ortho { v } else { 1.0 / v } as f32;
                let i = y as usize * width + x as usize;
                if depth < img.depth[i] {
                    img.depth[i] = depth;
                    img.ids[i] = id;
                }
            }
            x += 1.0;
        }
        y += 1.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::film::SensorFit;
    use crate::math::Quat;
    use crate::rng::Rng;

    #[test]
    fn projector_matches_film_camera_project() {
        let mut rng = Rng::new(7);
        for k in 0..200 {
            let eye = V3::new(
                rng.range(-5.0, 5.0),
                rng.range(-5.0, 5.0),
                rng.range(0.5, 4.0),
            );
            let mut cam = FilmCamera::look_at(eye, V3::new(0.0, 0.0, 1.0), [640 + k, 360 + 2 * k]);
            cam.shift = [rng.range(-0.3, 0.3), rng.range(-0.3, 0.3)];
            cam.pixel_aspect = rng.range(0.6, 1.6);
            cam.sensor_fit =
                [SensorFit::Auto, SensorFit::Horizontal, SensorFit::Vertical][k as usize % 3];
            if k % 4 == 0 {
                cam.projection = Projection::Orthographic(rng.range(1.0, 6.0));
            }
            cam.world_from_camera = Pose::from_parts(
                cam.world_from_camera.translation,
                cam.world_from_camera.rotation * Quat::from_rotation_z(rng.range(-0.4, 0.4)),
            );
            let pj = Projector::new(&cam);
            let p = V3::new(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(0.0, 2.0),
            );
            let (want, wd) = cam.project(p).expect("in front");
            let got = pj.image(pj.to_camera(p));
            assert!((got[0] - want[0]).abs() < 1e-9 && (got[1] - want[1]).abs() < 1e-9);
            assert!((got[2] - wd).abs() < 1e-12);
        }
    }

    #[test]
    fn near_clip_keeps_front_part() {
        let tri = [
            V3::new(0.0, 0.0, 1.0),
            V3::new(1.0, 0.0, -2.0),
            V3::new(0.0, 1.0, -2.0),
        ];
        let poly = clip_depth(&tri, 0.5, 100.0);
        assert_eq!(poly.len(), 4);
        assert!(poly.iter().all(|v| -v.z >= 0.5 - 1e-12));
    }
}
