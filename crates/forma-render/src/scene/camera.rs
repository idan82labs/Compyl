//! Blender camera model in renderer form. The maths is `FilmCamera::view_plane()` and
//! `FilmCamera::ray()` evaluated once in `f64`, stored as `f32`; `shaders/pt_common.wgsl`
//! (`camera_ray`) repeats [`camera_ray`] operation for operation.

use forma_world::film::{FilmCamera, Projection};
use forma_world::math::V3 as D3;

use super::pack::CamPack;
use crate::math::{v3, V3};

/// Pack a `FilmCamera` (rotation columns, view plane, clip range).
pub fn pack_camera(cam: &FilmCamera) -> CamPack {
    let vp = cam.view_plane();
    let q = cam.world_from_camera.rotation;
    let o = cam.world_from_camera.translation;
    CamPack {
        o: V3::from_f64(o),
        near: cam.clip[0] as f32,
        x: V3::from_f64(q * D3::X),
        far: cam.clip[1] as f32,
        y: V3::from_f64(q * D3::Y),
        ppx: vp.per_pixel[0] as f32,
        z: V3::from_f64(q * D3::Z),
        ppy: vp.per_pixel[1] as f32,
        cx: vp.centre[0] as f32,
        cy: vp.centre[1] as f32,
        ortho: u32::from(matches!(cam.projection, Projection::Orthographic(_))),
        _pad: 0,
    }
}

/// A primary ray: origin on the near clip plane, unit direction, and the far-clip distance.
#[derive(Clone, Copy, Debug)]
pub struct CamRay {
    pub o: V3,
    pub d: V3,
    pub tmax: f32,
    /// Converts a hit distance along `d` (from `o`) into camera-space depth: `near + t * k`.
    pub depth_k: f32,
}

/// Ray through image point `(px, py)` in pixels for a `w`×`h` image (pixel (0,0) top-left).
#[inline(always)]
pub fn camera_ray(c: &CamPack, w: u32, h: u32, px: f32, py: f32) -> CamRay {
    let x = (px - 0.5 * w as f32) * c.ppx + c.cx;
    let y = (0.5 * h as f32 - py) * c.ppy + c.cy;
    if c.ortho != 0 {
        let d = -c.z;
        let o = c.o + c.x * x + c.y * y + d * c.near;
        CamRay {
            o,
            d,
            tmax: c.far - c.near,
            depth_k: 1.0,
        }
    } else {
        let dc = c.x * x + c.y * y - c.z;
        let l = v3(x, y, 1.0).len();
        let d = dc.norm();
        CamRay {
            o: c.o + d * (c.near * l),
            d,
            tmax: (c.far - c.near) * l,
            depth_k: 1.0 / l,
        }
    }
}
