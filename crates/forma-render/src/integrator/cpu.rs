//! CPU backend: rayon over image rows, one RNG stream per (pixel, sample). The per-pixel
//! sample loop is sequential, so images are bit-identical for any thread count.

use super::path::{centre_aov, radiance, SceneView};
use crate::math::V3;
use crate::rng::Rng;
use crate::scene::camera::camera_ray;
use crate::scene::hints::table_read;
use crate::scene::pack::CamPack;

/// Per-pixel accumulator (sums over samples; depth/id from the first sample's centre ray).
#[derive(Clone, Copy, Debug, Default)]
pub struct PixAcc {
    pub color: V3,
    pub lum2: f32,
    pub albedo: V3,
    pub depth: f32,
    pub normal: V3,
    pub id: u32,
    pub rays: f32,
}

/// Render samples `[s0, s1)` of every pixel into `acc` (row-major, `w * h`). Returns rays traced.
pub fn render_pass(view: &SceneView, cam: &CamPack, acc: &mut [PixAcc], s0: u32, s1: u32) -> u64 {
    let w = view.p.w;
    let h = view.p.h;
    let first = view.p.first_sample;
    let seed = view.p.seed;
    let row = |(y, row): (usize, &mut [PixAcc])| -> u64 {
        let y = y as u32;
        let mut rays = 0u64;
        for (x, px) in row.iter_mut().enumerate() {
            let x = x as u32;
            let pix = y * w + x;
            for sidx in s0..s1 {
                if sidx == first {
                    let (dz, id) = centre_aov(view, cam, x, y);
                    px.depth = dz;
                    px.id = id;
                    rays += 1;
                    px.rays += 1.0;
                }
                let mut rng = Rng::new(pix, sidx, seed);
                let (mut jx, mut jy) = (rng.f(), rng.f());
                if !view.filter.is_empty() {
                    jx = table_read(view.filter, jx);
                    jy = table_read(view.filter, jy);
                }
                let r = camera_ray(cam, w, h, x as f32 + jx, y as f32 + jy);
                let o = radiance(view, r.o, r.d, r.tmax, &mut rng);
                let l = if o.l.is_finite() { o.l } else { V3::ZERO };
                px.color += l;
                px.lum2 += l.lum() * l.lum();
                px.albedo += o.albedo;
                px.normal += o.normal;
                px.rays += o.rays as f32;
                rays += u64::from(o.rays);
            }
        }
        rays
    };
    let _ = h;
    #[cfg(feature = "cpu")]
    {
        use rayon::prelude::*;
        acc.par_chunks_mut(w as usize).enumerate().map(row).sum()
    }
    #[cfg(not(feature = "cpu"))]
    {
        acc.chunks_mut(w as usize).enumerate().map(row).sum()
    }
}
