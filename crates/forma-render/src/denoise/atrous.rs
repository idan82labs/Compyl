//! SVGF-style spatial filter without the temporal stage: albedo demodulation, five à-trous
//! iterations of a 5×5 B3-spline kernel with edge stopping on normal, depth, object id and
//! luminance (scaled by the filtered per-pixel variance). A preview filter: R8 §5.5 measured
//! it plateauing at 38.7 dB (Cornell) / 43.2 dB (character) against Cycles.

use crate::math::{v3, V3};
use crate::renderer::RenderOutput;

/// Filter `img.color`; returns the filtered colour.
pub fn atrous(img: &RenderOutput, iters: u32) -> Vec<[f32; 3]> {
    let (w, h) = (img.width as i32, img.height as i32);
    let n = (w * h) as usize;
    let eps = 1e-3;
    let alb: Vec<V3> = img.albedo.iter().map(|a| V3::from_arr(*a)).collect();
    let nrm: Vec<V3> = img.normal.iter().map(|a| V3::from_arr(*a)).collect();
    let demod = |c: V3, a: V3| v3(c.x / a.x.max(eps), c.y / a.y.max(eps), c.z / a.z.max(eps));
    let mut col: Vec<V3> = (0..n)
        .map(|i| demod(V3::from_arr(img.color[i]), alb[i]))
        .collect();
    let mut var: Vec<f32> = (0..n)
        .map(|i| {
            let al = alb[i].lum().max(eps);
            let m = V3::from_arr(img.color[i]).lum();
            (img.lum2[i] - m * m).max(0.0) / (al * al)
        })
        .collect();
    let k = [1.0f32 / 16.0, 1.0 / 4.0, 3.0 / 8.0, 1.0 / 4.0, 1.0 / 16.0];
    let (sigma_l, sigma_n, sigma_z) = (4.0f32, 128.0f32, 0.05f32);
    for it in 0..iters {
        let step = 1i32 << it;
        let mut out = vec![V3::ZERO; n];
        let mut out_var = vec![0f32; n];
        let row = |y: i32, out: &mut [V3], out_var: &mut [f32]| {
            for x in 0..w {
                let i = (y * w + x) as usize;
                let (cp, np, zp, op) = (col[i], nrm[i], img.depth[i], img.object_id[i]);
                let lp = cp.lum();
                let sd = sigma_l * var[i].max(0.0).sqrt() + 1e-4;
                let mut sum = V3::ZERO;
                let mut sv = 0.0;
                let mut ws = 0.0;
                for dy in -2..=2i32 {
                    for dx in -2..=2i32 {
                        let (qx, qy) = (x + dx * step, y + dy * step);
                        if qx < 0 || qy < 0 || qx >= w || qy >= h {
                            continue;
                        }
                        let j = (qy * w + qx) as usize;
                        if img.object_id[j] != op {
                            continue;
                        }
                        let kw = k[(dx + 2) as usize] * k[(dy + 2) as usize];
                        let wn = np.dot(nrm[j]).max(0.0).powf(sigma_n);
                        let wz = (-(zp - img.depth[j]).abs() / (sigma_z * zp * step as f32 + 1e-4))
                            .exp();
                        let wl = (-(lp - col[j].lum()).abs() / sd).exp();
                        let wgt = kw * wn * wz * wl;
                        sum += col[j] * wgt;
                        sv += var[j] * wgt * wgt;
                        ws += wgt;
                    }
                }
                let xi = x as usize;
                if ws > 0.0 {
                    out[xi] = sum / ws;
                    out_var[xi] = sv / (ws * ws);
                } else {
                    out[xi] = cp;
                    out_var[xi] = var[i];
                }
            }
        };
        #[cfg(feature = "cpu")]
        {
            use rayon::prelude::*;
            out.par_chunks_mut(w as usize)
                .zip(out_var.par_chunks_mut(w as usize))
                .enumerate()
                .for_each(|(y, (o, ov))| row(y as i32, o, ov));
        }
        #[cfg(not(feature = "cpu"))]
        for (y, (o, ov)) in out
            .chunks_mut(w as usize)
            .zip(out_var.chunks_mut(w as usize))
            .enumerate()
        {
            row(y as i32, o, ov);
        }
        col = out;
        var = out_var;
    }
    (0..n)
        .map(|i| col[i].cmul(alb[i].max(V3::splat(eps))).arr())
        .collect()
}
