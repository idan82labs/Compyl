//! SVGF-style spatial filter (no temporal stage): albedo demodulation, 5 a-trous iterations
//! of a 5x5 B3-spline kernel with edge-stopping on normal, depth, object id and
//! luminance (scaled by the filtered per-pixel variance).
use crate::render::Image;
use crate::v3::{v3, V3};

pub fn atrous(img: &Image, iters: u32) -> Vec<V3> {
    let (w, h) = (img.w as i32, img.h as i32);
    let n = (w * h) as usize;
    let eps = 1e-3;
    let demod = |c: V3, a: V3| v3(c.x / a.x.max(eps), c.y / a.y.max(eps), c.z / a.z.max(eps));
    let mut col: Vec<V3> = (0..n).map(|i| demod(img.color[i], img.albedo[i])).collect();
    // variance of demodulated luminance ~ (E[L^2]-E[L]^2)/spp is unknown here; we use the
    // per-pixel moment estimate (already a mean over spp), normalised by albedo luminance.
    let mut var: Vec<f32> = (0..n)
        .map(|i| {
            let al = img.albedo[i].lum().max(eps);
            let m = img.color[i].lum();
            ((img.lum2[i] - m * m).max(0.0)) / (al * al)
        })
        .collect();
    let k = [1.0f32 / 16.0, 1.0 / 4.0, 3.0 / 8.0, 1.0 / 4.0, 1.0 / 16.0];
    let (sigma_l, sigma_n, sigma_z) = (4.0f32, 128.0f32, 0.05f32);
    for it in 0..iters {
        let step = 1i32 << it;
        let mut out = vec![V3::ZERO; n];
        let mut out_var = vec![0f32; n];
        for y in 0..h {
            for x in 0..w {
                let i = (y * w + x) as usize;
                let (cp, np, zp, op) = (col[i], img.normal[i], img.depth[i], img.obj[i]);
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
                        let kw = k[(dx + 2) as usize] * k[(dy + 2) as usize];
                        let wn = np.dot(img.normal[j]).max(0.0).powf(sigma_n);
                        let wz = (-(zp - img.depth[j]).abs() / (sigma_z * zp * step as f32 + 1e-4)).exp();
                        let wo = if img.obj[j] == op { 1.0 } else { 0.0 };
                        let wl = (-(lp - col[j].lum()).abs() / sd).exp();
                        let wgt = kw * wn * wz * wo * wl;
                        sum += col[j] * wgt;
                        sv += var[j] * wgt * wgt;
                        ws += wgt;
                    }
                }
                if ws > 0.0 {
                    out[i] = sum / ws;
                    out_var[i] = sv / (ws * ws);
                } else {
                    out[i] = cp;
                    out_var[i] = var[i];
                }
            }
        }
        col = out;
        var = out_var;
    }
    (0..n).map(|i| col[i].mul(img.albedo[i].max(V3::splat(eps)))).collect()
}
