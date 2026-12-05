//! Image agreement metrics, identical to the spike's `compare.py` (R8 §5.1):
//! mean-luminance ratio; then exposure-match, sRGB display encode, PSNR over RGB and SSIM
//! (Gaussian σ = 1.5, radius 5, zero-padded, 5-pixel border cropped) on display luminance.

fn lum(p: &[f32; 3]) -> f64 {
    0.2126 * f64::from(p[0]) + 0.7152 * f64::from(p[1]) + 0.0722 * f64::from(p[2])
}

/// Result of comparing a test image against a reference.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Agreement {
    /// Mean luminance(test) / mean luminance(reference).
    pub lum_ratio: f64,
    pub psnr_db: f64,
    pub ssim: f64,
}

/// Mean linear luminance.
pub fn mean_lum(img: &[[f32; 3]]) -> f64 {
    img.iter().map(lum).sum::<f64>() / img.len().max(1) as f64
}

fn disp(c: f64) -> f64 {
    let c = c.clamp(0.0, 1.0);
    if c <= 0.003_130_8 {
        12.92 * c
    } else {
        1.055 * c.powf(1.0 / 2.4) - 0.055
    }
}

/// Separable Gaussian blur (σ = 1.5, radius 5) with zero padding.
fn gauss(x: &[f64], w: usize, h: usize) -> Vec<f64> {
    let r = 5i64;
    let k: Vec<f64> = (-r..=r)
        .map(|i| (-0.5 * (i as f64 / 1.5).powi(2)).exp())
        .collect();
    let s: f64 = k.iter().sum();
    let k: Vec<f64> = k.iter().map(|v| v / s).collect();
    let mut tmp = vec![0.0; w * h];
    for y in 0..h {
        for xx in 0..w {
            let mut a = 0.0;
            for (j, kv) in k.iter().enumerate() {
                let yy = y as i64 + j as i64 - r;
                if yy >= 0 && (yy as usize) < h {
                    a += kv * x[yy as usize * w + xx];
                }
            }
            tmp[y * w + xx] = a;
        }
    }
    let mut out = vec![0.0; w * h];
    for y in 0..h {
        for xx in 0..w {
            let mut a = 0.0;
            for (j, kv) in k.iter().enumerate() {
                let xq = xx as i64 + j as i64 - r;
                if xq >= 0 && (xq as usize) < w {
                    a += kv * tmp[y * w + xq as usize];
                }
            }
            out[y * w + xx] = a;
        }
    }
    out
}

/// SSIM of two single-channel images in [0, 1].
pub fn ssim(a: &[f64], b: &[f64], w: usize, h: usize) -> f64 {
    let (c1, c2) = (0.01f64.powi(2), 0.03f64.powi(2));
    let mu_a = gauss(a, w, h);
    let mu_b = gauss(b, w, h);
    let aa: Vec<f64> = a.iter().map(|v| v * v).collect();
    let bb: Vec<f64> = b.iter().map(|v| v * v).collect();
    let ab: Vec<f64> = a.iter().zip(b).map(|(x, y)| x * y).collect();
    let (saa, sbb, sab) = (gauss(&aa, w, h), gauss(&bb, w, h), gauss(&ab, w, h));
    let mut sum = 0.0;
    let mut n = 0usize;
    for y in 5..h.saturating_sub(5) {
        for x in 5..w.saturating_sub(5) {
            let i = y * w + x;
            let (ma, mb) = (mu_a[i], mu_b[i]);
            let va = saa[i] - ma * ma;
            let vb = sbb[i] - mb * mb;
            let cab = sab[i] - ma * mb;
            sum += ((2.0 * ma * mb + c1) * (2.0 * cab + c2))
                / ((ma * ma + mb * mb + c1) * (va + vb + c2));
            n += 1;
        }
    }
    sum / n.max(1) as f64
}

/// Compare `test` against `reference` (same size, scene-linear RGB).
pub fn compare(test: &[[f32; 3]], reference: &[[f32; 3]], w: usize, h: usize) -> Agreement {
    let ratio = mean_lum(test) / mean_lum(reference).max(1e-30);
    let s = 1.0 / ratio.max(1e-30);
    let mut mse = 0.0;
    let mut lt = Vec::with_capacity(w * h);
    let mut lr = Vec::with_capacity(w * h);
    for (t, r) in test.iter().zip(reference) {
        let dt = [0, 1, 2].map(|c| disp(f64::from(t[c]) * s));
        let dr = [0, 1, 2].map(|c| disp(f64::from(r[c])));
        for c in 0..3 {
            mse += (dt[c] - dr[c]).powi(2);
        }
        lt.push(0.2126 * dt[0] + 0.7152 * dt[1] + 0.0722 * dt[2]);
        lr.push(0.2126 * dr[0] + 0.7152 * dr[1] + 0.0722 * dr[2]);
    }
    mse /= (3 * test.len().max(1)) as f64;
    Agreement {
        lum_ratio: ratio,
        psnr_db: if mse > 0.0 {
            10.0 * (1.0 / mse).log10()
        } else {
            99.0
        },
        ssim: ssim(&lt, &lr, w, h),
    }
}

/// PSNR in dB of linear values (peak 1) without tone mapping — for CPU↔GPU equivalence.
pub fn psnr_linear(a: &[[f32; 3]], b: &[[f32; 3]]) -> f64 {
    let mut mse = 0.0;
    for (x, y) in a.iter().zip(b) {
        for c in 0..3 {
            mse += (f64::from(x[c]) - f64::from(y[c])).powi(2);
        }
    }
    mse /= (3 * a.len().max(1)) as f64;
    if mse > 0.0 {
        10.0 * (1.0 / mse).log10()
    } else {
        f64::INFINITY
    }
}

/// 2×2 box downsample (exact for a box pixel filter).
pub fn downsample2(img: &[[f32; 3]], w: usize, h: usize) -> Vec<[f32; 3]> {
    let (w2, h2) = (w / 2, h / 2);
    let mut out = vec![[0f32; 3]; w2 * h2];
    for y in 0..h2 {
        for x in 0..w2 {
            let mut a = [0f32; 3];
            for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let p = img[(2 * y + dy) * w + 2 * x + dx];
                for c in 0..3 {
                    a[c] += 0.25 * p[c];
                }
            }
            out[y * w2 + x] = a;
        }
    }
    out
}
