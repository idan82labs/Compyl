//! Helpers shared by the verification binaries and tests (independent of the track's own test
//! helpers, except where a binary includes them by path to rebuild the track's own scenes).

use forma_render::{Backend, RenderOutput, RenderSettings, Renderer};
use forma_world::film::FrameScene;

/// SplitMix64.
pub struct Sm(pub u64);
impl Sm {
    pub fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    pub fn f(&mut self) -> f32 {
        (self.next() >> 40) as f32 / (1u64 << 24) as f32
    }
    pub fn d(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn range(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.f()
    }
    /// Log-uniform in [a, b].
    pub fn log_range(&mut self, a: f64, b: f64) -> f32 {
        (a.ln() + (b.ln() - a.ln()) * self.d()).exp() as f32
    }
}

pub fn settings(spp: u32, bounces: u32, seed: u32) -> RenderSettings {
    let mut s = RenderSettings::tier(forma_render::Tier::Final);
    s.spp = spp;
    s.max_bounces = bounces;
    s.seed = seed;
    s.denoise = forma_render::Denoise::None;
    s
}

pub fn render(scene: &FrameScene, s: &RenderSettings) -> RenderOutput {
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    let prep = r.prepare(scene).expect("prepare");
    r.render(&prep, s).expect("render")
}

pub fn mse(a: &[[f32; 3]], b: &[[f32; 3]]) -> f64 {
    let mut s = 0.0;
    for (x, y) in a.iter().zip(b) {
        for c in 0..3 {
            s += (f64::from(x[c]) - f64::from(y[c])).powi(2);
        }
    }
    s / (3 * a.len().max(1)) as f64
}

pub fn psnr(a: &[[f32; 3]], b: &[[f32; 3]]) -> f64 {
    let m = mse(a, b);
    if m > 0.0 {
        10.0 * (1.0 / m).log10()
    } else {
        f64::INFINITY
    }
}

pub fn mean(a: &[[f32; 3]]) -> f64 {
    a.iter()
        .map(|p| (f64::from(p[0]) + f64::from(p[1]) + f64::from(p[2])) / 3.0)
        .sum::<f64>()
        / a.len().max(1) as f64
}

/// Mean over a pixel mask.
pub fn mean_mask(a: &[[f32; 3]], m: &[bool]) -> f64 {
    let (mut s, mut n) = (0.0, 0usize);
    for (p, &k) in a.iter().zip(m) {
        if k {
            s += (f64::from(p[0]) + f64::from(p[1]) + f64::from(p[2])) / 3.0;
            n += 1;
        }
    }
    s / n.max(1) as f64
}

pub fn loadavg() -> String {
    std::fs::read_to_string("/proc/loadavg")
        .map(|s| s.split_whitespace().take(3).collect::<Vec<_>>().join(" "))
        .unwrap_or_else(|_| "?".into())
}

/// Peak RSS (VmHWM) of this process, MB.
pub fn vmhwm_mb() -> f64 {
    std::fs::read_to_string("/proc/self/status")
        .ok()
        .and_then(|s| {
            s.lines()
                .find(|l| l.starts_with("VmHWM"))
                .and_then(|l| l.split_whitespace().nth(1))
                .and_then(|k| k.parse::<f64>().ok())
        })
        .map_or(f64::NAN, |kb| kb / 1024.0)
}

/// 8-bit sRGB PNG writer (tonemapped by clamp after `exposure` stops), no dependencies beyond
/// forma-render's own writer.
pub fn save_png(path: &str, w: u32, h: u32, img: &[[f32; 3]], exposure: f32) {
    forma_render::output::png::write_srgb(std::path::Path::new(path), w, h, img, exposure)
        .expect("png");
}

/// Side-by-side montage of equally sized images with a 2-px black gap.
pub fn montage(imgs: &[&[[f32; 3]]], w: u32, h: u32) -> (u32, u32, Vec<[f32; 3]>) {
    let n = imgs.len() as u32;
    let mw = n * w + (n - 1) * 2;
    let mut out = vec![[0.0f32; 3]; (mw * h) as usize];
    for (k, im) in imgs.iter().enumerate() {
        let x0 = k as u32 * (w + 2);
        for y in 0..h {
            for x in 0..w {
                out[(y * mw + x0 + x) as usize] = im[(y * w + x) as usize];
            }
        }
    }
    (mw, h, out)
}

/// Stack montages vertically with a 2-px gap.
pub fn vstack(rows: &[(u32, u32, Vec<[f32; 3]>)]) -> (u32, u32, Vec<[f32; 3]>) {
    let w = rows.iter().map(|r| r.0).max().unwrap_or(1);
    let h: u32 = rows.iter().map(|r| r.1).sum::<u32>() + 2 * (rows.len() as u32 - 1);
    let mut out = vec![[0.0f32; 3]; (w * h) as usize];
    let mut y0 = 0;
    for (rw, rh, img) in rows {
        for y in 0..*rh {
            for x in 0..*rw {
                out[((y0 + y) * w + x) as usize] = img[(y * rw + x) as usize];
            }
        }
        y0 += rh + 2;
    }
    (w, h, out)
}
