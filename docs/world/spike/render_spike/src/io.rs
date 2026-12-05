//! PFM (linear float) and PNG (display-referred) output.
use crate::v3::V3;
use std::io::Write;

pub fn write_pfm(path: &str, w: u32, h: u32, px: &[V3]) {
    let mut f = std::io::BufWriter::new(std::fs::File::create(path).expect("pfm"));
    write!(f, "PF\n{} {}\n-1.0\n", w, h).unwrap();
    for y in (0..h).rev() {
        for x in 0..w {
            let p = px[(y * w + x) as usize];
            for c in [p.x, p.y, p.z] {
                f.write_all(&c.to_le_bytes()).unwrap();
            }
        }
    }
}

#[inline]
pub fn srgb_oetf(c: f32) -> f32 {
    let c = c.clamp(0.0, 1.0);
    if c <= 0.0031308 {
        12.92 * c
    } else {
        1.055 * c.powf(1.0 / 2.4) - 0.055
    }
}

/// "Standard" view transform (sRGB OETF of clamped linear), like Blender's Standard view.
pub fn write_png(path: &str, w: u32, h: u32, px: &[V3], exposure: f32) {
    let f = std::fs::File::create(path).expect("png");
    let mut enc = png::Encoder::new(std::io::BufWriter::new(f), w, h);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    let mut wr = enc.write_header().unwrap();
    let mut data = Vec::with_capacity((w * h * 3) as usize);
    for p in px {
        for c in [p.x, p.y, p.z] {
            data.push((srgb_oetf(c * exposure) * 255.0 + 0.5) as u8);
        }
    }
    wr.write_image_data(&data).unwrap();
}

pub fn peak_rss_mb() -> f64 {
    let s = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    for l in s.lines() {
        if let Some(r) = l.strip_prefix("VmHWM:") {
            let kb: f64 = r.trim().trim_end_matches("kB").trim().parse().unwrap_or(0.0);
            return kb / 1024.0;
        }
    }
    0.0
}
