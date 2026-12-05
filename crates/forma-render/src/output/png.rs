//! PNG writers: display-referred colour and pass visualisations.

use std::path::Path;

use super::tonemap::standard_u8;
use crate::{RenderError, Result};

fn write_rgb8(path: &Path, w: u32, h: u32, data: &[u8]) -> Result<()> {
    let f = std::fs::File::create(path)?;
    let mut enc = ::png::Encoder::new(std::io::BufWriter::new(f), w, h);
    enc.set_color(::png::ColorType::Rgb);
    enc.set_depth(::png::BitDepth::Eight);
    enc.set_source_srgb(::png::SrgbRenderingIntent::Perceptual);
    let mut wr = enc
        .write_header()
        .map_err(|e| RenderError::Io(std::io::Error::other(e.to_string())))?;
    wr.write_image_data(data)
        .map_err(|e| RenderError::Io(std::io::Error::other(e.to_string())))?;
    Ok(())
}

/// Linear colour → "Standard" sRGB PNG with `exposure` stops.
pub fn write_srgb(path: &Path, w: u32, h: u32, px: &[[f32; 3]], exposure: f32) -> Result<()> {
    let data: Vec<u8> = px
        .iter()
        .flat_map(|p| p.map(|c| standard_u8(c, exposure)))
        .collect();
    write_rgb8(path, w, h, &data)
}

/// Normals mapped `n * 0.5 + 0.5` (no hit = black).
pub fn write_normal(path: &Path, w: u32, h: u32, n: &[[f32; 3]]) -> Result<()> {
    let data: Vec<u8> = n
        .iter()
        .flat_map(|p| {
            let z = p[0] == 0.0 && p[1] == 0.0 && p[2] == 0.0;
            p.map(|c| {
                if z {
                    0
                } else {
                    ((c * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0 + 0.5) as u8
                }
            })
        })
        .collect();
    write_rgb8(path, w, h, &data)
}

/// Depth: near = white, far = dark (normalised to the frame's 1st–99th percentile), no hit = black.
pub fn write_depth(path: &Path, w: u32, h: u32, d: &[f32]) -> Result<()> {
    let mut hits: Vec<f32> = d.iter().copied().filter(|v| *v > 0.0).collect();
    hits.sort_by(f32::total_cmp);
    let (lo, hi) = if hits.is_empty() {
        (0.0, 1.0)
    } else {
        (hits[hits.len() / 100], hits[hits.len() * 99 / 100])
    };
    let span = (hi - lo).max(1e-6);
    let data: Vec<u8> = d
        .iter()
        .flat_map(|&v| {
            let g = if v <= 0.0 {
                0
            } else {
                ((1.0 - ((v - lo) / span).clamp(0.0, 1.0)) * 215.0 + 40.0) as u8
            };
            [g, g, g]
        })
        .collect();
    write_rgb8(path, w, h, &data)
}

/// Object ids as distinct hashed colours (0 = black).
pub fn write_ids(path: &Path, w: u32, h: u32, ids: &[u32]) -> Result<()> {
    let data: Vec<u8> = ids
        .iter()
        .flat_map(|&id| {
            if id == 0 {
                [0, 0, 0]
            } else {
                let x = crate::rng::pcg_hash(id);
                [
                    (64 + (x & 0xbf)) as u8,
                    (64 + ((x >> 8) & 0xbf)) as u8,
                    (64 + ((x >> 16) & 0xbf)) as u8,
                ]
            }
        })
        .collect();
    write_rgb8(path, w, h, &data)
}
