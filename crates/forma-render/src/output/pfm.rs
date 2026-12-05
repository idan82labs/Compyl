//! Portable float map (little-endian RGB, bottom row first as the format requires).

use std::io::{BufRead, Read, Write};
use std::path::Path;

use crate::{RenderError, Result};

pub fn write_pfm(path: &Path, w: u32, h: u32, px: &[[f32; 3]]) -> Result<()> {
    let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
    write!(f, "PF\n{w} {h}\n-1.0\n")?;
    for y in (0..h).rev() {
        for x in 0..w {
            for c in px[(y * w + x) as usize] {
                f.write_all(&c.to_le_bytes())?;
            }
        }
    }
    f.flush()?;
    Ok(())
}

/// Read a PFM (either endianness) into top-row-first RGB.
pub fn read_pfm(path: &Path) -> Result<(u32, u32, Vec<[f32; 3]>)> {
    let mut r = std::io::BufReader::new(std::fs::File::open(path)?);
    let mut line = String::new();
    let mut header = Vec::new();
    while header.len() < 3 {
        line.clear();
        if r.read_line(&mut line)? == 0 {
            return Err(RenderError::InvalidScene("truncated PFM header".into()));
        }
        let t = line.trim();
        if !t.is_empty() {
            header.push(t.to_string());
        }
    }
    if header[0] != "PF" {
        return Err(RenderError::InvalidScene("not an RGB PFM".into()));
    }
    let dims: Vec<u32> = header[1]
        .split_whitespace()
        .filter_map(|s| s.parse().ok())
        .collect();
    let (w, h) = match dims.as_slice() {
        [w, h] => (*w, *h),
        _ => return Err(RenderError::InvalidScene("bad PFM size".into())),
    };
    let scale: f32 = header[2]
        .parse()
        .map_err(|_| RenderError::InvalidScene("bad PFM scale".into()))?;
    let mut buf = Vec::new();
    r.read_to_end(&mut buf)?;
    let n = (w * h) as usize;
    if buf.len() < n * 12 {
        return Err(RenderError::InvalidScene("truncated PFM data".into()));
    }
    let rd = |i: usize| {
        let b = [buf[i], buf[i + 1], buf[i + 2], buf[i + 3]];
        if scale < 0.0 {
            f32::from_le_bytes(b)
        } else {
            f32::from_be_bytes(b)
        }
    };
    let mut out = vec![[0f32; 3]; n];
    for y in 0..h as usize {
        for x in 0..w as usize {
            let src = ((h as usize - 1 - y) * w as usize + x) * 12;
            out[y * w as usize + x] = [rd(src), rd(src + 4), rd(src + 8)];
        }
    }
    Ok((w, h, out))
}
