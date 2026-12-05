//! Linear 32-bit float OpenEXR (RGB) for compositing round trips.

use std::path::Path;

use crate::{RenderError, Result};

pub fn write_exr(path: &Path, w: u32, h: u32, px: &[[f32; 3]]) -> Result<()> {
    ::exr::prelude::write_rgb_file(path, w as usize, h as usize, |x, y| {
        let p = px[y * w as usize + x];
        (p[0], p[1], p[2])
    })
    .map_err(|e| RenderError::Io(std::io::Error::other(e.to_string())))
}
