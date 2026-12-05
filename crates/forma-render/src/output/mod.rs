//! Writers: linear PFM (and EXR behind `exr`), sRGB "Standard" PNG, pass visualisations.

#[cfg(feature = "exr")]
pub mod exr;
pub mod pfm;
pub mod png;
pub mod tonemap;

use std::path::Path;

use crate::renderer::RenderOutput;
use crate::Result;

impl RenderOutput {
    /// Linear colour as PFM.
    pub fn save_pfm(&self, path: impl AsRef<Path>) -> Result<()> {
        pfm::write_pfm(path.as_ref(), self.width, self.height, &self.color)
    }
    /// Linear colour as 32-bit float EXR (feature `exr`).
    #[cfg(feature = "exr")]
    pub fn save_exr(&self, path: impl AsRef<Path>) -> Result<()> {
        exr::write_exr(path.as_ref(), self.width, self.height, &self.color)
    }
    /// Display-referred PNG: Blender "Standard" view (exposure, clamp, sRGB OETF).
    pub fn save_png(&self, path: impl AsRef<Path>) -> Result<()> {
        png::write_srgb(
            path.as_ref(),
            self.width,
            self.height,
            &self.color,
            self.exposure,
        )
    }
    /// Write `<stem>.png`, `<stem>.pfm` and pass visualisations `<stem>_{albedo,normal,depth,id}.png`.
    pub fn save_all(&self, stem: impl AsRef<Path>) -> Result<()> {
        let stem = stem.as_ref().to_string_lossy().to_string();
        self.save_png(format!("{stem}.png"))?;
        self.save_pfm(format!("{stem}.pfm"))?;
        png::write_srgb(
            Path::new(&format!("{stem}_albedo.png")),
            self.width,
            self.height,
            &self.albedo,
            0.0,
        )?;
        png::write_normal(
            Path::new(&format!("{stem}_normal.png")),
            self.width,
            self.height,
            &self.normal,
        )?;
        png::write_depth(
            Path::new(&format!("{stem}_depth.png")),
            self.width,
            self.height,
            &self.depth,
        )?;
        png::write_ids(
            Path::new(&format!("{stem}_id.png")),
            self.width,
            self.height,
            &self.object_id,
        )?;
        Ok(())
    }
}
