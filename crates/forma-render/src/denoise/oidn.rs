//! Intel Open Image Denoise (CPU device, "RT" filter, HDR, albedo + normal guides).
//! Links a system or Blender-shipped `libOpenImageDenoise` through `OIDN_DIR`.

use crate::renderer::RenderOutput;

/// Denoise `out.color` with its albedo and normal passes.
pub fn denoise(out: &RenderOutput) -> Result<Vec<[f32; 3]>, String> {
    let (w, h) = (out.width as usize, out.height as usize);
    let flat = |v: &[[f32; 3]]| -> Vec<f32> { v.iter().flat_map(|p| p.iter().copied()).collect() };
    let color = flat(&out.color);
    let albedo = flat(&out.albedo);
    let normal = flat(&out.normal);
    let mut res = vec![0f32; color.len()];
    let dev = oidn::Device::cpu().map_err(|e| format!("OIDN device: {e:?}"))?;
    oidn::RayTracing::try_new(&dev)
        .map_err(|e| format!("OIDN filter: {e:?}"))?
        .hdr(true)
        .srgb(false)
        .image_dimensions(w, h)
        .albedo_normal(&albedo, &normal)
        .filter(&color, &mut res)
        .map_err(|e| format!("{e:?}"))?;
    if let Err(e) = dev.get_error() {
        return Err(format!("{e:?}"));
    }
    Ok(res.chunks(3).map(|c| [c[0], c[1], c[2]]).collect())
}
