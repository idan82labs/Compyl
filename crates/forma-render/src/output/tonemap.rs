//! Display transform. v1 has Blender's "Standard" view only (exposure, clamp, sRGB OETF);
//! AgX is v1.1 (R8 §3.1, licence of the LUT unconfirmed).

/// sRGB opto-electronic transfer function of a clamped linear value.
#[inline]
pub fn srgb_oetf(c: f32) -> f32 {
    let c = c.clamp(0.0, 1.0);
    if c <= 0.003_130_8 {
        12.92 * c
    } else {
        1.055 * c.powf(1.0 / 2.4) - 0.055
    }
}

/// Linear → 8-bit "Standard" view with `exposure` stops.
#[inline]
pub fn standard_u8(c: f32, exposure: f32) -> u8 {
    let s = (2.0f32).powf(exposure);
    (srgb_oetf(c * s) * 255.0 + 0.5) as u8
}
