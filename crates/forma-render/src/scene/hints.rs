//! The source renderer's integrator settings (film/2 [`RenderHints`]) in renderer form, so a
//! frame pulled from a `.blend` converges to the image Cycles makes of it:
//!
//! * **pixel filter** — Cycles importance-samples a separable filter from a 1024-entry
//!   inverted-CDF table (`scene/film.cpp: filter_table`, `util/math_cdf.{h,cpp}`) and offsets
//!   the raster position by `lookup_table_read(table, u)` (`kernel/camera/camera.h`). The
//!   table is rebuilt here with the same `f32` arithmetic (including Cycles' quirk that its
//!   last entry is never written and stays 0), and read with the same linear interpolation;
//! * **bounce limits per type** — `kernel/integrator/path_state.h: path_state_next`: Cycles
//!   stores `limit + 1` and, once a path's diffuse (glossy) bounce count reaches it, the next
//!   surface only adds its emission;
//! * **clamping** — `kernel/film/light_passes.h: film_clamp_light`: each contribution is scaled
//!   so `|r| + |g| + |b| ≤ 3 × clamp` (`scene/integrator.cpp`), direct when it leaves the
//!   camera-hit vertex, indirect otherwise;
//! * **filter glossy** — `kernel/integrator/surface_shader.h`: microfacet `alpha ≥
//!   0.5 · sqrt(1 − min_ray_pdf / blur_glossy)` once a path has taken a bounce of pdf below
//!   `blur_glossy`.
//!
//! Without hints every parameter takes its neutral value and the integrator is bit-identical
//! to v1 (`tests/tex_regress.rs`).

use forma_world::film::{PixelFilter, RenderHints};

use super::pack::Params;

/// Cycles `FILTER_TABLE_SIZE`.
pub const FILTER_TABLE_SIZE: usize = 1024;

fn filter_func(kind: PixelFilter, v: f32, width: f32) -> f32 {
    match kind {
        PixelFilter::Box => 1.0,
        PixelFilter::Gaussian => {
            let v = v * (6.0 / width);
            (-2.0 * v * v).exp()
        }
        PixelFilter::BlackmanHarris => {
            let v = std::f32::consts::TAU * (v / width + 0.5);
            0.35875 - 0.48829 * v.cos() + 0.14128 * (2.0 * v).cos() - 0.01168 * (3.0 * v).cos()
        }
    }
}

/// Cycles' pixel-filter importance table: raster offset (pixels, from the pixel's corner)
/// for `u ∈ [0, 1]` at 1023 even steps.
pub fn filter_table(kind: PixelFilter, filter_width: f32) -> Vec<f32> {
    let width = match kind {
        PixelFilter::Box => filter_width,
        PixelFilter::Gaussian => filter_width * 3.0,
        PixelFilter::BlackmanHarris => filter_width * 2.0,
    };
    let res = FILTER_TABLE_SIZE;
    // util_cdf_evaluate(res - 1, 0, width / 2, f)
    let (from, to) = (0.0f32, width * 0.5);
    let range = to - from;
    let n = res - 1;
    let mut cdf = vec![0.0f32; n + 1];
    for i in 0..n {
        let x = from + range * i as f32 / (n - 1) as f32;
        cdf[i + 1] = cdf[i] + filter_func(kind, x, width).abs();
    }
    let fac = if cdf[n] == 0.0 { 0.0 } else { 1.0 / cdf[n] };
    for c in &mut cdf {
        *c *= fac;
    }
    cdf[n] = 1.0;
    // util_cdf_invert(res, 0, width / 2, cdf, make_symmetric = true)
    let mut inv = vec![0.0f32; res];
    let half = (res - 1) / 2;
    for i in 0..=half {
        let x = i as f32 / half as f32;
        let mut index = cdf.partition_point(|&c| c <= x);
        let t = if index < cdf.len() - 1 {
            (x - cdf[index]) / (cdf[index + 1] - cdf[index])
        } else {
            index = cdf.len() - 1;
            0.0
        };
        let y = ((index as f32 + t) / (res - 1) as f32) * (2.0 * range);
        inv[half + i] = 0.5 * (1.0 + y);
        inv[half - i] = 0.5 * (1.0 - y);
    }
    inv
}

/// Cycles `lookup_table_read` over a table of `t.len()` entries.
#[inline(always)]
pub fn table_read(t: &[f32], x: f32) -> f32 {
    let n = t.len();
    let x = x.clamp(0.0, 1.0) * (n - 1) as f32;
    let index = (x as usize).min(n - 1);
    let nindex = (index + 1).min(n - 1);
    let f = x - index as f32;
    let d0 = t[index];
    if f == 0.0 {
        return d0;
    }
    (1.0 - f) * d0 + f * t[nindex]
}

/// The pixel-filter table a scene needs, or `None` for a one-pixel box (v1 behaviour).
pub fn scene_filter(h: Option<&RenderHints>) -> Option<Vec<f32>> {
    let h = h?;
    if h.pixel_filter == PixelFilter::Box && h.filter_width == 1.0 {
        return None;
    }
    Some(filter_table(h.pixel_filter, h.filter_width.max(0.01)))
}

/// Neutral hint parameters (v1 behaviour).
pub fn neutral(p: &mut Params) {
    p.filter_off = 0;
    p.filter_n = 0;
    p.max_diffuse = u32::MAX;
    p.max_glossy = u32::MAX;
    p.clamp_direct = f32::MAX;
    p.clamp_indirect = f32::MAX;
    p.filter_glossy = 0.0;
}

/// Fill the hint parameters. `filter_off` / `filter_n` are set by the caller (they depend on
/// the table layout). Returns the effective total bounce limit.
pub fn apply(p: &mut Params, h: Option<&RenderHints>, max_bounces: u32) -> u32 {
    neutral(p);
    let Some(h) = h else {
        return max_bounces;
    };
    let clamp = |c: f32| if c > 0.0 { 3.0 * c } else { f32::MAX };
    p.max_diffuse = h.diffuse_bounces.saturating_add(1);
    p.max_glossy = h.glossy_bounces.saturating_add(1);
    p.clamp_direct = clamp(h.clamp_direct);
    p.clamp_indirect = clamp(h.clamp_indirect);
    p.filter_glossy = if h.filter_glossy > 0.0 {
        1.0 / h.filter_glossy
    } else {
        0.0
    };
    max_bounces.min(h.max_bounces)
}

/// Scale `c` so `|r| + |g| + |b| ≤ limit` (Cycles `film_clamp_light`).
#[inline(always)]
pub fn clamp_light(c: crate::math::V3, limit: f32) -> crate::math::V3 {
    let sum = c.x.abs() + c.y.abs() + c.z.abs();
    if sum > limit {
        c * (limit / sum)
    } else {
        c
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blackman_harris_table_is_symmetric_and_spans_three_pixels() {
        let t = filter_table(PixelFilter::BlackmanHarris, 1.5);
        assert_eq!(t.len(), 1024);
        assert!((t[511] - 0.5).abs() < 1e-3, "centre {}", t[511]);
        assert!(t[0] < -0.9 && t[1022] > 1.9, "{} {}", t[0], t[1022]);
        assert_eq!(t[1023], 0.0, "Cycles never writes the last entry");
        for i in 0..511 {
            assert!((t[511 - i] - 0.5 + (t[511 + i] - 0.5)).abs() < 1e-5);
        }
    }
}
