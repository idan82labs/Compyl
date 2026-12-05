//! The material model: the Principled subset (base colour, metallic, roughness) as a
//! diffuse/GGX mix. Per shading point, with `c = cos θ_o` against the shading normal and
//! `F = fresnel_dielectric(c, 1.5)` (Cycles `fresnel_dielectric_cos`):
//!
//! ```text
//! f = kd · Lambert + ks · GGX(α = roughness²)
//! kd = (1 − metallic) · (1 − F) · base
//! ks = (1 − metallic) · F · white + metallic · base
//! ```
//!
//! GGX is Cycles' "Glossy BSDF, GGX": VNDF sampling, height-correlated Smith G2, Fresnel =
//! tint. The whole model is exactly Cycles'
//! `Mix(metallic, Mix(Fresnel(1.5), Diffuse(base), Glossy(white)), Glossy(base))`, which is
//! what `tools/cycles_ref.py` builds for the oracle tests. It is *not* Cycles' Principled BSDF
//! (no multiscatter GGX, no F82 metal tint, no energy-preserving albedo scaling); the
//! difference is measured and reported, not hidden.

use std::f32::consts::PI;

use crate::math::{v3, V3};
use crate::scene::pack::MatRec;

/// Specular IOR of the dielectric layer (Principled default, F0 = 0.04).
pub const IOR: f32 = 1.5;
/// Minimum GGX alpha (roughness 0 would be a delta lobe).
pub const MIN_ALPHA: f32 = 1e-3;

/// Unpolarised dielectric Fresnel reflectance, Cycles `fresnel_dielectric_cos`.
#[inline(always)]
pub fn fresnel_dielectric(cosi: f32, eta: f32) -> f32 {
    let c = cosi.abs();
    let g = eta * eta - 1.0 + c * c;
    if g > 0.0 {
        let g = g.sqrt();
        let a = (g - c) / (g + c);
        let b = (c * (g + c) - 1.0) / (c * (g - c) + 1.0);
        0.5 * a * a * (1.0 + b * b)
    } else {
        1.0
    }
}

/// Lobe weights at one shading point.
#[derive(Clone, Copy, Debug)]
pub struct Lobes {
    pub kd: V3,
    pub ks: V3,
    pub alpha: f32,
    /// Probability of sampling the GGX lobe.
    pub p_spec: f32,
}

impl Lobes {
    #[inline(always)]
    pub fn new(m: &MatRec, cos_o: f32) -> Lobes {
        let f = fresnel_dielectric(cos_o, IOR);
        let diel = 1.0 - m.metallic;
        let kd = m.base * (diel * (1.0 - f));
        let ks = V3::splat(diel * f) + m.base * m.metallic;
        let (ld, ls) = (kd.lum(), ks.lum());
        let p_spec = if ld + ls > 0.0 { ls / (ld + ls) } else { 0.0 };
        Lobes {
            kd,
            ks,
            alpha: (m.roughness * m.roughness).max(MIN_ALPHA),
            p_spec,
        }
    }
    /// Albedo for the denoiser AOV.
    #[inline(always)]
    pub fn albedo(&self) -> V3 {
        (self.kd + self.ks).clamp01()
    }
    #[inline(always)]
    pub fn is_black(&self) -> bool {
        self.kd.lum() + self.ks.lum() <= 0.0
    }
}

#[inline(always)]
pub fn ggx_d(a2: f32, c: f32) -> f32 {
    let d = c * c * (a2 - 1.0) + 1.0;
    a2 / (PI * d * d)
}

#[inline(always)]
pub fn ggx_lambda(a2: f32, c: f32) -> f32 {
    let c2 = c * c;
    let t2 = ((1.0 - c2) / c2).max(0.0);
    0.5 * (-1.0 + (1.0 + a2 * t2).sqrt())
}

/// Evaluate in the local frame (z = shading normal). Returns `(f · cos θ_i, pdf)`.
#[inline(always)]
pub fn eval(l: &Lobes, wo: V3, wi: V3) -> (V3, f32) {
    if wi.z <= 0.0 || wo.z <= 0.0 {
        return (V3::ZERO, 0.0);
    }
    let a2 = l.alpha * l.alpha;
    let h = (wo + wi).norm();
    let d = ggx_d(a2, h.z);
    let lo = ggx_lambda(a2, wo.z);
    let li = ggx_lambda(a2, wi.z);
    let spec_fc = d / ((1.0 + lo + li) * 4.0 * wo.z);
    let spec_pdf = d / ((1.0 + lo) * 4.0 * wo.z);
    let diff = wi.z / PI;
    let fc = l.kd * diff + l.ks * spec_fc;
    let pdf = (1.0 - l.p_spec) * diff + l.p_spec * spec_pdf;
    (fc, pdf)
}

/// Sample `wi`. Returns `(wi, f·cos/pdf, pdf)` or `None` when the sample is below the surface.
#[inline(always)]
pub fn sample(l: &Lobes, wo: V3, u0: f32, u1: f32, u2: f32) -> Option<(V3, V3, f32)> {
    let wi = if u0 < l.p_spec {
        // Heitz 2018 visible-normal sampling.
        let a = l.alpha;
        let vh = v3(a * wo.x, a * wo.y, wo.z).norm();
        let lensq = vh.x * vh.x + vh.y * vh.y;
        let t1v = if lensq > 0.0 {
            v3(-vh.y, vh.x, 0.0) / lensq.sqrt()
        } else {
            v3(1.0, 0.0, 0.0)
        };
        let t2v = vh.cross(t1v);
        let r = u1.sqrt();
        let phi = 2.0 * PI * u2;
        let t1 = r * phi.cos();
        let mut t2 = r * phi.sin();
        let s = 0.5 * (1.0 + vh.z);
        t2 = (1.0 - s) * (1.0 - t1 * t1).max(0.0).sqrt() + s * t2;
        let nh = t1v * t1 + t2v * t2 + vh * (1.0 - t1 * t1 - t2 * t2).max(0.0).sqrt();
        let h = v3(a * nh.x, a * nh.y, nh.z.max(1e-6)).norm();
        h * (2.0 * wo.dot(h)) - wo
    } else {
        let r = u1.sqrt();
        let phi = 2.0 * PI * u2;
        v3(r * phi.cos(), r * phi.sin(), (1.0 - u1).max(0.0).sqrt())
    };
    if wi.z <= 0.0 {
        return None;
    }
    let (fc, pdf) = eval(l, wo, wi);
    if pdf <= 0.0 {
        return None;
    }
    Some((wi, fc / pdf, pdf))
}
