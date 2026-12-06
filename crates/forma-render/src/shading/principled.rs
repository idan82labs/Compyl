//! Principled v2 parity (materials track, D5): the reflection part of Cycles' Principled
//! BSDF for film/2 materials (those with `MaterialInputs`; v1 materials keep the
//! diffuse/GGX mix of [`super::bsdf`], so constant-material scenes stay bit-identical).
//!
//! Per shading point, as `svm_node_closure_bsdf` / `bsdf_microfacet.h` (Cycles 5.x):
//!
//! ```text
//! metal     weight m,        GGX, F82-tint Fresnel  F = sat(Schlick(F0=base) − B·c·(1−c)⁶)
//! specular  weight (1 − m),  GGX, generalized Schlick: mix(f0·tint, 1, sat((F(η,c) − f0)/(1 − f0)))
//!           with f0 = F0(ior)·2·level and η = ior_from_F0(f0) (Specular IOR Level)
//! diffuse   weight (1 − m)·sat(1 − max(darkening)·max(albedo_spec(μ))) · base / π
//! ```
//!
//! Both GGX lobes get Cycles' multiple-scattering energy compensation
//! (`microfacet_ggx_preserve_energy`): the single-scattering lobe is scaled by
//! `1 + Fms·(1/E(μ) − 1)`, `Fms = Fss·Eavg / (1 − Fss·(1 − Eavg))` (Kulla & Conty 2017).
//! `E(μ, r)`, `Eavg(r)` and the generalized-Schlick albedo factor `s(r, μ, η)` (albedo of
//! the unit lobe `f0 = 0, f90 = 1` under the energy scale `1/E`) are tables
//! indexed like Cycles' (`r` = roughness, `√μ`, `√((η−1)/(η+1))`), **computed here** by
//! stratified quadrature of the same GGX model (not copied from Cycles); they are packed
//! into the texture buffer so the CPU and WGSL kernels read the same numbers.
//!
//! Not modelled (coded `UNMODELLED:*` upstream): coat, sheen, transmission, subsurface,
//! anisotropy, thin film.

use std::f32::consts::PI;
use std::sync::OnceLock;

use crate::math::{v3, V3};
use crate::scene::pack::MatRec;
use crate::shading::bsdf::{fresnel_dielectric, ggx_lambda, Lobes, Spec2, MIN_ALPHA};

/// Texture-record words (after the slots and the normal strength at word 73).
pub const REC_NSTRENGTH: usize = 73;
/// 1 = Principled v2 material.
pub const REC_V2: usize = 74;
/// Adjusted specular IOR η (f32).
pub const REC_ETA: usize = 75;
/// `f0` = F0(η) after the IOR-level scaling (f32).
pub const REC_F0: usize = 76;
/// Specular tint (3 × f32): dielectric f0 tint and the metal's F82 tint (clamped to 1).
pub const REC_TINT: usize = 77;
/// Cosine-weighted average of the dielectric Fresnel at η (f32), for `Fss`.
pub const REC_FSS: usize = 80;
/// Words of a material texture record.
pub const MAT_WORDS: usize = 84;

/// Table sizes: `E(r, √μ)`, `Eavg(r)`, `s(r, √μ, z)`.
pub const E_R: usize = 32;
pub const E_M: usize = 32;
pub const S_R: usize = 16;
pub const S_M: usize = 16;
pub const S_Z: usize = 16;
/// Word offsets inside the table block.
pub const T_E: usize = 0;
pub const T_EAVG: usize = E_R * E_M;
pub const T_S: usize = T_EAVG + E_R;
pub const TABLE_WORDS: usize = T_S + S_R * S_M * S_Z;

/// `F0` of a dielectric of IOR `eta`.
#[inline(always)]
pub fn f0_from_ior(eta: f32) -> f32 {
    let r = (eta - 1.0) / (eta + 1.0);
    r * r
}

/// Inverse of [`f0_from_ior`] (η ≥ 1).
#[inline(always)]
pub fn ior_from_f0(f0: f32) -> f32 {
    let s = f0.clamp(0.0, 0.99).sqrt();
    (1.0 + s) / (1.0 - s)
}

/// Cycles `fresnel_f82tint_B`.
#[inline(always)]
pub fn f82_b(f0: V3, tint: V3) -> V3 {
    let f = 6.0f32 / 7.0;
    let f5 = f * f * f * f * f;
    let schlick = f0 * (1.0 - f5) + V3::splat(f5);
    schlick.cmul(V3::ONE - tint) * (7.0 / (f5 * f))
}

/// Cycles `fresnel_f82` (per channel, saturated).
#[inline(always)]
pub fn f82(c: f32, f0: V3, b: V3) -> V3 {
    let s = (1.0 - c).clamp(0.0, 1.0);
    let s5 = s * s * s * s * s;
    let schlick = f0 * (1.0 - s5) + V3::splat(s5);
    (schlick - b * (c * s5 * s)).clamp01()
}

/// Generalized-Schlick dielectric of the Principled specular layer at `cos(h, wo)`.
#[inline(always)]
pub fn spec_fresnel(c: f32, f0t: V3, eta: f32, f0r: f32) -> V3 {
    let fr = fresnel_dielectric(c, eta);
    let s = if f0r < 1.0 {
        ((fr - f0r) / (1.0 - f0r)).clamp(0.0, 1.0)
    } else {
        1.0
    };
    f0t * (1.0 - s) + V3::splat(s)
}

/// Cosine-weighted hemispherical average of the dielectric Fresnel, `2∫F(μ)μ dμ`.
pub fn fresnel_dielectric_fss(eta: f32) -> f32 {
    let n = 512;
    let mut acc = 0.0f64;
    for i in 0..n {
        let mu = (i as f32 + 0.5) / n as f32;
        acc += f64::from(fresnel_dielectric(mu, eta) * mu);
    }
    (2.0 * acc / f64::from(n)) as f32
}

// ---------------------------------------------------------------------------------------
// Tables
// ---------------------------------------------------------------------------------------

/// Visible-normal sample (Heitz 2018), local frame, isotropic `a`.
fn vndf(wo: V3, a: f32, u1: f32, u2: f32) -> V3 {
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
    v3(a * nh.x, a * nh.y, nh.z.max(1e-6)).norm()
}

/// `∫ f_ss · F · cos dω` for GGX (`F(cos(h, wo))`), by `n × n` stratified VNDF quadrature.
fn albedo(mu: f32, alpha: f32, n: usize, fresnel: impl Fn(f32) -> f32) -> f64 {
    let mu = mu.clamp(1e-4, 1.0);
    let wo = v3((1.0 - mu * mu).max(0.0).sqrt(), 0.0, mu);
    let a2 = alpha * alpha;
    let lo = ggx_lambda(a2, mu);
    let mut acc = 0.0f64;
    for i in 0..n {
        for j in 0..n {
            let h = vndf(
                wo,
                alpha,
                (i as f32 + 0.5) / n as f32,
                (j as f32 + 0.5) / n as f32,
            );
            let c = wo.dot(h);
            let wi = h * (2.0 * c) - wo;
            if wi.z <= 0.0 {
                continue;
            }
            let li = ggx_lambda(a2, wi.z);
            // f·cos / pdf_vndf = G2 / G1(wo).
            acc += f64::from(fresnel(c) * (1.0 + lo) / (1.0 + lo + li));
        }
    }
    acc / (n * n) as f64
}

fn grid_alpha(i: usize, n: usize) -> f32 {
    let r = i as f32 / (n - 1) as f32;
    (r * r).max(MIN_ALPHA)
}

fn grid_mu(j: usize, n: usize) -> f32 {
    let y = j as f32 / (n - 1) as f32;
    y * y
}

fn grid_eta(k: usize, n: usize) -> f32 {
    let z = (k as f32 / (n - 1) as f32).min(0.98);
    let z2 = z * z;
    ((1.0 + z2) / (1.0 - z2)).max(1.0 + 1e-4)
}

fn build_tables() -> Vec<f32> {
    let q = 32;
    let mut t = vec![0f32; TABLE_WORDS];
    for i in 0..E_R {
        let a = grid_alpha(i, E_R);
        let mut avg = 0.0f64;
        for j in 0..E_M {
            t[T_E + i * E_M + j] = albedo(grid_mu(j, E_M), a, q, |_| 1.0) as f32;
        }
        // Eavg = 2 ∫ E(μ) μ dμ (midpoint rule on μ).
        let n = 64;
        for k in 0..n {
            let mu = (k as f32 + 0.5) / n as f32;
            avg += albedo(mu, a, 16, |_| 1.0) * f64::from(mu);
        }
        t[T_EAVG + i] = (2.0 * avg / f64::from(n)) as f32;
    }
    for i in 0..S_R {
        let a = grid_alpha(i, S_R);
        for k in 0..S_Z {
            let eta = grid_eta(k, S_Z);
            let f0 = f0_from_ior(eta);
            let unit = |c: f32| -> f32 {
                if f0 >= 1.0 {
                    1.0
                } else {
                    ((fresnel_dielectric(c, eta) - f0) / (1.0 - f0)).clamp(0.0, 1.0)
                }
            };
            for j in 0..S_M {
                // Albedo of the unit lobe (f0 = 0, f90 = 1) with Cycles' energy scale 1/E:
                // then darkening · mix(f0, 1, s) is exactly the compensated lobe's albedo.
                let mu = grid_mu(j, S_M);
                let e = albedo(mu, a, q, |_| 1.0).max(1e-6);
                let es = albedo(mu, a, q, unit);
                t[T_S + (i * S_M + j) * S_Z + k] = (es / e).min(1.0) as f32;
            }
        }
    }
    t
}

/// The tables as buffer words (built once per process, deterministic).
pub fn table_words() -> &'static [u32] {
    static T: OnceLock<Vec<u32>> = OnceLock::new();
    T.get_or_init(|| build_tables().into_iter().map(f32::to_bits).collect())
}

#[inline(always)]
fn word(t: &[u32], i: usize) -> f32 {
    f32::from_bits(t[i])
}

/// Cycles `lookup_table_read`: linear, `x ∈ [0, 1]` over `n` samples at `i / (n − 1)`.
#[inline(always)]
pub fn lut1(t: &[u32], off: usize, n: usize, x: f32) -> f32 {
    let x = x.clamp(0.0, 1.0) * (n - 1) as f32;
    let i = (x as usize).min(n - 1);
    let j = (i + 1).min(n - 1);
    let f = x - i as f32;
    word(t, off + i) * (1.0 - f) + word(t, off + j) * f
}

/// Bilinear table read, `x` major (`n_x × n_y`).
#[inline(always)]
pub fn lut2(t: &[u32], off: usize, nx: usize, ny: usize, x: f32, y: f32) -> f32 {
    let x = x.clamp(0.0, 1.0) * (nx - 1) as f32;
    let i = (x as usize).min(nx - 1);
    let i1 = (i + 1).min(nx - 1);
    let fx = x - i as f32;
    let a = lut1(t, off + i * ny, ny, y);
    let b = lut1(t, off + i1 * ny, ny, y);
    a * (1.0 - fx) + b * fx
}

/// Trilinear table read (`n_x × n_y × n_z`, `z` fastest).
#[inline(always)]
#[expect(clippy::too_many_arguments, reason = "mirrors the WGSL `lut3`")]
pub fn lut3(t: &[u32], off: usize, nx: usize, ny: usize, nz: usize, x: f32, y: f32, z: f32) -> f32 {
    let x = x.clamp(0.0, 1.0) * (nx - 1) as f32;
    let i = (x as usize).min(nx - 1);
    let i1 = (i + 1).min(nx - 1);
    let fx = x - i as f32;
    let a = lut2(t, off + i * ny * nz, ny, nz, y, z);
    let b = lut2(t, off + i1 * ny * nz, ny, nz, y, z);
    a * (1.0 - fx) + b * fx
}

/// Principled v2 lobes at a shading point. `rec`: the material's texture record (words),
/// `tab`/`ggx`: the buffer and word offset of the tables, `m`: textured material values.
pub fn lobes(m: &MatRec, rec: &[u32], tab: &[u32], ggx: u32, cos_o: f32) -> Lobes {
    let g = ggx as usize;
    let mu = cos_o.clamp(0.0, 1.0);
    let r = m.roughness.clamp(0.0, 1.0);
    let alpha = (r * r).max(MIN_ALPHA);
    let y = mu.sqrt();
    let e = lut2(tab, g + T_E, E_R, E_M, r, y).max(1e-4);
    let eavg = lut1(tab, g + T_EAVG, E_R, r);
    let ms = |fss: V3| -> V3 {
        // 1 + Fms·(1/E − 1) per channel.
        let one = V3::ONE;
        let fms = (fss * eavg).cmul((one - fss * (1.0 - eavg)).recip());
        one + fms * (1.0 / e - 1.0)
    };
    let metal = m.metallic.clamp(0.0, 1.0);
    let tint = v3(
        word(rec, REC_TINT),
        word(rec, REC_TINT + 1),
        word(rec, REC_TINT + 2),
    );
    // Metal: F82 tint.
    let f0m = m.base.max(V3::ZERO).min(V3::ONE);
    let tint_m = tint.min(V3::ONE);
    let bm = if tint_m == V3::ONE {
        V3::ZERO
    } else {
        f82_b(f0m, tint_m)
    };
    let fss_m = f0m * (20.0 / 21.0) + V3::splat(1.0 / 21.0) - bm * (1.0 / 126.0);
    let wm = ms(fss_m) * metal;
    // Dielectric specular: generalized Schlick on the real Fresnel curve.
    let eta = word(rec, REC_ETA);
    let f0r = word(rec, REC_F0);
    let diel = 1.0 - metal;
    let f0t = (tint * f0r).min(V3::ONE);
    let (ws, kd_scale) = if eta != 1.0 && diel > 0.0 {
        let fss_real = word(rec, REC_FSS);
        let s_avg = if f0r < 1.0 {
            ((fss_real - f0r) / (1.0 - f0r)).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let fss_s = f0t * (1.0 - s_avg) + V3::splat(s_avg);
        let mult = ms(fss_s);
        // Layering (closure_layering_weight): 1 − max(darkening) · max(albedo estimate).
        let darkening = mult * e;
        let z = ((eta - 1.0) / (eta + 1.0)).abs().sqrt();
        let s = lut3(tab, g + T_S, S_R, S_M, S_Z, r, y, z);
        let alb = f0t * (1.0 - s) + V3::splat(s);
        (
            mult * diel,
            (1.0 - darkening.max_c() * alb.max_c()).clamp(0.0, 1.0),
        )
    } else {
        (V3::ZERO, 1.0)
    };
    let kd = m.base * (diel * kd_scale);
    // Specular albedo estimate (lobe selection, albedo AOV): Fss of each lobe.
    let ks_est = {
        let alb_s = if eta != 1.0 {
            let s = lut3(
                tab,
                g + T_S,
                S_R,
                S_M,
                S_Z,
                r,
                y,
                ((eta - 1.0) / (eta + 1.0)).abs().sqrt(),
            );
            f0t * (1.0 - s) + V3::splat(s)
        } else {
            V3::ZERO
        };
        (alb_s * diel + fss_m * metal).max(V3::ZERO)
    };
    let (ld, ls) = (kd.lum(), ks_est.lum());
    let p_spec = if ld + ls > 0.0 { ls / (ld + ls) } else { 0.0 };
    Lobes {
        kd,
        ks: ks_est,
        alpha,
        p_spec,
        v2: Some(Spec2 {
            wm,
            f0m,
            bm,
            ws,
            f0t,
            eta,
            f0r,
        }),
    }
}

/// Record words for a Principled v2 material: `(eta, f0, tint, Fss_real)`.
pub fn record_words(specular_ior: f32, specular_weight: f32, tint: [f32; 3]) -> [u32; 10] {
    let ior = specular_ior.max(1e-5);
    let level = (0.5 * specular_weight).max(0.0);
    let mut f0 = f0_from_ior(ior);
    let mut eta = ior;
    if level != 0.5 {
        f0 *= 2.0 * level;
        eta = ior_from_f0(f0);
        if ior < 1.0 {
            eta = 1.0 / eta;
        }
    }
    let f0r = f0_from_ior(eta);
    let mut w = [0u32; 10];
    w[0] = 1;
    w[1] = eta.to_bits();
    w[2] = f0r.to_bits();
    for c in 0..3 {
        w[3 + c] = tint[c].max(0.0).to_bits();
    }
    w[6] = fresnel_dielectric_fss(eta).to_bits();
    w
}
