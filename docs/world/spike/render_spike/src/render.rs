//! Unidirectional path tracer: NEE + MIS (power heuristic) over triangle lights, a sun
//! cone and a constant environment; GGX (VNDF sampling) + Lambert; Russian roulette.
use crate::rng::Rng;
use crate::scene::{Accel, Mat, Scene};
use crate::v3::{onb, v3, V3};
use rayon::prelude::*;
use std::f32::consts::PI;

pub struct Image {
    pub w: u32,
    pub h: u32,
    pub color: Vec<V3>,
    /// Per-pixel second moment of luminance (SVGF variance guide).
    pub lum2: Vec<f32>,
    pub albedo: Vec<V3>,
    pub normal: Vec<V3>,
    pub depth: Vec<f32>,
    pub obj: Vec<u32>,
    pub rays: u64,
}

pub struct Settings {
    pub w: u32,
    pub h: u32,
    pub spp: u32,
    pub seed: u32,
    pub max_depth: u32,
}

#[inline(always)]
fn ggx_d(a2: f32, c: f32) -> f32 {
    let d = c * c * (a2 - 1.0) + 1.0;
    a2 / (PI * d * d)
}
#[inline(always)]
fn ggx_lambda(a2: f32, c: f32) -> f32 {
    let c2 = c * c;
    let t2 = ((1.0 - c2) / c2).max(0.0);
    0.5 * (-1.0 + (1.0 + a2 * t2).sqrt())
}

/// BSDF in local frame (z = shading normal). Returns (f*cos, pdf) for wi.
#[inline(always)]
fn bsdf_eval(m: &Mat, wo: V3, wi: V3) -> (V3, f32) {
    if wi.z <= 0.0 || wo.z <= 0.0 {
        return (V3::ZERO, 0.0);
    }
    match *m {
        Mat::Diffuse { albedo } => (albedo * (wi.z / PI), wi.z / PI),
        Mat::Glossy { tint, roughness } => {
            let a = (roughness * roughness).max(1e-3);
            let a2 = a * a;
            let h = (wo + wi).norm();
            let d = ggx_d(a2, h.z);
            let lo = ggx_lambda(a2, wo.z);
            let li = ggx_lambda(a2, wi.z);
            let g2 = 1.0 / (1.0 + lo + li);
            let g1o = 1.0 / (1.0 + lo);
            let f = tint * (d * g2 / (4.0 * wo.z)); // f*cos_i
            (f, g1o * d / (4.0 * wo.z))
        }
        Mat::Emit { .. } => (V3::ZERO, 0.0),
    }
}

/// Sample wi. Returns (wi, weight = f*cos/pdf, pdf).
#[inline(always)]
fn bsdf_sample(m: &Mat, wo: V3, u1: f32, u2: f32) -> Option<(V3, V3, f32)> {
    match *m {
        Mat::Diffuse { albedo } => {
            let r = u1.sqrt();
            let phi = 2.0 * PI * u2;
            let wi = v3(r * phi.cos(), r * phi.sin(), (1.0 - u1).max(0.0).sqrt());
            if wi.z <= 0.0 {
                return None;
            }
            Some((wi, albedo, wi.z / PI))
        }
        Mat::Glossy { tint, roughness } => {
            let a = (roughness * roughness).max(1e-3);
            let a2 = a * a;
            // Heitz 2018 VNDF sampling
            let vh = v3(a * wo.x, a * wo.y, wo.z).norm();
            let lensq = vh.x * vh.x + vh.y * vh.y;
            let t1v = if lensq > 0.0 { v3(-vh.y, vh.x, 0.0) / lensq.sqrt() } else { v3(1.0, 0.0, 0.0) };
            let t2v = vh.cross(t1v);
            let r = u1.sqrt();
            let phi = 2.0 * PI * u2;
            let t1 = r * phi.cos();
            let mut t2 = r * phi.sin();
            let s = 0.5 * (1.0 + vh.z);
            t2 = (1.0 - s) * (1.0 - t1 * t1).max(0.0).sqrt() + s * t2;
            let nh = t1v * t1 + t2v * t2 + vh * (1.0 - t1 * t1 - t2 * t2).max(0.0).sqrt();
            let h = v3(a * nh.x, a * nh.y, nh.z.max(1e-6)).norm();
            let wi = h * (2.0 * wo.dot(h)) - wo;
            if wi.z <= 0.0 {
                return None;
            }
            let lo = ggx_lambda(a2, wo.z);
            let li = ggx_lambda(a2, wi.z);
            let w = tint * ((1.0 + lo) / (1.0 + lo + li)); // F * G2 / G1(o)
            let pdf = ggx_d(a2, h.z) / ((1.0 + lo) * 4.0 * wo.z);
            Some((wi, w, pdf))
        }
        Mat::Emit { .. } => None,
    }
}

#[inline(always)]
fn power_heuristic(a: f32, b: f32) -> f32 {
    let (a2, b2) = (a * a, b * b);
    if a2 + b2 == 0.0 {
        0.0
    } else {
        a2 / (a2 + b2)
    }
}

struct LightCats {
    p_tri: f32,
    p_sun: f32,
    p_env: f32,
    sun_cos: f32,   // cos of half angle
    sun_omega: f32, // solid angle
    sun_l: V3,      // radiance inside cone
}

fn light_cats(s: &Scene, a: &Accel) -> LightCats {
    let has_tri = !a.lights.is_empty();
    let has_sun = s.sun.is_some();
    let has_env = s.env.max_c() > 0.0;
    let p = 1.0f32; // every category gets its own shadow ray
    let (mut sc, mut so, mut sl) = (1.0, 0.0, V3::ZERO);
    if let Some(sun) = s.sun {
        sc = (0.5 * sun.angle).cos();
        so = 2.0 * PI * (1.0 - sc);
        // Average cosine over a small cone ~1: radiance = E / Omega (Cycles uses the same).
        sl = sun.irradiance / so;
    }
    LightCats {
        p_tri: if has_tri { p } else { 0.0 },
        p_sun: if has_sun { p } else { 0.0 },
        p_env: if has_env { p } else { 0.0 },
        sun_cos: sc,
        sun_omega: so,
        sun_l: sl,
    }
}

/// Radiance along one camera ray. Returns (L, first-hit AOVs, rays traced).
#[allow(clippy::too_many_arguments)]
fn li(s: &Scene, a: &Accel, lc: &LightCats, mut o: V3, mut d: V3, rng: &mut Rng, max_depth: u32, aov: &mut (V3, V3, f32, u32)) -> (V3, u64) {
    let mut l = V3::ZERO;
    let mut beta = V3::ONE;
    let mut rays = 0u64;
    let mut prev_pdf = 0.0f32; // BSDF pdf of the direction that produced `d` (0 => camera)
    let mut prev_n = V3::ZERO;
    for depth in 0..max_depth {
        rays += 1;
        let hit = a.trace(o, d, f32::MAX, false);
        let Some(hit) = hit else {
            // Environment + sun
            let mut w_env = 1.0;
            if depth > 0 && lc.p_env > 0.0 {
                let pl = lc.p_env * prev_n.dot(d).max(0.0) / PI;
                w_env = power_heuristic(prev_pdf, pl);
            }
            l += beta.mul(s.env) * w_env;
            if let Some(sun) = s.sun {
                if d.dot(sun.dir) >= lc.sun_cos {
                    let w = if depth == 0 { 1.0 } else { power_heuristic(prev_pdf, lc.p_sun / lc.sun_omega) };
                    l += beta.mul(lc.sun_l) * w;
                }
            }
            if depth == 0 {
                *aov = (s.env, V3::ZERO, 1e4, u32::MAX);
            }
            break;
        };
        let tr = &a.tris[hit.tri as usize];
        let p = o + d * hit.t;
        let mut n = tr.e1.cross(tr.e2).norm();
        if n.dot(d) > 0.0 {
            n = -n;
        }
        let m = s.mats[tr.mat as usize];
        if depth == 0 {
            let alb = match m {
                Mat::Diffuse { albedo } => albedo,
                Mat::Glossy { tint, .. } => tint,
                Mat::Emit { radiance } => v3(radiance.x.min(1.0), radiance.y.min(1.0), radiance.z.min(1.0)),
            };
            *aov = (alb, n, hit.t, tr.obj);
        }
        if let Mat::Emit { radiance } = m {
            let mut w = 1.0;
            if depth > 0 && tr.light != u32::MAX {
                let lt = &a.lights[tr.light as usize];
                let cos_l = n.dot(-d).abs();
                let pl = lc.p_tri * lt.pdf_sel / lt.area * hit.t * hit.t / cos_l.max(1e-8);
                w = power_heuristic(prev_pdf, pl);
            }
            l += beta.mul(radiance) * w;
            break;
        }
        let (t, b) = onb(n);
        let to_local = |v: V3| v3(v.dot(t), v.dot(b), v.dot(n));
        let wo = to_local(-d);
        let po = p + n * 1e-4;
        // ---- next-event estimation: one sample per light category (tri lights, sun, env) ----
        for cat in 0..3u32 {
            let (u1, u2, u3) = (rng.f(), rng.f(), rng.f());
            let mut nee: Option<(V3, V3, f32, f32)> = None; // (wi_world, Li, pdf_light, dist)
            if cat == 0 && lc.p_tri > 0.0 {
                let k = a.lights.partition_point(|x| x.cdf < u3).min(a.lights.len() - 1);
                let lt = &a.lights[k];
                let ltr = &a.tris[lt.tri as usize];
                let (mut b1, mut b2) = (u1, u2);
                if b1 + b2 > 1.0 {
                    b1 = 1.0 - b1;
                    b2 = 1.0 - b2;
                }
                let q = ltr.v0 + ltr.e1 * b1 + ltr.e2 * b2;
                let dv = q - po;
                let dist2 = dv.dot(dv);
                let dist = dist2.sqrt();
                let wi = dv / dist;
                let ln = ltr.e1.cross(ltr.e2).norm();
                let cos_l = ln.dot(wi).abs();
                if cos_l > 1e-6 {
                    if let Mat::Emit { radiance } = s.mats[ltr.mat as usize] {
                        let pl = lc.p_tri * lt.pdf_sel / lt.area * dist2 / cos_l;
                        nee = Some((wi, radiance, pl, dist * (1.0 - 1e-4)));
                    }
                }
            } else if cat == 1 && lc.p_sun > 0.0 {
                let sun = s.sun.unwrap();
                let ct = 1.0 - u1 * (1.0 - lc.sun_cos);
                let st = (1.0 - ct * ct).max(0.0).sqrt();
                let phi = 2.0 * PI * u2;
                let (st1, st2) = onb(sun.dir);
                let wi = (st1 * (st * phi.cos()) + st2 * (st * phi.sin()) + sun.dir * ct).norm();
                nee = Some((wi, lc.sun_l, lc.p_sun / lc.sun_omega, f32::MAX));
            } else if cat == 2 && lc.p_env > 0.0 {
                let r = u1.sqrt();
                let phi = 2.0 * PI * u2;
                let z = (1.0 - u1).max(0.0).sqrt();
                let wi = t * (r * phi.cos()) + b * (r * phi.sin()) + n * z;
                if z > 0.0 {
                    nee = Some((wi, s.env, lc.p_env * z / PI, f32::MAX));
                }
            }
            if let Some((wi, le, pl, dist)) = nee {
                let (fc, pb) = bsdf_eval(&m, wo, to_local(wi));
                if fc.max_c() > 0.0 && pl > 0.0 {
                    rays += 1;
                    if a.trace(po, wi, dist, true).is_none() {
                        l += beta.mul(fc).mul(le) * (power_heuristic(pl, pb) / pl);
                    }
                }
            }
        }
        // ---- BSDF sampling ----
        let (u1, u2) = (rng.f(), rng.f());
        let Some((wi_l, w, pdf)) = bsdf_sample(&m, wo, u1, u2) else { break };
        beta = beta.mul(w);
        let wi = t * wi_l.x + b * wi_l.y + n * wi_l.z;
        prev_pdf = pdf;
        prev_n = n;
        o = po;
        d = wi;
        if depth >= 3 {
            let q = beta.max_c().min(0.95);
            if rng.f() >= q {
                break;
            }
            beta = beta / q;
        }
    }
    (l, rays)
}

pub fn render(s: &Scene, a: &Accel, st: &Settings) -> Image {
    let lc = light_cats(s, a);
    let (w, h) = (st.w, st.h);
    let pl = s.camera.plane(w, h);
    let rows: Vec<_> = (0..h)
        .into_par_iter()
        .map(|y| {
            let mut row = Vec::with_capacity(w as usize);
            let mut rays = 0u64;
            for x in 0..w {
                let pix = y * w + x;
                let mut c = V3::ZERO;
                let mut m2 = 0.0f32;
                let mut aov = (V3::ZERO, V3::ZERO, 0.0, 0);
                let mut aov_acc = (V3::ZERO, V3::ZERO, 0.0f32);
                for sidx in 0..st.spp {
                    let mut rng = Rng::new(pix, sidx, st.seed);
                    let (jx, jy) = (rng.f(), rng.f());
                    let d = s.camera.ray_dir(x as f32 + jx, y as f32 + jy, w, h, pl);
                    let (l, r) = li(s, a, &lc, s.camera.pos, d, &mut rng, st.max_depth, &mut aov);
                    rays += r;
                    let l = if l.x.is_finite() && l.y.is_finite() && l.z.is_finite() { l } else { V3::ZERO };
                    c += l;
                    m2 += l.lum() * l.lum();
                    aov_acc.0 += aov.0;
                    aov_acc.1 += aov.1;
                    aov_acc.2 += aov.2;
                }
                let inv = 1.0 / st.spp as f32;
                let nn = aov_acc.1 * inv;
                let nl = nn.len();
                row.push((c * inv, m2 * inv, aov_acc.0 * inv, if nl > 0.0 { nn / nl } else { nn }, aov_acc.2 * inv, aov.3));
            }
            (row, rays)
        })
        .collect();
    let mut img = Image { w, h, color: vec![], lum2: vec![], albedo: vec![], normal: vec![], depth: vec![], obj: vec![], rays: 0 };
    for (row, r) in rows {
        img.rays += r;
        for p in row {
            img.color.push(p.0);
            img.lum2.push(p.1);
            img.albedo.push(p.2);
            img.normal.push(p.3);
            img.depth.push(p.4);
            img.obj.push(p.5);
        }
    }
    img
}
