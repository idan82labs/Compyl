//! Analytic lights: conversion from Blender units (`film::Light`), next-event sampling and
//! ray intersection for MIS. Conventions follow Cycles 5.3 (`kernel/light/*.h`, Apache-2.0):
//!
//! * **Sun**: uniform cone of half-angle `h = angle/2`; radiance = irradiance / (π sin² h), so a
//!   surface facing the sun receives exactly `irradiance` (sampled uniformly in the cone).
//! * **Point / spot** (radius `r`): a true sphere (Cycles with "soft falloff" off) of surface
//!   radiance `P / (4π · πr²)`; radius 0 is a delta light of intensity `P / 4π`. Spot cone
//!   attenuation is `smoothstep((cos θ − cos(cone/2)) / ((1 − cos(cone/2)) · blend))`.
//! * **Area** (rectangle or ellipse, one-sided, emitting along local −Z): radiance
//!   `P / (π · area)`.
//!
//! Each convention is checked against a Cycles render per light kind (tests/cycles_*.rs).

use std::f32::consts::PI;

use forma_world::film::Light;
use forma_world::math::V3 as D3;

use crate::math::{onb, v3, V3};
use crate::scene::pack::{kind, LightRec};

/// A next-event sample toward a light.
#[derive(Clone, Copy, Debug)]
pub struct LightSample {
    pub wi: V3,
    /// Incident radiance (for delta lights: irradiance-equivalent `I / d²`).
    pub le: V3,
    /// Solid-angle pdf (1 for delta lights).
    pub pdf: f32,
    /// Shadow-ray length.
    pub dist: f32,
    pub delta: bool,
}

/// Cycles `sin_sqr_to_one_minus_cos`.
#[inline(always)]
pub fn sin_sqr_to_one_minus_cos(s_sq: f32) -> f32 {
    if s_sq > 0.0004 {
        1.0 - (1.0 - s_sq).max(0.0).sqrt()
    } else {
        0.5 * s_sq
    }
}

/// Cycles `smoothstepf`.
#[inline(always)]
pub fn smoothstep(f: f32) -> f32 {
    if f <= 0.0 {
        0.0
    } else if f >= 1.0 {
        1.0
    } else {
        f * f * (3.0 - 2.0 * f)
    }
}

/// Spot attenuation for `cos_a` = cosine between the spot axis and the emitted direction.
#[inline(always)]
pub fn spot_att(l: &LightRec, cos_a: f32) -> f32 {
    if l.q_w < -1.0 {
        1.0
    } else {
        smoothstep((cos_a - l.q_w) * l.r.x)
    }
}

/// Shirley–Chiu concentric map of the unit square to the unit disk.
#[inline(always)]
pub fn concentric_disk(u1: f32, u2: f32) -> (f32, f32) {
    let a = 2.0 * u1 - 1.0;
    let b = 2.0 * u2 - 1.0;
    if a == 0.0 && b == 0.0 {
        return (0.0, 0.0);
    }
    let (r, phi) = if a.abs() > b.abs() {
        (a, 0.25 * PI * (b / a))
    } else {
        (b, 0.5 * PI - 0.25 * PI * (a / b))
    };
    (r * phi.cos(), r * phi.sin())
}

/// Direction in a uniform cone around `axis` with `1 − cos(half angle)` = `omc`.
#[inline(always)]
pub fn sample_cone(axis: V3, omc: f32, u1: f32, u2: f32) -> (V3, f32) {
    let s = u1 * omc;
    let ct = 1.0 - s;
    let st = (s * (2.0 - s)).max(0.0).sqrt();
    let phi = 2.0 * PI * u2;
    let (t, b) = onb(axis);
    (
        (t * (st * phi.cos()) + b * (st * phi.sin()) + axis * ct).norm(),
        ct,
    )
}

/// Next-event sample from shading point `po`.
#[inline(always)]
pub fn sample(l: &LightRec, po: V3, u1: f32, u2: f32) -> Option<LightSample> {
    match l.kind {
        kind::SUN => {
            if l.q_w <= 0.0 {
                return Some(LightSample {
                    wi: l.p,
                    le: l.rad,
                    pdf: 1.0,
                    dist: f32::MAX,
                    delta: true,
                });
            }
            let (wi, _) = sample_cone(l.p, l.p_w, u1, u2);
            Some(LightSample {
                wi,
                le: l.rad,
                pdf: 1.0 / l.q_w,
                dist: f32::MAX,
                delta: false,
            })
        }
        kind::SPHERE => {
            let to_c = l.p - po;
            let d2 = to_c.dot(to_c);
            let r = l.p_w;
            let r2 = r * r;
            if d2 <= r2 || d2 <= 0.0 {
                return None;
            }
            let d = d2.sqrt();
            let w = to_c / d;
            if r <= 0.0 {
                let att = spot_att(l, -w.dot(l.q));
                if att <= 0.0 {
                    return None;
                }
                return Some(LightSample {
                    wi: w,
                    le: l.rad * (att / d2),
                    pdf: 1.0,
                    dist: d * (1.0 - 1e-4),
                    delta: true,
                });
            }
            let omc = sin_sqr_to_one_minus_cos(r2 / d2);
            let (wi, ct) = sample_cone(w, omc, u1, u2);
            let att = spot_att(l, -wi.dot(l.q));
            if att <= 0.0 {
                return None;
            }
            let t = d * ct - (r2 - d2 + d2 * ct * ct).max(0.0).sqrt();
            Some(LightSample {
                wi,
                le: l.rad * att,
                pdf: 1.0 / (2.0 * PI * omc),
                dist: t * (1.0 - 1e-4),
                delta: false,
            })
        }
        _ => {
            let (a, b) = if l.kind == kind::ELLIPSE {
                let (x, y) = concentric_disk(u1, u2);
                (0.5 * x, 0.5 * y)
            } else {
                (u1 - 0.5, u2 - 0.5)
            };
            let q = l.p + l.q * (a * l.p_w) + l.r * (b * l.q_w);
            let n = l.q.cross(l.r);
            let dv = q - po;
            let dist2 = dv.dot(dv);
            let dist = dist2.sqrt();
            let wi = dv / dist;
            let cos_l = -wi.dot(n);
            if cos_l <= 1e-6 {
                return None;
            }
            Some(LightSample {
                wi,
                le: l.rad,
                pdf: dist2 / (l.r_w * cos_l),
                dist: dist * (1.0 - 1e-4),
                delta: false,
            })
        }
    }
}

/// Intersect a finite light (sphere or area) with a ray; returns `(t, radiance, pdf)` where
/// pdf is the solid-angle density `sample` would have produced for this direction.
#[inline(always)]
pub fn intersect(l: &LightRec, o: V3, d: V3, tmax: f32) -> Option<(f32, V3, f32)> {
    match l.kind {
        kind::SPHERE => {
            let r = l.p_w;
            if r <= 0.0 {
                return None;
            }
            let oc = o - l.p;
            let b = oc.dot(d);
            let c = oc.dot(oc) - r * r;
            if c <= 0.0 {
                return None; // inside the light: not modelled
            }
            let disc = b * b - c;
            if disc < 0.0 {
                return None;
            }
            let t = -b - disc.sqrt();
            if t <= 1e-4 || t >= tmax {
                return None;
            }
            let d2 = oc.dot(oc);
            let omc = sin_sqr_to_one_minus_cos(r * r / d2);
            let att = spot_att(l, -d.dot(l.q));
            Some((t, l.rad * att, 1.0 / (2.0 * PI * omc)))
        }
        kind::RECT | kind::ELLIPSE => {
            let n = l.q.cross(l.r);
            let den = d.dot(n);
            if den >= 0.0 {
                return None;
            }
            let t = (l.p - o).dot(n) / den;
            if t <= 1e-4 || t >= tmax {
                return None;
            }
            let h = o + d * t - l.p;
            let a = h.dot(l.q) / (0.5 * l.p_w);
            let b = h.dot(l.r) / (0.5 * l.q_w);
            let inside = if l.kind == kind::ELLIPSE {
                a * a + b * b <= 1.0
            } else {
                a.abs() <= 1.0 && b.abs() <= 1.0
            };
            if !inside {
                return None;
            }
            Some((t, l.rad, t * t / (l.r_w * -den)))
        }
        _ => None,
    }
}

/// A direction that escaped the scene: the sun's contribution, if `d` is inside its cone.
#[inline(always)]
pub fn sun_hit(l: &LightRec, d: V3) -> Option<(V3, f32)> {
    if l.kind != kind::SUN || l.q_w <= 0.0 {
        return None;
    }
    if d.dot(l.p) >= 1.0 - l.p_w {
        Some((l.rad, 1.0 / l.q_w))
    } else {
        None
    }
}

fn f3(a: [f32; 3]) -> V3 {
    V3::from_arr(a)
}

/// Convert `film::Light`s (Blender units) to light records. Invalid lights are dropped with
/// a note.
pub fn pack_lights(lights: &[Light], notes: &mut Vec<String>) -> Vec<LightRec> {
    let four_pi = 4.0 * std::f64::consts::PI;
    let mut out = Vec::new();
    for (i, l) in lights.iter().enumerate() {
        let rec = match l {
            Light::Sun {
                direction,
                irradiance,
                angle,
            } => {
                let dir = f3(*direction);
                if dir.len() <= 0.0 || !dir.is_finite() {
                    None
                } else {
                    let half = 0.5 * f64::from(angle.max(0.0));
                    // 1 − cos(half) = 2 sin²(half / 2), well conditioned for tiny suns.
                    let omc = 2.0 * (0.5 * half).sin().powi(2);
                    let omega = 2.0 * std::f64::consts::PI * omc;
                    let e = f3(*irradiance);
                    let delta = omega < 1e-12;
                    // Cycles normalises the disc so a surface facing the sun receives exactly
                    // `irradiance`: L = E / (π sin² half). (E / Ω would be (1 + cos half) / 2
                    // too dark; measured 0.961 at angle 0.8 before this.)
                    let rad = e * (1.0 / (std::f64::consts::PI * half.sin().powi(2))) as f32;
                    Some(LightRec {
                        p: dir.norm(),
                        p_w: omc as f32,
                        q_w: if delta { 0.0 } else { omega as f32 },
                        rad: if delta { e } else { rad },
                        kind: kind::SUN,
                        ..Default::default()
                    })
                }
            }
            Light::Point {
                position,
                power,
                radius,
            } => Some(sphere_rec(
                f3(*position),
                f3(*power),
                *radius,
                None,
                four_pi,
            )),
            Light::Spot {
                pose,
                power,
                radius,
                cone,
                blend,
            } => {
                let axis = V3::from_f64(pose.rotation * D3::new(0.0, 0.0, -1.0)).norm();
                Some(sphere_rec(
                    V3::from_f64(pose.translation),
                    f3(*power),
                    *radius,
                    Some((axis, *cone, *blend)),
                    four_pi,
                ))
            }
            Light::Area {
                pose,
                size,
                ellipse,
                power,
            } => {
                let (su, sv) = (f64::from(size[0]), f64::from(size[1]));
                let mut area = su * sv;
                if *ellipse {
                    area *= 0.25 * std::f64::consts::PI;
                }
                if area <= 0.0 {
                    None
                } else {
                    let u = V3::from_f64(pose.rotation * D3::X).norm();
                    let v = -V3::from_f64(pose.rotation * D3::Y).norm();
                    let rad = f3(*power) * (1.0 / (std::f64::consts::PI * area)) as f32;
                    Some(LightRec {
                        p: V3::from_f64(pose.translation),
                        p_w: su as f32,
                        q: u,
                        q_w: sv as f32,
                        r: v,
                        r_w: area as f32,
                        rad,
                        kind: if *ellipse { kind::ELLIPSE } else { kind::RECT },
                    })
                }
            }
        };
        match rec {
            Some(r) if r.rad.max_c() > 0.0 && r.rad.is_finite() && r.p.is_finite() => out.push(r),
            _ => notes.push(format!(
                "light {i}: zero power or invalid geometry; skipped"
            )),
        }
    }
    out
}

fn sphere_rec(
    pos: V3,
    power: V3,
    radius: f32,
    spot: Option<(V3, f32, f32)>,
    four_pi: f64,
) -> LightRec {
    let r = f64::from(radius.max(0.0));
    let scale = if r > 0.0 {
        1.0 / (four_pi * std::f64::consts::PI * r * r)
    } else {
        1.0 / four_pi
    };
    let (axis, cos_half, smooth) = match spot {
        Some((axis, cone, blend)) => {
            let ch = (0.5 * f64::from(cone)).cos();
            let denom = (1.0 - ch) * f64::from(blend);
            let smooth = if denom > 1e-30 { 1.0 / denom } else { 1e30 };
            (axis, ch as f32, smooth as f32)
        }
        None => (v3(0.0, 0.0, -1.0), -2.0, 0.0),
    };
    LightRec {
        p: pos,
        p_w: r as f32,
        q: axis,
        q_w: cos_half,
        r: v3(smooth, 0.0, 0.0),
        r_w: 0.0,
        rad: power * scale as f32,
        kind: kind::SPHERE,
    }
}
