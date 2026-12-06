//! One light path: unidirectional path tracing with next-event estimation (one shadow ray per
//! light category: emissive triangles, each analytic light, world), MIS with the power
//! heuristic and Russian roulette from depth 3. `shaders/pt_common.wgsl` (`radiance`) is a
//! line-for-line port with the same random-draw order.

use std::f32::consts::PI;

use crate::accel::trace::{offset_by, Geo};
use crate::math::{oct_decode, onb, v3, V3};
use crate::rng::Rng;
use crate::scene::camera::camera_ray;
use crate::scene::pack::CamPack;
use crate::scene::pack::{LightRec, LightTri, MatRec, Params, TriRec, NONE, SMOOTH_BIT};
use crate::shading::bsdf::{self, Lobes};
use crate::shading::lights;

/// Former fixed offset of secondary-ray origins (metres); origins now use the rounding-error
/// bound of the hit point ([`offset_by`]).
pub const RAY_EPS: f32 = 1e-4;

/// Read-only scene view used by the CPU integrator.
#[derive(Clone, Copy)]
pub struct SceneView<'a> {
    pub geo: Geo<'a>,
    pub mats: &'a [MatRec],
    pub lights: &'a [LightRec],
    pub ltris: &'a [LightTri],
    pub p: &'a Params,
}

#[inline(always)]
pub fn power_heuristic(a: f32, b: f32) -> f32 {
    let (a2, b2) = (a * a, b * b);
    if a2 + b2 == 0.0 {
        0.0
    } else {
        a2 / (a2 + b2)
    }
}

/// Binary search over the inclusive CDF (same as WGSL `pick_ltri`).
#[inline(always)]
pub fn pick_ltri(ltris: &[LightTri], u: f32) -> usize {
    let (mut lo, mut hi) = (0usize, ltris.len());
    while lo < hi {
        let mid = (lo + hi) / 2;
        if ltris[mid].cdf < u {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    lo.min(ltris.len() - 1)
}

/// Geometric and shading normal at a hit, both facing the incoming ray.
#[inline(always)]
pub fn normals(tr: &TriRec, d: V3, u: f32, v: f32) -> (V3, V3) {
    let mut ng = tr.e1.cross(tr.e2).norm();
    if ng.dot(d) > 0.0 {
        ng = -ng;
    }
    let mut ns = ng;
    if tr.flags & SMOOTH_BIT != 0 {
        let w = 1.0 - u - v;
        let mut n =
            (oct_decode(tr.n[0]) * w + oct_decode(tr.n[1]) * u + oct_decode(tr.n[2]) * v).norm();
        if n.dot(ng) < 0.0 {
            n = -n;
        }
        if n.dot(d) < 0.0 && n.is_finite() {
            ns = n;
        }
    }
    (ng, ns)
}

/// Per-sample output.
#[derive(Clone, Copy, Debug, Default)]
pub struct PathOut {
    pub l: V3,
    pub albedo: V3,
    pub normal: V3,
    pub rays: u32,
}

/// Radiance along a camera ray.
#[inline(always)]
pub fn radiance(s: &SceneView, o_in: V3, d_in: V3, tmax0: f32, rng: &mut Rng) -> PathOut {
    let p = s.p;
    let mut out = PathOut::default();
    let mut o = o_in;
    let mut d = d_in;
    let mut beta = V3::ONE;
    let mut prev_pdf = 0.0f32;
    let mut prev_ns = V3::ZERO;
    for depth in 0..p.max_depth {
        let tmax = if depth == 0 { tmax0 } else { f32::MAX };
        let hit = s.geo.trace(o, d, tmax, false);
        out.rays += 1;
        // Finite analytic lights in front of the geometry hit. Like Blender's default
        // (`visible_camera = False` on light objects) they are invisible to camera rays but
        // seen by every bounce.
        if depth > 0 {
            let mut lt = hit.t;
            let mut lrad = V3::ZERO;
            let mut lpdf = 0.0f32;
            let mut lfound = false;
            for l in s.lights {
                if let Some((t, rad, pdf)) = lights::intersect(l, o, d, lt) {
                    lt = t;
                    lrad = rad;
                    lpdf = pdf;
                    lfound = true;
                }
            }
            if lfound {
                out.l += beta.cmul(lrad) * power_heuristic(prev_pdf, p.p_sel * lpdf);
                break;
            }
        }
        if hit.tri == NONE {
            let mut w_env = 1.0;
            if depth > 0 {
                w_env = power_heuristic(prev_pdf, p.p_env * prev_ns.dot(d).max(0.0) / PI);
            }
            out.l += beta.cmul(p.env) * w_env;
            if depth > 0 {
                for l in s.lights {
                    if let Some((rad, pdf)) = lights::sun_hit(l, d) {
                        out.l += beta.cmul(rad) * power_heuristic(prev_pdf, p.p_sel * pdf);
                    }
                }
            }
            if depth == 0 {
                out.albedo = p.env.clamp01();
            }
            break;
        }
        let tr = &s.geo.hit_tri(&hit);
        let (pos, perr) = s.geo.hit_point(&hit, tr, o, d);
        let (ng, ns) = normals(tr, d, hit.u, hit.v);
        let m = &s.mats[tr.mat as usize];
        if m.emission.max_c() > 0.0 {
            let mut w = 1.0;
            if depth > 0 && tr.light != NONE {
                let le = &s.ltris[tr.light as usize];
                let cos_l = ng.dot(-d).abs();
                let pl = p.p_tri * le.pdf_sel / le.area * hit.t * hit.t / cos_l.max(1e-8);
                w = power_heuristic(prev_pdf, pl);
            }
            out.l += beta.cmul(m.emission) * w;
        }
        let (t, b) = onb(ns);
        let to_local = |v: V3| v3(v.dot(t), v.dot(b), v.dot(ns));
        let wo = to_local(-d);
        let lobes = Lobes::new(m, wo.z);
        if depth == 0 {
            out.albedo = (lobes.albedo() + m.emission).clamp01();
            out.normal = ns;
        }
        if lobes.is_black() {
            break;
        }
        let po = offset_by(pos, ng, perr);
        // At the last vertex no BSDF ray follows, so light samples take the full weight.
        let last = depth + 1 == p.max_depth;
        // ---- next-event estimation ----
        let nee = |out: &mut PathOut, ls: lights::LightSample, sel: f32| {
            if ls.wi.dot(ng) <= 0.0 {
                return;
            }
            let (fc, pb) = bsdf::eval(&lobes, wo, to_local(ls.wi));
            let pl = ls.pdf * sel;
            if fc.max_c() > 0.0 && pl > 0.0 {
                out.rays += 1;
                if !s.geo.occluded(po, ls.wi, ls.dist) {
                    let w = if ls.delta || last {
                        1.0
                    } else {
                        power_heuristic(pl, pb)
                    };
                    out.l += beta.cmul(fc).cmul(ls.le) * (w / pl);
                }
            }
        };
        // Emissive triangles.
        let (u1, u2, u3) = (rng.f(), rng.f(), rng.f());
        if p.n_ltris > 0 {
            let lt = &s.ltris[pick_ltri(s.ltris, u3)];
            let ltr = &s.geo.light_tri(lt.tri);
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
            let cos_l = ltr.e1.cross(ltr.e2).norm().dot(wi).abs();
            if cos_l > 1e-6 {
                let ls = lights::LightSample {
                    wi,
                    le: s.mats[ltr.mat as usize].emission,
                    pdf: lt.pdf_sel / lt.area * dist2 / cos_l,
                    dist: dist * (1.0 - 1e-4),
                    delta: false,
                };
                nee(&mut out, ls, p.p_tri);
            }
        }
        // Analytic lights: each one, or one picked uniformly when there are many.
        for k in 0..p.lights_per_vertex {
            let (u1, u2, u3) = (rng.f(), rng.f(), rng.f());
            let idx = if p.lights_per_vertex == p.n_lights {
                k
            } else {
                ((u3 * p.n_lights as f32) as u32).min(p.n_lights - 1)
            };
            if let Some(ls) = lights::sample(&s.lights[idx as usize], po, u1, u2) {
                nee(&mut out, ls, p.p_sel);
            }
        }
        // World.
        let (u1, u2, _u3) = (rng.f(), rng.f(), rng.f());
        if p.p_env > 0.0 {
            let r = u1.sqrt();
            let phi = 2.0 * PI * u2;
            let z = (1.0 - u1).max(0.0).sqrt();
            if z > 0.0 {
                let wi = t * (r * phi.cos()) + b * (r * phi.sin()) + ns * z;
                let ls = lights::LightSample {
                    wi,
                    le: p.env,
                    pdf: z / PI,
                    dist: f32::MAX,
                    delta: false,
                };
                nee(&mut out, ls, p.p_env);
            }
        }
        if last {
            break;
        }
        // ---- BSDF sampling ----
        let (u0, u1, u2) = (rng.f(), rng.f(), rng.f());
        let Some((wi_l, w, pdf)) = bsdf::sample(&lobes, wo, u0, u1, u2) else {
            break;
        };
        let wi = t * wi_l.x + b * wi_l.y + ns * wi_l.z;
        if wi.dot(ng) <= 0.0 {
            break;
        }
        beta = beta.cmul(w);
        prev_pdf = pdf;
        prev_ns = ns;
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
    out
}

/// Camera-space depth and object id through the pixel centre (0 / 0 for no hit).
#[inline(always)]
pub fn centre_aov(s: &SceneView, cam: &CamPack, x: u32, y: u32) -> (f32, u32) {
    let r = camera_ray(cam, s.p.w, s.p.h, x as f32 + 0.5, y as f32 + 0.5);
    let hit = s.geo.trace(r.o, r.d, r.tmax, false);
    if hit.tri == NONE {
        (0.0, 0)
    } else {
        (cam.near + hit.t * r.depth_k, s.geo.hit_tri(&hit).obj)
    }
}
