//! One light path: unidirectional path tracing with next-event estimation (one shadow ray per
//! light category: emissive triangles, each analytic light, world), MIS with the power
//! heuristic and Russian roulette from depth 3. `shaders/pt_common.wgsl` (`radiance`) is a
//! line-for-line port with the same random-draw order.

use std::f32::consts::PI;

use crate::accel::trace::Geo;
use crate::math::{oct_decode, onb, v3, V3};
use crate::rng::Rng;
use crate::scene::camera::camera_ray;
use crate::scene::hints::clamp_light;
use crate::scene::pack::CamPack;
use crate::scene::pack::{LightRec, LightTri, MatRec, Params, TriRec, NONE, SMOOTH_BIT};
use crate::shading::bsdf::{self, Lobes};
use crate::shading::lights;
use crate::shading::principled;
use crate::shading::texture;

/// Offset of secondary-ray origins along the geometric normal (metres).
pub const RAY_EPS: f32 = 1e-4;

/// Read-only scene view used by the CPU integrator.
#[derive(Clone, Copy)]
pub struct SceneView<'a> {
    pub geo: Geo<'a>,
    pub mats: &'a [MatRec],
    pub lights: &'a [LightRec],
    pub ltris: &'a [LightTri],
    /// Pixel-filter importance table (empty = one-pixel box), `crate::scene::hints`.
    pub filter: &'a [f32],
    /// film/2 texture buffer and per-triangle texture records (`crate::scene::textures`).
    pub tex: &'a [u32],
    pub tex_tri: &'a [u32],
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

/// film/2: the material texture record of material `m`, or `NONE`.
#[inline(always)]
fn tex_rec(s: &SceneView, m: u32) -> u32 {
    if s.p.tex_flags == 0 {
        NONE
    } else {
        s.tex[(s.p.tex_mat_tab + m) as usize]
    }
}

/// film/2: opacity of the surface hit at `(u, v)` of BVH triangle `tri` (1 = opaque).
fn opacity_at(s: &SceneView, tri: u32, u: f32, v: f32) -> f32 {
    let tr = &s.geo.tris[tri as usize];
    let rec = tex_rec(s, tr.mat);
    if rec == NONE {
        return 1.0;
    }
    let r = &s.tex[rec as usize..];
    if r[0] & (1 << crate::scene::textures::slot::OPACITY) == 0 {
        return 1.0;
    }
    let k = 1 + crate::scene::textures::slot::OPACITY * crate::scene::textures::SLOT_WORDS;
    let sl = &r[k..k + crate::scene::textures::SLOT_WORDS];
    let uv = if s.p.tex_flags & 1 != 0 {
        texture::tex_hit(s.tex_tri, tri, u, v, 0.0, 1.0, 0.0).uv
    } else {
        [0.0, 0.0]
    };
    let px = texture::slot_rgba(s.tex, s.p.tex_img_tab, sl, uv, f32::NEG_INFINITY);
    texture::snap_opacity(texture::as_float(sl, px))
}

/// Shadow-ray transmittance: 0/1 for opaque scenes; with film/2 opacity, Cycles'
/// transparent shadows (`∏ (1 − α)` over the surfaces crossed, at most 8).
fn shadow(s: &SceneView, o: V3, d: V3, dist: f32, rays: &mut u32) -> f32 {
    if s.p.tex_flags & 2 == 0 {
        return if s.geo.occluded(o, d, dist) { 0.0 } else { 1.0 };
    }
    let mut tr = 1.0f32;
    let mut o = o;
    let mut left = dist;
    for _ in 0..8 {
        let h = s.geo.trace(o, d, left, false);
        if h.tri == NONE {
            return tr;
        }
        let a = opacity_at(s, h.tri, h.u, h.v);
        tr *= 1.0 - a;
        if tr <= 0.0 {
            return 0.0;
        }
        let step = h.t + RAY_EPS;
        o += d * step;
        left -= step;
        *rays += 1;
        if left <= 0.0 {
            return tr;
        }
    }
    0.0
}

/// film/2 emission of BVH triangle `tri` at barycentrics `(u, v)` (textured or constant).
fn emission_at(s: &SceneView, tri: u32, u: f32, v: f32) -> V3 {
    let tr = &s.geo.tris[tri as usize];
    let m = &s.mats[tr.mat as usize];
    let rec = tex_rec(s, tr.mat);
    if rec == NONE || s.p.tex_flags & 1 == 0 {
        return m.emission;
    }
    let r = &s.tex[rec as usize..];
    if r[0] & (1 << crate::scene::textures::slot::EMIT) == 0 {
        return m.emission;
    }
    let k = 1 + crate::scene::textures::slot::EMIT * crate::scene::textures::SLOT_WORDS;
    let sl = &r[k..k + crate::scene::textures::SLOT_WORDS];
    let uv = texture::tex_hit(s.tex_tri, tri, u, v, 0.0, 1.0, 0.0).uv;
    let px = texture::slot_rgba(s.tex, s.p.tex_img_tab, sl, uv, f32::NEG_INFINITY);
    texture::as_rgb(sl, px).max(V3::ZERO)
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
    // Render hints (neutral values reproduce v1 exactly): per-type bounce counts, the
    // "collect emission at the next surface, then stop" flag, and the path's minimum pdf.
    let (mut n_diffuse, mut n_glossy) = (0u32, 0u32);
    let mut term_next = false;
    let mut min_pdf = f32::MAX;
    // Ray cone (textures): width at the origin and spread angle; Cycles has no equivalent
    // (it reads level 0), the level-of-detail bias in `Params` controls the difference.
    let (mut cone_w, mut cone_spread) = if p.cam.ortho != 0 {
        (p.cam.ppy, 0.0f32)
    } else {
        (0.0f32, p.cam.ppy)
    };
    let mut n_transparent = 0u32;
    for depth in 0..p.max_depth {
        // Clamp of contributions arriving at this vertex from the previous one (Cycles uses
        // the previous vertex's bounce: the camera hit's emission and lights it sees are direct).
        let lim_in = if depth >= 2 {
            p.clamp_indirect
        } else {
            p.clamp_direct
        };
        let tmax = if depth == 0 { tmax0 } else { f32::MAX };
        let mut hit = s.geo.trace(o, d, tmax, false);
        out.rays += 1;
        // film/2 opacity: Cycles' transparent BSDF, taken stochastically (no draw for opaque
        // materials, so constant-material scenes keep their random sequence).
        let o_seg = o;
        let mut t_before = 0.0f32;
        if p.tex_flags & 2 != 0 {
            while hit.tri != NONE {
                let a = opacity_at(s, hit.tri, hit.u, hit.v);
                if a >= 1.0 || rng.f() < a {
                    break;
                }
                n_transparent += 1;
                if n_transparent > 8 {
                    hit.tri = NONE;
                    hit.t = f32::MAX;
                    break;
                }
                let step = hit.t + RAY_EPS;
                t_before += step;
                let left = if tmax == f32::MAX {
                    f32::MAX
                } else {
                    tmax - t_before
                };
                hit = s.geo.trace(o_seg + d * t_before, d, left, false);
                out.rays += 1;
            }
            if hit.tri != NONE {
                hit.t += t_before;
            }
        }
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
                out.l += clamp_light(
                    beta.cmul(lrad) * power_heuristic(prev_pdf, p.p_sel * lpdf),
                    lim_in,
                );
                break;
            }
        }
        if hit.tri == NONE {
            let mut w_env = 1.0;
            let hdri = p.env_hdr != NONE;
            let le = if hdri {
                texture::env_eval(s.tex, p, d)
            } else {
                p.env
            };
            if depth > 0 {
                let pe = if hdri {
                    texture::env_pdf(s.tex, p, d)
                } else {
                    prev_ns.dot(d).max(0.0) / PI
                };
                w_env = power_heuristic(prev_pdf, p.p_env * pe);
            }
            out.l += clamp_light(beta.cmul(le) * w_env, lim_in);
            if depth > 0 {
                for l in s.lights {
                    if let Some((rad, pdf)) = lights::sun_hit(l, d) {
                        out.l += clamp_light(
                            beta.cmul(rad) * power_heuristic(prev_pdf, p.p_sel * pdf),
                            lim_in,
                        );
                    }
                }
            }
            if depth == 0 {
                out.albedo = le.clamp01();
            }
            break;
        }
        let tr = &s.geo.tris[hit.tri as usize];
        let pos = o + d * hit.t;
        let (ng, mut ns) = normals(tr, d, hit.u, hit.v);
        // Normal-mapped: the smooth normal stays for Cycles' bump shadowing term.
        let mut bumped: Option<(V3, V3)> = None;
        cone_w += cone_spread * hit.t;
        let mut mt = s.mats[tr.mat as usize];
        let rec = tex_rec(s, tr.mat);
        if rec != NONE && p.tex_flags & 1 != 0 {
            let cross = tr.e1.cross(tr.e2);
            let mut th = texture::tex_hit(
                s.tex_tri,
                hit.tri,
                hit.u,
                hit.v,
                cone_w,
                ng.dot(d).abs(),
                cross.len(),
            );
            th.lod_uv += p.tex_lod_bias;
            let raw_n = if tr.flags & SMOOTH_BIT != 0 {
                let w = 1.0 - hit.u - hit.v;
                oct_decode(tr.n[0]) * w + oct_decode(tr.n[1]) * hit.u + oct_decode(tr.n[2]) * hit.v
            } else {
                cross.norm()
            };
            let sh = texture::shade(
                s.tex,
                p.tex_img_tab,
                rec,
                &mt,
                s.tex_tri,
                hit.tri,
                (hit.u, hit.v),
                &th,
                raw_n,
                cross.dot(d) > 0.0,
                ng,
                -d,
            );
            mt = sh.mat;
            if let (Some(n), Some(r)) = (sh.ns, sh.nr) {
                bumped = Some((ns, r));
                ns = n;
            }
        }
        let m = &mt;
        if m.emission.max_c() > 0.0 {
            let mut w = 1.0;
            if depth > 0 && tr.light != NONE {
                let le = &s.ltris[tr.light as usize];
                let cos_l = ng.dot(-d).abs();
                let pl = p.p_tri * le.pdf_sel / le.area * hit.t * hit.t / cos_l.max(1e-8);
                w = power_heuristic(prev_pdf, pl);
            }
            out.l += clamp_light(beta.cmul(m.emission) * w, lim_in);
        }
        if term_next {
            break;
        }
        let (t, b) = onb(ns);
        let to_local = |v: V3| v3(v.dot(t), v.dot(b), v.dot(ns));
        let wo = to_local(-d);
        let nsl = bumped.map(|(s, r)| (to_local(s), to_local(r)));
        let mut lobes = if rec != NONE && s.tex[rec as usize + principled::REC_V2] != 0 {
            principled::lobes(m, &s.tex[rec as usize..], s.tex, p.ggx_tab, wo.z)
        } else {
            Lobes::new(m, wo.z)
        };
        if p.filter_glossy > 0.0 {
            let blur_pdf = p.filter_glossy * min_pdf;
            if blur_pdf < 1.0 {
                lobes.alpha = lobes.alpha.max((1.0 - blur_pdf).sqrt() * 0.5);
            }
        }
        // Contributions leaving this vertex (next-event estimation).
        let lim_out = if depth >= 1 {
            p.clamp_indirect
        } else {
            p.clamp_direct
        };
        if depth == 0 {
            out.albedo = (lobes.albedo() + m.emission).clamp01();
            out.normal = ns;
        }
        if lobes.is_black() {
            break;
        }
        let po = pos + ng * RAY_EPS;
        // At the last vertex no BSDF ray follows, so light samples take the full weight.
        let last = depth + 1 == p.max_depth;
        // ---- next-event estimation ----
        let nee = |out: &mut PathOut, ls: lights::LightSample, sel: f32| {
            if ls.wi.dot(ng) <= 0.0 {
                return;
            }
            let (fc, pb) = match nsl {
                Some((sn, rn)) => bsdf::eval_mapped(&lobes, wo, to_local(ls.wi), sn, rn, 0)
                    .unwrap_or((V3::ZERO, 0.0)),
                None => bsdf::eval(&lobes, wo, to_local(ls.wi)),
            };
            let pl = ls.pdf * sel;
            if fc.max_c() > 0.0 && pl > 0.0 {
                out.rays += 1;
                let vis = shadow(s, po, ls.wi, ls.dist, &mut out.rays);
                if vis > 0.0 {
                    let w = if ls.delta || last {
                        1.0
                    } else {
                        power_heuristic(pl, pb)
                    };
                    out.l += clamp_light(beta.cmul(fc).cmul(ls.le) * (w * vis / pl), lim_out);
                }
            }
        };
        // Emissive triangles.
        let (u1, u2, u3) = (rng.f(), rng.f(), rng.f());
        if p.n_ltris > 0 {
            let lt = &s.ltris[pick_ltri(s.ltris, u3)];
            let ltr = &s.geo.tris[lt.tri as usize];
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
                    le: emission_at(s, lt.tri, b1, b2),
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
        if p.p_env > 0.0 && p.env_hdr != NONE {
            let (wi, pdf) = texture::env_sample(s.tex, p, u1, u2);
            if pdf > 0.0 {
                let ls = lights::LightSample {
                    wi,
                    le: texture::env_eval(s.tex, p, wi),
                    pdf,
                    dist: f32::MAX,
                    delta: false,
                };
                nee(&mut out, ls, p.p_env);
            }
        } else if p.p_env > 0.0 {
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
        let smp = match nsl {
            Some((sn, rn)) => bsdf::sample_mapped(&lobes, wo, (u0, u1, u2), sn, rn),
            None => bsdf::sample(&lobes, wo, u0, u1, u2),
        };
        let Some((wi_l, w, pdf)) = smp else {
            break;
        };
        let wi = t * wi_l.x + b * wi_l.y + ns * wi_l.z;
        if wi.dot(ng) <= 0.0 {
            break;
        }
        // Cycles labels the GGX lobe glossy and the Lambert lobe diffuse.
        if u0 < lobes.p_spec {
            n_glossy += 1;
            term_next |= n_glossy >= p.max_glossy;
            cone_spread += lobes.alpha;
        } else {
            n_diffuse += 1;
            term_next |= n_diffuse >= p.max_diffuse;
            cone_spread += 1.0;
        }
        min_pdf = min_pdf.min(pdf);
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
        (
            cam.near + hit.t * r.depth_k,
            s.geo.tris[hit.tri as usize].obj,
        )
    }
}
