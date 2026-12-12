// forma-render path tracer, WGSL compute. A line-for-line port of src/integrator/path.rs,
// src/shading/{bsdf,lights}.rs and src/scene/camera.rs with the same buffers, RNG and
// random-draw order, so CPU and GPU images agree to float rounding on the same seed.
// trace_closest / trace_any come from bvh_sw.wgsl (software BVH, any adapter) or bvh_rq.wgsl
// (hardware ray query), appended after this file.

struct Node { bmin: vec3f, left_first: u32, bmax: vec3f, count: u32 }
struct Tri { v0: vec3f, mat: u32, e1: vec3f, obj: u32, e2: vec3f, light: u32, n0: u32, n1: u32, n2: u32, flags: u32 }
struct Cam { o: vec3f, near: f32, x: vec3f, far: f32, y: vec3f, ppx: f32, z: vec3f, ppy: f32, cx: f32, cy: f32, ortho: u32, pad: u32 }
struct Params {
    w: u32, h: u32, sample_index: u32, seed: u32,
    max_depth: u32, n_ltris: u32, n_lights: u32, lights_per_vertex: u32,
    mat_off: u32, light_off: u32, ltri_off: u32, first_sample: u32,
    cam: Cam,
    env: vec3f, p_env: f32,
    p_sel: f32, p_tri: f32, n_tris: u32, pad1: u32,
    filter_off: u32, filter_n: u32, max_diffuse: u32, max_glossy: u32,
    clamp_direct: f32, clamp_indirect: f32, filter_glossy: f32, pad2: u32,
    tex_flags: u32, tex_mat_tab: u32, tex_img_tab: u32, tex_lod_bias: f32,
    env_hdr: u32, env_cdf: u32, env_w: u32, env_h: u32,
    env_r0: vec3f, env_s0: f32,
    env_r1: vec3f, env_s1: f32,
    env_r2: vec3f, env_s2: f32,
    ggx_tab: u32, _pad3a: u32, _pad3b: u32, _pad3c: u32,
}
struct Hit { t: f32, tri: u32, u: f32, v: f32 }
struct Mat { base: vec3f, metallic: f32, emission: vec3f, roughness: f32 }
struct LightRec { p: vec3f, p_w: f32, q: vec3f, q_w: f32, r: vec3f, r_w: f32, rad: vec3f, kind: u32 }
struct LightTri { tri: u32, cdf: f32, pdf_sel: f32, area: f32 }

@group(0) @binding(0) var<storage, read> nodes: array<Node>;
@group(0) @binding(1) var<storage, read> tris: array<Tri>;
// Materials (2 vec4 each), analytic lights (4 vec4 each), emissive-triangle CDF (1 vec4 each).
@group(0) @binding(2) var<storage, read> table: array<vec4f>;
// Per pixel: (rgb sum, lum² sum), (albedo sum, depth), (normal sum, id bits), (rays, -, -, -).
@group(0) @binding(3) var<storage, read_write> accum: array<vec4f>;
@group(0) @binding(4) var<uniform> P: Params;

const PI: f32 = 3.14159265358979;
const FMAX: f32 = 3.40282347e38;
const BIG: f32 = FMAX;
const NO_HIT: u32 = 0xffffffffu;
const SMOOTH_BIT: u32 = 0x80000000u;
const T_MIN: f32 = 1e-4;
const RAY_EPS: f32 = 1e-4;
const IOR: f32 = 1.5;
const MIN_ALPHA: f32 = 1e-3;
const K_SUN: u32 = 0u;
const K_SPHERE: u32 = 1u;
const K_RECT: u32 = 2u;
const K_ELLIPSE: u32 = 3u;

fn mat_at(i: u32) -> Mat {
    let a = table[P.mat_off + 2u * i];
    let b = table[P.mat_off + 2u * i + 1u];
    return Mat(a.xyz, a.w, b.xyz, b.w);
}
fn light_at(i: u32) -> LightRec {
    let k = P.light_off + 4u * i;
    let a = table[k];
    let b = table[k + 1u];
    let c = table[k + 2u];
    let d = table[k + 3u];
    return LightRec(a.xyz, a.w, b.xyz, b.w, c.xyz, c.w, d.xyz, bitcast<u32>(d.w));
}
fn table_f(k: u32) -> f32 {
    let v = table[k >> 2u];
    let c = k & 3u;
    if (c == 0u) { return v.x; }
    if (c == 1u) { return v.y; }
    if (c == 2u) { return v.z; }
    return v.w;
}
// Cycles lookup_table_read over the pixel-filter table (src/scene/hints.rs).
fn filter_read(u: f32) -> f32 {
    let n = P.filter_n;
    let x = clamp(u, 0.0, 1.0) * f32(n - 1u);
    let index = min(u32(x), n - 1u);
    let nindex = min(index + 1u, n - 1u);
    let f = x - f32(index);
    let d0 = table_f(P.filter_off + index);
    if (f == 0.0) { return d0; }
    return (1.0 - f) * d0 + f * table_f(P.filter_off + nindex);
}
fn clamp_light(c: vec3f, limit: f32) -> vec3f {
    let sum = abs(c.x) + abs(c.y) + abs(c.z);
    if (sum > limit) { return c * (limit / sum); }
    return c;
}
fn ltri_at(i: u32) -> LightTri {
    let a = table[P.ltri_off + i];
    return LightTri(bitcast<u32>(a.x), a.y, a.z, a.w);
}

// ---------------------------------------------------------------- rng (src/rng.rs)
fn pcg_hash(v: u32) -> u32 {
    let state = v * 747796405u + 2891336453u;
    let word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (word >> 22u) ^ word;
}
var<private> rng_state: u32;
fn rng_init(pixel: u32, sample: u32, seed: u32) {
    rng_state = pcg_hash(pixel ^ pcg_hash(sample + pcg_hash(seed)));
}
fn rnd_u32() -> u32 {
    rng_state = rng_state * 747796405u + 2891336453u;
    let s = rng_state;
    let word = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
    return (word >> 22u) ^ word;
}
fn rnd() -> f32 {
    return f32(rnd_u32() >> 8u) * (1.0 / 16777216.0);
}

// ---------------------------------------------------------------- math (src/math.rs)
fn nrm(v: vec3f) -> vec3f { return v * (1.0 / sqrt(dot(v, v))); }
fn max_c(v: vec3f) -> f32 { return max(v.x, max(v.y, v.z)); }
fn lum(v: vec3f) -> f32 { return 0.2126 * v.x + 0.7152 * v.y + 0.0722 * v.z; }
fn onb_t(n: vec3f) -> vec3f {
    let s = select(-1.0, 1.0, n.z >= 0.0);
    let a = -1.0 / (s + n.z);
    let b = n.x * n.y * a;
    return vec3f(1.0 + s * n.x * n.x * a, s * b, -s * n.x);
}
fn onb_b(n: vec3f) -> vec3f {
    let s = select(-1.0, 1.0, n.z >= 0.0);
    let a = -1.0 / (s + n.z);
    let b = n.x * n.y * a;
    return vec3f(b, s + n.y * n.y * a, -n.y);
}
fn oct_decode(p: u32) -> vec3f {
    let e = unpack2x16snorm(p);
    let z = 1.0 - abs(e.x) - abs(e.y);
    let t = max(-z, 0.0);
    let sx = select(t, -t, e.x >= 0.0);
    let sy = select(t, -t, e.y >= 0.0);
    return vec3f(e.x + sx, e.y + sy, z);
}
fn finite3(v: vec3f) -> bool { return all(abs(v) <= vec3f(FMAX)); }

// ---------------------------------------------------------------- camera (src/scene/camera.rs)
struct CamRay { o: vec3f, d: vec3f, tmax: f32, depth_k: f32 }
fn camera_ray(px: f32, py: f32) -> CamRay {
    let c = P.cam;
    let x = (px - 0.5 * f32(P.w)) * c.ppx + c.cx;
    let y = (0.5 * f32(P.h) - py) * c.ppy + c.cy;
    if (c.ortho != 0u) {
        let d = -c.z;
        return CamRay(c.o + c.x * x + c.y * y + d * c.near, d, c.far - c.near, 1.0);
    }
    let dc = c.x * x + c.y * y - c.z;
    let l = sqrt(x * x + y * y + 1.0);
    let d = nrm(dc);
    return CamRay(c.o + d * (c.near * l), d, (c.far - c.near) * l, 1.0 / l);
}

// ---------------------------------------------------------------- bsdf (src/shading/bsdf.rs)
fn fresnel_dielectric(cosi: f32, eta: f32) -> f32 {
    let c = abs(cosi);
    let g2 = eta * eta - 1.0 + c * c;
    if (g2 > 0.0) {
        let g = sqrt(g2);
        let a = (g - c) / (g + c);
        let b = (c * (g + c) - 1.0) / (c * (g - c) + 1.0);
        return 0.5 * a * a * (1.0 + b * b);
    }
    return 1.0;
}
// v2 = 1: Principled v2 specular (tex.wgsl `lobes_v2`, src/shading/principled.rs).
struct Lobes {
    kd: vec3f, ks: vec3f, alpha: f32, p_spec: f32,
    v2: u32, wm: vec3f, f0m: vec3f, bm: vec3f, ws: vec3f, f0t: vec3f, eta: f32, f0r: f32,
}
fn lobes_new(m: Mat, cos_o: f32) -> Lobes {
    let f = fresnel_dielectric(cos_o, IOR);
    let diel = 1.0 - m.metallic;
    let kd = m.base * (diel * (1.0 - f));
    let ks = vec3f(diel * f) + m.base * m.metallic;
    let ld = lum(kd);
    let ls = lum(ks);
    let p_spec = select(0.0, ls / (ld + ls), ld + ls > 0.0);
    let z = vec3f(0.0);
    return Lobes(kd, ks, max(m.roughness * m.roughness, MIN_ALPHA), p_spec, 0u, z, z, z, z, z, 1.0, 0.0);
}
fn ggx_d(a2: f32, c: f32) -> f32 { let d = c * c * (a2 - 1.0) + 1.0; return a2 / (PI * d * d); }
fn ggx_lambda(a2: f32, c: f32) -> f32 {
    let c2 = c * c;
    let t2 = max((1.0 - c2) / c2, 0.0);
    return 0.5 * (-1.0 + sqrt(1.0 + a2 * t2));
}
struct Eval { fc: vec3f, pdf: f32 }
fn bsdf_eval(l: Lobes, wo: vec3f, wi: vec3f) -> Eval {
    if (wi.z <= 0.0 || wo.z <= 0.0) { return Eval(vec3f(0.0), 0.0); }
    let a2 = l.alpha * l.alpha;
    let h = nrm(wo + wi);
    let d = ggx_d(a2, h.z);
    let lo = ggx_lambda(a2, wo.z);
    let li = ggx_lambda(a2, wi.z);
    let spec_fc = d / ((1.0 + lo + li) * 4.0 * wo.z);
    let spec_pdf = d / ((1.0 + lo) * 4.0 * wo.z);
    let diff = wi.z / PI;
    var ks = l.ks;
    if (l.v2 != 0u) { ks = spec2_fresnel(l, dot(wo, h)); }
    return Eval(l.kd * diff + ks * spec_fc, (1.0 - l.p_spec) * diff + l.p_spec * spec_pdf);
}
// bsdf.rs `eval_mapped`: normal-mapped point; diffuse on the mapped normal nr, specular on
// the local z (valid-reflection normal), Cycles' bump shadowing term against the smooth ns.
// sampled: 0 light sample, 1 diffuse sampled, 2 specular sampled. ok = false: rejected.
struct EvalM { fc: vec3f, pdf: f32, ok: bool }
fn softening(cos_i: f32, cos_d: f32) -> f32 {
    if (cos_d >= 1.0 || cos_i >= 1.0) { return 1.0; }
    if (cos_i < 1e-6) { return 0.0; }
    let tan2_d = 1.0 / (cos_d * cos_d) - 1.0;
    let a2 = clamp(0.125 * tan2_d, 0.0, 1.0);
    return 1.0 / (1.0 + ggx_lambda(a2, cos_i));
}
fn bsdf_eval_mapped(l: Lobes, wo: vec3f, wi: vec3f, ns: vec3f, nr: vec3f, sampled: u32) -> EvalM {
    let cos_nsi = dot(ns, wi);
    var fc = vec3f(0.0);
    var pdf = 0.0;
    let spec_rejected = sampled != 2u && cos_nsi * ns.z * wi.z < 0.0;
    if (!spec_rejected && wi.z > 0.0 && wo.z > 0.0) {
        let a2 = l.alpha * l.alpha;
        let h = nrm(wo + wi);
        let d = ggx_d(a2, h.z);
        let lo = ggx_lambda(a2, wo.z);
        let li = ggx_lambda(a2, wi.z);
        var ks = l.ks;
        if (l.v2 != 0u) { ks = spec2_fresnel(l, dot(wo, h)); }
        fc += ks * (d / ((1.0 + lo + li) * 4.0 * wo.z));
        pdf += l.p_spec * (d / ((1.0 + lo) * 4.0 * wo.z));
    }
    let c = dot(nr, wi);
    let cos_nsn = dot(ns, nr);
    if (cos_nsi * cos_nsn * c < 0.0) {
        if (sampled == 1u) { return EvalM(vec3f(0.0), 0.0, false); }
    } else if (c > 0.0) {
        let diff = c / PI;
        fc += l.kd * (diff * softening(abs(cos_nsi), abs(cos_nsn)));
        pdf += (1.0 - l.p_spec) * diff;
    }
    return EvalM(fc, pdf, true);
}
struct Smp { wi: vec3f, w: vec3f, pdf: f32, ok: bool }
fn bsdf_sample(l: Lobes, wo: vec3f, u0: f32, u1: f32, u2: f32) -> Smp {
    var wi: vec3f;
    if (u0 < l.p_spec) {
        let a = l.alpha;
        let vh = nrm(vec3f(a * wo.x, a * wo.y, wo.z));
        let lensq = vh.x * vh.x + vh.y * vh.y;
        var t1v = vec3f(1.0, 0.0, 0.0);
        if (lensq > 0.0) { t1v = vec3f(-vh.y, vh.x, 0.0) * (1.0 / sqrt(lensq)); }
        let t2v = cross(vh, t1v);
        let r = sqrt(u1);
        let phi = 2.0 * PI * u2;
        let t1 = r * cos(phi);
        var t2 = r * sin(phi);
        let s = 0.5 * (1.0 + vh.z);
        t2 = (1.0 - s) * sqrt(max(1.0 - t1 * t1, 0.0)) + s * t2;
        let nh = t1v * t1 + t2v * t2 + vh * sqrt(max(1.0 - t1 * t1 - t2 * t2, 0.0));
        let h = nrm(vec3f(a * nh.x, a * nh.y, max(nh.z, 1e-6)));
        wi = h * (2.0 * dot(wo, h)) - wo;
    } else {
        let r = sqrt(u1);
        let phi = 2.0 * PI * u2;
        wi = vec3f(r * cos(phi), r * sin(phi), sqrt(max(1.0 - u1, 0.0)));
    }
    if (wi.z <= 0.0) { return Smp(wi, vec3f(0.0), 0.0, false); }
    let ev = bsdf_eval(l, wo, wi);
    if (ev.pdf <= 0.0) { return Smp(wi, vec3f(0.0), 0.0, false); }
    return Smp(wi, ev.fc * (1.0 / ev.pdf), ev.pdf, true);
}
// bsdf.rs `sample_mapped`.
fn bsdf_sample_mapped(l: Lobes, wo: vec3f, u0: f32, u1: f32, u2: f32, ns: vec3f, nr: vec3f) -> Smp {
    let spec = u0 < l.p_spec;
    var wi: vec3f;
    var which = 1u;
    if (spec) {
        let sm = bsdf_sample(l, wo, u0, u1, u2);
        wi = sm.wi;
        which = 2u;
        if (wi.z <= 0.0) { return Smp(wi, vec3f(0.0), 0.0, false); }
    } else {
        let t = onb_t(nr);
        let b = onb_b(nr);
        let r = sqrt(u1);
        let phi = 2.0 * PI * u2;
        wi = t * (r * cos(phi)) + b * (r * sin(phi)) + nr * sqrt(max(1.0 - u1, 0.0));
    }
    let ev = bsdf_eval_mapped(l, wo, wi, ns, nr, which);
    if (!ev.ok || ev.pdf <= 0.0 || max_c(ev.fc) <= 0.0) { return Smp(wi, vec3f(0.0), 0.0, false); }
    return Smp(wi, ev.fc * (1.0 / ev.pdf), ev.pdf, true);
}

// ---------------------------------------------------------------- lights (src/shading/lights.rs)
struct LSample { wi: vec3f, le: vec3f, pdf: f32, dist: f32, delta: bool, ok: bool }
fn no_sample() -> LSample { return LSample(vec3f(0.0), vec3f(0.0), 0.0, 0.0, false, false); }
fn sin_sqr_to_one_minus_cos(s_sq: f32) -> f32 {
    if (s_sq > 0.0004) { return 1.0 - sqrt(max(1.0 - s_sq, 0.0)); }
    return 0.5 * s_sq;
}
fn smoothstep01(f: f32) -> f32 {
    if (f <= 0.0) { return 0.0; }
    if (f >= 1.0) { return 1.0; }
    return f * f * (3.0 - 2.0 * f);
}
fn spot_att(l: LightRec, cos_a: f32) -> f32 {
    if (l.q_w < -1.0) { return 1.0; }
    return smoothstep01((cos_a - l.q_w) * l.r.x);
}
fn concentric_disk(u1: f32, u2: f32) -> vec2f {
    let a = 2.0 * u1 - 1.0;
    let b = 2.0 * u2 - 1.0;
    if (a == 0.0 && b == 0.0) { return vec2f(0.0); }
    var r: f32;
    var phi: f32;
    if (abs(a) > abs(b)) { r = a; phi = 0.25 * PI * (b / a); } else { r = b; phi = 0.5 * PI - 0.25 * PI * (a / b); }
    return vec2f(r * cos(phi), r * sin(phi));
}
struct Cone { d: vec3f, ct: f32 }
fn sample_cone(axis: vec3f, omc: f32, u1: f32, u2: f32) -> Cone {
    let s = u1 * omc;
    let ct = 1.0 - s;
    let st = sqrt(max(s * (2.0 - s), 0.0));
    let phi = 2.0 * PI * u2;
    let t = onb_t(axis);
    let b = onb_b(axis);
    return Cone(nrm(t * (st * cos(phi)) + b * (st * sin(phi)) + axis * ct), ct);
}
fn light_sample(l: LightRec, po: vec3f, u1: f32, u2: f32) -> LSample {
    if (l.kind == K_SUN) {
        if (l.q_w <= 0.0) { return LSample(l.p, l.rad, 1.0, FMAX, true, true); }
        let c = sample_cone(l.p, l.p_w, u1, u2);
        return LSample(c.d, l.rad, 1.0 / l.q_w, FMAX, false, true);
    }
    if (l.kind == K_SPHERE) {
        let to_c = l.p - po;
        let d2 = dot(to_c, to_c);
        let r = l.p_w;
        let r2 = r * r;
        if (d2 <= r2 || d2 <= 0.0) { return no_sample(); }
        let d = sqrt(d2);
        let w = to_c / d;
        if (r <= 0.0) {
            let att = spot_att(l, -dot(w, l.q));
            if (att <= 0.0) { return no_sample(); }
            return LSample(w, l.rad * (att / d2), 1.0, d * (1.0 - 1e-4), true, true);
        }
        let omc = sin_sqr_to_one_minus_cos(r2 / d2);
        let c = sample_cone(w, omc, u1, u2);
        let att = spot_att(l, -dot(c.d, l.q));
        if (att <= 0.0) { return no_sample(); }
        let t = d * c.ct - sqrt(max(r2 - d2 + d2 * c.ct * c.ct, 0.0));
        return LSample(c.d, l.rad * att, 1.0 / (2.0 * PI * omc), t * (1.0 - 1e-4), false, true);
    }
    var ab = vec2f(u1 - 0.5, u2 - 0.5);
    if (l.kind == K_ELLIPSE) { ab = 0.5 * concentric_disk(u1, u2); }
    let q = l.p + l.q * (ab.x * l.p_w) + l.r * (ab.y * l.q_w);
    let n = cross(l.q, l.r);
    let dv = q - po;
    let dist2 = dot(dv, dv);
    let dist = sqrt(dist2);
    let wi = dv / dist;
    let cos_l = -dot(wi, n);
    if (cos_l <= 1e-6) { return no_sample(); }
    return LSample(wi, l.rad, dist2 / (l.r_w * cos_l), dist * (1.0 - 1e-4), false, true);
}
struct LHit { t: f32, rad: vec3f, pdf: f32, ok: bool }
fn light_intersect(l: LightRec, o: vec3f, d: vec3f, tmax: f32) -> LHit {
    let none = LHit(0.0, vec3f(0.0), 0.0, false);
    if (l.kind == K_SPHERE) {
        let r = l.p_w;
        if (r <= 0.0) { return none; }
        let oc = o - l.p;
        let b = dot(oc, d);
        let c = dot(oc, oc) - r * r;
        if (c <= 0.0) { return none; }
        let disc = b * b - c;
        if (disc < 0.0) { return none; }
        let t = -b - sqrt(disc);
        if (t <= 1e-4 || t >= tmax) { return none; }
        let d2 = dot(oc, oc);
        let omc = sin_sqr_to_one_minus_cos(r * r / d2);
        let att = spot_att(l, -dot(d, l.q));
        return LHit(t, l.rad * att, 1.0 / (2.0 * PI * omc), true);
    }
    if (l.kind == K_RECT || l.kind == K_ELLIPSE) {
        let n = cross(l.q, l.r);
        let den = dot(d, n);
        if (den >= 0.0) { return none; }
        let t = dot(l.p - o, n) / den;
        if (t <= 1e-4 || t >= tmax) { return none; }
        let h = o + d * t - l.p;
        let a = dot(h, l.q) / (0.5 * l.p_w);
        let b = dot(h, l.r) / (0.5 * l.q_w);
        var inside: bool;
        if (l.kind == K_ELLIPSE) { inside = a * a + b * b <= 1.0; } else { inside = abs(a) <= 1.0 && abs(b) <= 1.0; }
        if (!inside) { return none; }
        return LHit(t, l.rad, t * t / (l.r_w * -den), true);
    }
    return none;
}

// ---------------------------------------------------------------- integrator (src/integrator/path.rs)
fn power_h(a: f32, b: f32) -> f32 {
    let a2 = a * a;
    let b2 = b * b;
    if (a2 + b2 == 0.0) { return 0.0; }
    return a2 / (a2 + b2);
}
fn pick_ltri(u: f32) -> u32 {
    var lo = 0u;
    var hi = P.n_ltris;
    while (lo < hi) {
        let mid = (lo + hi) / 2u;
        if (ltri_at(mid).cdf < u) { lo = mid + 1u; } else { hi = mid; }
    }
    return min(lo, P.n_ltris - 1u);
}
struct Normals { ng: vec3f, ns: vec3f }
fn normals(tr: Tri, d: vec3f, u: f32, v: f32) -> Normals {
    var ng = nrm(cross(tr.e1, tr.e2));
    if (dot(ng, d) > 0.0) { ng = -ng; }
    var ns = ng;
    if ((tr.flags & SMOOTH_BIT) != 0u) {
        let w = 1.0 - u - v;
        var n = nrm(oct_decode(tr.n0) * w + oct_decode(tr.n1) * u + oct_decode(tr.n2) * v);
        if (dot(n, ng) < 0.0) { n = -n; }
        if (dot(n, d) < 0.0 && finite3(n)) { ns = n; }
    }
    return Normals(ng, ns);
}

struct PathOut { l: vec3f, albedo: vec3f, normal: vec3f, rays: u32 }

// Shading-point state shared with the NEE helper (WGSL has no closures).
var<private> sh_l: vec3f;
var<private> sh_rays: u32;
struct Vtx {
    ng: vec3f, ns: vec3f, t: vec3f, b: vec3f, wo: vec3f, po: vec3f, beta: vec3f, last: bool, lim: f32,
    // Normal-mapped: the smooth normal in the local frame (Cycles bump shadowing term).
    bumped: bool, nsl: vec3f, nrl: vec3f,
}
fn to_local(x: Vtx, v: vec3f) -> vec3f { return vec3f(dot(v, x.t), dot(v, x.b), dot(v, x.ns)); }
fn nee(x: Vtx, lb: Lobes, ls: LSample, sel: f32) {
    if (dot(ls.wi, x.ng) <= 0.0) { return; }
    var ev = bsdf_eval(lb, x.wo, to_local(x, ls.wi));
    if (x.bumped) {
        let em = bsdf_eval_mapped(lb, x.wo, to_local(x, ls.wi), x.nsl, x.nrl, 0u);
        ev = Eval(em.fc, em.pdf);
    }
    let pl = ls.pdf * sel;
    if (max_c(ev.fc) > 0.0 && pl > 0.0) {
        sh_rays += 1u;
        let vis = shadow(x.po, ls.wi, ls.dist);
        if (vis > 0.0) {
            var w = 1.0;
            if (!(ls.delta || x.last)) { w = power_h(pl, ev.pdf); }
            sh_l += clamp_light(x.beta * ev.fc * ls.le * (w * vis / pl), x.lim);
        }
    }
}

fn radiance(o_in: vec3f, d_in: vec3f, tmax0: f32) -> PathOut {
    var albedo = vec3f(0.0);
    var normal = vec3f(0.0);
    sh_l = vec3f(0.0);
    sh_rays = 0u;
    var o = o_in;
    var d = d_in;
    var beta = vec3f(1.0);
    var prev_pdf = 0.0;
    var prev_ns = vec3f(0.0);
    var n_diffuse = 0u;
    var n_glossy = 0u;
    var term_next = false;
    var min_pdf = FMAX;
    var cone_w = 0.0;
    var cone_spread = P.cam.ppy;
    if (P.cam.ortho != 0u) { cone_w = P.cam.ppy; cone_spread = 0.0; }
    var n_transparent = 0u;
    for (var depth = 0u; depth < P.max_depth; depth++) {
        var lim_in = P.clamp_direct;
        if (depth >= 2u) { lim_in = P.clamp_indirect; }
        var tmax = BIG;
        if (depth == 0u) { tmax = tmax0; }
        var hit = trace_closest(o, d, tmax);
        sh_rays += 1u;
        // film/2 opacity: stochastic pass-through (no draw for opaque materials).
        if ((P.tex_flags & 2u) != 0u) {
            var t_before = 0.0;
            loop {
                if (hit.tri == NO_HIT) { break; }
                let a = opacity_at(hit.tri, hit.u, hit.v);
                if (a >= 1.0) { break; }
                if (rnd() < a) { break; }
                n_transparent += 1u;
                if (n_transparent > 8u) { hit.tri = NO_HIT; hit.t = BIG; break; }
                let step = hit.t + RAY_EPS;
                t_before += step;
                var left = BIG;
                if (tmax != BIG) { left = tmax - t_before; }
                hit = trace_closest(o + d * t_before, d, left);
                sh_rays += 1u;
            }
            if (hit.tri != NO_HIT) { hit.t += t_before; }
        }
        if (depth > 0u) {
            var lt = hit.t;
            var lrad = vec3f(0.0);
            var lpdf = 0.0;
            var lfound = false;
            for (var k = 0u; k < P.n_lights; k++) {
                let lh = light_intersect(light_at(k), o, d, lt);
                if (lh.ok) { lt = lh.t; lrad = lh.rad; lpdf = lh.pdf; lfound = true; }
            }
            if (lfound) {
                sh_l += clamp_light(beta * lrad * power_h(prev_pdf, P.p_sel * lpdf), lim_in);
                break;
            }
        }
        if (hit.tri == NO_HIT) {
            var w_env = 1.0;
            let hdri = P.env_hdr != TEX_NONE;
            var le = P.env;
            if (hdri) { le = env_eval(d); }
            if (depth > 0u) {
                var pe = max(dot(prev_ns, d), 0.0) / PI;
                if (hdri) { pe = env_pdf(d); }
                w_env = power_h(prev_pdf, P.p_env * pe);
            }
            sh_l += clamp_light(beta * le * w_env, lim_in);
            if (depth > 0u) {
                for (var k = 0u; k < P.n_lights; k++) {
                    let l = light_at(k);
                    if (l.kind == K_SUN && l.q_w > 0.0 && dot(d, l.p) >= 1.0 - l.p_w) {
                        sh_l += clamp_light(beta * l.rad * power_h(prev_pdf, P.p_sel * (1.0 / l.q_w)), lim_in);
                    }
                }
            }
            if (depth == 0u) { albedo = clamp(le, vec3f(0.0), vec3f(1.0)); }
            break;
        }
        let tr = tris[hit.tri];
        let pos = o + d * hit.t;
        var nn = normals(tr, d, hit.u, hit.v);
        cone_w += cone_spread * hit.t;
        var m = mat_at(tr.mat);
        let rec = tex_rec(tr.mat);
        let smooth_ns = nn.ns;
        var bumped = false;
        var raw_ns = nn.ns;
        if (rec != TEX_NONE && (P.tex_flags & 1u) != 0u) {
            let cr = cross(tr.e1, tr.e2);
            var th = tex_hit(hit.tri, hit.u, hit.v, cone_w, abs(dot(nn.ng, d)), sqrt(dot(cr, cr)));
            th.lod_uv += P.tex_lod_bias;
            var raw_n = nrm(cr);
            if ((tr.flags & SMOOTH_BIT) != 0u) {
                let w = 1.0 - hit.u - hit.v;
                raw_n = oct_decode(tr.n0) * w + oct_decode(tr.n1) * hit.u + oct_decode(tr.n2) * hit.v;
            }
            let sh = tex_shade(rec, m, hit.tri, hit.u, hit.v, th, raw_n, dot(cr, d) > 0.0, nn.ng, -d);
            m = sh.m;
            if (sh.has_ns) { nn.ns = sh.ns; raw_ns = sh.nr; bumped = true; }
        }
        if (max_c(m.emission) > 0.0) {
            var w = 1.0;
            if (depth > 0u && tr.light != NO_HIT) {
                let le = ltri_at(tr.light);
                let cos_l = abs(dot(nn.ng, -d));
                let pl = P.p_tri * le.pdf_sel / le.area * hit.t * hit.t / max(cos_l, 1e-8);
                w = power_h(prev_pdf, pl);
            }
            sh_l += clamp_light(beta * m.emission * w, lim_in);
        }
        if (term_next) { break; }
        var x: Vtx;
        x.ng = nn.ng;
        x.ns = nn.ns;
        x.t = onb_t(nn.ns);
        x.b = onb_b(nn.ns);
        x.wo = to_local(x, -d);
        x.bumped = bumped;
        x.nsl = to_local(x, smooth_ns);
        x.nrl = to_local(x, raw_ns);
        var lb: Lobes;
        if (rec != TEX_NONE && texd[rec + REC_V2] != 0u) {
            lb = lobes_v2(m, rec, x.wo.z);
        } else {
            lb = lobes_new(m, x.wo.z);
        }
        if (P.filter_glossy > 0.0) {
            let blur_pdf = P.filter_glossy * min_pdf;
            if (blur_pdf < 1.0) { lb.alpha = max(lb.alpha, sqrt(1.0 - blur_pdf) * 0.5); }
        }
        x.lim = P.clamp_direct;
        if (depth >= 1u) { x.lim = P.clamp_indirect; }
        if (depth == 0u) {
            albedo = clamp(clamp(lb.kd + lb.ks, vec3f(0.0), vec3f(1.0)) + m.emission, vec3f(0.0), vec3f(1.0));
            normal = nn.ns;
        }
        if (lum(lb.kd) + lum(lb.ks) <= 0.0) { break; }
        x.po = pos + nn.ng * RAY_EPS;
        x.beta = beta;
        x.last = depth + 1u == P.max_depth;
        // Emissive triangles.
        let u1 = rnd();
        let u2 = rnd();
        let u3 = rnd();
        if (P.n_ltris > 0u) {
            let lt = ltri_at(pick_ltri(u3));
            let ltr = tris[lt.tri];
            var b1 = u1;
            var b2 = u2;
            if (b1 + b2 > 1.0) { b1 = 1.0 - b1; b2 = 1.0 - b2; }
            let q = ltr.v0 + ltr.e1 * b1 + ltr.e2 * b2;
            let dv = q - x.po;
            let dist2 = dot(dv, dv);
            let dist = sqrt(dist2);
            let wi = dv / dist;
            let cos_l = abs(dot(nrm(cross(ltr.e1, ltr.e2)), wi));
            if (cos_l > 1e-6) {
                let ls = LSample(wi, emission_at(lt.tri, b1, b2), lt.pdf_sel / lt.area * dist2 / cos_l, dist * (1.0 - 1e-4), false, true);
                nee(x, lb, ls, P.p_tri);
            }
        }
        // Analytic lights.
        for (var k = 0u; k < P.lights_per_vertex; k++) {
            let a1 = rnd();
            let a2 = rnd();
            let a3 = rnd();
            var idx = k;
            if (P.lights_per_vertex != P.n_lights) { idx = min(u32(a3 * f32(P.n_lights)), P.n_lights - 1u); }
            let ls = light_sample(light_at(idx), x.po, a1, a2);
            if (ls.ok) { nee(x, lb, ls, P.p_sel); }
        }
        // World.
        let e1 = rnd();
        let e2 = rnd();
        let e3 = rnd();
        if (P.p_env > 0.0 && P.env_hdr != TEX_NONE) {
            let es = env_sample(e1, e2);
            if (es.pdf > 0.0) {
                nee(x, lb, LSample(es.d, env_eval(es.d), es.pdf, FMAX, false, true), P.p_env);
            }
        } else if (P.p_env > 0.0) {
            let r = sqrt(e1);
            let phi = 2.0 * PI * e2;
            let z = sqrt(max(1.0 - e1, 0.0));
            if (z > 0.0) {
                let wi = x.t * (r * cos(phi)) + x.b * (r * sin(phi)) + x.ns * z;
                nee(x, lb, LSample(wi, P.env, z / PI, FMAX, false, true), P.p_env);
            }
        }
        if (x.last) { break; }
        let s0 = rnd();
        let s1 = rnd();
        let s2 = rnd();
        var s: Smp;
        if (x.bumped) {
            s = bsdf_sample_mapped(lb, x.wo, s0, s1, s2, x.nsl, x.nrl);
        } else {
            s = bsdf_sample(lb, x.wo, s0, s1, s2);
        }
        if (!s.ok) { break; }
        let wi = x.t * s.wi.x + x.b * s.wi.y + x.ns * s.wi.z;
        if (dot(wi, x.ng) <= 0.0) { break; }
        if (s0 < lb.p_spec) {
            n_glossy += 1u;
            term_next = term_next || n_glossy >= P.max_glossy;
            cone_spread += lb.alpha;
        } else {
            n_diffuse += 1u;
            term_next = term_next || n_diffuse >= P.max_diffuse;
            cone_spread += 1.0;
        }
        min_pdf = min(min_pdf, s.pdf);
        beta *= s.w;
        prev_pdf = s.pdf;
        prev_ns = x.ns;
        o = x.po;
        d = wi;
        if (depth >= 3u) {
            let q = min(max_c(beta), 0.95);
            if (rnd() >= q) { break; }
            beta = beta / q;
        }
        _ = e3;
    }
    return PathOut(sh_l, albedo, normal, sh_rays);
}

@compute @workgroup_size(8, 8, 1)
fn main(@builtin(global_invocation_id) gid: vec3u) {
    if (gid.x >= P.w || gid.y >= P.h) { return; }
    let pix = gid.y * P.w + gid.x;
    let base = 4u * pix;
    var a0 = accum[base];
    var a1 = accum[base + 1u];
    var a2 = accum[base + 2u];
    var a3 = accum[base + 3u];
    if (P.sample_index == P.first_sample) {
        let r = camera_ray(f32(gid.x) + 0.5, f32(gid.y) + 0.5);
        let hit = trace_closest(r.o, r.d, r.tmax);
        if (hit.tri == NO_HIT) {
            a1.w = 0.0;
            a2.w = bitcast<f32>(0u);
        } else {
            a1.w = P.cam.near + hit.t * r.depth_k;
            a2.w = bitcast<f32>(tris[hit.tri].obj);
        }
        a3.x += 1.0;
    }
    rng_init(pix, P.sample_index, P.seed);
    var jx = rnd();
    var jy = rnd();
    if (P.filter_n > 0u) {
        jx = filter_read(jx);
        jy = filter_read(jy);
    }
    let r = camera_ray(f32(gid.x) + jx, f32(gid.y) + jy);
    let po = radiance(r.o, r.d, r.tmax);
    var l = po.l;
    if (!finite3(l)) { l = vec3f(0.0); }
    let ll = lum(l);
    a0 += vec4f(l, ll * ll);
    a1 = vec4f(a1.xyz + po.albedo, a1.w);
    a2 = vec4f(a2.xyz + po.normal, a2.w);
    a3.x += f32(po.rays);
    accum[base] = a0;
    accum[base + 1u] = a1;
    accum[base + 2u] = a2;
    accum[base + 3u] = a3;
}

// Test entry points (not used for rendering): the camera ray through each pixel centre, and
// the RNG stream, so tests can compare them bit for bit with the Rust implementation.
@compute @workgroup_size(8, 8, 1)
fn debug_camera(@builtin(global_invocation_id) gid: vec3u) {
    if (gid.x >= P.w || gid.y >= P.h) { return; }
    let base = 4u * (gid.y * P.w + gid.x);
    let r = camera_ray(f32(gid.x) + 0.5, f32(gid.y) + 0.5);
    accum[base] = vec4f(r.o, r.tmax);
    accum[base + 1u] = vec4f(r.d, r.depth_k);
}
@compute @workgroup_size(8, 8, 1)
fn debug_rng(@builtin(global_invocation_id) gid: vec3u) {
    if (gid.x >= P.w || gid.y >= P.h) { return; }
    let pix = gid.y * P.w + gid.x;
    let base = 4u * pix;
    rng_init(pix, P.sample_index, P.seed);
    let a = rnd_u32();
    let b = rnd_u32();
    let c = rnd();
    accum[base] = vec4f(bitcast<f32>(pcg_hash(pix)), bitcast<f32>(a), bitcast<f32>(b), c);
}
