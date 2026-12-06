// forma-render path tracer, WGSL compute. A line-for-line port of src/integrator/path.rs,
// src/shading/{bsdf,lights}.rs and src/scene/camera.rs with the same buffers, RNG and
// random-draw order, so CPU and GPU images agree to float rounding on the same seed.
// trace_closest / trace_any come from bvh_sw.wgsl (software BVH, any adapter) or bvh_rq.wgsl
// (hardware ray query), appended after this file; hit_tri / light_tri too (the two-level
// kernels tlas_sw.wgsl / tlas_rq.wgsl resolve instances there).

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
}
// `inst`: TLAS slot of the hit instance (two-level kernels), NO_HIT otherwise.
struct Hit { t: f32, tri: u32, u: f32, v: f32, inst: u32 }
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
const T_MIN: f32 = 0.0;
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
// Box culling with a relative slack (src/accel/tlas.rs `cull`): exactly tied surfaces are visited.
fn cull(t: f32) -> f32 { return t * (1.0 + 1e-5); }
fn finite3(v: vec3f) -> bool { return all(abs(v) <= vec3f(FMAX)); }
// Rounding-error bounds and spawned-ray origins (src/accel/trace.rs `gamma`, `hit_point`,
// `offset_by`; PBR 3rd ed. §3.9).
const UNIT_ROUNDOFF: f32 = 5.96046448e-8;
fn gamma(n: f32) -> f32 { return n * UNIT_ROUNDOFF / (1.0 - n * UNIT_ROUNDOFF); }
fn next_up(x: f32) -> f32 {
    let b = bitcast<u32>(x);
    if (b == 0u || b == 0x80000000u) { return bitcast<f32>(1u); }
    return bitcast<f32>(select(b - 1u, b + 1u, x > 0.0));
}
fn next_down(x: f32) -> f32 {
    let b = bitcast<u32>(x);
    if (b == 0u || b == 0x80000000u) { return bitcast<f32>(0x80000001u); }
    return bitcast<f32>(select(b + 1u, b - 1u, x > 0.0));
}
struct HitPoint { p: vec3f, e: vec3f }
// Möller–Trumbore test on a triangle record, the arithmetic of src/accel/trace.rs `tri_hit`:
// (t, u, v), or t = BIG on a miss. The ray-query kernels decide every hardware candidate with
// it, so every backend accepts and rejects hits (self-hits above all) by the same rounding.
fn recip(x: f32) -> f32 {
    let r = 1.0 / x;
    return fma(r, fma(-x, r, 1.0), r);
}
fn mt_hit(tr: Tri, o: vec3f, d: vec3f) -> vec3f {
    let miss = vec3f(BIG, 0.0, 0.0);
    let h = cross(d, tr.e2);
    let det = dot(tr.e1, h);
    if (abs(det) < 1e-12) { return miss; }
    // Vulkan allows 2.5 ulp for division; one Newton step with fused multiply-adds brings
    // 1/det to the correctly rounded value the CPU computes (barycentrics place the hit point).
    let inv = recip(det);
    let s = o - tr.v0;
    let u = dot(s, h) * inv;
    if (u < 0.0 || u > 1.0) { return miss; }
    let q = cross(s, tr.e1);
    let v = dot(d, q) * inv;
    if (v < 0.0 || u + v > 1.0) { return miss; }
    let t = dot(tr.e2, q) * inv;
    if (t > T_MIN) { return vec3f(t, u, v); }
    return miss;
}
// Plane distance below which the Möller–Trumbore test can re-hit the spawning triangle
// (src/accel/trace.rs `mt_bound`).
fn mt_bound(tr: Tri) -> f32 {
    let a1 = abs(tr.e1);
    let a2 = abs(tr.e2);
    let s = a1 + a2;
    let sx = vec3f(s.y * a1.z + s.z * a1.y, s.z * a1.x + s.x * a1.z, s.x * a1.y + s.y * a1.x);
    let area2 = length(cross(tr.e1, tr.e2));
    if (area2 <= 0.0) { return 0.0; }
    return gamma(6.0) * dot(a2, sx) / area2;
}
// Ray point projected onto the record's plane and its plane-distance bound, without the
// intersection-test term (src/accel/trace.rs `plane_point`).
fn plane_point(tr: Tri, o: vec3f, d: vec3f, t: f32) -> HitPoint {
    let pt = o + d * t;
    let n = cross(tr.e1, tr.e2);
    let nn = dot(n, n);
    if (!(nn > 0.0) || nn > FMAX) { return HitPoint(pt, (abs(o) + abs(d * t)) * gamma(2.0)); }
    let w = pt - tr.v0;
    let corr = n * (dot(w, n) / nn);
    let p = pt - corr;
    let a1 = abs(tr.e1);
    let a2 = abs(tr.e2);
    let big_n = vec3f(a1.y * a2.z + a1.z * a2.y, a1.z * a2.x + a1.x * a2.z, a1.x * a2.y + a1.y * a2.x);
    let tilt = gamma(2.0) * length(w) * length(big_n) / sqrt(nn);
    return HitPoint(p, vec3f(tilt) + abs(corr) * gamma(9.0) + abs(p) * gamma(1.0));
}
// 8·|ng|·err: see src/accel/trace.rs `offset_by` for the factor.
fn offset_by(p: vec3f, ng: vec3f, err: vec3f) -> vec3f {
    let d = 8.0 * dot(abs(ng), err);
    let off = ng * d;
    var po = p + off;
    if (off.x > 0.0) { po.x = next_up(po.x); } else if (off.x < 0.0) { po.x = next_down(po.x); }
    if (off.y > 0.0) { po.y = next_up(po.y); } else if (off.y < 0.0) { po.y = next_down(po.y); }
    if (off.z > 0.0) { po.z = next_up(po.z); } else if (off.z < 0.0) { po.z = next_down(po.z); }
    return po;
}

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
struct Lobes { kd: vec3f, ks: vec3f, alpha: f32, p_spec: f32 }
fn lobes_new(m: Mat, cos_o: f32) -> Lobes {
    let f = fresnel_dielectric(cos_o, IOR);
    let diel = 1.0 - m.metallic;
    let kd = m.base * (diel * (1.0 - f));
    let ks = vec3f(diel * f) + m.base * m.metallic;
    let ld = lum(kd);
    let ls = lum(ks);
    let p_spec = select(0.0, ls / (ld + ls), ld + ls > 0.0);
    return Lobes(kd, ks, max(m.roughness * m.roughness, MIN_ALPHA), p_spec);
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
    return Eval(l.kd * diff + l.ks * spec_fc, (1.0 - l.p_spec) * diff + l.p_spec * spec_pdf);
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
struct Vtx { ng: vec3f, ns: vec3f, t: vec3f, b: vec3f, wo: vec3f, po: vec3f, beta: vec3f, last: bool }
fn to_local(x: Vtx, v: vec3f) -> vec3f { return vec3f(dot(v, x.t), dot(v, x.b), dot(v, x.ns)); }
fn nee(x: Vtx, lb: Lobes, ls: LSample, sel: f32) {
    if (dot(ls.wi, x.ng) <= 0.0) { return; }
    let ev = bsdf_eval(lb, x.wo, to_local(x, ls.wi));
    let pl = ls.pdf * sel;
    if (max_c(ev.fc) > 0.0 && pl > 0.0) {
        sh_rays += 1u;
        if (!trace_any(x.po, ls.wi, ls.dist)) {
            var w = 1.0;
            if (!(ls.delta || x.last)) { w = power_h(pl, ev.pdf); }
            sh_l += x.beta * ev.fc * ls.le * (w / pl);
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
    for (var depth = 0u; depth < P.max_depth; depth++) {
        var tmax = BIG;
        if (depth == 0u) { tmax = tmax0; }
        let hit = trace_closest(o, d, tmax);
        sh_rays += 1u;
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
                sh_l += beta * lrad * power_h(prev_pdf, P.p_sel * lpdf);
                break;
            }
        }
        if (hit.tri == NO_HIT) {
            var w_env = 1.0;
            if (depth > 0u) { w_env = power_h(prev_pdf, P.p_env * max(dot(prev_ns, d), 0.0) / PI); }
            sh_l += beta * P.env * w_env;
            if (depth > 0u) {
                for (var k = 0u; k < P.n_lights; k++) {
                    let l = light_at(k);
                    if (l.kind == K_SUN && l.q_w > 0.0 && dot(d, l.p) >= 1.0 - l.p_w) {
                        sh_l += beta * l.rad * power_h(prev_pdf, P.p_sel * (1.0 / l.q_w));
                    }
                }
            }
            if (depth == 0u) { albedo = clamp(P.env, vec3f(0.0), vec3f(1.0)); }
            break;
        }
        let tr = hit_tri(hit);
        let hp = hit_point(hit, tr, o, d);
        let pos = hp.p;
        let nn = normals(tr, d, hit.u, hit.v);
        let m = mat_at(tr.mat);
        if (max_c(m.emission) > 0.0) {
            var w = 1.0;
            if (depth > 0u && tr.light != NO_HIT) {
                let le = ltri_at(tr.light);
                let cos_l = abs(dot(nn.ng, -d));
                let pl = P.p_tri * le.pdf_sel / le.area * hit.t * hit.t / max(cos_l, 1e-8);
                w = power_h(prev_pdf, pl);
            }
            sh_l += beta * m.emission * w;
        }
        var x: Vtx;
        x.ng = nn.ng;
        x.ns = nn.ns;
        x.t = onb_t(nn.ns);
        x.b = onb_b(nn.ns);
        x.wo = to_local(x, -d);
        let lb = lobes_new(m, x.wo.z);
        if (depth == 0u) {
            albedo = clamp(clamp(lb.kd + lb.ks, vec3f(0.0), vec3f(1.0)) + m.emission, vec3f(0.0), vec3f(1.0));
            normal = nn.ns;
        }
        if (lum(lb.kd) + lum(lb.ks) <= 0.0) { break; }
        x.po = offset_by(pos, nn.ng, hp.e);
        x.beta = beta;
        x.last = depth + 1u == P.max_depth;
        // Emissive triangles.
        let u1 = rnd();
        let u2 = rnd();
        let u3 = rnd();
        if (P.n_ltris > 0u) {
            let lt = ltri_at(pick_ltri(u3));
            let ltr = light_tri(lt.tri);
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
                let ls = LSample(wi, mat_at(ltr.mat).emission, lt.pdf_sel / lt.area * dist2 / cos_l, dist * (1.0 - 1e-4), false, true);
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
        if (P.p_env > 0.0) {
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
        let s = bsdf_sample(lb, x.wo, s0, s1, s2);
        if (!s.ok) { break; }
        let wi = x.t * s.wi.x + x.b * s.wi.y + x.ns * s.wi.z;
        if (dot(wi, x.ng) <= 0.0) { break; }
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
            a2.w = bitcast<f32>(hit_tri(hit).obj);
        }
        a3.x += 1.0;
    }
    rng_init(pix, P.sample_index, P.seed);
    let jx = rnd();
    let jy = rnd();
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
