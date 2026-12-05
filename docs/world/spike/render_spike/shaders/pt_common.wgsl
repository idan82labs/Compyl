// Path tracer kernel shared by the software-BVH and hardware ray-query backends.
// Mirrors src/render.rs line for line (same RNG draw order), so CPU and GPU images agree
// within Monte Carlo noise. The traversal functions trace_closest/trace_any come from
// bvh_sw.wgsl or bvh_rq.wgsl, concatenated after this file.

struct Node { bmin: vec3f, left_first: u32, bmax: vec3f, count: u32 }
struct Tri { v0: vec3f, mat: u32, e1: vec3f, obj: u32, e2: vec3f, light: u32 }
struct LightTri { tri: u32, cdf: f32, pdf_sel: f32, area: f32 }
// kind: 0 diffuse, 1 glossy, 2 emit
struct Mat { kind: u32, roughness: f32, pad0: u32, pad1: u32, color: vec4f }
struct Params {
    w: u32, h: u32, sample_index: u32, seed: u32,
    max_depth: u32, n_lights: u32, pad0: u32, pad1: u32,
    cam_pos: vec4f, cam_right: vec4f, cam_up: vec4f, cam_fwd: vec4f,
    plane: vec4f,      // px size, shift x, shift y, -
    env: vec4f,        // rgb, p_env
    sun_dir: vec4f,    // xyz, cos(half angle)
    sun_l: vec4f,      // rgb radiance in cone, omega
    probs: vec4f,      // p_tri, p_sun, p_env, -
}
struct Hit { t: f32, tri: u32 }

@group(0) @binding(0) var<storage, read> nodes: array<Node>;
@group(0) @binding(1) var<storage, read> tris: array<Tri>;
@group(0) @binding(2) var<storage, read> lights: array<LightTri>;
@group(0) @binding(3) var<storage, read> mats: array<Mat>;
@group(0) @binding(4) var<uniform> P: Params;
@group(0) @binding(5) var<storage, read_write> accum: array<vec4f>;

const PI: f32 = 3.14159265358979;
const BIG: f32 = 3.0e38;
const NO_HIT: u32 = 0xffffffffu;

fn pcg_hash(v: u32) -> u32 {
    let state = v * 747796405u + 2891336453u;
    let word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (word >> 22u) ^ word;
}
var<private> rng_state: u32;
fn rng_init(pixel: u32, sample: u32, seed: u32) {
    rng_state = pcg_hash(pixel ^ pcg_hash(sample + pcg_hash(seed)));
}
fn rnd() -> f32 {
    rng_state = rng_state * 747796405u + 2891336453u;
    let s = rng_state;
    let word = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
    return f32(((word >> 22u) ^ word) >> 8u) * (1.0 / 16777216.0);
}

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
fn max_c(v: vec3f) -> f32 { return max(v.x, max(v.y, v.z)); }

fn ggx_d(a2: f32, c: f32) -> f32 { let d = c * c * (a2 - 1.0) + 1.0; return a2 / (PI * d * d); }
fn ggx_lambda(a2: f32, c: f32) -> f32 {
    let c2 = c * c;
    let t2 = max((1.0 - c2) / c2, 0.0);
    return 0.5 * (-1.0 + sqrt(1.0 + a2 * t2));
}
fn power_h(a: f32, b: f32) -> f32 { let a2 = a * a; let b2 = b * b; return select(a2 / (a2 + b2), 0.0, a2 + b2 == 0.0); }

struct Eval { fc: vec3f, pdf: f32 }
fn bsdf_eval(m: Mat, wo: vec3f, wi: vec3f) -> Eval {
    if (wi.z <= 0.0 || wo.z <= 0.0 || m.kind == 2u) { return Eval(vec3f(0.0), 0.0); }
    if (m.kind == 0u) { return Eval(m.color.xyz * (wi.z / PI), wi.z / PI); }
    let a = max(m.roughness * m.roughness, 1e-3);
    let a2 = a * a;
    let h = normalize(wo + wi);
    let d = ggx_d(a2, h.z);
    let lo = ggx_lambda(a2, wo.z);
    let li = ggx_lambda(a2, wi.z);
    let g2 = 1.0 / (1.0 + lo + li);
    return Eval(m.color.xyz * (d * g2 / (4.0 * wo.z)), d / ((1.0 + lo) * 4.0 * wo.z));
}
struct Smp { wi: vec3f, w: vec3f, pdf: f32, ok: bool }
fn bsdf_sample(m: Mat, wo: vec3f, u1: f32, u2: f32) -> Smp {
    if (m.kind == 0u) {
        let r = sqrt(u1);
        let phi = 2.0 * PI * u2;
        let wi = vec3f(r * cos(phi), r * sin(phi), sqrt(max(1.0 - u1, 0.0)));
        return Smp(wi, m.color.xyz, wi.z / PI, wi.z > 0.0);
    }
    if (m.kind == 1u) {
        let a = max(m.roughness * m.roughness, 1e-3);
        let a2 = a * a;
        let vh = normalize(vec3f(a * wo.x, a * wo.y, wo.z));
        let lensq = vh.x * vh.x + vh.y * vh.y;
        let t1v = select(vec3f(1.0, 0.0, 0.0), vec3f(-vh.y, vh.x, 0.0) / sqrt(lensq), lensq > 0.0);
        let t2v = cross(vh, t1v);
        let r = sqrt(u1);
        let phi = 2.0 * PI * u2;
        let t1 = r * cos(phi);
        var t2 = r * sin(phi);
        let s = 0.5 * (1.0 + vh.z);
        t2 = (1.0 - s) * sqrt(max(1.0 - t1 * t1, 0.0)) + s * t2;
        let nh = t1v * t1 + t2v * t2 + vh * sqrt(max(1.0 - t1 * t1 - t2 * t2, 0.0));
        let h = normalize(vec3f(a * nh.x, a * nh.y, max(nh.z, 1e-6)));
        let wi = h * (2.0 * dot(wo, h)) - wo;
        let lo = ggx_lambda(a2, wo.z);
        let li = ggx_lambda(a2, wi.z);
        return Smp(wi, m.color.xyz * ((1.0 + lo) / (1.0 + lo + li)), ggx_d(a2, h.z) / ((1.0 + lo) * 4.0 * wo.z), wi.z > 0.0);
    }
    return Smp(vec3f(0.0), vec3f(0.0), 0.0, false);
}

fn pick_light(u: f32) -> u32 {
    // binary search over the inclusive CDF (same as partition_point on the CPU)
    var lo = 0u;
    var hi = P.n_lights;
    while (lo < hi) {
        let mid = (lo + hi) / 2u;
        if (lights[mid].cdf < u) { lo = mid + 1u; } else { hi = mid; }
    }
    return min(lo, P.n_lights - 1u);
}

fn radiance(o_in: vec3f, d_in: vec3f) -> vec3f {
    var o = o_in;
    var d = d_in;
    var l = vec3f(0.0);
    var beta = vec3f(1.0);
    var prev_pdf = 0.0;
    var prev_n = vec3f(0.0);
    let p_tri = P.probs.x;
    let p_sun = P.probs.y;
    let p_env = P.probs.z;
    for (var depth = 0u; depth < P.max_depth; depth++) {
        let hit = trace_closest(o, d, BIG);
        if (hit.tri == NO_HIT) {
            var w_env = 1.0;
            if (depth > 0u && p_env > 0.0) { w_env = power_h(prev_pdf, p_env * max(dot(prev_n, d), 0.0) / PI); }
            l += beta * P.env.xyz * w_env;
            if (p_sun > 0.0 && dot(d, P.sun_dir.xyz) >= P.sun_dir.w) {
                let w = select(power_h(prev_pdf, p_sun / P.sun_l.w), 1.0, depth == 0u);
                l += beta * P.sun_l.xyz * w;
            }
            break;
        }
        let tr = tris[hit.tri];
        let p = o + d * hit.t;
        var n = normalize(cross(tr.e1, tr.e2));
        if (dot(n, d) > 0.0) { n = -n; }
        let m = mats[tr.mat];
        if (m.kind == 2u) {
            var w = 1.0;
            if (depth > 0u && tr.light != NO_HIT) {
                let lt = lights[tr.light];
                let cos_l = abs(dot(n, -d));
                let pl = p_tri * lt.pdf_sel / lt.area * hit.t * hit.t / max(cos_l, 1e-8);
                w = power_h(prev_pdf, pl);
            }
            l += beta * m.color.xyz * w;
            break;
        }
        let t = onb_t(n);
        let b = onb_b(n);
        let wo = vec3f(dot(-d, t), dot(-d, b), dot(-d, n));
        let po = p + n * 1e-4;
        for (var cat = 0u; cat < 3u; cat++) {
            let u1 = rnd();
            let u2 = rnd();
            let u3 = rnd();
            var have = false;
            var wi = vec3f(0.0);
            var le = vec3f(0.0);
            var pl = 0.0;
            var dist = BIG;
            if (cat == 0u && p_tri > 0.0) {
                let lt = lights[pick_light(u3)];
                let ltr = tris[lt.tri];
                var b1 = u1;
                var b2 = u2;
                if (b1 + b2 > 1.0) { b1 = 1.0 - b1; b2 = 1.0 - b2; }
                let q = ltr.v0 + ltr.e1 * b1 + ltr.e2 * b2;
                let dv = q - po;
                let dist2 = dot(dv, dv);
                let dl = sqrt(dist2);
                wi = dv / dl;
                let cos_l = abs(dot(normalize(cross(ltr.e1, ltr.e2)), wi));
                if (cos_l > 1e-6) {
                    le = mats[ltr.mat].color.xyz;
                    pl = p_tri * lt.pdf_sel / lt.area * dist2 / cos_l;
                    dist = dl * (1.0 - 1e-4);
                    have = true;
                }
            } else if (cat == 1u && p_sun > 0.0) {
                let ct = 1.0 - u1 * (1.0 - P.sun_dir.w);
                let st = sqrt(max(1.0 - ct * ct, 0.0));
                let phi = 2.0 * PI * u2;
                let sd = P.sun_dir.xyz;
                wi = normalize(onb_t(sd) * (st * cos(phi)) + onb_b(sd) * (st * sin(phi)) + sd * ct);
                le = P.sun_l.xyz;
                pl = p_sun / P.sun_l.w;
                have = true;
            } else if (cat == 2u && p_env > 0.0) {
                let r = sqrt(u1);
                let phi = 2.0 * PI * u2;
                let z = sqrt(max(1.0 - u1, 0.0));
                wi = t * (r * cos(phi)) + b * (r * sin(phi)) + n * z;
                le = P.env.xyz;
                pl = p_env * z / PI;
                have = z > 0.0;
            }
            if (have) {
                let ev = bsdf_eval(m, wo, vec3f(dot(wi, t), dot(wi, b), dot(wi, n)));
                if (max_c(ev.fc) > 0.0 && pl > 0.0) {
                    if (!trace_any(po, wi, dist)) {
                        l += beta * ev.fc * le * (power_h(pl, ev.pdf) / pl);
                    }
                }
            }
        }
        let u1 = rnd();
        let u2 = rnd();
        let s = bsdf_sample(m, wo, u1, u2);
        if (!s.ok) { break; }
        beta *= s.w;
        d = t * s.wi.x + b * s.wi.y + n * s.wi.z;
        prev_pdf = s.pdf;
        prev_n = n;
        o = po;
        if (depth >= 3u) {
            let q = min(max_c(beta), 0.95);
            if (rnd() >= q) { break; }
            beta = beta / q;
        }
    }
    return l;
}

@compute @workgroup_size(8, 8, 1)
fn main(@builtin(global_invocation_id) gid: vec3u) {
    if (gid.x >= P.w || gid.y >= P.h) { return; }
    let pix = gid.y * P.w + gid.x;
    rng_init(pix, P.sample_index, P.seed);
    let jx = rnd();
    let jy = rnd();
    let x = (f32(gid.x) + jx - 0.5 * f32(P.w)) * P.plane.x + P.plane.y;
    let y = (0.5 * f32(P.h) - (f32(gid.y) + jy)) * P.plane.x + P.plane.z;
    let d = normalize(P.cam_right.xyz * x + P.cam_up.xyz * y + P.cam_fwd.xyz);
    var c = radiance(P.cam_pos.xyz, d);
    if (!(c.x == c.x && c.y == c.y && c.z == c.z)) { c = vec3f(0.0); }
    accum[pix] += vec4f(c, 1.0);
}
