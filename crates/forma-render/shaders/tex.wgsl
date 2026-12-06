// film/2 textures and HDRI world (materials track): a line-for-line port of
// src/shading/texture.rs and the texture helpers of src/integrator/path.rs over the same
// buffers (layout: src/scene/textures.rs). Appended after pt_common.wgsl.

// Images, mip levels, material texture records, HDRI CDFs.
@group(0) @binding(6) var<storage, read> texd: array<u32>;
// Per-triangle UVs and tangents (TEXTRI_WORDS each), BVH order.
@group(0) @binding(7) var<storage, read> textri: array<u32>;

const TEX_NONE: u32 = 0xffffffffu;
const TEXTRI_WORDS: u32 = 10u;
const SLOT_WORDS: u32 = 12u;
const MAT_WORDS: u32 = 84u;
const REC_NSTRENGTH: u32 = 73u;
const SLOT_BASE: u32 = 0u;
const SLOT_METAL: u32 = 1u;
const SLOT_ROUGH: u32 = 2u;
const SLOT_EMIT: u32 = 3u;
const SLOT_OPACITY: u32 = 4u;
const SLOT_NORMAL: u32 = 5u;

fn tf(k: u32) -> f32 { return bitcast<f32>(texd[k]); }
fn srgb_dec(v: f32) -> f32 {
    if (v <= 0.04045) { return max(v / 12.92, 0.0); }
    return pow((v + 0.055) / 1.055, 2.4);
}
struct Frac { i: i32, f: f32 }
fn tfrac(x: f32) -> Frac {
    let i = i32(x) - select(0, 1, x < 0.0);
    return Frac(i, x - f32(i));
}
fn twrap(x: i32, n: i32, ext: u32) -> i32 {
    if (ext == 0u) {
        let r = x % n;
        return select(r, r + n, r < 0);
    }
    if (ext == 3u) {
        let m = abs(x + select(0, 1, x < 0)) % (2 * n);
        return select(m, 2 * n - m - 1, m >= n);
    }
    return clamp(x, 0, n - 1);
}
fn ttexel(off: u32, is_float: bool, w: i32, x: i32, y: i32) -> vec4f {
    let i = u32(y * w + x);
    if (is_float) {
        let k = off + 4u * i;
        return vec4f(tf(k), tf(k + 1u), tf(k + 2u), tf(k + 3u));
    }
    return unpack4x8unorm(texd[off + i]);
}
fn ttexel_clip(off: u32, is_float: bool, w: i32, h: i32, x: i32, y: i32) -> vec4f {
    if (x < 0 || y < 0 || x >= w || y >= h) { return vec4f(0.0); }
    return ttexel(off, is_float, w, x, y);
}
fn level_lookup(hdr: u32, l: u32, u: f32, v: f32, ext: u32, closest: bool) -> vec4f {
    let is_float = (texd[hdr] & 1u) != 0u;
    let off = texd[hdr + 2u + 4u * l];
    let w = i32(texd[hdr + 3u + 4u * l]);
    let h = i32(texd[hdr + 4u + 4u * l]);
    let x = u * f32(w);
    let y = v * f32(h);
    if (closest) {
        let ix = tfrac(x).i;
        let iy = tfrac(y).i;
        if (ext == 2u && (ix < 0 || ix >= w || iy < 0 || iy >= h)) { return vec4f(0.0); }
        return ttexel(off, is_float, w, twrap(ix, w, ext), twrap(iy, h, ext));
    }
    let fx = tfrac(x - 0.5);
    let fy = tfrac(y - 0.5);
    let ix = fx.i;
    let iy = fy.i;
    let tx = fx.f;
    let ty = fy.f;
    if (ext == 2u) {
        if (ix < -1 || ix >= w || iy < -1 || iy >= h) { return vec4f(0.0); }
        var r = vec4f(0.0);
        r += ttexel_clip(off, is_float, w, h, ix, iy) * ((1.0 - ty) * (1.0 - tx));
        r += ttexel_clip(off, is_float, w, h, ix + 1, iy) * ((1.0 - ty) * tx);
        r += ttexel_clip(off, is_float, w, h, ix, iy + 1) * (ty * (1.0 - tx));
        r += ttexel_clip(off, is_float, w, h, ix + 1, iy + 1) * (ty * tx);
        return r;
    }
    let x0 = twrap(ix, w, ext);
    let x1 = twrap(ix + 1, w, ext);
    let y0 = twrap(iy, h, ext);
    let y1 = twrap(iy + 1, h, ext);
    var r = vec4f(0.0);
    r += ttexel(off, is_float, w, x0, y0) * ((1.0 - ty) * (1.0 - tx));
    r += ttexel(off, is_float, w, x1, y0) * ((1.0 - ty) * tx);
    r += ttexel(off, is_float, w, x0, y1) * (ty * (1.0 - tx));
    r += ttexel(off, is_float, w, x1, y1) * (ty * tx);
    return r;
}
// Linear RGBA of the texture slot at word `s`.
fn slot_rgba(s: u32, uv: vec2f, lod_uv: f32) -> vec4f {
    let img = texd[s];
    if (img == TEX_NONE) { let c = tf(s + 9u); return vec4f(c); }
    let hdr = texd[P.tex_img_tab + img];
    let sx = tf(s + 4u);
    let sy = tf(s + 5u);
    let c = tf(s + 6u);
    let sn = tf(s + 7u);
    let x = uv.x * sx;
    let y = uv.y * sy;
    let u = c * x - sn * y + tf(s + 2u);
    let v = sn * x + c * y + tf(s + 3u);
    let ext = (texd[s + 1u] >> 4u) & 15u;
    let closest = ((texd[s + 1u] >> 8u) & 15u) == 1u;
    let nl = texd[hdr + 1u];
    let w0 = f32(texd[hdr + 3u]);
    let h0 = f32(texd[hdr + 4u]);
    let lod = lod_uv + 0.5 * log2(max(w0 * h0 * abs(sx * sy), 1e-30));
    var px: vec4f;
    if (closest || lod <= 0.0 || nl == 1u) {
        px = level_lookup(hdr, 0u, u, v, ext, closest);
    } else {
        let lc = min(lod, f32(nl - 1u));
        let l0 = u32(lc);
        let t = lc - f32(l0);
        px = level_lookup(hdr, l0, u, v, ext, false) * (1.0 - t);
        if (t > 0.0) { px += level_lookup(hdr, min(l0 + 1u, nl - 1u), u, v, ext, false) * t; }
    }
    if ((texd[hdr] & 2u) != 0u) {
        px = vec4f(srgb_dec(px.x), srgb_dec(px.y), srgb_dec(px.z), px.w);
    }
    return px;
}
fn as_rgb(s: u32, p: vec4f) -> vec3f {
    let m = tf(s + 8u);
    let a = tf(s + 9u);
    if (texd[s] == TEX_NONE) { return vec3f(a); }
    let ch = texd[s + 1u] & 15u;
    var c = p.xyz;
    if (ch == 1u) { c = vec3f(p.x); }
    if (ch == 2u) { c = vec3f(p.y); }
    if (ch == 3u) { c = vec3f(p.z); }
    if (ch == 4u) { c = vec3f(p.w); }
    return c * m + vec3f(a);
}
fn as_float(s: u32, p: vec4f) -> f32 {
    let m = tf(s + 8u);
    let a = tf(s + 9u);
    if (texd[s] == TEX_NONE) { return a; }
    let ch = texd[s + 1u] & 15u;
    var c = 0.2126 * p.x + 0.7152 * p.y + 0.0722 * p.z;
    if (ch == 1u) { c = p.x; }
    if (ch == 2u) { c = p.y; }
    if (ch == 3u) { c = p.z; }
    if (ch == 4u) { c = p.w; }
    return c * m + a;
}
struct TexHit { uv: vec2f, lod_uv: f32 }
fn ttf(k: u32) -> f32 { return bitcast<f32>(textri[k]); }
fn tex_hit(tri: u32, u: f32, v: f32, cone_w: f32, cos_i: f32, area2: f32) -> TexHit {
    let r = tri * TEXTRI_WORDS;
    let w = 1.0 - u - v;
    let uv0 = vec2f(ttf(r), ttf(r + 1u));
    let uv1 = vec2f(ttf(r + 2u), ttf(r + 3u));
    let uv2 = vec2f(ttf(r + 4u), ttf(r + 5u));
    let uv = uv0 * w + uv1 * u + uv2 * v;
    let uva2 = abs((uv1.x - uv0.x) * (uv2.y - uv0.y) - (uv2.x - uv0.x) * (uv1.y - uv0.y));
    var lod = -FMAX;
    if (cone_w > 0.0 && area2 > 0.0 && uva2 > 0.0) {
        lod = log2(cone_w / max(cos_i, 1e-4) * sqrt(uva2 / area2));
    }
    return TexHit(uv, lod);
}
fn ensure_valid_specular_reflection(ng: vec3f, i: vec3f, n: vec3f) -> vec3f {
    let r = n * (2.0 * dot(n, i)) - i;
    let iz = dot(i, ng);
    let threshold = min(0.9 * iz, 0.01);
    if (dot(ng, r) >= threshold) { return n; }
    let xr = n - ng * dot(n, ng);
    let xl = sqrt(dot(xr, xr));
    var x = n;
    if (xl > 1e-12) { x = xr * (1.0 / xl); }
    let ix = dot(i, x);
    let a = ix * ix + iz * iz;
    let b = 2.0 * (a + iz * threshold);
    let c = (threshold + iz) * (threshold + iz);
    let disc = sqrt(max(b * b - 4.0 * a * c, 0.0));
    var nz2 = 0.25 * (b - disc) / a;
    if (ix < 0.0) { nz2 = 0.25 * (b + disc) / a; }
    let nx = sqrt(max(1.0 - nz2, 0.0));
    let nz = sqrt(max(nz2, 0.0));
    return x * nx + ng * nz;
}
fn tex_rec(m: u32) -> u32 {
    if (P.tex_flags == 0u) { return TEX_NONE; }
    return texd[P.tex_mat_tab + m];
}
fn slot_word(rec: u32, k: u32) -> u32 { return rec + 1u + k * SLOT_WORDS; }
// nr: the mapped normal before ensure_valid_specular_reflection (Cycles' diffuse normal).
struct TexShade { m: Mat, ns: vec3f, nr: vec3f, has_ns: bool, opacity: f32 }
fn tex_shade(rec: u32, base: Mat, tri: u32, bu: f32, bv: f32, th: TexHit, n_interp: vec3f,
             backfacing: bool, ng: vec3f, wi: vec3f) -> TexShade {
    let bits = texd[rec];
    var m = base;
    if ((bits & (1u << SLOT_BASE)) != 0u) {
        let s = slot_word(rec, SLOT_BASE);
        m.base = clamp(as_rgb(s, slot_rgba(s, th.uv, th.lod_uv)), vec3f(0.0), vec3f(1.0));
    }
    if ((bits & (1u << SLOT_METAL)) != 0u) {
        let s = slot_word(rec, SLOT_METAL);
        m.metallic = clamp(as_float(s, slot_rgba(s, th.uv, th.lod_uv)), 0.0, 1.0);
    }
    if ((bits & (1u << SLOT_ROUGH)) != 0u) {
        let s = slot_word(rec, SLOT_ROUGH);
        m.roughness = clamp(as_float(s, slot_rgba(s, th.uv, th.lod_uv)), 0.0, 1.0);
    }
    if ((bits & (1u << SLOT_EMIT)) != 0u) {
        let s = slot_word(rec, SLOT_EMIT);
        m.emission = max(as_rgb(s, slot_rgba(s, th.uv, th.lod_uv)), vec3f(0.0));
    }
    var opacity = 1.0;
    if ((bits & (1u << SLOT_OPACITY)) != 0u) {
        let s = slot_word(rec, SLOT_OPACITY);
        opacity = snap_opacity(as_float(s, slot_rgba(s, th.uv, th.lod_uv)));
    }
    var out = TexShade(m, vec3f(0.0), vec3f(0.0), false, opacity);
    let r = tri * TEXTRI_WORDS;
    if ((bits & (1u << SLOT_NORMAL)) != 0u && (textri[r + 9u] & 8u) != 0u) {
        let s = slot_word(rec, SLOT_NORMAL);
        // Level 0, as Cycles (texture.rs `shade`).
        let p = slot_rgba(s, th.uv, -1e30);
        let strength = tf(rec + REC_NSTRENGTH);
        var c = vec3f(2.0 * (p.x - 0.5), 2.0 * (p.y - 0.5), 2.0 * (p.z - 0.5));
        c.x *= strength;
        c.y *= strength;
        c.z = 1.0 + (c.z - 1.0) * clamp(strength, 0.0, 1.0);
        let w = 1.0 - bu - bv;
        let t = oct_decode(textri[r + 6u]) * w + oct_decode(textri[r + 7u]) * bu + oct_decode(textri[r + 8u]) * bv;
        let fl = textri[r + 9u];
        let sign = select(1.0, -1.0, (fl & 1u) != 0u) * w + select(1.0, -1.0, (fl & 2u) != 0u) * bu
            + select(1.0, -1.0, (fl & 4u) != 0u) * bv;
        let b = cross(n_interp, t) * sign;
        let n = t * c.x + b * c.y + n_interp * c.z;
        let l = sqrt(dot(n, n));
        if (l > 0.0 && l <= FMAX) {
            var nn = n * (1.0 / l);
            if (backfacing) { nn = -nn; }
            out.ns = ensure_valid_specular_reflection(ng, wi, nn);
            out.nr = nn;
            out.has_ns = true;
        }
    }
    return out;
}
fn opacity_at(tri: u32, u: f32, v: f32) -> f32 {
    let rec = tex_rec(tris[tri].mat);
    if (rec == TEX_NONE) { return 1.0; }
    if ((texd[rec] & (1u << SLOT_OPACITY)) == 0u) { return 1.0; }
    let s = slot_word(rec, SLOT_OPACITY);
    var uv = vec2f(0.0);
    if ((P.tex_flags & 1u) != 0u) { uv = tex_hit(tri, u, v, 0.0, 1.0, 0.0).uv; }
    return snap_opacity(as_float(s, slot_rgba(s, uv, -FMAX)));
}
// Opacity within 2^-16 of 1 is opaque (see `texture::snap_opacity`).
fn snap_opacity(a: f32) -> f32 {
    if (a >= 1.0 - 1.0 / 65536.0) { return 1.0; }
    return max(a, 0.0);
}
fn emission_at(tri: u32, u: f32, v: f32) -> vec3f {
    let tr = tris[tri];
    let e = mat_at(tr.mat).emission;
    let rec = tex_rec(tr.mat);
    if (rec == TEX_NONE || (P.tex_flags & 1u) == 0u) { return e; }
    if ((texd[rec] & (1u << SLOT_EMIT)) == 0u) { return e; }
    let s = slot_word(rec, SLOT_EMIT);
    let uv = tex_hit(tri, u, v, 0.0, 1.0, 0.0).uv;
    return max(as_rgb(s, slot_rgba(s, uv, -FMAX)), vec3f(0.0));
}
// Shadow-ray transmittance (0/1 without film/2 opacity).
fn shadow(o_in: vec3f, d: vec3f, dist: f32) -> f32 {
    if ((P.tex_flags & 2u) == 0u) { return select(1.0, 0.0, trace_any(o_in, d, dist)); }
    var tr = 1.0;
    var o = o_in;
    var left = dist;
    for (var k = 0u; k < 8u; k++) {
        let h = trace_closest(o, d, left);
        if (h.tri == NO_HIT) { return tr; }
        tr *= 1.0 - opacity_at(h.tri, h.u, h.v);
        if (tr <= 0.0) { return 0.0; }
        let step = h.t + RAY_EPS;
        o = o + d * step;
        left -= step;
        sh_rays += 1u;
        if (left <= 0.0) { return tr; }
    }
    return 0.0;
}

// HDRI.
fn env_local(d: vec3f) -> vec3f { return vec3f(dot(P.env_r0, d), dot(P.env_r1, d), dot(P.env_r2, d)); }
// Portable atan2/acos: the CPU's polynomial (GPU built-ins are approximations).
fn atan2_p(y: f32, x: f32) -> f32 {
    let ax = abs(x);
    let ay = abs(y);
    let mx = max(ax, ay);
    if (mx == 0.0) { return 0.0; }
    let r = min(ax, ay) / mx;
    let t = r * r;
    var p = 0.0024567184;
    p = p * t - 0.014401334;
    p = p * t + 0.03978119;
    p = p * t - 0.07234854;
    p = p * t + 0.10498945;
    p = p * t - 0.14161229;
    p = p * t + 0.19985907;
    p = p * t - 0.33332598;
    p = p * t + 0.9999999;
    var a = p * r;
    if (ay > ax) { a = 0.5 * PI - a; }
    if (x < 0.0) { a = PI - a; }
    if (y < 0.0) { a = -a; }
    return a;
}
fn acos_p(z_in: f32) -> f32 {
    let z = clamp(z_in, -1.0, 1.0);
    return atan2_p(sqrt(max((1.0 - z) * (1.0 + z), 0.0)), z);
}
fn env_uv(l: vec3f) -> vec2f {
    let u = (atan2_p(l.y, l.x) - PI) / (-2.0 * PI);
    let v = (acos_p(l.z) - PI) / (-PI);
    return vec2f(u, v);
}
fn env_eval(d: vec3f) -> vec3f {
    let uv = env_uv(env_local(d));
    var c = level_lookup(P.env_hdr, 0u, uv.x, uv.y, 0u, false).xyz;
    if ((texd[P.env_hdr] & 2u) != 0u) { c = vec3f(srgb_dec(c.x), srgb_dec(c.y), srgb_dec(c.z)); }
    return c * vec3f(P.env_s0, P.env_s1, P.env_s2);
}
fn cdf_find(off: u32, n: u32, u: f32) -> u32 {
    var lo = 0u;
    var hi = n;
    loop {
        if (lo + 1u >= hi) { break; }
        let mid = (lo + hi) / 2u;
        if (tf(off + mid) <= u) { lo = mid; } else { hi = mid; }
    }
    return lo;
}
fn env_pdf(d: vec3f) -> f32 {
    let l = env_local(d);
    let uv = env_uv(l);
    let w = P.env_w;
    let h = P.env_h;
    let x = u32(max(min((uv.x - floor(uv.x)) * f32(w), f32(w) - 1.0), 0.0));
    let y = u32(max(min(uv.y * f32(h), f32(h) - 1.0), 0.0));
    let m = P.env_cdf;
    let pm = tf(m + y + 1u) - tf(m + y);
    let row = m + h + 1u + y * (w + 1u);
    let pc = tf(row + x + 1u) - tf(row + x);
    let st = sqrt(max(1.0 - l.z * l.z, 0.0));
    if (st <= 0.0) { return 0.0; }
    return pm * pc * f32(w * h) / (2.0 * PI * PI * st);
}
struct EnvSample { d: vec3f, pdf: f32 }
fn env_sample(u1: f32, u2: f32) -> EnvSample {
    let w = P.env_w;
    let h = P.env_h;
    let m = P.env_cdf;
    let y = cdf_find(m, h, u1);
    let c0 = tf(m + y);
    let c1 = tf(m + y + 1u);
    var dv = 0.5;
    if (c1 > c0) { dv = (u1 - c0) / (c1 - c0); }
    let row = m + h + 1u + y * (w + 1u);
    let x = cdf_find(row, w, u2);
    let r0 = tf(row + x);
    let r1 = tf(row + x + 1u);
    var du = 0.5;
    if (r1 > r0) { du = (u2 - r0) / (r1 - r0); }
    let u = (f32(x) + du) / f32(w);
    let v = (f32(y) + dv) / f32(h);
    let theta = PI * (1.0 - v);
    let phi = PI - 2.0 * PI * u;
    let st = sin(theta);
    let ct = cos(theta);
    let l = vec3f(st * cos(phi), st * sin(phi), ct);
    let d = P.env_r0 * l.x + P.env_r1 * l.y + P.env_r2 * l.z;
    var pdf = 0.0;
    if (st > 0.0) { pdf = (c1 - c0) * (r1 - r0) * f32(w * h) / (2.0 * PI * PI * st); }
    return EnvSample(d, pdf);
}

// ---------------------------------------------------------------- Principled v2 (src/shading/principled.rs)
const REC_V2: u32 = 74u;
const REC_ETA: u32 = 75u;
const REC_F0: u32 = 76u;
const REC_TINT: u32 = 77u;
const REC_FSS: u32 = 80u;
const E_R: u32 = 32u;
const E_M: u32 = 32u;
const S_R: u32 = 16u;
const S_M: u32 = 16u;
const S_Z: u32 = 16u;
const T_E: u32 = 0u;
const T_EAVG: u32 = 1024u;
const T_S: u32 = 1056u;
fn lut1(off: u32, n: u32, x_in: f32) -> f32 {
    let x = clamp(x_in, 0.0, 1.0) * f32(n - 1u);
    let i = min(u32(x), n - 1u);
    let j = min(i + 1u, n - 1u);
    let f = x - f32(i);
    return tf(off + i) * (1.0 - f) + tf(off + j) * f;
}
fn lut2(off: u32, nx: u32, ny: u32, x_in: f32, y: f32) -> f32 {
    let x = clamp(x_in, 0.0, 1.0) * f32(nx - 1u);
    let i = min(u32(x), nx - 1u);
    let i1 = min(i + 1u, nx - 1u);
    let fx = x - f32(i);
    let a = lut1(off + i * ny, ny, y);
    let b = lut1(off + i1 * ny, ny, y);
    return a * (1.0 - fx) + b * fx;
}
fn lut3(off: u32, nx: u32, ny: u32, nz: u32, x_in: f32, y: f32, z: f32) -> f32 {
    let x = clamp(x_in, 0.0, 1.0) * f32(nx - 1u);
    let i = min(u32(x), nx - 1u);
    let i1 = min(i + 1u, nx - 1u);
    let fx = x - f32(i);
    let a = lut2(off + i * ny * nz, ny, nz, y, z);
    let b = lut2(off + i1 * ny * nz, ny, nz, y, z);
    return a * (1.0 - fx) + b * fx;
}
fn f82_b(f0: vec3f, tint: vec3f) -> vec3f {
    let f = 6.0 / 7.0;
    let f5 = f * f * f * f * f;
    let schlick = f0 * (1.0 - f5) + vec3f(f5);
    return (schlick * (vec3f(1.0) - tint)) * (7.0 / (f5 * f));
}
fn f82(c: f32, f0: vec3f, b: vec3f) -> vec3f {
    let s = clamp(1.0 - c, 0.0, 1.0);
    let s5 = s * s * s * s * s;
    let schlick = f0 * (1.0 - s5) + vec3f(s5);
    return clamp(schlick - b * (c * s5 * s), vec3f(0.0), vec3f(1.0));
}
fn spec_fresnel(c: f32, f0t: vec3f, eta: f32, f0r: f32) -> vec3f {
    let fr = fresnel_dielectric(c, eta);
    var s = 1.0;
    if (f0r < 1.0) { s = clamp((fr - f0r) / (1.0 - f0r), 0.0, 1.0); }
    return f0t * (1.0 - s) + vec3f(s);
}
fn spec2_fresnel(l: Lobes, c: f32) -> vec3f {
    var f = l.wm * f82(c, l.f0m, l.bm);
    if (any(l.ws != vec3f(0.0))) { f = f + l.ws * spec_fresnel(c, l.f0t, l.eta, l.f0r); }
    return f;
}
fn max_c3(v: vec3f) -> f32 { return max(v.x, max(v.y, v.z)); }
fn lobes_v2(m: Mat, rec: u32, cos_o: f32) -> Lobes {
    let g = P.ggx_tab;
    let mu = clamp(cos_o, 0.0, 1.0);
    let r = clamp(m.roughness, 0.0, 1.0);
    let alpha = max(r * r, MIN_ALPHA);
    let y = sqrt(mu);
    let e = max(lut2(g + T_E, E_R, E_M, r, y), 1e-4);
    let eavg = lut1(g + T_EAVG, E_R, r);
    let metal = clamp(m.metallic, 0.0, 1.0);
    let tint = vec3f(tf(rec + REC_TINT), tf(rec + REC_TINT + 1u), tf(rec + REC_TINT + 2u));
    let f0m = min(max(m.base, vec3f(0.0)), vec3f(1.0));
    let tint_m = min(tint, vec3f(1.0));
    var bm = vec3f(0.0);
    if (any(tint_m != vec3f(1.0))) { bm = f82_b(f0m, tint_m); }
    let fss_m = f0m * (20.0 / 21.0) + vec3f(1.0 / 21.0) - bm * (1.0 / 126.0);
    let fms_m = (fss_m * eavg) * (vec3f(1.0) / (vec3f(1.0) - fss_m * (1.0 - eavg)));
    let wm = (vec3f(1.0) + fms_m * (1.0 / e - 1.0)) * metal;
    let eta = tf(rec + REC_ETA);
    let f0r = tf(rec + REC_F0);
    let diel = 1.0 - metal;
    let f0t = min(tint * f0r, vec3f(1.0));
    var ws = vec3f(0.0);
    var kd_scale = 1.0;
    var alb_s = vec3f(0.0);
    if (eta != 1.0) {
        let z = sqrt(abs((eta - 1.0) / (eta + 1.0)));
        let s = lut3(g + T_S, S_R, S_M, S_Z, r, y, z);
        alb_s = f0t * (1.0 - s) + vec3f(s);
    }
    if (eta != 1.0 && diel > 0.0) {
        let fss_real = tf(rec + REC_FSS);
        var s_avg = 1.0;
        if (f0r < 1.0) { s_avg = clamp((fss_real - f0r) / (1.0 - f0r), 0.0, 1.0); }
        let fss_s = f0t * (1.0 - s_avg) + vec3f(s_avg);
        let fms_s = (fss_s * eavg) * (vec3f(1.0) / (vec3f(1.0) - fss_s * (1.0 - eavg)));
        let mult = vec3f(1.0) + fms_s * (1.0 / e - 1.0);
        let darkening = mult * e;
        ws = mult * diel;
        kd_scale = clamp(1.0 - max_c3(darkening) * max_c3(alb_s), 0.0, 1.0);
    }
    let kd = m.base * (diel * kd_scale);
    let ks = max(alb_s * diel + fss_m * metal, vec3f(0.0));
    let ld = lum(kd);
    let ls = lum(ks);
    let p_spec = select(0.0, ls / (ld + ls), ld + ls > 0.0);
    return Lobes(kd, ks, alpha, p_spec, 1u, wm, f0m, bm, ws, f0t, eta, f0r);
}
