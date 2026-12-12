//! Software texture sampling over the flat texture buffers (materials track), mirrored by
//! `shaders/tex.wgsl`. Level 0 reproduces Cycles' image lookup without a texture cache
//! (`kernel/image.h` / `util/image.h`: `frac(x − 0.5)`, wrap per extension, bilinear on the
//! stored values, sRGB decoded after interpolation); coarser levels come from the ray cone.

use crate::math::{oct_decode, v3, V3};
use crate::scene::pack::MatRec;
use crate::scene::textures::{slot, MAT_WORDS, NONE, SLOT_WORDS, TEXTRI_WORDS};

#[inline(always)]
fn f(w: u32) -> f32 {
    f32::from_bits(w)
}

#[inline(always)]
fn srgb(v: f32) -> f32 {
    if v <= 0.04045 {
        (v / 12.92).max(0.0)
    } else {
        ((v + 0.055) / 1.055).powf(2.4)
    }
}

/// Cycles `frac`: integer part toward −∞ and the fraction.
#[inline(always)]
fn frac(x: f32) -> (i32, f32) {
    let i = (x as i32) - i32::from(x < 0.0);
    (i, x - i as f32)
}

#[inline(always)]
fn wrap(x: i32, n: i32, ext: u32) -> i32 {
    match ext {
        0 => x.rem_euclid(n),
        3 => {
            let m = (x + i32::from(x < 0)).abs() % (2 * n);
            if m >= n {
                2 * n - m - 1
            } else {
                m
            }
        }
        _ => x.clamp(0, n - 1),
    }
}

#[inline(always)]
fn texel(d: &[u32], off: u32, float: bool, w: i32, x: i32, y: i32) -> [f32; 4] {
    let i = (y * w + x) as usize;
    if float {
        let k = off as usize + 4 * i;
        [f(d[k]), f(d[k + 1]), f(d[k + 2]), f(d[k + 3])]
    } else {
        let p = d[off as usize + i];
        [
            (p & 0xff) as f32 / 255.0,
            ((p >> 8) & 0xff) as f32 / 255.0,
            ((p >> 16) & 0xff) as f32 / 255.0,
            (p >> 24) as f32 / 255.0,
        ]
    }
}

fn add4(a: [f32; 4], b: [f32; 4], k: f32) -> [f32; 4] {
    [
        a[0] + k * b[0],
        a[1] + k * b[1],
        a[2] + k * b[2],
        a[3] + k * b[3],
    ]
}

/// Stored (not decoded) value of level `l` of the image with header `hdr` at `(u, v)`.
fn level_lookup(
    d: &[u32],
    hdr: usize,
    l: u32,
    u: f32,
    v: f32,
    ext: u32,
    closest: bool,
) -> [f32; 4] {
    let float = d[hdr] & 1 != 0;
    let off = d[hdr + 2 + 4 * l as usize];
    let w = d[hdr + 3 + 4 * l as usize] as i32;
    let h = d[hdr + 4 + 4 * l as usize] as i32;
    let (x, y) = (u * w as f32, v * h as f32);
    if closest {
        let (ix, _) = frac(x);
        let (iy, _) = frac(y);
        if ext == 2 && (ix < 0 || ix >= w || iy < 0 || iy >= h) {
            return [0.0; 4];
        }
        return texel(d, off, float, w, wrap(ix, w, ext), wrap(iy, h, ext));
    }
    let (ix, tx) = frac(x - 0.5);
    let (iy, ty) = frac(y - 0.5);
    if ext == 2 {
        if ix < -1 || ix >= w || iy < -1 || iy >= h {
            return [0.0; 4];
        }
        let rc = |x: i32, y: i32| -> [f32; 4] {
            if x < 0 || y < 0 || x >= w || y >= h {
                [0.0; 4]
            } else {
                texel(d, off, float, w, x, y)
            }
        };
        let mut r = [0.0; 4];
        r = add4(r, rc(ix, iy), (1.0 - ty) * (1.0 - tx));
        r = add4(r, rc(ix + 1, iy), (1.0 - ty) * tx);
        r = add4(r, rc(ix, iy + 1), ty * (1.0 - tx));
        return add4(r, rc(ix + 1, iy + 1), ty * tx);
    }
    let (x0, x1) = (wrap(ix, w, ext), wrap(ix + 1, w, ext));
    let (y0, y1) = (wrap(iy, h, ext), wrap(iy + 1, h, ext));
    let mut r = [0.0; 4];
    r = add4(r, texel(d, off, float, w, x0, y0), (1.0 - ty) * (1.0 - tx));
    r = add4(r, texel(d, off, float, w, x1, y0), (1.0 - ty) * tx);
    r = add4(r, texel(d, off, float, w, x0, y1), ty * (1.0 - tx));
    add4(r, texel(d, off, float, w, x1, y1), ty * tx)
}

/// Linear RGBA of texture slot `s` (words of [`SLOT_WORDS`]) at `uv`. `lod_uv` is
/// `log2` of the ray-cone footprint in UV units (`-inf` / very negative = level 0).
pub fn slot_rgba(d: &[u32], img_tab: u32, s: &[u32], uv: [f32; 2], lod_uv: f32) -> [f32; 4] {
    let img = s[0];
    if img == NONE {
        let c = f(s[9]);
        return [c, c, c, c];
    }
    let hdr = d[(img_tab + img) as usize] as usize;
    let (sx, sy) = (f(s[4]), f(s[5]));
    let (c, sn) = (f(s[6]), f(s[7]));
    let (x, y) = (uv[0] * sx, uv[1] * sy);
    let u = c * x - sn * y + f(s[2]);
    let v = sn * x + c * y + f(s[3]);
    let ext = (s[1] >> 4) & 15;
    let closest = (s[1] >> 8) & 15 == 1;
    let nl = d[hdr + 1];
    let mut px = [0f32; 4];
    let w0 = d[hdr + 3] as f32;
    let h0 = d[hdr + 4] as f32;
    // Footprint in level-0 texels: UV footprint × mapping scale × resolution.
    let lod = lod_uv + 0.5 * (w0 * h0 * (sx * sy).abs()).max(1e-30).log2();
    if closest || lod <= 0.0 || nl == 1 {
        px = level_lookup(d, hdr, 0, u, v, ext, closest);
    } else {
        let lod = lod.min((nl - 1) as f32);
        let l0 = lod as u32;
        let t = lod - l0 as f32;
        let a = level_lookup(d, hdr, l0, u, v, ext, false);
        px = add4(px, a, 1.0 - t);
        if t > 0.0 {
            let b = level_lookup(d, hdr, (l0 + 1).min(nl - 1), u, v, ext, false);
            px = add4(px, b, t);
        }
    }
    if d[hdr] & 2 != 0 {
        px = [srgb(px[0]), srgb(px[1]), srgb(px[2]), px[3]];
    }
    px
}

/// Opacity at or above this is opaque. Bilinear weights of fully opaque texels sum to 1 only
/// up to rounding (and the GPU may fuse the multiply-adds), so without the snap whether a
/// random number is drawn for the transparency decision would differ between kernels.
pub const OPAQUE_MIN: f32 = 1.0 - 1.0 / 65536.0;

/// Clamp an opacity to `[0, 1]`, snapping values within 2⁻¹⁶ of 1 to exactly 1.
#[inline(always)]
pub fn snap_opacity(a: f32) -> f32 {
    if a >= OPAQUE_MIN {
        1.0
    } else {
        a.max(0.0)
    }
}

/// Channel select + `mul`/`add` as a colour.
#[inline(always)]
pub fn as_rgb(s: &[u32], p: [f32; 4]) -> V3 {
    let (m, a) = (f(s[8]), f(s[9]));
    if s[0] == NONE {
        return V3::splat(a);
    }
    let c = match s[1] & 15 {
        1 => V3::splat(p[0]),
        2 => V3::splat(p[1]),
        3 => V3::splat(p[2]),
        4 => V3::splat(p[3]),
        _ => v3(p[0], p[1], p[2]),
    };
    c * m + V3::splat(a)
}

/// Channel select + `mul`/`add` as a float (colour → float = Blender's luminance).
#[inline(always)]
pub fn as_float(s: &[u32], p: [f32; 4]) -> f32 {
    let (m, a) = (f(s[8]), f(s[9]));
    if s[0] == NONE {
        return a;
    }
    let c = match s[1] & 15 {
        1 => p[0],
        2 => p[1],
        3 => p[2],
        4 => p[3],
        _ => 0.2126 * p[0] + 0.7152 * p[1] + 0.0722 * p[2],
    };
    c * m + a
}

/// What the textured material evaluates to at one hit.
pub struct TexShade {
    pub mat: MatRec,
    /// Normal-mapped shading normal (world, facing the ray), when the material has one.
    pub ns: Option<V3>,
    /// The mapped normal before `ensure_valid_specular_reflection` (Cycles' diffuse normal).
    pub nr: Option<V3>,
    pub opacity: f32,
}

/// Surface data at a hit: barycentrics and the interpolated UV, with the UV-space ray-cone
/// footprint.
pub struct TexHit {
    pub uv: [f32; 2],
    pub lod_uv: f32,
}

/// UV and footprint at barycentrics `(u, v)` of BVH triangle `tri`. `cone_w`: ray-cone width
/// at the hit (world units); `cos_i`: |cos| between ray and geometric normal; `area`: the
/// triangle's world area (×2).
pub fn tex_hit(
    dyn_: &[u32],
    tri: u32,
    u: f32,
    v: f32,
    cone_w: f32,
    cos_i: f32,
    area2: f32,
) -> TexHit {
    let r = &dyn_[tri as usize * TEXTRI_WORDS..];
    let w = 1.0 - u - v;
    let uv0 = [f(r[0]), f(r[1])];
    let uv1 = [f(r[2]), f(r[3])];
    let uv2 = [f(r[4]), f(r[5])];
    let uv = [
        w * uv0[0] + u * uv1[0] + v * uv2[0],
        w * uv0[1] + u * uv1[1] + v * uv2[1],
    ];
    let uva2 =
        ((uv1[0] - uv0[0]) * (uv2[1] - uv0[1]) - (uv2[0] - uv0[0]) * (uv1[1] - uv0[1])).abs();
    // Ray cones (Akenine-Möller et al.): footprint width / |cos| scaled by sqrt(UV/world area).
    let lod_uv = if cone_w > 0.0 && area2 > 0.0 && uva2 > 0.0 {
        (cone_w / cos_i.max(1e-4) * (uva2 / area2).sqrt()).log2()
    } else {
        f32::NEG_INFINITY
    };
    TexHit { uv, lod_uv }
}

/// Cycles `ensure_valid_specular_reflection` (normal-mapped surfaces).
pub fn ensure_valid_specular_reflection(ng: V3, i: V3, n: V3) -> V3 {
    let r = n * (2.0 * n.dot(i)) - i;
    let iz = i.dot(ng);
    let threshold = (0.9 * iz).min(0.01);
    if ng.dot(r) >= threshold {
        return n;
    }
    let xr = n - ng * n.dot(ng);
    let xl = xr.len();
    let x = if xl > 1e-12 { xr * (1.0 / xl) } else { n };
    let ix = i.dot(x);
    let a = ix * ix + iz * iz;
    let b = 2.0 * (a + iz * threshold);
    let c = (threshold + iz) * (threshold + iz);
    let disc = (b * b - 4.0 * a * c).max(0.0).sqrt();
    let nz2 = if ix < 0.0 {
        0.25 * (b + disc) / a
    } else {
        0.25 * (b - disc) / a
    };
    let nx = (1.0 - nz2).max(0.0).sqrt();
    let nz = nz2.max(0.0).sqrt();
    x * nx + ng * nz
}

/// Evaluate the textured inputs of material record `rec` (word offset) at a hit.
/// `n_interp`: unnormalised interpolated vertex normal (or the geometric normal of a flat
/// triangle), as stored (not flipped toward the ray); `backfacing`: the ray hits its back;
/// `ng`: geometric normal facing the ray; `wi`: direction to the viewer.
#[expect(
    clippy::too_many_arguments,
    reason = "mirrors the WGSL `tex_shade` signature"
)]
pub fn shade(
    d: &[u32],
    img_tab: u32,
    rec: u32,
    base: &MatRec,
    dyn_: &[u32],
    tri: u32,
    bary: (f32, f32),
    hit: &TexHit,
    n_interp: V3,
    backfacing: bool,
    ng: V3,
    wi: V3,
) -> TexShade {
    let r = &d[rec as usize..rec as usize + MAT_WORDS];
    let bits = r[0];
    let sl = |k: usize| &r[1 + k * SLOT_WORDS..1 + (k + 1) * SLOT_WORDS];
    let mut m = *base;
    let get = |k: usize| slot_rgba(d, img_tab, sl(k), hit.uv, hit.lod_uv);
    if bits & (1 << slot::BASE) != 0 {
        m.base = as_rgb(sl(slot::BASE), get(slot::BASE))
            .max(V3::ZERO)
            .min(V3::ONE);
    }
    if bits & (1 << slot::METAL) != 0 {
        m.metallic = as_float(sl(slot::METAL), get(slot::METAL)).clamp(0.0, 1.0);
    }
    if bits & (1 << slot::ROUGH) != 0 {
        m.roughness = as_float(sl(slot::ROUGH), get(slot::ROUGH)).clamp(0.0, 1.0);
    }
    if bits & (1 << slot::EMIT) != 0 {
        m.emission = as_rgb(sl(slot::EMIT), get(slot::EMIT)).max(V3::ZERO);
    }
    let opacity = if bits & (1 << slot::OPACITY) != 0 {
        snap_opacity(as_float(sl(slot::OPACITY), get(slot::OPACITY)))
    } else {
        1.0
    };
    let (mut ns, mut nr) = (None, None);
    let tr = &dyn_[tri as usize * TEXTRI_WORDS..];
    if bits & (1 << slot::NORMAL) != 0 && tr[9] & 8 != 0 {
        // Normal maps are read at level 0, as Cycles does: a mip of normals averages the bumps
        // away (and with them the bump shadowing darkening), which measured 11-15 % too bright
        // on the strongest CC0 normal maps; filtering them properly (Toksvig / LEAN) is later.
        let p = slot_rgba(d, img_tab, sl(slot::NORMAL), hit.uv, -1e30);
        let strength = f(r[crate::shading::principled::REC_NSTRENGTH]);
        let mut c = v3(2.0 * (p[0] - 0.5), 2.0 * (p[1] - 0.5), 2.0 * (p[2] - 0.5));
        c.x *= strength;
        c.y *= strength;
        c.z = 1.0 + (c.z - 1.0) * strength.clamp(0.0, 1.0);
        let (u, v) = bary;
        let w = 1.0 - u - v;
        let t = oct_decode(tr[6]) * w + oct_decode(tr[7]) * u + oct_decode(tr[8]) * v;
        let sg = |k: u32| if tr[9] & (1 << k) != 0 { -1.0 } else { 1.0 };
        let sign = sg(0) * w + sg(1) * u + sg(2) * v;
        let b = n_interp.cross(t) * sign;
        let n = t * c.x + b * c.y + n_interp * c.z;
        let l = n.len();
        if l > 0.0 && l.is_finite() {
            let mut n = n * (1.0 / l);
            if backfacing {
                n = -n;
            }
            ns = Some(ensure_valid_specular_reflection(ng, wi, n));
            nr = Some(n);
        }
    }
    TexShade {
        mat: m,
        ns,
        nr,
        opacity,
    }
}

// ---------------------------------------------------------------------------------------
// HDRI environment (Cycles `direction_to_equirectangular`, importance sampled by texel)
// ---------------------------------------------------------------------------------------

use crate::scene::pack::Params;
use std::f32::consts::PI;

#[inline(always)]
fn env_local(p: &Params, d: V3) -> V3 {
    v3(p.env_r0.dot(d), p.env_r1.dot(d), p.env_r2.dot(d))
}

/// `atan(r)` on `[0, 1]`: odd minimax polynomial, |error| ≤ 1.0e-7 rad in f32.
const ATAN_C: [f32; 9] = [
    0.999_999_9,
    -0.333_325_98,
    0.199_859_07,
    -0.141_612_29,
    0.104_989_45,
    -0.072_348_54,
    0.039_781_19,
    -0.014_401_334,
    0.002_456_718_4,
];

/// Portable `atan2` (|error| ≤ 1.0e-7 rad) built from `+ − × ÷` only. GPU `atan2`/`acos`
/// are implementation-defined approximations (measured: up to ~1e-3 relative radiance error
/// next to a bright HDRI texel on the software adapter), so both kernels use this one.
#[inline(always)]
pub fn atan2_p(y: f32, x: f32) -> f32 {
    let (ax, ay) = (x.abs(), y.abs());
    let mx = ax.max(ay);
    if mx == 0.0 {
        return 0.0;
    }
    let r = ax.min(ay) / mx;
    let t = r * r;
    let mut p = ATAN_C[8];
    for k in (0..8).rev() {
        p = p * t + ATAN_C[k];
    }
    let mut a = p * r;
    if ay > ax {
        a = std::f32::consts::FRAC_PI_2 - a;
    }
    if x < 0.0 {
        a = PI - a;
    }
    if y < 0.0 {
        -a
    } else {
        a
    }
}

/// Portable `acos` on `[−1, 1]` through [`atan2_p`].
#[inline(always)]
pub fn acos_p(z: f32) -> f32 {
    let z = z.clamp(-1.0, 1.0);
    atan2_p(((1.0 - z) * (1.0 + z)).max(0.0).sqrt(), z)
}

/// Cycles `direction_to_equirectangular` (default range).
#[inline(always)]
fn env_uv(l: V3) -> (f32, f32) {
    let u = (atan2_p(l.y, l.x) - PI) / (-2.0 * PI);
    let v = (acos_p(l.z) - PI) / (-PI);
    (u, v)
}

/// Radiance of the HDRI world in world direction `d` (unit).
pub fn env_eval(t: &[u32], p: &Params, d: V3) -> V3 {
    let (u, v) = env_uv(env_local(p, d));
    let px = level_lookup(t, p.env_hdr as usize, 0, u, v, 0, false);
    let mut c = v3(px[0], px[1], px[2]);
    if t[p.env_hdr as usize] & 2 != 0 {
        c = v3(srgb(c.x), srgb(c.y), srgb(c.z));
    }
    c.cmul(v3(p.env_s0, p.env_s1, p.env_s2))
}

#[inline(always)]
fn cdf_at(t: &[u32], k: u32) -> f32 {
    f(t[k as usize])
}

/// Largest `i` in `0..n` with `cdf[i] <= u` over the `n + 1` entries at `off`.
fn cdf_find(t: &[u32], off: u32, n: u32, u: f32) -> u32 {
    let (mut lo, mut hi) = (0u32, n);
    while lo + 1 < hi {
        let mid = (lo + hi) / 2;
        if cdf_at(t, off + mid) <= u {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

/// Solid-angle pdf of [`env_sample`] in world direction `d`.
pub fn env_pdf(t: &[u32], p: &Params, d: V3) -> f32 {
    let l = env_local(p, d);
    let (u, v) = env_uv(l);
    let (w, h) = (p.env_w, p.env_h);
    let x = ((u - u.floor()) * w as f32).min(w as f32 - 1.0).max(0.0) as u32;
    let y = (v * h as f32).min(h as f32 - 1.0).max(0.0) as u32;
    let m = p.env_cdf;
    let pm = cdf_at(t, m + y + 1) - cdf_at(t, m + y);
    let row = m + h + 1 + y * (w + 1);
    let pc = cdf_at(t, row + x + 1) - cdf_at(t, row + x);
    let st = (1.0 - l.z * l.z).max(0.0).sqrt();
    if st <= 0.0 {
        return 0.0;
    }
    pm * pc * (w * h) as f32 / (2.0 * PI * PI * st)
}

/// Importance-sample a world direction; `(direction, solid-angle pdf)`.
pub fn env_sample(t: &[u32], p: &Params, u1: f32, u2: f32) -> (V3, f32) {
    let (w, h) = (p.env_w, p.env_h);
    let m = p.env_cdf;
    let y = cdf_find(t, m, h, u1);
    let (c0, c1) = (cdf_at(t, m + y), cdf_at(t, m + y + 1));
    let dv = if c1 > c0 { (u1 - c0) / (c1 - c0) } else { 0.5 };
    let row = m + h + 1 + y * (w + 1);
    let x = cdf_find(t, row, w, u2);
    let (r0, r1) = (cdf_at(t, row + x), cdf_at(t, row + x + 1));
    let du = if r1 > r0 { (u2 - r0) / (r1 - r0) } else { 0.5 };
    let u = (x as f32 + du) / w as f32;
    let v = (y as f32 + dv) / h as f32;
    let theta = PI * (1.0 - v);
    let phi = PI - 2.0 * PI * u;
    let (st, ct) = (theta.sin(), theta.cos());
    let l = v3(st * phi.cos(), st * phi.sin(), ct);
    // World direction = Mᵀ · l (rows of M are env_r*).
    let d = p.env_r0 * l.x + p.env_r1 * l.y + p.env_r2 * l.z;
    let pdf = if st > 0.0 {
        (c1 - c0) * (r1 - r0) * (w * h) as f32 / (2.0 * PI * PI * st)
    } else {
        0.0
    };
    (d, pdf)
}
