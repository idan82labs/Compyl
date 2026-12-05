//! Minimal `f32` vector. The renderer works in `f32` (as GPUs do); the engine's `f64` poses and
//! camera are converted once per frame when the scene is packed.

use std::ops::{Add, AddAssign, Div, Index, Mul, Neg, Sub};

/// Three `f32` components, `#[repr(C)]` so packed records upload unchanged to the GPU.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "gpu", derive(bytemuck::Pod, bytemuck::Zeroable))]
#[repr(C)]
pub struct V3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

/// Shorthand constructor.
#[inline(always)]
pub const fn v3(x: f32, y: f32, z: f32) -> V3 {
    V3 { x, y, z }
}

impl V3 {
    pub const ZERO: V3 = v3(0.0, 0.0, 0.0);
    pub const ONE: V3 = v3(1.0, 1.0, 1.0);

    #[inline(always)]
    pub fn splat(a: f32) -> V3 {
        v3(a, a, a)
    }
    #[inline(always)]
    pub fn from_arr(a: [f32; 3]) -> V3 {
        v3(a[0], a[1], a[2])
    }
    #[inline(always)]
    pub fn arr(self) -> [f32; 3] {
        [self.x, self.y, self.z]
    }
    /// Narrow an engine (`f64`) vector.
    #[inline(always)]
    pub fn from_f64(v: forma_world::math::V3) -> V3 {
        v3(v.x as f32, v.y as f32, v.z as f32)
    }
    #[inline(always)]
    pub fn dot(self, o: V3) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    #[inline(always)]
    pub fn cross(self, o: V3) -> V3 {
        v3(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    #[inline(always)]
    pub fn len(self) -> f32 {
        self.dot(self).sqrt()
    }
    /// Unit vector. Matches WGSL `normalize` (`v * inverseSqrt(dot(v, v))` up to rounding).
    #[inline(always)]
    pub fn norm(self) -> V3 {
        self * (1.0 / self.len())
    }
    #[inline(always)]
    pub fn min(self, o: V3) -> V3 {
        v3(self.x.min(o.x), self.y.min(o.y), self.z.min(o.z))
    }
    #[inline(always)]
    pub fn max(self, o: V3) -> V3 {
        v3(self.x.max(o.x), self.y.max(o.y), self.z.max(o.z))
    }
    /// Component-wise product.
    #[inline(always)]
    pub fn cmul(self, o: V3) -> V3 {
        v3(self.x * o.x, self.y * o.y, self.z * o.z)
    }
    #[inline(always)]
    pub fn max_c(self) -> f32 {
        self.x.max(self.y).max(self.z)
    }
    /// Rec.709 luminance of linear RGB.
    #[inline(always)]
    pub fn lum(self) -> f32 {
        0.2126 * self.x + 0.7152 * self.y + 0.0722 * self.z
    }
    #[inline(always)]
    pub fn recip(self) -> V3 {
        v3(1.0 / self.x, 1.0 / self.y, 1.0 / self.z)
    }
    #[inline(always)]
    pub fn clamp01(self) -> V3 {
        v3(
            self.x.clamp(0.0, 1.0),
            self.y.clamp(0.0, 1.0),
            self.z.clamp(0.0, 1.0),
        )
    }
    #[inline(always)]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

impl Add for V3 {
    type Output = V3;
    #[inline(always)]
    fn add(self, o: V3) -> V3 {
        v3(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl AddAssign for V3 {
    #[inline(always)]
    fn add_assign(&mut self, o: V3) {
        *self = *self + o;
    }
}
impl Sub for V3 {
    type Output = V3;
    #[inline(always)]
    fn sub(self, o: V3) -> V3 {
        v3(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl Mul<f32> for V3 {
    type Output = V3;
    #[inline(always)]
    fn mul(self, s: f32) -> V3 {
        v3(self.x * s, self.y * s, self.z * s)
    }
}
impl Div<f32> for V3 {
    type Output = V3;
    #[inline(always)]
    fn div(self, s: f32) -> V3 {
        self * (1.0 / s)
    }
}
impl Neg for V3 {
    type Output = V3;
    #[inline(always)]
    fn neg(self) -> V3 {
        v3(-self.x, -self.y, -self.z)
    }
}
impl Index<usize> for V3 {
    type Output = f32;
    #[inline(always)]
    fn index(&self, i: usize) -> &f32 {
        match i {
            0 => &self.x,
            1 => &self.y,
            _ => &self.z,
        }
    }
}

/// Orthonormal basis (Duff et al. 2017, "Building an Orthonormal Basis, Revisited").
#[inline(always)]
pub fn onb(n: V3) -> (V3, V3) {
    let s = if n.z >= 0.0 { 1.0 } else { -1.0 };
    let a = -1.0 / (s + n.z);
    let b = n.x * n.y * a;
    (
        v3(1.0 + s * n.x * n.x * a, s * b, -s * n.x),
        v3(b, s + n.y * n.y * a, -n.y),
    )
}

/// Octahedral encoding of a unit vector into two 16-bit snorm values (WGSL `pack2x16snorm`).
pub fn oct_encode(n: V3) -> u32 {
    let l1 = n.x.abs() + n.y.abs() + n.z.abs();
    let (mut x, mut y) = if l1 > 0.0 {
        (n.x / l1, n.y / l1)
    } else {
        (0.0, 0.0)
    };
    if n.z < 0.0 {
        let (ox, oy) = (x, y);
        x = (1.0 - oy.abs()) * if ox >= 0.0 { 1.0 } else { -1.0 };
        y = (1.0 - ox.abs()) * if oy >= 0.0 { 1.0 } else { -1.0 };
    }
    let q =
        |f: f32| -> u32 { ((f.clamp(-1.0, 1.0) * 32767.0).round() as i32 as i16 as u16) as u32 };
    q(x) | (q(y) << 16)
}

/// WGSL `unpack2x16snorm`: each half is `clamp(f32(i16) / 32767, -1, 1)`.
#[inline(always)]
pub fn unpack2x16snorm(p: u32) -> (f32, f32) {
    let lo = (p & 0xffff) as u16 as i16;
    let hi = (p >> 16) as u16 as i16;
    (
        (f32::from(lo) / 32767.0).max(-1.0),
        (f32::from(hi) / 32767.0).max(-1.0),
    )
}

/// Inverse of [`oct_encode`] (not normalised; callers normalise after interpolation).
#[inline(always)]
pub fn oct_decode(p: u32) -> V3 {
    let (x, y) = unpack2x16snorm(p);
    let z = 1.0 - x.abs() - y.abs();
    let t = (-z).max(0.0);
    let sx = if x >= 0.0 { -t } else { t };
    let sy = if y >= 0.0 { -t } else { t };
    v3(x + sx, y + sy, z)
}
