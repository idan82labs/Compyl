//! Scalar abstraction (f64 = CPU reference, f32 = shadow of the GPU kernels) and small
//! fixed-size vector maths.
//!
//! Every solver routine is generic over [`Real`], so the same source is the f64 reference and
//! the f32 shadow that GPU results are checked against. Positions live in arrays of relaxed
//! atomics ([`AtomicV3s`]) so that the graph-coloured Gauss–Seidel passes can write scattered
//! vertices from several threads without `unsafe`; a colour never contains two constraints that
//! share a vertex, so there are no data races in the logical sense and the result does not
//! depend on scheduling.

use std::fmt::Debug;
use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

/// Floating-point scalar used by the solver.
pub trait Real:
    Copy
    + Send
    + Sync
    + Debug
    + Default
    + PartialOrd
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
    + AddAssign
    + SubAssign
    + MulAssign
    + DivAssign
    + 'static
{
    /// Atomic cell holding the bits of one scalar.
    type Atom: Send + Sync + Debug;
    const ZERO: Self;
    const ONE: Self;
    const EPS: Self;
    const NAME: &'static str;
    fn from_f64(v: f64) -> Self;
    fn to_f64(self) -> f64;
    fn sqrt(self) -> Self;
    fn abs(self) -> Self;
    fn sin(self) -> Self;
    fn cos(self) -> Self;
    fn atan2(self, x: Self) -> Self;
    fn floor(self) -> Self;
    fn is_finite(self) -> bool;
    fn atom(v: Self) -> Self::Atom;
    fn load(a: &Self::Atom) -> Self;
    fn store(a: &Self::Atom, v: Self);
    #[inline]
    fn max(self, o: Self) -> Self {
        if self > o {
            self
        } else {
            o
        }
    }
    #[inline]
    fn min(self, o: Self) -> Self {
        if self < o {
            self
        } else {
            o
        }
    }
    #[inline]
    fn clamp(self, lo: Self, hi: Self) -> Self {
        self.max(lo).min(hi)
    }
    #[inline]
    fn f(v: f64) -> Self {
        Self::from_f64(v)
    }
}

impl Real for f64 {
    type Atom = AtomicU64;
    const ZERO: f64 = 0.0;
    const ONE: f64 = 1.0;
    const EPS: f64 = 1e-12;
    const NAME: &'static str = "f64";
    #[inline]
    fn from_f64(v: f64) -> f64 {
        v
    }
    #[inline]
    fn to_f64(self) -> f64 {
        self
    }
    #[inline]
    fn sqrt(self) -> f64 {
        f64::sqrt(self)
    }
    #[inline]
    fn abs(self) -> f64 {
        f64::abs(self)
    }
    #[inline]
    fn sin(self) -> f64 {
        f64::sin(self)
    }
    #[inline]
    fn cos(self) -> f64 {
        f64::cos(self)
    }
    #[inline]
    fn atan2(self, x: f64) -> f64 {
        f64::atan2(self, x)
    }
    #[inline]
    fn floor(self) -> f64 {
        f64::floor(self)
    }
    #[inline]
    fn is_finite(self) -> bool {
        f64::is_finite(self)
    }
    #[inline]
    fn atom(v: f64) -> AtomicU64 {
        AtomicU64::new(v.to_bits())
    }
    #[inline]
    fn load(a: &AtomicU64) -> f64 {
        f64::from_bits(a.load(Ordering::Relaxed))
    }
    #[inline]
    fn store(a: &AtomicU64, v: f64) {
        a.store(v.to_bits(), Ordering::Relaxed)
    }
}

impl Real for f32 {
    type Atom = AtomicU32;
    const ZERO: f32 = 0.0;
    const ONE: f32 = 1.0;
    const EPS: f32 = 1e-7;
    const NAME: &'static str = "f32";
    #[inline]
    fn from_f64(v: f64) -> f32 {
        v as f32
    }
    #[inline]
    fn to_f64(self) -> f64 {
        self as f64
    }
    #[inline]
    fn sqrt(self) -> f32 {
        f32::sqrt(self)
    }
    #[inline]
    fn abs(self) -> f32 {
        f32::abs(self)
    }
    #[inline]
    fn sin(self) -> f32 {
        f32::sin(self)
    }
    #[inline]
    fn cos(self) -> f32 {
        f32::cos(self)
    }
    #[inline]
    fn atan2(self, x: f32) -> f32 {
        f32::atan2(self, x)
    }
    #[inline]
    fn floor(self) -> f32 {
        f32::floor(self)
    }
    #[inline]
    fn is_finite(self) -> bool {
        f32::is_finite(self)
    }
    #[inline]
    fn atom(v: f32) -> AtomicU32 {
        AtomicU32::new(v.to_bits())
    }
    #[inline]
    fn load(a: &AtomicU32) -> f32 {
        f32::from_bits(a.load(Ordering::Relaxed))
    }
    #[inline]
    fn store(a: &AtomicU32, v: f32) {
        a.store(v.to_bits(), Ordering::Relaxed)
    }
}

/// 3-vector.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct V3<R> {
    pub x: R,
    pub y: R,
    pub z: R,
}

impl<R: Real> V3<R> {
    #[inline]
    pub fn new(x: R, y: R, z: R) -> Self {
        V3 { x, y, z }
    }
    #[inline]
    pub fn zero() -> Self {
        V3::new(R::ZERO, R::ZERO, R::ZERO)
    }
    #[inline]
    pub fn splat(v: R) -> Self {
        V3::new(v, v, v)
    }
    #[inline]
    pub fn from_f64(a: [f64; 3]) -> Self {
        V3::new(R::f(a[0]), R::f(a[1]), R::f(a[2]))
    }
    #[inline]
    pub fn to_f64(self) -> [f64; 3] {
        [self.x.to_f64(), self.y.to_f64(), self.z.to_f64()]
    }
    #[inline]
    pub fn cast<S: Real>(self) -> V3<S> {
        V3::new(
            S::f(self.x.to_f64()),
            S::f(self.y.to_f64()),
            S::f(self.z.to_f64()),
        )
    }
    #[inline]
    pub fn dot(self, o: Self) -> R {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    #[inline]
    pub fn cross(self, o: Self) -> Self {
        V3::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    #[inline]
    pub fn norm2(self) -> R {
        self.dot(self)
    }
    #[inline]
    pub fn norm(self) -> R {
        self.norm2().sqrt()
    }
    /// Unit vector, or zero for a (near) zero vector.
    #[inline]
    pub fn normalized(self) -> Self {
        let n = self.norm();
        if n > R::ZERO {
            self * (R::ONE / n)
        } else {
            V3::zero()
        }
    }
    #[inline]
    pub fn max_abs(self) -> R {
        self.x.abs().max(self.y.abs()).max(self.z.abs())
    }
    #[inline]
    pub fn cmin(self, o: Self) -> Self {
        V3::new(self.x.min(o.x), self.y.min(o.y), self.z.min(o.z))
    }
    #[inline]
    pub fn cmax(self, o: Self) -> Self {
        V3::new(self.x.max(o.x), self.y.max(o.y), self.z.max(o.z))
    }
    #[inline]
    pub fn mul_elem(self, o: Self) -> Self {
        V3::new(self.x * o.x, self.y * o.y, self.z * o.z)
    }
    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
    #[inline]
    pub fn get(self, k: usize) -> R {
        match k {
            0 => self.x,
            1 => self.y,
            _ => self.z,
        }
    }
}

impl<R: Real> Add for V3<R> {
    type Output = Self;
    #[inline]
    fn add(self, o: Self) -> Self {
        V3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl<R: Real> Sub for V3<R> {
    type Output = Self;
    #[inline]
    fn sub(self, o: Self) -> Self {
        V3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl<R: Real> Neg for V3<R> {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        V3::new(-self.x, -self.y, -self.z)
    }
}
impl<R: Real> Mul<R> for V3<R> {
    type Output = Self;
    #[inline]
    fn mul(self, s: R) -> Self {
        V3::new(self.x * s, self.y * s, self.z * s)
    }
}
impl<R: Real> AddAssign for V3<R> {
    #[inline]
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}
impl<R: Real> SubAssign for V3<R> {
    #[inline]
    fn sub_assign(&mut self, o: Self) {
        *self = *self - o;
    }
}

/// Row-major 3×3 matrix.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct M3<R> {
    pub r: [V3<R>; 3],
}

impl<R: Real> M3<R> {
    pub fn zero() -> Self {
        M3 { r: [V3::zero(); 3] }
    }
    pub fn identity() -> Self {
        M3 {
            r: [
                V3::new(R::ONE, R::ZERO, R::ZERO),
                V3::new(R::ZERO, R::ONE, R::ZERO),
                V3::new(R::ZERO, R::ZERO, R::ONE),
            ],
        }
    }
    pub fn diag(d: V3<R>) -> Self {
        M3 {
            r: [
                V3::new(d.x, R::ZERO, R::ZERO),
                V3::new(R::ZERO, d.y, R::ZERO),
                V3::new(R::ZERO, R::ZERO, d.z),
            ],
        }
    }
    #[inline]
    pub fn mul_v(&self, v: V3<R>) -> V3<R> {
        V3::new(self.r[0].dot(v), self.r[1].dot(v), self.r[2].dot(v))
    }
    pub fn transpose(&self) -> Self {
        let r = &self.r;
        M3 {
            r: [
                V3::new(r[0].x, r[1].x, r[2].x),
                V3::new(r[0].y, r[1].y, r[2].y),
                V3::new(r[0].z, r[1].z, r[2].z),
            ],
        }
    }
    pub fn mul_m(&self, o: &Self) -> Self {
        let t = o.transpose();
        M3 {
            r: [
                V3::new(
                    self.r[0].dot(t.r[0]),
                    self.r[0].dot(t.r[1]),
                    self.r[0].dot(t.r[2]),
                ),
                V3::new(
                    self.r[1].dot(t.r[0]),
                    self.r[1].dot(t.r[1]),
                    self.r[1].dot(t.r[2]),
                ),
                V3::new(
                    self.r[2].dot(t.r[0]),
                    self.r[2].dot(t.r[1]),
                    self.r[2].dot(t.r[2]),
                ),
            ],
        }
    }
    pub fn add(&self, o: &Self) -> Self {
        M3 {
            r: [self.r[0] + o.r[0], self.r[1] + o.r[1], self.r[2] + o.r[2]],
        }
    }
    pub fn scale(&self, s: R) -> Self {
        M3 {
            r: [self.r[0] * s, self.r[1] * s, self.r[2] * s],
        }
    }
    /// Outer product `a bᵀ`.
    pub fn outer(a: V3<R>, b: V3<R>) -> Self {
        M3 {
            r: [b * a.x, b * a.y, b * a.z],
        }
    }
    pub fn det(&self) -> R {
        self.r[0].dot(self.r[1].cross(self.r[2]))
    }
    /// Inverse, or `None` when singular.
    pub fn inverse(&self) -> Option<Self> {
        let d = self.det();
        if d.abs() <= R::EPS * R::EPS {
            return None;
        }
        let c0 = self.r[1].cross(self.r[2]);
        let c1 = self.r[2].cross(self.r[0]);
        let c2 = self.r[0].cross(self.r[1]);
        let inv = R::ONE / d;
        // Columns of the inverse are the cofactor rows.
        Some(
            M3 {
                r: [c0 * inv, c1 * inv, c2 * inv],
            }
            .transpose(),
        )
    }
}

/// Unit quaternion (w, v).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat<R> {
    pub w: R,
    pub v: V3<R>,
}

impl<R: Real> Default for Quat<R> {
    fn default() -> Self {
        Quat::identity()
    }
}

impl<R: Real> Quat<R> {
    pub fn identity() -> Self {
        Quat {
            w: R::ONE,
            v: V3::zero(),
        }
    }
    pub fn from_axis_angle(axis: V3<R>, angle: R) -> Self {
        let h = angle * R::f(0.5);
        Quat {
            w: h.cos(),
            v: axis.normalized() * h.sin(),
        }
    }
    #[inline]
    pub fn qmul(self, o: Self) -> Self {
        Quat {
            w: self.w * o.w - self.v.dot(o.v),
            v: o.v * self.w + self.v * o.w + self.v.cross(o.v),
        }
    }
    #[inline]
    pub fn conj(self) -> Self {
        Quat {
            w: self.w,
            v: -self.v,
        }
    }
    pub fn normalized(self) -> Self {
        let n = (self.w * self.w + self.v.norm2()).sqrt();
        if n > R::ZERO {
            let i = R::ONE / n;
            Quat {
                w: self.w * i,
                v: self.v * i,
            }
        } else {
            Quat::identity()
        }
    }
    #[inline]
    pub fn rotate(self, p: V3<R>) -> V3<R> {
        // v' = p + 2w (v×p) + 2 v×(v×p)
        let t = self.v.cross(p) * R::f(2.0);
        p + t * self.w + self.v.cross(t)
    }
    pub fn to_m3(self) -> M3<R> {
        let ex = self.rotate(V3::new(R::ONE, R::ZERO, R::ZERO));
        let ey = self.rotate(V3::new(R::ZERO, R::ONE, R::ZERO));
        let ez = self.rotate(V3::new(R::ZERO, R::ZERO, R::ONE));
        M3 {
            r: [
                V3::new(ex.x, ey.x, ez.x),
                V3::new(ex.y, ey.y, ez.y),
                V3::new(ex.z, ey.z, ez.z),
            ],
        }
    }
    /// Integrate an angular velocity `w` (world frame) over `h`: q ← q + ½ h [0,w] q, normalised.
    pub fn integrate(self, w: V3<R>, h: R) -> Self {
        let dq = Quat { w: R::ZERO, v: w }.qmul(self);
        let s = h * R::f(0.5);
        Quat {
            w: self.w + dq.w * s,
            v: self.v + dq.v * s,
        }
        .normalized()
    }
}

/// Structure-of-arrays storage of 3-vectors in relaxed atomics (see module docs).
#[derive(Debug, Default)]
pub struct AtomicV3s<R: Real> {
    pub x: Vec<R::Atom>,
    pub y: Vec<R::Atom>,
    pub z: Vec<R::Atom>,
}

impl<R: Real> AtomicV3s<R> {
    pub fn from_slice(v: &[V3<R>]) -> Self {
        AtomicV3s {
            x: v.iter().map(|p| R::atom(p.x)).collect(),
            y: v.iter().map(|p| R::atom(p.y)).collect(),
            z: v.iter().map(|p| R::atom(p.z)).collect(),
        }
    }
    #[inline]
    pub fn len(&self) -> usize {
        self.x.len()
    }
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.x.is_empty()
    }
    #[inline]
    pub fn get(&self, i: usize) -> V3<R> {
        V3::new(
            R::load(&self.x[i]),
            R::load(&self.y[i]),
            R::load(&self.z[i]),
        )
    }
    #[inline]
    pub fn set(&self, i: usize, v: V3<R>) {
        R::store(&self.x[i], v.x);
        R::store(&self.y[i], v.y);
        R::store(&self.z[i], v.z);
    }
    #[inline]
    pub fn add(&self, i: usize, d: V3<R>) {
        self.set(i, self.get(i) + d);
    }
    pub fn to_vec(&self) -> Vec<V3<R>> {
        (0..self.len()).map(|i| self.get(i)).collect()
    }
    pub fn copy_to(&self, out: &mut [V3<R>]) {
        for (i, o) in out.iter_mut().enumerate() {
            *o = self.get(i);
        }
    }
    pub fn copy_from(&self, src: &[V3<R>]) {
        for (i, s) in src.iter().enumerate() {
            self.set(i, *s);
        }
    }
    pub fn push(&mut self, v: V3<R>) {
        self.x.push(R::atom(v.x));
        self.y.push(R::atom(v.y));
        self.z.push(R::atom(v.z));
    }
}
