//! Affine instance transforms (`world_from_local`, row-major 3×4, `f32`).
//!
//! The inverse is computed in `f64` from the forward matrix so a ray transformed into instance
//! space carries no more error than one `f32` rounding per component.

use crate::math::{v3, V3};

/// Row-major 3×4 affine matrix: `world = M · [x, y, z, 1]`.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "gpu", derive(bytemuck::Pod, bytemuck::Zeroable))]
#[repr(C)]
pub struct Affine {
    pub m: [[f32; 4]; 3],
}

impl Default for Affine {
    fn default() -> Self {
        Affine::IDENTITY
    }
}

impl Affine {
    pub const IDENTITY: Affine = Affine {
        m: [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ],
    };

    /// `true` when this is exactly the identity (rays then skip the transform).
    pub fn is_identity(&self) -> bool {
        *self == Affine::IDENTITY
    }

    /// Translation only.
    pub fn translate(t: V3) -> Affine {
        let mut a = Affine::IDENTITY;
        a.m[0][3] = t.x;
        a.m[1][3] = t.y;
        a.m[2][3] = t.z;
        a
    }

    /// Rotation about `axis` (unit) by `angle` radians, then non-uniform `scale` applied in
    /// local space first, then translation: `M = T · R · S`.
    pub fn trs(t: V3, axis: V3, angle: f32, scale: V3) -> Affine {
        let (s, c) = (f64::from(angle)).sin_cos();
        let a = [f64::from(axis.x), f64::from(axis.y), f64::from(axis.z)];
        let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt().max(1e-300);
        let (x, y, z) = (a[0] / l, a[1] / l, a[2] / l);
        let k = 1.0 - c;
        let r = [
            [c + x * x * k, x * y * k - z * s, x * z * k + y * s],
            [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
            [z * x * k - y * s, z * y * k + x * s, c + z * z * k],
        ];
        let sc = [f64::from(scale.x), f64::from(scale.y), f64::from(scale.z)];
        let mut m = [[0f32; 4]; 3];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] = (r[i][j] * sc[j]) as f32;
            }
        }
        m[0][3] = t.x;
        m[1][3] = t.y;
        m[2][3] = t.z;
        Affine { m }
    }

    /// From a rigid pose (`forma_world::math::Pose`, world_from_local) and a scale.
    pub fn from_pose(p: &forma_world::math::Pose, scale: f64) -> Affine {
        let r = p.rotation;
        let t = p.translation;
        let ex = r * forma_world::math::V3::X;
        let ey = r * forma_world::math::V3::Y;
        let ez = r * forma_world::math::V3::Z;
        Affine {
            m: [
                [
                    (ex.x * scale) as f32,
                    (ey.x * scale) as f32,
                    (ez.x * scale) as f32,
                    t.x as f32,
                ],
                [
                    (ex.y * scale) as f32,
                    (ey.y * scale) as f32,
                    (ez.y * scale) as f32,
                    t.y as f32,
                ],
                [
                    (ex.z * scale) as f32,
                    (ey.z * scale) as f32,
                    (ez.z * scale) as f32,
                    t.z as f32,
                ],
            ],
        }
    }

    #[inline(always)]
    pub fn point(&self, p: V3) -> V3 {
        let m = &self.m;
        v3(
            m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3],
            m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3],
            m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3],
        )
    }

    #[inline(always)]
    pub fn vector(&self, p: V3) -> V3 {
        let m = &self.m;
        v3(
            m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z,
            m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z,
            m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z,
        )
    }

    /// `Lᵀ · v` for the linear part `L` (with `L = inverse`, this maps local normals to world).
    #[inline(always)]
    pub fn transpose_vector(&self, p: V3) -> V3 {
        let m = &self.m;
        v3(
            m[0][0] * p.x + m[1][0] * p.y + m[2][0] * p.z,
            m[0][1] * p.x + m[1][1] * p.y + m[2][1] * p.z,
            m[0][2] * p.x + m[1][2] * p.y + m[2][2] * p.z,
        )
    }

    /// Determinant of the linear part (f64).
    pub fn det(&self) -> f64 {
        let a = |i: usize, j: usize| f64::from(self.m[i][j]);
        a(0, 0) * (a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1))
            - a(0, 1) * (a(1, 0) * a(2, 2) - a(1, 2) * a(2, 0))
            + a(0, 2) * (a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0))
    }

    /// Inverse (computed in `f64`), or `None` when the linear part is singular.
    pub fn inverse(&self) -> Option<Affine> {
        if self.is_identity() {
            return Some(Affine::IDENTITY);
        }
        let a = |i: usize, j: usize| f64::from(self.m[i][j]);
        let det = self.det();
        if !det.is_finite() || det.abs() < 1e-30 {
            return None;
        }
        let id = 1.0 / det;
        let c = [
            [
                (a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1)) * id,
                (a(0, 2) * a(2, 1) - a(0, 1) * a(2, 2)) * id,
                (a(0, 1) * a(1, 2) - a(0, 2) * a(1, 1)) * id,
            ],
            [
                (a(1, 2) * a(2, 0) - a(1, 0) * a(2, 2)) * id,
                (a(0, 0) * a(2, 2) - a(0, 2) * a(2, 0)) * id,
                (a(0, 2) * a(1, 0) - a(0, 0) * a(1, 2)) * id,
            ],
            [
                (a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0)) * id,
                (a(0, 1) * a(2, 0) - a(0, 0) * a(2, 1)) * id,
                (a(0, 0) * a(1, 1) - a(0, 1) * a(1, 0)) * id,
            ],
        ];
        let t = [a(0, 3), a(1, 3), a(2, 3)];
        let mut m = [[0f32; 4]; 3];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] = c[i][j] as f32;
            }
            m[i][3] = -(c[i][0] * t[0] + c[i][1] * t[1] + c[i][2] * t[2]) as f32;
        }
        let inv = Affine { m };
        inv.m.iter().flatten().all(|x| x.is_finite()).then_some(inv)
    }

    /// `self · o` (apply `o` first).
    #[expect(
        clippy::needless_range_loop,
        reason = "row/column indices address two matrices at once"
    )]
    pub fn compose(&self, o: &Affine) -> Affine {
        let a = |i: usize, j: usize| f64::from(self.m[i][j]);
        let b = |i: usize, j: usize| f64::from(o.m[i][j]);
        let mut m = [[0f32; 4]; 3];
        for i in 0..3 {
            for j in 0..4 {
                let mut s = if j == 3 { a(i, 3) } else { 0.0 };
                for k in 0..3 {
                    s += a(i, k) * b(k, j);
                }
                m[i][j] = s as f32;
            }
        }
        Affine { m }
    }

    /// Largest and smallest singular-value bounds of the linear part: the column lengths
    /// (exact for rotation × axis scale, a bound otherwise).
    pub fn scale_range(&self) -> (f32, f32) {
        let col = |j: usize| v3(self.m[0][j], self.m[1][j], self.m[2][j]).len();
        let (a, b, c) = (col(0), col(1), col(2));
        (a.max(b).max(c), a.min(b).min(c))
    }

    /// World bounds of a local box (Arvo: centre transformed, half-extent through `|L|`),
    /// widened by a few ulps so the box encloses the `f32` transformed corners.
    pub fn bounds(&self, b: &super::bvh::Aabb) -> super::bvh::Aabb {
        if b.min.x > b.max.x {
            return super::bvh::Aabb::EMPTY;
        }
        let c = (b.min + b.max) * 0.5;
        let e = (b.max - b.min) * 0.5;
        let m = &self.m;
        let wc = self.point(c);
        let we = v3(
            m[0][0].abs() * e.x + m[0][1].abs() * e.y + m[0][2].abs() * e.z,
            m[1][0].abs() * e.x + m[1][1].abs() * e.y + m[1][2].abs() * e.z,
            m[2][0].abs() * e.x + m[2][1].abs() * e.y + m[2][2].abs() * e.z,
        );
        let pad = |x: f32, w: f32| w + 4.0 * f32::EPSILON * (x.abs() + w);
        let we = v3(pad(wc.x, we.x), pad(wc.y, we.y), pad(wc.z, we.z));
        super::bvh::Aabb {
            min: wc - we,
            max: wc + we,
        }
    }

    pub fn is_finite(&self) -> bool {
        self.m.iter().flatten().all(|x| x.is_finite())
    }
}
