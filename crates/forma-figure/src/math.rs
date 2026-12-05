//! Small f64 vector, quaternion and rigid-transform types. Z up, metres, radians.

use std::ops::{Add, AddAssign, Div, Index, Mul, MulAssign, Neg, Sub, SubAssign};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct V3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl V3 {
    pub const ZERO: V3 = V3::new(0.0, 0.0, 0.0);
    pub const X: V3 = V3::new(1.0, 0.0, 0.0);
    pub const Y: V3 = V3::new(0.0, 1.0, 0.0);
    pub const Z: V3 = V3::new(0.0, 0.0, 1.0);

    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        V3 { x, y, z }
    }
    pub fn dot(self, o: V3) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn cross(self, o: V3) -> V3 {
        V3::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    pub fn length(self) -> f64 {
        self.dot(self).sqrt()
    }
    pub fn length_sq(self) -> f64 {
        self.dot(self)
    }
    /// Unit vector, or `fallback` when the length is below 1e-15.
    pub fn normalize_or(self, fallback: V3) -> V3 {
        let l = self.length();
        if l > 1e-15 {
            self / l
        } else {
            fallback
        }
    }
    pub fn min(self, o: V3) -> V3 {
        V3::new(self.x.min(o.x), self.y.min(o.y), self.z.min(o.z))
    }
    pub fn max(self, o: V3) -> V3 {
        V3::new(self.x.max(o.x), self.y.max(o.y), self.z.max(o.z))
    }
    pub fn lerp(self, o: V3, t: f64) -> V3 {
        self + (o - self) * t
    }
    pub fn to_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

impl Index<usize> for V3 {
    type Output = f64;
    fn index(&self, i: usize) -> &f64 {
        match i {
            0 => &self.x,
            1 => &self.y,
            _ => &self.z,
        }
    }
}

impl Add for V3 {
    type Output = V3;
    fn add(self, o: V3) -> V3 {
        V3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl AddAssign for V3 {
    fn add_assign(&mut self, o: V3) {
        *self = *self + o;
    }
}
impl Sub for V3 {
    type Output = V3;
    fn sub(self, o: V3) -> V3 {
        V3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl SubAssign for V3 {
    fn sub_assign(&mut self, o: V3) {
        *self = *self - o;
    }
}
impl Mul<f64> for V3 {
    type Output = V3;
    fn mul(self, s: f64) -> V3 {
        V3::new(self.x * s, self.y * s, self.z * s)
    }
}
impl MulAssign<f64> for V3 {
    fn mul_assign(&mut self, s: f64) {
        *self = *self * s;
    }
}
impl Div<f64> for V3 {
    type Output = V3;
    fn div(self, s: f64) -> V3 {
        V3::new(self.x / s, self.y / s, self.z / s)
    }
}
impl Neg for V3 {
    type Output = V3;
    fn neg(self) -> V3 {
        V3::new(-self.x, -self.y, -self.z)
    }
}

/// Unit quaternion `w + xi + yj + zk`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Default for Quat {
    fn default() -> Self {
        Quat::IDENTITY
    }
}

impl Quat {
    pub const IDENTITY: Quat = Quat {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// Rotation by `angle` radians about the unit `axis`.
    pub fn from_axis_angle(axis: V3, angle: f64) -> Quat {
        let a = axis.normalize_or(V3::Z);
        let (s, c) = (angle * 0.5).sin_cos();
        Quat {
            w: c,
            x: a.x * s,
            y: a.y * s,
            z: a.z * s,
        }
    }

    /// Rotation from an orthonormal right-handed basis given as matrix columns.
    pub fn from_mat3(m: &M3) -> Quat {
        let [c0, c1, c2] = m.cols;
        let (m00, m11, m22) = (c0.x, c1.y, c2.z);
        let tr = m00 + m11 + m22;
        let q = if tr > 0.0 {
            let s = (tr + 1.0).sqrt() * 2.0;
            Quat {
                w: 0.25 * s,
                x: (c1.z - c2.y) / s,
                y: (c2.x - c0.z) / s,
                z: (c0.y - c1.x) / s,
            }
        } else if m00 > m11 && m00 > m22 {
            let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
            Quat {
                w: (c1.z - c2.y) / s,
                x: 0.25 * s,
                y: (c1.x + c0.y) / s,
                z: (c2.x + c0.z) / s,
            }
        } else if m11 > m22 {
            let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
            Quat {
                w: (c2.x - c0.z) / s,
                x: (c1.x + c0.y) / s,
                y: 0.25 * s,
                z: (c2.y + c1.z) / s,
            }
        } else {
            let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
            Quat {
                w: (c0.y - c1.x) / s,
                x: (c2.x + c0.z) / s,
                y: (c2.y + c1.z) / s,
                z: 0.25 * s,
            }
        };
        q.normalize()
    }

    pub fn normalize(self) -> Quat {
        let n = (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt();
        if n < 1e-300 {
            return Quat::IDENTITY;
        }
        Quat {
            w: self.w / n,
            x: self.x / n,
            y: self.y / n,
            z: self.z / n,
        }
    }
    pub fn conj(self) -> Quat {
        Quat {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }
    pub fn dot(self, o: Quat) -> f64 {
        self.w * o.w + self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn rotate(self, v: V3) -> V3 {
        let u = V3::new(self.x, self.y, self.z);
        let t = u.cross(v) * 2.0;
        v + t * self.w + u.cross(t)
    }
    pub fn to_mat3(self) -> M3 {
        M3 {
            cols: [self.rotate(V3::X), self.rotate(V3::Y), self.rotate(V3::Z)],
        }
    }
    /// Rotation angle in radians, in `[0, π]`.
    pub fn angle(self) -> f64 {
        2.0 * self.w.abs().min(1.0).acos()
    }
}

impl Mul for Quat {
    type Output = Quat;
    fn mul(self, o: Quat) -> Quat {
        Quat {
            w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        }
    }
}

/// 3×3 matrix stored as columns.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct M3 {
    pub cols: [V3; 3],
}

impl M3 {
    pub const ZERO: M3 = M3 {
        cols: [V3::ZERO, V3::ZERO, V3::ZERO],
    };
    pub const IDENTITY: M3 = M3 {
        cols: [V3::X, V3::Y, V3::Z],
    };
    pub fn mul_vec(&self, v: V3) -> V3 {
        self.cols[0] * v.x + self.cols[1] * v.y + self.cols[2] * v.z
    }
    pub fn transpose(&self) -> M3 {
        let [a, b, c] = self.cols;
        M3 {
            cols: [
                V3::new(a.x, b.x, c.x),
                V3::new(a.y, b.y, c.y),
                V3::new(a.z, b.z, c.z),
            ],
        }
    }
    pub fn mul_mat(&self, o: &M3) -> M3 {
        M3 {
            cols: [
                self.mul_vec(o.cols[0]),
                self.mul_vec(o.cols[1]),
                self.mul_vec(o.cols[2]),
            ],
        }
    }
    pub fn add(&self, o: &M3) -> M3 {
        M3 {
            cols: [
                self.cols[0] + o.cols[0],
                self.cols[1] + o.cols[1],
                self.cols[2] + o.cols[2],
            ],
        }
    }
    pub fn scale(&self, s: f64) -> M3 {
        M3 {
            cols: [self.cols[0] * s, self.cols[1] * s, self.cols[2] * s],
        }
    }
    /// `a bᵀ`.
    pub fn outer(a: V3, b: V3) -> M3 {
        M3 {
            cols: [a * b.x, a * b.y, a * b.z],
        }
    }
    pub fn det(&self) -> f64 {
        self.cols[0].dot(self.cols[1].cross(self.cols[2]))
    }
    /// Eigenvalues of a symmetric matrix, ascending (Jacobi rotations).
    #[expect(
        clippy::needless_range_loop,
        reason = "row and column indices address the same small matrix"
    )]
    pub fn sym_eigenvalues(&self) -> [f64; 3] {
        let mut a = [[0.0f64; 3]; 3];
        for (c, col) in self.cols.iter().enumerate() {
            for r in 0..3 {
                a[r][c] = col[r];
            }
        }
        for _ in 0..50 {
            let mut off = 0.0;
            for (p, q) in [(0usize, 1usize), (0, 2), (1, 2)] {
                off += a[p][q] * a[p][q];
            }
            if off < 1e-30 {
                break;
            }
            for (p, q) in [(0usize, 1usize), (0, 2), (1, 2)] {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..3 {
                    let akp = a[k][p];
                    let akq = a[k][q];
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for k in 0..3 {
                    let apk = a[p][k];
                    let aqk = a[q][k];
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
            }
        }
        let mut e = [a[0][0], a[1][1], a[2][2]];
        e.sort_by(f64::total_cmp);
        e
    }
}

/// Rigid transform `x ↦ R x + t`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Xform {
    pub rot: Quat,
    pub trans: V3,
}

impl Default for Xform {
    fn default() -> Self {
        Xform::IDENTITY
    }
}

impl Xform {
    pub const IDENTITY: Xform = Xform {
        rot: Quat::IDENTITY,
        trans: V3::ZERO,
    };
    pub fn new(rot: Quat, trans: V3) -> Xform {
        Xform { rot, trans }
    }
    pub fn apply(&self, p: V3) -> V3 {
        self.rot.rotate(p) + self.trans
    }
    pub fn apply_vec(&self, v: V3) -> V3 {
        self.rot.rotate(v)
    }
    pub fn inverse(&self) -> Xform {
        let ri = self.rot.conj();
        Xform {
            rot: ri,
            trans: -ri.rotate(self.trans),
        }
    }
}

impl Mul for Xform {
    type Output = Xform;
    fn mul(self, o: Xform) -> Xform {
        Xform {
            rot: (self.rot * o.rot).normalize(),
            trans: self.apply(o.trans),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quat_matrix_round_trip() {
        let q = Quat::from_axis_angle(V3::new(0.3, -0.5, 0.8), 2.1);
        let m = q.to_mat3();
        let q2 = Quat::from_mat3(&m);
        assert!(q.dot(q2).abs() > 1.0 - 1e-12);
    }

    #[test]
    fn eigenvalues_of_diagonal_rotated() {
        let q = Quat::from_axis_angle(V3::new(1.0, 2.0, 3.0), 0.7);
        let r = q.to_mat3();
        let d = M3 {
            cols: [V3::X * 1.0, V3::Y * 2.0, V3::Z * 5.0],
        };
        let a = r.mul_mat(&d).mul_mat(&r.transpose());
        let e = a.sym_eigenvalues();
        assert!(
            (e[0] - 1.0).abs() < 1e-9 && (e[1] - 2.0).abs() < 1e-9 && (e[2] - 5.0).abs() < 1e-9
        );
    }
}
