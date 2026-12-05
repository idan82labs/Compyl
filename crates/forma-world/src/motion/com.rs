//! Centre-of-mass planning (R3 §2.3 step 5, §2.4c).
//!
//! * [`Dcm`]: divergent-component-of-motion / capture-point plan of the linear inverted
//!   pendulum, `ω = sqrt(g / z_c)` from the declared gravity. The virtual repellent point
//!   (VRP, the ZMP of the LIPM) is piecewise linear through footstep points (continuous double
//!   support); the DCM comes from the exact backward recursion and the CoM from the exact
//!   closed-form forward solution, so `ẍ = ω²(x − r)` holds analytically and the ZMP is the
//!   planned VRP.
//! * Ballistic flight `c(t) = c0 + v0 t + ½ g t²`, constant-acceleration pushes and
//!   landings, and minimum-jerk / quintic transitions.

use crate::math::V3;

/// Minimum-jerk time scaling `10u³ − 15u⁴ + 6u⁵`.
pub fn minjerk(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
}

/// Derivative of [`minjerk`] with respect to `u`.
pub fn minjerk_d(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    30.0 * u * u * (1.0 - u) * (1.0 - u)
}

/// `3u² − 2u³`.
pub fn smoothstep(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// Swing lift profile `64 u³ (1 − u)³`, peak 1 at `u = ½`.
pub fn bump(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    let v = u * (1.0 - u);
    64.0 * v * v * v
}

/// Quintic with position, velocity and acceleration boundary values.
#[derive(Clone, Copy, Debug)]
pub struct Quintic {
    pub dur: f64,
    c: [V3; 6],
}

impl Quintic {
    pub fn new(p0: V3, v0: V3, a0: V3, p1: V3, v1: V3, a1: V3, dur: f64) -> Self {
        let t = dur.max(1e-6);
        let (t2, t3, t4, t5) = (t * t, t * t * t, t.powi(4), t.powi(5));
        let c0 = p0;
        let c1 = v0;
        let c2 = a0 * 0.5;
        let c3 = (p1 * 20.0 - p0 * 20.0 - (v1 * 8.0 + v0 * 12.0) * t - (a0 * 3.0 - a1) * t2)
            / (2.0 * t3);
        let c4 = (p0 * 30.0 - p1 * 30.0 + (v1 * 14.0 + v0 * 16.0) * t + (a0 * 3.0 - a1 * 2.0) * t2)
            / (2.0 * t4);
        let c5 = (p1 * 12.0 - p0 * 12.0 - (v1 * 6.0 + v0 * 6.0) * t - (a0 - a1) * t2) / (2.0 * t5);
        Self {
            dur: t,
            c: [c0, c1, c2, c3, c4, c5],
        }
    }
    /// Rest-to-rest-style transition with given end velocities and zero accelerations.
    pub fn pv(p0: V3, v0: V3, p1: V3, v1: V3, dur: f64) -> Self {
        Self::new(p0, v0, V3::ZERO, p1, v1, V3::ZERO, dur)
    }
    pub fn eval(&self, t: f64) -> (V3, V3, V3) {
        let t = t.clamp(0.0, self.dur);
        let c = &self.c;
        let p = c[0] + (c[1] + (c[2] + (c[3] + (c[4] + c[5] * t) * t) * t) * t) * t;
        let v = c[1] + (c[2] * 2.0 + (c[3] * 3.0 + (c[4] * 4.0 + c[5] * 5.0 * t) * t) * t) * t;
        let a = c[2] * 2.0 + (c[3] * 6.0 + (c[4] * 12.0 + c[5] * 20.0 * t) * t) * t;
        (p, v, a)
    }
    /// Largest acceleration magnitude over the segment (sampled).
    pub fn max_acc(&self) -> f64 {
        (0..=40)
            .map(|i| self.eval(self.dur * i as f64 / 40.0).2.length())
            .fold(0.0, f64::max)
    }
}

/// LIPM DCM plan through a piecewise-linear VRP (horizontal components only; `z` ignored).
#[derive(Clone, Debug)]
pub struct Dcm {
    pub omega: f64,
    t: Vec<f64>,
    r: Vec<V3>,
    xi: Vec<V3>,
    x: Vec<V3>,
}

fn flat(v: V3) -> V3 {
    V3::new(v.x, v.y, 0.0)
}

impl Dcm {
    /// Plan with VRP knots `(t_k, r_k)` (strictly increasing times). The DCM ends on the last
    /// VRP. The CoM starts at `x0` with velocity `v0`. When `fix_start` is set, the first two
    /// knots form a hold whose (shared) VRP value is solved so that `ξ(0) = x0 + v0/ω`
    /// exactly: the plan starts from the given state without a velocity jump.
    pub fn new(omega: f64, t: Vec<f64>, mut r: Vec<V3>, x0: V3, v0: V3, fix_start: bool) -> Self {
        let r_len = r.len();
        for v in r.iter_mut() {
            *v = flat(*v);
        }
        let x0 = flat(x0);
        let v0 = flat(v0);
        if fix_start && r_len >= 3 {
            let target = x0 + v0 / omega;
            let xi0 = |r0: V3, r: &mut Vec<V3>| {
                r[0] = r0;
                r[1] = r0;
                Self::backward(omega, &t, r)[0]
            };
            let beta = xi0(V3::ZERO, &mut r);
            let alpha = xi0(V3::X, &mut r).x - beta.x;
            let r0 = if alpha.abs() > 1e-9 {
                (target - beta) / alpha
            } else {
                x0
            };
            r[0] = flat(r0);
            r[1] = flat(r0);
        }
        let xi = Self::backward(omega, &t, &r);
        let mut x = vec![x0; t.len()];
        for k in 0..t.len().saturating_sub(1) {
            x[k + 1] = Self::piece(omega, &t, &r, &xi, &x, k, t[k + 1]).0;
        }
        Self { omega, t, r, xi, x }
    }

    fn backward(omega: f64, t: &[f64], r: &[V3]) -> Vec<V3> {
        let m = t.len();
        let mut xi = vec![V3::ZERO; m];
        if m == 0 {
            return xi;
        }
        xi[m - 1] = r[m - 1];
        for k in (0..m - 1).rev() {
            let d = (t[k + 1] - t[k]).max(1e-9);
            let b = (r[k + 1] - r[k]) / d;
            let c = xi[k + 1] - r[k + 1] - b / omega;
            xi[k] = r[k] + b / omega + c * (-omega * d).exp();
        }
        xi
    }

    /// Closed-form CoM on knot interval `k` at absolute time `tt`: (x, ẋ, ẍ, r, ξ).
    fn piece(
        omega: f64,
        t: &[f64],
        r: &[V3],
        xi: &[V3],
        x: &[V3],
        k: usize,
        tt: f64,
    ) -> (V3, V3, V3, V3, V3) {
        let d = (t[k + 1] - t[k]).max(1e-9);
        let tau = (tt - t[k]).clamp(0.0, d);
        let b = (r[k + 1] - r[k]) / d;
        let c = xi[k + 1] - r[k + 1] - b / omega;
        let e_end = (omega * (tau - d)).exp();
        let e0 = (-omega * d).exp();
        let dd = x[k] - r[k] - c * 0.5 * e0;
        let e_dec = (-omega * tau).exp();
        let rr = r[k] + b * tau;
        let xx = rr + c * 0.5 * e_end + dd * e_dec;
        let v = b + c * (0.5 * omega) * e_end - dd * (omega * e_dec);
        let a = (xx - rr) * (omega * omega);
        let xi_t = rr + b / omega + c * e_end;
        (xx, v, a, rr, xi_t)
    }

    /// CoM position, velocity, acceleration and VRP at time `tt` (clamped to the plan; after
    /// the last knot the CoM converges on the final VRP).
    pub fn eval(&self, tt: f64) -> (V3, V3, V3, V3) {
        let m = self.t.len();
        if m == 0 {
            return (V3::ZERO, V3::ZERO, V3::ZERO, V3::ZERO);
        }
        if m == 1 || tt <= self.t[0] {
            if m == 1 {
                return (self.x[0], V3::ZERO, V3::ZERO, self.r[0]);
            }
            let p = Self::piece(
                self.omega, &self.t, &self.r, &self.xi, &self.x, 0, self.t[0],
            );
            return (p.0, p.1, p.2, p.3);
        }
        if tt >= self.t[m - 1] {
            let rf = self.r[m - 1];
            let tau = tt - self.t[m - 1];
            let e = (-self.omega * tau).exp();
            let x0 = self.x[m - 1];
            let x = rf + (x0 - rf) * e;
            let v = (x0 - rf) * (-self.omega * e);
            let a = (x0 - rf) * (self.omega * self.omega * e);
            return (x, v, a, rf);
        }
        let k = match self.t.binary_search_by(|v| v.total_cmp(&tt)) {
            Ok(i) => i.min(m - 2),
            Err(i) => (i - 1).min(m - 2),
        };
        let p = Self::piece(self.omega, &self.t, &self.r, &self.xi, &self.x, k, tt);
        (p.0, p.1, p.2, p.3)
    }

    /// The VRP knots (for diagnostics and the support check).
    pub fn knots(&self) -> (&[f64], &[V3]) {
        (&self.t, &self.r)
    }
}

/// Ballistic flight under gravity `g` (ground frame): `c(t) = c0 + v0 t + ½ g t²`.
pub fn ballistic(c0: V3, v0: V3, g: V3, t: f64) -> (V3, V3, V3) {
    (c0 + v0 * t + g * (0.5 * t * t), v0 + g * t, g)
}

/// Flight time minimizing the take-off speed for a CoM displacement `d` under `g`:
/// `T = sqrt(2|d| / |g|)`, and the take-off velocity `v0 = d/T − ½ g T`.
pub fn min_speed_flight(d: V3, g: V3) -> (f64, V3) {
    let t = (2.0 * d.length() / g.length()).sqrt().max(1e-3);
    (t, d / t - g * (0.5 * t))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dcm_is_lipm_and_starts_at_rest() {
        let w = (9.81f64 / 0.9).sqrt();
        let t = vec![0.0, 0.4, 0.7, 1.2, 1.4, 2.5];
        let r = vec![
            V3::ZERO,
            V3::ZERO,
            V3::new(0.0, 0.05, 0.0),
            V3::new(0.1, 0.05, 0.0),
            V3::new(0.3, -0.05, 0.0),
            V3::new(0.3, 0.0, 0.0),
        ];
        let d = Dcm::new(w, t, r, V3::new(0.0, 0.0, 0.0), V3::ZERO, true);
        let (x, v, _, _) = d.eval(0.0);
        assert!(x.length() < 1e-12 && v.length() < 1e-9, "{x:?} {v:?}");
        // ẍ = ω²(x − r) by finite differences.
        let h = 1e-4;
        for i in 1..240 {
            let tt = i as f64 * 0.01;
            let (x, _, _, r) = d.eval(tt);
            let a = (d.eval(tt + h).0 - x * 2.0 + d.eval(tt - h).0) / (h * h);
            let want = (x - r) * (w * w);
            assert!((a - want).length() < 1e-3, "t {tt}: {a:?} vs {want:?}");
        }
    }

    #[test]
    fn quintic_hits_its_ends() {
        let q = Quintic::new(
            V3::ZERO,
            V3::X,
            V3::ZERO,
            V3::new(1.0, 2.0, 0.0),
            V3::ZERO,
            V3::Y,
            1.3,
        );
        let (p, v, a) = q.eval(0.0);
        assert!(p.length() < 1e-12 && (v - V3::X).length() < 1e-12 && a.length() < 1e-12);
        let (p, v, a) = q.eval(1.3);
        assert!((p - V3::new(1.0, 2.0, 0.0)).length() < 1e-9);
        assert!(v.length() < 1e-9 && (a - V3::Y).length() < 1e-9);
    }
}
