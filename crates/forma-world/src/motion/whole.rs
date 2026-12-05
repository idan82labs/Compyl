//! Whole-body dynamics pass: makes the *realized* motion (forward kinematics of every
//! segment, swinging limbs included) obey the centroidal equations the motion lint checks.
//!
//! * [`body_kin`]: mass-weighted centre of mass and centroidal angular momentum of a posed
//!   track (point-mass segments plus slender-cylinder rotational inertia, R3 §5.1), with
//!   central differences at the internal rate.
//! * [`zmp_track`]: the horizontal centre of mass whose zero-moment point follows a target.
//!   With the realized height `c_z`, vertical acceleration `c̈_z` and angular-momentum rate
//!   `L̇` measured on the current track, the ZMP of a centre-of-mass path is linear in it:
//!   `p = c − (c_z − z_g)·c̈/(c̈_z + g) ∓ L̇/(m(c̈_z + g))` (R3 §5.2). Discretised with the same
//!   central second difference the lint uses, the path whose ZMP best matches the target
//!   (least squares, all ZMP equations of every contact sample touching the run, plus a weak
//!   pull towards the planned path) is the solution of a banded linear system. Fixed samples
//!   around a run (flight arcs, seated phases, the clip ends) enter as known values, so
//!   positions and velocities join them without jumps.
//! * [`place`]: puts the pelvis where the realized centre of mass hits a target
//!   (horizontally at a given ischial height, or in 3D), with given joint channels held
//!   (joint-space swing legs), by a secant fixed-point iteration.

use crate::math::{Pose, Quat, V3};
use crate::skeleton::{PoseFrame, Skeleton};

use super::body::Rig;
use super::ik::{solve, Posture, Roll, Solved};

/// Centre of mass, its vertical acceleration and the centroidal angular-momentum rate of
/// a track of ground-frame joint poses sampled every `dt` seconds.
pub(crate) struct BodyKin {
    pub com: Vec<V3>,
    pub acc: Vec<V3>,
    pub ldot: Vec<V3>,
}

fn d1(x: &[V3], dt: f64) -> Vec<V3> {
    let n = x.len();
    (0..n)
        .map(|s| match n {
            0 | 1 => V3::ZERO,
            2 => (x[1] - x[0]) / dt,
            _ if s == 0 => (x[0] * -3.0 + x[1] * 4.0 - x[2]) / (2.0 * dt),
            _ if s == n - 1 => (x[n - 1] * 3.0 - x[n - 2] * 4.0 + x[n - 3]) / (2.0 * dt),
            _ => (x[s + 1] - x[s - 1]) / (2.0 * dt),
        })
        .collect()
}

fn d2(x: &[V3], dt: f64) -> Vec<V3> {
    let n = x.len();
    if n < 3 {
        return vec![V3::ZERO; n];
    }
    let mut a: Vec<V3> = (0..n)
        .map(|s| {
            if s == 0 || s == n - 1 {
                V3::ZERO
            } else {
                (x[s + 1] - x[s] * 2.0 + x[s - 1]) / (dt * dt)
            }
        })
        .collect();
    a[0] = a[1];
    a[n - 1] = a[n - 2];
    a
}

/// Kinematics of a posed track (`worlds[k][j]` = pose of joint `j` at sample `k`).
pub(crate) fn body_kin(sk: &Skeleton, worlds: &[Vec<Pose>], dt: f64) -> BodyKin {
    let segs: Vec<usize> = (0..sk.joints.len())
        .filter(|&j| sk.joints[j].mass > 0.0)
        .collect();
    let mass: f64 = segs
        .iter()
        .map(|&j| sk.joints[j].mass)
        .sum::<f64>()
        .max(1e-9);
    let n = worlds.len();
    let seg_c: Vec<Vec<V3>> = segs
        .iter()
        .map(|&j| {
            worlds
                .iter()
                .map(|w| w[j].transform_point(sk.joints[j].com_local))
                .collect()
        })
        .collect();
    let com: Vec<V3> = (0..n)
        .map(|k| {
            let mut c = V3::ZERO;
            for (i, &j) in segs.iter().enumerate() {
                c += seg_c[i][k] * sk.joints[j].mass;
            }
            c / mass
        })
        .collect();
    let vcom = d1(&com, dt);
    let acc = d2(&com, dt);
    let seg_v: Vec<Vec<V3>> = seg_c.iter().map(|c| d1(c, dt)).collect();
    let omega: Vec<Vec<V3>> = segs
        .iter()
        .map(|&j| {
            (0..n)
                .map(|k| {
                    if n < 2 {
                        return V3::ZERO;
                    }
                    let (a, b, h) = if k == 0 {
                        (0, 1, dt)
                    } else if k == n - 1 {
                        (n - 2, n - 1, dt)
                    } else {
                        (k - 1, k + 1, 2.0 * dt)
                    };
                    let mut d = worlds[b][j].rotation * worlds[a][j].rotation.inverse();
                    if d.w < 0.0 {
                        d = -d;
                    }
                    d.to_scaled_axis() / h
                })
                .collect()
        })
        .collect();
    let l: Vec<V3> = (0..n)
        .map(|k| {
            let mut l = V3::ZERO;
            for (i, &j) in segs.iter().enumerate() {
                let jt = &sk.joints[j];
                let m = jt.mass;
                l += (seg_c[i][k] - com[k]).cross(seg_v[i][k] - vcom[k]) * m;
                let r = jt.radius.max(0.0);
                let ia = 0.5 * m * r * r;
                let ip = m * (jt.length * jt.length / 12.0 + r * r / 4.0);
                let q = worlds[k][j].rotation;
                let wl = q.inverse() * omega[i][k];
                l += q * V3::new(ip * wl.x, ia * wl.y, ip * wl.z);
            }
            l
        })
        .collect();
    BodyKin {
        com,
        acc,
        ldot: d1(&l, dt),
    }
}

/// Inputs of [`zmp_track`], one entry per internal sample.
pub(crate) struct ZmpIn<'a> {
    /// Horizontal centre of mass is free at this sample.
    pub free: &'a [bool],
    /// A ZMP equation applies (the body is supported).
    pub contact: &'a [bool],
    /// Realized centre of mass (the values at fixed samples; heights everywhere).
    pub cur: &'a [V3],
    /// Planned centre of mass (the weak pull, and the origin of the solved deviations).
    pub plan: &'a [V3],
    /// Target ZMP (`z` = support-plane height).
    pub zmp: &'a [V3],
    pub acc_z: &'a [f64],
    pub ldot: &'a [V3],
    pub mass: f64,
    pub g: f64,
    pub dt: f64,
}

/// Weight of the continuity rows where a run meets a sample it does not own.
const JOIN: f64 = 1.0e4;
/// Weight of the pull towards the planned path relative to a ZMP equation (per metre).
const PULL: f64 = 0.03;

/// Horizontal centre-of-mass targets (`z` copied from `cur`).
pub(crate) fn zmp_track(inp: &ZmpIn) -> Vec<V3> {
    let n = inp.cur.len();
    let mut out: Vec<V3> = inp.cur.to_vec();
    let mut k = 0;
    while k < n {
        if !inp.free[k] {
            k += 1;
            continue;
        }
        let a = k;
        while k < n && inp.free[k] {
            k += 1;
        }
        let b = k - 1;
        let d = solve_run(inp, a, b);
        for (j, dj) in d.iter().enumerate() {
            let p = inp.plan[a + j];
            out[a + j] = V3::new(p.x + dj[0], p.y + dj[1], inp.cur[a + j].z);
        }
    }
    out
}

/// Mirror an index into `[0, n)` (zero velocity at the clip ends).
fn mirror(k: i64, n: usize) -> usize {
    let last = n as i64 - 1;
    let k = if k < 0 { -k } else { k };
    let k = if k > last { 2 * last - k } else { k };
    k.clamp(0, last) as usize
}

fn solve_run(inp: &ZmpIn, a: usize, b: usize) -> Vec<[f64; 2]> {
    let n = inp.cur.len();
    let nu = b - a + 1;
    // Normal equations, upper band: m[i][d] = A(i, i + d).
    let mut m = vec![[0.0f64; 3]; nu];
    let mut rhs = vec![[0.0f64; 2]; nu];
    let mut add_row = |coef: &[(usize, f64)], r: [f64; 2], w: f64| {
        for &(i, ci) in coef {
            for &(j, cj) in coef {
                if j >= i {
                    m[i][j - i] += w * w * ci * cj;
                }
            }
            rhs[i][0] += w * w * ci * r[0];
            rhs[i][1] += w * w * ci * r[1];
        }
    };
    let lo = a.saturating_sub(1);
    let hi = (b + 1).min(n - 1);
    for k in lo..=hi {
        if !inp.contact[k] {
            continue;
        }
        let h = (inp.cur[k].z - inp.zmp[k].z).max(0.05);
        let wz = ((inp.acc_z[k] + inp.g) / h).max(0.05 * inp.g / h);
        let c1 = 1.0 / (wz * inp.dt * inp.dt);
        let fz = inp.mass * (inp.acc_z[k] + inp.g).max(0.05 * inp.g);
        let q = [
            inp.zmp[k].x + inp.ldot[k].y / fz,
            inp.zmp[k].y - inp.ldot[k].x / fz,
        ];
        // Coefficients on samples k−1, k, k+1 (mirrored at the clip ends).
        let refs = [
            (mirror(k as i64 - 1, n), -c1),
            (k, 1.0 + 2.0 * c1),
            (mirror(k as i64 + 1, n), -c1),
        ];
        let mut coef: Vec<(usize, f64)> = Vec::with_capacity(3);
        let mut r = q;
        for (idx, c) in refs {
            if idx >= a && idx <= b {
                let j = idx - a;
                match coef.iter_mut().find(|e| e.0 == j) {
                    Some(e) => e.1 += c,
                    None => coef.push((j, c)),
                }
                // Unknowns are deviations from the plan.
                r[0] -= c * inp.plan[idx].x;
                r[1] -= c * inp.plan[idx].y;
            } else {
                r[0] -= c * inp.cur[idx].x;
                r[1] -= c * inp.cur[idx].y;
            }
        }
        if !coef.is_empty() {
            add_row(&coef, r, 1.0);
        }
    }
    for j in 0..nu {
        add_row(&[(j, 1.0)], [0.0, 0.0], PULL);
    }
    // Where the run meets a sample it does not own (flight, or a segment that is not COM
    // driven), the deviation joins that sample's deviation with zero slope, so the COM keeps
    // position and velocity continuity across the hand-off.
    let dev = |i: usize| [inp.cur[i].x - inp.plan[i].x, inp.cur[i].y - inp.plan[i].y];
    if a > 0 {
        let d = dev(a - 1);
        add_row(&[(0, 1.0)], d, JOIN);
        if nu > 1 {
            add_row(&[(1, 1.0)], d, JOIN);
        }
    }
    if b + 1 < n {
        let d = dev(b + 1);
        add_row(&[(nu - 1, 1.0)], d, JOIN);
        if nu > 1 {
            add_row(&[(nu - 2, 1.0)], d, JOIN);
        }
    }
    band_solve(&mut m, &mut rhs);
    rhs
}

/// Solve `A x = b` in place for a symmetric positive-definite matrix of half-bandwidth 2
/// stored as its upper band (`m[i][d] = A(i, i + d)`); `b` holds two right-hand sides.
#[expect(
    clippy::needless_range_loop,
    reason = "banded triangular solves index across rows"
)]
fn band_solve(m: &mut [[f64; 3]], b: &mut [[f64; 2]]) {
    let n = m.len();
    // Cholesky A = UᵀU, U upper with the same band, stored in place.
    for i in 0..n {
        let mut s = m[i][0];
        for k in i.saturating_sub(2)..i {
            let u = m[k][i - k];
            s -= u * u;
        }
        let uii = s.max(1e-300).sqrt();
        m[i][0] = uii;
        for d in 1..=2 {
            let j = i + d;
            if j >= n {
                break;
            }
            let mut s = m[i][d];
            for k in j.saturating_sub(2)..i {
                s -= m[k][i - k] * m[k][j - k];
            }
            m[i][d] = s / uii;
        }
    }
    for r in 0..2 {
        for i in 0..n {
            let mut s = b[i][r];
            for k in i.saturating_sub(2)..i {
                s -= m[k][i - k] * b[k][r];
            }
            b[i][r] = s / m[i][0];
        }
        for i in (0..n).rev() {
            let mut s = b[i][r];
            for d in 1..=2 {
                if i + d < n {
                    s -= m[i][d] * b[i + d][r];
                }
            }
            b[i][r] = s / m[i][0];
        }
    }
}

/// Smoothest curve that stays at or below `f` (to within 1e-6 of its depth) and as close to
/// it as smoothness allows: minimises `Σ τ⁴·(d″)² + Σ w_k (d_k − f_k)²` with `w_k = 1` where
/// `d ≤ f` and `w_k = 10⁶` where `d` would rise above `f` (active-set iteration; banded
/// solve). `τ` is the time scale (s) below which the curve does not follow `f`.
pub(crate) fn smooth_below(f: &[f64], tau: f64, dt: f64) -> Vec<f64> {
    let n = f.len();
    if n < 3 {
        return f.to_vec();
    }
    let lam = (tau / dt).powi(4);
    let mut w = vec![1.0f64; n];
    let mut d = f.to_vec();
    for _ in 0..40 {
        let mut m = vec![[0.0f64; 3]; n];
        let mut b = vec![[0.0f64; 2]; n];
        for k in 0..n {
            m[k][0] += w[k];
            b[k][0] += w[k] * f[k];
        }
        // Second differences d[k-1] − 2 d[k] + d[k+1] for interior k.
        for k in 1..n - 1 {
            let idx = [k - 1, k, k + 1];
            let c = [1.0, -2.0, 1.0];
            for (a, &i) in idx.iter().enumerate() {
                for (bb, &j) in idx.iter().enumerate() {
                    if j >= i {
                        m[i][j - i] += lam * c[a] * c[bb];
                    }
                }
            }
        }
        band_solve(&mut m, &mut b);
        // Active set: penalised where the curve rises above `f` (a penalised sample sits a
        // hair above `f` while the constraint pushes; it is released once it would not).
        let mut changed = false;
        for k in 0..n {
            d[k] = b[k][0];
            let act = if w[k] > 1.0 {
                d[k] > f[k] - 1e-12
            } else {
                d[k] > f[k] + 1e-9
            };
            if act != (w[k] > 1.0) {
                w[k] = if act { 1e6 } else { 1.0 };
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    d
}

/// Knee flexion at toe-off in level walking, rad (R3 §3.4 gait norms: ≈35–40°).
pub(crate) const KNEE_TOE_OFF: f64 = 38.0 * std::f64::consts::PI / 180.0;
/// Largest heel-off roll, rad.
const ROLL_MAX: f64 = 75.0 * std::f64::consts::PI / 180.0;

/// Knee flexion (rad) of a two-bone leg whose hip and ankle are `d` apart.
fn knee_of(a: f64, b: f64, d: f64) -> f64 {
    let c = ((a * a + b * b - d * d) / (2.0 * a * b)).clamp(-1.0, 1.0);
    std::f64::consts::PI - c.acos()
}

/// Roll angle (rad, heel up) of a rolling stance foot for a hip at `hip`: the knee flexes
/// from its flat-foot value at heel-off to [`KNEE_TOE_OFF`] at lift-off along a smoothstep
/// (pre-swing knee flexion, R3 §3.4), so the leg is never stretched while the body moves
/// over the planted toes. At heel-off the roll and its rate are zero.
pub(crate) fn roll_angle(rig: &Rig, side: usize, hip: V3, rl: &Roll) -> f64 {
    let leg = &rig.legs[side];
    let fis = rig.feet[side].foot_in_sole;
    let ankle = |phi: f64| -> V3 {
        let q = Quat::from_axis_angle(rl.axis, -phi);
        let sole = Pose::from_parts(
            rl.pivot + q * (rl.flat.translation - rl.pivot),
            (q * rl.flat.rotation).normalize(),
        );
        (sole * fis).translation
    };
    let k_flat = knee_of(leg.a, leg.b, (hip - ankle(0.0)).length());
    let w = super::com::smoothstep(rl.u);
    let k_want = k_flat * (1.0 - w) + KNEE_TOE_OFF.max(k_flat) * w;
    if k_want <= k_flat + 1e-9 {
        return 0.0;
    }
    let g = |phi: f64| knee_of(leg.a, leg.b, (hip - ankle(phi)).length()) - k_want;
    // Smallest roll reaching the wanted flexion (the flexion peaks once the ankle passes the
    // hip–pivot line); the roll of largest flexion when none reaches it.
    let steps = 30;
    let mut best = (f64::NEG_INFINITY, 0.0);
    let mut bracket = None;
    for i in 1..=steps {
        let phi = ROLL_MAX * i as f64 / steps as f64;
        let v = g(phi);
        if v > best.0 {
            best = (v, phi);
        }
        if v >= 0.0 {
            bracket = Some((ROLL_MAX * (i - 1) as f64 / steps as f64, phi));
            break;
        }
    }
    let Some((mut lo, mut hi)) = bracket else {
        return best.1;
    };
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if g(mid) < 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// How the pelvis is fitted to a centre-of-mass target.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Fit {
    /// Ischial height fixed; the horizontal centre of mass matches.
    Xy(f64),
    /// The whole centre of mass matches.
    Xyz,
}

/// Solve `posture` with `keep` channels held and the realized centre of mass on `target`.
/// Starts from `posture.isch`; leaves the final ischial point there.
pub(crate) fn place(
    rig: &Rig,
    p: &mut Posture,
    target: V3,
    fit: Fit,
    keep: &[(usize, Quat)],
) -> Solved {
    let pose = |p: &Posture| -> Solved {
        let mut s = solve(rig, p);
        if !keep.is_empty() {
            for &(j, q) in keep {
                s.rot[j] = q;
            }
            let mut loc = vec![V3::ZERO; s.rot.len()];
            loc[rig.hips] = s.loc;
            let fr = PoseFrame {
                root: rig.root_g,
                loc,
                rot: s.rot.clone(),
            };
            s.world = rig.sk.fk(&fr);
            s.com = rig.sk.com(&s.world);
        }
        s
    };
    if let Fit::Xy(z) = fit {
        p.isch.z = z;
    }
    let err_of = |s: &Solved| {
        let mut e = target - s.com;
        if matches!(fit, Fit::Xy(_)) {
            e.z = 0.0;
        }
        e
    };
    let mut prev: Option<(V3, V3)> = None;
    let mut gain = 0.8;
    let mut best: Option<(f64, Solved, V3)> = None;
    for _ in 0..30 {
        let s = pose(p);
        let e = err_of(&s);
        let el = e.length();
        if best.as_ref().is_none_or(|b| el < b.0) {
            best = Some((el, s.clone(), p.isch));
        }
        if el < 1e-9 {
            return s;
        }
        if let Some((pi, pc)) = prev {
            let di = p.isch - pi;
            let dc = s.com - pc;
            let dd = di.length_squared();
            if dd > 1e-20 {
                gain = (dc.dot(di) / dd).clamp(0.2, 1.5);
            }
        }
        prev = Some((p.isch, s.com));
        p.isch += e / gain;
    }
    match best {
        Some((_, s, isch)) => {
            p.isch = isch;
            s
        }
        None => pose(p),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn band_solver_matches_dense() {
        // Pentadiagonal SPD matrix, two right-hand sides.
        let n = 7;
        let mut a = vec![vec![0.0; n]; n];
        for i in 0..n {
            a[i][i] = 6.0 + i as f64 * 0.1;
            if i + 1 < n {
                a[i][i + 1] = -2.0;
                a[i + 1][i] = -2.0;
            }
            if i + 2 < n {
                a[i][i + 2] = 0.5;
                a[i + 2][i] = 0.5;
            }
        }
        let x: Vec<[f64; 2]> = (0..n)
            .map(|i| [i as f64 * 0.3 - 1.0, (i as f64).sin()])
            .collect();
        let mut b = vec![[0.0; 2]; n];
        for i in 0..n {
            for j in 0..n {
                b[i][0] += a[i][j] * x[j][0];
                b[i][1] += a[i][j] * x[j][1];
            }
        }
        let mut m: Vec<[f64; 3]> = (0..n)
            .map(|i| {
                [
                    a[i][i],
                    if i + 1 < n { a[i][i + 1] } else { 0.0 },
                    if i + 2 < n { a[i][i + 2] } else { 0.0 },
                ]
            })
            .collect();
        band_solve(&mut m, &mut b);
        for i in 0..n {
            assert!((b[i][0] - x[i][0]).abs() < 1e-12 && (b[i][1] - x[i][1]).abs() < 1e-12);
        }
    }

    #[test]
    fn zmp_track_reproduces_the_lipm() {
        // Constant height, no angular momentum: the solved path's ZMP equals the target.
        let n = 400;
        let dt = 1.0 / 120.0;
        let g = 9.81;
        let zc = 0.9;
        let zmp: Vec<V3> = (0..n)
            .map(|k| {
                let t = k as f64 * dt;
                V3::new(0.3 * (t / (n as f64 * dt)), 0.05 * (6.0 * t).sin(), 0.0)
            })
            .collect();
        let cur: Vec<V3> = (0..n).map(|_| V3::new(0.0, 0.0, zc)).collect();
        let free = vec![true; n];
        let contact = vec![true; n];
        let acc_z = vec![0.0; n];
        let ldot = vec![V3::ZERO; n];
        let plan = cur.clone();
        let x = zmp_track(&ZmpIn {
            free: &free,
            contact: &contact,
            cur: &cur,
            plan: &plan,
            zmp: &zmp,
            acc_z: &acc_z,
            ldot: &ldot,
            mass: 70.0,
            g,
            dt,
        });
        let mut worst: f64 = 0.0;
        for k in 20..n - 20 {
            let a = (x[k + 1] - x[k] * 2.0 + x[k - 1]) / (dt * dt);
            let p = x[k] - a * (zc / g);
            worst = worst.max(((p - zmp[k]) * V3::new(1.0, 1.0, 0.0)).length());
        }
        assert!(worst < 0.01, "ZMP error {worst}");
    }
}
