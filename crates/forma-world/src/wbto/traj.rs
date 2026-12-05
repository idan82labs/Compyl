//! The motion as key frames on the articulated model, the lint's interpolation of those keys
//! to its internal track, and the lint's finite-difference states — with their derivatives.
//!
//! **Decision variables are the clip's own keys.** A key holds the base pose and the relative
//! rotation of every model body ([`Keys`]). The internal samples (`k = ceil(120/fps)` per
//! frame, the lint's rate) are produced exactly as the lint produces them from a clip
//! (`lint::kin::interp_frame`): uniform Catmull–Rom for the base translation, the
//! Barry–Goldman slerp pyramid for rotations, quadratic / geodesic extrapolation past the
//! ends. Both maps are equivariant (affine for translations, left-invariant for rotations), so
//! interpolating the model's base pose and joint rotations directly gives the same track as
//! interpolating the clip's pose-bone channels when every other channel is constant — which is
//! how [`Keys::to_clip`] writes the result. Velocities and accelerations are then the very
//! finite differences of `idyn::state::from_track` (planned path): central differences of the
//! base position, quaternion central differences for angular velocities, central differences
//! of the local angular velocities for angular accelerations. The dynamics the optimiser
//! constrains are therefore bit-for-bit the dynamics `idyn::analyze` and the lint compute on
//! the output clip; sampling introduces no residual of its own.
//!
//! Channels: channel 0 is the base's world rotation (dofs 3..6), channel `b ≥ 1` the relative
//! rotation of model body `b` (dofs `dof_adr..dof_adr+3`); the base translation has dofs 0..3.
//! Tangent perturbations are right-multiplied (`R ← R·exp(δ)`), MuJoCo's qvel convention.

use crate::idyn::model::{get_quat, put_quat, Model};
use crate::lint::kin::{self, catmull_rom, slerp_ext, spherical_cr};
use crate::math::{Pose, Quat, V3};
use crate::skeleton::{MotionClip, PoseFrame, Skeleton};
use crate::{Result, WorldError};

/// Key frames of a motion on a model.
#[derive(Clone, Debug)]
pub struct Keys {
    pub fps: f64,
    /// Internal samples per key interval.
    pub k: usize,
    /// Internal time step, s.
    pub dt: f64,
    /// Base translation per key (world).
    pub pos: Vec<V3>,
    /// Rotation per channel per key: `rot[c][f]`.
    pub rot: Vec<Vec<Quat>>,
}

/// The internal track of a [`Keys`]: positions per sample.
#[derive(Clone, Debug)]
pub struct Samples {
    pub pos: Vec<V3>,
    pub rot: Vec<Vec<Quat>>,
}

/// First dof of a channel.
pub fn chan_dof(model: &Model, c: usize) -> usize {
    if c == 0 {
        3
    } else {
        model.bodies[c].dof_adr
    }
}

/// Exponential map of a rotation vector.
pub fn exp3(w: V3) -> Quat {
    Quat::from_scaled_axis(w)
}

/// Logarithm (rotation vector) of the shortest-arc representative. Uses `atan2`, so it is
/// accurate (and smooth) for small angles, unlike the `acos`-based `to_scaled_axis`, whose
/// absolute error of ~1e-8 rad would swamp finite differences.
pub fn log3(q: Quat) -> V3 {
    let q = if q.w < 0.0 { -q } else { q };
    let v = V3::new(q.x, q.y, q.z);
    let s = v.length();
    let k = if s < 1e-12 {
        2.0 / q.w.max(1e-300)
    } else {
        2.0 * s.atan2(q.w) / s
    };
    v * k
}

/// [`slerp_ext`] with the accurate logarithm (same function, smooth for differencing).
fn slerp_ext_smooth(a: Quat, b: Quat, t: f64) -> Quat {
    (a * exp3(log3(a.inverse() * b) * t)).normalize()
}

/// [`spherical_cr`] with [`slerp_ext_smooth`].
fn spherical_cr_smooth(q0: Quat, q1: Quat, q2: Quat, q3: Quat, t: f64) -> Quat {
    let a1 = slerp_ext_smooth(q0, q1, t + 1.0);
    let a2 = slerp_ext_smooth(q1, q2, t);
    let a3 = slerp_ext_smooth(q2, q3, t - 1.0);
    let b1 = slerp_ext_smooth(a1, a2, (t + 1.0) / 2.0);
    let b2 = slerp_ext_smooth(a2, a3, t / 2.0);
    slerp_ext_smooth(b1, b2, t)
}

impl Keys {
    pub fn len(&self) -> usize {
        self.pos.len()
    }
    pub fn is_empty(&self) -> bool {
        self.pos.is_empty()
    }
    /// Number of internal samples.
    pub fn samples(&self) -> usize {
        if self.pos.is_empty() {
            0
        } else {
            (self.pos.len() - 1) * self.k + 1
        }
    }

    /// Keys of a clip: the lint's mapping from skeleton world poses to model coordinates
    /// (`idyn::state::from_track` applied to the clip frames).
    pub fn from_clip(model: &Model, sk: &Skeleton, clip: &MotionClip, hz: f64) -> Self {
        let k = kin::upsample_factor(clip.fps, hz);
        let nb = model.bodies.len();
        let mut pos = Vec::with_capacity(clip.frames.len());
        let mut rot = vec![Vec::with_capacity(clip.frames.len()); nb];
        for fr in &clip.frames {
            let w = sk.fk(fr);
            let base = w[model.base_joint];
            pos.push(base.translation);
            rot[0].push(base.rotation.normalize());
            for (b, body) in model.bodies.iter().enumerate().skip(1) {
                let pj = model.bodies[body.parent.unwrap_or(0)].joint;
                let r = body.rest.rotation.inverse()
                    * w[pj].rotation.inverse()
                    * w[body.joint].rotation;
                rot[b].push(positive(r.normalize()));
            }
        }
        Keys {
            fps: clip.fps,
            k,
            dt: 1.0 / (clip.fps * k as f64),
            pos,
            rot,
        }
    }

    /// Generalised position of key `f` (MuJoCo layout).
    pub fn q(&self, model: &Model, f: usize) -> Vec<f64> {
        q_of(model, self.pos[f], |c| self.rot[c][f])
    }

    /// Apply a tangent step (`nv` per key, key-major).
    pub fn retract(&mut self, model: &Model, step: &[f64]) {
        let nv = model.nv;
        for f in 0..self.len() {
            let d = &step[f * nv..(f + 1) * nv];
            self.pos[f] += V3::new(d[0], d[1], d[2]);
            for c in 0..self.rot.len() {
                let a = chan_dof(model, c);
                let w = V3::new(d[a], d[a + 1], d[a + 2]);
                self.rot[c][f] = positive((self.rot[c][f] * exp3(w)).normalize());
            }
        }
    }

    /// Internal samples, exactly as the lint resamples a clip.
    pub fn interpolate(&self) -> Samples {
        let n = self.samples();
        let mut pos = Vec::with_capacity(n);
        let mut rot = vec![Vec::with_capacity(n); self.rot.len()];
        for s in 0..n {
            let (f, t) = self.seg(s);
            pos.push(interp_v(&self.pos, f, t));
            for (c, r) in rot.iter_mut().enumerate() {
                r.push(interp_q(&self.rot[c], f, t));
            }
        }
        Samples { pos, rot }
    }

    /// Segment and fraction of sample `s` (the lint's `f = s / k`, `t = (s % k) / k`).
    pub fn seg(&self, s: usize) -> (usize, f64) {
        let f = s / self.k;
        let t = (s % self.k) as f64 / self.k as f64;
        (f, t)
    }

    /// Keys that sample `s` depends on (inclusive range).
    pub fn key_range(&self, s: usize) -> (usize, usize) {
        let nk = self.len();
        let (f, t) = self.seg(s);
        if t == 0.0 || nk < 2 {
            return (f.min(nk - 1), f.min(nk - 1));
        }
        let mut lo = f.saturating_sub(1);
        let mut hi = (f + 2).min(nk - 1);
        if f == 0 {
            // Extrapolated key −1 uses keys 0, 1, 2.
            hi = hi.max(2.min(nk - 1));
        }
        if f + 2 > nk - 1 {
            // Extrapolated key nk uses keys nk−1, nk−2, nk−3.
            lo = lo.min(nk.saturating_sub(3));
        }
        (lo, hi)
    }

    /// Catmull–Rom weights of the base translation of sample `s` on keys `lo..=hi`.
    pub fn pos_weights(&self, s: usize) -> Vec<(usize, f64)> {
        let nk = self.len() as isize;
        let (f, t) = self.seg(s);
        if t == 0.0 {
            return vec![(f, 1.0)];
        }
        let t2 = t * t;
        let t3 = t2 * t;
        // catmull_rom(p0..p3) = 0.5·(2p1 + (p2−p0)t + (2p0−5p1+4p2−p3)t² + (−p0+3p1−3p2+p3)t³)
        let w = [
            0.5 * (-t + 2.0 * t2 - t3),
            0.5 * (2.0 - 5.0 * t2 + 3.0 * t3),
            0.5 * (t + 4.0 * t2 - 3.0 * t3),
            0.5 * (-t2 + t3),
        ];
        let mut out: Vec<(usize, f64)> = Vec::new();
        let mut add = |i: usize, x: f64| match out.iter_mut().find(|e| e.0 == i) {
            Some(e) => e.1 += x,
            None => out.push((i, x)),
        };
        for (j, wj) in w.iter().enumerate() {
            let i = f as isize - 1 + j as isize;
            if i >= 0 && i < nk {
                add(i as usize, *wj);
                continue;
            }
            // vkey extrapolation (exact for quadratics).
            let n = nk as usize;
            let (a, b, c) = if i < 0 {
                (0, 1.min(n - 1), 2.min(n - 1))
            } else {
                (n - 1, n.saturating_sub(2), n.saturating_sub(3))
            };
            match n {
                0 | 1 => add(a, *wj),
                2 => {
                    add(a, 2.0 * wj);
                    add(b, -wj);
                }
                _ => {
                    add(a, 3.0 * wj);
                    add(b, -3.0 * wj);
                    add(c, *wj);
                }
            }
        }
        out
    }

    /// Rotation of channel `c` at sample `s` with key `f` of that channel replaced by `r`.
    ///
    /// Evaluated with the accurate logarithm: this is the function the Jacobians difference
    /// (equal to the lint's interpolation to ~1e-8 rad, but smooth).
    pub fn rot_with(&self, c: usize, s: usize, f: usize, r: Quat) -> Quat {
        let (sf, t) = self.seg(s);
        let src = &self.rot[c];
        if t == 0.0 {
            return if sf == f { r } else { src[sf] };
        }
        let n = src.len();
        let fi = sf as isize;
        let get = |i: usize| if i == f { r } else { src[i] };
        let key = |i: isize| -> Quat {
            if i >= 0 && (i as usize) < n {
                get(i as usize)
            } else if n < 2 {
                get(0)
            } else if i < 0 {
                slerp_ext_smooth(get(0), get(1), -1.0)
            } else {
                slerp_ext_smooth(get(n - 1), get(n - 2), -1.0)
            }
        };
        spherical_cr_smooth(key(fi - 1), key(fi), key(fi + 1), key(fi + 2), t)
    }

    /// Clip of these keys: the reference's root, pruned joints and non-base translations are
    /// kept; ancestors of the base are frozen at the reference's first frame and the base
    /// motion goes into the base joint's pose-bone channels, so the lint's interpolation of
    /// the clip equals [`Keys::interpolate`].
    pub fn to_clip(
        &self,
        model: &Model,
        sk: &Skeleton,
        reference: &MotionClip,
    ) -> Result<MotionClip> {
        if reference.frames.len() != self.len() {
            return Err(WorldError::Invalid(format!(
                "keys ({}) and reference frames ({}) differ",
                self.len(),
                reference.frames.len()
            )));
        }
        let base = model.base_joint;
        let f0 = &reference.frames[0];
        // Constant transform from the armature root to the base's rest frame.
        let mut anc = Vec::new();
        let mut a = sk.joints[base].parent;
        while let Some(p) = a {
            anc.push(p);
            a = sk.joints[p].parent;
        }
        let mut c = f0.root;
        for &j in anc.iter().rev() {
            c = c * sk.joints[j].rest_local * Pose::from_parts(f0.loc[j], f0.rot[j]);
        }
        c *= sk.joints[base].rest_local;
        let ci = c.inverse();
        let mut out = reference.clone();
        for (f, fr) in out.frames.iter_mut().enumerate() {
            fr.root = f0.root;
            for &j in &anc {
                fr.loc[j] = f0.loc[j];
                fr.rot[j] = f0.rot[j];
            }
            let local = ci * Pose::from_parts(self.pos[f], self.rot[0][f]);
            fr.loc[base] = local.translation;
            fr.rot[base] = local.rotation.normalize();
            for (b, body) in model.bodies.iter().enumerate().skip(1) {
                fr.rot[body.joint] = self.rot[b][f];
            }
        }
        out.fps = self.fps;
        Ok(out)
    }

    /// Clip of the internal track (one frame per internal sample, `fps·k`), same mapping.
    pub fn to_internal_clip(
        &self,
        model: &Model,
        sk: &Skeleton,
        reference: &MotionClip,
        samples: &Samples,
    ) -> Result<MotionClip> {
        let n = samples.pos.len();
        let keys = Keys {
            fps: self.fps * self.k as f64,
            k: 1,
            dt: self.dt,
            pos: samples.pos.clone(),
            rot: samples.rot.clone(),
        };
        // Reference frames for the untouched channels: the reference clip resampled.
        let mut rf = reference.clone();
        rf.frames = (0..n)
            .map(|s| {
                let (f, t) = self.seg(s);
                if t == 0.0 {
                    reference.frames[f].clone()
                } else {
                    kin::interp_frame(&reference.frames, f, t)
                }
            })
            .collect();
        rf.fps = keys.fps;
        rf.frame_start = reference.frame_start;
        let mut clip = keys.to_clip(model, sk, &rf)?;
        clip.contacts = reference
            .contacts
            .iter()
            .map(|c| crate::skeleton::ContactSpan {
                f0: c.f0 * self.k,
                f1: (c.f1 * self.k).min(n - 1),
                ..c.clone()
            })
            .collect();
        clip.phases = reference
            .phases
            .iter()
            .map(|p| crate::skeleton::Phase {
                f0: p.f0 * self.k,
                f1: (p.f1 * self.k).min(n - 1),
                ..p.clone()
            })
            .collect();
        clip.props = None;
        Ok(clip)
    }
}

/// Generalised position from a base translation and channel rotations.
pub fn q_of(model: &Model, pos: V3, rot: impl Fn(usize) -> Quat) -> Vec<f64> {
    let mut q = vec![0.0; model.nq];
    q[0..3].copy_from_slice(&[pos.x, pos.y, pos.z]);
    put_quat(&mut q[3..7], positive(rot(0)));
    for (b, body) in model.bodies.iter().enumerate().skip(1) {
        put_quat(&mut q[body.qpos_adr..body.qpos_adr + 4], positive(rot(b)));
    }
    q
}

/// Base translation and channel rotations of a generalised position.
pub fn split_q(model: &Model, q: &[f64]) -> (V3, Vec<Quat>) {
    let pos = V3::new(q[0], q[1], q[2]);
    let mut rot = Vec::with_capacity(model.bodies.len());
    rot.push(get_quat(&q[3..7]));
    for body in &model.bodies[1..] {
        rot.push(get_quat(&q[body.qpos_adr..body.qpos_adr + 4]));
    }
    (pos, rot)
}

/// Apply a tangent step to one generalised position.
pub fn retract_q(model: &Model, q: &[f64], d: &[f64]) -> Vec<f64> {
    let (mut p, mut r) = split_q(model, q);
    p += V3::new(d[0], d[1], d[2]);
    for (c, rc) in r.iter_mut().enumerate() {
        let a = chan_dof(model, c);
        *rc = (*rc * exp3(V3::new(d[a], d[a + 1], d[a + 2]))).normalize();
    }
    q_of(model, p, |c| r[c])
}

/// Positive-w representative.
pub fn positive(q: Quat) -> Quat {
    if q.w < 0.0 {
        -q
    } else {
        q
    }
}

/// The lint's translation key with quadratic extrapolation (`kin::vkey`).
fn vkey(xs: &[V3], i: isize) -> V3 {
    let n = xs.len();
    if i >= 0 && (i as usize) < n {
        return xs[i as usize];
    }
    let (a, b, c) = if i < 0 {
        (0, 1, 2)
    } else {
        (n - 1, n.saturating_sub(2), n.saturating_sub(3))
    };
    match n {
        0 | 1 => xs[a],
        2 => xs[a] * 2.0 - xs[b],
        _ => xs[a] * 3.0 - xs[b] * 3.0 + xs[c],
    }
}

/// The lint's rotation key with geodesic extrapolation (`kin::qkey`).
fn qkey(n: usize, i: isize, get: &dyn Fn(usize) -> Quat) -> Quat {
    if i >= 0 && (i as usize) < n {
        return get(i as usize);
    }
    if n < 2 {
        return get(0);
    }
    if i < 0 {
        slerp_ext(get(0), get(1), -1.0)
    } else {
        slerp_ext(get(n - 1), get(n - 2), -1.0)
    }
}

/// Translation of segment `f` at fraction `t` (the lint's `interp_frame`).
pub fn interp_v(xs: &[V3], f: usize, t: f64) -> V3 {
    if t == 0.0 {
        return xs[f];
    }
    let fi = f as isize;
    catmull_rom(
        vkey(xs, fi - 1),
        vkey(xs, fi),
        vkey(xs, fi + 1),
        vkey(xs, fi + 2),
        t,
    )
}

/// Rotation of segment `f` at fraction `t` (the lint's `interp_frame`).
pub fn interp_q(qs: &[Quat], f: usize, t: f64) -> Quat {
    interp_q_with(qs, f, t, |i| qs[i])
}

fn interp_q_with(qs: &[Quat], f: usize, t: f64, get: impl Fn(usize) -> Quat) -> Quat {
    if t == 0.0 {
        return get(f);
    }
    let n = qs.len();
    let fi = f as isize;
    let g: &dyn Fn(usize) -> Quat = &get;
    spherical_cr(
        qkey(n, fi - 1, g),
        qkey(n, fi, g),
        qkey(n, fi + 1, g),
        qkey(n, fi + 2, g),
        t,
    )
}

/// The lint's world angular velocity at index `s` of a rotation track
/// (`kin::angular_velocity`), with the accurate logarithm (for differencing).
pub fn ang_vel(r: &dyn Fn(usize) -> Quat, n: usize, s: usize, dt: f64) -> V3 {
    let w = |a: Quat, b: Quat, h: f64| log3(b * a.inverse()) / h;
    if n < 2 {
        V3::ZERO
    } else if s == 0 {
        w(r(0), r(1), dt)
    } else if s == n - 1 {
        w(r(n - 2), r(n - 1), dt)
    } else {
        w(r(s - 1), r(s + 1), 2.0 * dt)
    }
}

/// Local angular velocity `R_sᵀ ω_s`.
pub fn local_w(r: &dyn Fn(usize) -> Quat, n: usize, s: usize, dt: f64) -> V3 {
    r(s).inverse().mul_vec3(ang_vel(r, n, s, dt))
}

/// The lint's first derivative at index `s` (`kin::deriv1`) of a track given per index.
pub fn d1(x: &dyn Fn(usize) -> V3, n: usize, s: usize, dt: f64) -> V3 {
    match n {
        0 | 1 => V3::ZERO,
        2 => (x(1) - x(0)) / dt,
        _ if s == 0 => (x(0) * -3.0 + x(1) * 4.0 - x(2)) / (2.0 * dt),
        _ if s == n - 1 => (x(n - 1) * 3.0 - x(n - 2) * 4.0 + x(n - 3)) / (2.0 * dt),
        _ => (x(s + 1) - x(s - 1)) / (2.0 * dt),
    }
}

/// The lint's second derivative at index `s` (`kin::deriv2`).
pub fn d2(x: &dyn Fn(usize) -> V3, n: usize, s: usize, dt: f64) -> V3 {
    if n < 3 {
        return V3::ZERO;
    }
    let s = s.clamp(1, n - 2);
    (x(s + 1) - x(s) * 2.0 + x(s - 1)) / (dt * dt)
}

/// Local angular acceleration of a rotation track at `s` (deriv1 of local angular velocity).
pub fn local_alpha(r: &dyn Fn(usize) -> Quat, n: usize, s: usize, dt: f64) -> V3 {
    d1(&|i| local_w(r, n, i, dt), n, s, dt)
}

/// Samples whose positions enter the velocity and acceleration of sample `s`.
pub fn stencil(n: usize, s: usize) -> (usize, usize) {
    if n == 0 {
        return (0, 0);
    }
    let mut lo = s.saturating_sub(2);
    let mut hi = (s + 2).min(n - 1);
    if s == 0 {
        hi = 3.min(n - 1);
    }
    if s == n - 1 {
        lo = n.saturating_sub(4);
    }
    (lo, hi)
}

/// Generalised velocities and accelerations of a sampled track: exactly
/// `idyn::state::from_track` on the planned path.
pub fn states(model: &Model, smp: &Samples, dt: f64) -> (Vec<Vec<f64>>, Vec<Vec<f64>>) {
    let n = smp.pos.len();
    let nv = model.nv;
    let vb = kin::deriv1(&smp.pos, dt);
    let ab = kin::deriv2(&smp.pos, dt);
    let mut v = vec![vec![0.0; nv]; n];
    let mut a = vec![vec![0.0; nv]; n];
    for s in 0..n {
        v[s][0..3].copy_from_slice(&[vb[s].x, vb[s].y, vb[s].z]);
        a[s][0..3].copy_from_slice(&[ab[s].x, ab[s].y, ab[s].z]);
    }
    for (c, r) in smp.rot.iter().enumerate() {
        let w = kin::angular_velocity(r, dt);
        let wl: Vec<V3> = (0..n).map(|s| r[s].inverse().mul_vec3(w[s])).collect();
        let al = kin::deriv1(&wl, dt);
        let d = chan_dof(model, c);
        for s in 0..n {
            v[s][d..d + 3].copy_from_slice(&[wl[s].x, wl[s].y, wl[s].z]);
            a[s][d..d + 3].copy_from_slice(&[al[s].x, al[s].y, al[s].z]);
        }
    }
    (v, a)
}

/// Generalised positions of all samples.
pub fn sample_qs(model: &Model, smp: &Samples) -> Vec<Vec<f64>> {
    (0..smp.pos.len())
        .map(|s| q_of(model, smp.pos[s], |c| smp.rot[c][s]))
        .collect()
}

/// Reconstruct a frame for skeleton FK from a generalised position, keeping the reference
/// frame's other channels (used for joint-angle and posture checks).
pub fn frame_of(model: &Model, sk: &Skeleton, reference: &PoseFrame, q: &[f64]) -> PoseFrame {
    let base = model.base_joint;
    let mut c = reference.root;
    let mut anc = Vec::new();
    let mut a = sk.joints[base].parent;
    while let Some(p) = a {
        anc.push(p);
        a = sk.joints[p].parent;
    }
    for &j in anc.iter().rev() {
        c = c * sk.joints[j].rest_local * Pose::from_parts(reference.loc[j], reference.rot[j]);
    }
    c *= sk.joints[base].rest_local;
    let (p, r) = split_q(model, q);
    let local = c.inverse() * Pose::from_parts(p, r[0]);
    let mut fr = reference.clone();
    fr.loc[base] = local.translation;
    fr.rot[base] = local.rotation.normalize();
    for (b, body) in model.bodies.iter().enumerate().skip(1) {
        fr.rot[body.joint] = r[b];
    }
    fr
}
