//! Kinematics on an internal ≥120 Hz track.
//!
//! * Resampling: clip frames are upsampled by an integer factor `k = ceil(120 / fps)`, so
//!   every clip frame is also an internal sample. Translations (root and pose-bone `loc`)
//!   use uniform Catmull–Rom cubics; rotations use the same scheme built from slerps
//!   (Barry–Goldman pyramid), so the track is C¹. Catmull–Rom reproduces quadratics exactly,
//!   so a ballistic parabola keyed at any frame rate is resampled without error.
//! * Derivatives: central differences at the internal rate (exact for cubics inside a
//!   segment). On the *imported* path positions and angular velocities are first smoothed
//!   with a Savitzky–Golay filter (window 9, order 3, R3 §4 implementation notes); the
//!   filter preserves cubics, so smooth motion is unchanged.
//! * Mass model: every joint with `mass > 0` is a point mass at `com_local` plus a solid
//!   cylinder about that point, axis along the bone (+Y), length `length`, radius `radius`:
//!   `I_axis = m r²/2`, `I_perp = m (ℓ²/12 + r²/4)`. This is the "slender rod" segment of
//!   R3 §5.1 with its radius kept; it only affects the angular-momentum terms.

use crate::math::{Pose, Quat, V3};
use crate::skeleton::{MotionClip, PoseFrame, Skeleton};

/// Which differentiation path was used.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KinPath {
    /// Cubic interpolation + central differences.
    Planned,
    /// Savitzky–Golay (9, 3) smoothing, then central differences.
    Imported,
}

impl KinPath {
    pub fn tag(&self) -> &'static str {
        match self {
            KinPath::Planned => "cubic",
            KinPath::Imported => "sg9/3",
        }
    }
}

/// Resampled kinematics of one clip.
#[derive(Clone, Debug)]
pub struct Track {
    pub fps: f64,
    /// Internal samples per clip frame.
    pub k: usize,
    /// Internal rate, Hz.
    pub rate: f64,
    pub dt: f64,
    pub path: KinPath,
    /// `world_from_armature` per sample.
    pub roots: Vec<Pose>,
    /// `world_from_joint` per sample and joint.
    pub poses: Vec<Vec<Pose>>,
    /// Whole-body centre of mass, its velocity and acceleration.
    pub com: Vec<V3>,
    pub com_vel: Vec<V3>,
    pub com_acc: Vec<V3>,
    /// Centroidal angular momentum `L_G` and its rate, about the moving COM.
    pub ang_mom: Vec<V3>,
    pub ang_mom_rate: Vec<V3>,
    /// Contact-point world positions and velocities per sample.
    pub contact_pos: Vec<Vec<V3>>,
    pub contact_vel: Vec<Vec<V3>>,
    pub mass: f64,
}

impl Track {
    pub fn len(&self) -> usize {
        self.poses.len()
    }
    pub fn is_empty(&self) -> bool {
        self.poses.is_empty()
    }
    /// Internal sample of a clip frame.
    pub fn sample(&self, f: usize) -> usize {
        (f * self.k).min(self.len().saturating_sub(1))
    }
}

/// Integer upsampling factor so that `k·fps ≥ hz`.
pub fn upsample_factor(fps: f64, hz: f64) -> usize {
    let k = (hz / fps - 1e-9).ceil();
    if k.is_finite() && k >= 1.0 {
        k as usize
    } else {
        1
    }
}

/// Build the internal track for `clip` on skeleton `sk`.
pub fn build(sk: &Skeleton, clip: &MotionClip, hz: f64, path: KinPath) -> Track {
    let nf = clip.frames.len();
    let k = upsample_factor(clip.fps, hz);
    let rate = clip.fps * k as f64;
    let dt = 1.0 / rate;
    let n = if nf == 0 { 0 } else { (nf - 1) * k + 1 };
    let mut roots = Vec::with_capacity(n);
    let mut poses = Vec::with_capacity(n);
    for s in 0..n {
        let f = s / k;
        let t = (s % k) as f64 / k as f64;
        let fr = if s % k == 0 {
            clip.frames[f].clone()
        } else {
            interp_frame(&clip.frames, f, t)
        };
        roots.push(fr.root);
        poses.push(sk.fk(&fr));
    }

    let segs: Vec<usize> = (0..sk.joints.len())
        .filter(|&j| sk.joints[j].mass > 0.0)
        .collect();
    let mass: f64 = segs.iter().map(|&j| sk.joints[j].mass).sum();

    // Segment COM tracks and contact tracks.
    let mut seg_com: Vec<Vec<V3>> = segs
        .iter()
        .map(|&j| {
            poses
                .iter()
                .map(|p| p[j].transform_point(sk.joints[j].com_local))
                .collect()
        })
        .collect();
    let contact_pos: Vec<Vec<V3>> = poses.iter().map(|p| sk.contact_positions(p)).collect();
    let nc = sk.contacts.len();
    let mut contact_tracks: Vec<Vec<V3>> = (0..nc)
        .map(|c| contact_pos.iter().map(|p| p[c]).collect())
        .collect();
    let mut omega: Vec<Vec<V3>> = segs
        .iter()
        .map(|&j| {
            let rots: Vec<Quat> = poses.iter().map(|p| p[j].rotation).collect();
            angular_velocity(&rots, dt)
        })
        .collect();
    if path == KinPath::Imported {
        for tr in seg_com.iter_mut() {
            sg9(tr);
        }
        for tr in contact_tracks.iter_mut() {
            sg9(tr);
        }
        for tr in omega.iter_mut() {
            sg9(tr);
        }
    }

    let com: Vec<V3> = (0..n)
        .map(|s| {
            if mass <= 0.0 {
                return V3::ZERO;
            }
            let mut acc = V3::ZERO;
            for (i, &j) in segs.iter().enumerate() {
                acc += seg_com[i][s] * sk.joints[j].mass;
            }
            acc / mass
        })
        .collect();
    let com_vel = deriv1(&com, dt);
    let com_acc = deriv2(&com, dt);
    let seg_vel: Vec<Vec<V3>> = seg_com.iter().map(|tr| deriv1(tr, dt)).collect();

    let ang_mom: Vec<V3> = (0..n)
        .map(|s| {
            let mut l = V3::ZERO;
            for (i, &j) in segs.iter().enumerate() {
                let jt = &sk.joints[j];
                let m = jt.mass;
                l += (seg_com[i][s] - com[s]).cross(seg_vel[i][s] - com_vel[s]) * m;
                let r = jt.radius.max(0.0);
                let ia = 0.5 * m * r * r;
                let ip = m * (jt.length * jt.length / 12.0 + r * r / 4.0);
                let rot = poses[s][j].rotation;
                let w_local = rot.inverse().mul_vec3(omega[i][s]);
                let h_local = V3::new(ip * w_local.x, ia * w_local.y, ip * w_local.z);
                l += rot.mul_vec3(h_local);
            }
            l
        })
        .collect();
    let ang_mom_rate = deriv1(&ang_mom, dt);

    let contact_vel_tracks: Vec<Vec<V3>> = contact_tracks.iter().map(|t| deriv1(t, dt)).collect();
    let contact_vel: Vec<Vec<V3>> = (0..n)
        .map(|s| (0..nc).map(|c| contact_vel_tracks[c][s]).collect())
        .collect();

    Track {
        fps: clip.fps,
        k,
        rate,
        dt,
        path,
        roots,
        poses,
        com,
        com_vel,
        com_acc,
        ang_mom,
        ang_mom_rate,
        contact_pos,
        contact_vel,
        mass,
    }
}

/// Interpolate between clip frames `f` and `f + 1` at fraction `t`.
pub fn interp_frame(frames: &[PoseFrame], f: usize, t: f64) -> PoseFrame {
    let n = frames.len();
    let fi = f as isize;
    let nj = frames[f].rot.len();
    let vk = |i: isize, get: &dyn Fn(usize) -> V3| vkey(n, i, get);
    let qk = |i: isize, get: &dyn Fn(usize) -> Quat| qkey(n, i, get);
    let rt = |i: usize| frames[i].root.translation;
    let rr = |i: usize| frames[i].root.rotation;
    let root_t = catmull_rom(
        vk(fi - 1, &rt),
        vk(fi, &rt),
        vk(fi + 1, &rt),
        vk(fi + 2, &rt),
        t,
    );
    let root_r = spherical_cr(
        qk(fi - 1, &rr),
        qk(fi, &rr),
        qk(fi + 1, &rr),
        qk(fi + 2, &rr),
        t,
    );
    let mut loc = Vec::with_capacity(nj);
    let mut rot = Vec::with_capacity(nj);
    for j in 0..nj {
        let lg = |i: usize| frames[i].loc.get(j).copied().unwrap_or(V3::ZERO);
        let rg = |i: usize| frames[i].rot.get(j).copied().unwrap_or(Quat::IDENTITY);
        loc.push(catmull_rom(
            vk(fi - 1, &lg),
            vk(fi, &lg),
            vk(fi + 1, &lg),
            vk(fi + 2, &lg),
            t,
        ));
        rot.push(spherical_cr(
            qk(fi - 1, &rg),
            qk(fi, &rg),
            qk(fi + 1, &rg),
            qk(fi + 2, &rg),
            t,
        ));
    }
    PoseFrame {
        root: Pose::from_parts(root_t, root_r),
        loc,
        rot,
    }
}

/// Key `i` of a translation channel, extrapolated quadratically past the ends (exact for
/// quadratics, so a parabola keyed to the last frame stays a parabola).
fn vkey(n: usize, i: isize, get: &dyn Fn(usize) -> V3) -> V3 {
    if i >= 0 && (i as usize) < n {
        return get(i as usize);
    }
    let (a, b, c) = if i < 0 {
        (0, 1, 2)
    } else {
        (n - 1, n.saturating_sub(2), n.saturating_sub(3))
    };
    match n {
        0 | 1 => get(a),
        2 => get(a) * 2.0 - get(b),
        _ => get(a) * 3.0 - get(b) * 3.0 + get(c),
    }
}

/// Key `i` of a rotation channel, extrapolated geodesically past the ends.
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

/// Uniform Catmull–Rom between `p1` and `p2`.
pub fn catmull_rom(p0: V3, p1: V3, p2: V3, p3: V3, t: f64) -> V3 {
    let t2 = t * t;
    let t3 = t2 * t;
    (p1 * 2.0
        + (p2 - p0) * t
        + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * t2
        + (p1 * 3.0 - p0 - p2 * 3.0 + p3) * t3)
        * 0.5
}

/// Geodesic interpolation that also extrapolates (`t` outside [0, 1]); shortest arc.
pub fn slerp_ext(a: Quat, b: Quat, t: f64) -> Quat {
    let mut rel = a.inverse() * b;
    if rel.w < 0.0 {
        rel = -rel;
    }
    (a * Quat::from_scaled_axis(rel.to_scaled_axis() * t)).normalize()
}

/// Uniform Catmull–Rom on the rotation group (Barry–Goldman pyramid of slerps).
pub fn spherical_cr(q0: Quat, q1: Quat, q2: Quat, q3: Quat, t: f64) -> Quat {
    let a1 = slerp_ext(q0, q1, t + 1.0);
    let a2 = slerp_ext(q1, q2, t);
    let a3 = slerp_ext(q2, q3, t - 1.0);
    let b1 = slerp_ext(a1, a2, (t + 1.0) / 2.0);
    let b2 = slerp_ext(a2, a3, t / 2.0);
    slerp_ext(b1, b2, t)
}

/// World angular velocity from a rotation track (central differences, one-sided ends).
pub fn angular_velocity(rots: &[Quat], dt: f64) -> Vec<V3> {
    let n = rots.len();
    let w = |a: Quat, b: Quat, h: f64| {
        let mut d = b * a.inverse();
        if d.w < 0.0 {
            d = -d;
        }
        d.to_scaled_axis() / h
    };
    (0..n)
        .map(|s| {
            if n < 2 {
                V3::ZERO
            } else if s == 0 {
                w(rots[0], rots[1], dt)
            } else if s == n - 1 {
                w(rots[n - 2], rots[n - 1], dt)
            } else {
                w(rots[s - 1], rots[s + 1], 2.0 * dt)
            }
        })
        .collect()
}

/// First derivative: central differences, second-order one-sided at the ends.
pub fn deriv1(x: &[V3], dt: f64) -> Vec<V3> {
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

/// Second derivative: central differences; the end samples copy their neighbour.
pub fn deriv2(x: &[V3], dt: f64) -> Vec<V3> {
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

/// In-place Savitzky–Golay smoothing, window 9, polynomial order 3 (interior samples only;
/// the four samples at each end are left as they are).
pub fn sg9(x: &mut [V3]) {
    const C: [f64; 9] = [-21.0, 14.0, 39.0, 54.0, 59.0, 54.0, 39.0, 14.0, -21.0];
    let n = x.len();
    if n < 9 {
        return;
    }
    let src = x.to_vec();
    for s in 4..n - 4 {
        let mut acc = V3::ZERO;
        for (i, c) in C.iter().enumerate() {
            acc += src[s + i - 4] * *c;
        }
        x[s] = acc / 231.0;
    }
}
