//! Generalised states `(q, q̇, q̈)` of a clip, on the motion lint's internal track.
//!
//! Scheme (identical resampling to the lint, [`crate::lint::kin`]):
//! 1. the clip is upsampled by `k = ceil(120/fps)` with Catmull–Rom cubics (translations) and
//!    their slerp pyramid (rotations), and forward kinematics gives `world_from_joint` per
//!    sample — this is `kin::build`, the very track the lint judges;
//! 2. q: base pose = the base joint's world pose; ball joint `i` = `rest_iᵀ · R_parentᵀ R_i`;
//! 3. q̇: base linear velocity by central differences (`kin::deriv1`); angular velocities by
//!    the lint's quaternion central difference (`kin::angular_velocity`), mapped into the
//!    child's axes;
//! 4. q̈: base linear acceleration by the second central difference (`kin::deriv2`, the
//!    lint's COM scheme); angular accelerations by central differences of the local angular
//!    velocities (`kin::deriv1`, the lint's `L̇_G` scheme);
//! 5. imported clips: the base position and every angular-velocity track are smoothed with
//!    the lint's Savitzky–Golay (9, 3) filter before differencing (`kin::sg9`).

use crate::idyn::model::{put_quat, Model};
use crate::lint::kin::{self, KinPath, Track};
use crate::math::{Quat, V3};

/// States on the internal track, MuJoCo layout.
#[derive(Clone, Debug)]
pub struct States {
    pub rate: f64,
    pub dt: f64,
    /// Internal samples per clip frame.
    pub k: usize,
    pub path: KinPath,
    pub q: Vec<Vec<f64>>,
    pub v: Vec<Vec<f64>>,
    pub a: Vec<Vec<f64>>,
    /// Largest pose-bone translation on a non-base joint (ignored by the model), m.
    pub loc_ignored: f64,
}

impl States {
    pub fn len(&self) -> usize {
        self.q.len()
    }
    pub fn is_empty(&self) -> bool {
        self.q.is_empty()
    }
}

/// Generalised states from a lint track.
pub fn from_track(model: &Model, track: &Track, loc_ignored: f64) -> States {
    let n = track.len();
    let dt = track.dt;
    let nb = model.bodies.len();
    // Base translation and rotations; relative joint rotations.
    let base_j = model.base_joint;
    let mut base_p: Vec<V3> = (0..n).map(|s| track.poses[s][base_j].translation).collect();
    let base_r: Vec<Quat> = (0..n).map(|s| track.poses[s][base_j].rotation).collect();
    let mut rel: Vec<Vec<Quat>> = vec![Vec::new(); nb];
    for (b, body) in model.bodies.iter().enumerate().skip(1) {
        let pj = model.bodies[body.parent.unwrap_or(0)].joint;
        let rr = body.rest.rotation.inverse();
        rel[b] = (0..n)
            .map(|s| {
                let rp = track.poses[s][pj].rotation;
                let ri = track.poses[s][body.joint].rotation;
                continuous(rr * rp.inverse() * ri)
            })
            .collect();
    }
    // Imported motion is low-passed before differentiation exactly as the lint does (zero-lag
    // 6 Hz, `kin::IMPORTED_LOWPASS_HZ`), so M10 and the centroidal metrics see the same signal.
    let imported = track.path == KinPath::Imported;
    let (fs, fc) = (1.0 / dt, kin::IMPORTED_LOWPASS_HZ);
    if imported {
        kin::lowpass_zero_lag(&mut base_p, fs, fc);
    }
    // World angular velocities of the base and relative ones of the joints (in the frame the
    // relative rotation acts from), then into body axes.
    let mut w_base = kin::angular_velocity(&base_r, dt);
    if imported {
        kin::lowpass_zero_lag(&mut w_base, fs, fc);
    }
    let wl_base: Vec<V3> = (0..n)
        .map(|s| base_r[s].inverse().mul_vec3(w_base[s]))
        .collect();
    let mut wl: Vec<Vec<V3>> = vec![Vec::new(); nb];
    for b in 1..nb {
        let mut w = kin::angular_velocity(&rel[b], dt);
        if imported {
            kin::lowpass_zero_lag(&mut w, fs, fc);
        }
        wl[b] = (0..n).map(|s| rel[b][s].inverse().mul_vec3(w[s])).collect();
    }
    let v_base = kin::deriv1(&base_p, dt);
    let a_base = kin::deriv2(&base_p, dt);
    let al_base = kin::deriv1(&wl_base, dt);
    let al: Vec<Vec<V3>> = wl.iter().map(|w| kin::deriv1(w, dt)).collect();

    let mut qs = Vec::with_capacity(n);
    let mut vs = Vec::with_capacity(n);
    let mut as_ = Vec::with_capacity(n);
    for s in 0..n {
        let mut q = vec![0.0; model.nq];
        let mut v = vec![0.0; model.nv];
        let mut a = vec![0.0; model.nv];
        let p = base_p[s];
        q[0..3].copy_from_slice(&[p.x, p.y, p.z]);
        put_quat(&mut q[3..7], base_r[s]);
        put3(&mut v[0..3], v_base[s]);
        put3(&mut v[3..6], wl_base[s]);
        put3(&mut a[0..3], a_base[s]);
        put3(&mut a[3..6], al_base[s]);
        for (b, body) in model.bodies.iter().enumerate().skip(1) {
            put_quat(&mut q[body.qpos_adr..body.qpos_adr + 4], rel[b][s]);
            put3(&mut v[body.dof_adr..body.dof_adr + 3], wl[b][s]);
            put3(&mut a[body.dof_adr..body.dof_adr + 3], al[b][s]);
        }
        qs.push(q);
        vs.push(v);
        as_.push(a);
    }
    States {
        rate: track.rate,
        dt,
        k: track.k,
        path: track.path,
        q: qs,
        v: vs,
        a: as_,
        loc_ignored,
    }
}

fn put3(dst: &mut [f64], x: V3) {
    dst[0] = x.x;
    dst[1] = x.y;
    dst[2] = x.z;
}

/// Positive-w representative (sign is irrelevant to rotations; this keeps qpos tidy).
fn continuous(q: Quat) -> Quat {
    let q = q.normalize();
    if q.w < 0.0 {
        -q
    } else {
        q
    }
}
