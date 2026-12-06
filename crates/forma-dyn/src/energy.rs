//! Energy and momentum diagnostics.

use crate::data::Data;
use crate::math::{add3, cross, dot3, mat_t_vec, mat_vec, scl3, sub3, sub_quat, V3};
use crate::model::{JointType, Model};
use crate::smooth;

/// Potential energy: gravity `−Σ mᵢ g·xiposᵢ` plus joint springs `½k‖q − q_spring‖²` (ball
/// and free rotations by their rotation-vector norm, as in MuJoCo's `mj_energyPos`) and
/// fixed-tendon springs outside their dead band. Requires the position stage.
pub fn potential(m: &Model, d: &Data) -> f64 {
    let mut e = 0.0;
    if !m.opt.disable.gravity {
        for i in 1..m.nbody() {
            e -= m.bodies[i].mass * dot3(&m.opt.gravity, &d.xipos[i]);
        }
    }
    if !m.opt.disable.spring {
        for j in &m.joints {
            if j.stiffness == 0.0 {
                continue;
            }
            let (a, s) = (j.qposadr, &m.qpos_spring);
            let q = &d.qpos;
            e += 0.5
                * j.stiffness
                * match j.jtype {
                    JointType::Hinge | JointType::Slide => (q[a] - s[a]) * (q[a] - s[a]),
                    JointType::Ball => {
                        let v = sub_quat(
                            &[q[a], q[a + 1], q[a + 2], q[a + 3]],
                            &[s[a], s[a + 1], s[a + 2], s[a + 3]],
                        );
                        dot3(&v, &v)
                    }
                    JointType::Free => {
                        let dp = sub3(&[q[a], q[a + 1], q[a + 2]], &[s[a], s[a + 1], s[a + 2]]);
                        let v = sub_quat(
                            &[q[a + 3], q[a + 4], q[a + 5], q[a + 6]],
                            &[s[a + 3], s[a + 4], s[a + 5], s[a + 6]],
                        );
                        dot3(&dp, &dp) + dot3(&v, &v)
                    }
                };
        }
        for (t, ten) in m.tendons.iter().enumerate() {
            let l = d.ten_length[t];
            let [lo, hi] = ten.lengthspring;
            let x = if l < lo {
                l - lo
            } else if l > hi {
                l - hi
            } else {
                0.0
            };
            e += 0.5 * ten.stiffness * x * x;
        }
    }
    e
}

/// Kinetic energy `½ q̇ᵀ M q̇` (armature included). Requires the position stage (`qm`).
pub fn kinetic(m: &Model, d: &Data, scratch: &mut [f64]) -> f64 {
    smooth::mul_m(m, &d.qm, &d.qvel, scratch);
    0.5 * d
        .qvel
        .iter()
        .zip(scratch.iter())
        .map(|(a, b)| a * b)
        .sum::<f64>()
}

/// Velocity of body `i`'s centre of mass and its angular velocity, world axes. Requires the
/// position stage and `com_vel`.
pub fn com_velocity(m: &Model, d: &Data, i: usize) -> (V3, V3) {
    let c = &d.cvel[i];
    let w = [c[0], c[1], c[2]];
    let r = sub3(&d.xipos[i], &d.subtree_com[m.bodies[i].root]);
    (add3(&[c[3], c[4], c[5]], &cross(&w, &r)), w)
}

/// Total linear momentum and angular momentum about the world origin (rigid-body part;
/// armature rotors are not included). Requires the position stage and `com_vel`.
pub fn momentum(m: &Model, d: &Data) -> (V3, V3) {
    let (mut p, mut l) = ([0.0; 3], [0.0; 3]);
    for i in 1..m.nbody() {
        let b = &m.bodies[i];
        let (v, w) = com_velocity(m, d, i);
        let mv = scl3(&v, b.mass);
        p = add3(&p, &mv);
        // I_world ω = R diag(I) Rᵀ ω
        let wl = mat_t_vec(&d.ximat[i], &w);
        let iw = mat_vec(
            &d.ximat[i],
            &[
                b.inertia[0] * wl[0],
                b.inertia[1] * wl[1],
                b.inertia[2] * wl[2],
            ],
        );
        l = add3(&l, &add3(&iw, &cross(&d.xipos[i], &mv)));
    }
    (p, l)
}
