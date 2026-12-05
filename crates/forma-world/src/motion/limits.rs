//! Joint ranges of motion (R3 §3.2) measured on solved poses, rig-independently: angles come
//! from joint positions and from anatomical axes measured at rest, never from rest-frame
//! Euler decompositions. WARN beyond the lower of the Soucie mean / AAOS value, FAIL beyond the
//! higher plus 10°.

use crate::math::{Pose, V3};

use super::body::Rig;

/// (metric, warn deg, fail deg).
pub const ROM: [(&str, f64, f64); 12] = [
    ("knee_flexion", 135.0, 145.0),
    ("hip_flexion", 120.0, 142.0),
    ("hip_extension", 17.75, 30.0),
    ("hip_abduction", 40.0, 50.0),
    ("hip_adduction", 20.0, 30.0),
    ("ankle_dorsiflexion", 13.25, 30.0),
    ("ankle_plantarflexion", 50.0, 68.0),
    ("elbow_flexion", 147.0, 160.0),
    ("spine_flexion", 80.0, 90.0),
    ("spine_extension", 25.0, 35.0),
    ("neck_flexion", 45.0, 55.0),
    ("neck_extension", 45.0, 55.0),
];

fn ang(a: V3, b: V3) -> f64 {
    let d = a
        .normalize_or(V3::Z)
        .dot(b.normalize_or(V3::Z))
        .clamp(-1.0, 1.0);
    d.acos().to_degrees()
}

/// Rest ankle angle (shin-up vs foot-forward) per side.
pub(crate) fn rest_ankle(rig: &Rig) -> [f64; 2] {
    let mut out = [90.0; 2];
    for (s, o) in out.iter_mut().enumerate() {
        *o = ankle_angle(rig, &rig.rest_al, s);
    }
    out
}

fn ankle_angle(rig: &Rig, w: &[Pose], s: usize) -> f64 {
    let leg = &rig.legs[s];
    let shin_up = w[leg.lower].translation - w[leg.foot].translation;
    let fwd = (w[leg.foot] * rig.feet[s].foot_in_sole.inverse()).rotation * V3::X;
    ang(shin_up, fwd)
}

/// Measure every metric for one pose: `(metric index, side 0/1/2=none, degrees)`.
pub(crate) fn measure(rig: &Rig, w: &[Pose], rest_ankle: &[f64; 2]) -> Vec<(usize, usize, f64)> {
    let mut out = Vec::new();
    let rh = w[rig.hips].rotation;
    let fp = rh * rig.hips_fwd_local;
    let up = rh * rig.hips_up_local;
    let lp = up.cross(fp).normalize_or(V3::Y);
    #[expect(
        clippy::needless_range_loop,
        reason = "s indexes the legs, arms and rest ankle angles together"
    )]
    for s in 0..2 {
        let leg = &rig.legs[s];
        let hip = w[leg.upper].translation;
        let knee = w[leg.lower].translation;
        let ankle = w[leg.foot].translation;
        out.push((0, s, ang(knee - hip, ankle - knee)));
        let d = (knee - hip).normalize_or(-up);
        let flex = d.dot(fp).atan2(-d.dot(up)).to_degrees();
        out.push((1, s, flex));
        out.push((2, s, -flex));
        let outw = if s == 0 { lp } else { -lp };
        let abd = d.dot(outw).atan2(-d.dot(up)).to_degrees();
        out.push((3, s, abd));
        out.push((4, s, -abd));
        let dorsi = rest_ankle[s] - ankle_angle(rig, w, s);
        out.push((5, s, dorsi));
        out.push((6, s, -dorsi));
        let arm = &rig.arms[s];
        let sh = w[arm.upper].translation;
        let el = w[arm.lower].translation;
        let pm = w[arm.hand].transform_point(arm.eff_hand);
        out.push((7, s, ang(el - sh, pm - el)));
    }
    let chest = rig.spine.last().map_or(rig.hips, |c| c.0);
    let uc = w[chest].rotation * rig.chest_up_local;
    let sflex = up.cross(uc).dot(lp).atan2(up.dot(uc)).to_degrees();
    out.push((8, 2, sflex));
    out.push((9, 2, -sflex));
    let uh = w[rig.head].rotation * rig.head_up_local;
    let nflex = uc.cross(uh).dot(lp).atan2(uc.dot(uh)).to_degrees();
    out.push((10, 2, nflex));
    out.push((11, 2, -nflex));
    out
}
