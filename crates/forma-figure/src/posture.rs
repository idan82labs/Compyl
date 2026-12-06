//! Standing posture by age: thoracic kyphosis grows with age (Fon, Pitt & Thies 1980, AJR
//! 134: normal thoracic kyphosis about 26° at 20–29 years, about 40–43° past 70), taken here
//! as `26° + 0.33°/year after 30` [estimated linear fit to their age means]. The excess over
//! the young adult is a forward flexion spread evenly over the three thoracic bones
//! (`spine03`, `spine02`, `spine01`), and the neck extends by 80 % of it so the gaze stays
//! about level (forward head posture). The rest pose (and so the rig and the solved stature)
//! is unchanged; the stance is a pose for planners and renderers.

use crate::figure::Figure;
use crate::math::{Quat, V3};
use crate::skin::{self, Pose};

/// Thoracic kyphosis for an age, degrees.
pub fn kyphosis_deg(age: f64) -> f64 {
    26.0 + 0.33 * (age - 30.0).max(0.0)
}

/// Relaxed hands: a resting hand is not flat and open. Fingers 2–5 flex toward the palm
/// (MCP 25°, PIP 30°, DIP 15°) about the axis across the bone and the palm normal (the hand
/// frame of `grasp`), the thumb 10° at each joint about its own axis; written into `p`.
pub fn relax_hands(f: &Figure, p: &mut Pose) {
    let sk = &f.skeleton;
    for side in ["L", "R"] {
        let idx = |n: String| sk.index(&n);
        let (Some(w), Some(i2), Some(i3), Some(i5)) = (
            idx(format!("wrist.{side}")),
            idx(format!("finger2-1.{side}")),
            idx(format!("finger3-1.{side}")),
            idx(format!("finger5-1.{side}")),
        ) else {
            continue;
        };
        let h = |i: usize| sk.bones[i].head;
        let across = (h(i2) - h(i5)).normalize_or(V3::Y);
        let fd = (h(i3) - h(w)).normalize_or(-V3::Z);
        let sign = if side == "L" { 1.0 } else { -1.0 };
        let normal = {
            let n = fd.cross(across) * sign;
            (n - across * n.dot(across)).normalize_or(V3::Z)
        };
        for k in 1..=5 {
            let angles: [f64; 3] = if k == 1 {
                [10.0, 10.0, 10.0]
            } else {
                [25.0, 30.0, 15.0]
            };
            for (j, &a) in angles.iter().enumerate() {
                let Some(b) = idx(format!("finger{k}-{}.{side}", j + 1)) else {
                    continue;
                };
                let bone = &sk.bones[b];
                let d = (bone.tail - bone.head).normalize_or(fd);
                let axis = if k == 1 {
                    bone.rest.rot.rotate(V3::X)
                } else {
                    d.cross(normal).normalize_or(bone.rest.rot.rotate(V3::X))
                };
                // The sign that moves the bone's tail toward the palm side.
                let q = Quat::from_axis_angle(axis, a.to_radians());
                let s = if q.rotate(bone.tail - bone.head).dot(normal)
                    >= (bone.tail - bone.head).dot(normal)
                {
                    1.0
                } else {
                    -1.0
                };
                p.delta[b] = Quat::from_axis_angle(axis, s * a.to_radians());
            }
        }
    }
}

/// The figure's standing pose: relaxed hands for everyone, and from 30 years the age's
/// kyphosis with the head kept level.
pub fn stance(f: &Figure) -> Pose {
    let mut p = Pose::rest(f.skeleton.bones.len());
    relax_hands(f, &mut p);
    let extra = (kyphosis_deg(f.targets.age) - kyphosis_deg(30.0)).to_radians();
    if extra <= 0.0 {
        return p;
    }
    // A positive turn about +X bends the upper body forward (toward −Y).
    for name in ["spine03", "spine02", "spine01"] {
        if let Some(i) = f.skeleton.index(name) {
            p.delta[i] = Quat::from_axis_angle(V3::X, extra / 3.0);
        }
    }
    for name in ["neck01", "neck02", "neck03"] {
        if let Some(i) = f.skeleton.index(name) {
            p.delta[i] = Quat::from_axis_angle(V3::X, -0.8 * extra / 3.0);
        }
    }
    p
}

/// Measured effect of the stance: (kyphosis excess applied, degrees; standing height loss,
/// metres; forward displacement of the head top, metres; gaze pitch change, degrees).
pub fn stance_effect(f: &Figure) -> (f64, f64, f64, f64) {
    let pose = stance(f);
    let m = skin::matrices(&f.skeleton, &pose);
    let posed = skin::dqs(&f.positions, &f.weights, &m);
    let top = |p: &[V3]| p.iter().map(|q| q.z).fold(f64::NEG_INFINITY, f64::max);
    let head = f.skeleton.index("head");
    let fwd = head
        .map(|h| {
            let b = &f.skeleton.bones[h];
            m[h].apply(b.tail).y - b.tail.y
        })
        .unwrap_or(0.0);
    let gaze = f
        .skeleton
        .index("head")
        .map(|h| {
            let r = m[h].rot.rotate(-V3::Y);
            r.z.atan2(-r.y).to_degrees()
        })
        .unwrap_or(0.0);
    (
        kyphosis_deg(f.targets.age) - kyphosis_deg(30.0),
        top(&f.positions) - top(&posed),
        -fwd,
        gaze,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kyphosis_grows_after_thirty() {
        assert_eq!(kyphosis_deg(25.0), 26.0);
        assert!((kyphosis_deg(70.0) - 39.2).abs() < 1e-9);
        assert!(kyphosis_deg(90.0) > kyphosis_deg(70.0));
    }
}
