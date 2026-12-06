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

/// The figure's standing pose (identity for young adults and children).
pub fn stance(f: &Figure) -> Pose {
    let mut p = Pose::rest(f.skeleton.bones.len());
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
