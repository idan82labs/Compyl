//! Math aliases. One math library for the whole crate: the glam f64 types that
//! the physics library already uses. Z is up, lengths are metres, angles radians.

pub use rapier3d_f64::parry::math::{Matrix as M3, Pose, Rotation as Quat, Vector as V3};

/// Standard Earth gravity magnitude, m/s².
pub const G_EARTH: f64 = 9.806_65;

/// Unit "up" for a gravity vector: the direction opposite to gravity (+Z when gravity is zero).
pub fn up_of(gravity: V3) -> V3 {
    let n = gravity.length();
    if n > 1e-12 {
        -gravity / n
    } else {
        V3::Z
    }
}

/// Build a pose from translation and rotation.
pub fn pose(p: V3, q: Quat) -> Pose {
    Pose::from_parts(p, q)
}
