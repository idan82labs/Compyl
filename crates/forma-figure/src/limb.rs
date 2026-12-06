//! Limb difference: a residual limb (below the elbow or above the knee). The skin beyond the
//! cut is folded onto a rounded stump end (a dome of 0.55 × the local radius) instead of being
//! deleted, so every index (UVs, skin weights, garments, regions) stays valid; the folded
//! surface is closed, so volume, mass and segments are measured on it as on any body. The
//! bones beyond the cut stay in the rig (the engine's roles need them) and are reported as
//! absent; their joints are outside the skin and are not checked.

use crate::math::V3;
use crate::rig::Skeleton;
use crate::segments::Segment;
use crate::{FigError, Result};

/// A residual limb.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limb {
    /// "L" or "R".
    pub side: &'static str,
    pub arm: bool,
    /// Fraction of the segment (forearm or thigh) that remains.
    pub keep: f64,
}

/// Statement words.
pub const WORDS: [&str; 4] = [
    "below_elbow_left",
    "below_elbow_right",
    "above_knee_left",
    "above_knee_right",
];

impl Limb {
    pub fn parse(w: &str) -> Option<Limb> {
        let side = if w.ends_with("_left") {
            "L"
        } else if w.ends_with("_right") {
            "R"
        } else {
            return None;
        };
        if w.starts_with("below_elbow_") {
            Some(Limb {
                side,
                arm: true,
                keep: 0.5,
            })
        } else if w.starts_with("above_knee_") {
            Some(Limb {
                side,
                arm: false,
                keep: 0.55,
            })
        } else {
            None
        }
    }

    /// Joint names bounding the cut segment.
    fn joints(&self) -> (String, String) {
        if self.arm {
            (
                format!("lowerarm01.{}", self.side),
                format!("wrist.{}", self.side),
            )
        } else {
            (
                format!("upperleg01.{}", self.side),
                format!("lowerleg01.{}", self.side),
            )
        }
    }

    fn segments(&self) -> [Segment; 3] {
        match (self.arm, self.side) {
            (true, "L") => [Segment::ForearmL, Segment::HandL, Segment::HandL],
            (true, _) => [Segment::ForearmR, Segment::HandR, Segment::HandR],
            (false, "L") => [Segment::ThighL, Segment::ShankL, Segment::FootL],
            (false, _) => [Segment::ThighR, Segment::ShankR, Segment::FootR],
        }
    }

    /// Bones beyond the cut (absent): every descendant of the segment's distal joint bone.
    pub fn absent_bones(&self, sk: &Skeleton) -> Vec<usize> {
        let (_, distal) = self.joints();
        let Some(root) = sk.index(&distal) else {
            return Vec::new();
        };
        let mut out = vec![root];
        let mut i = 0;
        while i < out.len() {
            let p = out[i];
            out.extend(
                sk.bones
                    .iter()
                    .enumerate()
                    .filter(|(_, b)| b.parent == Some(p))
                    .map(|(k, _)| k),
            );
            i += 1;
        }
        out
    }

    /// Fold the skin beyond the cut onto the stump. `seg` is each vertex's segment.
    pub fn apply(&self, pos: &mut [V3], seg: &[Segment], sk: &Skeleton) -> Result<()> {
        let (a, b) = self.joints();
        let ja = sk
            .bone(&a)
            .map(|x| x.head)
            .ok_or_else(|| FigError::Spec(format!("rig has no {a}")))?;
        let jb = sk
            .bone(&b)
            .map(|x| x.head)
            .ok_or_else(|| FigError::Spec(format!("rig has no {b}")))?;
        let n = (jb - ja).normalize_or(-V3::Z);
        let c = ja + (jb - ja) * self.keep;
        let segs = self.segments();
        let on = |v: usize| segs.contains(&seg[v]);
        // Ring radius per direction (16 bins), from the skin within 1 cm of the cut plane.
        let e1 = n
            .cross(if n.x.abs() < 0.9 { V3::X } else { V3::Y })
            .normalize_or(V3::X);
        let e2 = n.cross(e1);
        let bin = |u: V3| {
            let a = u.dot(e2).atan2(u.dot(e1));
            (((a + std::f64::consts::PI) / std::f64::consts::TAU * 16.0) as usize).min(15)
        };
        let mut ring = [0.0f64; 16];
        let mut cnt = [0usize; 16];
        for (v, p) in pos.iter().enumerate() {
            if !on(v) {
                continue;
            }
            let d = *p - c;
            let h = d.dot(n);
            if h.abs() < 0.01 {
                let r = d - n * h;
                let k = bin(r);
                ring[k] += r.length();
                cnt[k] += 1;
            }
        }
        let mean = ring.iter().sum::<f64>() / cnt.iter().sum::<usize>().max(1) as f64;
        for k in 0..16 {
            ring[k] = if cnt[k] > 0 {
                ring[k] / cnt[k] as f64
            } else {
                mean
            };
        }
        if mean <= 0.0 {
            return Err(FigError::Spec("limb difference: no skin at the cut".into()));
        }
        let beyond: Vec<usize> = (0..pos.len())
            .filter(|&v| on(v) && (pos[v] - c).dot(n) > 0.0)
            .collect();
        let dmax = beyond
            .iter()
            .map(|&v| (pos[v] - c).dot(n))
            .fold(1e-9, f64::max);
        for &v in &beyond {
            let d = pos[v] - c;
            let h = d.dot(n);
            let r = d - n * h;
            let u = r.normalize_or(e1);
            let r0 = ring[bin(u)];
            // Order along the limb sets the place on the dome: the cut ring (s = 0) to the
            // stump's tip (s = 1).
            let s = (h / dmax).clamp(0.0, 1.0).sqrt();
            let phi = s * std::f64::consts::FRAC_PI_2;
            pos[v] = c + u * (r0 * phi.cos()) + n * (0.55 * r0 * phi.sin());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn words_parse() {
        for w in WORDS {
            assert!(Limb::parse(w).is_some(), "{w}");
        }
        assert_eq!(
            Limb::parse("below_elbow_left").map(|l| (l.side, l.arm)),
            Some(("L", true))
        );
        assert!(Limb::parse("wing_left").is_none());
    }
}
