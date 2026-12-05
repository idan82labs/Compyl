//! Posture words: a few plain-language facts about a pose ("left knee nearly straight",
//! "trunk leaning back 18°"), computed from joint angles, attached to FAIL findings so an
//! agent reads the posture rather than raw numbers (R3 §4 implementation notes).

use crate::lint::angles::AngleModel;
use crate::lint::{append_fit, perp, Ctx};
use crate::math::{Pose, V3};
use crate::skeleton::{Character, Role};
use crate::types::{Finding, Severity};

/// What a posture fact is about, so callers can choose the relevant ones.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Topic {
    Legs,
    Trunk,
}

/// Plain-language posture facts for one pose. `up` and `forward` are world directions.
pub fn posture_words(
    ch: &Character,
    am: &AngleModel,
    poses: &[Pose],
    up: V3,
    forward: V3,
) -> Vec<(Topic, String)> {
    let mut out = Vec::new();
    let vals = am.eval(poses);
    for side in ["left", "right"] {
        let joint = format!("{side} knee");
        if let Some(i) = am.find(&joint, "flexion") {
            let v = vals[i];
            let w = if v < 15.0 {
                format!("{joint} nearly straight")
            } else if v > 100.0 {
                format!("{joint} deeply bent {v:.0}°")
            } else {
                format!("{joint} bent {v:.0}°")
            };
            out.push((Topic::Legs, w));
        }
    }
    for side in ["left", "right"] {
        let joint = format!("{side} hip");
        if let Some(i) = am.find(&joint, "flexion") {
            if vals[i] > 60.0 {
                out.push((Topic::Legs, format!("{joint} flexed {:.0}°", vals[i])));
            }
        }
    }
    let sk = &ch.skeleton;
    let top = sk
        .joint(Role::Neck)
        .or_else(|| sk.joint(Role::UpperChest))
        .or_else(|| sk.joint(Role::Chest));
    if let (Some(h), Some(t)) = (sk.joint(Role::Hips), top) {
        let a = poses[t].translation - poses[h].translation;
        if a.length() > 1e-9 {
            let lean = a.angle_between(up).to_degrees();
            let horiz = perp(a, up);
            let fwd = perp(forward, up).normalize_or_zero();
            if lean >= 10.0 && horiz.length() > 1e-9 && fwd.length() > 0.5 {
                let c = horiz.normalize().dot(fwd);
                let dir = if c > 0.7 {
                    "forward"
                } else if c < -0.7 {
                    "back"
                } else if horiz.dot(up.cross(fwd)) > 0.0 {
                    "to the left"
                } else {
                    "to the right"
                };
                out.push((Topic::Trunk, format!("trunk leaning {dir} {lean:.0}°")));
            } else if lean < 10.0 {
                out.push((Topic::Trunk, "trunk upright".to_string()));
            }
        }
    }
    out
}

/// Append posture words to dynamics FAIL findings (M3–M8), within the 100-character limit.
pub(crate) fn annotate(ctx: &Ctx, findings: &mut [Finding]) {
    for f in findings.iter_mut() {
        if f.severity != Severity::Fail {
            continue;
        }
        let fam = f.code.split('_').next().unwrap_or("");
        let first = match fam {
            "M3" | "M4" | "M8" => Topic::Legs,
            "M5" | "M6" | "M7" => Topic::Trunk,
            _ => continue,
        };
        let Some((a, b)) = f.frames else { continue };
        let mid = (a + b) / 2 - ctx.clip.frame_start;
        let fr = (mid.max(0) as usize).min(ctx.clip.frames.len() - 1);
        let s = ctx.track.sample(fr);
        let mut words = posture_words(
            ctx.ch,
            &ctx.angles,
            &ctx.track.poses[s],
            ctx.up,
            ctx.forward_at(s),
        );
        words.sort_by_key(|(t, _)| *t != first);
        let picked: Vec<&str> = words.iter().take(2).map(|(_, w)| w.as_str()).collect();
        let mut msg = append_fit(&f.message, "; ", &picked.join(", "), 100);
        if msg == f.message {
            if let Some(w) = picked.first() {
                msg = append_fit(&f.message, "; ", w, 100);
            }
        }
        f.message = msg;
    }
}
