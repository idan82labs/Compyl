//! Contact labelling: declared spans from the clip, or auto-labelled from geometry
//! (R3 §4 conventions: height above the nearest static surface ≤ 5 mm AND tangential speed
//! ≤ 0.1 m/s, with hysteresis so a planted point does not flicker).

use crate::lint::kin::Track;
use crate::lint::scene::Scene;
use crate::lint::{perp, Thresholds};
use crate::skeleton::{MotionClip, Skeleton};
use crate::types::World;

/// One contact span on clip frames.
#[derive(Clone, Debug, PartialEq)]
pub struct Span {
    /// Index into `Skeleton::contacts`.
    pub point: usize,
    /// Inclusive clip-frame indices.
    pub f0: usize,
    pub f1: usize,
    /// World body the point rests on, when known.
    pub body: Option<usize>,
}

/// Contact state of a whole clip.
#[derive(Clone, Debug)]
pub struct Contacts {
    pub spans: Vec<Span>,
    /// True when the spans were auto-labelled.
    pub auto: bool,
    /// `on[f][point]` = index of the span holding `point` at clip frame `f`.
    on: Vec<Vec<Option<usize>>>,
}

impl Contacts {
    fn from_spans(spans: Vec<Span>, frames: usize, points: usize, auto: bool) -> Self {
        let mut on = vec![vec![None; points]; frames];
        for (i, s) in spans.iter().enumerate() {
            for row in on.iter_mut().take(s.f1 + 1).skip(s.f0) {
                row[s.point] = Some(i);
            }
        }
        Self { spans, auto, on }
    }

    /// Span holding `point` at clip frame `f`.
    pub fn at_frame(&self, f: usize, point: usize) -> Option<&Span> {
        self.on
            .get(f)
            .and_then(|row| row.get(point))
            .and_then(|s| s.map(|i| &self.spans[i]))
    }

    /// True when any point is in contact at clip frame `f` (false past the clip's end).
    pub fn any_at_frame(&self, f: usize) -> bool {
        self.on
            .get(f)
            .is_some_and(|r| r.iter().any(Option::is_some))
    }

    /// Points that may bear load at internal sample `s` (`k` samples per frame): in contact
    /// at either bounding clip frame. Returns `(point, span index)`.
    pub fn active(&self, s: usize, k: usize) -> Vec<(usize, usize)> {
        let f0 = s / k;
        let f1 = s.div_ceil(k);
        let mut out = Vec::new();
        let npts = self.on.first().map_or(0, |r| r.len());
        for p in 0..npts {
            let a = self.on.get(f0).and_then(|r| r[p]);
            let b = self.on.get(f1).and_then(|r| r[p]);
            if let Some(i) = a.or(b) {
                out.push((p, i));
            }
        }
        out
    }

    /// True when `point` is in contact at both clip frames bounding sample `s`.
    pub fn held(&self, s: usize, k: usize, point: usize) -> bool {
        let f0 = s / k;
        let f1 = s.div_ceil(k);
        let get = |f: usize| self.on.get(f).and_then(|r| r.get(point)).copied().flatten();
        get(f0).is_some() && get(f1).is_some()
    }
}

/// Declared spans when the clip has any, auto-labelled spans otherwise.
pub fn label(
    world: &World,
    sk: &Skeleton,
    clip: &MotionClip,
    track: &Track,
    scene: &Scene,
    th: &Thresholds,
) -> Contacts {
    let nf = clip.frames.len();
    let np = sk.contacts.len();
    if !clip.contacts.is_empty() {
        let spans = clip
            .contacts
            .iter()
            .filter(|c| c.point < np && c.f0 <= c.f1 && c.f0 < nf)
            .map(|c| Span {
                point: c.point,
                f0: c.f0,
                f1: c.f1.min(nf - 1),
                body: c
                    .surface
                    .as_ref()
                    .and_then(|name| world.bodies.iter().position(|b| &b.name == name)),
            })
            .collect();
        return Contacts::from_spans(spans, nf, np, false);
    }
    Contacts::from_spans(auto_label(track, scene, th, nf, np), nf, np, true)
}

/// Auto-label contact spans from heights and tangential speeds at clip frames.
///
/// A span opens on a frame meeting the entry condition (height and speed thresholds) and
/// stays open while the looser exit condition holds, so a planted point does not flicker.
/// Its end is then trimmed back to the last frame that meets the entry condition: the
/// hysteresis band bridges noise inside a span but never extends it into a lift-off.
pub fn auto_label(
    track: &Track,
    scene: &Scene,
    th: &Thresholds,
    nf: usize,
    np: usize,
) -> Vec<Span> {
    let mut spans = Vec::new();
    for p in 0..np {
        let state: Vec<(f64, f64, Option<usize>)> = (0..nf)
            .map(|f| {
                let s = track.sample(f);
                let pos = track.contact_pos[s][p];
                let vel = track.contact_vel[s][p];
                match scene.query(pos) {
                    Some(h) => (h.sdf, perp(vel, h.normal).length(), Some(h.body)),
                    None => (f64::INFINITY, f64::INFINITY, None),
                }
            })
            .collect();
        let entry = |f: usize| state[f].0 <= th.contact_height && state[f].1 <= th.contact_speed;
        let stay =
            |f: usize| state[f].0 <= th.contact_exit_height && state[f].1 <= th.contact_exit_speed;
        let mut f = 0;
        while f < nf {
            if !entry(f) {
                f += 1;
                continue;
            }
            let f0 = f;
            let mut end = f;
            while end + 1 < nf && stay(end + 1) {
                end += 1;
            }
            let next = end + 1;
            while end > f0 && !entry(end) {
                end -= 1;
            }
            if end + 1 - f0 >= th.contact_min_frames.max(1) {
                spans.push(Span {
                    point: p,
                    f0,
                    f1: end,
                    body: state[f0].2,
                });
            }
            f = next;
        }
    }
    spans
}
