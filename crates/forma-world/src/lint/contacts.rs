//! Contact labelling, in two layers.
//!
//! * **Planted points** (`spans`): declared spans from the clip, or auto-labelled per point
//!   from geometry (R3 §4 conventions: height above the nearest static surface ≤ 5 mm AND
//!   tangential speed ≤ 0.1 m/s, with hysteresis so a planted point does not flicker). They
//!   feed the point metrics: M1 skate, M3 contact gap, M11 impact exemption.
//! * **Load-bearing support** (`support`): which contact points can carry load at each frame,
//!   for the dynamics (M4–M8). A limb (foot, hand, pelvis: `Ctx::groups`) is *loaded* while
//!   one of its points is planted (declared span) or, without declarations, while some point
//!   of the limb is within the support band of a surface and slower than the pivot speed (a
//!   rolling or pushing foot pivots about a point that is nearly still, while its other points
//!   move: per-point labelling alone called such a foot airborne). While a limb is loaded, its
//!   support is every one of its points within the band of a surface: the contact polygon of
//!   the limb is the hull of its touching sole points, not only of the points that happen to be
//!   individually planted. This holds for any sole layout (a heel/ball/toe kite or a two-heel,
//!   two-toe rectangle).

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

/// Thresholds of the load-bearing support labelling (see the module docs).
#[derive(Clone, Copy, Debug)]
pub struct SupportRule {
    /// A point within this height of a surface is touching it, m.
    pub band: f64,
    /// A free limb becomes loaded when a touching point is at most this fast, m/s.
    pub pivot_speed: f64,
    /// A loaded limb stays loaded while a point within `exit_band` is at most this fast.
    pub exit_speed: f64,
    /// Hysteresis band for staying loaded, m.
    pub exit_band: f64,
    /// Loaded runs shorter than this many frames are dropped.
    pub min_frames: usize,
}

/// Contact state of a whole clip.
#[derive(Clone, Debug)]
pub struct Contacts {
    pub spans: Vec<Span>,
    /// True when the spans were auto-labelled.
    pub auto: bool,
    /// `on[f][point]` = index of the span holding `point` at clip frame `f`.
    on: Vec<Vec<Option<usize>>>,
    /// Load-bearing support per clip frame: `(point, surface body)`.
    support: Vec<Vec<(usize, Option<usize>)>>,
    /// Clip frames where a limb becomes loaded after being free (touch-downs).
    pub touchdowns: Vec<usize>,
}

impl Contacts {
    fn from_spans(spans: Vec<Span>, frames: usize, points: usize, auto: bool) -> Self {
        let mut on = vec![vec![None; points]; frames];
        for (i, s) in spans.iter().enumerate() {
            for row in on.iter_mut().take(s.f1 + 1).skip(s.f0) {
                row[s.point] = Some(i);
            }
        }
        Self {
            spans,
            auto,
            on,
            support: vec![Vec::new(); frames],
            touchdowns: Vec::new(),
        }
    }

    /// Load-bearing points at clip frame `f` (`(point, surface body)`).
    pub fn support_at(&self, f: usize) -> &[(usize, Option<usize>)] {
        self.support.get(f).map_or(&[], |v| v.as_slice())
    }

    /// Span holding `point` at clip frame `f`.
    pub fn at_frame(&self, f: usize, point: usize) -> Option<&Span> {
        self.on
            .get(f)
            .and_then(|row| row.get(point))
            .and_then(|s| s.map(|i| &self.spans[i]))
    }

    /// True when anything bears load at clip frame `f` (false past the clip's end).
    pub fn any_at_frame(&self, f: usize) -> bool {
        self.support.get(f).is_some_and(|r| !r.is_empty())
    }

    /// Points that may bear load at internal sample `s` (`k` samples per frame): supporting
    /// at either bounding clip frame. Returns `(point, surface body)`, sorted by point.
    pub fn active(&self, s: usize, k: usize) -> Vec<(usize, Option<usize>)> {
        let f0 = s / k;
        let f1 = s.div_ceil(k);
        let mut out: Vec<(usize, Option<usize>)> = self.support_at(f0).to_vec();
        for &(p, b) in self.support_at(f1) {
            if !out.iter().any(|x| x.0 == p) {
                out.push((p, b));
            }
        }
        out.sort_by_key(|x| x.0);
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

/// Declared spans when the clip has any, auto-labelled spans otherwise; then the
/// load-bearing support per frame (`group_of[point]` = limb of each contact point).
#[expect(
    clippy::too_many_arguments,
    reason = "one call site; the inputs are distinct"
)]
pub fn label(
    world: &World,
    sk: &Skeleton,
    clip: &MotionClip,
    track: &Track,
    scene: &Scene,
    th: &Thresholds,
    group_of: &[usize],
    rule: &SupportRule,
) -> Contacts {
    let mut c = label_points(world, sk, clip, track, scene, th);
    add_support(&mut c, track, scene, group_of, rule);
    c
}

/// Height above the nearest surface, tangential speed and body of every point at every clip
/// frame (`INFINITY` with no surface).
fn point_states(
    track: &Track,
    scene: &Scene,
    nf: usize,
    np: usize,
) -> Vec<Vec<(f64, f64, Option<usize>)>> {
    (0..nf)
        .map(|f| {
            let s = track.sample(f);
            (0..np)
                .map(|p| {
                    let pos = track.contact_pos[s][p];
                    let vel = track.contact_vel[s][p];
                    match scene.query(pos) {
                        Some(h) => (h.sdf, perp(vel, h.normal).length(), Some(h.body)),
                        None => (f64::INFINITY, f64::INFINITY, None),
                    }
                })
                .collect()
        })
        .collect()
}

/// Load-bearing support (module docs). Declared clips: a limb is loaded while one of its
/// points has a span; auto-labelled clips: while the pivot rule holds (or a point is planted).
fn add_support(
    c: &mut Contacts,
    track: &Track,
    scene: &Scene,
    group_of: &[usize],
    rule: &SupportRule,
) {
    let nf = c.on.len();
    let np = group_of.len();
    if nf == 0 || np == 0 {
        return;
    }
    let st = point_states(track, scene, nf, np);
    let ng = group_of.iter().copied().max().map_or(0, |g| g + 1);
    let planted = |f: usize, g: usize| (0..np).any(|p| group_of[p] == g && c.on[f][p].is_some());
    let mut loaded = vec![vec![false; ng]; nf];
    for g in 0..ng {
        let pts: Vec<usize> = (0..np).filter(|&p| group_of[p] == g).collect();
        let pivot = |f: usize, band: f64, speed: f64| {
            pts.iter()
                .any(|&p| st[f][p].0 <= band && st[f][p].1 <= speed)
        };
        let mut flags: Vec<bool> = (0..nf).map(|f| planted(f, g)).collect();
        if c.auto {
            let entry = |f: usize| pivot(f, rule.band, rule.pivot_speed);
            let stay = |f: usize| pivot(f, rule.exit_band, rule.exit_speed);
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
                if end + 1 - f0 >= rule.min_frames.max(1) {
                    for x in flags.iter_mut().take(end + 1).skip(f0) {
                        *x = true;
                    }
                }
                f = next;
            }
        }
        for (f, row) in loaded.iter_mut().enumerate() {
            row[g] = flags[f];
            if f > 0 && flags[f] && !flags[f - 1] {
                c.touchdowns.push(f);
            }
        }
    }
    c.touchdowns.sort_unstable();
    c.touchdowns.dedup();
    let _ = scene;
    for f in 0..nf {
        let mut row: Vec<(usize, Option<usize>)> = Vec::new();
        for p in 0..np {
            if !loaded[f][group_of[p]] {
                continue;
            }
            if let Some(si) = c.on[f][p] {
                row.push((p, c.spans[si].body.or(st[f][p].2)));
            } else if st[f][p].0 <= rule.band {
                row.push((p, st[f][p].2));
            }
        }
        c.support[f] = row;
    }
}

/// Declared spans when the clip has any, auto-labelled spans otherwise (planted points only).
fn label_points(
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
