//! Negative controls: known defects injected into clips the lint passes, on recorded human
//! motion (the checked-in CMU fixtures, imported profile) and on the analytic mannequin
//! (planned profile). For every defect the sweep reports the smallest magnitude the target
//! metric catches on every clip it applies to, and which other families changed verdict
//! (cross-talk). The asserts pin the measured detection limits; `FORMA_LINT_CONTROLS_VERBOSE`
//! prints the full sweep.

mod lint_common;
mod lint_controls_common;

use std::collections::BTreeMap;

use forma_world::lint::{label_contacts, lint_clip, LintOptions, SourceMode};
use forma_world::math::{Pose, Quat, V3};
use forma_world::skeleton::{Character, MotionClip, Role};
use forma_world::types::{Report, Severity, World};

const FAMILIES: [&str; 11] = [
    "M1", "M2", "M3", "M4", "M5", "M6", "M7", "M8", "M9", "M11", "M14",
];

/// Worst severity per family. Advisory findings (imported M5, M7 moment, M9, terminal-segment
/// pops) count only when `advisory` is set; unjudged notes never count.
fn verdicts(r: &Report, advisory: bool) -> BTreeMap<&'static str, Severity> {
    let mut out = BTreeMap::new();
    for fam in FAMILIES {
        let sev = r
            .findings
            .iter()
            .filter(|f| f.code.split('_').next() == Some(fam))
            .filter(|f| !f.code.ends_with("_UNJUDGED"))
            .filter(|f| advisory || !f.message.starts_with("advisory"))
            .map(|f| f.severity)
            .max();
        if let Some(s) = sev {
            out.insert(fam, s);
        }
    }
    out
}

struct Case {
    name: String,
    world: World,
    ch: Character,
    clip: MotionClip,
    source: SourceMode,
}

impl Case {
    fn lint(&self, world: &World, clip: &MotionClip) -> Report {
        let opts = LintOptions {
            source: self.source,
            ..Default::default()
        };
        lint_clip(world, &self.ch, clip, &opts)
    }
}

fn real(id: &str) -> Case {
    let l = lint_controls_common::fixture(id).expect("fixture");
    Case {
        name: format!("{id}({})", l.kind),
        world: l.world,
        ch: l.ch,
        clip: l.clip,
        source: SourceMode::Imported,
    }
}

fn synthetic_stand() -> Case {
    let ch = lint_common::standard();
    let world = lint_common::world_with(lint_common::earth(), 0.8, &ch);
    let clip = lint_common::standing_clip(&ch, 60);
    Case {
        name: "mannequin(stand)".into(),
        world,
        ch,
        clip,
        source: SourceMode::Planned,
    }
}

/// A standing mannequin that leaves the ground for a 0.5 s ballistic flight (no contacts
/// declared during it) and lands back, `vx` m/s forward during the flight (0: in place).
fn synthetic_hop(vx: f64) -> Case {
    let ch = lint_common::standard();
    let world = lint_common::world_with(lint_common::earth(), 0.8, &ch);
    let fps = lint_common::FPS;
    let base = lint_common::stand_root(&ch);
    let g = 9.81;
    let t_fl = 0.5;
    let v0 = 0.5 * g * t_fl;
    let (f_up, f_dn) = (15usize, 15 + (t_fl * fps).round() as usize);
    let n = f_dn + 15;
    let frames: Vec<_> = (0..n)
        .map(|f| {
            let t = (f as f64 - f_up as f64) / fps;
            let z = if f > f_up && f < f_dn {
                v0 * t - 0.5 * g * t * t
            } else {
                0.0
            };
            let x = vx * t.clamp(0.0, t_fl);
            let fw = V3::new(ch.forward.x, ch.forward.y, 0.0).normalize_or(V3::NEG_Y);
            lint_common::pose_with(&ch, Pose::from_translation(V3::Z * z + fw * x) * base, &[])
        })
        .collect();
    let mut spans = lint_common::spans_all(&ch, 0, f_up);
    spans.extend(lint_common::spans_all(&ch, f_dn, n - 1));
    let clip = lint_common::clip(&ch, frames, fps, spans, Vec::new());
    Case {
        name: if vx == 0.0 {
            "mannequin(hop)".into()
        } else {
            "mannequin(leap)".into()
        },
        world,
        ch,
        clip,
        source: SourceMode::Planned,
    }
}

/// Clip frames with no load-bearing contact, as the lint labels them.
fn airborne(c: &Case) -> Vec<bool> {
    let opts = LintOptions {
        source: c.source,
        ..Default::default()
    };
    let (_, con) = label_contacts(&c.world, &c.ch, &c.clip, &opts).expect("labels");
    (0..c.clip.frames.len())
        .map(|f| con.support_at(f).is_empty())
        .collect()
}

/// Longest airborne run (first, last frame).
fn flight(c: &Case) -> Option<(usize, usize)> {
    let a = airborne(c);
    let mut best: Option<(usize, usize)> = None;
    let mut f = 0;
    while f < a.len() {
        if a[f] {
            let s = f;
            while f + 1 < a.len() && a[f + 1] {
                f += 1;
            }
            if best.is_none_or(|b| f - s > b.1 - b.0) {
                best = Some((s, f));
            }
        }
        f += 1;
    }
    best
}

fn forward(c: &Case) -> V3 {
    let f = c.ch.forward;
    V3::new(f.x, f.y, 0.0).normalize_or(V3::NEG_Y)
}

#[derive(Clone, Copy, Debug)]
enum Defect {
    /// Planted feet slide: the whole body moves `d` m forward over 0.5 s mid-clip.
    Slide(f64),
    /// Body raised by `h` m for the whole clip (negative: lowered into the floor).
    Raise(f64),
    /// The clip is judged under lunar gravity (Earth motion, Moon declared).
    MoonGravity,
    /// The longest flight's root path replaced by a smoothstep ease between its ends plus a
    /// sine hump of the same apex (the planner test's eased-key jump).
    EasedFlight,
    /// The longest flight keyed at take-off, apex and landing with eased (smoothstep)
    /// interpolation: the default look of a hand-keyed jump.
    EasedKeys,
    /// The support shifted `d` m backward under the body (contact points moved), so the COM
    /// and ZMP sit `d` further toward the toes.
    SoleShift(f64),
    /// Floor friction set `frac` below the friction the clean clip needs (its M6 value).
    FrictionShort(f64),
    /// Planned stand leaned rigidly about the ankles until the COM is `d` m beyond the toes.
    Lean(f64),
    /// One-key rotation glitch of `deg` on the left knee mid-clip.
    Glitch(f64),
    /// Root velocity step of `dv` m/s (sideways) from mid-clip on.
    VelocityStep(f64),
    /// The 0.3 s around the longest flight's landing played `k` times faster.
    CompressLanding(f64),
}

impl Defect {
    /// The families whose job it is to catch the defect. A flight's shape is judged by M4
    /// (arc curvature) and by M3's body float (time off every surface that is not
    /// ballistic), so an eased flight counts as caught by either.
    fn targets(self) -> &'static [&'static str] {
        match self {
            Defect::Slide(_) => &["M1"],
            Defect::Raise(h) if h < 0.0 => &["M2"],
            Defect::Raise(_) => &["M3"],
            Defect::MoonGravity => &["M4"],
            Defect::EasedFlight | Defect::EasedKeys => &["M4", "M3"],
            Defect::SoleShift(_) | Defect::Lean(_) => &["M5"],
            Defect::FrictionShort(_) => &["M6"],
            Defect::Glitch(_) | Defect::VelocityStep(_) => &["M11"],
            Defect::CompressLanding(_) => &["M8"],
        }
    }
}

/// Inject `d` into the case; `None` when the defect does not apply (e.g. no flight).
fn inject(c: &Case, d: Defect) -> Option<(World, Character, MotionClip)> {
    let mut w = c.world.clone();
    let mut ch = c.ch.clone();
    let mut clip = c.clip.clone();
    let n = clip.frames.len();
    let fps = clip.fps;
    let mid = n / 2;
    match d {
        Defect::Slide(dist) => {
            let len = (0.5 * fps).round() as usize;
            let a = mid.saturating_sub(len / 2);
            let fw = forward(c);
            for (f, fr) in clip.frames.iter_mut().enumerate() {
                let u = ((f as f64 - a as f64) / len as f64).clamp(0.0, 1.0);
                fr.root = Pose::from_translation(fw * (dist * u)) * fr.root;
            }
        }
        Defect::Raise(h) => {
            for fr in &mut clip.frames {
                fr.root = Pose::from_translation(V3::Z * h) * fr.root;
            }
        }
        Defect::MoonGravity => {
            flight(c)?;
            w.rules.gravity = lint_common::moon();
        }
        Defect::EasedFlight | Defect::EasedKeys => {
            let (a, b) = flight(c)?;
            let (a, b) = (a.saturating_sub(1), (b + 1).min(n - 1));
            // Work on the pelvis world path (imported clips carry root motion on the root
            // joint, not on `PoseFrame::root`) and shift each frame rigidly onto the new path.
            let root_joint = ch.skeleton.joints.iter().position(|j| j.parent.is_none())?;
            let pel: Vec<V3> = (a..=b)
                .map(|f| ch.skeleton.fk(&clip.frames[f])[root_joint].translation)
                .collect();
            let (pa, pb) = (pel[0], pel[b - a]);
            let lift = |i: usize| pel[i].z - (pa.z + (pb.z - pa.z) * i as f64 / (b - a) as f64);
            let top = (0..=b - a).max_by(|&x, &y| lift(x).total_cmp(&lift(y)))?;
            if top == 0 || top == b - a || lift(top) <= 0.0 {
                return None;
            }
            for f in a + 1..b {
                let i = f - a;
                let u = i as f64 / (b - a) as f64;
                let target = if matches!(d, Defect::EasedFlight) {
                    // Smoothstep between the ends plus a sine hump of the same apex (the
                    // planner discrimination test's eased-key jump).
                    pa + (pb - pa) * lint_common::smoothstep(u)
                        + V3::Z * (lift(top) * (std::f64::consts::PI * u).sin())
                } else {
                    // Keys at take-off, apex and landing, eased in and out of each.
                    let pt = pel[top];
                    let (p0, p1, v) = if i <= top {
                        (pa, pt, i as f64 / top as f64)
                    } else {
                        (pt, pb, (i - top) as f64 / (b - a - top) as f64)
                    };
                    p0 + (p1 - p0) * lint_common::smoothstep(v)
                };
                let fr = &mut clip.frames[f];
                fr.root = Pose::from_translation(target - pel[i]) * fr.root;
            }
        }
        Defect::SoleShift(dist) => {
            // Shift every contact point backward in the world (rest pose) frame.
            let rest = ch.skeleton.fk(&ch.skeleton.rest_frame(Pose::IDENTITY));
            let fw = forward(c);
            for cp in &mut ch.skeleton.contacts {
                let r = rest[cp.joint].rotation;
                cp.local -= r.inverse().mul_vec3(fw * dist);
            }
        }
        Defect::FrictionShort(frac) => {
            let need = c
                .lint(&c.world, &c.clip)
                .findings
                .iter()
                .find(|f| f.code == "M6_FRICTION")
                .map(|f| f.value)?;
            // A clip with no lateral demand (an in-place hop) cannot be starved of friction.
            if need < 0.05 {
                return None;
            }
            for b in &mut w.bodies {
                b.material.friction = need * (1.0 - frac);
            }
        }
        Defect::Lean(dist) => {
            if c.source != SourceMode::Planned {
                return None;
            }
            let base = lint_common::stand_root(&ch);
            let fw = forward(c);
            let beyond = |phi: f64| {
                let fr = lint_common::lean_pose(&ch, base, phi);
                let (pts, com) = lint_common::contacts_and_com(&ch, &fr);
                let toe = pts
                    .iter()
                    .map(|p| p.dot(fw))
                    .fold(f64::NEG_INFINITY, f64::max);
                com.dot(fw) - toe - dist
            };
            // The mannequin faces −Y; a positive rotation about X leans it forward (see
            // lint_dynamics' lean controls).
            let phi = lint_common::bisect(-0.3, 0.6, beyond);
            let fr = lint_common::lean_pose(&ch, base, phi);
            for f in &mut clip.frames {
                *f = fr.clone();
            }
        }
        Defect::Glitch(deg) => {
            let j = ch.skeleton.joint(Role::LeftLowerLeg)?;
            let q = Quat::from_rotation_x(deg.to_radians());
            clip.frames[mid].rot[j] *= q;
        }
        Defect::VelocityStep(dv) => {
            let side = forward(c).cross(V3::Z);
            for (f, fr) in clip.frames.iter_mut().enumerate() {
                let t = (f as f64 - mid as f64).max(0.0) / fps;
                fr.root = Pose::from_translation(side * (dv * t)) * fr.root;
            }
        }
        Defect::CompressLanding(k) => {
            let (_, b) = flight(c)?;
            let half = (0.15 * fps).round() as usize;
            let (a0, a1) = (b.saturating_sub(half), (b + half).min(n - 1));
            // Resample frames a0..=a1 at k× speed (nearest key), shortening the clip.
            let span = a1 - a0;
            let m = ((span as f64) / k).round().max(1.0) as usize;
            let mut frames = clip.frames[..a0].to_vec();
            for i in 0..m {
                let src = a0 + ((i as f64) * k).round() as usize;
                frames.push(clip.frames[src.min(a1)].clone());
            }
            frames.extend_from_slice(&clip.frames[a1..]);
            clip.frames = frames;
            clip.contacts.clear();
            if c.source == SourceMode::Planned {
                return None;
            }
        }
    }
    Some((w, ch, clip))
}

struct Outcome {
    /// The clean clip already fails the target: the case does not apply.
    na: bool,
    caught: bool,
    flagged: bool,
    target: Option<Severity>,
    cross: Vec<String>,
}

fn run_case(c: &Case, d: Defect) -> Option<Outcome> {
    let advisory = matches!(d, Defect::SoleShift(_)) && c.source == SourceMode::Imported;
    let base = verdicts(&c.lint(&c.world, &c.clip), advisory);
    let (w, ch, clip) = inject(c, d)?;
    let opts = LintOptions {
        source: c.source,
        ..Default::default()
    };
    let r = lint_clip(&w, &ch, &clip, &opts);
    if std::env::var_os("FORMA_LINT_CONTROLS_DUMP").is_some() {
        println!("--- {} {d:?}\n{}", c.name, lint_common::dump(&r));
    }
    let after = verdicts(&r, advisory);
    let tgt = d.targets();
    let target = tgt.iter().filter_map(|f| after.get(f).copied()).max();
    // Advisory families never FAIL on imported motion: WARN is their detection.
    let need = if advisory {
        Severity::Warn
    } else {
        Severity::Fail
    };
    let before = tgt
        .iter()
        .filter_map(|f| base.get(f).copied())
        .max()
        .unwrap_or(Severity::Pass);
    let na = before >= need;
    let caught = target.is_some_and(|s| s >= need);
    let flagged = target.is_some_and(|s| s > before);
    let cross = after
        .iter()
        .filter(|(f, s)| !tgt.contains(f) && **s > base.get(*f).copied().unwrap_or(Severity::Pass))
        .map(|(f, s)| format!("{f}:{}", sev_char(*s)))
        .collect();
    Some(Outcome {
        na,
        caught,
        flagged,
        target,
        cross,
    })
}

fn sev_char(s: Severity) -> char {
    match s {
        Severity::Pass => 'P',
        Severity::Warn => 'W',
        Severity::Fail => 'F',
    }
}

/// Sweep `mags` (increasing defect size) over `cases`; returns the smallest magnitude from
/// which every applicable case is caught at it and every larger one.
fn sweep(label: &str, cases: &[&Case], mags: &[f64], make: impl Fn(f64) -> Defect) -> Option<f64> {
    let verbose = std::env::var_os("FORMA_LINT_CONTROLS_VERBOSE").is_some();
    let mut caught_all: Vec<bool> = Vec::new();
    let mut flagged_all: Vec<bool> = Vec::new();
    let mut cross_seen: BTreeMap<String, usize> = BTreeMap::new();
    for &m in mags {
        let mut all = true;
        let mut all_flag = true;
        let mut any = false;
        let mut line = format!("{label:<14} {m:>7.3}:");
        for c in cases {
            let Some(o) = run_case(c, make(m)) else {
                continue;
            };
            if o.na {
                line.push_str(&format!(" {}=n/a", c.name));
                continue;
            }
            any = true;
            all &= o.caught;
            all_flag &= o.flagged;
            for x in &o.cross {
                *cross_seen.entry(x.clone()).or_default() += 1;
            }
            line.push_str(&format!(
                " {}={}{}",
                c.name,
                o.target.map_or('-', sev_char),
                if o.cross.is_empty() {
                    String::new()
                } else {
                    format!("[{}]", o.cross.join(","))
                }
            ));
        }
        if verbose {
            println!("{line}");
        }
        caught_all.push(any && all);
        flagged_all.push(any && all_flag);
    }
    let smallest = |v: &[bool]| {
        (0..mags.len())
            .find(|&i| v[i..].iter().all(|&c| c))
            .map(|i| mags[i])
    };
    let found = smallest(&caught_all);
    let flagged = smallest(&flagged_all);
    let txt = |x: Option<f64>| x.map_or("none in sweep".to_string(), |m| format!("{m}"));
    println!(
        "NEG {label:<14} smallest caught: {}  (flagged from {})  cross-talk: {:?}",
        txt(found),
        txt(flagged),
        cross_seen
    );
    found
}

fn refs(v: &[Case]) -> Vec<&Case> {
    v.iter().collect()
}

fn real_cases(ids: &[&str]) -> Vec<Case> {
    ids.iter().map(|id| real(id)).collect()
}

#[test]
fn fixtures_pass_sound_metrics() {
    // Families declared sound on imported motion (lint 2) and the fixtures' measured
    // verdicts. 16_35 (run) has 2-frame flights at 24 fps: M4 unjudged, everything else
    // judged.
    let sound = ["M1", "M2", "M3", "M4", "M6", "M7", "M8", "M11", "M14"];
    // Known capture artefacts (measured, see docs/world/lint_changelog.md): 16_01's left
    // hand marker steps 5.8 m/s at f39 (7.2 m/s at 120 fps), far from any load change;
    // 16_35 needs μ 0.71 (WARN) at 24 fps from a one-frame COM acceleration spike of the
    // decimation (passes at 120 fps, p99 0.44).
    let known: [(&str, &str); 2] = [("16_01", "M11"), ("16_35", "M6")];
    let mut bad = Vec::new();
    for (id, _) in lint_controls_common::FIXTURES {
        let c = real(id);
        let r = c.lint(&c.world, &c.clip);
        let v = verdicts(&r, false);
        for fam in sound {
            if known.contains(&(id, fam)) {
                continue;
            }
            if let Some(s) = v.get(fam).filter(|s| **s != Severity::Pass) {
                let why: Vec<_> = r
                    .findings
                    .iter()
                    .filter(|f| f.code.split('_').next() == Some(fam))
                    .filter(|f| f.severity == *s)
                    .map(|f| format!("{} {:.2} {}", f.code, f.value, f.message))
                    .collect();
                bad.push(format!("{id} {fam} {s:?}: {}", why.join("; ")));
            }
        }
    }
    assert!(
        bad.is_empty(),
        "sound families failing:\n{}",
        bad.join("\n")
    );
}

#[test]
fn negative_controls_real() {
    let stand = real_cases(&["140_07"]);
    let walks = real_cases(&["16_15", "16_17"]);
    let jump = real_cases(&["16_01"]);
    let all = real_cases(&["140_07", "16_15", "16_01", "16_35", "16_17"]);
    let st_wk: Vec<&Case> = stand.iter().chain(walks.iter()).collect();

    let slide = sweep(
        "slide m",
        &st_wk,
        &[0.005, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.08, 0.12],
        Defect::Slide,
    );
    let raise = sweep(
        "raise m",
        &refs(&all),
        &[0.005, 0.01, 0.02, 0.03, 0.04, 0.06],
        Defect::Raise,
    );
    let lower = sweep(
        "lower m",
        &refs(&all),
        &[0.005, 0.01, 0.02, 0.03, 0.04, 0.06],
        |h| Defect::Raise(-h),
    );
    let moon = sweep("moon gravity", &refs(&jump), &[1.0], |_| {
        Defect::MoonGravity
    });
    let eased = sweep("eased flight", &refs(&jump), &[1.0], |_| {
        Defect::EasedFlight
    });
    let keys = sweep("eased keys", &refs(&jump), &[1.0], |_| Defect::EasedKeys);
    let zmp = sweep(
        "sole shift m",
        &refs(&stand),
        &[0.02, 0.04, 0.06, 0.08, 0.1, 0.12, 0.15, 0.2],
        Defect::SoleShift,
    );
    let mu = sweep(
        "mu shortfall",
        &refs(&all),
        &[0.02, 0.05, 0.1, 0.2, 0.4],
        Defect::FrictionShort,
    );
    let glitch = sweep(
        "glitch deg",
        &refs(&all),
        &[2.0, 5.0, 8.0, 10.0, 12.0, 15.0, 20.0, 30.0],
        Defect::Glitch,
    );
    let vstep = sweep(
        "vel step m/s",
        &refs(&all),
        &[0.25, 0.5, 1.0, 2.0, 3.0, 4.0, 6.0],
        Defect::VelocityStep,
    );
    let land = sweep(
        "landing x",
        &refs(&jump),
        &[1.5, 2.0, 3.0, 4.0],
        Defect::CompressLanding,
    );
    // Pinned detection limits (measured, lint 2; see docs/world/lint_changelog.md). A slide
    // FAILs from 12 cm (WARN from 4 cm on the walks, 3 cm on the stand): the imported slide
    // bound is the planted-drift WARN bound doubled, because the loaded pivot is a discrete
    // sole point.
    assert!(slide.is_some_and(|d| d <= 0.12), "slide {slide:?}");
    assert!(raise.is_some_and(|h| h <= 0.03), "raise {raise:?}");
    assert!(lower.is_some_and(|h| h <= 0.06), "lower {lower:?}");
    assert_eq!(
        moon,
        Some(1.0),
        "Earth jump under Moon gravity must fail M4"
    );
    // Eased flights FAIL M3's body float (off every surface, not ballistic); the sine hump
    // also WARNs M4 (17 %BW), the apex-keyed ease leaves too few airborne keys to fit.
    assert_eq!(eased, Some(1.0), "eased flight must fail");
    assert_eq!(keys, Some(1.0), "eased keys must fail");
    assert!(mu.is_some_and(|m| m <= 0.05), "mu shortfall {mu:?}");
    // A one-key knee glitch is caught from 5° away from load changes; within one stride of
    // a load change of that leg (including one the glitch causes by lifting the foot) the
    // leg chain is judged at the 15° load-change bound, so every clip is caught from 20°.
    assert!(glitch.is_some_and(|g| g <= 20.0), "glitch {glitch:?}");
    assert!(vstep.is_some_and(|v| v <= 3.0), "velocity step {vstep:?}");
    let _ = (zmp, land);
}

#[test]
fn negative_controls_synthetic() {
    let stand = synthetic_stand();
    let hop = synthetic_hop(0.0);
    let leap = synthetic_hop(1.0);
    let s = [&stand];
    let slide = sweep(
        "syn slide m",
        &s,
        &[0.0025, 0.005, 0.01, 0.015, 0.02, 0.03],
        Defect::Slide,
    );
    let raise = sweep(
        "syn raise m",
        &s,
        &[0.0025, 0.005, 0.01, 0.02, 0.03, 0.04],
        Defect::Raise,
    );
    let lower = sweep(
        "syn lower m",
        &s,
        &[0.0025, 0.005, 0.01, 0.02, 0.03, 0.04],
        |h| Defect::Raise(-h),
    );
    let moon = sweep("syn moon", &[&hop], &[1.0], |_| Defect::MoonGravity);
    let eased = sweep("syn eased", &[&hop], &[1.0], |_| Defect::EasedFlight);
    let keys = sweep("syn eased keys", &[&hop], &[1.0], |_| Defect::EasedKeys);
    let zmp = sweep(
        "syn lean m",
        &s,
        &[0.005, 0.01, 0.02, 0.03, 0.05, 0.08],
        Defect::Lean,
    );
    let mu = sweep(
        "syn mu short",
        &[&leap],
        &[0.02, 0.05, 0.1, 0.2, 0.4],
        Defect::FrictionShort,
    );
    let glitch = sweep(
        "syn glitch deg",
        &s,
        &[2.0, 5.0, 8.0, 10.0, 12.0, 15.0],
        Defect::Glitch,
    );
    let vstep = sweep(
        "syn vel step",
        &s,
        &[0.25, 0.5, 0.75, 1.0, 2.0],
        Defect::VelocityStep,
    );
    assert!(slide.is_some_and(|d| d <= 0.03), "slide {slide:?}");
    assert!(raise.is_some_and(|h| h <= 0.04), "raise {raise:?}");
    assert!(lower.is_some_and(|h| h <= 0.03), "lower {lower:?}");
    assert_eq!(moon, Some(1.0));
    assert_eq!(eased, Some(1.0));
    assert_eq!(keys, Some(1.0));
    // WARN from 0.5 cm beyond the toes, FAIL from 3 cm (planned M5 bounds).
    assert!(zmp.is_some_and(|d| d <= 0.03), "lean {zmp:?}");
    assert!(mu.is_some_and(|m| m <= 0.1), "mu shortfall {mu:?}");
    // Specificity: a lean that keeps the COM 2 cm inside the toes is not a ZMP defect.
    let inside = run_case(&stand, Defect::Lean(-0.02)).expect("lean applies");
    assert_eq!(
        inside.target,
        Some(Severity::Pass),
        "lean 2 cm inside the toes"
    );
    assert!(glitch.is_some_and(|g| g <= 12.0), "glitch {glitch:?}");
    assert!(vstep.is_some_and(|v| v <= 1.0), "velocity step {vstep:?}");
}
