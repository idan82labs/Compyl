//! The `act` tool: character actions and prop simulation.
//!
//! `act hero: walk(to=chair) > sit(on=chair) [seed=N] [variation=V] [n=K] [force] [dry]`
//! plans `n` seeded candidates, lints each (M13 targets derived from the actions), keeps the
//! one with the best lint score and, when it has no FAIL finding (or `force` is given),
//! writes it into the working copy with `motion.push`, then reads the bones back from Blender
//! and compares them with the plan ("bake" error). `act props: simulate(t=5)` does the same
//! for the scene's dynamic bodies with `physics.push`. `act report` prints the full lint
//! report of the last call.
//!
//! Every write is one entry of the session's change list (`tx list`): a snapshot of the
//! channels it touches, the scene frame range, and the push itself, reverted newest first.

use std::collections::BTreeMap;

use serde_json::{json, Value};

use super::common::{put_err, Err, R};
use super::names;
use super::reply::{n, Answer, Line, Out};
use super::session::{PushRec, Session};
use crate::bridge::{
    write_bake, ArmatureKeys, BakePackage, BakeProvenance, CallError, LintSummary, LoadedScene,
    ObjectTracks,
};
use crate::ingest::Ingested;
use crate::lint::{
    self, format_report, summary_values, Header, LintOptions, TargetGoal, TargetPoint, TaskTarget,
};
use crate::math::{Pose, V3};
use crate::motion::{self, Action, Hand, Plan, PlanOptions, Target};
use crate::oracle::affordance::{affordances, AffordanceParams, SurfaceKind};
use crate::rng::Rng;
use crate::sim::{self, SimOptions};
use crate::skeleton::{Character, ContactKind, MotionClip, PhaseKind, Role};
use crate::types::{BodyKind, Report, Severity, Trajectory};

/// Read-back tolerance for deform rigs and directly keyed objects: degrees, millimetres
/// (PLAN T5).
pub const TOL_DEFORM: (f64, f64) = (0.05, 0.1);
/// Read-back tolerance for control rigs (keys on a proxy armature): degrees, millimetres.
pub const TOL_CONTROL: (f64, f64) = (0.5, 1.0);
/// Default number of candidates.
pub const DEFAULT_N: usize = 4;
/// Default variation of the candidates (0..1).
pub const DEFAULT_VARIATION: f64 = 0.5;

const EXAMPLE: &str = "act hero: walk(to=chair) > sit(on=chair) n=4";
const REPORT_FILE: &str = "act/last_report.txt";

impl From<CallError> for Err {
    fn from(e: CallError) -> Self {
        let msg = match &e {
            CallError::Command { message, .. } => message.clone(),
            other => other.to_string(),
        };
        Err::new(e.code(), msg)
    }
}

#[derive(Clone, Debug, Default)]
struct Opts {
    seed: Option<u64>,
    variation: Option<f64>,
    n: Option<usize>,
    force: bool,
    dry: bool,
}

/// Splits trailing options (`seed=3 n=8 force dry variation=0.2`) off the action text.
fn split_opts(text: &str) -> R<(String, Opts)> {
    let mut o = Opts::default();
    let mut rest = text.trim_end().to_string();
    loop {
        let (head, tok) = match rest.rfind(char::is_whitespace) {
            Some(p) => (
                rest[..p].trim_end().to_string(),
                rest[p..].trim().to_string(),
            ),
            None => (String::new(), rest.trim().to_string()),
        };
        let bad = |k: &str, v: &str, want: &str| {
            Err::new(
                "BAD_ARG",
                format!("{k}={v}: needs {want}; example: {EXAMPLE}"),
            )
        };
        match tok.split_once('=') {
            _ if tok == "force" => o.force = true,
            _ if tok == "dry" => o.dry = true,
            Some(("seed", v)) => {
                o.seed = Some(v.parse().map_err(|_| bad("seed", v, "a whole number"))?);
            }
            Some(("n", v)) => {
                let k: usize = v.parse().map_err(|_| bad("n", v, "1..32"))?;
                if !(1..=32).contains(&k) {
                    return Err(bad("n", v, "1..32"));
                }
                o.n = Some(k);
            }
            Some(("variation", v)) => {
                let x: f64 = v.parse().map_err(|_| bad("variation", v, "0..1"))?;
                if !(0.0..=1.0).contains(&x) {
                    return Err(bad("variation", v, "0..1"));
                }
                o.variation = Some(x);
            }
            _ => break,
        }
        rest = head;
        if rest.is_empty() {
            break;
        }
    }
    Ok((rest, o))
}

/// Checks the syntax of an `act` text without a session (used by the SPEC test).
pub fn check_syntax(text: &str) -> Result<(), String> {
    let t = text.trim();
    if t == "report" {
        return Ok(());
    }
    let (who, rest) = t
        .split_once(':')
        .ok_or("expected '<character>: <actions>'")?;
    let (acts, _) = split_opts(rest).map_err(|e| e.lines.join(" "))?;
    if who.trim() == "props" {
        return parse_simulate(&acts, 1.0)
            .map(|_| ())
            .map_err(|e| e.lines.join(" "));
    }
    motion::parse_actions(&acts)
        .map(|_| ())
        .map_err(|e| e.to_string())
}

pub fn run(s: &mut Session, text: &str) -> (Out, bool) {
    let mut out = Out::new("act");
    out.more_findings = "act report".into();
    out.header = format!("ACT r{}", s.state.revision);
    let t = text.trim();
    if t == "report" || t == "report()" {
        match std::fs::read_to_string(s.dir.join(REPORT_FILE)) {
            Ok(r) => {
                let lines: Vec<String> = r.lines().map(str::to_string).collect();
                out.answer(Answer {
                    lines,
                    json: json!({"report": r}),
                    more: None,
                });
            }
            Err(_) => put_err(
                &mut out,
                Err::new("NO_REPORT", "no act call yet in this session"),
            ),
        }
        return (out, true);
    }
    let Some((who, rest)) = t.split_once(':') else {
        put_err(
            &mut out,
            Err::new(
                "PARSE",
                format!("expected '<character>: <actions>' or 'props: simulate(t=5)'; example: {EXAMPLE}"),
            ),
        );
        return (out, false);
    };
    let who = who.trim();
    let r = split_opts(rest).and_then(|(acts, o)| {
        if acts.trim().is_empty() {
            return Err(Err::new(
                "PARSE",
                format!("no actions after '{who}:'; example: {EXAMPLE}"),
            ));
        }
        let ing = s.ingested().map_err(Err::from)?;
        if who == "props" && ing.char_info("props").is_none() {
            props(s, &ing, acts.trim(), &o, &mut out)
        } else {
            character(s, &ing, who, acts.trim(), &o, &mut out)
        }
    });
    if let Err(e) = r {
        put_err(&mut out, e);
    }
    (out, false)
}

// ------------------------------------------------------------------------------- targets

fn validate_targets(ing: &Ingested, acts: &[Action], out: &mut Out) -> R<()> {
    let check = |name: &str| -> R<()> {
        if ing.body_index(name).is_some() {
            return Ok(());
        }
        let msg = if ing.char_info(name).is_some() {
            format!("'{name}' is a character; targets are bodies or points (x, y, z)")
        } else {
            format!(
                "no body named '{name}'{}",
                names::hint(name, ing.world.bodies.iter().map(|b| b.name.as_str()))
            )
        };
        Err(Err::new("UNKNOWN_NAME", msg))
    };
    let mut seats: Option<Vec<String>> = None;
    for a in acts {
        match a {
            Action::Walk {
                to: Target::Body(b),
                ..
            }
            | Action::Reach {
                target: Target::Body(b),
                ..
            }
            | Action::Jump {
                to: Target::Body(b),
            }
            | Action::Turn {
                to: Some(Target::Body(b)),
                ..
            }
            | Action::LookAt {
                target: Some(Target::Body(b)),
            } => check(b)?,
            Action::Sit { on } => {
                check(on)?;
                let seats = seats.get_or_insert_with(|| {
                    affordances(&ing.world, &AffordanceParams::default())
                        .surfaces
                        .iter()
                        .filter(|s| s.kind == SurfaceKind::Seat)
                        .map(|s| s.body.clone())
                        .collect()
                });
                if !seats.contains(on) {
                    let list = if seats.is_empty() {
                        "none found".to_string()
                    } else {
                        seats.join(", ")
                    };
                    out.findings.push(Line {
                        sev: Severity::Warn,
                        code: "NOT_A_SEAT".into(),
                        subject: on.clone(),
                        message: format!("no seat surface found on it (seats: {list})"),
                        fix: Some("ask affordances(kind=seat)".into()),
                        how: crate::types::Provenance::Exact,
                        value: 0.0,
                        limit: 0.0,
                        unit: String::new(),
                    });
                }
            }
            _ => {}
        }
    }
    Ok(())
}

/// The point on the hand the planner aims at a reach target: the palm centre, half the hand
/// length along the hand bone.
fn palm(ch: &Character, side: usize) -> Option<TargetPoint> {
    let role = if side == 0 {
        Role::LeftHand
    } else {
        Role::RightHand
    };
    let j = ch.skeleton.joint(role)?;
    let hl = ch.skeleton.joints[j].length.max(0.02 * ch.height);
    Some(TargetPoint::Joint {
        joint: j,
        local: V3::new(0.0, 0.5 * hl, 0.0),
    })
}

/// M13 targets derived from the actions: the seat under the pelvis while sitting, the hand
/// at the reach point while holding, a heel on the landing surface after a jump.
fn targets(ch: &Character, acts: &[Action], p: &Plan) -> Vec<TaskTarget> {
    let mut out = Vec::new();
    let sits: Vec<_> = p
        .clip
        .phases
        .iter()
        .filter(|ph| ph.kind == PhaseKind::Sit)
        .collect();
    let flights: Vec<_> = p
        .clip
        .phases
        .iter()
        .filter(|ph| ph.kind == PhaseKind::Flight)
        .collect();
    let last = p.clip.frames.len().saturating_sub(1);
    let pelvis = ch
        .skeleton
        .contacts
        .iter()
        .chain(p.derived_points.iter())
        .find(|c| c.kind == ContactKind::Pelvis)
        .map(|c| TargetPoint::Joint {
            joint: c.joint,
            local: c.local,
        });
    let heel = ch
        .skeleton
        .contacts
        .iter()
        .position(|c| c.kind == ContactKind::Heel);
    let (mut si, mut ri, mut ji) = (0usize, 0usize, 0usize);
    for a in acts {
        match a {
            Action::Sit { on } => {
                if let (Some(ph), Some(pt)) = (sits.get(si), pelvis.clone()) {
                    out.push(TaskTarget::pelvis(
                        &format!("sit on {on}"),
                        pt,
                        TargetGoal::Surface(on.clone()),
                        Some((ph.f0 + ph.f1) / 2),
                    ));
                }
                si += 1;
            }
            Action::Reach { hand, target } => {
                if let Some(&(side, tp, f0, f1)) = p.reach_holds.get(ri) {
                    let want = usize::from(*hand == Hand::Right);
                    if let Some(pt) = palm(ch, side) {
                        let what = match target {
                            Target::Body(b) => b.clone(),
                            Target::Point(v) => super::reply::v3(*v),
                        };
                        if side == want {
                            out.push(TaskTarget::hand(
                                &format!("reach {what}"),
                                pt,
                                TargetGoal::Point(tp),
                                Some((f0 + f1) / 2),
                            ));
                        }
                    }
                }
                ri += 1;
            }
            Action::Jump {
                to: Target::Body(b),
            } => {
                if let (Some(ph), Some(h)) = (flights.get(ji), heel) {
                    let settle = (0.2 * p.clip.fps).round() as usize;
                    out.push(TaskTarget::hand(
                        &format!("land on {b}"),
                        TargetPoint::Contact(h),
                        TargetGoal::Surface(b.clone()),
                        Some((ph.f1 + 1 + settle).min(last)),
                    ));
                }
                ji += 1;
            }
            Action::Jump { .. } => ji += 1,
            _ => {}
        }
    }
    out
}

// ------------------------------------------------------------------------------- findings

fn sev_word(s: Severity) -> &'static str {
    match s {
        Severity::Fail => "FAIL",
        Severity::Warn => "WARN",
        Severity::Pass => "PASS",
    }
}

/// FAIL/WARN lines, one per (code, subject): the first worst finding with its frame range,
/// plus how many more spans share the code.
fn finding_lines(rep: &Report, out: &mut Out) {
    let mut groups: BTreeMap<(String, String), Vec<&crate::types::Finding>> = BTreeMap::new();
    for f in rep.findings.iter().filter(|f| f.severity != Severity::Pass) {
        groups
            .entry((f.code.clone(), f.subject.clone()))
            .or_default()
            .push(f);
    }
    for ((_, subject), fs) in groups {
        let worst = fs
            .iter()
            .map(|f| f.severity)
            .max()
            .unwrap_or(Severity::Warn);
        let mut sel: Vec<_> = fs.iter().filter(|f| f.severity == worst).collect();
        sel.sort_by_key(|f| f.frames.map_or(i32::MIN, |r| r.0));
        let f = sel[0];
        let mut l = Line::from_finding(f);
        let mut msg = f.message.trim().to_string();
        if let Some(r) = msg.strip_prefix(&format!("{subject} ")) {
            msg = r.to_string();
        }
        let frames = match f.frames {
            Some((a, b)) if a == b => format!("f{a} "),
            Some((a, b)) => format!("f{a}-f{b} "),
            None => String::new(),
        };
        let more = if fs.len() > 1 {
            format!(" (+{} more)", fs.len() - 1)
        } else {
            String::new()
        };
        l.message = format!("{frames}{msg}{more}");
        out.findings.push(l);
    }
}

fn lint_word(rep: &Report) -> String {
    let fails = rep.fails();
    let warns = rep
        .findings
        .iter()
        .filter(|f| f.severity == Severity::Warn)
        .count();
    let mut s = match rep.worst() {
        Severity::Pass => "LINT PASS".to_string(),
        Severity::Warn => format!("LINT WARN {warns}W"),
        Severity::Fail => format!("LINT FAIL {fails}F {warns}W"),
    };
    let v = summary_values(rep);
    if let Some(x) = v.skate_mm_per_frame {
        s.push_str(&format!(" skate {}mm/f", n(x, 1)));
    }
    if let Some(x) = v.max_penetration_mm {
        s.push_str(&format!(" pen {}mm", n(x, 1)));
    }
    if let Some(x) = v.min_zmp_margin_cm {
        s.push_str(&format!(" zmp {}cm", n(x, 1)));
    }
    s
}

fn summary_json(rep: &Report) -> Value {
    let l = LintSummary::from_report(rep);
    json!({"worst": l.worst, "fails": l.fails, "warns": l.warns, "codes": l.codes,
           "score": lint::score(rep)})
}

/// Why nothing can be written, if so.
fn cannot_write(s: &Session) -> Option<String> {
    match s.state.source.as_ref().map(|x| x.kind.as_str()) {
        Some("blend") => {}
        Some(k) => return Some(format!("{k} sources have no file to write")),
        None => return Some("no scene open".into()),
    }
    if !s.blender_available() {
        return Some("Blender is not available (set FORMA_BLENDER or FORMA_BLENDER_PY)".into());
    }
    None
}

/// The gate: returns true when the call may write.
fn gate(
    who: &str,
    acts: &str,
    o: &Opts,
    rep: &Report,
    s: &Session,
    out: &mut Out,
    j: &mut Value,
) -> bool {
    if o.dry {
        out.sub.push("dry: nothing written".into());
        j["written"] = json!(false);
        return false;
    }
    let fails = rep.fails();
    if fails > 0 && !o.force {
        let mut keep = String::new();
        if let Some(x) = o.seed {
            keep.push_str(&format!(" seed={x}"));
        }
        if let Some(x) = o.variation {
            keep.push_str(&format!(" variation={x}"));
        }
        let base = format!("act {who}: {acts}{keep}");
        let same_n = o.n.map_or(String::new(), |k| format!(" n={k}"));
        let nn = (o.n.unwrap_or(DEFAULT_N).max(4) * 2).min(32);
        out.fail(
            "LINT_FAIL",
            vec![
                format!("{fails} FAIL finding(s); nothing written"),
                format!("more candidates: {base} n={nn}"),
                format!("write it anyway: {base}{same_n} force"),
            ],
            json!({"fails": fails}),
        );
        j["written"] = json!(false);
        return false;
    }
    if let Some(why) = cannot_write(s) {
        out.sub.push(format!("not written: {why}"));
        j["written"] = json!(false);
        return false;
    }
    true
}

fn save_report(s: &Session, text: &str) {
    let p = s.dir.join(REPORT_FILE);
    if let Some(d) = p.parent() {
        let _ = std::fs::create_dir_all(d);
    }
    let _ = std::fs::write(p, text);
}

// ------------------------------------------------------------------------------- character

struct Cand {
    seed: u64,
    plan: Plan,
    report: Report,
    score: f64,
}

fn character(
    s: &mut Session,
    ing: &Ingested,
    who: &str,
    acts_text: &str,
    o: &Opts,
    out: &mut Out,
) -> R<()> {
    let ci = match ing.char_info(who) {
        Some(c) => c,
        None => {
            let msg = if ing.body_index(who).is_some() {
                format!("'{who}' is a rigid body, not a character; props move with 'act props: simulate(t=5)'")
            } else {
                let all: Vec<&str> = ing.chars.iter().map(|c| c.name.as_str()).collect();
                let h = names::hint(who, all.iter().copied());
                if h.is_empty() {
                    format!(
                        "no character named '{who}'; characters: {}",
                        if all.is_empty() {
                            "none".to_string()
                        } else {
                            all.join(", ")
                        }
                    )
                } else {
                    format!("no character named '{who}'{h}")
                }
            };
            return Err(Err::new("UNKNOWN_NAME", msg));
        }
    };
    let Some(idx) = ci.built else {
        return Err(Err::new(
            "CHAR_NOT_BUILT",
            format!(
                "{who} could not be built: {}",
                ci.refused
                    .clone()
                    .unwrap_or_else(|| "unknown reason".into())
            ),
        ));
    };
    let ch = &ing.world.characters[idx];
    let acts = motion::parse_actions(acts_text).map_err(|e| {
        Err::new(
            "PARSE",
            format!(
                "{}; actions: walk turn stand wait sit reach jump look; example: {EXAMPLE}",
                e.to_string().trim_start_matches("invalid: ")
            ),
        )
    })?;
    validate_targets(ing, &acts, out)?;

    let seed = o.seed.unwrap_or_else(|| s.seed());
    let var = o.variation.unwrap_or(DEFAULT_VARIATION);
    let nc = o.n.unwrap_or(DEFAULT_N);
    let mut cands: Vec<Cand> = Vec::new();
    let mut first_err: Option<String> = None;
    for i in 0..nc {
        let si = if i == 0 {
            seed
        } else {
            Rng::stream(seed, i as u64).next_u64()
        };
        let po = PlanOptions {
            seed: si,
            variation: var,
            ..PlanOptions::default()
        };
        match motion::plan(&ing.world, ch, &acts, &po) {
            Ok(p) => {
                let lo = LintOptions {
                    targets: targets(ch, &acts, &p),
                    ..LintOptions::default()
                };
                let report = lint::lint_clip(&ing.world, ch, &p.clip, &lo);
                let score = lint::score(&report);
                cands.push(Cand {
                    seed: si,
                    plan: p,
                    report,
                    score,
                });
            }
            Err(e) => {
                if first_err.is_none() {
                    first_err = Some(e.to_string());
                }
            }
        }
    }
    if cands.is_empty() {
        let e = first_err.unwrap_or_else(|| "no candidate".into());
        return Err(Err::new(
            "PLAN_FAILED",
            e.trim_start_matches("invalid: ").to_string(),
        ));
    }
    // Best: highest score, then fewest FAIL, then fewest findings, then lowest index.
    let best = (0..cands.len())
        .min_by(|&a, &b| {
            let (x, y) = (&cands[a], &cands[b]);
            y.score
                .total_cmp(&x.score)
                .then(x.report.fails().cmp(&y.report.fails()))
                .then(
                    x.report
                        .findings
                        .iter()
                        .filter(|f| f.severity != Severity::Pass)
                        .count()
                        .cmp(
                            &y.report
                                .findings
                                .iter()
                                .filter(|f| f.severity != Severity::Pass)
                                .count(),
                        ),
                )
                .then(a.cmp(&b))
        })
        .unwrap_or(0);
    let c = &cands[best];
    let clip = &c.plan.clip;
    let nf = clip.frames.len();
    let f0 = clip.frame_start;
    let f1 = f0 + nf as i32 - 1;

    // Full report for `act report`.
    let lo = LintOptions::default();
    let mut full = format_report(&c.report, &Header::for_clip(who, &ing.world, clip, &lo));
    full.push_str("\nCANDIDATES\n");
    for (i, k) in cands.iter().enumerate() {
        full.push_str(&format!(
            " {}{} seed={} score={} fails={}\n",
            if i == best { "*" } else { " " },
            i + 1,
            k.seed,
            n(k.score, 3),
            k.report.fails()
        ));
    }
    full.push_str("PLANNER\n");
    for l in &c.plan.notes {
        full.push_str(&format!(" {l}\n"));
    }
    for f in &c.plan.findings {
        full.push_str(&format!(
            " {} {} {}: {}\n",
            sev_word(f.severity),
            f.code,
            f.subject,
            f.message
        ));
    }
    save_report(s, &full);

    let head = format!(
        "ACT {who} r{} {}s {nf}f f{f0}-f{f1} seed={} cand {}/{}  {}",
        s.state.revision,
        n(c.plan.duration, 2),
        c.seed,
        best + 1,
        nc,
        lint_word(&c.report)
    );
    finding_lines(&c.report, out);
    let mut j = json!({
        "character": who, "duration_s": c.plan.duration, "frames": [f0, f1], "n_frames": nf,
        "seed": c.seed, "candidate": best + 1, "candidates": nc,
        "scores": cands.iter().map(|k| k.score).collect::<Vec<_>>(),
        "lint": summary_json(&c.report),
    });
    if !gate(who, acts_text, o, &c.report, s, out, &mut j) {
        out.header = format!("{head}  not written");
        out.header_json = j;
        return Ok(());
    }
    let what = format!("{who}: {acts_text} ({nf}f f{f0}-f{f1})");
    match push_clip(s, ch, clip, &c.report, c.seed, &what) {
        Ok((pr, data)) => {
            let res = &data["results"][0];
            out.header = format!(
                "{head}  bake {}deg/{}mm  push {}",
                sig3(pr.rot_deg),
                sig3(pr.pos_mm),
                pr.id
            );
            if pr.idempotent {
                out.sub.push(format!("already written as {}", pr.id));
            }
            j["written"] = json!(true);
            j["push_id"] = json!(pr.id);
            j["route"] = res["route"].clone();
            j["bake"] = json!({"max_rot_deg": pr.rot_deg, "max_pos_mm": pr.pos_mm,
                               "tol_deg": pr.tol.0, "tol_mm": pr.tol.1,
                               "worker": res["fidelity"].clone()});
            out.pushes.push(pr.id);
        }
        Err(e) => {
            out.header = format!("{head}  not written");
            j["written"] = json!(false);
            out.header_json = j;
            return Err(e);
        }
    }
    out.header_json = j;
    Ok(())
}

fn sig3(x: f64) -> String {
    if x == 0.0 {
        "0".into()
    } else if x >= 0.01 {
        n(x, 3)
    } else {
        format!("{x:.1e}")
    }
}

struct Pushed {
    id: String,
    rot_deg: f64,
    pos_mm: f64,
    tol: (f64, f64),
    idempotent: bool,
}

fn id_of(r: &crate::bridge::Reply) -> Option<String> {
    r.data["push_id"].as_str().map(str::to_string)
}

/// Reverts bridge pushes newest first; errors are collected, not raised.
fn revert_parts(s: &mut Session, parts: &[String]) -> Vec<String> {
    let mut errs = Vec::new();
    for id in parts.iter().rev() {
        let r = s.worker().map_err(Err::from).and_then(|w| {
            w.revert(id).map_err(Err::from)?;
            Ok(())
        });
        if let Err(e) = r {
            errs.push(format!("{id}: {}", e.lines.join(" ")));
        }
    }
    errs
}

/// One write: snapshot the channels it touches, set the scene frame range, run `push`,
/// read back, and either record it in the change list or revert it. `read_back` gets the
/// push reply and returns (max deg, max mm, tolerance).
fn commit(
    s: &mut Session,
    snap: (&[String], &[String]),
    frames: (i32, i32),
    what: &str,
    noun: &str,
    push: impl FnOnce(&mut crate::bridge::Worker) -> Result<crate::bridge::Reply, CallError>,
    read_back: impl FnOnce(&mut Session, &Value) -> R<(f64, f64, (f64, f64))>,
) -> R<(Pushed, Value)> {
    let mut parts: Vec<String> = Vec::new();
    let ss = s.worker()?.snapshot(snap.0, snap.1, "act")?;
    parts.extend(id_of(&ss));
    let step = (|| -> R<crate::bridge::Reply> {
        let w = s.worker()?;
        let fr = w.frame_range(frames.0, frames.1)?;
        parts.extend(id_of(&fr));
        Ok(push(w)?)
    })();
    let reply = match step {
        Ok(r) => r,
        Err(e) => {
            revert_parts(s, &parts);
            return Err(e);
        }
    };
    let id = id_of(&reply).unwrap_or_default();
    let idempotent = reply.data["idempotent"].as_bool().unwrap_or(false);
    if !idempotent {
        parts.push(id.clone());
    }
    let (rot_deg, pos_mm, tol) = match read_back(s, &reply.data) {
        Ok(v) => v,
        Err(e) => {
            revert_parts(s, &parts);
            let _ = s.save_work();
            return Err(e);
        }
    };
    let pushed = Pushed {
        id,
        rot_deg,
        pos_mm,
        tol,
        idempotent,
    };
    if idempotent {
        // Nothing new was written; drop the fresh snapshot (the earlier entry stands).
        revert_parts(s, &parts);
        s.save_work()?;
        return Ok((pushed, reply.data));
    }
    if !(rot_deg <= tol.0 && pos_mm <= tol.1) {
        revert_parts(s, &parts);
        s.save_work()?;
        return Err(Err::new(
            "BAKE_MISMATCH",
            format!(
                "Blender evaluates the pushed {noun} {}deg/{}mm away from the plan (tolerance {}deg/{}mm); the push was reverted",
                sig3(rot_deg),
                sig3(pos_mm),
                tol.0,
                tol.1
            ),
        ));
    }
    s.save_work()?;
    let rev = s.state.revision;
    s.bump();
    s.record_push(PushRec {
        id: pushed.id.clone(),
        seq: 0,
        tool: "act".into(),
        what: what.to_string(),
        revision: rev,
        parts: parts.into_iter().map(|p| ("undo".to_string(), p)).collect(),
    });
    Ok((pushed, reply.data))
}

fn push_clip(
    s: &mut Session,
    ch: &Character,
    clip: &MotionClip,
    rep: &Report,
    seed: u64,
    what: &str,
) -> R<(Pushed, Value)> {
    let arm = ch.name.clone();
    let ls = s.loaded_scene().map_err(Err::from)?;
    let ri = ls.rigs.iter().position(|r| r.object == arm);
    let (fp, control) = ri
        .and_then(|i| ls.rig_extras.get(i))
        .map_or((None, false), |e| {
            (e.rest_fingerprint.clone(), e.control_rig)
        });
    drop(ls);
    let keys = ArmatureKeys::from_clip(&arm, "act", &ch.skeleton, clip, true, fp)?;
    let pkg = BakePackage {
        fps: clip.fps,
        armatures: vec![keys],
        objects: None,
        events: Vec::new(),
        provenance: BakeProvenance {
            engine: "forma-world act".into(),
            seed,
            lint: Some(LintSummary::from_report(rep)),
        },
    };
    write_bake(&s.dir.join("bake/act"), &pkg)?;
    let f0 = clip.frame_start;
    let f1 = f0 + clip.frames.len() as i32 - 1;
    let one = std::slice::from_ref(&arm);
    commit(
        s,
        (one, one),
        (f0, f1),
        what,
        "motion",
        |w| w.push_motion("bake/act", json!({})),
        |s, data| {
            let res = &data["results"][0];
            let route = res["route"].as_str().unwrap_or("?");
            let target = res["target_object"].as_str().unwrap_or(&arm).to_string();
            let tol = if control || route == "proxy_modifier" {
                TOL_CONTROL
            } else {
                TOL_DEFORM
            };
            let ls = s
                .pull_samples(
                    "check/act",
                    json!({"frames": [f0, f1], "objects": [target], "armatures": true}),
                )
                .map_err(Err::from)?;
            let (r, p) = read_back_bones(&ls, &target, ch, clip)?;
            Ok((r, p, tol))
        },
    )
}

/// Max angular (deg) and positional (mm) distance between the planned joint world poses and
/// the bones Blender evaluates (object world pose · armature-space bone pose).
fn read_back_bones(
    ls: &LoadedScene,
    target: &str,
    ch: &Character,
    clip: &MotionClip,
) -> R<(f64, f64)> {
    let bs = ls
        .bone_samples
        .iter()
        .find(|b| b.object == target)
        .ok_or_else(|| Err::new("READ_BACK", format!("no bone samples for {target}")))?;
    let tr = ls
        .object_samples
        .as_ref()
        .ok_or_else(|| Err::new("READ_BACK", "no object samples"))?;
    let oi = tr
        .names
        .iter()
        .position(|x| x == target)
        .ok_or_else(|| Err::new("READ_BACK", format!("{target} not sampled")))?;
    let map: Vec<Option<usize>> = ch
        .skeleton
        .joints
        .iter()
        .map(|j| bs.bones.iter().position(|b| *b == j.name))
        .collect();
    let (mut rot, mut pos) = (0.0f64, 0.0f64);
    let mut count = 0usize;
    for (fi, f) in bs.frames.iter().enumerate() {
        let Ok(ci) = usize::try_from(f - clip.frame_start) else {
            continue;
        };
        let Some(frame) = clip.frames.get(ci) else {
            continue;
        };
        let want = ch.skeleton.fk(frame);
        let obj: Pose = tr.frames[fi][oi];
        for (jw, m) in want.iter().zip(&map) {
            let Some(bi) = *m else { continue };
            let got = obj * bs.armature_from_bone[fi][bi];
            rot = rot.max(got.rotation.angle_between(jw.rotation).to_degrees());
            pos = pos.max((got.translation - jw.translation).length() * 1e3);
            count += 1;
        }
    }
    if count == 0 {
        return Err(Err::new(
            "READ_BACK",
            format!("no planned bone of {} was found in Blender", ch.name),
        ));
    }
    Ok((rot, pos))
}

// ------------------------------------------------------------------------------- props

fn props(s: &mut Session, ing: &Ingested, text: &str, o: &Opts, out: &mut Out) -> R<()> {
    let w = &ing.world;
    let scene_len = f64::from(ing.info.frame_end - ing.info.frame_start + 1) / w.fps.max(1.0);
    let t = parse_simulate(text, scene_len)?;
    let seed = o.seed.unwrap_or_else(|| s.seed());
    let mut so = SimOptions::for_world(w);
    so.duration = t;
    so.seed = seed;
    let traj = sim::simulate(w, &so)?;
    let rep = lint::lint_props(w, &traj, &LintOptions::default());
    save_report(
        s,
        &format_report(
            &rep,
            &Header {
                clip: "props".into(),
                fps: traj.fps,
                internal_hz: traj.fps,
                gravity: w.rules.gravity,
                seed,
            },
        ),
    );
    // Bodies that moved, with their scene objects.
    let mut moved: Vec<(usize, usize, f64)> = Vec::new(); // (traj column, body, distance m)
    for (col, name) in traj.names.iter().enumerate() {
        let Some(bi) = ing.body_index(name) else {
            continue;
        };
        if w.bodies[bi].kind != BodyKind::Dynamic {
            continue;
        }
        let p0 = traj.frames.first().map(|f| f[col]);
        let (mut d, mut a) = (0.0f64, 0.0f64);
        if let Some(p0) = p0 {
            for f in &traj.frames {
                d = d.max((f[col].translation - p0.translation).length());
                a = a.max(f[col].rotation.angle_between(p0.rotation));
            }
        }
        if d > 1e-4 || a > 1e-3 {
            let last = traj.frames.last().map_or(0.0, |f| {
                (f[col].translation - w.bodies[bi].rest.translation).length()
            });
            moved.push((col, bi, last));
        }
    }
    let nfr = traj.frames.len();
    let f0 = w.frame_start;
    let f1 = f0 + nfr as i32 - 1;
    let head = format!(
        "ACT props r{} {}s {nfr}f f{f0}-f{f1} seed={seed} moved {}  {}",
        s.state.revision,
        n(t, 2),
        moved.len(),
        lint_word(&rep)
    );
    finding_lines(&rep, out);
    if !moved.is_empty() {
        let parts: Vec<String> = moved
            .iter()
            .map(|(_, bi, d)| format!("{} {}m", w.bodies[*bi].name, n(*d, 3)))
            .collect();
        out.answer(Answer::one(
            format!("moved: {}", parts.join(", ")),
            json!(moved
                .iter()
                .map(|(_, bi, d)| json!({"body": w.bodies[*bi].name, "final_offset_m": d}))
                .collect::<Vec<_>>()),
        ));
    }
    let mut j = json!({"duration_s": t, "frames": [f0, f1], "seed": seed,
                       "moved": moved.len(), "lint": summary_json(&rep)});
    let text_all = format!("props: {text}");
    if moved.is_empty() {
        out.header = format!("{head}  nothing moved");
        j["written"] = json!(false);
        out.header_json = j;
        return Ok(());
    }
    if !gate("props", text, o, &rep, s, out, &mut j) {
        out.header = format!("{head}  not written");
        out.header_json = j;
        return Ok(());
    }
    // Object tracks (object poses; one body per object).
    let mut names = Vec::new();
    let mut cols = Vec::new();
    for (col, bi, _) in &moved {
        let obj = ing.bodies[*bi].object.clone();
        if ing.bodies.iter().filter(|b| b.object == obj).count() != 1 {
            out.sub
                .push(format!("not written: {obj} holds several bodies"));
            continue;
        }
        names.push(obj);
        cols.push((*col, *bi));
    }
    let poses: Vec<Vec<Pose>> = traj
        .frames
        .iter()
        .map(|f| {
            cols.iter()
                .map(|(c, bi)| ing.bodies[*bi].object_pose(&f[*c]))
                .collect()
        })
        .collect();
    let otr = Trajectory {
        fps: traj.fps,
        names: names.clone(),
        frames: poses,
        events: Vec::new(),
        how: None,
    };
    match push_tracks(s, &otr, f0, &rep, seed, &text_all) {
        Ok((pr, _)) => {
            out.header = format!(
                "{head}  bake {}deg/{}mm  push {}",
                sig3(pr.rot_deg),
                sig3(pr.pos_mm),
                pr.id
            );
            if pr.idempotent {
                out.sub.push(format!("already written as {}", pr.id));
            }
            j["written"] = json!(true);
            j["push_id"] = json!(pr.id);
            j["bake"] = json!({"max_rot_deg": pr.rot_deg, "max_pos_mm": pr.pos_mm,
                               "tol_deg": pr.tol.0, "tol_mm": pr.tol.1});
            out.pushes.push(pr.id);
            out.header_json = j;
            Ok(())
        }
        Err(e) => {
            out.header = format!("{head}  not written");
            j["written"] = json!(false);
            out.header_json = j;
            Err(e)
        }
    }
}

fn parse_simulate(text: &str, default_t: f64) -> R<f64> {
    let t = text.trim();
    let bad = || {
        Err::new(
            "PARSE",
            format!("'{t}': props take simulate(t=SECONDS); example: act props: simulate(t=5)"),
        )
    };
    let Some(rest) = t.strip_prefix("simulate") else {
        return Err(bad());
    };
    let rest = rest.trim();
    if rest.is_empty() || rest == "()" {
        return Ok(default_t);
    }
    let inner = rest
        .strip_prefix('(')
        .and_then(|r| r.strip_suffix(')'))
        .ok_or_else(bad)?
        .trim();
    let v = inner.strip_prefix("t=").unwrap_or(inner).trim();
    let x: f64 = v.parse().map_err(|_| bad())?;
    if !(x > 0.0 && x <= 120.0) {
        return Err(Err::new("BAD_ARG", "t must be in (0, 120] seconds"));
    }
    Ok(x)
}

fn push_tracks(
    s: &mut Session,
    tr: &Trajectory,
    f0: i32,
    rep: &Report,
    seed: u64,
    what: &str,
) -> R<(Pushed, Value)> {
    let pkg = BakePackage {
        fps: tr.fps,
        armatures: Vec::new(),
        objects: Some(ObjectTracks::from_trajectory(tr, f0)?),
        events: Vec::new(),
        provenance: BakeProvenance {
            engine: "forma-world act props".into(),
            seed,
            lint: Some(LintSummary::from_report(rep)),
        },
    };
    write_bake(&s.dir.join("bake/props"), &pkg)?;
    let f1 = f0 + tr.frames.len() as i32 - 1;
    commit(
        s,
        (&tr.names, &[]),
        (f0, f1),
        what,
        "props",
        |w| w.push_physics("bake/props", json!({})),
        |s, _| {
            let ls = s
                .pull_samples(
                    "check/props",
                    json!({"frames": [f0, f1], "objects": tr.names, "armatures": false}),
                )
                .map_err(Err::from)?;
            let (r, p) = read_back_objects(&ls, tr, f0)?;
            Ok((r, p, TOL_DEFORM))
        },
    )
}

fn read_back_objects(ls: &LoadedScene, tr: &Trajectory, f0: i32) -> R<(f64, f64)> {
    let got = ls
        .object_samples
        .as_ref()
        .ok_or_else(|| Err::new("READ_BACK", "no object samples"))?;
    let (mut rot, mut pos) = (0.0f64, 0.0f64);
    let mut count = 0;
    for (fi, f) in ls.sample_frames.iter().enumerate() {
        let Ok(k) = usize::try_from(f - f0) else {
            continue;
        };
        let Some(want) = tr.frames.get(k) else {
            continue;
        };
        for (c, name) in tr.names.iter().enumerate() {
            let Some(gi) = got.names.iter().position(|x| x == name) else {
                continue;
            };
            let g = got.frames[fi][gi];
            rot = rot.max(g.rotation.angle_between(want[c].rotation).to_degrees());
            pos = pos.max((g.translation - want[c].translation).length() * 1e3);
            count += 1;
        }
    }
    if count == 0 {
        return Err(Err::new("READ_BACK", "no pushed object was sampled"));
    }
    Ok((rot, pos))
}
