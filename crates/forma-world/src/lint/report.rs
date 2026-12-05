//! Aggregate score and the compact text report (R3 §4 example output).

use std::collections::BTreeMap;

use crate::lint::{clip_chars, LintOptions};
use crate::math::V3;
use crate::skeleton::MotionClip;
use crate::types::{Finding, Report, Severity, World};

const WIDTH: usize = 100;

/// First line of the text report.
#[derive(Clone, Debug)]
pub struct Header {
    pub clip: String,
    pub fps: f64,
    pub internal_hz: f64,
    pub gravity: V3,
    pub seed: u64,
}

impl Header {
    /// Header for a clip linted in `world` with `opts`.
    pub fn for_clip(name: &str, world: &World, clip: &MotionClip, opts: &LintOptions) -> Self {
        let k = crate::lint::kin::upsample_factor(clip.fps, opts.thresholds.internal_hz);
        Self {
            clip: name.to_string(),
            fps: clip.fps,
            internal_hz: clip.fps * k as f64,
            gravity: world.rules.gravity,
            seed: clip.seed,
        }
    }
}

/// Key values for the PASS line, whatever their severity.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SummaryValues {
    /// M1 mean skate, mm per frame at 30 fps.
    pub skate_mm_per_frame: Option<f64>,
    /// M2 max penetration, mm.
    pub max_penetration_mm: Option<f64>,
    /// M5 minimum ZMP margin, cm (negative = outside).
    pub min_zmp_margin_cm: Option<f64>,
}

/// Metric family of a code: `M4_BALLISTIC` → `M4`; non-metric codes give `None`.
fn family(code: &str) -> Option<&str> {
    let fam = code.split('_').next()?;
    let digits = fam.strip_prefix('M')?;
    (!digits.is_empty() && digits.chars().all(|c| c.is_ascii_digit())).then_some(fam)
}

fn family_num(code: &str) -> u32 {
    family(code).and_then(|f| f[1..].parse().ok()).unwrap_or(0)
}

fn worst_by_family(report: &Report) -> BTreeMap<u32, Severity> {
    let mut m: BTreeMap<u32, Severity> = BTreeMap::new();
    for f in &report.findings {
        if family(&f.code).is_some() {
            let e = m.entry(family_num(&f.code)).or_insert(Severity::Pass);
            *e = (*e).max(f.severity);
        }
    }
    m
}

/// R3 §4 aggregate: `S = Π_m (PASS 1, WARN 0.9, FAIL 0.5)` over metric families. A
/// `LINT_INPUT` failure scores 0.
pub fn score(report: &Report) -> f64 {
    if report
        .findings
        .iter()
        .any(|f| f.code == "LINT_INPUT" && f.severity == Severity::Fail)
    {
        return 0.0;
    }
    worst_by_family(report)
        .values()
        .map(|s| match s {
            Severity::Pass => 1.0,
            Severity::Warn => 0.9,
            Severity::Fail => 0.5,
        })
        .product()
}

/// Skate, penetration and ZMP-margin values from a report.
pub fn summary_values(report: &Report) -> SummaryValues {
    let vals = |code: &str| -> Vec<f64> {
        report
            .findings
            .iter()
            .filter(|f| f.code == code)
            .map(|f| f.value)
            .collect()
    };
    SummaryValues {
        skate_mm_per_frame: vals("M1_SKATE_MEAN").into_iter().reduce(f64::max),
        max_penetration_mm: vals("M2_PENETRATION")
            .into_iter()
            .map(|v| v * 10.0)
            .reduce(f64::max),
        min_zmp_margin_cm: vals("M5_ZMP").into_iter().reduce(f64::min),
    }
}

fn fmt_num(x: f64) -> String {
    let s = format!("{x:.2}");
    let s = if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        s
    };
    if s == "-0" {
        "0".to_string()
    } else {
        s
    }
}

fn label(code: &str) -> String {
    match family(code) {
        Some(fam) => {
            let rest = code[fam.len()..].trim_start_matches('_').to_lowercase();
            format!("{fam} {rest}")
        }
        None => code.to_lowercase(),
    }
}

fn frames_text(f: &Finding) -> String {
    match f.frames {
        Some((a, b)) if a == b => format!("f{a}"),
        Some((a, b)) => format!("f{a}-f{b}"),
        None => "-".to_string(),
    }
}

/// Word-wrap `text` after `first` into lines of at most `WIDTH` characters; continuation
/// lines start with five spaces. Words longer than a line are clipped.
fn wrap(first: &str, text: &str) -> Vec<String> {
    let mut lines = Vec::new();
    let mut cur = first.to_string();
    let mut empty = true;
    for word in text.split_whitespace() {
        let sep = if empty { "" } else { " " };
        if cur.chars().count() + sep.len() + word.chars().count() <= WIDTH {
            cur.push_str(sep);
            cur.push_str(word);
        } else {
            lines.push(cur);
            cur = clip_chars(&format!("     {word}"), WIDTH);
        }
        empty = false;
    }
    lines.push(cur);
    lines
}

fn finding_lines(f: &Finding) -> Vec<String> {
    let sev = match f.severity {
        Severity::Fail => "FAIL",
        Severity::Warn => "WARN",
        Severity::Pass => "PASS",
    };
    let head = format!("{sev} {:<15} {:<9} ", label(&f.code), frames_text(f));
    let full = match &f.fix {
        Some(fix) => format!("{}{} -> {fix}", head, f.message),
        None => format!("{}{}", head, f.message),
    };
    if full.chars().count() <= WIDTH {
        return vec![full];
    }
    let mut lines = wrap(&head, &f.message);
    if let Some(fix) = &f.fix {
        lines.extend(wrap("     -> ", fix));
    }
    lines
}

fn pass_token(fam: u32, report: &Report) -> Option<String> {
    let get = |code: &str| report.findings.iter().find(|f| f.code == code);
    let max_of = |code: &str| {
        report
            .findings
            .iter()
            .filter(|f| f.code == code)
            .map(|f| f.value)
            .reduce(f64::max)
    };
    Some(match fam {
        1 => format!("M1 skate {:.1}mm/f", get("M1_SKATE_MEAN")?.value),
        2 => format!("M2 pen {:.0}mm", get("M2_PENETRATION")?.value * 10.0),
        3 => format!("M3 gap {:.0}mm", max_of("M3_FLOAT").unwrap_or(0.0) * 10.0),
        4 => format!("M4 flight {:.1}%BW", max_of("M4_BALLISTIC")?),
        5 => format!("M5 zmp>={:.1}cm", get("M5_ZMP")?.value),
        6 => format!("M6 mu {:.2}", get("M6_FRICTION")?.value),
        7 => format!(
            "M7 res {:.1}%",
            max_of("M7_FORCE")?.max(max_of("M7_MOMENT").unwrap_or(0.0))
        ),
        8 => format!("M8 grf {:.1}BW", get("M8_GRF")?.value),
        9 => "M9 joints ok".to_string(),
        10 => format!(
            "M10 tau {:.0}%",
            report
                .findings
                .iter()
                .filter(|f| f.code == "M10_TORQUE" && f.limit > 0.0)
                .map(|f| 100.0 * f.value / f.limit)
                .reduce(f64::max)?
        ),
        11 => "M11 smooth".to_string(),
        13 => format!("M13 task {:.1}cm", max_of("M13_TASK")?),
        14 => match max_of("M14_FROUDE") {
            Some(fr) => format!("M14 Fr {fr:.2}"),
            None => "M14 scale ok".to_string(),
        },
        15 => "M15 props ok".to_string(),
        _ => return None,
    })
}

/// Compact report: header, FAIL lines, WARN lines, one PASS summary line, SCORE.
/// Every line is at most 100 characters; passing metrics only appear in the PASS line.
pub fn format_report(report: &Report, header: &Header) -> String {
    let mut lines = Vec::new();
    let g = header.gravity;
    let mut head = format!(
        "MOTION LINT v{}  clip={}  {}Hz->{}fps  g=({},{},{})  seed={}",
        crate::lint::LINT_VERSION,
        header.clip,
        fmt_num(header.internal_hz),
        fmt_num(header.fps),
        fmt_num(g.x),
        fmt_num(g.y),
        fmt_num(g.z),
        header.seed
    );
    if let Some(k) = report.findings.iter().find(|f| f.code == "LINT_KIN") {
        if let Some(tag) = k.message.split_whitespace().nth(1) {
            head.push_str(&format!("  kin={tag}"));
        }
    }
    if report.findings.iter().any(|f| f.code == "LINT_CONTACTS") {
        head.push_str("  contacts=auto");
    }
    lines.push(clip_chars(&head, WIDTH));

    let mut bad: Vec<&Finding> = report
        .findings
        .iter()
        .filter(|f| f.severity != Severity::Pass)
        .collect();
    bad.sort_by(|a, b| {
        b.severity
            .cmp(&a.severity)
            .then(family_num(&a.code).cmp(&family_num(&b.code)))
            .then(a.frames.cmp(&b.frames))
            .then(a.code.cmp(&b.code))
            .then(a.subject.cmp(&b.subject))
    });
    for f in bad {
        lines.extend(finding_lines(f));
    }

    let worst = worst_by_family(report);
    let order = [1u32, 2, 5, 13, 7, 6, 4, 8, 3, 9, 10, 11, 14, 15];
    let mut pass = String::from("PASS");
    for fam in order {
        if worst.get(&fam) != Some(&Severity::Pass) {
            continue;
        }
        if let Some(tok) = pass_token(fam, report) {
            let sep = if pass == "PASS" { " " } else { "  " };
            let cand = format!("{pass}{sep}{tok}");
            if cand.chars().count() <= WIDTH {
                pass = cand;
            }
        }
    }
    if let Some(note) = report.findings.iter().find(|f| f.code == "M9_ROLE_ABSENT") {
        let cand = format!("{pass}  (M9 skipped {} joints)", note.value);
        if cand.chars().count() <= WIDTH {
            pass = cand;
        }
    }
    if pass == "PASS" {
        pass.push_str(" none");
    }
    lines.push(pass);

    let nfail = worst.values().filter(|s| **s == Severity::Fail).count();
    let nwarn = worst.values().filter(|s| **s == Severity::Warn).count();
    lines.push(format!(
        "SCORE {:.2} ({nfail} FAIL, {nwarn} WARN)",
        score(report)
    ));
    let mut s = lines.join("\n");
    s.push('\n');
    s
}

/// Machine-readable report: `lint_version`, the header fields, the aggregate score and every
/// finding (code, severity, subject, frames, value, limit, unit, message, fix, provenance).
pub fn report_json(report: &Report, header: &Header) -> serde_json::Value {
    use serde_json::json;
    let findings: Vec<serde_json::Value> = report
        .findings
        .iter()
        .map(|f| {
            let how = match &f.how {
                crate::types::Provenance::Estimated { reason } => {
                    json!({"tag": f.how.tag(), "reason": reason})
                }
                other => json!({"tag": other.tag()}),
            };
            json!({
                "code": f.code,
                "severity": format!("{:?}", f.severity).to_uppercase(),
                "subject": f.subject,
                "frames": f.frames.map(|(a, b)| json!([a, b])),
                "value": if f.value.is_finite() { json!(f.value) } else { json!(null) },
                "limit": if f.limit.is_finite() { json!(f.limit) } else { json!(null) },
                "unit": f.unit,
                "message": f.message,
                "fix": f.fix,
                "how": how,
            })
        })
        .collect();
    json!({
        "lint_version": crate::lint::LINT_VERSION,
        "clip": header.clip,
        "fps": header.fps,
        "internal_hz": header.internal_hz,
        "gravity": [header.gravity.x, header.gravity.y, header.gravity.z],
        "seed": header.seed,
        "score": score(report),
        "findings": findings,
    })
}
