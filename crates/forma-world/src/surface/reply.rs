//! Reply assembly: one header line, FAIL lines, WARN lines, answers; the same content as
//! JSON. Text rules (see `docs/world/SPEC.md`):
//!
//! * every number has a unit; every non-exact number carries `[estimated]` or `[simulated]`;
//! * every FAIL/WARN line ends with `-> <literal command>` when a fix is known;
//! * findings are sorted FAIL before WARN, then by subject and code;
//! * at most [`MAX_FINDING_LINES`] finding lines and [`MAX_LINES`] lines in total, with a
//!   `… +N more (<command>)` line that names the command showing everything.

use serde_json::{json, Value};

use crate::math::V3;
use crate::types::{Finding, Provenance, Severity};

/// Finding lines shown before the overflow line.
pub const MAX_FINDING_LINES: usize = 12;
/// Hard cap on reply lines (header included).
pub const MAX_LINES: usize = 40;

/// What a tool call returns.
#[derive(Clone, Debug, PartialEq)]
pub struct Reply {
    pub text: String,
    pub json: Value,
    pub ok: bool,
}

/// Provenance tag for text: `""`, `" [estimated]"`, `" [simulated]"`.
pub fn tag(how: &Provenance) -> &'static str {
    match how {
        Provenance::Exact => "",
        Provenance::Simulated { .. } => " [simulated]",
        Provenance::Estimated { .. } => " [estimated]",
    }
}

/// Provenance as JSON.
pub fn how_json(how: &Provenance) -> Value {
    match how {
        Provenance::Exact => json!({"tag": "exact"}),
        Provenance::Simulated { seed, dt } => json!({"tag": "simulated", "seed": seed, "dt": dt}),
        Provenance::Estimated { reason } => json!({"tag": "estimated", "reason": reason}),
    }
}

/// Number with up to `dp` decimals, trailing zeros removed, no `-0`.
pub fn n(x: f64, dp: usize) -> String {
    if !x.is_finite() {
        return if x.is_nan() {
            "nan".into()
        } else {
            "inf".into()
        };
    }
    let mut s = format!("{x:.dp$}");
    if s.contains('.') {
        while s.ends_with('0') {
            s.pop();
        }
        if s.ends_with('.') {
            s.pop();
        }
    }
    if s == "-0" {
        s = "0".into();
    }
    s
}

/// Three significant digits (at most 6 decimals).
pub fn sig(x: f64) -> String {
    if x == 0.0 || !x.is_finite() {
        return n(x, 0);
    }
    let mag = x.abs().log10().floor() as i64;
    let dp = (2 - mag).clamp(0, 6) as usize;
    n(x, dp)
}

/// `(x, y, z)` with millimetre resolution.
pub fn v3(v: V3) -> String {
    format!("({}, {}, {})", n(v.x, 3), n(v.y, 3), n(v.z, 3))
}

/// Compact `(x,y,z)` for headers.
pub fn v3c(v: V3, dp: usize) -> String {
    format!("({},{},{})", n(v.x, dp), n(v.y, dp), n(v.z, dp))
}

pub fn v3j(v: V3) -> Value {
    json!([v.x, v.y, v.z])
}

/// One FAIL/WARN line.
#[derive(Clone, Debug)]
pub struct Line {
    pub sev: Severity,
    pub code: String,
    pub subject: String,
    pub message: String,
    pub fix: Option<String>,
    pub how: Provenance,
    pub value: f64,
    pub limit: f64,
    pub unit: String,
}

impl Line {
    pub fn from_finding(f: &Finding) -> Self {
        Self {
            sev: f.severity,
            code: f.code.clone(),
            subject: f.subject.clone(),
            message: f.message.clone(),
            fix: f.fix.clone(),
            how: f.how.clone(),
            value: f.value,
            limit: f.limit,
            unit: f.unit.to_string(),
        }
    }

    pub fn text(&self) -> String {
        let sev = match self.sev {
            Severity::Fail => "FAIL",
            Severity::Warn => "WARN",
            Severity::Pass => "PASS",
        };
        let mut msg = self.message.trim().to_string();
        // Engine messages often start with the subject's name; it is already shown.
        if !self.subject.is_empty() {
            if let Some(rest) = msg.strip_prefix(&format!("{} ", self.subject)) {
                msg = rest.to_string();
            }
        }
        let t = tag(&self.how);
        if !t.is_empty() && !msg.contains(t.trim()) {
            msg.push_str(t);
        }
        let subj = if self.subject.is_empty() {
            String::new()
        } else {
            format!(" {}", self.subject)
        };
        match &self.fix {
            Some(f) => format!("{sev} {}{subj}: {msg} -> {f}", self.code),
            None => format!("{sev} {}{subj}: {msg}", self.code),
        }
    }

    pub fn json(&self) -> Value {
        json!({
            "severity": match self.sev { Severity::Fail => "fail", Severity::Warn => "warn", Severity::Pass => "pass" },
            "code": self.code,
            "subject": self.subject,
            "message": self.message,
            "value": self.value,
            "limit": self.limit,
            "unit": self.unit,
            "how": how_json(&self.how),
            "fix": self.fix,
        })
    }
}

/// One answer: its text lines and structured value.
#[derive(Clone, Debug)]
pub struct Answer {
    pub lines: Vec<String>,
    pub json: Value,
    /// Command that shows everything when lines were cut.
    pub more: Option<String>,
}

impl Answer {
    pub fn one(line: String, json: Value) -> Self {
        Self {
            lines: vec![line],
            json,
            more: None,
        }
    }
}

/// An error that ends the call.
#[derive(Clone, Debug)]
pub struct ErrOut {
    pub code: String,
    pub lines: Vec<String>,
    pub json: Value,
}

/// Accumulates a reply.
#[derive(Clone, Debug, Default)]
pub struct Out {
    pub tool: String,
    pub header: String,
    pub header_json: Value,
    /// Lines that belong to the header block (one per character on `open`).
    pub sub: Vec<String>,
    pub findings: Vec<Line>,
    pub answers: Vec<Answer>,
    pub error: Option<ErrOut>,
    /// Command that lists all findings when they overflow.
    pub more_findings: String,
    /// A part of the call failed without ending it (e.g. one of several questions).
    pub failed: bool,
    /// Change-list ids this call created (for the session log and `tx`).
    pub pushes: Vec<String>,
    /// Image files the reply refers to (absolute paths; MCP attaches them).
    pub images: Vec<String>,
    // CONTRACT CHANGE (graph): `budget=N` on a text caps the rendered reply at N estimated
    // tokens (`graph::tokens::estimate`); `None` (the default) renders exactly as before.
    pub budget: Option<usize>,
}

impl Out {
    pub fn new(tool: &str) -> Self {
        Self {
            tool: tool.into(),
            more_findings: "ask findings()".into(),
            ..Default::default()
        }
    }

    pub fn finding(&mut self, f: &Finding) {
        if f.severity != Severity::Pass {
            self.findings.push(Line::from_finding(f));
        }
    }

    pub fn answer(&mut self, a: Answer) {
        self.answers.push(a);
    }

    pub fn fail(&mut self, code: &str, lines: Vec<String>, json: Value) {
        self.error = Some(ErrOut {
            code: code.into(),
            lines,
            json,
        });
    }

    pub fn ok(&self) -> bool {
        self.error.is_none() && !self.failed
    }

    /// Finding codes in output order (for the log).
    pub fn codes(&self) -> Vec<String> {
        let mut v: Vec<String> = self.sorted().iter().map(|l| l.code.clone()).collect();
        if let Some(e) = &self.error {
            v.push(e.code.clone());
        }
        v
    }

    fn sorted(&self) -> Vec<Line> {
        let mut f = self.findings.clone();
        f.sort_by(|a, b| {
            b.sev
                .cmp(&a.sev)
                .then_with(|| a.subject.cmp(&b.subject))
                .then_with(|| a.code.cmp(&b.code))
                .then_with(|| a.message.cmp(&b.message))
        });
        f.dedup_by(|a, b| a.code == b.code && a.subject == b.subject && a.message == b.message);
        f
    }

    /// Render. `uncapped` lifts the finding cap (for `ask findings()`).
    pub fn render(&self, uncapped: bool) -> Reply {
        let mut lines = vec![self.header.clone()];
        for s in &self.sub {
            lines.push(format!(" {s}"));
        }
        let sorted = self.sorted();
        let fcap = if uncapped {
            usize::MAX
        } else {
            MAX_FINDING_LINES
        };
        let shown = if sorted.len() > fcap {
            fcap - 1
        } else {
            sorted.len()
        };
        for l in sorted.iter().take(shown) {
            lines.push(format!(" {}", l.text()));
        }
        if shown < sorted.len() {
            let rest = &sorted[shown..];
            let nf = rest.iter().filter(|l| l.sev == Severity::Fail).count();
            lines.push(format!(
                " … +{} more ({} FAIL, {} WARN) ({} for all)",
                rest.len(),
                nf,
                rest.len() - nf,
                self.more_findings
            ));
        }
        if let Some(e) = &self.error {
            for (k, l) in e.lines.iter().enumerate() {
                if k == 0 {
                    lines.push(format!(" ERR {} {l}", e.code));
                } else {
                    lines.push(format!("  {l}"));
                }
            }
        }
        for a in &self.answers {
            for l in &a.lines {
                lines.push(format!(" {l}"));
            }
        }
        let cap = if uncapped { usize::MAX } else { MAX_LINES };
        if lines.len() > cap {
            let extra = lines.len() - (cap - 1);
            lines.truncate(cap - 1);
            let more = self
                .answers
                .iter()
                .find_map(|a| a.more.clone())
                .unwrap_or_else(|| self.more_findings.clone());
            lines.push(format!(" … +{extra} more lines ({more} for all)"));
        }
        if let Some(b) = self.budget {
            let more = self
                .answers
                .iter()
                .find_map(|a| a.more.clone())
                .unwrap_or_else(|| self.more_findings.clone());
            let b = b.clamp(24, 4000);
            lines = crate::graph::tokens::fit_lines(lines, b, |k| {
                format!(" ... +{k} lines cut; {more} budget={}", b * 3)
            });
        }
        let mut text = lines.join("\n");
        text.push('\n');
        let fails: Vec<Value> = sorted
            .iter()
            .filter(|l| l.sev == Severity::Fail)
            .map(Line::json)
            .collect();
        let warns: Vec<Value> = sorted
            .iter()
            .filter(|l| l.sev == Severity::Warn)
            .map(Line::json)
            .collect();
        let json = json!({
            "tool": self.tool,
            "ok": self.ok(),
            "header": self.header,
            "summary": self.header_json,
            "fails": fails,
            "warns": warns,
            "answers": self.answers.iter().map(|a| a.json.clone()).collect::<Vec<_>>(),
            "error": self.error.as_ref().map(|e| json!({"code": e.code, "lines": e.lines, "detail": e.json})),
            "images": self.images,
        });
        Reply {
            text,
            json,
            ok: self.ok(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers() {
        assert_eq!(n(1.0, 3), "1");
        assert_eq!(n(-0.0001, 3), "0");
        assert_eq!(n(0.1234, 3), "0.123");
        assert_eq!(sig(1234.6), "1235");
        assert_eq!(sig(0.012345), "0.0123");
        assert_eq!(sig(9.80665), "9.81");
    }

    #[test]
    fn caps_and_order() {
        let mut o = Out::new("ask");
        o.header = "ASK r1".into();
        for k in 0..20 {
            o.finding(&Finding {
                code: if k % 2 == 0 { "B".into() } else { "A".into() },
                severity: if k == 7 {
                    Severity::Fail
                } else {
                    Severity::Warn
                },
                subject: format!("b{k:02}"),
                frames: None,
                value: 0.0,
                limit: 0.0,
                unit: "",
                message: "m".into(),
                fix: Some("world check".into()),
                how: Provenance::Exact,
            });
        }
        let r = o.render(false);
        let lines: Vec<&str> = r.text.lines().collect();
        assert_eq!(lines[1], " FAIL A b07: m -> world check");
        assert_eq!(lines.len(), 1 + MAX_FINDING_LINES);
        assert!(lines[MAX_FINDING_LINES].contains("+9 more"), "{}", r.text);
    }
}
