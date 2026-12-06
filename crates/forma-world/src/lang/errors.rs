//! Errors that fix themselves.
//!
//! Every parse or resolution error names the line and construct, says what was expected,
//! gives the corrected statement built from the agent's own tokens (when one can be built),
//! and lists the nearest valid names or values. A rendered error is at most
//! [`ERROR_TOKENS`] estimated tokens:
//!
//! ```text
//! ERR UNIT L2 set: height needs a length unit; try: set table height=75cm
//! ERR UNKNOWN_NAME L1 put: no node 'tabel'; try: put cup on table (near: table, cable)
//! ```

use crate::graph::tokens::estimate;

/// Upper bound of a rendered error, estimated tokens.
pub const ERROR_TOKENS: usize = 60;

/// A replacement in a statement's text: characters `from..to` become `with`.
#[derive(Clone, Debug, PartialEq)]
pub struct Repair {
    pub from: usize,
    pub to: usize,
    pub with: String,
}

impl Repair {
    pub fn apply(&self, s: &str) -> String {
        let cs: Vec<char> = s.chars().collect();
        let a = self.from.min(cs.len());
        let b = self.to.clamp(a, cs.len());
        let mut out: String = cs[..a].iter().collect();
        out.push_str(&self.with);
        out.extend(cs[b..].iter());
        out
    }
}

/// One error.
#[derive(Clone, Debug, PartialEq)]
pub struct LangError {
    /// Stable code: PARSE UNIT DIM VALUE ORDER SEPARATOR SELECTOR UNKNOWN_HEAD UNKNOWN_KEY
    /// UNKNOWN_NAME AMBIGUOUS EXISTS QUESTION NOT_AVAILABLE STALE REFUSED.
    pub code: &'static str,
    /// 1-based line in the patch.
    pub line: u32,
    /// The statement head (`set`, `put`, ...), or `patch`.
    pub construct: String,
    /// What was expected, in a few words.
    pub msg: String,
    /// The corrected statement (verified to parse and resolve when it was built).
    pub fix: Option<String>,
    /// Nearest valid names or values.
    pub near: Vec<String>,
    /// Repair of the statement text that produced `fix` (internal).
    pub repair: Option<Repair>,
}

impl LangError {
    pub fn new(code: &'static str, construct: &str, msg: impl Into<String>) -> Self {
        Self {
            code,
            line: 0,
            construct: construct.to_string(),
            msg: msg.into(),
            fix: None,
            near: Vec::new(),
            repair: None,
        }
    }

    pub fn repair(mut self, from: usize, to: usize, with: impl Into<String>) -> Self {
        self.repair = Some(Repair {
            from,
            to,
            with: with.into(),
        });
        self
    }

    pub fn near(mut self, near: Vec<String>) -> Self {
        self.near = near;
        self
    }

    /// One line, at most [`ERROR_TOKENS`] estimated tokens: the nearest names are dropped
    /// first, then the message is shortened; the fix is kept whole when it fits alone.
    pub fn render(&self) -> String {
        let head = format!("ERR {} L{} {}: ", self.code, self.line, self.construct);
        let fix = self
            .fix
            .as_ref()
            .map(|f| format!("; try: {}", f.replace('\n', "; ")))
            .unwrap_or_default();
        let mut near = self.near.clone();
        loop {
            let n = if near.is_empty() {
                String::new()
            } else {
                format!(" (near: {})", near.join(", "))
            };
            let s = format!("{head}{}{fix}{n}", self.msg);
            if estimate(&s) <= ERROR_TOKENS {
                return s;
            }
            if near.pop().is_none() {
                break;
            }
        }
        // Shorten the message word by word, then drop the fix if it alone is too long.
        let mut words: Vec<&str> = self.msg.split(' ').collect();
        while !words.is_empty() {
            words.pop();
            let s = format!("{head}{}…{fix}", words.join(" "));
            if estimate(&s) <= ERROR_TOKENS {
                return s;
            }
        }
        let s = format!("{head}{}", self.msg);
        let cs: Vec<char> = s.chars().collect();
        let mut k = cs.len();
        while k > 0 && estimate(&cs[..k].iter().collect::<String>()) > ERROR_TOKENS - 1 {
            k -= 1;
        }
        let mut out: String = cs[..k].iter().collect();
        out.push('…');
        out
    }
}

/// `name` if near ones exist: up to three nearest of `cands`.
pub fn nearest<'a>(name: &str, cands: impl IntoIterator<Item = &'a str>) -> Vec<String> {
    crate::surface::names::suggest(name, cands)
}
