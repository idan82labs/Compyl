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
    pub construct: Box<str>,
    /// What was expected, in a few words.
    pub msg: String,
    /// The corrected statement (verified to parse and resolve when it was built).
    pub fix: Option<String>,
    /// Nearest valid names or values.
    pub near: Vec<String>,
    /// How the statement text is repaired to produce `fix` (internal).
    pub fixer: Option<Box<Fixer>>,
}

/// A repair of a statement's text.
#[derive(Clone, Debug, PartialEq)]
pub enum Fixer {
    /// Characters `from..to` become `with`.
    At(Repair),
    /// No column is known: the first occurrence of `.0` becomes `.1`.
    Subst(String, String),
    /// The first occurrence of `.0` is removed and `.1` is appended to the statement.
    Move(String, String),
    /// Not a repair: a ready-to-send statement with the most likely value for something the
    /// agent left out (from peers or the archetype), shown as `suggest:`. Never applied.
    Suggest(String),
}

impl LangError {
    pub fn new(code: &'static str, construct: &str, msg: impl Into<String>) -> Self {
        Self {
            code,
            line: 0,
            construct: construct.into(),
            msg: msg.into(),
            fix: None,
            near: Vec::new(),
            fixer: None,
        }
    }

    pub fn subst(mut self, from: impl Into<String>, to: impl Into<String>) -> Self {
        self.fixer = Some(Box::new(Fixer::Subst(from.into(), to.into())));
        self
    }

    /// Removes `from` and appends `tail` (a clause that belongs in its own statement).
    pub fn move_to_end(mut self, from: impl Into<String>, tail: impl Into<String>) -> Self {
        self.fixer = Some(Box::new(Fixer::Move(from.into(), tail.into())));
        self
    }

    /// Attaches a suggested statement (see [`Fixer::Suggest`]).
    pub fn suggest(mut self, st: impl Into<String>) -> Self {
        self.fixer = Some(Box::new(Fixer::Suggest(st.into())));
        self
    }

    pub fn repair(mut self, from: usize, to: usize, with: impl Into<String>) -> Self {
        self.fixer = Some(Box::new(Fixer::At(Repair {
            from,
            to,
            with: with.into(),
        })));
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
            .or_else(|| match self.fixer.as_deref() {
                Some(Fixer::Suggest(f)) => Some(format!("; suggest: {f}")),
                _ => None,
            })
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

/// Optimal-string-alignment distance (Levenshtein plus adjacent transpositions), lower case.
pub fn osa(a: &str, b: &str) -> usize {
    let a: Vec<char> = a.to_lowercase().chars().collect();
    let b: Vec<char> = b.to_lowercase().chars().collect();
    let (n, m) = (a.len(), b.len());
    let mut d = vec![vec![0usize; m + 1]; n + 1];
    for (i, row) in d.iter_mut().enumerate() {
        row[0] = i;
    }
    for (j, x) in d[0].iter_mut().enumerate() {
        *x = j;
    }
    for i in 1..=n {
        for j in 1..=m {
            let c = usize::from(a[i - 1] != b[j - 1]);
            d[i][j] = (d[i - 1][j] + 1)
                .min(d[i][j - 1] + 1)
                .min(d[i - 1][j - 1] + c);
            if i > 1 && j > 1 && a[i - 1] == b[j - 2] && a[i - 2] == b[j - 1] {
                d[i][j] = d[i][j].min(d[i - 2][j - 2] + 1);
            }
        }
    }
    d[n][m]
}

/// Up to three nearest words of a closed vocabulary (verbs, relations, keys, flags, units):
/// edit distance with transpositions first (`ste` → `set`, `upt` → `put`), then a shared
/// prefix; within `max(2, len/3)`.
pub fn nearest<'a>(name: &str, cands: impl IntoIterator<Item = &'a str>) -> Vec<String> {
    let limit = (name.chars().count() / 3).max(2);
    let mut v: Vec<(usize, usize, usize, &str)> = cands
        .into_iter()
        .enumerate()
        .filter_map(|(k, c)| {
            let d = osa(name, c);
            let pre = name
                .chars()
                .zip(c.chars())
                .take_while(|(x, y)| x.eq_ignore_ascii_case(y))
                .count();
            (d <= limit).then_some((d, usize::MAX - pre, k, c))
        })
        .collect();
    v.sort();
    v.into_iter().take(3).map(|x| x.3.to_string()).collect()
}
