//! The hand-written parser. EBNF in `docs/world/lang.md` §1; every error carries a repair of
//! the agent's own text when one is evident (see [`super::errors`]).

use super::ast::{Assign, Cond, PatMode, Patch, Sel, Statement, Stmt, Target, Value, DISTS};
use super::errors::{nearest, LangError};
use super::lex::{self, Lexed, Raw, Span, Tok};
use super::units;

/// Heads this track parses.
pub const CORE: [&str; 7] = ["make", "set", "put", "drop", "pattern", "fasten", "rule"];
/// Heads routed to the registry other tracks fill (mech, expect, model).
pub const PASS: [&str; 15] = [
    "mate",
    "couple",
    "drive",
    "expect",
    "profile",
    "sweep",
    "boss",
    "hole",
    "round",
    "split",
    "extrude",
    "cam",
    "spring",
    "chain",
    "connector",
];
/// Old graph-world forms with no lang equivalent yet; delegated unchanged.
pub const LEGACY: [&str; 4] = ["move", "rename", "goal", "dry"];
/// Words agents use for a head, and the head they mean.
/// Words before a verb that carry no meaning: `please drop x`, `world set …`.
const FILLERS: [&str; 9] = [
    "please", "world", "now", "then", "also", "and", "ok", "so", "just",
];

pub const SYNONYMS: [(&str, &str); 22] = [
    ("place", "put"),
    ("position", "put"),
    ("create", "make"),
    ("add", "make"),
    ("new", "make"),
    ("build", "make"),
    ("spawn", "make"),
    ("insert", "make"),
    ("delete", "drop"),
    ("remove", "drop"),
    ("del", "drop"),
    ("rm", "drop"),
    ("destroy", "drop"),
    ("change", "set"),
    ("update", "set"),
    ("modify", "set"),
    ("assign", "set"),
    ("let", "set"),
    ("repeat", "pattern"),
    ("array", "pattern"),
    ("attach", "fasten"),
    ("bolt", "fasten"),
];
/// Relations of `put`.
pub const RELATIONS: [&str; 8] = [
    "on", "in", "against", "beside", "near", "facing", "centred", "under",
];
const REL_SYNONYMS: [(&str, &str); 9] = [
    ("onto", "on"),
    ("atop", "on"),
    ("inside", "in"),
    ("into", "in"),
    ("within", "in"),
    ("centered", "centred"),
    ("below", "under"),
    ("next_to", "beside"),
    ("nextto", "beside"),
];
/// Selector condition keys (graph keys + lang keys).
pub const COND_KEYS: [&str; 18] = [
    "kind",
    "name",
    "stem",
    "material",
    "mass",
    "size",
    "x",
    "y",
    "z",
    "height",
    "tris",
    "role",
    "finding",
    "part",
    "area",
    "width",
    "depth",
    "elevation",
];
pub const FLAGS: [&str; 9] = crate::graph::select::FLAGS;
const WHERE_TYPOS: [&str; 6] = ["wher", "were", "whre", "wehre", "whee", "whr"];

fn is_head(w: &str) -> bool {
    CORE.contains(&w) || PASS.contains(&w)
}

/// A known head for `w`, by synonym or spelling.
pub fn head_for(w: &str) -> Option<&'static str> {
    let lw = w.to_ascii_lowercase();
    if let Some(h) = CORE.iter().chain(PASS.iter()).find(|h| **h == lw) {
        return Some(h);
    }
    if let Some((_, h)) = SYNONYMS.iter().find(|s| s.0 == lw) {
        return Some(h);
    }
    let all: Vec<&str> = CORE.iter().chain(PASS.iter()).copied().collect();
    let n = nearest(w, all.iter().copied());
    n.first()
        .and_then(|x| all.iter().find(|h| **h == x.as_str()).copied())
}

/// Whether `w` is a relation word (or a spelling of one): `move x onto y` is a `put`.
pub fn is_relation(w: &str) -> bool {
    rel_for(w).is_some()
}

fn rel_for(w: &str) -> Option<&'static str> {
    if let Some(r) = RELATIONS.iter().find(|r| **r == w) {
        return Some(r);
    }
    if let Some((_, r)) = REL_SYNONYMS.iter().find(|s| s.0 == w) {
        return Some(r);
    }
    None
}

struct P<'a> {
    t: &'a [Lexed],
    i: usize,
    src: &'a str,
    head: String,
}

type PR<T> = Result<T, LangError>;

impl<'a> P<'a> {
    fn peek(&self) -> Option<&'a Lexed> {
        self.t.get(self.i)
    }
    fn at(&self, k: usize) -> Option<&'a Lexed> {
        self.t.get(self.i + k)
    }
    fn word(&self) -> Option<&'a str> {
        match self.peek().map(|l| &l.tok) {
            Some(Tok::Word(w)) => Some(w),
            _ => None,
        }
    }
    fn word_at(&self, k: usize) -> Option<&'a str> {
        match self.at(k).map(|l| &l.tok) {
            Some(Tok::Word(w)) => Some(w),
            _ => None,
        }
    }
    fn sym(&self, s: &str) -> bool {
        matches!(self.peek().map(|l| &l.tok), Some(Tok::Sym(x)) if *x == s)
    }
    fn sym_at(&self, k: usize, s: &str) -> bool {
        matches!(self.at(k).map(|l| &l.tok), Some(Tok::Sym(x)) if *x == s)
    }
    fn done(&self) -> bool {
        self.i >= self.t.len()
    }
    /// Char index where token `l` starts / ends.
    fn a(l: &Lexed) -> usize {
        l.span.col as usize - 1
    }
    fn b(l: &Lexed) -> usize {
        l.span.col as usize - 1 + l.span.len as usize
    }
    fn pos(&self) -> usize {
        self.peek().map_or(self.src.chars().count(), Self::a)
    }
    fn err(&self, code: &'static str, msg: impl Into<String>) -> LangError {
        LangError::new(code, &self.head, msg)
    }
    fn text(&self, from: usize, to: usize) -> String {
        self.src.chars().skip(from).take(to - from).collect()
    }

    // ---------------------------------------------------------------------------------
    // values
    // ---------------------------------------------------------------------------------

    fn scalar(&mut self) -> PR<Value> {
        let Some(l) = self.peek() else {
            return Err(self.err("VALUE", "a value is missing"));
        };
        let v = match &l.tok {
            Tok::Num { n, unit } => {
                self.i += 1;
                match unit {
                    // `90 kg`: a unit written apart from its number.
                    None if self.word().is_some_and(|w| {
                        units::parse(w).is_some()
                            && !RELATIONS.contains(&w)
                            && !matches!(w, "in" | "x" | "by" | "at" | "to")
                    }) && !self.sym_at(1, "=")
                        && !self.sym_at(1, "~") =>
                    {
                        let u = self.peek().expect("unit");
                        return Err(self
                            .err("UNIT", "a unit follows its number without a space")
                            .repair(Self::b(l), Self::a(u), ""));
                    }
                    None => Value::Num(*n),
                    Some(u) if units::parse(u).is_some() => Value::Qty {
                        n: *n,
                        unit: u.clone(),
                    },
                    Some(u) => {
                        let near = units::nearest(u);
                        let mut e = self.err("UNIT", format!("unknown unit '{u}'")).near(near);
                        if let Some(n0) = units::confident(u) {
                            let numtxt = &l.raw[..l.raw.len() - u.len()];
                            e = e.repair(Self::a(l), Self::b(l), format!("{numtxt}{n0}"));
                        }
                        return Err(e);
                    }
                }
            }
            Tok::Str(s) => {
                self.i += 1;
                Value::Str(s.clone())
            }
            Tok::Sym("(") => return self.vector(),
            Tok::Word(w) => {
                if self.sym_at(1, "(") {
                    if DISTS.contains(&w.as_str()) {
                        return self.dist(w);
                    }
                    let near = nearest(w, DISTS.iter().copied());
                    let mut e = self
                        .err("VALUE", format!("'{w}(…)' is not a distribution"))
                        .near(near.clone());
                    if let Some(n0) = near.first() {
                        e = e.repair(Self::a(l), Self::b(l), n0.clone());
                    }
                    return Err(e);
                }
                self.i += 1;
                Value::Word(w.clone())
            }
            Tok::Sym(s) => {
                return Err(self.err("VALUE", format!("expected a value, found '{s}'")));
            }
        };
        if self.sym("..") {
            self.i += 1;
            let hi = self.scalar()?;
            return Ok(Value::Range(Box::new(v), Box::new(hi)));
        }
        Ok(v)
    }

    fn vector(&mut self) -> PR<Value> {
        let open = self.peek().map(Self::a).unwrap_or(0);
        self.i += 1;
        let mut items = Vec::new();
        loop {
            if self.sym(")") {
                self.i += 1;
                break;
            }
            if self.done() {
                return Err(self.err("PARSE", "a vector needs its closing ')'").repair(
                    self.src.chars().count(),
                    self.src.chars().count(),
                    ")",
                ));
            }
            items.push(self.scalar()?);
            if self.sym(",") {
                self.i += 1;
            } else if !self.sym(")") {
                let at = self.pos();
                return Err(self
                    .err("SEPARATOR", "vector items are separated by ','")
                    .repair(at, at, ","));
            }
        }
        let _ = open;
        let mut unit = None;
        if let Some(l) = self.peek() {
            if let Tok::Word(w) = &l.tok {
                if l.glued && units::parse(w).is_some() {
                    unit = Some(w.clone());
                    self.i += 1;
                }
            }
        }
        Ok(Value::Vec { items, unit })
    }

    fn dist(&mut self, kind: &str) -> PR<Value> {
        self.i += 2;
        let mut args = Vec::new();
        loop {
            if self.sym(")") {
                self.i += 1;
                break;
            }
            if self.done() {
                return Err(self.err("PARSE", format!("{kind}(…) needs its closing ')'")));
            }
            args.push(self.scalar()?);
            if self.sym(",") {
                self.i += 1;
            }
        }
        let need = match kind {
            "choice" => 1,
            _ => 2,
        };
        if args.len() < need || (kind != "choice" && args.len() > 2) {
            return Err(self.err(
                "VALUE",
                match kind {
                    "choice" => "choice(a, b, …) needs at least one option".to_string(),
                    k => format!("{k}(a, b) takes two values"),
                },
            ));
        }
        Ok(Value::Dist {
            kind: kind.to_string(),
            args,
        })
    }

    /// `key=value`, `key~dist`; repairs a missing or doubled `=`.
    fn assign(&mut self) -> PR<Assign> {
        let Some(kl) = self.peek() else {
            return Err(self.err("VALUE", "expected key=value"));
        };
        let Tok::Word(key) = &kl.tok else {
            return Err(self.err("PARSE", format!("expected key=value, found '{}'", kl.raw)));
        };
        let span = kl.span;
        self.i += 1;
        let rel = self.sym("+=");
        if rel && !(self.head == "set" && matches!(key.as_str(), "pos" | "x" | "y" | "z" | "yaw")) {
            // No fix: `=` would set the increment itself as the value.
            return Err(self.err(
                "VALUE",
                format!(
                    "'+=' works in set with pos x y z yaw, not {key}; write the new value with ="
                ),
            ));
        }
        let dist = if self.sym("=") || rel {
            false
        } else if self.sym("~") {
            true
        } else if self.sym("==") || self.sym(":") {
            let l = self
                .peek()
                .map(|l| (Self::a(l), Self::b(l)))
                .unwrap_or((0, 0));
            return Err(self
                .err("SEPARATOR", format!("{key} takes '=' before its value"))
                .repair(l.0, l.1, "="));
        } else {
            // `height 75cm`: missing '='.
            let value_next = matches!(
                self.peek().map(|l| &l.tok),
                Some(Tok::Num { .. }) | Some(Tok::Str(_)) | Some(Tok::Sym("("))
            ) || (self.word().is_some()
                && !self.word().is_some_and(is_head)
                && !self.sym_at(1, "="));
            if value_next {
                let a = Self::b(kl);
                // `height to 80cm`: the filler word is replaced by '='.
                let b = match self.word() {
                    Some("to" | "as" | "is" | "of" | "be") if self.at(1).is_some() => {
                        Self::a(self.at(1).expect("value"))
                    }
                    _ => self.pos(),
                };
                return Err(self
                    .err("SEPARATOR", format!("'{key}' needs '=' before its value"))
                    .repair(a, b, "="));
            }
            return Err(self.err(
                "VALUE",
                format!("'{key}' needs a value, e.g. {key}={}", example_value(key)),
            ));
        };
        self.i += 1;
        if self.done() || (self.word().is_some() && (self.sym_at(1, "=") || self.sym_at(1, "~"))) {
            return Err(self.err(
                "VALUE",
                format!("'{key}' needs a value, e.g. {key}={}", example_value(key)),
            ));
        }
        let val = self.scalar()?;
        if dist && !matches!(val, Value::Dist { .. }) {
            let a = Self::a(kl);
            return Err(self
                .err(
                    "VALUE",
                    "'~' takes a distribution: normal(m, sd), uniform(lo, hi) or choice(a, b)",
                )
                .repair(a + key.chars().count(), a + key.chars().count() + 1, "="));
        }
        // The span covers `key=value` (repairs of the value need its end).
        let end = self.t.get(self.i - 1).map_or(0, Self::b);
        let span = Span {
            len: (end - Self::a(kl)) as u32,
            ..span
        };
        Ok(Assign {
            key: key.clone(),
            dist,
            rel,
            val,
            span,
        })
    }

    /// Assignments to the end (commas between them are repaired away).
    fn assigns(&mut self, out: &mut Vec<Assign>) -> PR<()> {
        while !self.done() {
            if self.sym(",") && self.word_at(1).is_some() && !self.word_at(1).is_some_and(is_head) {
                let l = self.peek().expect("not done");
                return Err(self
                    .err("SEPARATOR", "assignments are separated by spaces, not ','")
                    .repair(Self::a(l), Self::b(l), ""));
            }
            if self.at_statement_break() {
                return Err(self.separator_error());
            }
            out.push(self.assign()?);
        }
        Ok(())
    }

    /// A separator that is really the start of another statement: `, put …`, `and set …`.
    fn at_statement_break(&self) -> bool {
        let sep = matches!(
            self.peek().map(|l| &l.tok),
            Some(Tok::Sym(",")) | Some(Tok::Sym("&&")) | Some(Tok::Sym("&")) | Some(Tok::Sym("|"))
        ) || matches!(self.word(), Some("and" | "then" | "."));
        sep && self.word_at(1).is_some_and(is_head)
    }

    fn separator_error(&self) -> LangError {
        let l = self.peek().expect("at a separator");
        self.err("SEPARATOR", "statements are separated by ';' or a new line")
            .repair(Self::a(l), Self::b(l), ";")
    }

    // ---------------------------------------------------------------------------------
    // targets and selectors
    // ---------------------------------------------------------------------------------

    fn name(&mut self, what: &str) -> PR<(String, Span)> {
        match self.peek().map(|l| (&l.tok, l.span)) {
            Some((Tok::Word(w), s)) => {
                self.i += 1;
                Ok((w.clone(), s))
            }
            Some((Tok::Str(w), s)) => {
                self.i += 1;
                Ok((format!("\"{w}\""), s))
            }
            _ => Err(self.err("PARSE", format!("expected {what}"))),
        }
    }

    fn target(&mut self) -> PR<Target> {
        let (src, span) = self.name("a path or selector")?;
        let mut sel = Sel {
            source: src.clone(),
            on: None,
            above: false,
            scope: None,
            conds: Vec::new(),
            span,
        };
        let mut structured = false;
        // In `put`, `on` and `in` are relations, not selector parts.
        // `<source> on X` (direct support), `<source> above X` (at any depth).
        if matches!(self.word(), Some("on" | "above"))
            && self.word_at(1).is_some()
            && self.head != "put"
        {
            sel.above = self.word() == Some("above");
            self.i += 1;
            sel.on = Some(self.name("a path after 'on'")?.0);
            structured = true;
        }
        if self.word() == Some("in") && self.word_at(1).is_some() && self.head != "put" {
            self.i += 1;
            sel.scope = Some(self.name("a path after 'in'")?.0);
            structured = true;
        }
        if let Some(w) = self.word() {
            if w == "where" || WHERE_TYPOS.contains(&w) {
                if w != "where" {
                    let l = self.peek().expect("word");
                    return Err(self
                        .err("SELECTOR", format!("'{w}' should be 'where'"))
                        .repair(Self::a(l), Self::b(l), "where"));
                }
                self.i += 1;
                self.conds(&mut sel.conds)?;
                structured = true;
            }
        }
        let selector_source = matches!(src.as_str(), "all" | "things" | "nodes" | "rooms")
            || src.starts_with("@q")
            || src.contains('*')
            || src.contains('?')
            || src.contains("//")
            || FLAGS.contains(&src.as_str())
            || (crate::graph::Kind::parse(&src).is_some() && src.ends_with('s'));
        if structured || selector_source {
            Ok(Target::Sel(sel))
        } else {
            Ok(Target::Path { path: src, span })
        }
    }

    fn conds(&mut self, out: &mut Vec<Cond>) -> PR<()> {
        loop {
            let Some(l) = self.peek() else {
                return Err(self.err("SELECTOR", "a condition must follow 'where'/'and'"));
            };
            let Tok::Word(k) = &l.tok else {
                return Err(self.err(
                    "SELECTOR",
                    format!("expected a condition, found '{}'", l.raw),
                ));
            };
            let op = match self.at(1).map(|x| &x.tok) {
                Some(Tok::Sym(s)) if matches!(*s, "=" | "!=" | ">" | "<" | ">=" | "<=") => *s,
                Some(Tok::Sym("==")) => {
                    let o = self.at(1).expect("op");
                    return Err(self
                        .err("SELECTOR", "conditions compare with '=', not '=='")
                        .repair(Self::a(o), Self::b(o), "="));
                }
                _ => {
                    if FLAGS.contains(&k.as_str()) {
                        self.i += 1;
                        out.push(Cond::Flag(k.clone()));
                        if !self.cond_and()? {
                            return Ok(());
                        }
                        continue;
                    }
                    let near = nearest(k, FLAGS.iter().copied());
                    let mut e = self
                        .err(
                            "SELECTOR",
                            format!("'{k}' is not a condition (key=value or a flag)"),
                        )
                        .near(near.clone());
                    if let Some(n0) = near.first() {
                        e = e.repair(Self::a(l), Self::b(l), n0.clone());
                    }
                    return Err(e);
                }
            };
            if !COND_KEYS.contains(&k.as_str()) {
                let near = nearest(k, COND_KEYS.iter().copied());
                let mut e = self
                    .err("SELECTOR", format!("no selector key '{k}'"))
                    .near(near.clone());
                if let Some(n0) = near.first() {
                    e = e.repair(Self::a(l), Self::b(l), n0.clone());
                }
                return Err(e);
            }
            self.i += 2;
            if self.done()
                || (self.word().is_some() && (self.sym_at(1, "=") || self.sym_at(1, "~")))
            {
                return Err(self.err(
                    "VALUE",
                    format!("'{k}{op}' needs a value, e.g. {k}{op}{}", example_value(k)),
                ));
            }
            let val = self.scalar()?;
            out.push(Cond::Cmp {
                key: k.clone(),
                op: op.to_string(),
                val,
            });
            if !self.cond_and()? {
                return Ok(());
            }
        }
    }

    /// After a condition: `and` continues; `&&`, `&`, `,` are repaired to `and`.
    fn cond_and(&mut self) -> PR<bool> {
        if self.word() == Some("and") && !self.word_at(1).is_some_and(is_head) {
            self.i += 1;
            return Ok(true);
        }
        if self.word() == Some("or") {
            return Err(self.err(
                "SELECTOR",
                "'or' is not supported; write two statements or use a glob",
            ));
        }
        let joiner = matches!(
            self.peek().map(|l| &l.tok),
            Some(Tok::Sym("&&" | "&" | ","))
        );
        let cond_next = self.word_at(1).is_some_and(|w| COND_KEYS.contains(&w) || FLAGS.contains(&w))
            && (self.at(2).is_some_and(|l| {
                matches!(&l.tok, Tok::Sym(s) if matches!(*s, "=" | "!=" | ">" | "<" | ">=" | "<="))
            }) || self.word_at(1).is_some_and(|w| FLAGS.contains(&w)));
        if joiner && cond_next && self.head != "set" {
            let l = self.peek().expect("joiner");
            return Err(self
                .err("SELECTOR", "conditions are joined with 'and'")
                .repair(Self::a(l), Self::b(l), " and"));
        }
        if joiner
            && cond_next
            && self.head == "set"
            && matches!(self.peek().map(|l| &l.tok), Some(Tok::Sym("&&" | "&")))
        {
            let l = self.peek().expect("joiner");
            return Err(self
                .err("SELECTOR", "conditions are joined with 'and'")
                .repair(Self::a(l), Self::b(l), " and"));
        }
        Ok(false)
    }

    fn sel_only(&mut self) -> PR<Sel> {
        match self.target()? {
            Target::Sel(s) => Ok(s),
            Target::Path { path, span } => Ok(Sel {
                source: path,
                on: None,
                above: false,
                scope: None,
                conds: Vec::new(),
                span,
            }),
        }
    }

    // ---------------------------------------------------------------------------------
    // statements
    // ---------------------------------------------------------------------------------

    fn stmt(&mut self) -> PR<Stmt> {
        let Some(first) = self.peek() else {
            return Err(self.err("PARSE", "empty statement"));
        };
        let Tok::Word(h) = &first.tok else {
            return Err(self.err(
                "PARSE",
                format!("a statement starts with a verb, not '{}'", first.raw),
            ));
        };
        let h = h.clone();
        if CORE.contains(&h.as_str()) {
            self.head = h.clone();
            self.i += 1;
            let s = match h.as_str() {
                "make" => self.make()?,
                "set" => self.set()?,
                "put" => self.put()?,
                "drop" => self.drop_()?,
                "pattern" => self.pattern()?,
                "fasten" => self.fasten()?,
                _ => self.rule()?,
            };
            if !self.done() {
                if self.at_statement_break() {
                    return Err(self.separator_error());
                }
                let l = self.peek().expect("not done");
                return Err(self.err(
                    "PARSE",
                    format!("unexpected '{}' after the statement", l.raw),
                ));
            }
            return Ok(s);
        }
        if PASS.contains(&h.as_str()) {
            let rest = self.text(Self::b(first), self.src.chars().count());
            return Ok(Stmt::Head {
                head: h,
                rest: rest.trim().to_string(),
            });
        }
        self.head = h.clone();
        // A verb in second place: `table set height=75cm`; a filler word before the verb
        // (`please drop x`, `world set …`) is removed.
        if let Some(Tok::Word(w2)) = self.at(1).map(|l| &l.tok) {
            if CORE.contains(&w2.as_str()) && FILLERS.contains(&h.to_ascii_lowercase().as_str()) {
                let second = self.at(1).expect("second");
                return Err(self
                    .err(
                        "ORDER",
                        format!("a statement starts with its verb ('{w2}')"),
                    )
                    .repair(Self::a(first), Self::a(second), ""));
            }
            if CORE.contains(&w2.as_str()) {
                let second = self.at(1).expect("second");
                let fixed = format!(
                    "{} {}{}",
                    w2,
                    first.raw,
                    self.text(Self::b(second), self.src.chars().count())
                );
                let n = self.src.chars().count();
                return Err(self
                    .err(
                        "ORDER",
                        format!("a statement starts with its verb ('{w2}')"),
                    )
                    .repair(0, n, fixed));
            }
        }
        // `move vase onto table`: a relation, not `to`/`by`, makes it a `put`.
        if h == "move" && self.word_at(2).is_some_and(is_relation) {
            return Err(self
                .err("UNKNOWN_HEAD", "move takes to/by; a relation is a put")
                .repair(Self::a(first), Self::b(first), "put"));
        }
        // `place mug on(table)`, `delete x`, `mkae x : …`
        match head_for(&h) {
            Some(good) => Err(self
                .err("UNKNOWN_HEAD", format!("no verb '{h}'"))
                .near(vec![good.to_string()])
                .repair(Self::a(first), Self::b(first), good)),
            None => Err(self
                .err(
                    "UNKNOWN_HEAD",
                    format!("no verb '{h}'; verbs: {}", CORE.join(" ")),
                )
                .near(nearest(&h, CORE.iter().chain(PASS.iter()).copied()))),
        }
    }

    fn make(&mut self) -> PR<Stmt> {
        let (mut path, mut path_span) =
            self.name("a path to create, e.g. make kitchen/table : table")?;
        // `make garage/box 40x30x20cm`: a size and no kind is a box.
        let sized_box = matches!(self.peek().map(|l| &l.tok), Some(Tok::Num { .. }));
        if self.sym(":") {
            self.i += 1;
        } else if sized_box {
        } else if self.word().is_some() {
            // `make kitchen/table table`: the ':' is missing.
            let a = self.t[self.i - 1].span.col as usize - 1 + self.t[self.i - 1].span.len as usize;
            let b = self.pos();
            return Err(self
                .err(
                    "SEPARATOR",
                    "make <path> : <archetype> (the ':' is missing)",
                )
                .repair(a, b, " : "));
        } else {
            return Err(self.err(
                "VALUE",
                format!("what is {path}? e.g. make {path} : box 40cm x 30cm x 20cm"),
            ));
        }
        let arch = if sized_box {
            "box".to_string()
        } else {
            let Some(al) = self.peek() else {
                return Err(self.err(
                    "VALUE",
                    format!("what is {path}? e.g. make {path} : box 40x30x20cm"),
                ));
            };
            let Tok::Word(arch) = &al.tok else {
                return Err(self.err(
                    "PARSE",
                    format!("an archetype must follow ':', found '{}'", al.raw),
                ));
            };
            let arch = arch.clone();
            let arch_l = al;
            self.i += 1;
            // `make table : kitchen/table`: path and archetype swapped.
            // Only when the new path is itself an archetype word: `make spanner_7 :
            // library/products/cup` (a library part by path) is valid.
            let path_is_arch = super::arch::get(&path).is_some()
                || super::arch::singular(&path).is_some()
                || super::arch::CONTAINERS.contains(&path.as_str());
            if arch.contains('/') && !path.contains('/') && path_is_arch && !self.sym("=") {
                let first = &self.t[1];
                let fixed = format!("{arch} : {path}");
                let _ = &mut path_span;
                return Err(self
                    .err("ORDER", "make <new path> : <archetype> (they are swapped)")
                    .repair(Self::a(first), Self::b(arch_l), fixed));
            }
            arch
        };
        if arch == "like" {
            // `make x : like y` keeps `like` and its source as words.
        }
        let mut size = Vec::new();
        let mut words = Vec::new();
        let mut args = Vec::new();
        let mut each = None;
        while !self.done() {
            if self.at_statement_break() {
                return Err(self.separator_error());
            }
            match self.peek().map(|l| &l.tok) {
                Some(Tok::Word(w)) if w == "for" => {
                    self.i += 1;
                    if self.word() != Some("each") {
                        return Err(self.err("PARSE", "'for' is followed by 'each <selector>'"));
                    }
                    self.i += 1;
                    each = Some(self.sel_only()?);
                }
                Some(Tok::Word(_)) if self.sym_at(1, "=") || self.sym_at(1, "~") => {
                    args.push(self.assign()?);
                }
                Some(Tok::Num { .. }) | Some(Tok::Sym("(")) if size.is_empty() => {
                    size.push(self.scalar()?);
                    while self.word() == Some("x") {
                        self.i += 1;
                        size.push(self.scalar()?);
                    }
                    // `40x30x20cm`: the last unit is every number's.
                    if let Some(Value::Qty { unit, .. }) = size.last().cloned() {
                        for v in size.iter_mut() {
                            if let Value::Num(n) = v {
                                *v = Value::Qty {
                                    n: *n,
                                    unit: unit.clone(),
                                };
                            }
                        }
                    }
                }
                Some(Tok::Word(w)) => {
                    let w = w.clone();
                    self.i += 1;
                    words.push(w);
                }
                Some(Tok::Str(s)) => {
                    let s = format!("\"{s}\"");
                    self.i += 1;
                    words.push(s);
                }
                _ => {
                    let l = self.peek().expect("not done");
                    return Err(self.err("PARSE", format!("unexpected '{}' in make", l.raw)));
                }
            }
        }
        let _ = &mut path;
        Ok(Stmt::Make {
            path,
            path_span,
            arch,
            size,
            words,
            args,
            each,
            children: Vec::new(),
        })
    }

    fn set(&mut self) -> PR<Stmt> {
        // `set table.height=75cm`: the dotted form.
        if let (Some(w), true) = (self.word(), self.sym_at(1, "=") || self.sym_at(1, "~")) {
            if let Some((p, k)) = w.rsplit_once('.') {
                if super::keys::is_key(k) && !p.is_empty() {
                    let l = self.peek().expect("word");
                    let (p, k) = (p.to_string(), k.to_string());
                    let span = Span {
                        line: l.span.line,
                        col: l.span.col,
                        len: p.chars().count() as u32,
                    };
                    self.i += 1;
                    let dist = self.sym("~");
                    self.i += 1;
                    let val = self.scalar()?;
                    // The assignment's own span: `height=75cm` after the dot.
                    let kcol = l.span.col + span.len + 1;
                    let vend = Self::b(&self.t[self.i - 1]) as u32;
                    let aspan = Span {
                        line: l.span.line,
                        col: kcol,
                        len: vend.saturating_sub(kcol - 1),
                    };
                    let mut assigns = vec![Assign {
                        key: k,
                        dist,
                        rel: false,
                        val,
                        span: aspan,
                    }];
                    self.assigns(&mut assigns)?;
                    return Ok(Stmt::Set {
                        target: Target::Path { path: p, span },
                        assigns,
                    });
                }
            }
            // `set height=75cm table`: the target is after the values.
            let start = self.i;
            let mut probe = Vec::new();
            while self.word().is_some() && (self.sym_at(1, "=") || self.sym_at(1, "~")) {
                match self.assign() {
                    Ok(a) => probe.push(a),
                    Err(_) => break,
                }
            }
            if let Some(Tok::Word(t)) = self.peek().map(|l| &l.tok) {
                if self.i + 1 == self.t.len() {
                    let tl = self.peek().expect("target");
                    let first = &self.t[start];
                    let mid = self
                        .text(Self::a(first), Self::a(tl))
                        .trim_end()
                        .to_string();
                    let n = self.src.chars().count();
                    return Err(self
                        .err("ORDER", "set <target> key=value: the target comes first")
                        .repair(Self::a(first), n, format!("{t} {mid}")));
                }
            }
            self.i = start;
            return Err(self.err(
                "PARSE",
                "set <path|selector> key=value, e.g. set table height=75cm",
            ));
        }
        let target = self.target()?;
        let mut assigns = Vec::new();
        if self.done() {
            return Err(self.err(
                "VALUE",
                format!(
                    "what should change? e.g. set {} material=oak",
                    target.print()
                ),
            ));
        }
        self.assigns(&mut assigns)?;
        Ok(Stmt::Set { target, assigns })
    }

    fn put(&mut self) -> PR<Stmt> {
        // `put on table cup`: the relation came first.
        if let Some(w) = self.word() {
            if rel_for(w).is_some() && self.t.len() - self.i == 3 {
                let r = self.peek().expect("rel");
                let o = self.at(1).expect("other");
                let x = self.at(2).expect("target");
                if let (Tok::Word(_), Tok::Word(_)) = (&o.tok, &x.tok) {
                    let n = self.src.chars().count();
                    return Err(self.err("ORDER", "put <thing> <relation> <place>").repair(
                        Self::a(r),
                        n,
                        format!("{} {} {}", x.raw, r.raw, o.raw),
                    ));
                }
            }
        }
        let target = self.target()?;
        let Some(rl) = self.peek() else {
            return Err(self.err(
                "VALUE",
                format!(
                    "where should {} go? e.g. put {} on table",
                    target.print(),
                    target.print()
                ),
            ));
        };
        let rel = match &rl.tok {
            Tok::Word(w) => match rel_for(w) {
                Some(r) if r == w.as_str() => r,
                Some(r) => {
                    return Err(self
                        .err("PARSE", format!("relation '{w}' is written '{r}'"))
                        .repair(Self::a(rl), Self::b(rl), r))
                }
                None => {
                    // `put cup table`: missing relation, when the next word is the last.
                    if self.i + 1 == self.t.len() || self.sym_at(1, "=") {
                        let near = nearest(w, RELATIONS.iter().copied());
                        if near.is_empty() || self.i + 1 == self.t.len() {
                            let a = Self::a(rl);
                            return Err(self
                                .err(
                                    "PARSE",
                                    format!("a relation ({}) is missing", RELATIONS.join(" ")),
                                )
                                .repair(a, a, "on "));
                        }
                    }
                    let near = nearest(w, RELATIONS.iter().copied());
                    let mut e = self
                        .err(
                            "PARSE",
                            format!("no relation '{w}'; relations: {}", RELATIONS.join(" ")),
                        )
                        .near(near.clone());
                    if let Some(n0) = near.first() {
                        e = e.repair(Self::a(rl), Self::b(rl), n0.clone());
                    }
                    return Err(e);
                }
            },
            _ => return Err(self.err("PARSE", format!("expected a relation, found '{}'", rl.raw))),
        };
        self.i += 1;
        // `on top of table`: the phrase is the relation `on`.
        if rel == "on" && self.word() == Some("top") && self.word_at(1) == Some("of") {
            let a = Self::a(rl);
            let b = Self::b(self.at(1).expect("of"));
            return Err(self
                .err("PARSE", "'on top of' is written 'on'")
                .repair(a, b, "on"));
        }
        // `on(table)`: the old call form.
        if self.sym("(") {
            let open = self.peek().expect("(");
            if let (Some(Tok::Word(o)), true) = (self.at(1).map(|l| &l.tok), self.sym_at(2, ")")) {
                let close = self.at(2).expect(")");
                return Err(self
                    .err("PARSE", format!("write '{rel} {o}' without parentheses"))
                    .repair(Self::a(open), Self::b(close), format!(" {o}")));
            }
        }
        let (other, other_span) = self.name(&format!("a path after '{rel}'"))?;
        let mut args = Vec::new();
        self.assigns(&mut args)?;
        Ok(Stmt::Put {
            target,
            rel: rel.to_string(),
            other,
            other_span,
            args,
        })
    }

    fn drop_(&mut self) -> PR<Stmt> {
        if self.done() {
            return Err(self.err("VALUE", "what should go? e.g. drop kitchen/chair_3"));
        }
        let target = self.target()?;
        // `drop a b`: one statement per path.
        if let (Target::Path { .. }, Some(_)) = (&target, self.word()) {
            let mut rest = Vec::new();
            while let Some(l) = self.peek() {
                match &l.tok {
                    Tok::Word(w) if !is_head(w) => rest.push(w.clone()),
                    _ => break,
                }
                self.i += 1;
            }
            if self.done() && !rest.is_empty() {
                let n = self.src.chars().count();
                let first = self.text(0, n);
                let first = first
                    .split_whitespace()
                    .take(2)
                    .collect::<Vec<_>>()
                    .join(" ");
                let fixed = std::iter::once(first)
                    .chain(rest.iter().map(|r| format!("drop {r}")))
                    .collect::<Vec<_>>()
                    .join("; ");
                return Err(self
                    .err(
                        "SEPARATOR",
                        "one path per drop; separate statements with ';'",
                    )
                    .repair(0, n, fixed));
            }
        }
        Ok(Stmt::Drop { target })
    }

    fn pattern(&mut self) -> PR<Stmt> {
        let (path, path_span) = self.name("a path to repeat")?;
        let mode = match self.word() {
            Some("along") | Some("around") => {
                let w = self.word().expect("mode").to_string();
                self.i += 1;
                let (p, _) = self.name(&format!("a path after '{w}'"))?;
                if w == "along" {
                    PatMode::Along(p)
                } else {
                    PatMode::Around(p)
                }
            }
            Some("grid") => {
                self.i += 1;
                let mut v = Vec::new();
                loop {
                    match self.peek().map(|l| &l.tok) {
                        Some(Tok::Num { n, unit: None }) if *n >= 1.0 && n.fract() == 0.0 => {
                            v.push(*n as u32);
                            self.i += 1;
                        }
                        _ => {
                            return Err(self.err("VALUE", "grid takes counts: grid 4 x 3 step=50mm"))
                        }
                    }
                    if self.word() == Some("x") {
                        self.i += 1;
                    } else {
                        break;
                    }
                }
                PatMode::Grid(v)
            }
            Some(w) => {
                let l = self.peek().expect("w");
                let near = nearest(w, ["along", "around", "grid"]);
                let mut e = self
                    .err("PARSE", "pattern <path> along|around <path> | grid A x B")
                    .near(near.clone());
                if let Some(n0) = near.first() {
                    e = e.repair(Self::a(l), Self::b(l), n0.clone());
                }
                return Err(e);
            }
            None => {
                return Err(self.err(
                    "PARSE",
                    "pattern <path> along|around <path> | grid A x B count=N",
                ))
            }
        };
        let mut args = Vec::new();
        self.assigns(&mut args)?;
        Ok(Stmt::Pattern {
            path,
            path_span,
            mode,
            args,
        })
    }

    fn fasten(&mut self) -> PR<Stmt> {
        let ex = "fasten lid to box with 4 x M4 on corners";
        let (a, _) = self.name("a path to fasten")?;
        if self.word() != Some("to") {
            return Err(self.err("PARSE", format!("expected 'to', e.g. {ex}")));
        }
        self.i += 1;
        let (b, _) = self.name("a path after 'to'")?;
        if self.word() != Some("with") {
            return Err(self.err("PARSE", format!("expected 'with N x <part>', e.g. {ex}")));
        }
        self.i += 1;
        let n = match self.peek().map(|l| &l.tok) {
            Some(Tok::Num { n, unit: None }) if *n >= 1.0 && n.fract() == 0.0 => *n as u32,
            _ => return Err(self.err("VALUE", format!("a count must follow 'with', e.g. {ex}"))),
        };
        self.i += 1;
        if self.word() != Some("x") {
            return Err(self.err("PARSE", format!("expected 'x <part>', e.g. {ex}")));
        }
        self.i += 1;
        let (part, _) = self.name("a fastener (M4, bolt_m8, ...)")?;
        let mut on = None;
        if self.word() == Some("on") {
            self.i += 1;
            on = Some(self.name("where the fasteners go (corners, ...)")?.0);
        }
        let mut args = Vec::new();
        self.assigns(&mut args)?;
        Ok(Stmt::Fasten {
            a,
            b,
            n,
            part,
            on,
            args,
        })
    }

    fn rule(&mut self) -> PR<Stmt> {
        let mut assigns = Vec::new();
        if self.done() {
            return Err(self.err("VALUE", "rule key=value, e.g. rule gravity=1.62m/s2"));
        }
        self.assigns(&mut assigns)?;
        Ok(Stmt::Rule { assigns })
    }
}

fn example_value(key: &str) -> String {
    super::keys::example(key)
}

/// Parses one raw statement without repairs.
pub fn parse_raw(text: &str, line: u32) -> Result<Stmt, LangError> {
    let toks = lex::lex(text, line, 1).map_err(|e| {
        let mut x = LangError::new("PARSE", "patch", e.msg);
        x.line = line;
        x
    })?;
    let mut p = P {
        t: &toks,
        i: 0,
        src: text,
        head: toks
            .first()
            .map(|l| l.raw.clone())
            .unwrap_or_else(|| "patch".into()),
    };
    p.stmt().map_err(|mut e| {
        e.line = line;
        e
    })
}

/// Parses one statement; on an error, applies its repair and re-parses (up to four
/// repairs) so the error carries a corrected statement that parses.
pub fn parse_statement(raw: &Raw) -> Result<Statement, LangError> {
    match parse_raw(&raw.text, raw.line) {
        Ok(mut s) => {
            if let Stmt::Make { children, .. } = &mut s {
                *children = raw.children.iter().map(|c| c.1.clone()).collect();
            }
            Ok(Statement {
                stmt: s,
                line: raw.line,
                src: raw.text.clone(),
            })
        }
        Err(e) => Err(with_fix(e, &raw.text, raw.line, |t| {
            check_text(t, raw.line)
        })),
    }
}

/// A statement written inside `scope` (indented under `make scope : …`): its paths are
/// relative to the scope (a leading `/` keeps a path absolute), and a selector without
/// `in` looks in the scope.
pub fn within(st: Stmt, scope: &str) -> Stmt {
    let p = |x: &str| -> String {
        match x.strip_prefix('/') {
            Some(abs) => abs.to_string(),
            None => format!("{scope}/{x}"),
        }
    };
    let t = |tg: Target| -> Target {
        match tg {
            Target::Path { path, span } => Target::Path {
                path: p(&path),
                span,
            },
            Target::Sel(mut s) => {
                if s.scope.is_none() {
                    s.scope = Some(scope.to_string());
                } else {
                    s.scope = s.scope.map(|x| p(&x));
                }
                s.on = s.on.map(|x| p(&x));
                Target::Sel(s)
            }
        }
    };
    match st {
        Stmt::Make {
            path,
            path_span,
            arch,
            size,
            words,
            args,
            mut each,
            children,
        } => {
            if let Some(sel) = each.as_mut() {
                if sel.scope.is_none() {
                    sel.scope = Some(scope.to_string());
                }
            }
            let path = if path.starts_with("each/") {
                path
            } else {
                p(&path)
            };
            Stmt::Make {
                path,
                path_span,
                arch,
                size,
                words,
                args,
                each,
                children,
            }
        }
        Stmt::Set { target, assigns } => Stmt::Set {
            target: t(target),
            assigns,
        },
        Stmt::Drop { target } => Stmt::Drop { target: t(target) },
        Stmt::Put {
            target,
            rel,
            other,
            other_span,
            args,
        } => Stmt::Put {
            target: t(target),
            rel,
            other: p(&other),
            other_span,
            args,
        },
        Stmt::Pattern {
            path,
            path_span,
            mode,
            args,
        } => Stmt::Pattern {
            path: p(&path),
            path_span,
            mode: match mode {
                PatMode::Along(x) => PatMode::Along(p(&x)),
                PatMode::Around(x) => PatMode::Around(p(&x)),
                m => m,
            },
            args,
        },
        Stmt::Fasten {
            a,
            b,
            n,
            part,
            on,
            args,
        } => Stmt::Fasten {
            a: p(&a),
            b: p(&b),
            n,
            part,
            on,
            args,
        },
        other => other,
    }
}

/// The first whitespace-separated word of `s` and the rest.
pub fn split_first_word(s: &str) -> (&str, &str) {
    match s.find(char::is_whitespace) {
        Some(i) => (&s[..i], s[i..].trim_start()),
        None => (s, ""),
    }
}

/// `key=value …` assignments alone (the options of a pass-through head).
pub fn parse_assigns(s: &str) -> Result<Vec<Assign>, LangError> {
    let lx = lex::lex(s, 1, 1).map_err(|e| LangError::new("PARSE", "", e.msg))?;
    let mut p = P {
        t: &lx,
        i: 0,
        head: String::new(),
        src: s,
    };
    let mut out = Vec::new();
    p.assigns(&mut out)?;
    if !p.done() {
        return Err(p.err("PARSE", "expected key=value"));
    }
    Ok(out)
}

/// Parses every statement of `t` (a repair may split one statement into two).
pub fn check_text(t: &str, line: u32) -> Result<(), LangError> {
    for r in lex::split(t) {
        parse_raw(&r.text, line)?;
    }
    Ok(())
}

/// Follows repairs from `e` until `check` accepts the text (≤ 4 steps); fills `e.fix`.
pub fn with_fix(
    mut e: LangError,
    text: &str,
    line: u32,
    mut check: impl FnMut(&str) -> Result<(), LangError>,
) -> LangError {
    let mut cur = e.clone();
    let mut t = text.to_string();
    for _ in 0..4 {
        match cur.fixer.clone().map(|f| *f) {
            Some(super::errors::Fixer::At(r)) => t = r.apply(&t),
            Some(super::errors::Fixer::Move(a, b)) => {
                if !t.contains(&a) {
                    return e;
                }
                t = format!("{}{b}", t.replacen(&a, "", 1).trim_end());
            }
            Some(super::errors::Fixer::Subst(a, b)) => {
                if !t.contains(&a) {
                    return e;
                }
                t = t.replacen(&a, &b, 1);
            }
            Some(super::errors::Fixer::Suggest(_)) | None => return e,
        }
        // Normalise spacing of the repaired text.
        t = t.split_whitespace().collect::<Vec<_>>().join(" ");
        match check(&t) {
            Ok(()) => {
                e.fix = Some(t);
                e.line = line;
                return e;
            }
            Err(e2) => cur = e2,
        }
    }
    e
}

/// Strips a trailing `budget=N` and a leading `@rN` guard from a patch text.
pub fn strip_patch_args(text: &str) -> (String, Option<u64>, Option<usize>) {
    let mut t = text.trim().to_string();
    let mut budget = None;
    if let Some(i) = t.rfind("budget=") {
        let tail = &t[i + 7..];
        if !tail.is_empty() && tail.chars().all(|c| c.is_ascii_digit()) {
            let before = &t[..i];
            if before.is_empty() || before.ends_with(char::is_whitespace) {
                budget = tail.parse().ok();
                t = before.trim_end().to_string();
            }
        }
    }
    let mut guard = None;
    if let Some(rest) = t.strip_prefix("@r") {
        let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
        if !digits.is_empty() {
            guard = digits.parse().ok();
            let n = 2 + digits.len();
            // Keep columns: blank the guard instead of removing it.
            t = format!("{}{}", " ".repeat(n), &t[n..]);
        }
    }
    (t, guard, budget)
}

/// Parses a whole patch: statements and the first error (with its fix), if any. All
/// statements are parsed so that every error can be reported; the patch applies only
/// when there is none.
pub fn parse_patch(text: &str) -> (Patch, Vec<LangError>) {
    let (t, guard, budget) = strip_patch_args(text);
    // `for k in 1..4` blocks repeat the indented lines below them.
    let t = if t.lines().any(|l| l.trim_start().starts_with("for ")) {
        match super::asm::expand_for(&t) {
            Ok(x) => x,
            Err(e) => {
                let p = Patch {
                    guard,
                    dry: false,
                    budget,
                    stmts: Vec::new(),
                };
                return (p, vec![e]);
            }
        }
    } else {
        t
    };
    let mut p = Patch {
        guard,
        dry: false,
        budget,
        stmts: Vec::new(),
    };
    let mut errs = Vec::new();
    for raw in lex::split(&t) {
        // A guard on a later statement (`set …; @r41 put …`) guards the patch.
        let mut raw = raw;
        if let Some(rest) = raw.text.strip_prefix("@r") {
            let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
            if let Ok(g) = digits.parse::<u64>() {
                p.guard = Some(p.guard.map_or(g, |x| x.min(g)));
                raw.text = rest[digits.len()..].trim().to_string();
            }
        }
        match parse_statement(&raw) {
            Ok(mut s) => {
                // Lines indented under `make P : …` that are statements act inside P: their
                // paths are relative to P (`make desk : desk` makes P/desk).
                let mut scoped = Vec::new();
                if let Stmt::Make { path, children, .. } = &mut s.stmt {
                    let scope = path.clone();
                    let mut keep = Vec::new();
                    for (k, c) in children.drain(..).enumerate() {
                        let first = c.split_whitespace().next().unwrap_or("");
                        if matches!(
                            first,
                            "make" | "set" | "put" | "drop" | "pattern" | "fasten"
                        ) {
                            let line = raw.children.get(k).map_or(raw.line, |x| x.0);
                            match parse_raw(&c, line) {
                                Ok(st) => scoped.push(Statement {
                                    stmt: within(st, &scope),
                                    line,
                                    src: c.clone(),
                                }),
                                Err(e) => errs.push(e),
                            }
                        } else {
                            keep.push(c);
                        }
                    }
                    *children = keep;
                }
                p.stmts.push(s);
                p.stmts.extend(scoped);
            }
            Err(e) => errs.push(e),
        }
    }
    (p, errs)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ok(s: &str) -> Stmt {
        parse_raw(s, 1).unwrap_or_else(|e| panic!("{s}: {}", e.render()))
    }

    fn fix(s: &str) -> Option<String> {
        let r = lex::split(s);
        parse_statement(&r[0]).err().and_then(|e| e.fix)
    }

    #[test]
    fn statements() {
        assert!(matches!(ok("set table height=75cm"), Stmt::Set { .. }));
        assert!(matches!(ok("set table.height=75cm"), Stmt::Set { .. }));
        assert!(matches!(
            ok("make kitchen/table : table oak 160cm x 90cm"),
            Stmt::Make { .. }
        ));
        assert!(matches!(ok("put cup on table gap=2cm"), Stmt::Put { .. }));
        assert!(matches!(
            ok("set rooms where stem=kitchen and area>=12m2 floor=tile"),
            Stmt::Set { .. }
        ));
        assert!(matches!(
            ok("pattern chair around table count=6 r=90cm"),
            Stmt::Pattern { .. }
        ));
        assert!(matches!(
            ok("pattern bolt grid 4 x 3 step=50mm"),
            Stmt::Pattern { .. }
        ));
        assert!(matches!(
            ok("fasten lid to box with 4 x M4 on corners"),
            Stmt::Fasten { .. }
        ));
        assert!(matches!(
            ok("rule gravity=1.62m/s2 seed=7"),
            Stmt::Rule { .. }
        ));
        assert!(matches!(
            ok("set table height~normal(740mm,15mm)"),
            Stmt::Set { .. }
        ));
        assert!(matches!(
            ok("mate a.x to b.y hinge range=-40..40deg"),
            Stmt::Head { .. }
        ));
        assert!(matches!(
            ok("make each/island : island for each rooms where stem=kitchen"),
            Stmt::Make { .. }
        ));
        assert!(matches!(
            ok("rule gravity=(0,0,-1.62)m/s2"),
            Stmt::Rule { .. }
        ));
    }

    #[test]
    fn repairs() {
        assert_eq!(fix("mkae a : box").as_deref(), Some("make a : box"));
        assert_eq!(
            fix("place cup on table").as_deref(),
            Some("put cup on table")
        );
        assert_eq!(
            fix("put cup on(table)").as_deref(),
            Some("put cup on table")
        );
        assert_eq!(fix("put on table cup").as_deref(), Some("put cup on table"));
        assert_eq!(
            fix("set height=75cm table").as_deref(),
            Some("set table height=75cm")
        );
        assert_eq!(
            fix("table set height=75cm").as_deref(),
            Some("set table height=75cm")
        );
        assert_eq!(
            fix("set table height 75cm").as_deref(),
            Some("set table height=75cm")
        );
        assert_eq!(
            fix("set table height=75cms").as_deref(),
            Some("set table height=75cm")
        );
        assert_eq!(
            fix("set chairs wher material=pine material=oak").as_deref(),
            Some("set chairs where material=pine material=oak")
        );
        assert_eq!(
            fix("drop chairs where material==pine").as_deref(),
            Some("drop chairs where material=pine")
        );
        assert_eq!(
            fix("set table height=75cm, put cup on table").as_deref(),
            Some("set table height=75cm; put cup on table")
        );
        assert_eq!(
            fix("make kitchen/table table").as_deref(),
            Some("make kitchen/table : table")
        );
        assert_eq!(fix("set a h=1m, w=2m").as_deref(), Some("set a h=1m w=2m"));
    }
}
