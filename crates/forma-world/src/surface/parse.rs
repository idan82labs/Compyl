//! Grammar of the `world` and `ask` tools.
//!
//! Text is split into statements at `;` and newlines (outside quotes). A statement is a
//! verb plus arguments (`world`) or a list of calls (`ask`):
//!
//! ```text
//! world open shot.blend
//! world set gravity=1.62 mug.mass=0.3 Armature.bone.LeftFoot=foot.L
//! world place mug on(table) near(lamp, 0.1, 0.4) facing(door)
//! ask mass(mug) com(mug); stable(sim, seeds=32)
//! ```
//!
//! Values: numbers (`0.1`, `-3.7`, `1e-3`, optionally suffixed `m cm mm kg g s ms deg`),
//! tuples `(0,0,-3.7)`, names (`table`, `Cube.001`, `mixamorig:Hips`) and quoted strings
//! (`"Cube 001"`). Every error carries the 1-based column in the text it was given.

use std::fmt;

/// A parse error: where, what, and one valid example of the construct.
#[derive(Clone, Debug, PartialEq)]
pub struct ParseError {
    /// 0-based character offset into the whole tool text.
    pub at: usize,
    pub msg: String,
    pub example: &'static str,
}

impl fmt::Display for ParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "col {}: {}", self.at + 1, self.msg)
    }
}

pub type PResult<T> = std::result::Result<T, ParseError>;

#[derive(Clone, Debug, PartialEq)]
pub enum Val {
    Num(f64),
    Tuple(Vec<f64>),
    Name(String),
    Str(String),
}

impl Val {
    /// The text of a name or string.
    pub fn as_name(&self) -> Option<&str> {
        match self {
            Val::Name(s) | Val::Str(s) => Some(s),
            _ => None,
        }
    }
    pub fn as_num(&self) -> Option<f64> {
        match self {
            Val::Num(x) => Some(*x),
            _ => None,
        }
    }
    pub fn text(&self) -> String {
        match self {
            Val::Num(x) => crate::ingest::num_text(*x),
            Val::Tuple(v) => format!(
                "({})",
                v.iter()
                    .map(|x| crate::ingest::num_text(*x))
                    .collect::<Vec<_>>()
                    .join(",")
            ),
            Val::Name(s) => s.clone(),
            Val::Str(s) => format!("\"{s}\""),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Arg {
    pub key: Option<String>,
    pub val: Val,
    pub at: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Call {
    pub name: String,
    pub args: Vec<Arg>,
    pub at: usize,
}

impl Call {
    /// Canonical text: `near(lamp, 0.1, 0.4)`.
    pub fn text(&self) -> String {
        let a: Vec<String> = self
            .args
            .iter()
            .map(|a| match &a.key {
                Some(k) => format!("{k}={}", a.val.text()),
                None => a.val.text(),
            })
            .collect();
        format!("{}({})", self.name, a.join(", "))
    }
    pub fn positional(&self) -> Vec<&Arg> {
        self.args.iter().filter(|a| a.key.is_none()).collect()
    }
    pub fn kw(&self, key: &str) -> Option<&Arg> {
        self.args.iter().find(|a| a.key.as_deref() == Some(key))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Assign {
    pub key: String,
    pub val: Val,
    pub at: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub enum WorldCmd {
    Open {
        path: String,
        at: usize,
    },
    Show {
        name: Option<String>,
        at: usize,
    },
    Set(Vec<Assign>),
    Place {
        body: String,
        rels: Vec<Call>,
        at: usize,
    },
    Check,
}

// --------------------------------------------------------------------------------------
// Examples shown with errors (each is parsed by the tests).
// --------------------------------------------------------------------------------------

pub const EX_OPEN: &str = "world open shot.blend";
pub const EX_SHOW: &str = "world show mug";
pub const EX_SET: &str = "world set gravity=1.62 mug.mass=0.3";
pub const EX_PLACE: &str = "world place mug on(table) near(lamp, 0.1, 0.5)";
pub const EX_WORLD: &str = "world place mug on(table)";
pub const EX_ASK: &str = "ask mass(mug); stable(mug)";

// --------------------------------------------------------------------------------------
// Statements
// --------------------------------------------------------------------------------------

/// Statement spans `(start offset, text)` split at `;` and newlines outside quotes.
pub fn statements(text: &str) -> Vec<(usize, String)> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut start = 0usize;
    let mut quote: Option<char> = None;
    for (i, c) in text.chars().enumerate() {
        match quote {
            Some(q) => {
                cur.push(c);
                if c == q {
                    quote = None;
                }
            }
            None if c == ';' || c == '\n' => {
                if !cur.trim().is_empty() {
                    out.push((start, std::mem::take(&mut cur)));
                }
                cur.clear();
                start = i + 1;
            }
            None => {
                if c == '"' || c == '\'' {
                    quote = Some(c);
                }
                cur.push(c);
            }
        }
    }
    if !cur.trim().is_empty() {
        out.push((start, cur));
    }
    out
}

// --------------------------------------------------------------------------------------
// Lexer
// --------------------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq)]
enum Tok {
    Ident(String),
    Str(String),
    Num(f64),
    LParen,
    RParen,
    Comma,
    Eq,
}

#[derive(Clone, Debug)]
struct Lexed {
    tok: Tok,
    at: usize,
    /// No whitespace between this token and the previous one.
    glued: bool,
}

fn ident_char(c: char) -> bool {
    c.is_alphanumeric() || matches!(c, '_' | '.' | ':' | '#' | '/' | '-' | '|' | '~' | '@')
}

fn ident_start(c: char) -> bool {
    c.is_alphabetic() || matches!(c, '_' | '#' | '/' | '~' | '@')
}

fn unit_scale(s: &str) -> Option<f64> {
    Some(match s {
        "m" | "kg" | "s" | "deg" | "°" => 1.0,
        "cm" => 0.01,
        "mm" | "g" | "ms" => 0.001,
        _ => return None,
    })
}

fn lex(src: &str, base: usize, example: &'static str) -> PResult<Vec<Lexed>> {
    let cs: Vec<char> = src.chars().collect();
    let mut out = Vec::new();
    let mut i = 0usize;
    let mut glued = false;
    let err = |at: usize, msg: String| ParseError {
        at: base + at,
        msg,
        example,
    };
    while i < cs.len() {
        let c = cs[i];
        if c.is_whitespace() {
            i += 1;
            glued = false;
            continue;
        }
        let at = i;
        let tok = match c {
            '(' => {
                i += 1;
                Tok::LParen
            }
            ')' => {
                i += 1;
                Tok::RParen
            }
            ',' => {
                i += 1;
                Tok::Comma
            }
            '=' => {
                i += 1;
                Tok::Eq
            }
            '"' | '\'' => {
                let q = c;
                i += 1;
                let s0 = i;
                while i < cs.len() && cs[i] != q {
                    i += 1;
                }
                if i >= cs.len() {
                    return Err(err(at, format!("unterminated string (missing {q})")));
                }
                let s: String = cs[s0..i].iter().collect();
                i += 1;
                Tok::Str(s)
            }
            _ => {
                let starts_num = c.is_ascii_digit()
                    || ((c == '-' || c == '+' || c == '.')
                        && cs
                            .get(i + 1)
                            .is_some_and(|n| n.is_ascii_digit() || *n == '.'));
                if starts_num {
                    let s0 = i;
                    if c == '-' || c == '+' {
                        i += 1;
                    }
                    while i < cs.len() && (cs[i].is_ascii_digit() || cs[i] == '.') {
                        i += 1;
                    }
                    if i < cs.len()
                        && (cs[i] == 'e' || cs[i] == 'E')
                        && cs.get(i + 1).is_some_and(|n| {
                            n.is_ascii_digit()
                                || ((*n == '-' || *n == '+')
                                    && cs.get(i + 2).is_some_and(char::is_ascii_digit))
                        })
                    {
                        i += 2;
                        while i < cs.len() && cs[i].is_ascii_digit() {
                            i += 1;
                        }
                    }
                    let numtxt: String = cs[s0..i].iter().collect();
                    // Unit suffix or an identifier that merely starts with digits.
                    let u0 = i;
                    while i < cs.len() && ident_char(cs[i]) {
                        i += 1;
                    }
                    let suffix: String = cs[u0..i].iter().collect();
                    let x: f64 = numtxt
                        .parse()
                        .map_err(|_| err(at, format!("'{numtxt}' is not a number")))?;
                    if suffix.is_empty() {
                        Tok::Num(x)
                    } else if let Some(k) = unit_scale(&suffix) {
                        Tok::Num(x * k)
                    } else if c.is_ascii_digit() {
                        Tok::Ident(cs[s0..i].iter().collect())
                    } else {
                        return Err(err(
                            u0,
                            format!("unknown unit '{suffix}' (use m, cm, mm, kg, g, s, ms, deg)"),
                        ));
                    }
                } else if ident_start(c) {
                    let s0 = i;
                    while i < cs.len() && ident_char(cs[i]) {
                        i += 1;
                    }
                    Tok::Ident(cs[s0..i].iter().collect())
                } else {
                    return Err(err(at, format!("unexpected character '{c}'")));
                }
            }
        };
        out.push(Lexed {
            tok,
            at: base + at,
            glued,
        });
        glued = true;
    }
    Ok(out)
}

// --------------------------------------------------------------------------------------
// Parser
// --------------------------------------------------------------------------------------

struct P {
    toks: Vec<Lexed>,
    i: usize,
    /// Offset just past the statement, for "expected … at end" errors.
    end: usize,
    example: &'static str,
}

impl P {
    fn peek(&self) -> Option<&Tok> {
        self.toks.get(self.i).map(|l| &l.tok)
    }
    fn at(&self) -> usize {
        self.toks.get(self.i).map_or(self.end, |l| l.at)
    }
    fn err(&self, msg: impl Into<String>) -> ParseError {
        ParseError {
            at: self.at(),
            msg: msg.into(),
            example: self.example,
        }
    }
    fn next(&mut self) -> Option<Tok> {
        let t = self.toks.get(self.i).map(|l| l.tok.clone());
        self.i += 1;
        t
    }
    fn eat(&mut self, t: &Tok) -> bool {
        if self.peek() == Some(t) {
            self.i += 1;
            true
        } else {
            false
        }
    }
    fn done(&self) -> bool {
        self.i >= self.toks.len()
    }
    fn glued(&self) -> bool {
        self.toks.get(self.i).is_some_and(|l| l.glued)
    }

    fn name(&mut self, what: &str) -> PResult<(String, usize)> {
        let at = self.at();
        match self.next() {
            Some(Tok::Ident(s)) | Some(Tok::Str(s)) => Ok((s, at)),
            Some(t) => {
                self.i -= 1;
                Err(self.err(format!("expected {what}, found {}", show(&t))))
            }
            None => Err(self.err(format!("expected {what}"))),
        }
    }

    fn value(&mut self) -> PResult<Val> {
        match self.next() {
            Some(Tok::Num(x)) => Ok(Val::Num(x)),
            Some(Tok::Ident(s)) => Ok(Val::Name(s)),
            Some(Tok::Str(s)) => Ok(Val::Str(s)),
            Some(Tok::LParen) => {
                let mut v = Vec::new();
                loop {
                    match self.next() {
                        Some(Tok::Num(x)) => v.push(x),
                        Some(t) => {
                            self.i -= 1;
                            return Err(self.err(format!(
                                "expected a number in the tuple, found {}",
                                show(&t)
                            )));
                        }
                        None => return Err(self.err("expected a number in the tuple")),
                    }
                    if self.eat(&Tok::Comma) {
                        continue;
                    }
                    if self.eat(&Tok::RParen) {
                        return Ok(Val::Tuple(v));
                    }
                    return Err(self.err("expected ',' or ')' in the tuple"));
                }
            }
            Some(t) => {
                self.i -= 1;
                Err(self.err(format!("expected a value, found {}", show(&t))))
            }
            None => Err(self.err("expected a value")),
        }
    }

    /// `name(args)`; a bare `name` is a call without arguments when `bare_ok`.
    /// `key=value` or `value`.
    fn arg(&mut self) -> PResult<Arg> {
        let at = self.at();
        let key = match (self.peek(), self.toks.get(self.i + 1).map(|l| &l.tok)) {
            (Some(Tok::Ident(k)), Some(Tok::Eq)) => {
                let k = k.clone();
                self.i += 2;
                Some(k)
            }
            _ => None,
        };
        let val = self.value()?;
        Ok(Arg { key, val, at })
    }

    fn call(&mut self, bare_ok: bool) -> PResult<Call> {
        let (name, at) = self.name("a call like name(…)")?;
        if !self.eat(&Tok::LParen) {
            if bare_ok {
                return Ok(Call {
                    name,
                    args: Vec::new(),
                    at,
                });
            }
            return Err(self.err(format!("expected '(' after '{name}'")));
        }
        let mut args = Vec::new();
        if self.eat(&Tok::RParen) {
            return Ok(Call { name, args, at });
        }
        loop {
            args.push(self.arg()?);
            if self.eat(&Tok::Comma) {
                continue;
            }
            if self.eat(&Tok::RParen) {
                return Ok(Call { name, args, at });
            }
            return Err(match self.peek() {
                Some(t) => {
                    let t = show(t);
                    self.err(format!("expected ',' or ')' after an argument, found {t}"))
                }
                None => self.err(format!("expected ')' to close {name}(")),
            });
        }
    }
}

fn show(t: &Tok) -> String {
    match t {
        Tok::Ident(s) => format!("'{s}'"),
        Tok::Str(s) => format!("\"{s}\""),
        Tok::Num(x) => format!("number {}", crate::ingest::num_text(*x)),
        Tok::LParen => "'('".into(),
        Tok::RParen => "')'".into(),
        Tok::Comma => "','".into(),
        Tok::Eq => "'='".into(),
    }
}

/// Parse a `world` tool text into commands.
pub fn parse_world(text: &str) -> PResult<Vec<WorldCmd>> {
    let mut out = Vec::new();
    let st = statements(text);
    if st.is_empty() {
        return Err(ParseError {
            at: 0,
            msg: "empty command; verbs: open show set place check".into(),
            example: EX_WORLD,
        });
    }
    for (base, s) in st {
        out.push(parse_world_stmt(&s, base)?);
    }
    Ok(out)
}

fn parse_world_stmt(s: &str, base: usize) -> PResult<WorldCmd> {
    let lead = s.chars().take_while(|c| c.is_whitespace()).count();
    let rest: String = s.chars().skip(lead).collect();
    let verb: String = rest.chars().take_while(|c| !c.is_whitespace()).collect();
    let vat = base + lead;
    let after = lead + verb.chars().count();
    let tail: String = s.chars().skip(after).collect();
    match verb.as_str() {
        "open" => {
            let t = tail.trim();
            let off = after + tail.chars().take_while(|c| c.is_whitespace()).count();
            let path = t
                .strip_prefix('"')
                .and_then(|x| x.strip_suffix('"'))
                .or_else(|| t.strip_prefix('\'').and_then(|x| x.strip_suffix('\'')))
                .unwrap_or(t)
                .to_string();
            if path.is_empty() {
                return Err(ParseError {
                    at: base + off,
                    msg: "open needs a path to a .blend, a .fp script or a pull directory".into(),
                    example: EX_OPEN,
                });
            }
            Ok(WorldCmd::Open {
                path,
                at: base + off,
            })
        }
        "show" => {
            let mut p = P {
                toks: lex(&tail, base + after, EX_SHOW)?,
                i: 0,
                end: base + s.chars().count(),
                example: EX_SHOW,
            };
            let at = p.at();
            let name = if p.done() {
                None
            } else {
                Some(p.name("a body or character name")?.0)
            };
            if !p.done() {
                return Err(p.err("show takes at most one name"));
            }
            Ok(WorldCmd::Show { name, at })
        }
        "check" => {
            let p = P {
                toks: lex(&tail, base + after, EX_WORLD)?,
                i: 0,
                end: base + s.chars().count(),
                example: "world check",
            };
            if !p.done() {
                return Err(p.err("check takes no arguments"));
            }
            Ok(WorldCmd::Check)
        }
        "set" => {
            let mut p = P {
                toks: lex(&tail, base + after, EX_SET)?,
                i: 0,
                end: base + s.chars().count(),
                example: EX_SET,
            };
            let mut v = Vec::new();
            while !p.done() {
                let at = p.at();
                let (mut key, _) = p.name("a setting like gravity=1.62 or mug.mass=0.3")?;
                // `"Cube 001".mass` lexes as a string followed by a glued `.mass`.
                if let Some(Tok::Ident(sfx)) = p.peek() {
                    if p.glued() && sfx.starts_with('.') {
                        key.push_str(sfx);
                        p.i += 1;
                    }
                }
                if !p.eat(&Tok::Eq) {
                    return Err(p.err(format!("expected '=' after '{key}'")));
                }
                let val = p.value()?;
                v.push(Assign { key, val, at });
                p.eat(&Tok::Comma);
            }
            if v.is_empty() {
                return Err(p.err("set needs at least one key=value"));
            }
            Ok(WorldCmd::Set(v))
        }
        "place" => {
            let mut p = P {
                toks: lex(&tail, base + after, EX_PLACE)?,
                i: 0,
                end: base + s.chars().count(),
                example: EX_PLACE,
            };
            let at = p.at();
            let (body, _) = p.name("the body to place")?;
            let mut rels = Vec::new();
            while !p.done() {
                rels.push(p.call(false)?);
                p.eat(&Tok::Comma);
            }
            if rels.is_empty() {
                return Err(p.err("place needs at least one relation, e.g. on(table)"));
            }
            Ok(WorldCmd::Place { body, rels, at })
        }
        "" => Err(ParseError {
            at: vat,
            msg: "empty statement".into(),
            example: EX_WORLD,
        }),
        other => Err(ParseError {
            at: vat,
            msg: format!("unknown verb '{other}'; verbs: open show set place check"),
            example: EX_WORLD,
        }),
    }
}

/// Parse an `ask` tool text into calls, in order.
pub fn parse_ask(text: &str) -> PResult<Vec<Call>> {
    let mut out = Vec::new();
    for (base, s) in statements(text) {
        let mut p = P {
            toks: lex(&s, base, EX_ASK)?,
            i: 0,
            end: base + s.chars().count(),
            example: EX_ASK,
        };
        // Word form: `mass mug`, `drop mug z=2` is `mass(mug)`, `drop(mug, z=2)`.
        let word_form = matches!(p.toks.first().map(|l| &l.tok), Some(Tok::Ident(_)))
            && !matches!(
                p.toks.get(1).map(|l| &l.tok),
                None | Some(Tok::LParen | Tok::Comma)
            );
        if word_form {
            let (name, at) = p.name("a query name")?;
            let mut args = Vec::new();
            while !p.done() {
                args.push(p.arg()?);
                p.eat(&Tok::Comma);
            }
            out.push(Call { name, args, at });
            continue;
        }
        while !p.done() {
            out.push(p.call(true)?);
            p.eat(&Tok::Comma);
        }
    }
    if out.is_empty() {
        return Err(ParseError {
            at: 0,
            msg: "empty question".into(),
            example: EX_ASK,
        });
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn world_statements() {
        let v = parse_world(
            "set gravity=(0,0,-3.7) Cube.001.mass=12; place mug on(table) near(lamp, 10cm, 0.5)",
        )
        .expect("parse");
        assert_eq!(v.len(), 2);
        match &v[0] {
            WorldCmd::Set(a) => {
                assert_eq!(a[0].key, "gravity");
                assert_eq!(a[0].val, Val::Tuple(vec![0.0, 0.0, -3.7]));
                assert_eq!(a[1].key, "Cube.001.mass");
            }
            other => panic!("{other:?}"),
        }
        match &v[1] {
            WorldCmd::Place { body, rels, .. } => {
                assert_eq!(body, "mug");
                assert_eq!(rels[1].args[1].val, Val::Num(0.1));
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn errors_have_columns() {
        let e = parse_world("place mug on(table near(lamp)").expect_err("must fail");
        assert_eq!(e.at, 19, "{e}");
        let e = parse_ask("mass(mug) com(").expect_err("must fail");
        assert_eq!(e.at, 14, "{e}");
        let v = parse_ask("mass mug; drop mug, z=2; stable").expect("word form");
        assert_eq!(v[0].text(), "mass(mug)");
        assert_eq!(v[1].text(), "drop(mug, z=2)");
        assert_eq!(v[2].text(), "stable()");
        let e = parse_world("plase mug on(table)").expect_err("must fail");
        assert_eq!(e.at, 0);
    }

    #[test]
    fn ask_forms() {
        let v =
            parse_ask("stable\nstable(sim, seeds=32) predict(mug, v=(1,0,0), t=2)").expect("parse");
        assert_eq!(v.len(), 3);
        assert_eq!(v[0].name, "stable");
        assert_eq!(v[1].kw("seeds").and_then(|a| a.val.as_num()), Some(32.0));
        assert_eq!(
            v[2].kw("v").map(|a| a.val.clone()),
            Some(Val::Tuple(vec![1.0, 0.0, 0.0]))
        );
    }

    #[test]
    fn names_with_punctuation() {
        let v = parse_ask("where(mixamorig:Hips) where(\"Cube 001\") mass(3d_box)").expect("parse");
        assert_eq!(v[0].args[0].val, Val::Name("mixamorig:Hips".into()));
        assert_eq!(v[1].args[0].val, Val::Str("Cube 001".into()));
        assert_eq!(v[2].args[0].val, Val::Name("3d_box".into()));
    }
}
