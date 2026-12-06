//! The statement tree and its canonical printer.
//!
//! The printer is the inverse of the parser up to spans and spacing: `parse(print(s)) == s`
//! for every statement (property test `tests/lang_grammar.rs`). Numbers keep the unit the
//! agent wrote (`75cm` stays `75cm`); the printer only normalises spacing and spelling.

use super::lex::Span;
use super::units::{self, Dim};

/// A value.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// A dimensionless number.
    Num(f64),
    /// A number with its unit as written.
    Qty {
        n: f64,
        unit: String,
    },
    /// `(a, b, c)` with an optional unit applied to every unitless item: `(0,0,-9.81)m/s2`.
    Vec {
        items: Vec<Value>,
        unit: Option<String>,
    },
    /// `normal(740mm, 15mm)`, `uniform(8h, 18h)`, `choice(oak, beech)`.
    Dist {
        kind: String,
        args: Vec<Value>,
    },
    /// `lo..hi`
    Range(Box<Value>, Box<Value>),
    Word(String),
    Str(String),
}

pub const DISTS: [&str; 4] = ["normal", "uniform", "choice", "lognormal"];

impl Value {
    /// SI value and dimension of a scalar (`None` for words, vectors, distributions).
    pub fn si(&self) -> Option<(f64, Dim)> {
        match self {
            Value::Num(x) => Some((*x, Dim::NONE)),
            Value::Qty { n, unit } => units::parse(unit).map(|u| (u.si(*n), u.dim)),
            _ => None,
        }
    }

    /// SI components and dimension of a vector (all items must agree).
    pub fn si_vec(&self) -> Option<(Vec<f64>, Dim)> {
        let Value::Vec { items, unit } = self else {
            return None;
        };
        let outer = match unit {
            Some(u) => Some(units::parse(u)?),
            None => None,
        };
        let mut dim: Option<Dim> = None;
        let mut v = Vec::new();
        for it in items {
            let (x, d) = match (it, outer) {
                (Value::Num(x), Some(u)) => (u.si(*x), u.dim),
                (Value::Qty { .. }, Some(_)) => return None,
                (i, None) => i.si()?,
                _ => return None,
            };
            // A bare 0 agrees with any dimension.
            if d != Dim::NONE || x != 0.0 {
                match dim {
                    Some(dd) if dd != d && d != Dim::NONE => return None,
                    Some(dd) if dd != d && d == Dim::NONE => return None,
                    _ => dim = Some(d),
                }
            }
            v.push(x);
        }
        Some((v, dim.unwrap_or(Dim::NONE)))
    }

    pub fn word(&self) -> Option<&str> {
        match self {
            Value::Word(w) | Value::Str(w) => Some(w),
            _ => None,
        }
    }

    pub fn print(&self) -> String {
        match self {
            Value::Num(x) => units::num(*x),
            Value::Qty { n, unit } => format!("{}{unit}", units::num(*n)),
            Value::Vec { items, unit } => format!(
                "({}){}",
                items.iter().map(Value::print).collect::<Vec<_>>().join(","),
                unit.as_deref().unwrap_or("")
            ),
            Value::Dist { kind, args } => format!(
                "{kind}({})",
                args.iter().map(Value::print).collect::<Vec<_>>().join(",")
            ),
            Value::Range(a, b) => format!("{}..{}", a.print(), b.print()),
            Value::Word(w) => w.clone(),
            Value::Str(s) => format!("\"{s}\""),
        }
    }
}

/// `key=value` or `key~distribution`.
#[derive(Clone, Debug, PartialEq)]
pub struct Assign {
    pub key: String,
    /// `~`: the value is a distribution, stored as one.
    pub dist: bool,
    /// `+=`: the value is added to the current one (`pos+=(0.2,0,0)m`).
    pub rel: bool,
    pub val: Value,
    pub span: Span,
}

impl Assign {
    pub fn print(&self) -> String {
        format!(
            "{}{}{}",
            self.key,
            if self.dist {
                "~"
            } else if self.rel {
                "+="
            } else {
                "="
            },
            self.val.print()
        )
    }
}

/// A selector condition.
#[derive(Clone, Debug, PartialEq)]
pub enum Cond {
    Cmp { key: String, op: String, val: Value },
    Flag(String),
}

impl Cond {
    pub fn print(&self) -> String {
        match self {
            Cond::Cmp { key, op, val } => format!("{key}{op}{}", val.print()),
            Cond::Flag(f) => f.clone(),
        }
    }
}

/// What a statement addresses: one path, or a selector.
#[derive(Clone, Debug, PartialEq)]
pub enum Target {
    Path { path: String, span: Span },
    Sel(Sel),
}

/// A selector (`graph_slice1.md` §5 plus lang-side keys such as `area`).
#[derive(Clone, Debug, PartialEq)]
pub struct Sel {
    /// `all`, `things`, a kind plural, a path/glob, `@qN`, or a flag.
    pub source: String,
    /// `<source> on <path>` (direct support) or, with `above`, `<source> above <path>`
    /// (resting on it at any depth).
    pub on: Option<String>,
    pub above: bool,
    /// `in <path>`
    pub scope: Option<String>,
    pub conds: Vec<Cond>,
    pub span: Span,
}

impl Sel {
    pub fn print(&self) -> String {
        let mut s = self.source.clone();
        if let Some(o) = &self.on {
            s.push_str(if self.above { " above " } else { " on " });
            s.push_str(o);
        }
        if let Some(sc) = &self.scope {
            s.push_str(" in ");
            s.push_str(sc);
        }
        if !self.conds.is_empty() {
            s.push_str(" where ");
            s.push_str(
                &self
                    .conds
                    .iter()
                    .map(Cond::print)
                    .collect::<Vec<_>>()
                    .join(" and "),
            );
        }
        s
    }
}

impl Target {
    pub fn print(&self) -> String {
        match self {
            Target::Path { path, .. } => path.clone(),
            Target::Sel(s) => s.print(),
        }
    }

    pub fn span(&self) -> Span {
        match self {
            Target::Path { span, .. } => *span,
            Target::Sel(s) => s.span,
        }
    }

    /// The single path, when the target is one.
    pub fn path(&self) -> Option<&str> {
        match self {
            Target::Path { path, .. } => Some(path),
            Target::Sel(_) => None,
        }
    }
}

/// How a pattern repeats.
#[derive(Clone, Debug, PartialEq)]
pub enum PatMode {
    Along(String),
    Around(String),
    Grid(Vec<u32>),
}

/// One statement.
#[derive(Clone, Debug, PartialEq)]
pub enum Stmt {
    /// `make <path> : <archetype> [A x B [x C]] [word ...] [key=value ...] [for each <sel>]`
    Make {
        path: String,
        path_span: Span,
        arch: String,
        size: Vec<Value>,
        words: Vec<String>,
        args: Vec<Assign>,
        each: Option<Sel>,
        /// Indented form statements (`profile`, `boss`, `hole`, ...), routed to the
        /// registry with this part as their subject.
        children: Vec<String>,
    },
    /// `set <target> key=value ...`
    Set {
        target: Target,
        assigns: Vec<Assign>,
    },
    /// `put <target> <relation> <path> [key=value ...]`
    Put {
        target: Target,
        rel: String,
        other: String,
        other_span: Span,
        args: Vec<Assign>,
    },
    /// `drop <target>`
    Drop { target: Target },
    /// `pattern <path> along|around <path> | grid A x B [x C]  key=value ...`
    Pattern {
        path: String,
        path_span: Span,
        mode: PatMode,
        args: Vec<Assign>,
    },
    /// `fasten <path> to <path> with N x <part> [on <where>] [key=value ...]`
    Fasten {
        a: String,
        b: String,
        n: u32,
        part: String,
        on: Option<String>,
        args: Vec<Assign>,
    },
    /// `rule key=value ...`: gravity, seed, fps, reach, ...
    Rule { assigns: Vec<Assign> },
    /// A head another track fills (`mate couple drive expect profile sweep boss hole round
    /// split`): routed to the registry with the rest of the text.
    Head { head: String, rest: String },
}

impl Stmt {
    pub fn head(&self) -> &str {
        match self {
            Stmt::Make { .. } => "make",
            Stmt::Set { .. } => "set",
            Stmt::Put { .. } => "put",
            Stmt::Drop { .. } => "drop",
            Stmt::Pattern { .. } => "pattern",
            Stmt::Fasten { .. } => "fasten",
            Stmt::Rule { .. } => "rule",
            Stmt::Head { head, .. } => head,
        }
    }

    /// Canonical text (one line; a `make`'s children follow on indented lines).
    pub fn print(&self) -> String {
        let args = |a: &[Assign]| -> String {
            a.iter()
                .map(|x| format!(" {}", x.print()))
                .collect::<String>()
        };
        match self {
            Stmt::Make {
                path,
                arch,
                size,
                words,
                args: a,
                each,
                children,
                ..
            } => {
                let mut s = format!("make {path} : {arch}");
                if !size.is_empty() {
                    s.push(' ');
                    s.push_str(
                        &size
                            .iter()
                            .map(Value::print)
                            .collect::<Vec<_>>()
                            .join(" x "),
                    );
                }
                for w in words {
                    s.push(' ');
                    s.push_str(w);
                }
                s.push_str(&args(a));
                if let Some(e) = each {
                    s.push_str(" for each ");
                    s.push_str(&e.print());
                }
                for c in children {
                    s.push_str("\n  ");
                    s.push_str(c);
                }
                s
            }
            Stmt::Set { target, assigns } => {
                format!("set {}{}", target.print(), args(assigns))
            }
            Stmt::Put {
                target,
                rel,
                other,
                args: a,
                ..
            } => format!("put {} {rel} {other}{}", target.print(), args(a)),
            Stmt::Drop { target } => format!("drop {}", target.print()),
            Stmt::Pattern {
                path,
                mode,
                args: a,
                ..
            } => {
                let m = match mode {
                    PatMode::Along(p) => format!("along {p}"),
                    PatMode::Around(p) => format!("around {p}"),
                    PatMode::Grid(v) => format!(
                        "grid {}",
                        v.iter()
                            .map(|x| x.to_string())
                            .collect::<Vec<_>>()
                            .join(" x ")
                    ),
                };
                format!("pattern {path} {m}{}", args(a))
            }
            Stmt::Fasten {
                a,
                b,
                n,
                part,
                on,
                args: x,
            } => {
                let mut s = format!("fasten {a} to {b} with {n} x {part}");
                if let Some(o) = on {
                    s.push_str(" on ");
                    s.push_str(o);
                }
                s.push_str(&args(x));
                s
            }
            Stmt::Rule { assigns } => format!("rule{}", args(assigns)),
            Stmt::Head { head, rest } => {
                if rest.is_empty() {
                    head.clone()
                } else {
                    format!("{head} {rest}")
                }
            }
        }
    }
}

/// A statement with where it came from.
#[derive(Clone, Debug, PartialEq)]
pub struct Statement {
    pub stmt: Stmt,
    /// 1-based line of the statement in the patch.
    pub line: u32,
    /// The text the agent wrote.
    pub src: String,
}

/// A whole patch.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct Patch {
    /// `@r41`: refuse when a touched node changed after r41.
    pub guard: Option<u64>,
    /// `world? …`: compute the consequence diff, apply nothing.
    pub dry: bool,
    /// `budget=N` on the patch.
    pub budget: Option<usize>,
    pub stmts: Vec<Statement>,
}

impl Patch {
    pub fn print(&self) -> String {
        let mut s = String::new();
        if let Some(g) = self.guard {
            s.push_str(&format!("@r{g} "));
        }
        s.push_str(
            &self
                .stmts
                .iter()
                .map(|x| x.stmt.print())
                .collect::<Vec<_>>()
                .join("\n"),
        );
        s
    }
}

impl Stmt {
    /// The statement with every span zeroed (structural comparison).
    pub fn without_spans(&self) -> Stmt {
        let z = Span::default();
        let fa = |a: &[Assign]| -> Vec<Assign> {
            a.iter()
                .map(|x| Assign {
                    span: z,
                    ..x.clone()
                })
                .collect()
        };
        let ft = |t: &Target| -> Target {
            match t {
                Target::Path { path, .. } => Target::Path {
                    path: path.clone(),
                    span: z,
                },
                Target::Sel(s) => Target::Sel(Sel {
                    span: z,
                    ..s.clone()
                }),
            }
        };
        match self {
            Stmt::Make {
                path,
                arch,
                size,
                words,
                args,
                each,
                children,
                ..
            } => Stmt::Make {
                path: path.clone(),
                path_span: z,
                arch: arch.clone(),
                size: size.clone(),
                words: words.clone(),
                args: fa(args),
                each: each.as_ref().map(|s| Sel {
                    span: z,
                    ..s.clone()
                }),
                children: children.clone(),
            },
            Stmt::Set { target, assigns } => Stmt::Set {
                target: ft(target),
                assigns: fa(assigns),
            },
            Stmt::Put {
                target,
                rel,
                other,
                args,
                ..
            } => Stmt::Put {
                target: ft(target),
                rel: rel.clone(),
                other: other.clone(),
                other_span: z,
                args: fa(args),
            },
            Stmt::Drop { target } => Stmt::Drop { target: ft(target) },
            Stmt::Pattern {
                path, mode, args, ..
            } => Stmt::Pattern {
                path: path.clone(),
                path_span: z,
                mode: mode.clone(),
                args: fa(args),
            },
            Stmt::Fasten {
                a,
                b,
                n,
                part,
                on,
                args,
            } => Stmt::Fasten {
                a: a.clone(),
                b: b.clone(),
                n: *n,
                part: part.clone(),
                on: on.clone(),
                args: fa(args),
            },
            Stmt::Rule { assigns } => Stmt::Rule {
                assigns: fa(assigns),
            },
            Stmt::Head { head, rest } => Stmt::Head {
                head: head.clone(),
                rest: rest.clone(),
            },
        }
    }
}
