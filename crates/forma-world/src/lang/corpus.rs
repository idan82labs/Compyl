//! The malformed-statement corpus of `docs/world/lang.md` §3: valid statements written
//! against a generated world, mutated by one class of mistake each. For every mutant the
//! session's error is read, the `try:` statement is applied verbatim to a fresh copy of the
//! world, and the result is compared with what the original statement did (content hash).
//!
//! Classes: `unit` (dropped unit), `keyword` (misspelt or synonym verb), `path` (misspelt
//! name), `order` (target after values, relation first, verb second), `value` (missing
//! value), `selector` (`wher`, `==`, `&&`, misspelt key or flag), `separator` (`,`/`and`/
//! `&&` between statements, `.` for `/`, commas between assignments).

use super::session::LangSession;
use crate::graph::derive::is_thing;
use crate::graph::project::short;
use crate::graph::store::{stem, Graph, NodeId};
use crate::graph::tokens::estimate;
use crate::rng::Rng;

pub const CLASSES: [&str; 7] = [
    "unit",
    "keyword",
    "path",
    "order",
    "value",
    "selector",
    "separator",
];

/// One case.
#[derive(Clone, Debug, PartialEq)]
pub struct Case {
    pub class: &'static str,
    pub base: String,
    pub mutant: String,
}

/// What happened to one case.
#[derive(Clone, Debug)]
pub struct Outcome {
    pub case: Case,
    /// The first line of the reply to the mutant.
    pub error: String,
    pub error_tokens: usize,
    pub fix: Option<String>,
    /// `fixed` (the fix parses and does what the base did), `accepted` (the mutant itself
    /// did what the base did), `asked` (a value was left out: refused, nothing applied, a
    /// ready statement with the likely value suggested that applies when sent), `no_fix`,
    /// `fix_fails`, `fix_differs`, `accepted_differs`, `suggest_fails`.
    pub result: &'static str,
}

impl Outcome {
    pub fn ok(&self) -> bool {
        matches!(self.result, "fixed" | "accepted" | "asked")
    }
}

/// The suggested statement of an error line (`; suggest: …`).
pub fn suggestion_of(line: &str) -> Option<String> {
    let i = line.find("; suggest: ")?;
    let f = line[i + 11..].trim();
    (!f.is_empty() && !f.ends_with('…')).then(|| f.to_string())
}

fn pick<T: Clone>(r: &mut Rng, v: &[T]) -> T {
    v[(r.next_u64() % v.len() as u64) as usize].clone()
}

struct Pools {
    small: Vec<NodeId>,
    tables: Vec<NodeId>,
    rooms: Vec<NodeId>,
    sized: Vec<NodeId>,
}

fn pools(g: &Graph) -> Pools {
    let mut p = Pools {
        small: Vec::new(),
        tables: Vec::new(),
        rooms: Vec::new(),
        sized: Vec::new(),
    };
    for (i, n) in g.nodes.iter().enumerate() {
        let id = NodeId(i as u32);
        if !n.alive || n.library || g.ancestors(id).iter().any(|a| g.node(*a).library) {
            continue;
        }
        if is_thing(g, id) {
            match stem(&n.name) {
                "vase" | "jar" | "lamp_l" | "lamp_r" | "book" | "lamp" => p.small.push(id),
                "table" | "counter" | "side_table" => p.tables.push(id),
                _ => {}
            }
            if matches!(
                stem(&n.name),
                "table" | "chair" | "sofa" | "bed" | "stool" | "fridge" | "wardrobe"
            ) {
                p.sized.push(id);
            }
        } else if n.kind.is_container()
            && matches!(n.name.as_str(), "living" | "kitchen" | "bedroom")
        {
            p.rooms.push(id);
        }
    }
    p
}

/// Swaps two adjacent letters, drops one, or doubles one (never yields the same word).
fn typo(r: &mut Rng, w: &str) -> String {
    let c: Vec<char> = w.chars().collect();
    if c.len() < 3 {
        return format!("{w}{}", c[c.len() - 1]);
    }
    for _ in 0..8 {
        let k = 1 + (r.next_u64() % (c.len() as u64 - 1)) as usize;
        let mut d = c.clone();
        match r.next_u64() % 3 {
            0 if d[k - 1] != d[k] => d.swap(k - 1, k),
            1 => {
                d.remove(k);
            }
            _ => d.insert(k, d[k]),
        }
        let s: String = d.into_iter().collect();
        if s != w && !s.ends_with('_') {
            return s;
        }
    }
    format!("{w}x")
}

/// Valid base statements (each verified to apply by the caller).
fn bases(g: &Graph, r: &mut Rng, n: usize) -> Vec<(&'static str, String)> {
    let p = pools(g);
    let mut out = Vec::new();
    let mats = ["oak", "steel", "pine", "glass", "ceramic", "walnut"];
    for k in 0..n {
        let sized = pick(r, &p.sized);
        let small = pick(r, &p.small);
        let table = pick(r, &p.tables);
        let room = pick(r, &p.rooms);
        let sp = short(g, sized);
        let st = match k % 11 {
            10 => {
                let b = g.node(sized).params.pose.translation;
                (
                    "pos",
                    format!(
                        "set {sp} pos=({},{},{})m",
                        (b.x * 10.0).round() / 10.0 + 0.2,
                        (b.y * 10.0).round() / 10.0,
                        0
                    ),
                )
            }
            0 => (
                "height",
                format!("set {sp} height={}cm", 40 + r.next_u64() % 120),
            ),
            1 => ("material", format!("set {sp} material={}", pick(r, &mats))),
            2 => ("mass", format!("set {sp} mass={}kg", 2 + r.next_u64() % 60)),
            3 => (
                "put",
                format!("put {} on {}", short(g, small), short(g, table)),
            ),
            4 => ("drop", format!("drop {sp}")),
            5 => (
                "make",
                format!(
                    "make {}/{} : {}",
                    short(g, room),
                    pick(r, &["extra_lamp", "spare_cup", "box_crate"]),
                    pick(r, &["lamp", "cup", "crate", "vase"])
                ),
            ),
            6 => (
                "glob",
                format!("set {}/chair_* material={}", short(g, room), pick(r, &mats)),
            ),
            7 => (
                "selector",
                if r.next_u64().is_multiple_of(2) {
                    format!(
                        "set chairs in {} where material=wood material={}",
                        short(g, room),
                        pick(r, &mats)
                    )
                } else {
                    format!(
                        "set chairs in {} where material=wood and dynamic material={}",
                        short(g, room),
                        pick(r, &mats)
                    )
                },
            ),
            8 => (
                "width",
                format!(
                    "set {sp} width={}mm height={}cm",
                    400 + r.next_u64() % 900,
                    40 + r.next_u64() % 100
                ),
            ),
            _ => (
                "two",
                format!(
                    "set {sp} height={}cm; put {} on {}",
                    50 + r.next_u64() % 60,
                    short(g, small),
                    short(g, table)
                ),
            ),
        };
        out.push(st);
    }
    out
}

/// The mutant of `base` for `class`, or `None` when the class does not apply to it.
fn mutate(r: &mut Rng, kind: &str, base: &str, class: &str) -> Option<String> {
    let w: Vec<&str> = base.split(' ').collect();
    match class {
        "unit" => {
            // Drop the unit of one dimensional number.
            let ix: Vec<usize> = w
                .iter()
                .enumerate()
                .filter(|(_, t)| {
                    t.split_once('=').is_some_and(|(_, v)| {
                        v.starts_with(|c: char| c.is_ascii_digit())
                            && v.trim_end_matches(';')
                                .ends_with(|c: char| c.is_ascii_alphabetic())
                    })
                })
                .map(|x| x.0)
                .collect();
            if kind == "pos" {
                return Some(base.trim_end_matches('m').to_string());
            }
            if ix.is_empty() {
                return None;
            }
            let k = pick(r, &ix);
            let (key, v) = w[k].split_once('=')?;
            let semi = v.ends_with(';');
            let num: String = v
                .chars()
                .take_while(|c| c.is_ascii_digit() || *c == '.')
                .collect();
            let mut out: Vec<String> = w.iter().map(|s| (*s).to_string()).collect();
            out[k] = format!("{key}={num}{}", if semi { ";" } else { "" });
            Some(out.join(" "))
        }
        "keyword" => {
            let h = w[0];
            let syn = match h {
                "put" => vec!["place", "position"],
                "drop" => vec!["delete", "remove"],
                "make" => vec!["create", "add"],
                "set" => vec!["change", "update"],
                _ => vec![],
            };
            let new = match r.next_u64() % 5 {
                0 | 1 if !syn.is_empty() => pick(r, &syn).to_string(),
                2 => h.to_ascii_uppercase(),
                _ => typo(r, h),
            };
            Some(format!("{new}{}", &base[h.len()..]))
        }
        "path" => {
            // Misspell the last segment of the first path.
            let k = w.iter().position(|t| {
                t.contains('/')
                    || (kind != "selector"
                        && w.first() != Some(t)
                        && !t.contains('=')
                        && *t != ":"
                        && *t != "on")
            })?;
            let t = w[k];
            let (dir, name) = match t.rfind('/') {
                Some(i) => (&t[..=i], &t[i + 1..]),
                None => ("", t),
            };
            if name.contains('*') || name.is_empty() {
                return None;
            }
            if kind == "make" && k == 1 {
                // The new name may be anything; misspell its room instead.
                let segs: Vec<&str> = t.split('/').collect();
                if segs.len() < 2 {
                    return None;
                }
                let room = segs[segs.len() - 2];
                let new = t.replacen(&format!("{room}/"), &format!("{}/", typo(r, room)), 1);
                let mut out: Vec<String> = w.iter().map(|s| (*s).to_string()).collect();
                out[k] = new;
                return Some(out.join(" "));
            }
            let mut out: Vec<String> = w.iter().map(|s| (*s).to_string()).collect();
            let segs: Vec<&str> = t.split('/').collect();
            if segs.len() >= 3 && r.next_u64().is_multiple_of(2) {
                // A middle segment (the room) instead of the name.
                let j = segs.len() - 2;
                let mut v: Vec<String> = segs.iter().map(|x| (*x).to_string()).collect();
                v[j] = typo(r, segs[j]);
                out[k] = v.join("/");
            } else {
                out[k] = format!("{dir}{}", typo(r, name));
            }
            Some(out.join(" "))
        }
        "order" => match kind {
            "height" | "material" | "mass" | "width" => {
                // set <values> <target>
                let target = w[1];
                Some(format!("set {} {target}", w[2..].join(" ")))
            }
            "put" => Some(format!("put on {} {}", w[3], w[1])),
            "drop" | "make" | "glob" => Some(
                format!("{} {} {}", w[1], w[0], w[2..].join(" "))
                    .trim_end()
                    .to_string(),
            ),
            _ => None,
        },
        "value" => {
            let k = w.iter().position(|t| t.contains('='))?;
            let (key, v) = w[k].split_once('=')?;
            let semi = if v.ends_with(';') { ";" } else { "" };
            let mut out: Vec<String> = w.iter().map(|s| (*s).to_string()).collect();
            out[k] = format!("{key}={semi}");
            Some(out.join(" "))
        }
        "selector" => {
            if kind != "selector" {
                return None;
            }
            Some(match r.next_u64() % 5 {
                0 => base.replacen(" where ", " wher ", 1),
                1 => base.replacen("material=wood", "material==wood", 1),
                2 => base.replacen("material=wood", "materail=wood", 1),
                3 if base.contains(" and dynamic") => match r.next_u64() % 2 {
                    0 => base.replacen(" and dynamic", " && dynamic", 1),
                    _ => base.replacen(" and dynamic", &format!(" and {}", typo(r, "dynamic")), 1),
                },
                3 => base.replacen("material=wood", "materal=wood", 1),
                _ => base.replacen(" where ", " whre ", 1),
            })
        }
        "separator" => match kind {
            "two" => Some(match r.next_u64() % 3 {
                0 => base.replacen("; ", ", ", 1),
                1 => base.replacen("; ", " and ", 1),
                _ => base.replacen("; ", " && ", 1),
            }),
            "width" => Some(base.replacen(" height=", ", height=", 1)),
            "height" | "material" | "mass" | "drop" => {
                // Dots for slashes in the path.
                let t = w[1];
                t.contains('/')
                    .then(|| base.replacen(t, &t.replace('/', "."), 1))
            }
            _ => None,
        },
        _ => None,
    }
}

/// Builds the corpus: `per_class` cases per class over `world`'s things.
pub fn cases(make: &dyn Fn() -> LangSession, seed: u64, per_class: usize) -> Vec<Case> {
    let mut r = Rng::stream(seed, 0xc0_4b05);
    let s = make();
    let mut out = Vec::new();
    for class in CLASSES {
        let mut n = 0;
        let mut tries = 0;
        while n < per_class && tries < per_class * 40 {
            tries += 1;
            let (kind, base) = bases(&s.gs.g, &mut r, 11)[(r.next_u64() % 11) as usize].clone();
            // The base must apply.
            let mut w = make();
            if !w.call("world", &base).ok {
                continue;
            }
            let Some(m) = mutate(&mut r, kind, &base, class) else {
                continue;
            };
            if m == base || out.iter().any(|c: &Case| c.mutant == m) {
                continue;
            }
            out.push(Case {
                class,
                base,
                mutant: m,
            });
            n += 1;
        }
    }
    out
}

/// The `try:` statement of an error line.
pub fn fix_of(line: &str) -> Option<String> {
    let i = line.find("; try: ")?;
    let rest = &line[i + 7..];
    let end = rest.find(" (near: ").unwrap_or(rest.len());
    let f = rest[..end].trim();
    (!f.is_empty() && !f.ends_with('…')).then(|| f.to_string())
}

/// Runs every case against fresh worlds.
pub fn run(make: &dyn Fn() -> LangSession, cases: &[Case]) -> Vec<Outcome> {
    let mut out = Vec::new();
    for c in cases {
        let mut w0 = make();
        let r0 = w0.call("world", &c.base);
        debug_assert!(r0.ok);
        let want = w0.gs.g.content_hash();
        let mut w1 = make();
        let r1 = w1.call("world", &c.mutant);
        let first = r1.text.lines().next().unwrap_or("").to_string();
        let err_line = r1
            .text
            .lines()
            .find(|l| l.starts_with("ERR "))
            .unwrap_or(&first)
            .to_string();
        let tokens = estimate(&err_line);
        if r1.ok {
            let same = w1.gs.g.content_hash() == want;
            out.push(Outcome {
                case: c.clone(),
                error: first,
                error_tokens: 0,
                fix: None,
                result: if same { "accepted" } else { "accepted_differs" },
            });
            continue;
        }
        let fix = fix_of(&err_line);
        let result = match &fix {
            // A left-out value is never guessed into a `try:`; the agent is asked, with the
            // likely value as a ready statement. It must apply when sent.
            None if c.class == "value" => match suggestion_of(&err_line) {
                Some(sg) => {
                    let mut w2 = make();
                    // Ready to send: it applies (or is a no-op, e.g. the thing's own
                    // position), never an error about its own text.
                    let r = w2.call("world", &resend(&c.mutant, &sg));
                    if r.ok || r.text.starts_with("ERR NOTHING") {
                        "asked"
                    } else {
                        "suggest_fails"
                    }
                }
                None => "no_fix",
            },
            None => "no_fix",
            Some(f) => {
                // In a patch of several statements the agent resends the patch with the
                // corrected statement in place of the one it corrects (the most similar).
                let patch = resend(&c.mutant, f);
                let mut w2 = make();
                let r2 = w2.call("world", &patch);
                if !r2.ok {
                    "fix_fails"
                } else if w2.gs.g.content_hash() == want {
                    "fixed"
                } else {
                    "fix_differs"
                }
            }
        };
        out.push(Outcome {
            case: c.clone(),
            error: err_line,
            error_tokens: tokens,
            fix,
            result,
        });
    }
    out
}

/// The patch `mutant` with the statement most similar to `fix` replaced by it.
pub fn resend(mutant: &str, fix: &str) -> String {
    let raws = super::lex::split(mutant);
    let fixes = super::lex::split(fix);
    if raws.len() <= 1 || fixes.len() > 1 {
        return fix.to_string();
    }
    let k = raws
        .iter()
        .enumerate()
        .min_by_key(|(_, r)| super::errors::osa(&r.text, fix))
        .map_or(0, |x| x.0);
    raws.iter()
        .enumerate()
        .map(|(i, r)| {
            if i == k {
                fix.to_string()
            } else {
                r.text.clone()
            }
        })
        .collect::<Vec<_>>()
        .join("; ")
}
