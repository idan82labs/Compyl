//! Requirements from prose: a deterministic, conservative helper that turns the common
//! measurable phrases of a brief into candidate `expect` lines for the agent to confirm in
//! one statement. No model call: phrase patterns over the world's own names. A clause it
//! cannot turn into a claim is returned as such; a pattern that names nothing in the world
//! is not guessed.
//!
//! | phrase (examples) | candidate |
//! |---|---|
//! | every doorway stays clear / exits unblocked | `//door* doorway clear` |
//! | nothing floats, tips over or falls | `things where dynamic stable` |
//! | no two objects pass through each other / nothing overlaps | `things clear within 5mm` |
//! | every lamp stays within reach | `things where stem=lamp top <= <world reach>` |
//! | things of one kind in a room share a material | `every groups uniform material` |
//! | each kitchen keeps three stools | `every //kitchen has 3 stools` |
//! | books stay on the living-room wall shelf | `//living/book_* on //wall_shelf` |
//! | the sofa fits through the door | `sofa fits through door` |
//! | the crate weighs at most 20 kg | `crate mass <= 20kg` |
//! | the cabinet is no taller than 2.1 m | `cabinet height <= 2.1m` |
//! | the chair stays at least 10 cm from the table | `gap chair to table >= 0.1m` |
//! | camera hero shows the engine at least 30% | `hero sees engine >= 30%` |
//! | the rack is symmetric | `rack symmetric` |

use std::collections::BTreeSet;

use super::session::Candidate;
use crate::graph::store::{stem, Graph};
use crate::query::fmt::{len_stmt, num_unit, trim};
use crate::query::Cx;

const NUMS: [(&str, usize); 13] = [
    ("one", 1),
    ("two", 2),
    ("three", 3),
    ("four", 4),
    ("five", 5),
    ("six", 6),
    ("seven", 7),
    ("eight", 8),
    ("nine", 9),
    ("ten", 10),
    ("eleven", 11),
    ("twelve", 12),
    ("a", 1),
];

fn number(w: &str) -> Option<usize> {
    w.parse()
        .ok()
        .or_else(|| NUMS.iter().find(|x| x.0 == w).map(|x| x.1))
}

/// Stems and names of the world (for matching words).
struct Names {
    stems: BTreeSet<String>,
    names: BTreeSet<String>,
}

fn names(g: &Graph) -> Names {
    let mut stems = BTreeSet::new();
    let mut names = BTreeSet::new();
    for n in g
        .nodes
        .iter()
        .filter(|n| n.alive && !n.library && n.parent.is_some())
    {
        stems.insert(stem(&n.name).to_ascii_lowercase());
        names.insert(n.name.to_ascii_lowercase());
    }
    Names { stems, names }
}

fn sing(w: &str) -> String {
    super::claim::singular(w)
}

/// A kind word the world knows (`lamps` → `lamp`).
fn kind(ns: &Names, w: &str) -> Option<String> {
    let w = w.trim_matches(|c: char| !c.is_alphanumeric() && c != '_');
    [sing(w), w.to_string()]
        .into_iter()
        .find(|c| ns.stems.contains(c))
}

/// A selector condition for a kind word: `stem=book`, or `name=lamp*` when the word only
/// starts names (`lamp_l`, `lamp_r`).
fn kind_cond(ns: &Names, w: &str) -> Option<String> {
    if let Some(k) = kind(ns, w) {
        return Some(format!("stem={k}"));
    }
    let w = sing(w.trim_matches(|c: char| !c.is_alphanumeric() && c != '_'));
    (w.len() >= 3 && ns.stems.iter().any(|s| s.starts_with(&format!("{w}_"))))
        .then(|| format!("name={w}*"))
}

/// The longest run of words ending at `end` (exclusive) that names a node (`wall shelf` →
/// `wall_shelf`); returns the name and the index where it starts.
fn name_before(ns: &Names, w: &[String], end: usize) -> Option<(String, usize)> {
    for start in 0..end {
        let cand = w[start..end].join("_");
        if ns.names.contains(&cand) {
            return Some((cand, start));
        }
    }
    None
}

fn name_after(ns: &Names, w: &[String], start: usize) -> Option<(String, usize)> {
    for end in (start + 1..=w.len()).rev() {
        let cand = w[start..end].join("_");
        if ns.names.contains(&cand) {
            return Some((cand, end));
        }
    }
    None
}

fn has(t: &str, any: &[&str]) -> bool {
    any.iter().any(|p| t.contains(p))
}

fn neg(t: &str) -> bool {
    has(t, &["nothing", "no ", "never", "not ", "none"])
}

/// Candidates for one clause, or `None` when it is not a claim this helper knows.
fn clause(cx: &Cx, ns: &Names, t: &str) -> Option<Vec<Candidate>> {
    let words: Vec<String> = t
        .split(|c: char| c.is_whitespace() || c == ',')
        .filter(|x| !x.is_empty())
        .map(|x| {
            x.trim_matches(|c: char| c == '"' || c == '\'' || c == '(' || c == ')')
                .to_string()
        })
        .filter(|x| !matches!(x.as_str(), "the" | "its" | "their"))
        .collect();
    let c = |claim: String, why: &str| Candidate {
        claim,
        why: why.to_string(),
        score: 1.0,
        kind: "goal".into(),
        conf: 1.0,
    };
    // Doorways.
    if has(t, &["door", "exit"]) && has(t, &["clear", "free", "unblocked", "not blocked", "open"]) {
        if !ns.stems.iter().any(|s| s.starts_with("door")) {
            return None;
        }
        return Some(vec![c("//door* doorway clear".into(), "door clear zones")]);
    }
    // Stability.
    if neg(t)
        && has(
            t,
            &[
                "float",
                "tip",
                "topple",
                "fall",
                "hang",
                "unstable",
                "unsupported",
            ],
        )
    {
        return Some(vec![c(
            "things where dynamic stable".into(),
            "every loose thing within its support",
        )]);
    }
    // Interpenetration.
    if (neg(t) || has(t, &["never"]))
        && has(
            t,
            &[
                "pass through",
                "overlap",
                "intersect",
                "interpenetrat",
                "collide",
            ],
        )
    {
        return Some(vec![c(
            "things clear within 5mm".into(),
            "no overlap deeper than 5 mm",
        )]);
    }
    // Reach.
    if has(
        t,
        &["within reach", "reachable", "can be reached", "in reach"],
    ) {
        // The subject is the kind before `within`/`reach` (not the floor after it).
        let end = words
            .iter()
            .position(|w| matches!(w.as_str(), "within" | "reachable" | "can" | "in"))
            .unwrap_or(words.len());
        let k = words[..end].iter().find_map(|w| kind_cond(ns, w))?;
        return Some(vec![c(
            format!("things where {k} top <= {}", len_stmt(cx.d.rules.reach)),
            "top within reach above its floor",
        )]);
    }
    // One material per kind.
    if has(
        t,
        &[
            "share a material",
            "same material",
            "one material",
            "matching material",
            "share material",
        ],
    ) {
        return Some(vec![c(
            "every groups uniform material".into(),
            "one material per kind in each group",
        )]);
    }
    // Counts: (each|every) <container> (keeps|has|holds|contains) N <kind>.
    if let Some(i) = words.iter().position(|w| {
        matches!(
            w.as_str(),
            "keeps" | "keep" | "has" | "have" | "holds" | "contains" | "with"
        )
    }) {
        if let (Some(n), Some(k)) = (
            words.get(i + 1).and_then(|w| number(w)),
            words.get(i + 2).and_then(|w| kind(ns, w)),
        ) {
            let every = words
                .iter()
                .any(|w| matches!(w.as_str(), "each" | "every" | "all"));
            if let Some((cont, _)) = name_before(ns, &words, i) {
                let pl = super::claim::plural(&k, n);
                let claim = if every {
                    format!("every //{cont} has {n} {pl}")
                } else {
                    format!("{cont} has {n} {pl}")
                };
                return Some(vec![c(claim, "count against the brief")]);
            }
        }
    }
    // Support: <kind>s (stay|rest|sit|remain|lie) on [qualifier] <target>.
    if let Some(i) = words.iter().position(|w| w == "on") {
        let verb = words[..i].iter().any(|w| {
            matches!(
                w.as_str(),
                "stay"
                    | "stays"
                    | "rest"
                    | "rests"
                    | "sit"
                    | "sits"
                    | "remain"
                    | "remains"
                    | "lie"
                    | "lies"
                    | "stand"
                    | "stands"
            )
        });
        let k = words[..i].iter().find_map(|w| kind(ns, w));
        if verb {
            if let (Some(k), Some((target, end))) = (k, name_after_suffix(ns, &words, i + 1)) {
                let _ = end;
                // A qualifier naming a container restricts the subject (`living-room` → living).
                let qual = words[i + 1..]
                    .iter()
                    .map(|w| {
                        w.trim_end_matches("-room")
                            .trim_end_matches("room")
                            .trim_end_matches('-')
                            .to_string()
                    })
                    .find(|w| {
                        !w.is_empty() && ns.names.contains(w) && !target.starts_with(w.as_str())
                    });
                let subj = match qual {
                    Some(q) => format!("//{q}/{k}_*"),
                    None => format!("//{k}_*"),
                };
                return Some(vec![c(
                    format!("{subj} on //{target}"),
                    "support from the brief",
                )]);
            }
        }
    }
    // Fits through.
    if let Some(i) = words.iter().position(|w| w == "through") {
        if words[..i]
            .iter()
            .any(|w| w.starts_with("fit") || w == "pass" || w == "passes")
        {
            let a = name_before(ns, &words, i.saturating_sub(1))
                .or_else(|| (0..i).rev().find_map(|j| name_before(ns, &words, j)));
            let b = name_after(ns, &words, i + 1);
            if let (Some((a, _)), Some((b, _))) = (a, b) {
                return Some(vec![c(
                    format!("{a} fits through {b}"),
                    "passes the opening",
                )]);
            }
        }
    }
    // Mass.
    if let Some(i) = words
        .iter()
        .position(|w| w.starts_with("weigh") || w == "mass")
    {
        if let Some((a, _)) = (1..=i).rev().find_map(|j| name_before(ns, &words, j)) {
            let op = if has(t, &["at least", "no less", "more than", "over"]) {
                ">="
            } else {
                "<="
            };
            if let Some(v) = words[i..]
                .iter()
                .find_map(|w| w.ends_with("kg").then(|| num_unit(w)).flatten())
                .or_else(|| {
                    words[i..]
                        .windows(2)
                        .find_map(|p| (p[1] == "kg").then(|| p[0].parse::<f64>().ok()).flatten())
                })
            {
                return Some(vec![c(
                    format!("{a} mass {op} {}kg", trim(v, 4)),
                    "mass from the brief",
                )]);
            }
        }
    }
    // Height.
    if has(t, &["taller than", "higher than", " tall", " high"]) {
        if let Some((a, _)) = (1..words.len())
            .rev()
            .find_map(|j| name_before(ns, &words, j))
        {
            if let Some(v) = length_in(&words) {
                let op = if has(t, &["at least", "no shorter", "taller than"]) && !neg(t) {
                    ">="
                } else {
                    "<="
                };
                return Some(vec![c(
                    format!("{a} height {op} {}", len_stmt(v)),
                    "height from the brief",
                )]);
            }
        }
    }
    // Gap: A ... at least <len> from B.
    if has(
        t,
        &["at least", "no closer than", "apart", "away from", "from"],
    ) {
        if let (Some(v), Some(fi)) = (length_in(&words), words.iter().position(|w| w == "from")) {
            let a = (1..fi).rev().find_map(|j| name_before(ns, &words, j));
            let b = name_after(ns, &words, fi + 1);
            if let (Some((a, _)), Some((b, _))) = (a, b) {
                return Some(vec![c(
                    format!("gap {a} to {b} >= {}", len_stmt(v)),
                    "distance from the brief",
                )]);
            }
        }
    }
    // Camera framing.
    if let Some(i) = words
        .iter()
        .position(|w| matches!(w.as_str(), "sees" | "shows" | "frames"))
    {
        let cam = name_before(ns, &words, i);
        let x = name_after(ns, &words, i + 1);
        let p = words
            .iter()
            .find_map(|w| w.ends_with('%').then(|| num_unit(w)).flatten());
        if let (Some((cam, _)), Some((x, _)), Some(p)) = (cam, x, p) {
            return Some(vec![c(
                format!("{cam} sees {x} >= {}%", trim(p * 100.0, 2)),
                "framing from the brief",
            )]);
        }
    }
    // Symmetry.
    if has(t, &["symmetric", "symmetrical", "mirror"]) {
        if let Some((a, _)) = (1..=words.len())
            .rev()
            .find_map(|j| name_before(ns, &words, j))
        {
            return Some(vec![c(format!("{a} symmetric"), "symmetry from the brief")]);
        }
    }
    None
}

/// A target name after `start`, allowing qualifiers in front (`living-room wall shelf`).
fn name_after_suffix(ns: &Names, w: &[String], start: usize) -> Option<(String, usize)> {
    for s in start..w.len() {
        if let Some(x) = name_after(ns, w, s) {
            return Some(x);
        }
    }
    None
}

fn length_in(w: &[String]) -> Option<f64> {
    for (k, x) in w.iter().enumerate() {
        let joined = match w.get(k + 1).map(String::as_str) {
            Some(u @ ("m" | "cm" | "mm")) => format!("{x}{u}"),
            _ => x.clone(),
        };
        if joined.ends_with('m') && joined.chars().next().is_some_and(|c| c.is_ascii_digit()) {
            if let Some(v) = num_unit(&joined) {
                return Some(v);
            }
        }
    }
    None
}

/// Candidates from a brief, and the clauses that are not claims.
pub fn from_prose(cx: &mut Cx, text: &str) -> (Vec<Candidate>, Vec<String>) {
    let ns = names(cx.g);
    let mut out: Vec<Candidate> = Vec::new();
    let mut missed = Vec::new();
    let lower = text.to_ascii_lowercase();
    // Clauses end at `;`, a line break, or a full stop that is not a decimal point.
    let mut clauses: Vec<String> = Vec::new();
    let mut cur = String::new();
    let ch: Vec<char> = lower.chars().collect();
    for (i, &c) in ch.iter().enumerate() {
        let stop =
            c == ';' || c == '\n' || (c == '.' && ch.get(i + 1).is_none_or(|n| n.is_whitespace()));
        if stop {
            clauses.push(std::mem::take(&mut cur));
        } else {
            cur.push(c);
        }
    }
    clauses.push(cur);
    for cl in clauses.iter().map(|x| x.trim()).filter(|x| !x.is_empty()) {
        match clause(cx, &ns, cl) {
            Some(v) => {
                for c in v {
                    // Only claims that parse and name existing things are offered.
                    let ok = super::claim::parse(&c.claim).is_ok();
                    if ok && !out.iter().any(|o| o.claim == c.claim) {
                        out.push(c);
                    }
                }
            }
            None => missed.push(cl.to_string()),
        }
    }
    (out, missed)
}
