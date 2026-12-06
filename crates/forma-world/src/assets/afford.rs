//! Functional search: plain-language needs ("something a child can sit on", "holds 2
//! litres", "fits under a 0.7 m desk") turned into tests on **measured** affordances of the
//! catalogue entries (support surfaces with their height, size and headroom, container
//! capacity, grasp, mass, size, rest stability). Words that are not part of a need stay as
//! search text.
//!
//! Thresholds and their basis:
//! - **sit, child**: a surface 0.20–0.40 m high, short side ≥ 0.22 m — seat heights of
//!   EN 1729-1 size marks 1–3 (0.26–0.35 m), widened by 6 cm each way; seat depth ≥ 0.22 m;
//!   on a piece ≤ 0.9 m tall and ≤ 0.7 m long (child-sized furniture).
//! - **sit, adult**: 0.38–0.55 m (EN 1729-1 sizes 4–7, 0.38–0.51 m; Neufert 0.42–0.46 m),
//!   short side ≥ 0.30 m.
//! - Seats and beds must rest as authored and have ≥ 0.5 m free height above the patch
//!   inside the asset (a shelf under a table top is not a seat).
//! - **lie**: a surface ≥ 1.70 × 0.60 m at 0.15–0.80 m.
//! - **put on**: a surface 0.30–1.20 m high, short side ≥ 0.15 m; ranked by closeness to
//!   0.6 m (side-table height).
//!
//! Ranking when no other words are given: entries whose catalogue words name things made
//! for the need (chair, stool, bed, table …) first, then by measured fit.
//! - **carry**: ≤ 23 kg (NIOSH lifting equation load constant, 1991); **one hand**: a grasp
//!   site and ≤ 5 kg (engineering choice).
//! - **holds V**: container capacity ≥ V (liquid-fill measurement).
//! - **fits under H**: height ≤ H − 1 cm.
//!
//! EN 1729-1 figures are quoted from memory of the standard's size table and were not
//! re-checked against its text in this build.

use super::catalog::{Entry, Filter};

/// A measured-affordance test.
#[derive(Clone, Debug, PartialEq)]
pub enum Need {
    Sit {
        child: bool,
    },
    /// A seat for several people: a seat patch at least 0.5 m long per person.
    SitFor(usize),
    Lie,
    PutOn,
    Carry {
        one_hand: bool,
    },
    /// Container capacity ≥ litres.
    Holds(f64),
    /// Height ≤ metres.
    FitsUnder(f64),
}

impl Need {
    fn seat_range(child: bool) -> (f64, f64, f64, f64) {
        // (lo, hi, min short side, ideal height)
        if child {
            (0.20, 0.40, 0.22, 0.30)
        } else {
            (0.38, 0.55, 0.30, 0.45)
        }
    }

    /// Surfaces of the entry that serve this need: `(height, short, long)`.
    fn surfaces<'a>(&self, e: &'a Entry) -> impl Iterator<Item = &'a [f64; 4]> + 'a {
        let need = self.clone();
        e.patches.iter().filter(move |p| {
            let [h, short, long, head] = **p;
            // Nothing of the asset above the patch (a shelf under a top is not a seat).
            let free = head < 0.0;
            match need {
                Need::SitFor(k) => {
                    let (lo, hi, s, _) = Need::seat_range(false);
                    e.default_stable
                        && free
                        && (lo..=hi).contains(&h)
                        && short >= s
                        && long >= 0.5 * k as f64
                }
                Need::Sit { child } => {
                    let (lo, hi, s, _) = Need::seat_range(child);
                    // A child's seat is also a small piece: ≤ 0.9 m tall, ≤ 0.7 m long.
                    let small = !child || (e.obb[2] <= 0.9 && e.obb[0] <= 0.7);
                    e.default_stable && free && small && (lo..=hi).contains(&h) && short >= s
                }
                Need::Lie => {
                    e.default_stable
                        && free
                        && (0.15..=0.80).contains(&h)
                        && long >= 1.70
                        && short >= 0.60
                }
                Need::PutOn => e.default_stable && (0.30..=1.20).contains(&h) && short >= 0.15,
                _ => false,
            }
        })
    }

    pub fn test(&self, e: &Entry) -> bool {
        match self {
            Need::Carry { one_hand: true } => e.grasp && e.mass <= 5.0,
            Need::Carry { one_hand: false } => e.mass <= 23.0,
            Need::Holds(v) => e.capacity_l >= *v,
            Need::FitsUnder(h) => e.obb[2] <= *h,
            _ => self.surfaces(e).next().is_some(),
        }
    }

    /// Lower is a better fit.
    pub fn cost(&self, e: &Entry) -> f64 {
        match self {
            Need::Sit { child } => {
                let ideal = Need::seat_range(*child).3;
                self.surfaces(e)
                    .map(|p| (p[0] - ideal).abs())
                    .fold(f64::MAX, f64::min)
            }
            Need::Lie => -self.surfaces(e).map(|p| p[2]).fold(0.0, f64::max),
            // A seat for k people seats about k: 0.6-0.75 m per person (Neufert), so the
            // seat length nearest 0.675 m x k first, then the seat height nearest 0.45 m.
            Need::SitFor(k) => self
                .surfaces(e)
                .map(|p| (p[2] - 0.675 * *k as f64).abs() + (p[0] - 0.45).abs())
                .fold(f64::MAX, f64::min),
            // Side-table height first (0.6 m), then anything within 0.3-1.2 m.
            Need::PutOn => self
                .surfaces(e)
                .map(|p| (p[0] - 0.6).abs())
                .fold(f64::MAX, f64::min),
            Need::Carry { .. } => e.mass,
            // Closest capacity above the need (a 2 l jug before a 40 l drawer).
            Need::Holds(v) => (e.capacity_l / v.max(1e-6)).ln(),
            // The largest thing that still fits.
            Need::FitsUnder(_) => -e.obb[2],
        }
    }

    /// Catalogue words of things made for this need: entries named so rank first (the
    /// test itself is measured).
    pub fn words(&self) -> &'static [&'static str] {
        match self {
            Need::Sit { .. } => &["seat", "chair", "stool", "bench", "sofa", "ottoman"],
            Need::SitFor(_) => &["sofa", "bench", "loveseat", "settee"],
            Need::Lie => &["bed", "sofa"],
            Need::PutOn => &["table", "desk", "cabinet", "shelf", "stool"],
            _ => &[],
        }
    }

    pub fn label(&self) -> &'static str {
        match self {
            Need::Sit { child: true } => "seat 20-40cm",
            Need::Sit { child: false } => "seat 38-55cm",
            Need::SitFor(_) => "seat>=0.5m each",
            Need::Lie => "bed>=1.7m",
            Need::PutOn => "top 30-120cm",
            Need::Carry { one_hand: true } => "grasp<=5kg",
            Need::Carry { one_hand: false } => "<=23kg",
            Need::Holds(_) | Need::FitsUnder(_) => "",
        }
    }
}

/// What a functional phrase became.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Functional {
    pub needs: Vec<Need>,
    pub filters: Vec<Filter>,
    /// Remaining content words (searched as text).
    pub text: Vec<String>,
    /// Short statement of the interpretation, for the reply header.
    pub note: Vec<String>,
}

const STOP: &[&str] = &[
    "something",
    "anything",
    "thing",
    "a",
    "an",
    "the",
    "that",
    "which",
    "can",
    "could",
    "be",
    "to",
    "on",
    "in",
    "into",
    "of",
    "for",
    "with",
    "i",
    "me",
    "my",
    "we",
    "it",
    "is",
    "are",
    "under",
    "below",
    "beneath",
    "fit",
    "fits",
    "hold",
    "holds",
    "contain",
    "contains",
    "capacity",
    "at",
    "least",
    "sit",
    "sat",
    "seat",
    "child",
    "kid",
    "kids",
    "children",
    "toddler",
    "lie",
    "sleep",
    "put",
    "place",
    "set",
    "carry",
    "lift",
    "one",
    "hand",
    "by",
    "person",
    "adult",
    "someone",
    "somewhere",
    "where",
    "and",
    "or",
    "about",
    "around",
    "up",
    "down",
    "enough",
    "big",
    "small",
    "light",
    "some",
    "stuff",
    "things",
];

/// Quantity after `i` in `toks`: (value in SI-ish units, kind 'l' volume / 'm' length).
fn quantity(toks: &[String], i: usize) -> Option<(f64, char, usize)> {
    for j in i..toks.len().min(i + 5) {
        let t = &toks[j];
        let split = t
            .find(|c: char| !(c.is_ascii_digit() || c == '.'))
            .unwrap_or(t.len());
        let (num, unit) = t.split_at(split);
        let Ok(v) = num.parse::<f64>() else {
            continue;
        };
        let unit = if unit.is_empty() {
            toks.get(j + 1).map_or("", |u| u.as_str())
        } else {
            unit
        };
        let (k, kind) = match unit {
            "l" | "litre" | "litres" | "liter" | "liters" => (1.0, 'l'),
            "ml" => (1e-3, 'l'),
            "m" | "metre" | "metres" | "meter" | "meters" => (1.0, 'm'),
            "cm" => (0.01, 'm'),
            "mm" => (0.001, 'm'),
            _ => continue,
        };
        return Some((v * k, kind, j));
    }
    None
}

/// Interprets plain-language needs in `text`; `None` when there are none.
pub fn interpret(text: &str) -> Option<Functional> {
    let low = text.to_ascii_lowercase();
    let toks: Vec<String> = low
        .split(|c: char| c.is_whitespace() || c == ',' || c == '?')
        .filter(|t| !t.is_empty())
        .map(str::to_string)
        .collect();
    let has = |w: &[&str]| toks.iter().any(|t| w.contains(&t.as_str()));
    let mut f = Functional::default();
    let mut used = vec![false; toks.len()];
    // Marks tokens i..=j used, plus a separate unit token after j; returns the group end.
    let mark = |used: &mut Vec<bool>, i: usize, j: usize| -> usize {
        used[i..=j].fill(true);
        let pure = toks[j].chars().all(|c| c.is_ascii_digit() || c == '.');
        if pure && j + 1 < toks.len() {
            used[j + 1] = true;
            j + 1
        } else {
            j
        }
    };
    let mut skip_noun_from: Option<usize> = None;
    for i in 0..toks.len() {
        match toks[i].as_str() {
            "hold" | "holds" | "contain" | "contains" | "capacity" => {
                if let Some((v, 'l', j)) = quantity(&toks, i + 1) {
                    f.needs.push(Need::Holds(v));
                    f.note.push(format!("holds>={v}l"));
                    mark(&mut used, i, j);
                }
            }
            "under" | "below" | "beneath" => {
                if let Some((v, 'm', j)) = quantity(&toks, i + 1) {
                    f.needs.push(Need::FitsUnder(v - 0.01));
                    f.note.push(format!("h<={:.2}m", v - 0.01));
                    // The furniture it fits under ("desk") is not what is searched for.
                    skip_noun_from = Some(mark(&mut used, i, j) + 1);
                }
            }
            _ => {}
        }
    }
    let people = toks.iter().find_map(|t| match t.as_str() {
        "two" | "2" | "couple" | "pair" => Some(2),
        "three" | "3" => Some(3),
        "four" | "4" => Some(4),
        _ => None,
    });
    if has(&["sit", "seat", "sat"]) && people.is_some() {
        f.needs.push(Need::SitFor(people.unwrap_or(2)));
        used.iter_mut().zip(&toks).for_each(|(u, t)| {
            if matches!(
                t.as_str(),
                "two"
                    | "2"
                    | "couple"
                    | "pair"
                    | "three"
                    | "3"
                    | "four"
                    | "4"
                    | "people"
                    | "persons"
            ) {
                *u = true;
            }
        });
    } else if has(&["sit", "seat", "sat"]) {
        f.needs.push(Need::Sit {
            child: has(&["child", "kid", "kids", "children", "toddler"]),
        });
    } else if has(&["lie", "sleep"]) {
        f.needs.push(Need::Lie);
    } else if has(&["put", "place", "set"])
        && (has(&["on"]) || has(&["somewhere", "something", "where"]))
    {
        f.needs.push(Need::PutOn);
        // "put a lamp on" / "somewhere to put a lamp": the lamp is what goes on it, not
        // what is searched for.
        if let Some(a) = toks
            .iter()
            .position(|t| matches!(t.as_str(), "put" | "place" | "set"))
        {
            let b = toks
                .iter()
                .rposition(|t| t == "on")
                .filter(|&b| b > a)
                .unwrap_or(toks.len() - 1);
            used[a..=b].fill(true);
        }
    }
    if has(&["carry", "lift"]) {
        f.needs.push(Need::Carry {
            one_hand: has(&["hand"]),
        });
        // "carry water": what is carried is a liquid, so the thing must hold some.
        const LIQUID: &[&str] = &["water", "liquid", "milk", "juice", "oil", "fuel", "petrol"];
        if has(LIQUID) {
            f.needs.push(Need::Holds(0.5));
            for (u, t) in used.iter_mut().zip(&toks) {
                if LIQUID.contains(&t.as_str()) {
                    *u = true;
                }
            }
        }
    }
    f.note.extend(
        f.needs
            .iter()
            .map(|n| n.label().to_string())
            .filter(|l| !l.is_empty()),
    );
    if f.needs.is_empty() {
        return None;
    }
    for (i, t) in toks.iter().enumerate() {
        if used[i] {
            continue;
        }
        let w = t.trim_matches(|c: char| !c.is_ascii_alphanumeric());
        if w.is_empty() || STOP.contains(&w) || w.chars().any(|c| c.is_ascii_digit()) {
            continue;
        }
        if skip_noun_from.is_some_and(|k| i >= k) {
            skip_noun_from = None;
            continue;
        }
        f.text.push(w.to_string());
    }
    Some(f)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_three_examples() {
        let f = interpret("something a child can sit on").expect("need");
        assert_eq!(f.needs, vec![Need::Sit { child: true }]);
        assert!(f.text.is_empty(), "{:?}", f.text);
        let f = interpret("holds 2 litres").expect("need");
        assert_eq!(f.needs, vec![Need::Holds(2.0)]);
        assert!(f.text.is_empty(), "{:?}", f.text);
        let f = interpret("fits under a 0.7 m desk").expect("need");
        assert!(matches!(f.needs[..], [Need::FitsUnder(h)] if (h - 0.69).abs() < 1e-9));
        assert!(f.text.is_empty(), "{:?}", f.text);
        let f = interpret("a basket that holds 300 ml").expect("need");
        assert_eq!(f.text, vec!["basket".to_string()]);
        assert!(interpret("office chair").is_none());
        let f = interpret("something to put a lamp on").expect("need");
        assert_eq!(f.needs, vec![Need::PutOn]);
        assert!(f.text.is_empty(), "{:?}", f.text);
    }
}
