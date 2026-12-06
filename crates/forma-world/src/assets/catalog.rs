//! Local catalogue and search over the asset library. No external service.
//!
//! **Query.** `"words" [where <field><op><value>[unit] (and …)*] [limit=N]`, e.g.
//! `"office chair" where height<1.2m and mass<20kg`. Fields: `height` `width` `depth`
//! `length` (`length` ≥ `width`: upright oriented box), `size` (largest extent), `mass`,
//! `volume` (L), `capacity` (L, largest container), `tris`, `seat` / `top` (height of that
//! surface), `category`, `source`, `has` (`seat` `top` `shelf` `container` `grasp`), `scale`
//! (`ok` …). Ops `<` `<=` `>` `>=` `=`; units `m cm mm kg g l`.
//!
//! **Ranking** (exactly): Okapi BM25 (k1 = 1.2, b = 0.75) of the query words over one
//! weighted bag per asset — category name and its synonyms ×3, name ×2, tags ×1 — with
//! words lower-cased, split on non-letters and singularised by dropping one trailing `s`
//! (words longer than 3 letters). Filters are hard. Ties: scale verdict `ok` first, then
//! id ascending. Assets with zero score are dropped when the query has words.
//!
//! **Reply budget.** At most 5 lines plus a header, ≤ [`BUDGET`] tokens by the conservative
//! estimate [`tokens`] (checked against o200k); fields are dropped in a fixed order (surface
//! and capacity, then triangles and poses, then mass), then lines, until it fits. Lines name
//! assets by a readable alias (`chair_17`), not the source id (statements take either).

use std::collections::{BTreeMap, HashMap};
use std::path::Path;

use super::priors::prior;
use super::record::{self, AssetRecord};
use crate::{Result, WorldError};

/// Token budget of one search reply.
pub const BUDGET: usize = 120;

/// What the catalogue keeps per asset (from its sidecar).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Entry {
    pub id: String,
    /// Short readable name, `<category>_<k>` (k by id order within the category); set by
    /// [`Catalog::new`]. Statements accept it in place of the id.
    #[serde(default)]
    pub alias: String,
    pub name: String,
    pub category: String,
    pub source: String,
    pub tags: Vec<String>,
    /// (length, width, height) of the upright oriented box, metres.
    pub obb: [f64; 3],
    pub size: f64,
    pub mass: f64,
    pub volume_l: f64,
    pub capacity_l: f64,
    pub tris: usize,
    pub poses: usize,
    pub default_stable: bool,
    /// (name, height) of support surfaces, highest first.
    pub surfaces: Vec<(String, f64)>,
    pub grasp: bool,
    pub scale: String,
    /// Support patches: (height, short side, long side, headroom or −1 when open), metres.
    #[serde(default)]
    pub patches: Vec<[f64; 4]>,
}

impl Entry {
    pub fn from_record(r: &AssetRecord) -> Self {
        Entry {
            id: r.id.clone(),
            alias: String::new(),
            name: r.name.clone(),
            category: r.category.clone(),
            source: r.source.clone(),
            tags: r.tags.clone(),
            obb: r.dims.obb,
            size: r.dims.aabb.iter().fold(0.0f64, |a, &b| a.max(b)),
            mass: r.mass.value,
            volume_l: r.volume.value * 1000.0,
            capacity_l: r.containers.first().map_or(0.0, |c| c.capacity_l),
            tris: r.mesh.tris,
            poses: r
                .rest
                .poses
                .iter()
                .filter(|p| p.name != "default" || r.rest.default_stable)
                .count(),
            default_stable: r.rest.default_stable,
            surfaces: r
                .surfaces
                .iter()
                .map(|s| (s.name.clone(), s.height))
                .collect(),
            grasp: !r.grasp.is_empty(),
            scale: r.scale.verdict.clone(),
            patches: r
                .surfaces
                .iter()
                .map(|s| [s.height, s.size[1], s.size[0], s.headroom.unwrap_or(-1.0)])
                .collect(),
        }
    }
}

/// Lower-case alphabetic words, singularised by dropping one trailing `s` (len > 3).
pub fn words(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let flush = |cur: &mut String, out: &mut Vec<String>| {
        if !cur.is_empty() {
            let mut w = std::mem::take(cur);
            if w.len() > 3 && w.ends_with('s') && !w.ends_with("ss") {
                w.pop();
            }
            out.push(w);
        }
    };
    for ch in s.chars() {
        if ch.is_alphabetic() {
            cur.extend(ch.to_lowercase());
        } else {
            flush(&mut cur, &mut out);
        }
    }
    flush(&mut cur, &mut out);
    out
}

/// Share of the top score an entry needs to be listed.
pub const RELATIVE_CUTOFF: f64 = 0.4;

/// Words dropped from queries (they name no object).
const STOP_QUERY: &[&str] = &[
    "a", "an", "the", "some", "any", "one", "small", "large", "big", "tall", "short", "little",
];

/// Synonym groups (general household vocabulary): a query word matches any word of its
/// group.
pub const SYNONYMS: &[&[&str]] = &[
    &["mug", "cup"],
    &["glass", "tumbler", "goblet"],
    &[
        "citrus",
        "lemon",
        "lime",
        "orange",
        "mandarin",
        "grapefruit",
    ],
    &["sofa", "couch", "settee", "loveseat"],
    &["bin", "trash", "garbage", "waste", "wastebasket"],
    &["tv", "television"],
    &["telephone", "phone"],
    &["fridge", "refrigerator"],
    &["cushion", "pillow"],
    &["rug", "carpet"],
    &["bookcase", "bookshelf"],
    &["saucepan", "pot"],
    &["frypan", "skillet"],
    &["wardrobe", "armoire", "closet"],
    &["sneaker", "trainer"],
    &["tin", "pan"],
    &["baking", "bake", "cake", "bundt"],
    &["carton", "cardboard"],
    &["flask", "thermos"],
    &["spade", "shovel"],
];

/// Multi-word names rewritten to one word before search ("chest of drawers" would otherwise
/// break at "of" and search for a chest).
pub const PHRASES: &[(&str, &str)] = &[
    ("chest of drawers", "dresser"),
    ("chest of drawer", "dresser"),
    ("bedside table", "nightstand"),
    ("bedside cabinet", "nightstand"),
    ("night stand", "nightstand"),
    ("end table", "nightstand"),
    ("tea table", "coffee table"),
];

/// `(word, category, test on (length, width, height))`.
pub type SubType = (&'static str, &'static str, fn([f64; 3]) -> bool);

/// Sub-types defined by shape, from dictionary definitions and standard furniture sizes
/// (Neufert): `(word, category, test)`. When the query names a sub-type its entries do not
/// name themselves, the entries of that category whose measured shape fits the definition
/// rank first. Test on (length, width, height) of the upright box.
pub const SUBTYPES: &[SubType] = &[
    // "a tall cupboard in which clothes may be hung"; 1.8-2.1 m tall.
    ("wardrobe", "cabinet", |d| d[2] >= 1.5),
    ("armoire", "cabinet", |d| d[2] >= 1.5),
    // "a low table or cabinet beside a bed": bed height 0.45-0.65 m.
    ("nightstand", "side_table", |d| d[2] <= 0.8 && d[0] <= 0.7),
    ("nightstand", "cabinet", |d| d[2] <= 0.8 && d[0] <= 0.7),
    // "a flat-topped piece of furniture with cupboards and drawers": wider than tall.
    ("sideboard", "cabinet", |d| d[0] >= 1.2 * d[2]),
    ("credenza", "cabinet", |d| d[0] >= 1.2 * d[2]),
    ("dresser", "cabinet", |d| d[2] <= 1.5),
    // "a small sofa for two people": 1.2-1.9 m long.
    ("loveseat", "sofa", |d| d[0] <= 1.9),
    ("bookcase", "shelving", |d| d[2] >= 0.9),
    ("bookshelf", "shelving", |d| d[2] >= 0.9),
    ("footstool", "ottoman", |d| d[2] <= 0.5),
    ("footstool", "stool", |d| d[2] <= 0.5),
];

/// A word and its synonyms.
pub fn synonyms(w: &str) -> Vec<String> {
    let mut out = vec![w.to_string()];
    for g in SYNONYMS {
        if g.contains(&w) {
            out.extend(g.iter().filter(|x| **x != w).map(|x| x.to_string()));
        }
    }
    out
}

/// Words that are never the head noun of a query.
const STOP_HEAD: &[&str] = &[
    "the", "and", "any", "some", "small", "large", "big", "tall", "short", "old", "new",
];

/// The searchable catalogue.
pub struct Catalog {
    pub entries: Vec<Entry>,
    bags: Vec<HashMap<String, f64>>,
    lens: Vec<f64>,
    df: HashMap<String, usize>,
    avg_len: f64,
}

fn bag(e: &Entry) -> HashMap<String, f64> {
    let mut b: HashMap<String, f64> = HashMap::new();
    let mut add = |text: &str, w: f64| {
        for t in words(text) {
            *b.entry(t).or_insert(0.0) += w;
        }
    };
    add(&e.category.replace('_', " "), 3.0);
    if let Some(p) = prior(&e.category) {
        add(p.synonyms, 3.0);
    }
    add(&e.name, 2.0);
    for t in &e.tags {
        add(t, 1.0);
    }
    b
}

impl Catalog {
    pub fn new(mut entries: Vec<Entry>) -> Self {
        entries.sort_by(|a, b| a.id.cmp(&b.id));
        let mut per: HashMap<String, usize> = HashMap::new();
        for e in &mut entries {
            let k = per.entry(e.category.clone()).or_insert(0);
            *k += 1;
            e.alias = format!("{}_{}", e.category, k);
        }
        let bags: Vec<_> = entries.iter().map(bag).collect();
        let lens: Vec<f64> = bags.iter().map(|b| b.values().sum()).collect();
        let mut df: HashMap<String, usize> = HashMap::new();
        for b in &bags {
            for k in b.keys() {
                *df.entry(k.clone()).or_insert(0) += 1;
            }
        }
        let avg_len = if lens.is_empty() {
            1.0
        } else {
            lens.iter().sum::<f64>() / lens.len() as f64
        };
        Catalog {
            entries,
            bags,
            lens,
            df,
            avg_len,
        }
    }

    /// Loads every sidecar of a library folder.
    pub fn load(lib: &Path) -> Result<Self> {
        let mut entries = Vec::new();
        let rd = std::fs::read_dir(lib)
            .map_err(|e| WorldError::NotFound(format!("{}: {e}", lib.display())))?;
        let mut paths: Vec<_> = rd
            .filter_map(|d| d.ok().map(|d| d.path()))
            .filter(|p| {
                p.extension().is_some_and(|x| x == "json")
                    && p.file_name()
                        .is_some_and(|n| n != "ingest_rows.json" && n != "index.json")
            })
            .collect();
        paths.sort();
        for p in paths {
            if let Ok(r) = record::read(&p) {
                entries.push(Entry::from_record(&r));
            }
        }
        Ok(Self::new(entries))
    }

    /// BM25 score of entry `i` for query words.
    pub fn score(&self, i: usize, q: &[String]) -> f64 {
        let (k1, b) = (1.2, 0.75);
        let n = self.entries.len() as f64;
        let mut s = 0.0;
        for t in q {
            let tf = self.bags[i].get(t).copied().unwrap_or(0.0);
            if tf == 0.0 {
                continue;
            }
            let df = self.df.get(t).copied().unwrap_or(0) as f64;
            let idf = ((n - df + 0.5) / (df + 0.5) + 1.0).ln();
            s += idf * tf * (k1 + 1.0) / (tf + k1 * (1.0 - b + b * self.lens[i] / self.avg_len));
        }
        s
    }

    /// Runs a parsed query: matching entries in rank order with their scores.
    pub fn search(&self, q: &Query) -> Vec<(usize, f64)> {
        // Negations: words after `without`, `no`, `not`, `non` exclude entries whose name or
        // category carries a word starting with them ("chair without arms" drops armchairs;
        // tags are not used: they list features loosely).
        let mut text = format!(" {} ", q.text.join(" ").to_lowercase());
        for (a, b) in PHRASES {
            text = text.replace(&format!(" {a} "), &format!(" {b} "));
        }
        let qtext: Vec<String> = text.split_whitespace().map(str::to_string).collect();
        let mut qw: Vec<String> = Vec::new();
        let mut neg: Vec<String> = Vec::new();
        let mut negating = false;
        for w in qtext.iter().flat_map(|w| words(w)) {
            match w.as_str() {
                "without" | "no" | "not" | "non" => negating = true,
                "with" | "and" | "for" | "of" | "that" | "which" => negating = false,
                _ if negating => neg.push(w),
                _ if STOP_QUERY.contains(&w.as_str()) => {}
                _ => qw.push(w),
            }
        }
        // Each query word with its synonyms ([`SYNONYMS`]).
        let alts: Vec<Vec<String>> = qw.iter().map(|w| synonyms(w)).collect();
        let has = |i: usize, alt: &[String]| alt.iter().any(|a| self.bags[i].contains_key(a));
        // The head noun (last content word before `with/for/of/that`) must name the entry.
        let head: Option<usize> = {
            let mut k = None;
            let mut idx = 0;
            for w in qtext.iter().flat_map(|w| words(w)) {
                if matches!(
                    w.as_str(),
                    "with" | "without" | "for" | "of" | "that" | "which" | "no" | "not"
                ) {
                    break;
                }
                if qw.get(idx).is_some_and(|x| *x == w) {
                    if w.len() > 2 && !STOP_HEAD.contains(&w.as_str()) {
                        k = Some(idx);
                    }
                    idx += 1;
                }
            }
            k
        };
        let name_words: Vec<std::collections::HashSet<String>> = self
            .entries
            .iter()
            .map(|e| {
                words(&e.name)
                    .into_iter()
                    .chain(words(&e.category.replace('_', " ")))
                    .collect()
            })
            .collect();
        // Adjacent query words that the entry's name holds as the same compound.
        let bigrams: Vec<(String, String)> = qw
            .windows(2)
            .map(|w| (w[0].clone(), w[1].clone()))
            .collect();
        let compound = |i: usize| -> bool {
            let nw = words(&self.entries[i].name);
            bigrams
                .iter()
                .any(|(a, b)| nw.windows(2).any(|w| w[0] == *a && w[1] == *b))
        };
        // Words an entry carries itself (name, tags, category), as opposed to its category's
        // synonym list: when some entries name the head noun themselves, only they answer.
        let own: Vec<std::collections::HashSet<String>> = self
            .entries
            .iter()
            .zip(&name_words)
            .map(|(e, nw)| {
                nw.iter()
                    .cloned()
                    .chain(e.tags.iter().flat_map(|t| words(t)))
                    .collect()
            })
            .collect();
        let owns = |i: usize, alt: &[String]| alt.iter().any(|a| own[i].contains(a));
        let head_owned = head.is_some_and(|h| (0..self.entries.len()).any(|i| owns(i, &alts[h])));
        let head_cat = |i: usize| {
            head.is_some_and(|h| {
                let cw = words(&self.entries[i].category.replace('_', " "));
                alts[h].iter().any(|a| cw.contains(a))
            })
        };
        // Query words the entry's own name or category carries (names are deliberate;
        // source tags are loose: a lemon tagged "vegetable", a cloth sofa tagged "leather").
        // Modifiers only: the head noun is already required.
        let name_matched = |i: usize| {
            alts.iter()
                .enumerate()
                .filter(|(k, a)| Some(*k) != head && a.iter().any(|w| name_words[i].contains(w)))
                .count()
        };
        // Size words ("small box", "tall cabinet"): against the median of the entry's own
        // category (priors.json, measured on the library).
        let size_words: Vec<(&str, bool)> = qtext
            .iter()
            .filter_map(|w| match w.as_str() {
                "small" | "little" | "tiny" | "compact" => Some(("length", false)),
                "large" | "big" | "huge" | "wide" => Some(("length", true)),
                "tall" | "high" => Some(("height", true)),
                "low" | "short" => Some(("height", false)),
                _ => None,
            })
            .collect();
        let size_fit = |i: usize| -> bool {
            let e = &self.entries[i];
            size_words.iter().all(|(dim, big)| {
                let Some(m) = crate::assets::priors::category_prior(&e.category)
                    .and_then(|c| c.dims_m.get(*dim))
                    .map(|r| r.median)
                else {
                    return true;
                };
                let v = if *dim == "height" { e.obb[2] } else { e.obb[0] };
                if *big {
                    v >= m
                } else {
                    v <= m
                }
            })
        };
        // Sub-types named by the query but not by the entry: the measured shape decides.
        let shape_fit = |i: usize| -> bool {
            let e = &self.entries[i];
            qw.iter().all(|w| {
                let defs: Vec<_> = SUBTYPES
                    .iter()
                    .filter(|(sw, c, _)| sw == w && *c == e.category)
                    .collect();
                defs.is_empty() || own[i].contains(w) || defs.iter().any(|(_, _, t)| t(e.obb))
            })
        };
        let expanded: Vec<String> = alts.iter().flatten().cloned().collect();
        let mut hits: Vec<(usize, f64, usize)> = (0..self.entries.len())
            .filter(|&i| q.filters.iter().all(|f| f.test(&self.entries[i])))
            .filter(|&i| q.needs.iter().all(|n| n.test(&self.entries[i])))
            .filter(|&i| {
                neg.is_empty()
                    || !name_words[i].iter().any(|k| {
                        neg.iter()
                            .any(|n| n.len() >= 3 && k.starts_with(n.as_str()))
                    })
            })
            .filter(|&i| head.is_none_or(|h| has(i, &alts[h])))
            .filter(|&i| !head_owned || head.is_none_or(|h| owns(i, &alts[h])))
            .map(|i| {
                let matched = alts.iter().filter(|a| has(i, a)).count();
                let bonus = if compound(i) { 10.0 } else { 0.0 };
                (i, self.score(i, &expanded) + bonus, matched)
            })
            .filter(|(_, s, _)| qw.is_empty() || *s > 0.0)
            .collect();
        // Needs without words: entries of a category made for the need first, then by
        // measured fit.
        if qw.is_empty() && !q.needs.is_empty() {
            for h in &mut hits {
                let e = &self.entries[h.0];
                let fit = -q.needs.iter().map(|n| n.cost(e)).sum::<f64>();
                let made_for = q
                    .needs
                    .iter()
                    .any(|n| n.words().iter().any(|w| e.category.contains(w)));
                h.1 = fit + if made_for { 1e3 } else { 0.0 };
            }
        }
        // Rank: the query's exact compound in the name; the head noun naming the entry's
        // category; size words; how many query words match; how many the name carries; a
        // fitting sub-type shape; then the text score.
        let compound_v: Vec<bool> = (0..self.entries.len()).map(compound).collect();
        hits.sort_by(|a, b| {
            compound_v[b.0]
                .cmp(&compound_v[a.0])
                .then(head_cat(b.0).cmp(&head_cat(a.0)))
                .then(size_fit(b.0).cmp(&size_fit(a.0)))
                .then(b.2.cmp(&a.2))
                .then(name_matched(b.0).cmp(&name_matched(a.0)))
                .then(shape_fit(b.0).cmp(&shape_fit(a.0)))
                .then(b.1.total_cmp(&a.1))
                .then_with(|| {
                    (self.entries[b.0].scale == "ok").cmp(&(self.entries[a.0].scale == "ok"))
                })
                .then_with(|| self.entries[a.0].id.cmp(&self.entries[b.0].id))
        });
        // Keep the entries that match as many query words as the best one and score within
        // [`RELATIVE_CUTOFF`] of it: weak neighbours do not pad the list.
        if !qw.is_empty() {
            if let Some(&(first, _, best)) = hits.first() {
                let top = hits.iter().map(|h| h.1).fold(f64::MIN, f64::max);
                let cat_first = head_cat(first);
                hits.retain(|h| {
                    h.2 == best && h.1 >= RELATIVE_CUTOFF * top && (!cat_first || head_cat(h.0))
                });
            }
        }
        hits.into_iter().map(|(i, s, _)| (i, s)).collect()
    }

    /// By id or alias.
    pub fn get(&self, id: &str) -> Option<&Entry> {
        self.entries
            .binary_search_by(|e| e.id.as_str().cmp(id))
            .ok()
            .map(|i| &self.entries[i])
            .or_else(|| self.entries.iter().find(|e| e.alias == id))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Op {
    Lt,
    Le,
    Gt,
    Ge,
    Eq,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Filter {
    Num { field: String, op: Op, value: f64 },
    Text { field: String, value: String },
}

fn cmp(op: Op, a: f64, b: f64) -> bool {
    match op {
        Op::Lt => a < b,
        Op::Le => a <= b,
        Op::Gt => a > b,
        Op::Ge => a >= b,
        Op::Eq => (a - b).abs() <= 1e-9_f64.max(b.abs() * 1e-6),
    }
}

impl Filter {
    pub fn test(&self, e: &Entry) -> bool {
        match self {
            Filter::Num { field, op, value } => {
                let surf = |n: &str| e.surfaces.iter().find(|s| s.0 == n).map(|s| s.1);
                let v = match field.as_str() {
                    "height" => Some(e.obb[2]),
                    "width" => Some(e.obb[1]),
                    "length" | "depth" => Some(e.obb[0]),
                    "size" => Some(e.size),
                    "mass" => Some(e.mass),
                    "volume" => Some(e.volume_l),
                    "capacity" => Some(e.capacity_l),
                    "tris" => Some(e.tris as f64),
                    "seat" => surf("seat"),
                    "top" => surf("top"),
                    _ => None,
                };
                v.is_some_and(|v| cmp(*op, v, *value))
            }
            Filter::Text { field, value } => match field.as_str() {
                "category" => e.category == *value,
                "source" => e.source == *value,
                "scale" => e.scale == *value,
                "has" => match value.as_str() {
                    "container" => e.capacity_l > 0.0,
                    "grasp" => e.grasp,
                    v => e.surfaces.iter().any(|s| s.0.starts_with(v)),
                },
                _ => false,
            },
        }
    }
}

/// A parsed search.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Query {
    pub text: Vec<String>,
    pub filters: Vec<Filter>,
    pub limit: usize,
    /// Functional needs read from plain language ([`super::afford`]).
    pub needs: Vec<super::afford::Need>,
    /// How plain-language needs were read (shown in the reply header).
    pub note: Vec<String>,
}

const NUM_FIELDS: &[&str] = &[
    "height", "width", "length", "depth", "size", "mass", "volume", "capacity", "tris", "seat",
    "top",
];
const TEXT_FIELDS: &[&str] = &["category", "source", "has", "scale"];

fn parse_value(field: &str, raw: &str) -> std::result::Result<f64, String> {
    let raw = raw.trim().to_ascii_lowercase();
    let split = raw
        .find(|c: char| c.is_ascii_alphabetic())
        .unwrap_or(raw.len());
    let (num, unit) = raw.split_at(split);
    let v: f64 = num
        .trim()
        .parse()
        .map_err(|_| format!("bad number '{raw}' for {field}"))?;
    let k = match (field, unit) {
        (_, "") => 1.0,
        ("mass", "kg") => 1.0,
        ("mass", "g") => 1e-3,
        ("volume" | "capacity", "l") => 1.0,
        ("volume" | "capacity", "ml") => 1e-3,
        ("tris", "k") => 1e3,
        ("tris", "m") => 1e6,
        (_, "m") => 1.0,
        (_, "cm") => 0.01,
        (_, "mm") => 0.001,
        (f, u) => return Err(format!("unit '{u}' does not fit {f}")),
    };
    Ok(v * k)
}

/// Parses `"words" where a<1m and b>2kg limit=5`. Unquoted leading words are text too.
pub fn parse(q: &str) -> std::result::Result<Query, String> {
    let mut out = Query {
        limit: 5,
        ..Default::default()
    };
    let mut rest = q.trim();
    if let Some(r) = rest.strip_prefix('"') {
        let end = r.find('"').ok_or("unclosed quote")?;
        out.text.push(r[..end].to_string());
        rest = r[end + 1..].trim();
    }
    let lower = rest.to_ascii_lowercase();
    let (head, cond) = match lower.find("where") {
        Some(i) if i == 0 || lower.as_bytes()[i - 1] == b' ' => (&rest[..i], &rest[i + 5..]),
        _ => (rest, ""),
    };
    let mut plain: Vec<&str> = Vec::new();
    for w in head.split_whitespace() {
        if let Some(n) = w.strip_prefix("limit=") {
            out.limit = n.parse::<usize>().map_err(|_| "bad limit")?.clamp(1, 5);
        } else {
            plain.push(w);
        }
    }
    match super::afford::interpret(&plain.join(" ")) {
        Some(f) => {
            out.text.extend(f.text);
            out.filters.extend(f.filters);
            out.needs = f.needs;
            out.note = f.note;
        }
        None => out.text.extend(plain.iter().map(|w| w.to_string())),
    }
    let mut conds: Vec<String> = Vec::new();
    for part in cond.split_whitespace() {
        if part.eq_ignore_ascii_case("and") {
            continue;
        }
        if let Some(n) = part.strip_prefix("limit=") {
            out.limit = n.parse::<usize>().map_err(|_| "bad limit")?.clamp(1, 5);
            continue;
        }
        // Allow `height < 1.2m` with spaces.
        if matches!(part, "<" | "<=" | ">" | ">=" | "=") || part.starts_with(['<', '>', '=']) {
            if let Some(last) = conds.last_mut() {
                last.push_str(part);
                continue;
            }
        }
        if let Some(last) = conds.last_mut() {
            let unit = matches!(
                part.to_ascii_lowercase().as_str(),
                "m" | "cm" | "mm" | "kg" | "g" | "l" | "ml" | "k"
            );
            if last.ends_with(['<', '>', '='])
                || (unit && last.ends_with(|c: char| c.is_ascii_digit()))
            {
                last.push_str(part);
                continue;
            }
        }
        conds.push(part.to_string());
    }
    for c in conds {
        let pos = c
            .find(['<', '>', '='])
            .ok_or_else(|| format!("condition '{c}' needs <, <=, >, >= or ="))?;
        let field = c[..pos].to_ascii_lowercase();
        let tail = &c[pos..];
        let (op, val) = if let Some(v) = tail.strip_prefix("<=") {
            (Op::Le, v)
        } else if let Some(v) = tail.strip_prefix(">=") {
            (Op::Ge, v)
        } else if let Some(v) = tail.strip_prefix('<') {
            (Op::Lt, v)
        } else if let Some(v) = tail.strip_prefix('>') {
            (Op::Gt, v)
        } else {
            (Op::Eq, tail.trim_start_matches('='))
        };
        if TEXT_FIELDS.contains(&field.as_str()) {
            if op != Op::Eq {
                return Err(format!("{field} takes =, e.g. {field}=chair"));
            }
            out.filters.push(Filter::Text {
                field,
                value: val.to_ascii_lowercase(),
            });
        } else if NUM_FIELDS.contains(&field.as_str()) {
            out.filters.push(Filter::Num {
                value: parse_value(&field, val)?,
                field,
                op,
            });
        } else {
            return Err(format!(
                "unknown field '{field}'; fields: {} {}",
                NUM_FIELDS.join(" "),
                TEXT_FIELDS.join(" ")
            ));
        }
    }
    Ok(out)
}

/// Conservative token estimate for replies (the o200k tokenizer splits letters, digit runs
/// and punctuation separately): each run of letters counts ⌈len/5⌉, each digit run ⌈len/3⌉,
/// every other character 1, except a space before a letter (it joins the word). Checked against o200k on the 60-query sheet
/// (`bench/world/assets/search_sheet.py`): never below the real count there.
pub fn tokens(s: &str) -> usize {
    let b = s.as_bytes();
    let (mut t, mut i) = (0, 0);
    while i < b.len() {
        let c = b[i];
        if c.is_ascii_alphabetic() {
            let j = (i..b.len())
                .find(|&k| !b[k].is_ascii_alphabetic())
                .unwrap_or(b.len());
            t += (j - i).div_ceil(5);
            i = j;
        } else if c.is_ascii_digit() {
            let j = (i..b.len())
                .find(|&k| !b[k].is_ascii_digit())
                .unwrap_or(b.len());
            t += (j - i).div_ceil(3);
            i = j;
        } else {
            // A space merges with a following word, not with digits or punctuation.
            let next_alpha = b.get(i + 1).is_some_and(|n| n.is_ascii_alphabetic());
            if !c.is_ascii_whitespace() || !next_alpha {
                t += 1;
            }
            i += 1;
        }
    }
    t
}

fn cm(x: f64) -> String {
    format!("{:.0}", (x * 100.0).max(1.0))
}

fn mass_txt(m: f64) -> String {
    if m >= 10.0 {
        format!("{m:.0}")
    } else if m >= 1.0 {
        format!("{m:.1}")
    } else {
        format!("{m:.2}")
    }
}

/// One result line at a detail level (0 = full … 3 = name and size only):
/// `chair_17 cm54x52x88 kg6.9 tris5k poses5 seat45` — alias, upright box (cm), mass
/// (estimated), thousands of triangles, stable resting poses, a support surface and its
/// height (cm), and `holds…L` for containers. Unit words come first because the o200k
/// tokenizer joins a space with a following word but not with a number.
pub fn line(e: &Entry, level: usize) -> String {
    let name = if e.alias.is_empty() { &e.id } else { &e.alias };
    let mut s = format!(
        "{name} cm{}x{}x{}",
        cm(e.obb[0]),
        cm(e.obb[1]),
        cm(e.obb[2])
    );
    if level <= 2 {
        s.push_str(&format!(" kg{}", mass_txt(e.mass)));
    }
    if level <= 1 {
        s.push_str(&format!(" tris{}k poses{}", e.tris.div_ceil(1000), e.poses));
    }
    if level == 0 {
        if let Some(x) = e
            .surfaces
            .iter()
            .find(|x| x.0 == "seat" || x.0 == "top" || x.0.starts_with("shelf"))
        {
            let n = if x.0.starts_with("shelf") {
                "shelf"
            } else {
                x.0.as_str()
            };
            s.push_str(&format!(" {n}{}", cm(x.1)));
        }
        if e.capacity_l > 0.0 {
            s.push_str(&format!(" holds{:.1}L", e.capacity_l));
        }
    }
    s
}

/// Text reply for a query: header + ≤ 5 lines, ≤ [`BUDGET`] tokens by [`tokens`].
pub fn reply(cat: &Catalog, q: &Query, raw: &str) -> (Vec<String>, Vec<String>) {
    let hits = cat.search(q);
    let shown: Vec<&Entry> = hits
        .iter()
        .take(q.limit)
        .map(|(i, _)| &cat.entries[*i])
        .collect();
    let mut qtxt: String = raw.chars().take(32).collect();
    if raw.chars().count() > 32 {
        qtxt.push('…');
    }
    let header = if q.note.is_empty() {
        format!("{} match {qtxt}", hits.len())
    } else {
        format!("{} match {qtxt} [{}]", hits.len(), q.note.join(" "))
    };
    let ids = shown.iter().map(|e| e.id.clone()).collect();
    // Each line is rendered after one space of indentation and ends with a newline.
    let cost = |ls: &[String]| {
        ls.iter()
            .map(|l| tokens(&format!(" {l}")) + 1)
            .sum::<usize>()
    };
    for level in 0..=3 {
        let mut lines = vec![header.clone()];
        lines.extend(shown.iter().map(|e| line(e, level)));
        if cost(&lines) <= BUDGET {
            return (lines, ids);
        }
    }
    let mut lines = vec![header];
    for e in shown {
        lines.push(line(e, 3));
        if cost(&lines) > BUDGET {
            lines.pop();
            break;
        }
    }
    (lines, ids)
}

/// Category counts (for `ask assets categories`).
pub fn categories(cat: &Catalog) -> BTreeMap<String, usize> {
    let mut m = BTreeMap::new();
    for e in &cat.entries {
        *m.entry(e.category.clone()).or_insert(0) += 1;
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_brief_example() {
        let q = parse("\"office chair\" where height<1.2m and mass<20kg").expect("parses");
        assert_eq!(q.text, vec!["office chair".to_string()]);
        assert_eq!(q.filters.len(), 2);
        assert_eq!(
            q.filters[0],
            Filter::Num {
                field: "height".into(),
                op: Op::Lt,
                value: 1.2
            }
        );
        let q = parse("mug where capacity >= 300 ml").expect("parses");
        assert_eq!(
            q.filters[0],
            Filter::Num {
                field: "capacity".into(),
                op: Op::Ge,
                value: 0.3
            }
        );
        assert!(parse("chair where colour=red").is_err());
    }

    #[test]
    fn singular_words() {
        assert_eq!(
            words("Office Chairs, glass"),
            vec!["office", "chair", "glass"]
        );
    }
}
