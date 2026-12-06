//! Scale verdict from independent evidence (never changes the asset).
//!
//! The measured size is compared with every piece of evidence that does **not** come from
//! the mesh itself:
//!
//! - **listing**: the seller's stated product dimensions (ABO listings; not the model
//!   extents in `3dmodels.csv`, which are computed from the same file);
//! - **name**: sizes printed in the product name (`9 inch`, `40 x 160 x 76.5 cm`);
//! - **noun**: the real size of the named object ([`NOUNS`], each row with its source);
//! - **function**: functional heights measured on the asset — a seat 0.25–0.85 m (child chair
//!   to bar stool; EN 1729-1 sizes, Neufert), a table top 0.30–1.15 m (Neufert);
//! - **category**: the category's cited range ([`super::priors::PRIORS`] rows with a
//!   published source) or, without one, its peers in the library (robust: log-median ±
//!   2.5 σ, σ = 1.4826·MAD ≥ 0.25, n ≥ 5).
//!
//! Each piece says `agrees` (the size is inside its range), or how far outside it is
//! (`off` = ratio beyond the nearest edge). The verdict:
//!
//! - `wrong_scale`: some specific evidence (listing, name, noun, function) is off by more
//!   than [`OFF_STRONG`] and none agrees; or there is no specific evidence and the category
//!   is off by more than [`OFF_CATEGORY`];
//! - `suspect`: specific evidence conflicts, or only the category is off by more than
//!   [`OFF_STRONG`];
//! - `ok`: specific evidence agrees (a big but real object, or one filed in the wrong
//!   category, stays `ok`), or the category agrees;
//! - `no_evidence`: nothing to compare with.
//!
//! **Sets.** A file of several similar separate objects (≥ 2 connected parts whose largest
//! extents are within 40 % of each other, not overlapping in plan, the largest ≤ 70 % of the
//! whole) is judged by its largest part, and listing evidence is skipped (it describes the
//! pack).
//!
//! **Factor.** Named only when a known unit ratio (10, 100, 1000, 2.54, 25.4, 0.3048,
//! 39.37 and their inverses) brings the size into agreement with every off piece of
//! evidence — all three dimensions for listings and printed sizes — and exactly one ratio
//! does; otherwise the verdict says how far off the size is and that it is not a unit
//! error.

use serde::{Deserialize, Serialize};

use super::priors::{self, Dim};

/// Specific evidence off by more than this (ratio beyond its range) makes a verdict.
pub const OFF_STRONG: f64 = 1.5;
/// Category evidence alone must be off by more than this.
pub const OFF_CATEGORY: f64 = 2.5;

/// One piece of evidence.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Evidence {
    /// `listing`, `name`, `noun`, `function` or `category`.
    pub kind: String,
    /// What was compared (`max`, `height`, `seat height`, `dims`…).
    pub what: String,
    pub measured: f64,
    pub lo: f64,
    pub hi: f64,
    /// 1 inside the range, else the ratio beyond the nearest edge.
    pub off: f64,
    pub source: String,
}

impl Evidence {
    pub fn agrees(&self) -> bool {
        self.off <= 1.0 + 1e-9
    }
}

fn off(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo / x.max(1e-12)
    } else if x > hi {
        x / hi.max(1e-12)
    } else {
        1.0
    }
}

/// Real sizes of named objects: (phrases, categories it may be filed under — empty = any,
/// dimension, lo, hi in metres, source).
pub type Noun = (
    &'static [&'static str],
    &'static [&'static str],
    Dim,
    f64,
    f64,
    &'static str,
);

/// Noun size table. Sources: sports rules and lamp/paper/card standards are cited by
/// clause; "typical" rows are engineering estimates of common retail sizes, stated as such.
pub const NOUNS: &[Noun] = &[
    (
        &["american football"],
        &[],
        Dim::Max,
        0.27,
        0.29,
        "NFL Rule 2 s.1: long axis 11-11.25 in",
    ),
    (
        &["baseball"],
        &["sports", "toy"],
        Dim::Max,
        0.072,
        0.076,
        "MLB Official Baseball Rules 3.01: 9-9.25 in circumference",
    ),
    (
        &["tennis ball"],
        &[],
        Dim::Max,
        0.065,
        0.069,
        "ITF Rules of Tennis, App. I: 6.54-6.86 cm",
    ),
    (
        &["golf ball"],
        &[],
        Dim::Max,
        0.042,
        0.044,
        "R&A/USGA Rules of Golf, Equipment Rules Part 4: >= 42.67 mm",
    ),
    (
        &["basketball"],
        &["sports", "toy"],
        Dim::Max,
        0.23,
        0.25,
        "FIBA Basketball Equipment: size 7, 749-780 mm circumference",
    ),
    (
        &["soccer ball", "football ball"],
        &[],
        Dim::Max,
        0.21,
        0.23,
        "IFAB Laws of the Game, Law 2: 68-70 cm circumference",
    ),
    (
        &["light bulb", "lightbulb"],
        &[],
        Dim::Max,
        0.08,
        0.14,
        "ANSI C78.20 A19/A60: 60 mm dia, ~110 mm long (typical)",
    ),
    (
        &["credit card"],
        &[],
        Dim::Max,
        0.085,
        0.086,
        "ISO/IEC 7810 ID-1: 85.60 x 53.98 mm",
    ),
    (
        &["pallet"],
        &[],
        Dim::Max,
        1.0,
        1.25,
        "EN 13698-1 / ISO 6780: 1200 x 800 / 1200 x 1000 mm",
    ),
    (
        &["pencil"],
        &["stationery"],
        Dim::Max,
        0.09,
        0.2,
        "typical: 175-190 mm new (estimate)",
    ),
    (
        &["laptop", "notebook computer"],
        &["electronics"],
        Dim::Max,
        0.25,
        0.43,
        "typical: 11-17 in laptops 0.27-0.40 m wide (estimate)",
    ),
    (
        &["computer mouse"],
        &[],
        Dim::Max,
        0.08,
        0.14,
        "typical (estimate)",
    ),
    (
        &["keyboard"],
        &["electronics"],
        Dim::Max,
        0.25,
        0.5,
        "typical computer keyboard (estimate)",
    ),
    (
        &["smartphone", "mobile phone", "cell phone"],
        &[],
        Dim::Max,
        0.11,
        0.18,
        "typical (estimate)",
    ),
    (
        &["rubber duck", "bath duck"],
        &[],
        Dim::Max,
        0.05,
        0.15,
        "typical bath toy (estimate)",
    ),
    (
        &["mug"],
        &["tableware", "cookware"],
        Dim::Max,
        0.07,
        0.18,
        "typical incl. handle (estimate)",
    ),
    (
        &["teacup", "tea cup"],
        &[],
        Dim::Max,
        0.06,
        0.15,
        "typical (estimate)",
    ),
    (
        &["wine bottle"],
        &[],
        Dim::Height,
        0.25,
        0.36,
        "750 ml bottles (estimate)",
    ),
    (
        &["soda can", "beer can"],
        &[],
        Dim::Height,
        0.09,
        0.17,
        "12-16 oz cans (estimate)",
    ),
    (
        &["banana"],
        &["produce"],
        Dim::Max,
        0.12,
        0.25,
        "typical single fruit (estimate)",
    ),
    (
        &["apple"],
        &["produce"],
        Dim::Max,
        0.055,
        0.1,
        "Codex STAN 299 / typical 60-90 mm",
    ),
    (
        &["orange", "lemon", "lime"],
        &["produce"],
        Dim::Max,
        0.04,
        0.11,
        "typical citrus 45-100 mm (estimate)",
    ),
    (
        &["lychee"],
        &["produce"],
        Dim::Max,
        0.02,
        0.05,
        "typical (estimate)",
    ),
    (
        &["croissant"],
        &[],
        Dim::Max,
        0.08,
        0.2,
        "typical (estimate)",
    ),
    (
        &["hammer"],
        &["hand_tool", "workshop"],
        Dim::Max,
        0.2,
        0.5,
        "typical claw/pein hammer (estimate)",
    ),
    (
        &["sledgehammer", "sledge hammer"],
        &[],
        Dim::Max,
        0.6,
        1.0,
        "typical (estimate)",
    ),
    (
        &["screwdriver"],
        &["hand_tool", "workshop"],
        Dim::Max,
        0.08,
        0.4,
        "typical (estimate)",
    ),
    (
        &["wrench", "spanner"],
        &["hand_tool", "workshop"],
        Dim::Max,
        0.1,
        0.6,
        "typical (estimate)",
    ),
    (
        &["hand plane"],
        &[],
        Dim::Max,
        0.15,
        0.6,
        "Stanley No. 4 is 9.75 in; jointers ~0.6 m",
    ),
    (
        &["jerrycan", "jerry can"],
        &[],
        Dim::Max,
        0.3,
        0.5,
        "NATO 20 L can 470 x 340 x 165 mm",
    ),
    (
        &["oil drum", "55 gallon"],
        &[],
        Dim::Height,
        0.8,
        0.95,
        "ANSI MH2 55 gal drum ~880 mm",
    ),
    (
        &["traffic cone"],
        &[],
        Dim::Height,
        0.3,
        1.0,
        "MUTCD 6F.64: 18-36 in",
    ),
    (
        &["fire hydrant"],
        &[],
        Dim::Height,
        0.5,
        1.1,
        "typical (estimate)",
    ),
    (
        &["garden gnome"],
        &[],
        Dim::Height,
        0.15,
        0.7,
        "typical (estimate)",
    ),
    (
        &["ukulele"],
        &[],
        Dim::Max,
        0.5,
        0.8,
        "soprano-baritone 53-76 cm",
    ),
    (
        &["guitar"],
        &["instrument"],
        Dim::Max,
        0.9,
        1.1,
        "typical full size (estimate)",
    ),
    (
        &["succulent", "cactus"],
        &["plant", "potted_plant", "planter"],
        Dim::Max,
        0.03,
        0.8,
        "potted house succulents (estimate)",
    ),
    (
        &["sapling"],
        &["plant", "potted_plant"],
        Dim::Height,
        0.3,
        3.0,
        "nursery saplings (estimate)",
    ),
    (
        &["commode", "chest of drawers", "dresser"],
        &["cabinet", "shelving", "side_table"],
        Dim::Max,
        0.5,
        2.0,
        "Neufert: case furniture 0.6-1.8 m wide",
    ),
    (
        &["bunk bed"],
        &[],
        Dim::Max,
        1.9,
        2.4,
        "Neufert: beds 1.90-2.10 m long + frame",
    ),
    (
        &["bicycle", "bike"],
        &["vehicle"],
        Dim::Max,
        1.4,
        2.0,
        "typical adult bicycle (estimate)",
    ),
    (
        &["suitcase"],
        &["personal_item", "bag"],
        Dim::Max,
        0.45,
        0.9,
        "IATA cabin 55 cm; checked up to ~80 cm",
    ),
    (
        &["backpack", "rucksack"],
        &["bag", "personal_item"],
        Dim::Max,
        0.3,
        0.7,
        "typical (estimate)",
    ),
    (
        &["shoe", "sneaker", "boot", "slipper", "sandal"],
        &["shoe"],
        Dim::Max,
        0.15,
        0.5,
        "ISO 9407 Mondopoint: feet 0.15-0.32 m; boots up to ~0.5 m tall",
    ),
    (
        &["alarm clock"],
        &[],
        Dim::Max,
        0.06,
        0.25,
        "typical (estimate)",
    ),
    (&["stapler"], &[], Dim::Max, 0.1, 0.35, "typical (estimate)"),
    (
        &["thermos", "vacuum flask"],
        &[],
        Dim::Height,
        0.15,
        0.45,
        "typical (estimate)",
    ),
    (
        &["candlestick", "candle holder"],
        &[],
        Dim::Height,
        0.05,
        0.5,
        "typical (estimate)",
    ),
    (
        &["lantern"],
        &[],
        Dim::Height,
        0.1,
        0.7,
        "typical (estimate)",
    ),
    (
        &["watering can"],
        &[],
        Dim::Max,
        0.25,
        0.7,
        "typical (estimate)",
    ),
    (
        &["bucket"],
        &[],
        Dim::Height,
        0.15,
        0.45,
        "typical (estimate)",
    ),
    (
        &["kettle"],
        &["cookware", "appliance"],
        Dim::Max,
        0.15,
        0.35,
        "typical (estimate)",
    ),
    (
        &["teapot"],
        &["tableware", "cookware"],
        Dim::Max,
        0.12,
        0.35,
        "typical (estimate)",
    ),
    (
        &["frying pan", "frypan", "skillet"],
        &["cookware"],
        Dim::Max,
        0.2,
        0.6,
        "typical incl. handle (estimate)",
    ),
    (
        &["microwave"],
        &["appliance"],
        Dim::Max,
        0.4,
        0.65,
        "typical (estimate)",
    ),
    (
        &["toaster"],
        &["appliance"],
        Dim::Max,
        0.2,
        0.45,
        "typical (estimate)",
    ),
    (
        &["mattress"],
        &["bed"],
        Dim::Max,
        1.8,
        2.25,
        "Neufert: beds 1.90-2.10 m",
    ),
];

/// Inputs to the verdict.
#[derive(Clone, Debug, Default)]
pub struct Inputs<'a> {
    pub category: &'a str,
    pub name: &'a str,
    /// AABB extents (x, y, z), metres.
    pub aabb: [f64; 3],
    /// Connected parts: AABB (lo, hi) each, metres.
    pub parts: &'a [[f64; 6]],
    /// Seller's dimensions, metres (any may be missing).
    pub listing: Option<[Option<f64>; 3]>,
    /// Highest `seat` and `top` surface heights, metres.
    pub seat: Option<f64>,
    pub top: Option<f64>,
}

/// Unit ratios a mis-authored file can be off by: (factor to apply, likely cause).
pub const UNIT_RATIOS: &[(f64, &str)] = &[
    (0.001, "authored in mm"),
    (0.01, "authored in cm"),
    (0.1, "authored in dm (or mm read as cm)"),
    (0.0254, "authored in inches"),
    (1.0 / 2.54, "inches read as cm"),
    (1.0 / 25.4, "inches read as mm"),
    (0.3048, "authored in feet"),
    (10.0, "0.1x (cm read as mm)"),
    (100.0, "0.01x (m read as cm)"),
    (1000.0, "0.001x (m read as mm)"),
    (2.54, "cm read as inches"),
    (25.4, "mm read as inches"),
    (1.0 / 0.3048, "feet read as metres inverted"),
    (39.37, "m read as inches"),
];

fn words(s: &str) -> String {
    let mut out = String::from(" ");
    for c in s.chars() {
        if c.is_alphanumeric() {
            out.extend(c.to_lowercase());
        } else {
            out.push(' ');
        }
    }
    let mut w: Vec<&str> = out.split_whitespace().collect();
    w.dedup();
    format!(" {} ", w.join(" "))
}

/// Words that say the object is not life-size.
const NOT_LIFE_SIZE: &[&str] = &[
    "toy",
    "miniature",
    "mini",
    "model",
    "figurine",
    "figure",
    "statue",
    "ornament",
    "replica",
    "decor",
    "decorative",
    "keychain",
    "magnet",
];

fn noun_evidence(inp: &Inputs, dims: [f64; 3]) -> Option<Evidence> {
    let w = words(inp.name);
    let small = NOT_LIFE_SIZE.iter().any(|t| w.contains(&format!(" {t} ")));
    for (phrases, cats, dim, lo, hi, src) in NOUNS {
        if !cats.is_empty() && !cats.contains(&inp.category) {
            continue;
        }
        let Some(ph) = phrases.iter().find(|p| {
            w.contains(&format!(" {p} ")) || w.contains(&format!(" {p}s ")) || {
                let pl = format!(" {}es ", p);
                w.contains(&pl)
            }
        }) else {
            continue;
        };
        // A toy or model of a thing is not the thing's size (unless the noun is a toy).
        if small && !ph.contains("duck") {
            continue;
        }
        let x = match dim {
            Dim::Height => dims[2],
            Dim::Max => dims.iter().fold(0.0f64, |a, &b| a.max(b)),
        };
        return Some(Evidence {
            kind: "noun".into(),
            what: format!("{} of '{ph}'", dim_word(*dim)),
            measured: x,
            lo: *lo,
            hi: *hi,
            off: off(x, *lo, *hi),
            source: (*src).into(),
        });
    }
    None
}

fn dim_word(d: Dim) -> &'static str {
    match d {
        Dim::Height => "height",
        Dim::Max => "largest extent",
    }
}

/// Sizes printed in a name, metres: each number with a length unit, and `A x B x C unit`.
pub fn name_sizes(name: &str) -> Vec<f64> {
    let low = name.to_lowercase().replace(['(', ')', ',', ';'], " ");
    let low = low.replace('"', " inch ").replace('”', " inch ");
    let toks: Vec<&str> = low.split_whitespace().collect();
    let unit = |t: &str| -> Option<f64> {
        match t.trim_end_matches('.') {
            "inch" | "inches" | "in" => Some(0.0254),
            "cm" => Some(0.01),
            "mm" => Some(0.001),
            "ft" | "feet" | "foot" => Some(0.3048),
            "m" | "meter" | "meters" | "metre" | "metres" => Some(1.0),
            _ => None,
        }
    };
    fn num(t: &str) -> Option<(f64, &str)> {
        let end = t
            .find(|c: char| !(c.is_ascii_digit() || c == '.'))
            .unwrap_or(t.len());
        let v: f64 = t[..end].parse().ok()?;
        Some((v, &t[end..]))
    }
    let mut out = Vec::new();
    let mut pending: Vec<f64> = Vec::new();
    let mut i = 0;
    while i < toks.len() {
        let t = toks[i].trim_start_matches('-');
        if let Some((v, rest)) = num(t) {
            let rest = rest.trim_start_matches('-');
            // "9-inch", "9in", "9 inch"; "40 x 160 x 76.5 cm"; "in" alone only after a number
            // and not before another number ("12 in 1").
            let u = if !rest.is_empty() {
                unit(rest)
            } else {
                toks.get(i + 1).and_then(|n| {
                    let n = n.trim_start_matches('-');
                    let next_is_num = toks.get(i + 2).is_some_and(|m| num(m).is_some());
                    if (n == "in" || n == "in.") && next_is_num {
                        None
                    } else {
                        unit(n)
                    }
                })
            };
            pending.push(v);
            if let Some(k) = u {
                out.extend(pending.drain(..).map(|p| p * k));
            } else if toks.get(i + 1).is_some_and(|n| *n == "x" || *n == "by") {
                i += 2;
                continue;
            } else {
                pending.clear();
            }
        } else {
            pending.clear();
        }
        i += 1;
    }
    out.retain(|v| *v > 0.005 && *v < 50.0);
    out
}

/// Sorted dims agree with a stated triple (or with any stated single size).
fn stated_off(dims: [f64; 3], stated: &[f64]) -> f64 {
    let mut d = dims;
    d.sort_by(|a, b| b.total_cmp(a));
    if stated.len() >= 2 {
        let mut s: Vec<f64> = stated.to_vec();
        s.sort_by(|a, b| b.total_cmp(a));
        // Largest stated vs largest measured, then the rest pairwise (missing → skip).
        s.iter()
            .zip(d.iter())
            .map(|(a, b)| {
                let r = b / a;
                if r >= 1.0 {
                    r
                } else {
                    1.0 / r
                }
            })
            .fold(1.0, f64::max)
    } else if let Some(s) = stated.first() {
        // A single printed size names one dimension: the closest one.
        d.iter()
            .map(|b| {
                let r = b / s;
                if r >= 1.0 {
                    r
                } else {
                    1.0 / r
                }
            })
            .fold(f64::MAX, f64::min)
    } else {
        1.0
    }
}

/// Tolerance for stated sizes (listing, name): within ×1.3 agrees.
const STATED_TOL: f64 = 1.3;

/// Whether the file holds a set of separate similar objects; returns the largest part's
/// extents when it does.
pub fn set_part(parts: &[[f64; 6]], aabb: [f64; 3]) -> Option<[f64; 3]> {
    let ext = |p: &[f64; 6]| [p[3] - p[0], p[4] - p[1], p[5] - p[2]];
    let mx = |e: [f64; 3]| e[0].max(e[1]).max(e[2]);
    let mut ps: Vec<&[f64; 6]> = parts.iter().collect();
    ps.sort_by(|a, b| mx(ext(b)).total_cmp(&mx(ext(a))));
    let (a, b) = (ps.first()?, ps.get(1)?);
    let (la, lb) = (mx(ext(a)), mx(ext(b)));
    let whole = mx(aabb);
    let ov = |a: &[f64; 6], b: &[f64; 6]| {
        let x = (a[3].min(b[3]) - a[0].max(b[0])).max(0.0);
        let y = (a[4].min(b[4]) - a[1].max(b[1])).max(0.0);
        let aa = ((a[3] - a[0]) * (a[4] - a[1])).max(1e-12);
        let ab = ((b[3] - b[0]) * (b[4] - b[1])).max(1e-12);
        x * y / aa.min(ab)
    };
    (lb >= 0.6 * la && la <= 0.7 * whole && ov(a, b) <= 0.25).then(|| ext(a))
}

fn category_evidence(category: &str, dims: [f64; 3]) -> Option<(Evidence, Option<(f64, f64)>)> {
    let cited = priors::prior(category).filter(|p| !p.source.contains("RET"));
    let peer = priors::category_prior(category).and_then(|c| c.size_ref.clone());
    let core = peer.as_ref().filter(|r| r.n >= 5).map(|r| {
        (
            (r.log_median - r.sigma).exp(),
            (r.log_median + r.sigma).exp(),
        )
    });
    let pick = |d: Dim| match d {
        Dim::Height => dims[2],
        Dim::Max => dims.iter().fold(0.0f64, |a, &b| a.max(b)),
    };
    if let Some(p) = cited {
        let x = pick(p.dim);
        return Some((
            Evidence {
                kind: "category".into(),
                what: format!("{} of a {category}", dim_word(p.dim)),
                measured: x,
                lo: p.lo,
                hi: p.hi,
                off: off(x, p.lo, p.hi),
                source: p.source.into(),
            },
            core.or(Some((p.lo, p.hi))),
        ));
    }
    let r = peer.filter(|r| r.n >= 5)?;
    let d = if r.dim == "height" {
        Dim::Height
    } else {
        Dim::Max
    };
    let x = pick(d);
    let (lo, hi) = (
        (r.log_median - 2.5 * r.sigma).exp(),
        (r.log_median + 2.5 * r.sigma).exp(),
    );
    Some((
        Evidence {
            kind: "category".into(),
            what: format!("{} of a {category}", dim_word(d)),
            measured: x,
            lo,
            hi,
            off: off(x, lo, hi),
            source: format!("library peers, n={} (log-median ± 2.5 sigma)", r.n),
        },
        core,
    ))
}

/// The verdict with its evidence.
pub fn judge(inp: &Inputs) -> priors::ScaleVerdict {
    let set = set_part(inp.parts, inp.aabb);
    let dims = set.unwrap_or(inp.aabb);
    let mut ev: Vec<Evidence> = Vec::new();
    // Listing (skipped for sets: it describes the pack).
    let listing: Vec<f64> = inp
        .listing
        .map(|l| l.iter().flatten().copied().filter(|v| *v > 0.0).collect())
        .unwrap_or_default();
    if set.is_none() && !listing.is_empty() {
        // The largest stated extent against the largest measured (a listing "height" is
        // often a thickness or a cord drop, so only the largest is compared).
        let lmax = listing.iter().fold(0.0f64, |a, &b| a.max(b));
        let mmax = dims.iter().fold(0.0f64, |a, &b| a.max(b));
        ev.push(Evidence {
            kind: "listing".into(),
            what: "largest extent".into(),
            measured: mmax,
            lo: lmax / STATED_TOL,
            hi: lmax * STATED_TOL,
            off: off(mmax, lmax / STATED_TOL, lmax * STATED_TOL),
            source: "seller's listing dimensions".into(),
        });
    }
    let printed = name_sizes(inp.name);
    if !printed.is_empty() {
        let o = stated_off(dims, &printed) / STATED_TOL;
        ev.push(Evidence {
            kind: "name".into(),
            what: format!(
                "printed size {}",
                printed
                    .iter()
                    .map(|v| format!("{v:.3}"))
                    .collect::<Vec<_>>()
                    .join(" x ")
            ),
            measured: dims.iter().fold(0.0f64, |a, &b| a.max(b)),
            lo: printed.iter().fold(f64::MAX, |a, &b| a.min(b)) / STATED_TOL,
            hi: printed.iter().fold(0.0f64, |a, &b| a.max(b)) * STATED_TOL,
            off: o.max(1.0),
            source: "product name".into(),
        });
    }
    if let Some(e) = noun_evidence(inp, dims) {
        ev.push(e);
    }
    let seating = matches!(
        inp.category,
        "chair" | "sofa" | "stool" | "bench" | "ottoman"
    );
    let table = matches!(
        inp.category,
        "dining_table" | "coffee_table" | "side_table" | "desk"
    );
    if let (true, Some(h)) = (seating && set.is_none(), inp.seat) {
        ev.push(Evidence {
            kind: "function".into(),
            what: "seat height".into(),
            measured: h,
            lo: 0.25,
            hi: 0.85,
            off: off(h, 0.25, 0.85),
            source: "EN 1729-1 seat heights 0.26-0.51 m; bar stools to 0.81 m".into(),
        });
    }
    if let (true, Some(h)) = (table && set.is_none(), inp.top) {
        ev.push(Evidence {
            kind: "function".into(),
            what: "table top height".into(),
            measured: h,
            lo: 0.3,
            hi: 1.15,
            off: off(h, 0.3, 1.15),
            source: "Neufert: coffee 0.35-0.45 m, dining 0.72-0.76 m, bar 1.05 m".into(),
        });
    }
    let cat = category_evidence(inp.category, dims);
    if let Some((c, _)) = &cat {
        ev.push(c.clone());
    }
    let specific: Vec<&Evidence> = ev.iter().filter(|e| e.kind != "category").collect();
    let agree = specific.iter().any(|e| e.agrees());
    let off_specific: Vec<&Evidence> = specific
        .iter()
        .copied()
        .filter(|e| e.off > OFF_STRONG)
        .collect();
    let cat_off = cat.as_ref().map_or(1.0, |c| c.0.off);
    let verdict = if !off_specific.is_empty() && !agree {
        "wrong_scale"
    } else if !off_specific.is_empty() {
        "suspect"
    } else if agree {
        "ok"
    } else if specific.is_empty() && cat_off > OFF_CATEGORY {
        "wrong_scale"
    } else if cat_off > OFF_STRONG {
        "suspect"
    } else if cat.is_some() || !specific.is_empty() {
        "ok"
    } else {
        "no_evidence"
    };
    // Factor: a unit ratio that brings every off piece of evidence into agreement.
    let mut likely = None;
    if verdict == "wrong_scale" {
        let fits: Vec<&(f64, &str)> = UNIT_RATIOS
            .iter()
            .filter(|(f, _)| {
                let d = [dims[0] * f, dims[1] * f, dims[2] * f];
                let mx = d[0].max(d[1]).max(d[2]);
                if off_specific.is_empty() {
                    // Category only: inside the category's core.
                    cat.as_ref().and_then(|c| c.1).is_some_and(|(lo, hi)| {
                        let x = match c_dim(&cat) {
                            Dim::Height => d[2],
                            Dim::Max => mx,
                        };
                        x >= lo && x <= hi
                    })
                } else {
                    off_specific.iter().all(|e| match e.kind.as_str() {
                        "listing" => off(mx, e.lo, e.hi) <= 1.0,
                        "name" => stated_off(d, &printed) <= STATED_TOL,
                        "function" => off(e.measured * f, e.lo, e.hi) <= 1.0,
                        _ => {
                            let x = if e.what.starts_with("height") {
                                d[2]
                            } else {
                                mx
                            };
                            off(x, e.lo, e.hi) <= 1.0
                        }
                    })
                }
            })
            .collect();
        if let [one] = fits.as_slice() {
            likely = Some((one.0, one.1.to_string()));
        }
    }
    let lead = off_specific
        .first()
        .copied()
        .or(cat.as_ref().map(|c| &c.0))
        .cloned()
        .unwrap_or_default();
    priors::ScaleVerdict {
        verdict: verdict.into(),
        dim: None,
        measured_m: (lead.measured * 1e5).round() / 1e5,
        lo: lead.lo,
        hi: lead.hi,
        likely_factor: likely,
        source: lead.source.clone(),
        evidence: ev,
        set: set.is_some(),
    }
}

fn c_dim(cat: &Option<(Evidence, Option<(f64, f64)>)>) -> Dim {
    match cat {
        Some((e, _)) if e.what.starts_with("height") => Dim::Height,
        _ => Dim::Max,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_printed_sizes() {
        assert_eq!(
            name_sizes("Chef Style Round Cake Pan, 9 inch Pan"),
            vec![0.2286]
        );
        let v = name_sizes("Chest of 6 Drawers, 40 x 160 x 76.5 cm");
        assert_eq!(v.len(), 3);
        assert!((v[1] - 1.6).abs() < 1e-9);
        assert!(name_sizes("12 in 1 screwdriver").is_empty());
        assert_eq!(name_sizes("9-inch skillet"), vec![0.2286]);
    }

    #[test]
    fn a_set_is_judged_by_its_parts() {
        // Two boots 0.37 m long side by side, 0.89 m across.
        let parts = [
            [-0.445, -0.06, 0.0, -0.075, 0.06, 0.3],
            [0.075, -0.06, 0.0, 0.445, 0.06, 0.3],
        ];
        assert!(set_part(&parts, [0.89, 0.12, 0.3]).is_some());
        // One chair with four small legs is not a set.
        let parts = [
            [-0.3, -0.3, 0.4, 0.3, 0.3, 0.9],
            [-0.3, -0.3, 0.0, -0.25, -0.25, 0.4],
            [0.25, -0.3, 0.0, 0.3, -0.25, 0.4],
        ];
        assert!(set_part(&parts, [0.6, 0.6, 0.9]).is_none());
    }

    #[test]
    fn listing_decides_and_names_a_factor_only_for_a_unit_ratio() {
        // A chair authored in cm: 90 x 60 x 60 "m"; the listing says 0.9 m.
        let v = judge(&Inputs {
            category: "chair",
            name: "Desk chair",
            aabb: [60.0, 60.0, 90.0],
            listing: Some([Some(0.6), Some(0.6), Some(0.9)]),
            ..Inputs::default()
        });
        assert_eq!(v.verdict, "wrong_scale");
        assert_eq!(v.likely_factor.map(|f| f.0), Some(0.01));
        // A sofa filed as a chest of drawers: listing 1.6 m, model 4.68 m — wrong, but no
        // unit ratio makes all three dimensions agree.
        let v = judge(&Inputs {
            category: "cabinet",
            name: "Chest of 6 Drawers, 40 x 160 x 76.5 cm",
            aabb: [4.68, 2.25, 1.86],
            listing: Some([Some(1.6), Some(0.4), Some(0.765)]),
            ..Inputs::default()
        });
        assert_eq!(v.verdict, "wrong_scale");
        assert!(v.likely_factor.is_none(), "{:?}", v.likely_factor);
        // A genuinely large object whose listing agrees stays ok whatever its category says.
        let v = judge(&Inputs {
            category: "chair",
            name: "Oversized lounge chair",
            aabb: [1.6, 1.2, 1.4],
            listing: Some([Some(1.6), None, None]),
            ..Inputs::default()
        });
        assert_eq!(v.verdict, "ok");
    }
}
