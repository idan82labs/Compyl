//! Units: the full table, compound units (`kg/m3`, `m/s2`, `N*m`, `deg/frame`), dimensions,
//! and the conversion to SI that every dimensional number goes through.
//!
//! A unit is written glued to its number (`75cm`, `9.81m/s2`, `12m2`). Atoms are a symbol
//! and an optional integer power (`m2`, `cm3`, `s2`); they combine with `*` and `/` (left to
//! right, no parentheses). Angles are their own dimension (`deg`, `rad`, `turn`, `°`); frames
//! too (`frame`, for `7.5deg/frame`); `%` is a dimensionless 0.01.

use std::fmt;

/// Exponents of the base dimensions: length, mass, time, angle, frame, temperature.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub struct Dim {
    pub l: i8,
    pub m: i8,
    pub t: i8,
    pub a: i8,
    pub f: i8,
    pub k: i8,
}

impl Dim {
    pub const NONE: Dim = Dim {
        l: 0,
        m: 0,
        t: 0,
        a: 0,
        f: 0,
        k: 0,
    };
    pub const LENGTH: Dim = Dim { l: 1, ..Dim::NONE };
    pub const AREA: Dim = Dim { l: 2, ..Dim::NONE };
    pub const VOLUME: Dim = Dim { l: 3, ..Dim::NONE };
    pub const MASS: Dim = Dim { m: 1, ..Dim::NONE };
    pub const TIME: Dim = Dim { t: 1, ..Dim::NONE };
    pub const ANGLE: Dim = Dim { a: 1, ..Dim::NONE };
    pub const ACCEL: Dim = Dim {
        l: 1,
        t: -2,
        ..Dim::NONE
    };
    pub const DENSITY: Dim = Dim {
        l: -3,
        m: 1,
        ..Dim::NONE
    };
    pub const SPEED: Dim = Dim {
        l: 1,
        t: -1,
        ..Dim::NONE
    };
    pub const FORCE: Dim = Dim {
        l: 1,
        m: 1,
        t: -2,
        ..Dim::NONE
    };
    pub const TEMP: Dim = Dim { k: 1, ..Dim::NONE };

    fn add(self, o: Dim, sign: i8) -> Dim {
        Dim {
            l: self.l + sign * o.l,
            m: self.m + sign * o.m,
            t: self.t + sign * o.t,
            a: self.a + sign * o.a,
            f: self.f + sign * o.f,
            k: self.k + sign * o.k,
        }
    }

    fn pow(self, p: i8) -> Dim {
        Dim {
            l: self.l * p,
            m: self.m * p,
            t: self.t * p,
            a: self.a * p,
            f: self.f * p,
            k: self.k * p,
        }
    }

    /// A word for the dimension (`length`, `mass`, `acceleration`, ...).
    pub fn word(self) -> String {
        for (d, w) in NAMED {
            if *d == self {
                return (*w).to_string();
            }
        }
        format!("{self}")
    }

    /// Units an agent would write for this dimension, most common first.
    pub fn examples(self) -> &'static [&'static str] {
        for (d, ex) in EXAMPLES {
            if *d == self {
                return ex;
            }
        }
        &[]
    }
}

const NAMED: &[(Dim, &str)] = &[
    (Dim::NONE, "number"),
    (Dim::LENGTH, "length"),
    (Dim::AREA, "area"),
    (Dim::VOLUME, "volume"),
    (Dim::MASS, "mass"),
    (Dim::TIME, "time"),
    (Dim::ANGLE, "angle"),
    (Dim::ACCEL, "acceleration"),
    (Dim::DENSITY, "density"),
    (Dim::SPEED, "speed"),
    (Dim::FORCE, "force"),
    (Dim::TEMP, "temperature"),
];

const EXAMPLES: &[(Dim, &[&str])] = &[
    (Dim::LENGTH, &["mm", "cm", "m"]),
    (Dim::AREA, &["m2", "cm2"]),
    (Dim::VOLUME, &["l", "m3"]),
    (Dim::MASS, &["kg", "g"]),
    (Dim::TIME, &["s", "ms"]),
    (Dim::ANGLE, &["deg"]),
    (Dim::ACCEL, &["m/s2"]),
    (Dim::DENSITY, &["kg/m3"]),
    (Dim::SPEED, &["m/s"]),
    (Dim::FORCE, &["N"]),
    (Dim::TEMP, &["K"]),
];

impl fmt::Display for Dim {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let parts = [
            ("L", self.l),
            ("M", self.m),
            ("T", self.t),
            ("A", self.a),
            ("F", self.f),
            ("K", self.k),
        ];
        let s: Vec<String> = parts
            .iter()
            .filter(|p| p.1 != 0)
            .map(|(n, e)| {
                if *e == 1 {
                    (*n).into()
                } else {
                    format!("{n}{e}")
                }
            })
            .collect();
        if s.is_empty() {
            write!(f, "1")
        } else {
            write!(f, "{}", s.join("·"))
        }
    }
}

/// One unit symbol: scale to SI and dimension. Temperature offsets (°C) are not units here:
/// `K` only (an offset unit cannot be compounded).
pub const ATOMS: &[(&str, f64, Dim)] = &[
    // length
    ("m", 1.0, Dim::LENGTH),
    ("cm", 0.01, Dim::LENGTH),
    ("mm", 0.001, Dim::LENGTH),
    ("um", 1e-6, Dim::LENGTH),
    ("km", 1000.0, Dim::LENGTH),
    ("in", 0.0254, Dim::LENGTH),
    ("ft", 0.3048, Dim::LENGTH),
    // mass
    ("kg", 1.0, Dim::MASS),
    ("g", 0.001, Dim::MASS),
    ("mg", 1e-6, Dim::MASS),
    ("t", 1000.0, Dim::MASS),
    ("lb", 0.453_592_37, Dim::MASS),
    // time
    ("s", 1.0, Dim::TIME),
    ("ms", 0.001, Dim::TIME),
    ("min", 60.0, Dim::TIME),
    ("h", 3600.0, Dim::TIME),
    // angle
    ("deg", std::f64::consts::PI / 180.0, Dim::ANGLE),
    ("°", std::f64::consts::PI / 180.0, Dim::ANGLE),
    ("rad", 1.0, Dim::ANGLE),
    ("turn", std::f64::consts::TAU, Dim::ANGLE),
    // frame (animation time step)
    ("frame", 1.0, Dim { f: 1, ..Dim::NONE }),
    // volume
    ("l", 0.001, Dim::VOLUME),
    ("ml", 1e-6, Dim::VOLUME),
    // derived
    ("N", 1.0, Dim::FORCE),
    ("kN", 1000.0, Dim::FORCE),
    (
        "Nm",
        1.0,
        Dim {
            l: 2,
            m: 1,
            t: -2,
            ..Dim::NONE
        },
    ),
    (
        "J",
        1.0,
        Dim {
            l: 2,
            m: 1,
            t: -2,
            ..Dim::NONE
        },
    ),
    (
        "W",
        1.0,
        Dim {
            l: 2,
            m: 1,
            t: -3,
            ..Dim::NONE
        },
    ),
    (
        "Pa",
        1.0,
        Dim {
            l: -1,
            m: 1,
            t: -2,
            ..Dim::NONE
        },
    ),
    (
        "kPa",
        1e3,
        Dim {
            l: -1,
            m: 1,
            t: -2,
            ..Dim::NONE
        },
    ),
    (
        "MPa",
        1e6,
        Dim {
            l: -1,
            m: 1,
            t: -2,
            ..Dim::NONE
        },
    ),
    (
        "bar",
        1e5,
        Dim {
            l: -1,
            m: 1,
            t: -2,
            ..Dim::NONE
        },
    ),
    ("Hz", 1.0, Dim { t: -1, ..Dim::NONE }),
    (
        "rpm",
        std::f64::consts::TAU / 60.0,
        Dim {
            a: 1,
            t: -1,
            ..Dim::NONE
        },
    ),
    ("K", 1.0, Dim::TEMP),
    ("%", 0.01, Dim::NONE),
];

/// A parsed unit: scale to SI and dimension.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Unit {
    pub scale: f64,
    pub dim: Dim,
}

fn atom(s: &str) -> Option<Unit> {
    // `m2`, `cm3`, `s2`: symbol + integer power.
    let t = s.trim_end_matches(|c: char| c.is_ascii_digit());
    let p: i8 = if t.len() < s.len() {
        s[t.len()..].parse().ok()?
    } else {
        1
    };
    if p == 0 || p > 4 {
        return None;
    }
    let (_, k, d) = ATOMS.iter().find(|a| a.0 == t)?;
    Some(Unit {
        scale: k.powi(i32::from(p)),
        dim: d.pow(p),
    })
}

impl Unit {
    /// `x` in this unit, in SI. Sub-unit scales divide by their exact inverse
    /// (`350g` → `350 / 1000` = 0.35 exactly, not `350 × 0.001`).
    pub fn si(&self, x: f64) -> f64 {
        if self.scale < 1.0 {
            let inv = 1.0 / self.scale;
            if (inv - inv.round()).abs() < 1e-9 * inv {
                return x / inv.round();
            }
        }
        x * self.scale
    }
}

/// Parses a unit text (`cm`, `kg/m3`, `m/s2`, `N*m`, `deg/frame`, `%`).
pub fn parse(s: &str) -> Option<Unit> {
    if s.is_empty() {
        return None;
    }
    let mut u = Unit {
        scale: 1.0,
        dim: Dim::NONE,
    };
    let mut sign = 1i8;
    let mut cur = String::new();
    let mut first = true;
    let push = |u: &mut Unit, cur: &str, sign: i8| -> Option<()> {
        let a = atom(cur)?;
        if sign > 0 {
            u.scale *= a.scale;
        } else {
            u.scale /= a.scale;
        }
        u.dim = u.dim.add(a.dim, sign);
        Some(())
    };
    for c in s.chars() {
        if c == '/' || c == '*' {
            if cur.is_empty() {
                return None;
            }
            push(&mut u, &cur, sign)?;
            cur.clear();
            sign = if c == '/' { -1 } else { 1 };
            first = false;
        } else {
            cur.push(c);
        }
    }
    if cur.is_empty() {
        return None;
    }
    let _ = first;
    push(&mut u, &cur, sign)?;
    Some(u)
}

/// Whether a character can continue a unit glued to a number.
pub fn unit_char(c: char) -> bool {
    c.is_ascii_alphanumeric() || matches!(c, '/' | '*' | '°' | '%')
}

/// Nearest unit symbols to a mistyped one: edit distance first, then the longest common
/// prefix (`cms` → `cm`, not `m` or `ms`).
pub fn nearest(u: &str) -> Vec<String> {
    let mut v: Vec<(i64, usize, &str)> = ATOMS
        .iter()
        .enumerate()
        .map(|(k, a)| {
            let d = crate::surface::names::distance(u, a.0) as i64;
            let pre = u
                .chars()
                .zip(a.0.chars())
                .take_while(|(x, y)| x == y)
                .count() as i64;
            (d * 10 - pre, k, a.0)
        })
        .filter(|x| x.0 < 20)
        .collect();
    v.sort();
    v.into_iter().take(3).map(|x| x.2.to_string()).collect()
}

/// A unit repair that passes the confidence test: exactly one unit symbol at the smallest
/// edit distance (counting a swap of two letters as one edit), at most 1. `90mc` is as near
/// to `m` as to `cm`, so it is listed, not fixed.
pub fn confident(u: &str) -> Option<&'static str> {
    // A plural of a unit (`cms`, `kgs`, `degs`) is that unit.
    if let Some(b) = u.strip_suffix('s') {
        if let Some(a) = ATOMS.iter().find(|a| a.0 == b) {
            return Some(a.0);
        }
    }
    let mut best: Vec<&'static str> = Vec::new();
    let mut bd = usize::MAX;
    for a in ATOMS {
        let d = super::errors::osa(u, a.0);
        if d < bd {
            bd = d;
            best = vec![a.0];
        } else if d == bd && !best.contains(&a.0) {
            best.push(a.0);
        }
    }
    (bd == 1 && best.len() == 1).then(|| best[0])
}

/// `a length`, `an angle`.
pub fn article(w: &str) -> String {
    let an = w.starts_with(['a', 'e', 'i', 'o', 'u']);
    format!("{} {w}", if an { "an" } else { "a" })
}

/// Every unit symbol (for suggestions).
pub fn symbols() -> impl Iterator<Item = &'static str> {
    ATOMS.iter().map(|a| a.0)
}

/// For a unitless number given where `dim` is expected: the unit that makes the value
/// closest (in ratio) to `typical` (SI), among the common units of the dimension. With no
/// typical value the first common unit is taken.
pub fn guess_unit(x: f64, dim: Dim, typical: Option<f64>) -> Option<&'static str> {
    let ex = dim.examples();
    let first = ex.first().copied()?;
    let Some(t) = typical.filter(|t| *t > 0.0 && t.is_finite()) else {
        return Some(first);
    };
    let x = x.abs();
    if x == 0.0 {
        return Some(first);
    }
    ex.iter()
        .copied()
        .filter_map(|u| parse(u).map(|p| (u, (x * p.scale / t).ln().abs())))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|p| p.0)
}

/// Prints a SI value in the unit of `dim` that gives the shortest exact number (integers
/// first: `750mm` over `0.75m`), used by replies and by generated statements.
pub fn print_si(x: f64, dim: Dim) -> String {
    let cands: &[&str] = match dim {
        d if d == Dim::LENGTH => &["mm", "cm", "m"],
        d if d == Dim::MASS => &["g", "kg"],
        d if d == Dim::ANGLE => &["deg"],
        d if d == Dim::NONE => &[""],
        _ => &[],
    };
    if cands.is_empty() {
        let u = dim.examples().first().copied().unwrap_or("");
        let k = parse(u).map_or(1.0, |p| p.scale);
        return format!("{}{u}", num(x / k));
    }
    let mut best: Option<String> = None;
    for u in cands.iter().rev() {
        let k = if u.is_empty() {
            1.0
        } else {
            parse(u).map_or(1.0, |p| p.scale)
        };
        let v = x / k;
        let r = (v * 1e6).round() / 1e6;
        let s = format!("{}{u}", num(r));
        let exact_int = (v - v.round()).abs() < 1e-9 * v.abs().max(1.0);
        if exact_int && v.abs() < 100_000.0 {
            // Prefer the largest unit with an integer value (iterating large → small).
            return format!("{}{u}", num(v.round()));
        }
        if best.as_ref().is_none_or(|b| s.len() < b.len()) {
            best = Some(s);
        }
    }
    best.unwrap_or_else(|| num(x))
}

/// Shortest round-trip text of a number (`0.75`, `12`, `-3.5`, `1e-7`).
pub fn num(x: f64) -> String {
    if x == 0.0 {
        return "0".into();
    }
    let s = format!("{x}");
    if s.contains('e') || s.len() <= 12 {
        return s;
    }
    let r = format!("{x:e}");
    if r.len() < s.len() {
        r
    } else {
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compounds() {
        let a = parse("m/s2").expect("unit");
        assert_eq!(a.dim, Dim::ACCEL);
        let d = parse("kg/m3").expect("unit");
        assert_eq!(d.dim, Dim::DENSITY);
        let g = parse("g/cm3").expect("unit");
        assert!((g.scale - 1000.0).abs() < 1e-9);
        assert_eq!(parse("m2").expect("unit").dim, Dim::AREA);
        assert_eq!(parse("N*m").expect("unit").dim, parse("Nm").expect("u").dim);
        assert_eq!(
            parse("deg/frame").expect("unit").dim,
            Dim {
                a: 1,
                f: -1,
                ..Dim::NONE
            }
        );
        assert!(parse("m/").is_none());
        assert!(parse("xyz").is_none());
        assert_eq!(parse("%").expect("unit").dim, Dim::NONE);
    }

    #[test]
    fn printing() {
        assert_eq!(print_si(0.75, Dim::LENGTH), "75cm");
        assert_eq!(print_si(2.0, Dim::LENGTH), "2m");
        assert_eq!(print_si(0.0125, Dim::LENGTH), "1.25cm");
        assert_eq!(print_si(1.5, Dim::MASS), "1500g");
        assert_eq!(guess_unit(75.0, Dim::LENGTH, Some(0.75)), Some("cm"));
        assert_eq!(guess_unit(750.0, Dim::LENGTH, Some(0.75)), Some("mm"));
        assert_eq!(guess_unit(0.8, Dim::LENGTH, Some(0.75)), Some("m"));
    }
}
