//! Number formatting and provenance marks shared by every query reply.

use crate::math::V3;

/// How a number was obtained (`docs/world/expect.md` §2).
#[derive(Clone, Debug, PartialEq)]
pub enum Prov {
    /// Closed form on exact geometry.
    Exact,
    /// Sampled; the true value is within `err` (same unit as the value).
    Sampled { err: f64, unit: &'static str },
    /// A model or an assumption; `why` is a short reason.
    Est(&'static str),
}

impl Prov {
    pub fn tag(&self) -> String {
        match self {
            Prov::Exact => "exact".into(),
            Prov::Sampled { err, unit } => match *unit {
                "m" => format!("±{} sampled", len(*err)),
                "%" => format!("±{}% sampled", trim(*err, 1)),
                "deg" => format!("±{}deg sampled", trim(*err, 2)),
                u => format!("±{} {u} sampled", trim(*err, 3)),
            },
            Prov::Est(w) => format!("est ({w})"),
        }
    }
    /// The weaker of two provenances.
    pub fn and(self, o: Prov) -> Prov {
        match (self, o) {
            (Prov::Est(w), _) | (_, Prov::Est(w)) => Prov::Est(w),
            (Prov::Sampled { err: a, unit }, Prov::Sampled { err: b, .. }) => Prov::Sampled {
                err: a.max(b),
                unit,
            },
            (s @ Prov::Sampled { .. }, Prov::Exact) | (Prov::Exact, s @ Prov::Sampled { .. }) => s,
            (Prov::Exact, Prov::Exact) => Prov::Exact,
        }
    }
    pub fn is_exact(&self) -> bool {
        matches!(self, Prov::Exact)
    }
}

/// Fixed decimals without trailing zeros (`1.50` → `1.5`, `2.00` → `2`).
pub fn trim(x: f64, dec: usize) -> String {
    let x = if x.abs() < 0.5 * 10f64.powi(-(dec as i32)) {
        0.0
    } else {
        x
    };
    let s = format!("{x:.dec$}");
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        s
    }
}

/// A length with its unit: millimetres below 0.1 m, metres above.
pub fn len(x: f64) -> String {
    let a = x.abs();
    if a < 0.001 {
        format!("{} mm", trim(x * 1000.0, 3))
    } else if a < 0.1 {
        format!("{} mm", trim(x * 1000.0, 1))
    } else {
        format!("{} m", trim(x, 3))
    }
}

/// Compact length for statements (`8.4mm`, `0.42m`).
pub fn len_stmt(x: f64) -> String {
    len(x).replace(' ', "")
}

pub fn deg(rad: f64) -> String {
    format!("{}deg", trim(rad.to_degrees(), 2))
}

pub fn kg(m: f64) -> String {
    if m < 1.0 {
        format!("{} kg", trim(m, 3))
    } else {
        format!("{} kg", trim(m, 2))
    }
}

pub fn pct(x: f64) -> String {
    format!("{}%", trim(x * 100.0, 1))
}

/// A point or vector in metres: `(1.2,0.43,0)`.
pub fn pt(v: V3) -> String {
    format!("({},{},{})", trim(v.x, 3), trim(v.y, 3), trim(v.z, 3))
}

/// A displacement for a `move ... by` statement (metres).
pub fn by(v: V3) -> String {
    format!("({},{},{})", trim(v.x, 4), trim(v.y, 4), trim(v.z, 4))
}

/// Parses a number with an optional unit to SI (m, kg, rad, fraction for %).
pub fn num_unit(s: &str) -> Option<f64> {
    let s = s.trim();
    let split = s
        .find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-' || c == '+' || c == 'e'))
        .unwrap_or(s.len());
    // `e` inside a unit (`deg`) must not be eaten: retry at the first letter that is not an
    // exponent followed by a digit.
    let (n, u) = {
        let mut k = split;
        if let Some(i) = s.find(|c: char| c.is_ascii_alphabetic() || c == '%') {
            let is_exp = s[i..].starts_with('e')
                && s[i + 1..]
                    .chars()
                    .next()
                    .is_some_and(|c| c.is_ascii_digit() || c == '-');
            if !is_exp {
                k = i;
            }
        }
        (&s[..k], s[k..].trim())
    };
    let v: f64 = n.parse().ok()?;
    let f = match u {
        "" | "m" => 1.0,
        "mm" => 1e-3,
        "cm" => 1e-2,
        "km" => 1e3,
        "kg" => 1.0,
        "g" => 1e-3,
        "t" => 1e3,
        "deg" | "°" => std::f64::consts::PI / 180.0,
        "rad" => 1.0,
        "%" => 0.01,
        "m2" => 1.0,
        "m3" => 1.0,
        "s" => 1.0,
        _ => return None,
    };
    Some(v * f)
}

/// Parses `(x,y,z)` with optional units.
pub fn vec3(s: &str) -> Option<V3> {
    let t = s.trim().strip_prefix('(')?.strip_suffix(')')?;
    let v: Vec<f64> = t.split(',').map(num_unit).collect::<Option<Vec<f64>>>()?;
    (v.len() == 3).then(|| V3::new(v[0], v[1], v[2]))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn formats() {
        assert_eq!(len(0.0012), "1.2 mm");
        assert_eq!(len(0.42), "0.42 m");
        assert_eq!(len(0.0003), "0.3 mm");
        assert!((num_unit("8.4mm").expect("mm") - 0.0084).abs() < 1e-15);
        assert_eq!(num_unit("30%"), Some(0.3));
        assert!((num_unit("90deg").expect("deg") - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert_eq!(num_unit("1e-3"), Some(0.001));
        assert_eq!(num_unit("40kg"), Some(40.0));
        assert_eq!(vec3("(1, 2cm, 3mm)"), Some(V3::new(1.0, 0.02, 0.003)));
        assert_eq!(trim(2.0, 2), "2");
    }
}
