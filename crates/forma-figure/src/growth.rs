//! Paediatric anthropometry: CDC 2000 growth charts (Kuczmarski et al. 2002, US public
//! domain), LMS tables of stature (recumbent length under 2 years) and weight for age, by sex.
//!
//! A value at z-score `z` is `M·(1 + L·S·z)^(1/L)` (Cole 1990), with L, M, S interpolated
//! linearly in age between the table's half-month rows. The tables are read from
//! `<assets>/cdc2000/` (fetched with checksums by `bench/world/figures/fetch_assets.sh`).

use std::path::Path;

use crate::{FigError, Result};

#[derive(Clone, Copy, Debug, PartialEq)]
struct Row {
    male: bool,
    months: f64,
    l: f64,
    m: f64,
    s: f64,
}

/// The four LMS tables.
#[derive(Clone, Debug, PartialEq)]
pub struct Growth {
    stature: Vec<Row>,
    weight: Vec<Row>,
    length_inf: Vec<Row>,
    weight_inf: Vec<Row>,
}

fn parse(text: &str, name: &str) -> Result<Vec<Row>> {
    let mut out = Vec::new();
    for line in text.lines().skip(1) {
        let f: Vec<&str> = line.split(',').map(str::trim).collect();
        if f.len() < 5 || f[0].is_empty() || f[0].starts_with("Sex") {
            continue;
        }
        let num = |i: usize| {
            f[i].parse::<f64>()
                .map_err(|_| FigError::Assets(format!("{name}: bad number '{}'", f[i])))
        };
        out.push(Row {
            male: num(0)? == 1.0,
            months: num(1)?,
            l: num(2)?,
            m: num(3)?,
            s: num(4)?,
        });
    }
    if out.is_empty() {
        return Err(FigError::Assets(format!("{name}: no rows")));
    }
    Ok(out)
}

impl Growth {
    pub fn load(dir: &Path) -> Result<Growth> {
        let read = |n: &str| {
            let p = dir.join(n);
            std::fs::read_to_string(&p).map_err(|e| {
                FigError::Assets(format!(
                    "{}: {e}; run bench/world/figures/fetch_assets.sh",
                    p.display()
                ))
            })
        };
        Ok(Growth {
            stature: parse(&read("statage.csv")?, "statage.csv")?,
            weight: parse(&read("wtage.csv")?, "wtage.csv")?,
            length_inf: parse(&read("lenageinf.csv")?, "lenageinf.csv")?,
            weight_inf: parse(&read("wtageinf.csv")?, "wtageinf.csv")?,
        })
    }

    fn lms(rows: &[Row], male: bool, months: f64) -> Option<(f64, f64, f64)> {
        let r: Vec<&Row> = rows.iter().filter(|r| r.male == male).collect();
        let first = r.first()?;
        let last = r.last()?;
        let t = months.clamp(first.months, last.months);
        let i = r.partition_point(|x| x.months <= t).clamp(1, r.len() - 1);
        let (a, b) = (r[i - 1], r[i]);
        let w = if b.months > a.months {
            (t - a.months) / (b.months - a.months)
        } else {
            0.0
        };
        let lerp = |x: f64, y: f64| x + (y - x) * w;
        Some((lerp(a.l, b.l), lerp(a.m, b.m), lerp(a.s, b.s)))
    }

    fn value((l, m, s): (f64, f64, f64), z: f64) -> f64 {
        if l.abs() < 1e-9 {
            m * (s * z).exp()
        } else {
            m * (1.0 + l * s * z).max(1e-6).powf(1.0 / l)
        }
    }

    /// Stature (metres) at `age` years and z-score `z`; under 2 years the recumbent length.
    pub fn stature(&self, male: bool, age: f64, z: f64) -> Option<f64> {
        let mo = age * 12.0;
        let t = if mo < 24.0 {
            &self.length_inf
        } else {
            &self.stature
        };
        Growth::lms(t, male, mo).map(|x| Growth::value(x, z) / 100.0)
    }

    /// Weight (kg) at `age` years and z-score `z`.
    pub fn weight(&self, male: bool, age: f64, z: f64) -> Option<f64> {
        let mo = age * 12.0;
        let t = if mo < 24.0 {
            &self.weight_inf
        } else {
            &self.weight
        };
        Growth::lms(t, male, mo).map(|x| Growth::value(x, z))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lms_value_and_interpolation() {
        let text = "Sex,Agemos,L,M,S\n1,24,1,80,0.05\n1,25,1,82,0.05\n2,24,1,79,0.05\n";
        let rows = parse(text, "t").expect("rows");
        let (l, m, s) = Growth::lms(&rows, true, 24.5).expect("lms");
        assert!((m - 81.0).abs() < 1e-12 && (l - 1.0).abs() < 1e-12);
        // L = 1: value = M (1 + S z).
        assert!((Growth::value((l, m, s), 2.0) - 81.0 * 1.1).abs() < 1e-9);
        assert!((Growth::value((0.0, 80.0, 0.1), 1.0) - 80.0 * 0.1f64.exp()).abs() < 1e-9);
    }
}
