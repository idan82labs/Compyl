//! Did-you-mean for unknown names.

fn lower(s: &str) -> Vec<char> {
    s.chars().flat_map(char::to_lowercase).collect()
}

/// Levenshtein distance over lower-cased characters.
pub fn distance(a: &str, b: &str) -> usize {
    let (a, b) = (lower(a), lower(b));
    let mut prev: Vec<usize> = (0..=b.len()).collect();
    let mut cur = vec![0; b.len() + 1];
    for i in 1..=a.len() {
        cur[0] = i;
        for j in 1..=b.len() {
            let sub = prev[j - 1] + usize::from(a[i - 1] != b[j - 1]);
            cur[j] = sub.min(prev[j] + 1).min(cur[j - 1] + 1);
        }
        std::mem::swap(&mut prev, &mut cur);
    }
    prev[b.len()]
}

/// Up to three candidates closest to `name`: case-insensitive equality first, then
/// substring matches, then edit distance within `max(2, len/3)`. Ties keep the order of
/// `candidates`, so the result is deterministic.
pub fn suggest<'a>(name: &str, candidates: impl IntoIterator<Item = &'a str>) -> Vec<String> {
    let ln: String = lower(name).into_iter().collect();
    let limit = (name.chars().count() / 3).max(2);
    let mut scored: Vec<(usize, usize, &str)> = Vec::new();
    for (k, c) in candidates.into_iter().enumerate() {
        let lc: String = lower(c).into_iter().collect();
        let score = if lc == ln {
            0
        } else if ln.len() >= 3 && (lc.contains(&ln) || ln.contains(&lc)) {
            1
        } else {
            let d = distance(name, c);
            if d > limit {
                continue;
            }
            1 + d
        };
        scored.push((score, k, c));
    }
    scored.sort();
    scored
        .into_iter()
        .take(3)
        .map(|s| s.2.to_string())
        .collect()
}

/// `" (did you mean a, b?)"` or `""`.
pub fn hint<'a>(name: &str, candidates: impl IntoIterator<Item = &'a str>) -> String {
    let s = suggest(name, candidates);
    if s.is_empty() {
        String::new()
    } else {
        format!(" (did you mean {}?)", s.join(", "))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn suggestions() {
        let c = ["mug", "table", "Cube.001", "mug_large"];
        assert_eq!(suggest("mugg", c), vec!["mug"]);
        assert_eq!(suggest("Table", c), vec!["table"]);
        assert_eq!(suggest("cube", c), vec!["Cube.001"]);
        assert!(suggest("zzzzzz", c).is_empty());
    }
}
