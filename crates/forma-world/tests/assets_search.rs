//! Catalogue search: ranking, filters, and the reply budget property.

mod assets_common;

use assets_common::*;
use forma_world::assets::catalog::{self, Catalog, Entry, BUDGET};
use forma_world::rng::Rng;

#[test]
fn search_ranks_by_words_and_filters_hard() {
    let f = ingested("search_rank");
    let cat = Catalog::load(&f.lib).expect("catalog");
    let q = catalog::parse("\"dining table\"").expect("parse");
    let hits = cat.search(&q);
    assert_eq!(cat.entries[hits[0].0].id, "syn_table");
    let q = catalog::parse("\"table\" where height>1m").expect("parse");
    assert!(cat.search(&q).is_empty());
    let q = catalog::parse("where capacity>0.1l").expect("parse");
    let ids: Vec<&str> = cat
        .search(&q)
        .iter()
        .map(|(i, _)| cat.entries[*i].id.as_str())
        .collect();
    assert_eq!(ids, vec!["syn_cup"]);
    let q = catalog::parse("bookcase where has=shelf").expect("parse");
    assert_eq!(cat.entries[cat.search(&q)[0].0].id, "syn_shelf");
}

fn synthetic(n: usize, seed: u64) -> Vec<Entry> {
    let mut r = Rng::new(seed);
    let words = [
        "chair", "office", "oak", "lamp", "brass", "vintage", "kitchen", "mug", "x",
    ];
    (0..n)
        .map(|i| Entry {
            alias: String::new(),
            id: format!(
                "src_{i:05}_{}",
                "long_identifier_part".repeat(r.next_u64() as usize % 3)
            ),
            name: (0..4)
                .map(|_| words[r.next_u64() as usize % words.len()])
                .collect::<Vec<_>>()
                .join(" "),
            category: ["chair", "lamp", "tableware", "desk"][i % 4].into(),
            source: "polyhaven".into(),
            tags: vec!["oak".into(), "office".into()],
            obb: [
                r.range(0.01, 30.0),
                r.range(0.01, 30.0),
                r.range(0.01, 30.0),
            ],
            size: 30.0,
            mass: r.range(0.0, 99999.0),
            volume_l: 1.0,
            capacity_l: if i % 3 == 0 {
                r.range(0.0, 9999.0)
            } else {
                0.0
            },
            tris: r.next_u64() as usize % 10_000_000,
            poses: 12,
            default_stable: true,
            surfaces: vec![("shelf_12".into(), 1.23), ("seat".into(), 0.45)],
            grasp: true,
            scale: "ok".into(),
            patches: Vec::new(),
        })
        .collect()
}

#[test]
fn no_reply_over_budget() {
    let cat = Catalog::new(synthetic(400, 3));
    let mut r = Rng::new(11);
    let pieces = [
        "chair",
        "office chair",
        "\"vintage brass lamp\"",
        "mug where capacity>1l",
        "where height<1.2m and mass<20kg",
        "oak where size>0.5m limit=5",
        "x x x x x x x x",
        "\"a very long query text that goes on and on and on about chairs and lamps\"",
    ];
    for _ in 0..500 {
        let q = pieces[r.next_u64() as usize % pieces.len()];
        let parsed = catalog::parse(q).expect("parse");
        let (lines, _) = catalog::reply(&cat, &parsed, q);
        let tokens: usize = lines
            .iter()
            .map(|l| catalog::tokens(&format!(" {l}")) + 1)
            .sum();
        assert!(tokens <= BUDGET, "{tokens} tokens for {q}: {lines:?}");
        assert!(lines.len() <= 6);
    }
}

#[test]
fn ties_are_deterministic() {
    let a = Catalog::new(synthetic(200, 5));
    let mut e = synthetic(200, 5);
    e.reverse();
    let b = Catalog::new(e);
    let q = catalog::parse("oak office").expect("parse");
    let ia: Vec<String> = a
        .search(&q)
        .iter()
        .map(|(i, _)| a.entries[*i].id.clone())
        .collect();
    let ib: Vec<String> = b
        .search(&q)
        .iter()
        .map(|(i, _)| b.entries[*i].id.clone())
        .collect();
    assert_eq!(ia, ib);
}
