//! Every example in `docs/world/SPEC.md` parses, names only known queries and relations,
//! and the reference stays inside its token budget.

use forma_world::surface::parse::{parse_ask, parse_world, WorldCmd};
use forma_world::surface::{approx_tokens, QUERIES, SPEC};

const RELATIONS: [&str; 7] = ["on", "in", "against", "near", "facing", "aligned", "beside"];

/// Command lines inside ```text fences.
fn examples() -> Vec<String> {
    let mut out = Vec::new();
    let mut inside = false;
    for line in SPEC.lines() {
        if line.starts_with("```") {
            inside = line.trim() == "```text";
            continue;
        }
        if inside {
            out.push(line.to_string());
        }
    }
    out
}

#[test]
fn every_example_parses() {
    let ex = examples();
    let (mut worlds, mut asks) = (0, 0);
    for line in &ex {
        if let Some(t) = line.strip_prefix("world ") {
            let cmds = parse_world(t).unwrap_or_else(|e| panic!("{line}: {e}"));
            for c in cmds {
                if let WorldCmd::Place { rels, .. } = c {
                    for r in rels {
                        assert!(RELATIONS.contains(&r.name.as_str()), "{line}: {}", r.name);
                    }
                }
            }
            worlds += 1;
        } else if let Some(t) = line.strip_prefix("ask ") {
            for q in parse_ask(t).unwrap_or_else(|e| panic!("{line}: {e}")) {
                assert!(
                    QUERIES.contains(&q.name.as_str()),
                    "{line}: unknown query {}",
                    q.name
                );
            }
            asks += 1;
        } else {
            panic!("example line is neither `world …` nor `ask …`: {line}");
        }
    }
    assert!(
        worlds >= 10 && asks >= 10,
        "{worlds} world and {asks} ask examples"
    );
    // Inline examples in prose parse too.
    for t in ["mass mug", "stable(sim, seeds=32)"] {
        parse_ask(t).expect(t);
    }
    parse_world("place mug on(table) near(laptop, 0.2)").expect("idiom 2");
    parse_world("set crate.mass=12").expect("idiom 3");
}

#[test]
fn every_query_is_documented() {
    for q in QUERIES {
        if ["help", "contacts", "volume"].contains(&q) {
            continue;
        }
        assert!(
            SPEC.contains(&format!("{q}(")),
            "query {q} is not in SPEC.md"
        );
    }
}

#[test]
fn spec_token_budget() {
    let cut = SPEC.find("## act (reserved)").expect("act section");
    let world_ask = approx_tokens(&SPEC[..cut]);
    let total = approx_tokens(SPEC);
    println!("SPEC.md: world+ask {world_ask} tokens, total {total} tokens");
    assert!(world_ask <= 900, "world+ask part is {world_ask} tokens");
    for t in [
        "## act (reserved)",
        "## shot (reserved)",
        "## tx (reserved)",
    ] {
        assert!(SPEC.contains(t), "{t}");
    }
}
