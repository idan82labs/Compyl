//! Independent verification (assets track), round 2: functional asks. An agent describes
//! what an object is for; search should return an object that serves it, not one whose name
//! shares a word with the ask. On fresh queries the audited revision answers "something to
//! stand on to reach a high shelf" with shelves and "a place to put my keys by the door"
//! with doors; "somewhere to put my cup down" returns an armchair on the real library and
//! nothing on the fixture library, which has a 0.75 m table top.
//! See `docs/world/evidence/assets/VERIFY.md`, round 2.

mod assets_common;

use assets_common::*;
use forma_world::assets::catalog::{self, Catalog};

fn top(cat: &Catalog, q: &str) -> Vec<String> {
    let q = catalog::parse(q).expect("parse");
    cat.search(&q)
        .iter()
        .take(5)
        .map(|(i, _)| cat.entries[*i].id.clone())
        .collect()
}

#[test]
fn somewhere_to_put_a_cup_down_is_a_surface_not_the_cup() {
    let f = ingested("verify_search_cup");
    let cat = Catalog::load(&f.lib).expect("catalog");
    let hits = top(&cat, "somewhere to put my cup down");
    assert!(
        hits.first()
            .is_some_and(|id| id == "syn_table" || id == "syn_shelf"),
        "top results {hits:?}: expected the table or the shelf first"
    );
}
