//! Independent verification (assets track), round 2: planted mis-scaled files.
//!
//! * A model exported in millimetres and read as metres (x1000) must be ingested and
//!   reported, not crash the process: on the audited revision `facts::surfaces` allocates a
//!   grid for the 1-2 km object and the ingest aborts (35-55 GB requested), taking every other
//!   asset in the batch with it (2 of 4 planted x1000 copies).
//! * A chair at twice its size (seat 0.90 m, 1.8 m tall) is still reported `ok` or only
//!   `suspect` ... the functional seat height (0.25-0.85 m) should make it `wrong_scale`.
//!   (Planted x2 / x0.5 / one-axis copies: 0 of 16 flagged `wrong_scale`.)
//!
//! Each test runs in its own process (`cargo test` runs one binary; the abort kills only it).
//! See `docs/world/evidence/assets/VERIFY.md`, round 2.

mod assets_common;

use assets_common::{boxm, merge, obj_text, Mesh};
use forma_world::assets::{ingest, record};
use forma_world::bridge::sha256::sha256_hex;
use forma_world::math::V3;

fn scaled(m: &Mesh, s: f64) -> Mesh {
    Mesh {
        verts: m.verts.iter().map(|v| *v * s).collect(),
        tris: m.tris.clone(),
    }
}

fn chair() -> Mesh {
    let mut parts = vec![
        boxm(V3::new(-0.22, -0.22, 0.42), V3::new(0.22, 0.22, 0.45)),
        boxm(V3::new(-0.22, 0.19, 0.45), V3::new(0.22, 0.22, 0.9)),
    ];
    for (x, y) in [(-0.2, -0.2), (0.2, -0.2), (-0.2, 0.2), (0.2, 0.2)] {
        parts.push(boxm(
            V3::new(x - 0.02, y - 0.02, 0.0),
            V3::new(x + 0.02, y + 0.02, 0.42),
        ));
    }
    merge(&parts)
}

fn ingest_one(tag: &str, id: &str, name: &str, category: &str, m: &Mesh) -> record::AssetRecord {
    let root = std::env::temp_dir().join(format!("forma_verify_{tag}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    let (cache, lib) = (root.join("cache"), root.join("lib"));
    let dir = cache.join("models").join(id);
    std::fs::create_dir_all(&dir).expect("model dir");
    std::fs::create_dir_all(&lib).expect("lib dir");
    let text = obj_text(m);
    std::fs::write(dir.join("model.obj"), &text).expect("write obj");
    let lock = serde_json::json!({
        "schema": "forma.assets.lock/1",
        "entries": [{
            "id": id, "kind": "model", "source": "test", "source_id": id, "name": name,
            "category": category, "tags": [], "licence": "", "main": "model.obj",
            "files": [{"rel": "model.obj", "url": "file://", "sha256": sha256_hex(text.as_bytes()),
                       "size": text.len()}]
        }]
    });
    let lock_path = root.join("lock.json");
    std::fs::write(&lock_path, lock.to_string()).expect("write lock");
    let entries = ingest::read_lock(&lock_path).expect("lock");
    let rows = ingest::ingest_all(&cache, &lib, &entries, 1, true).expect("ingest");
    assert!(
        rows.iter().all(|r| r.ok),
        "ingest failed: {:?}",
        rows[0].error
    );
    record::read(&lib.join(format!("{id}.json"))).expect("sidecar")
}

#[test]
fn a_millimetre_file_read_as_metres_is_reported_not_a_crash() {
    // A 2.0 x 0.6 x 1.2 m cabinet authored in mm: 2000 x 600 x 1200 "m".
    let cab = boxm(V3::new(-1.0, -0.3, 0.0), V3::new(1.0, 0.3, 1.2));
    let r = ingest_one(
        "scale_mm",
        "v_cabinet_mm",
        "storage cabinet",
        "cabinet",
        &scaled(&cab, 1000.0),
    );
    assert_eq!(r.scale.verdict, "wrong_scale");
}

#[test]
fn a_chair_at_twice_its_size_is_wrong_scale() {
    let r = ingest_one(
        "scale_x2",
        "v_chair_x2",
        "wooden dining chair",
        "chair",
        &scaled(&chair(), 2.0),
    );
    assert_eq!(
        r.scale.verdict, "wrong_scale",
        "seat at 0.90 m, 1.80 m tall: {:?}",
        r.scale
    );
}

#[test]
fn the_same_chair_at_its_real_size_is_ok() {
    // Control.
    let r = ingest_one(
        "scale_x1",
        "v_chair_x1",
        "wooden dining chair",
        "chair",
        &chair(),
    );
    assert_eq!(r.scale.verdict, "ok", "{:?}", r.scale);
}
