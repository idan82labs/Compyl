//! Ingest and measured facts on synthetic assets with known answers.

mod assets_common;

use assets_common::*;
use forma_world::assets::{ingest, record};

fn rec(f: &Fixture, id: &str) -> record::AssetRecord {
    record::read(&f.lib.join(format!("{id}.json"))).expect("sidecar")
}

#[test]
fn dimensions_volume_and_frame_are_exact() {
    let f = ingested("facts_dims");
    let b = rec(&f, "syn_block");
    assert_eq!(b.dims.aabb, [0.2, 0.12, 0.04]);
    assert_eq!(b.volume.how, "exact");
    assert!((b.volume.value - 0.2 * 0.12 * 0.04).abs() < 1e-9);
    // glTF Y-up converted to Z-up, base centred, lowest point at 0.
    assert_eq!(b.frame.up_from, "y");
    assert!(b.com[2] > 0.0199 && b.com[2] < 0.0201);
    // OBJ kept Z-up.
    let c = rec(&f, "syn_cup");
    assert_eq!(c.frame.up_from, "z");
    assert!((c.dims.aabb[2] - 0.1).abs() < 1e-9);
}

#[test]
fn support_surfaces_shelves_and_headroom() {
    let f = ingested("facts_surf");
    let t = rec(&f, "syn_table");
    let top = t.surface("top").expect("table top");
    assert!((top.height - 0.75).abs() <= 1e-3, "top at {}", top.height);
    // 1.2 x 0.8 m minus one grid cell at the border.
    assert!(top.area > 0.9 && top.area < 0.97, "area {}", top.area);
    assert!(top.headroom.is_none());
    let s = rec(&f, "syn_shelf");
    let shelves: Vec<_> = s
        .surfaces
        .iter()
        .filter(|x| x.name.starts_with("shelf_"))
        .collect();
    assert_eq!(shelves.len(), 3, "{:?}", s.surfaces);
    let s1 = s.surface("shelf_1").expect("shelf_1");
    assert!((s1.height - 0.02).abs() <= 2e-3, "shelf_1 at {}", s1.height);
    let h = s1.headroom.expect("headroom");
    assert!((h - 0.38).abs() <= 0.013, "headroom {h}");
}

#[test]
fn open_cup_is_a_container_with_bounded_capacity() {
    let f = ingested("facts_cup");
    let c = rec(&f, "syn_cup");
    let k = c.containers.first().expect("container");
    let inner = 0.07 * 0.07 * 0.095 * 1000.0;
    assert!(
        k.capacity_l <= inner * 1.001 && k.capacity_l + k.err_l >= inner * 0.85,
        "capacity {} +- {} vs {inner}",
        k.capacity_l,
        k.err_l
    );
    assert!((k.rim_height - 0.1).abs() <= 0.005);
}

#[test]
fn resting_poses_are_static_or_simulated_and_default_is_stable() {
    let f = ingested("facts_rest");
    let b = rec(&f, "syn_block");
    assert!(b.rest.default_stable);
    assert_eq!(b.rest.poses[0].name, "default");
    // A box has resting faces 90 degrees apart: several distinct poses, none merged.
    assert!(b.rest.poses.len() >= 4, "{:?}", b.rest.poses);
    // Shares are stored rounded to 3 decimals: the sum is 1 within that rounding.
    let shares: f64 = b.rest.poses.iter().map(|p| p.drop_share).sum();
    let rounding = 5e-4 * b.rest.poses.len() as f64;
    assert!(
        (shares - 1.0).abs() <= rounding,
        "drop shares sum to {shares}"
    );
    // Static test first: a box on a face is stable without simulation; drops are simulated.
    assert!(
        b.rest.poses[0].how.starts_with("static"),
        "{}",
        b.rest.poses[0].how
    );
    for p in &b.rest.poses {
        assert!(
            p.how.starts_with("static") || p.how.starts_with("simulated"),
            "{}",
            p.how
        );
    }
}

#[test]
fn wrong_scale_is_reported_not_fixed() {
    let f = ingested("facts_scale");
    let c = rec(&f, "syn_cm_chair");
    assert_eq!(c.scale.verdict, "wrong_scale");
    assert_eq!(c.scale.likely_factor.as_ref().map(|x| x.0), Some(0.01));
    // Not silently fixed: the measured size is the authored one.
    assert!((c.dims.aabb[2] - 90.0).abs() < 1e-6);
    assert!(c.findings.iter().any(|x| x.code == "SCALE_SUSPECT"));
    assert_eq!(rec(&f, "syn_table").scale.verdict, "ok");
}

#[test]
fn collision_proxy_and_lods_carry_measured_errors() {
    let f = ingested("facts_proxy");
    let t = rec(&f, "syn_table");
    assert!(!t.collision.parts.is_empty());
    assert!(t.collision.out_err >= 0.0 && t.collision.in_err >= 0.0);
    let b = rec(&f, "syn_block");
    // A box is its own hull: no error.
    assert_eq!(b.collision.kind, "hull");
    assert!(b.collision.out_err < 1e-6 && b.collision.in_err < 1e-6);
    for l in &t.lods {
        assert!(l.tris > 0 && l.max_err >= l.mean_err);
    }
}

#[test]
fn reingest_is_idempotent_and_deterministic() {
    let f = ingested("facts_idem");
    let side = f.lib.join("syn_table.json");
    let before = std::fs::read(&side).expect("sidecar");
    let entries = ingest::read_lock(&f.lock).expect("lock");
    let rows = ingest::ingest_all(&f.cache, &f.lib, &entries, 3, false).expect("ingest");
    assert!(rows.iter().all(|r| r.cached), "second run re-measured");
    let rows = ingest::ingest_all(&f.cache, &f.lib, &entries, 1, true).expect("forced");
    assert!(rows.iter().all(|r| r.ok && !r.cached));
    assert_eq!(
        std::fs::read(&side).expect("sidecar"),
        before,
        "bytes changed"
    );
}
