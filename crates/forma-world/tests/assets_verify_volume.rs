//! Independent verification (assets track): defects found by the verifier, written as
//! tests that state the documented behaviour. They fail on the audited revision; they are
//! not to be loosened. See `docs/world/evidence/assets/VERIFY.md`.

mod assets_common;

use std::f64::consts::PI;

use assets_common::{obj_text, Mesh};
use forma_world::assets::{ingest, priors, record};
use forma_world::bridge::sha256::sha256_hex;
use forma_world::math::V3;

/// UV sphere of radius `r` centred at (0, 0, r); `drop_below` removes the triangles whose
/// centre is below that height (an open scan missing its underside).
fn sphere(r: f64, drop_below: Option<f64>) -> Mesh {
    let (nu, nv) = (64u32, 32u32);
    let mut verts = vec![V3::new(0.0, 0.0, 2.0 * r)];
    for i in 1..nv {
        let th = PI * f64::from(i) / f64::from(nv);
        for j in 0..nu {
            let ph = 2.0 * PI * f64::from(j) / f64::from(nu);
            verts.push(V3::new(
                r * th.sin() * ph.cos(),
                r * th.sin() * ph.sin(),
                r + r * th.cos(),
            ));
        }
    }
    verts.push(V3::new(0.0, 0.0, 0.0));
    let s = verts.len() as u32 - 1;
    let ring = |i: u32, j: u32| 1 + (i - 1) * nu + (j % nu);
    let mut tris = Vec::new();
    for j in 0..nu {
        tris.push([0, ring(1, j), ring(1, j + 1)]);
    }
    for i in 1..nv - 1 {
        for j in 0..nu {
            let (a, b, c, d) = (
                ring(i, j),
                ring(i, j + 1),
                ring(i + 1, j),
                ring(i + 1, j + 1),
            );
            tris.push([a, c, b]);
            tris.push([b, c, d]);
        }
    }
    for j in 0..nu {
        tris.push([ring(nv - 1, j), s, ring(nv - 1, j + 1)]);
    }
    if let Some(z) = drop_below {
        tris.retain(|t| {
            let c =
                (verts[t[0] as usize].z + verts[t[1] as usize].z + verts[t[2] as usize].z) / 3.0;
            c >= z
        });
    }
    Mesh { verts, tris }
}

/// Polyhedral volume of a closed mesh (divergence theorem).
fn closed_volume(m: &Mesh) -> f64 {
    m.tris
        .iter()
        .map(|t| {
            let (a, b, c) = (
                m.verts[t[0] as usize],
                m.verts[t[1] as usize],
                m.verts[t[2] as usize],
            );
            a.dot(b.cross(c)) / 6.0
        })
        .sum::<f64>()
        .abs()
}

fn ingest_one(tag: &str, id: &str, category: &str, m: &Mesh) -> record::AssetRecord {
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
            "id": id, "kind": "model", "source": "test", "source_id": id, "name": id,
            "category": category, "tags": [], "licence": "", "main": "model.obj",
            "files": [{"rel": "model.obj", "url": "file://", "sha256": sha256_hex(text.as_bytes()),
                       "size": text.len()}]
        }]
    });
    let lock_path = root.join("lock.json");
    std::fs::write(&lock_path, lock.to_string()).expect("write lock");
    let entries = ingest::read_lock(&lock_path).expect("lock");
    let rows = ingest::ingest_all(&cache, &lib, &entries, 1, true).expect("ingest");
    assert!(rows.iter().all(|r| r.ok), "ingest failed");
    record::read(&lib.join(format!("{id}.json"))).expect("sidecar")
}

fn assert_brackets(rec: &record::AssetRecord, truth: f64) {
    let (v, e) = (rec.volume.value, rec.volume.err);
    assert!(
        (v - truth).abs() <= e + 0.005 * truth,
        "{}: volume {:.4} L +- {:.4} L ({}) does not bracket the object's volume {:.4} L",
        rec.id,
        v * 1e3,
        e * 1e3,
        rec.volume.how,
        truth * 1e3
    );
}

#[test]
fn closed_sphere_volume_is_exact() {
    // Control: passes on the audited revision.
    let m = sphere(0.1, None);
    let r = ingest_one("vol_closed", "v_sphere", "sports", &m);
    assert_eq!(r.volume.how, "exact");
    assert!((r.volume.value - closed_volume(&m)).abs() < 1e-9);
}

#[test]
fn open_scan_volume_bound_brackets_the_scanned_object() {
    // A ball scanned without its underside (the common open-scan case). The doc promises a
    // closed proxy "with the method stated" and a bound; the reported bound must contain the
    // volume of the object the scan stands for. Audited revision: 1.35 +- 1.21 L for 4.18 L.
    let full = sphere(0.1, None);
    let truth = closed_volume(&full);
    let open = sphere(0.1, Some(0.015));
    let r = ingest_one("vol_open", "v_sphere_open", "sports", &open);
    assert_brackets(&r, truth);
}

#[test]
fn a_correctly_sized_set_is_not_reported_as_authored_in_feet() {
    // ph_tea_set_01 (a tea set 0.92 m wide, items of real size), ph_rubber_boots (two pairs,
    // 0.89 m), ph_compost_bags: the verdict names a unit error ("authored in feet" /
    // "authored in dm or 10x") for objects whose units are right. A unit factor should only
    // be named when the parts themselves are mis-scaled.
    let v = priors::scale_verdict("shoe", 0.37, 0.89);
    assert_ne!(
        v.verdict, "wrong_scale",
        "two real-size pairs of boots reported as {:?}",
        v.likely_factor
    );
}

#[test]
fn the_sidecar_dims_of_a_published_file_are_what_the_file_says() {
    // Control for the scale finding: the engine reports what the file contains (it never
    // rescales), so a mis-scaled file stays visible in `dims` and `scale`.
    let m = sphere(0.1, None);
    let r = ingest_one("vol_dims", "v_dims", "sports", &m);
    assert!((r.dims.aabb[2] - 0.2).abs() < 1e-6);
}
