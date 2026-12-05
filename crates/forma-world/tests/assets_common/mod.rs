//! Synthetic assets for the asset-library tests: small glTF and OBJ files written to a
//! temporary cache with a matching pinned list, so the tests need no network and no
//! third-party data.

#![allow(
    dead_code,
    reason = "shared by several test binaries; each uses a subset"
)]

use std::path::{Path, PathBuf};

use forma_world::bridge::sha256::sha256_hex;
use forma_world::math::V3;

pub struct Mesh {
    pub verts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
}

pub fn boxm(lo: V3, hi: V3) -> Mesh {
    let m = forma_world::world::box_mesh_between(lo, hi);
    Mesh {
        verts: m.verts,
        tris: m.tris,
    }
}

pub fn merge(parts: &[Mesh]) -> Mesh {
    let mut out = Mesh {
        verts: Vec::new(),
        tris: Vec::new(),
    };
    for p in parts {
        let b = out.verts.len() as u32;
        out.verts.extend_from_slice(&p.verts);
        out.tris
            .extend(p.tris.iter().map(|t| [t[0] + b, t[1] + b, t[2] + b]));
    }
    out
}

fn b64(data: &[u8]) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut s = String::new();
    for c in data.chunks(3) {
        let n = (c[0] as u32) << 16
            | (*c.get(1).unwrap_or(&0) as u32) << 8
            | *c.get(2).unwrap_or(&0) as u32;
        s.push(T[(n >> 18) as usize & 63] as char);
        s.push(T[(n >> 12) as usize & 63] as char);
        s.push(if c.len() > 1 {
            T[(n >> 6) as usize & 63] as char
        } else {
            '='
        });
        s.push(if c.len() > 2 {
            T[n as usize & 63] as char
        } else {
            '='
        });
    }
    s
}

/// glTF (Y up) text of an engine-frame (Z up) mesh, scaled by `scale`.
pub fn gltf_text(m: &Mesh, scale: f64) -> String {
    let mut bin = Vec::new();
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for v in &m.verts {
        // engine (x, y, z) = gltf (x, -z, y)  =>  gltf = (x, z, -y)
        let g = [
            (v.x * scale) as f32,
            (v.z * scale) as f32,
            (-v.y * scale) as f32,
        ];
        for k in 0..3 {
            lo[k] = lo[k].min(g[k]);
            hi[k] = hi[k].max(g[k]);
            bin.extend_from_slice(&g[k].to_le_bytes());
        }
    }
    let pos_len = bin.len();
    for t in &m.tris {
        for i in t {
            bin.extend_from_slice(&i.to_le_bytes());
        }
    }
    let idx_len = bin.len() - pos_len;
    format!(
        r#"{{"asset":{{"version":"2.0"}},"scene":0,"scenes":[{{"nodes":[0]}}],
"nodes":[{{"mesh":0,"name":"m"}}],
"meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}},"indices":1,"material":0}}]}}],
"materials":[{{"name":"mat","pbrMetallicRoughness":{{"baseColorFactor":[0.8,0.6,0.4,1],"metallicFactor":0,"roughnessFactor":0.7}}}}],
"buffers":[{{"byteLength":{},"uri":"data:application/octet-stream;base64,{}"}}],
"bufferViews":[{{"buffer":0,"byteOffset":0,"byteLength":{}}},{{"buffer":0,"byteOffset":{},"byteLength":{}}}],
"accessors":[{{"bufferView":0,"componentType":5126,"count":{},"type":"VEC3","min":[{},{},{}],"max":[{},{},{}]}},
{{"bufferView":1,"componentType":5125,"count":{},"type":"SCALAR"}}]}}"#,
        bin.len(),
        b64(&bin),
        pos_len,
        pos_len,
        idx_len,
        m.verts.len(),
        lo[0],
        lo[1],
        lo[2],
        hi[0],
        hi[1],
        hi[2],
        m.tris.len() * 3
    )
}

pub fn obj_text(m: &Mesh) -> String {
    let mut s = String::from("o m\n");
    for v in &m.verts {
        s.push_str(&format!("v {} {} {}\n", v.x, v.y, v.z));
    }
    for t in &m.tris {
        s.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
    }
    s
}

pub fn table() -> Mesh {
    let mut parts = vec![boxm(V3::new(-0.6, -0.4, 0.71), V3::new(0.6, 0.4, 0.75))];
    for (x, y) in [(-0.55, -0.35), (0.55, -0.35), (-0.55, 0.35), (0.55, 0.35)] {
        parts.push(boxm(
            V3::new(x - 0.025, y - 0.025, 0.0),
            V3::new(x + 0.025, y + 0.025, 0.71),
        ));
    }
    merge(&parts)
}

pub fn shelf() -> Mesh {
    let t = 0.02;
    let mut parts = vec![
        boxm(V3::new(-0.4, -0.15, 0.0), V3::new(-0.4 + t, 0.15, 1.2)),
        boxm(V3::new(0.4 - t, -0.15, 0.0), V3::new(0.4, 0.15, 1.2)),
        boxm(
            V3::new(-0.4 + t, 0.15 - t, 0.0),
            V3::new(0.4 - t, 0.15, 1.2),
        ),
    ];
    for z in [0.0, 0.4, 0.8, 1.18] {
        parts.push(boxm(
            V3::new(-0.4 + t, -0.15, z),
            V3::new(0.4 - t, 0.15 - t, z + t),
        ));
    }
    merge(&parts)
}

pub fn cup() -> Mesh {
    let t = 0.005;
    merge(&[
        boxm(V3::new(-0.04, -0.04, 0.0), V3::new(0.04, 0.04, t)),
        boxm(V3::new(-0.04, -0.04, 0.0), V3::new(-0.04 + t, 0.04, 0.1)),
        boxm(V3::new(0.04 - t, -0.04, 0.0), V3::new(0.04, 0.04, 0.1)),
        boxm(
            V3::new(-0.04 + t, -0.04, 0.0),
            V3::new(0.04 - t, -0.04 + t, 0.1),
        ),
        boxm(
            V3::new(-0.04 + t, 0.04 - t, 0.0),
            V3::new(0.04 - t, 0.04, 0.1),
        ),
    ])
}

pub fn block() -> Mesh {
    boxm(V3::new(-0.1, -0.06, 0.0), V3::new(0.1, 0.06, 0.04))
}

pub struct Fixture {
    pub root: PathBuf,
    pub cache: PathBuf,
    pub lib: PathBuf,
    pub lock: PathBuf,
}

/// Writes the synthetic assets and a lock into a fresh temporary folder.
pub fn fixture(tag: &str) -> Fixture {
    let root = std::env::temp_dir().join(format!("forma_assets_{tag}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    let cache = root.join("cache");
    let lib = root.join("lib");
    std::fs::create_dir_all(&lib).expect("lib dir");
    let assets: Vec<(&str, &str, &str, String, &str)> = vec![
        (
            "syn_table",
            "dining_table",
            "oak dining table",
            gltf_text(&table(), 1.0),
            "t.gltf",
        ),
        (
            "syn_shelf",
            "shelving",
            "pine bookcase shelf",
            gltf_text(&shelf(), 1.0),
            "s.gltf",
        ),
        (
            "syn_cup",
            "tableware",
            "white cup mug",
            obj_text(&cup()),
            "meshes/model.obj",
        ),
        (
            "syn_block",
            "book",
            "red book",
            gltf_text(&block(), 1.0),
            "b.gltf",
        ),
        (
            "syn_cm_chair",
            "chair",
            "chair authored in centimetres",
            gltf_text(
                &boxm(V3::new(-0.225, -0.225, 0.0), V3::new(0.225, 0.225, 0.9)),
                100.0,
            ),
            "c.gltf",
        ),
    ];
    let mut entries = Vec::new();
    for (id, cat, name, text, main) in assets {
        let dir = cache.join("models").join(id);
        let p = dir.join(main);
        std::fs::create_dir_all(p.parent().expect("parent")).expect("asset dir");
        std::fs::write(&p, &text).expect("write asset");
        entries.push(serde_json::json!({
            "id": id, "kind": "model", "source": "synthetic", "source_id": id, "name": name,
            "category": cat, "tags": name.split(' ').collect::<Vec<_>>(), "licence": "test",
            "main": main,
            "files": [{"rel": main, "sha256": sha256_hex(text.as_bytes()), "size": text.len(), "url": ""}],
        }));
    }
    let lock = root.join("assets.lock.json");
    std::fs::write(
        &lock,
        serde_json::to_string_pretty(&serde_json::json!({
            "schema": "forma.assets.lock/1", "entries": entries
        }))
        .expect("json"),
    )
    .expect("write lock");
    Fixture {
        root,
        cache,
        lib,
        lock,
    }
}

/// Fixture with every asset ingested.
pub fn ingested(tag: &str) -> Fixture {
    let f = fixture(tag);
    let entries = forma_world::assets::ingest::read_lock(&f.lock).expect("lock");
    let rows = forma_world::assets::ingest::ingest_all(&f.cache, &f.lib, &entries, 2, false)
        .expect("ingest");
    for r in &rows {
        assert!(r.ok, "{} failed: {:?}", r.id, r.error);
    }
    f
}

pub fn path_str(p: &Path) -> String {
    p.display().to_string()
}
