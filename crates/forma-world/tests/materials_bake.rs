//! Materials track, D4: `materials.bake` through the real bridge on the scripted fixture
//! `bench/world/materials/fixtures_tex.py` (`bake_scene.blend`): classification, baking of
//! two procedural materials (one on a mesh without UVs: Smart UV Project fallback), the
//! content-hash cache (in the job and in the file), the not-bakeable report as Findings, the pull importing the baked
//! textures with Estimated provenance, revert. Needs `FORMA_BLENDER_PY`.

use std::path::{Path, PathBuf};

use forma_world::bridge::load::load_scene;
use forma_world::bridge::materials::{bake, MaterialClass};
use forma_world::bridge::worker::{Worker, WorkerConfig};
use forma_world::film::{Input, MaterialSource};
use forma_world::film_build::{CameraChoice, FrameBuilder, FrameInputs, Options};
use forma_world::types::{Provenance, Severity};
use serde_json::json;

fn python() -> Option<PathBuf> {
    std::env::var_os("FORMA_BLENDER_PY")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

fn bench() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../bench/world/materials")
}

fn loadavg() -> String {
    std::fs::read_to_string("/proc/loadavg")
        .map(|s| s.split_whitespace().next().unwrap_or("?").to_string())
        .unwrap_or_else(|_| "?".into())
}

#[test]
fn bake_classifies_bakes_caches_and_pull_imports() {
    if python().is_none() {
        eprintln!("SKIP: FORMA_BLENDER_PY is not set (a Python with bpy is required)");
        return;
    }
    let root = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("materials_bake");
    let _ = std::fs::remove_dir_all(&root);
    let fx = root.join("fx");
    std::fs::create_dir_all(&fx).expect("dir");
    let out = std::process::Command::new(python().expect("python"))
        .arg("-I")
        .arg(bench().join("fixtures_tex.py"))
        .arg(&fx)
        .output()
        .expect("fixture");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let job = root.join("job");
    std::fs::create_dir_all(&job).expect("job");
    std::fs::copy(fx.join("bake_scene.blend"), job.join("bake_scene.blend")).expect("copy");
    let mut w = Worker::start(WorkerConfig::from_env(&job).expect("cfg")).expect("worker");
    w.open("bake_scene.blend").expect("open");

    // Classification.
    let c = w.call("materials.classify", json!({})).expect("classify");
    let class = |m: &str| {
        c.data["materials"][m]["class"]
            .as_str()
            .unwrap_or("")
            .to_string()
    };
    assert_eq!(class("wood_mat"), "bakeable");
    assert_eq!(class("bumpy_mat"), "bakeable");
    assert_eq!(class("fresnel_mat"), "not_bakeable");
    assert_eq!(class("checker_mat"), "pass_through");

    // First bake: two materials baked, one generated UV map, one not bakeable.
    let l0 = loadavg();
    let t0 = std::time::Instant::now();
    let r = bake(&mut w, json!({})).expect("bake");
    let t_bake = t0.elapsed();
    let mut names: Vec<&str> = r.baked.iter().map(|b| b.material.as_str()).collect();
    names.sort_unstable();
    assert_eq!(names, ["bumpy_mat", "wood_mat"]);
    assert!(r.cached.is_empty());
    assert_eq!(r.not_bakeable.len(), 1);
    assert_eq!(r.not_bakeable[0].0, "fresnel_mat");
    let bumpy = r
        .baked
        .iter()
        .find(|b| b.material == "bumpy_mat")
        .expect("bumpy");
    assert!(bumpy.uv_generated && bumpy.inputs == ["base_color", "normal"]);
    let wood = r
        .baked
        .iter()
        .find(|b| b.material == "wood_mat")
        .expect("wood");
    assert_eq!(wood.inputs, ["base_color", "specular_roughness"]);
    println!(
        "bake: {} materials in {t_bake:?} (loadavg {l0}); wood {}² from {:?} px / fill {:?}, \
         bumpy {}² (uv generated)",
        r.baked.len(),
        wood.resolution,
        wood.screen_px,
        wood.uv_fill,
        bumpy.resolution
    );
    assert!((64..=2048).contains(&wood.resolution) && wood.resolution.is_power_of_two());
    let push_id = r.push_id.clone().expect("push id for the generated UV map");
    let fs = r.findings();
    let nb = fs
        .iter()
        .find(|f| f.code == "MATERIAL_NOT_BAKEABLE")
        .expect("not-bakeable finding");
    assert_eq!(nb.subject, "fresnel_mat");
    assert_eq!(nb.severity, Severity::Warn);
    assert!(matches!(&nb.how, Provenance::Estimated { reason } if reason.contains("LAYER_WEIGHT")));
    assert!(fs
        .iter()
        .any(|f| f.code == "MATERIAL_UV_GENERATED" && f.subject == "blob"));

    // Second bake: served from the cache, nothing re-baked.
    let t1 = std::time::Instant::now();
    let r2 = bake(&mut w, json!({})).expect("bake again");
    println!("cached bake in {:?}", t1.elapsed());
    assert!(r2.baked.is_empty());
    assert_eq!(r2.cached.len(), 2);
    assert_eq!(r2.cached[0].key, r.baked[0].key);

    // The pull imports the baked textures.
    w.pull("pull", json!({})).expect("pull");
    let scene = load_scene(&job.join("pull")).expect("load");
    let sd = scene.surface.as_deref().expect("surface");
    let g = &sd.materials["wood_mat"];
    assert_eq!(g.class, MaterialClass::Bakeable);
    let inp = g.inputs.as_ref().expect("inputs");
    assert!(inp.base_color.tex().is_some() && inp.specular_roughness.tex().is_some());
    assert!(
        matches!(&inp.source, MaterialSource::Baked { resolution, .. } if *resolution == wood.resolution)
    );
    let bi = sd.materials["bumpy_mat"].inputs.as_ref().expect("inputs");
    assert!(bi.normal.is_some() && matches!(bi.base_color, Input::Tex { .. }));
    // The blob now has the generated UV map, and per-corner data.
    let b = FrameBuilder::new(&scene, Options::default()).expect("builder");
    let f = b
        .frame(FrameInputs {
            frame: 1,
            object_poses: None,
            characters: &[],
            camera: CameraChoice::Scene,
        })
        .expect("frame");
    let blob = f.meshes.iter().find(|m| m.name == "blob").expect("blob");
    assert!(blob.surface.as_ref().is_some_and(|s| s.tangents.is_some()));
    let wm = f
        .materials
        .iter()
        .find(|m| m.name == "wood_mat")
        .expect("wood");
    assert!(
        matches!(&wm.how, Provenance::Estimated { reason } if reason.contains("BAKED:specular_roughness@")),
        "{:?}",
        wm.how
    );

    // The bake lives in the file (packed images + material property): a saved copy pulled
    // in another job directory imports it without the job's cache.
    w.call("save", json!({"mode": "copy", "path": "baked.blend"}))
        .expect("save");
    let job2 = root.join("job2");
    std::fs::create_dir_all(&job2).expect("job2");
    std::fs::copy(job.join("baked.blend"), job2.join("baked.blend")).expect("copy");
    let mut w2 = Worker::start(WorkerConfig::from_env(&job2).expect("cfg")).expect("worker 2");
    w2.open("baked.blend").expect("open copy");
    let r3 = bake(&mut w2, json!({})).expect("bake in the copy");
    assert!(r3.baked.is_empty() && r3.cached.len() == 2, "{r3:?}");
    w2.pull("pull", json!({})).expect("pull copy");
    let s3 = load_scene(&job2.join("pull")).expect("load copy");
    let g3 = &s3.surface.as_deref().expect("surface").materials["wood_mat"];
    assert!(matches!(
        g3.inputs.as_ref().map(|i| &i.source),
        Some(MaterialSource::Baked { .. })
    ));

    // Revert removes the generated UV map, the packed textures and the record.
    w.revert(&push_id).expect("revert");
    w.pull("pull2", json!({})).expect("pull 2");
    let scene2 = load_scene(&job.join("pull2")).expect("load 2");
    let g2 = &scene2.surface.as_deref().expect("surface").materials["bumpy_mat"];
    assert!(
        g2.codes.iter().any(|c| c.starts_with("GRAPH:normal")),
        "{:?}",
        g2.codes
    );
    assert!(g2
        .inputs
        .as_ref()
        .is_some_and(|i| i.source == MaterialSource::PassThrough));
}
