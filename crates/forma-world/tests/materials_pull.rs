//! Materials track, D1: film/2 surface data through the real bridge. A scripted textured
//! fixture (`bench/world/materials/fixtures_tex.py`) is pulled and framed; per-corner UVs,
//! colours and MikkTSpace tangents are compared with Blender's own values
//! (`bench/world/materials/blender_truth.py`: `Mesh.calc_tangents` carried to world space
//! as Cycles does), and the material classification, texture references, HDRI world and
//! render hints are checked. Needs `FORMA_BLENDER_PY` (a Python with `bpy`); SKIPs without.

use std::path::{Path, PathBuf};

use forma_world::bridge::load::load_scene;
use forma_world::bridge::materials::MaterialClass;
use forma_world::bridge::worker::{Worker, WorkerConfig};
use forma_world::film::{Channel, ColorSpace, Input, PixelFilter};
use forma_world::film_build::{CameraChoice, FrameBuilder, FrameInputs, Options};
use forma_world::types::Provenance;
use serde_json::{json, Value};

fn python() -> Option<PathBuf> {
    std::env::var_os("FORMA_BLENDER_PY")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

fn run_py(script: &Path, args: &[&Path]) {
    let out = std::process::Command::new(python().expect("python"))
        .arg("-I")
        .arg(script)
        .args(args)
        .output()
        .expect("run python");
    assert!(
        out.status.success(),
        "{} failed:\n{}",
        script.display(),
        String::from_utf8_lossy(&out.stderr)
    );
}

fn bench() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../bench/world/materials")
}

#[test]
fn textured_fixture_pulls_exactly() {
    if python().is_none() {
        eprintln!("SKIP: FORMA_BLENDER_PY is not set (a Python with bpy is required)");
        return;
    }
    let root = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("materials_pull");
    let _ = std::fs::remove_dir_all(&root);
    let fx = root.join("fx");
    std::fs::create_dir_all(&fx).expect("dir");
    run_py(&bench().join("fixtures_tex.py"), &[&fx]);
    let truth_path = root.join("truth.json");
    run_py(
        &bench().join("blender_truth.py"),
        &[&fx.join("tex_scene.blend"), &truth_path],
    );
    let truth: Value =
        serde_json::from_slice(&std::fs::read(&truth_path).expect("truth")).expect("json");

    let job = root.join("job");
    std::fs::create_dir_all(&job).expect("job");
    std::fs::copy(fx.join("tex_scene.blend"), job.join("tex_scene.blend")).expect("copy");
    let mut w = Worker::start(WorkerConfig::from_env(&job).expect("cfg")).expect("worker");
    w.open("tex_scene.blend").expect("open");
    w.pull("pull", json!({})).expect("pull");
    let scene = load_scene(&job.join("pull")).expect("load");
    let sd = scene.surface.as_deref().expect("surface section");

    // Render hints as set by the fixture.
    let h = sd.hints.expect("hints");
    assert_eq!(
        (h.max_bounces, h.diffuse_bounces, h.glossy_bounces),
        (12, 3, 5)
    );
    assert_eq!(
        (h.clamp_direct, h.clamp_indirect, h.filter_glossy),
        (0.0, 5.0, 0.5)
    );
    assert_eq!(
        (h.pixel_filter, h.filter_width),
        (PixelFilter::Gaussian, 2.0)
    );

    // Images: four packed PNGs (8-bit) and one float EXR.
    let cs: Vec<(String, ColorSpace, u32)> = sd
        .images
        .iter()
        .map(|i| (i.id.clone(), i.color_space, i.width))
        .collect();
    println!("images {cs:?}");
    assert_eq!(sd.images.len(), 5);
    let img = |id: &str| {
        sd.images
            .iter()
            .position(|i| i.id.starts_with(id))
            .expect(id) as u32
    };
    assert_eq!(
        sd.images[img("checker") as usize].color_space,
        ColorSpace::Srgb
    );
    assert_eq!(
        sd.images[img("orm") as usize].color_space,
        ColorSpace::NonColor
    );
    assert_eq!(
        sd.images[img("env") as usize].color_space,
        ColorSpace::Linear
    );

    // Classification.
    let class = |m: &str| sd.materials[m].class;
    assert_eq!(class("checker_mat"), MaterialClass::PassThrough);
    assert_eq!(class("pbr_mat"), MaterialClass::PassThrough);
    assert_eq!(class("noise_mat"), MaterialClass::Bakeable);
    assert_eq!(class("fresnel_mat"), MaterialClass::NotBakeable);
    assert_eq!(class("mixshader_mat"), MaterialClass::NotBakeable);
    assert_eq!(
        sd.materials["noise_mat"].bake_inputs,
        vec!["specular_roughness"]
    );

    // Texture chains.
    let pbr = sd.materials["pbr_mat"].inputs.as_ref().expect("inputs");
    let t = |i: &Input<f32>| i.tex().cloned().expect("texture");
    assert_eq!(t(&pbr.specular_roughness).channel, Channel::G);
    assert_eq!(t(&pbr.base_metalness).channel, Channel::B);
    assert_eq!(t(&pbr.base_metalness).image, img("orm"));
    let nm = pbr.normal.as_ref().expect("normal map");
    assert_eq!(nm.tex.image, img("normal"));
    assert!((nm.strength - 0.8).abs() < 1e-6);
    let chk = sd.materials["checker_mat"].inputs.as_ref().expect("inputs");
    let ct = chk.base_color.tex().expect("checker texture");
    assert_eq!((ct.offset, ct.scale), ([0.1, 0.2], [4.0, 4.0]));
    assert!((ct.rotation - 0.3).abs() < 1e-6);

    // HDRI world.
    let env = sd
        .environment
        .as_ref()
        .and_then(|e| e.env.clone())
        .expect("env");
    assert_eq!(env.image, img("env"));
    assert_eq!(env.strength, [1.5; 3]);
    assert!((env.rotation[2] - 0.7).abs() < 1e-6);

    // Frame: provenance, notes, per-corner data against Blender.
    let b = FrameBuilder::new(&scene, Options::default()).expect("builder");
    let f = b
        .frame(FrameInputs {
            frame: 1,
            object_poses: None,
            characters: &[],
            camera: CameraChoice::Scene,
        })
        .expect("frame");
    assert_eq!(f.images.len(), 5);
    assert!(f.environment.is_some() && f.render_hints.is_some());
    let mat = |n: &str| f.materials.iter().find(|m| m.name == n).expect(n);
    assert_eq!(mat("pbr_mat").how, Provenance::Exact);
    assert_eq!(mat("checker_mat").how, Provenance::Exact);
    assert!(
        matches!(&mat("noise_mat").how, Provenance::Estimated { reason } if reason.contains("GRAPH:specular_roughness")),
        "{:?}",
        mat("noise_mat").how
    );
    assert!(f
        .notes
        .iter()
        .any(|n| n.starts_with("MATERIAL_ESTIMATED:fresnel_mat")));
    // The v1 world radiance is the environment's mean, not the unlinked default colour.
    assert!(f.world.radiance[0] > 0.0);
    assert!(!f
        .notes
        .iter()
        .any(|n| n.starts_with("WORLD_INPUTS_DRIVEN_BY_NODES")));

    let mut worst_uv = 0f64;
    let mut worst_t = 0f64;
    let mut worst_c = 0f64;
    let mut n_corners = 0usize;
    for m in &f.meshes {
        let tr = &truth[&m.name];
        let s = m.surface.as_ref().expect("mesh surface");
        let mirrored = tr["det"].as_f64().expect("det") < 0.0;
        let tuv = tr["uv"].as_array().expect("uv");
        let ttan = tr["tangent"].as_array().expect("tangent");
        let uv = &s.uv_sets[0].uv;
        let tan = s.tangents.as_ref().expect("tangents");
        assert_eq!(uv.len(), tuv.len(), "{}", m.name);
        for i in 0..uv.len() {
            // The loader reverses the winding of mirrored objects: corners 1 and 2 swap.
            let j = if mirrored {
                3 * (i / 3) + [0, 2, 1][i % 3]
            } else {
                i
            };
            let a = |v: &Value, k: usize| v[k].as_f64().expect("num");
            for k in 0..2 {
                worst_uv = worst_uv.max((f64::from(uv[i][k]) - a(&tuv[j], k)).abs());
            }
            for k in 0..4 {
                worst_t = worst_t.max((f64::from(tan[i][k]) - a(&ttan[j], k)).abs());
            }
            if let (Some(c), Some(tc)) = (s.colors.as_ref(), tr.get("color")) {
                for k in 0..4 {
                    worst_c = worst_c.max((f64::from(c[i][k]) - a(&tc[j], k)).abs());
                }
            }
        }
        n_corners += uv.len();
    }
    println!(
        "{n_corners} corners: max |Δuv| {worst_uv:.2e}, max |Δtangent| {worst_t:.2e}, max |Δcolour| {worst_c:.2e}"
    );
    assert!(worst_uv <= 1e-6 && worst_t <= 1e-4 && worst_c <= 1e-6);
    let ball = f.meshes.iter().find(|m| m.name == "ball").expect("ball");
    assert!(ball.surface.as_ref().is_some_and(|s| s.colors.is_some()));
}
