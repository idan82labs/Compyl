//! T36 dense-scene benchmark runner.
//!
//! ```text
//! dense-bench stats  <scene> [--w W --h H --seed S]
//! dense-bench export <scene> <dir> [--w W --h H --seed S --frames F]
//! dense-bench ours   <dir> --mode flat|two|lod [--spp N] [--bounces B] [--frames F]
//!                    [--anim-spp K] [--out result.json] [--img prefix] [--lod-px P]
//!                    [--ref-spp R]
//! ```
//!
//! `export` writes the scene once (unique meshes + instances + per-frame transforms of the
//! moving instances); `ours` and `bench/world/dense/cycles_dense.py` both load that export, so
//! load time, build time, peak memory, time to first pixel, noise and animation frame times are
//! measured on the same input. One run per process (peak memory is the process high-water mark).

mod scenes;

use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;

use forma_render::accel::xform::Affine;
use forma_render::scene::instances::{self, AccelMode, Instance, InstancedScene, MeshData};
use forma_render::scene::pack::NONE;
use forma_render::{Backend, Denoise, RenderOutput, RenderSettings, Renderer, Tier};
use forma_world::film::{FrameMesh, FrameScene};

type Res<T> = Result<T, String>;

fn arg<T: std::str::FromStr>(args: &[String], name: &str, default: T) -> T {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

fn arg_s(args: &[String], name: &str) -> Option<String> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .cloned()
}

fn peak_rss_mb() -> f64 {
    forma_render::diag::peak_rss_mb().unwrap_or(f64::NAN)
}

fn loadavg() -> f64 {
    forma_render::diag::loadavg_1m().unwrap_or(f64::NAN)
}

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

fn le_u32(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

fn le_f32(b: &[u8], off: usize) -> f32 {
    f32::from_bits(le_u32(b, off))
}

fn put_affine(out: &mut Vec<u8>, a: &Affine) {
    for r in &a.m {
        for c in r {
            out.extend_from_slice(&c.to_le_bytes());
        }
    }
}

fn get_affine(b: &[u8], off: usize) -> Affine {
    let mut m = [[0f32; 4]; 3];
    for (r, row) in m.iter_mut().enumerate() {
        for (c, v) in row.iter_mut().enumerate() {
            *v = le_f32(b, off + 4 * (4 * r + c));
        }
    }
    Affine { m }
}

fn json_num(j: &str, key: &str) -> Option<f64> {
    let k = format!("\"{key}\":");
    let i = j.find(&k)? + k.len();
    let rest = &j[i..];
    let end = rest.find([',', '}', ']']).unwrap_or(rest.len());
    rest[..end].trim().parse().ok()
}

/// Export: `scene.json` + `scene.bin` (the unique meshes in local space, in the format of
/// `crates/forma-render/src/export.rs`, so `tools/cycles_ref.py` builds materials, lights and
/// camera), `instances.bin` (per instance: mesh u32, object id u32, 3×4 f32 row-major),
/// `anim.bin` (per frame, per moving instance: 3×4 f32), `dense.json` (counts, moving ids).
fn export(d: &scenes::Dense, dir: &Path, frames: u32) -> Res<()> {
    std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    let s = &d.scene;
    let fs = FrameScene {
        frame: 0,
        meshes: s
            .meshes
            .iter()
            .map(|m| FrameMesh {
                name: m.name.clone(),
                object_id: 0,
                positions: Arc::clone(&m.positions),
                tris: Arc::clone(&m.tris),
                normals: m.normals.clone(),
                tri_material: Arc::clone(&m.tri_material),
                topology_key: 0,
                deforming: false,
            })
            .collect(),
        materials: s.materials.clone(),
        lights: s.lights.clone(),
        world: s.world,
        camera: s.camera.clone(),
        notes: vec![],
    };
    forma_render::export::write(&fs, dir).map_err(|e| e.to_string())?;
    std::fs::write(dir.join("params.txt"), write_params(s)).map_err(|e| e.to_string())?;
    let mut ib = Vec::with_capacity(s.instances.len() * 56);
    for i in &s.instances {
        ib.extend_from_slice(&i.mesh.to_le_bytes());
        ib.extend_from_slice(&i.object_id.to_le_bytes());
        put_affine(&mut ib, &i.transform);
    }
    std::fs::write(dir.join("instances.bin"), ib).map_err(|e| e.to_string())?;
    let moving: Vec<u32> = d.motion.iter().map(|m| m.id).collect();
    let mut ab = Vec::with_capacity(frames as usize * moving.len() * 48);
    for f in 0..frames {
        let t = d.transforms_at(f);
        for &id in &moving {
            put_affine(&mut ab, &t[id as usize]);
        }
    }
    std::fs::write(dir.join("anim.bin"), ab).map_err(|e| e.to_string())?;
    let mut j = String::new();
    j.push_str(&format!(
        "{{\"format\":\"dense-bench-1\",\"scene\":\"{}\",\"instances\":{},\"unique_meshes\":{},\"unique_triangles\":{},\"instanced_triangles\":{},\"frames\":{frames},\"moving\":[{}]}}",
        d.name,
        s.instances.len(),
        s.meshes.len(),
        s.meshes.iter().map(|m| m.tris.len() as u64).sum::<u64>(),
        s.instanced_triangles(),
        moving.iter().map(|m| m.to_string()).collect::<Vec<_>>().join(",")
    ));
    std::fs::write(dir.join("dense.json"), j).map_err(|e| e.to_string())?;
    Ok(())
}

/// Materials, lights, world and camera as text (one record per line), for our loader.
fn write_params(s: &InstancedScene) -> String {
    use forma_world::film::{Light, Projection, SensorFit};
    let mut o = String::new();
    let w = s.world.radiance;
    o.push_str(&format!("world {} {} {}\n", w[0], w[1], w[2]));
    let c = &s.camera;
    let t = c.world_from_camera.translation;
    let q = c.world_from_camera.rotation;
    let proj = match c.projection {
        Projection::Perspective => 0.0,
        Projection::Orthographic(sc) => sc,
    };
    let fit = match c.sensor_fit {
        SensorFit::Auto => 0,
        SensorFit::Horizontal => 1,
        SensorFit::Vertical => 2,
    };
    o.push_str(&format!(
        "camera {} {} {} {} {} {} {} {} {} {} {fit} {} {} {} {} {} {} {} {proj}\n",
        t.x,
        t.y,
        t.z,
        q.x,
        q.y,
        q.z,
        q.w,
        c.lens_mm,
        c.sensor_width_mm,
        c.sensor_height_mm,
        c.shift[0],
        c.shift[1],
        c.clip[0],
        c.clip[1],
        c.resolution[0],
        c.resolution[1],
        c.pixel_aspect
    ));
    for m in &s.materials {
        o.push_str(&format!(
            "mat {} {} {} {} {} {} {} {} {}\n",
            m.name.replace(' ', "_"),
            m.base_color[0],
            m.base_color[1],
            m.base_color[2],
            m.metallic,
            m.roughness,
            m.emission[0],
            m.emission[1],
            m.emission[2]
        ));
    }
    for l in &s.lights {
        if let Light::Sun {
            direction: d,
            irradiance: i,
            angle,
        } = l
        {
            o.push_str(&format!(
                "sun {} {} {} {} {} {} {angle}\n",
                d[0], d[1], d[2], i[0], i[1], i[2]
            ));
        }
    }
    o
}

/// Parse [`write_params`].
fn read_params(
    txt: &str,
) -> Res<(
    Vec<forma_world::film::SurfaceMaterial>,
    Vec<forma_world::film::Light>,
    forma_world::film::WorldLight,
    forma_world::film::FilmCamera,
)> {
    use forma_world::film::{
        FilmCamera, Light, Projection, SensorFit, SurfaceMaterial, WorldLight,
    };
    use forma_world::math::{Pose, Quat, V3 as D3};
    let mut mats = vec![];
    let mut lights = vec![];
    let mut world = WorldLight { radiance: [0.0; 3] };
    let mut cam = None;
    for line in txt.lines() {
        let mut it = line.split_whitespace();
        let kind = it.next().unwrap_or("");
        let rest: Vec<&str> = it.collect();
        let f = |i: usize| -> f64 { rest.get(i).and_then(|v| v.parse().ok()).unwrap_or(0.0) };
        match kind {
            "world" => world.radiance = [f(0) as f32, f(1) as f32, f(2) as f32],
            "camera" => {
                let mut c = FilmCamera::look_at(
                    D3::new(0.0, -1.0, 0.0),
                    D3::ZERO,
                    [f(15) as u32, f(16) as u32],
                );
                c.world_from_camera = Pose::from_parts(
                    D3::new(f(0), f(1), f(2)),
                    Quat::from_xyzw(f(3), f(4), f(5), f(6)),
                );
                c.lens_mm = f(7);
                c.sensor_width_mm = f(8);
                c.sensor_height_mm = f(9);
                c.sensor_fit = match f(10) as u32 {
                    1 => SensorFit::Horizontal,
                    2 => SensorFit::Vertical,
                    _ => SensorFit::Auto,
                };
                c.shift = [f(11), f(12)];
                c.clip = [f(13), f(14)];
                c.pixel_aspect = f(17);
                c.projection = if f(18) > 0.0 {
                    Projection::Orthographic(f(18))
                } else {
                    Projection::Perspective
                };
                cam = Some(c);
            }
            "mat" => {
                let g = |i: usize| {
                    rest.get(i)
                        .and_then(|v| v.parse::<f32>().ok())
                        .unwrap_or(0.0)
                };
                mats.push(SurfaceMaterial {
                    name: rest.first().unwrap_or(&"m").to_string(),
                    base_color: [g(1), g(2), g(3)],
                    metallic: g(4),
                    roughness: g(5),
                    emission: [g(6), g(7), g(8)],
                    how: forma_world::types::Provenance::Exact,
                });
            }
            "sun" => lights.push(Light::Sun {
                direction: [f(0) as f32, f(1) as f32, f(2) as f32],
                irradiance: [f(3) as f32, f(4) as f32, f(5) as f32],
                angle: f(6) as f32,
            }),
            _ => {}
        }
    }
    Ok((mats, lights, world, cam.ok_or("no camera in params.txt")?))
}

/// Mesh records from the export's `scene.json` / `scene.bin`.
fn read_meshes(meta: &str, bin: &[u8]) -> Res<Vec<MeshData>> {
    let list = meta.split("\"meshes\":[").nth(1).ok_or("no meshes")?;
    let list = &list[..list.find("],\"materials\"").ok_or("bad meshes")?];
    let mut out = vec![];
    for obj in list.split("},{") {
        let num = |k: &str| json_num(obj, k);
        let name = obj
            .split("\"name\":\"")
            .nth(1)
            .and_then(|r| r.split('"').next())
            .unwrap_or("mesh")
            .to_string();
        let nv = num("nverts").ok_or("nverts")? as usize;
        let nt = num("ntris").ok_or("ntris")? as usize;
        let po = num("pos_off").ok_or("pos_off")? as usize;
        let to = num("tri_off").ok_or("tri_off")? as usize;
        let mo = num("mat_off").ok_or("mat_off")? as usize;
        let no = num("nrm_off");
        let v3s = |off: usize, n: usize| -> Vec<[f32; 3]> {
            (0..n)
                .map(|i| {
                    [
                        le_f32(bin, off + 12 * i),
                        le_f32(bin, off + 12 * i + 4),
                        le_f32(bin, off + 12 * i + 8),
                    ]
                })
                .collect()
        };
        let tris: Vec<[u32; 3]> = (0..nt)
            .map(|i| {
                [
                    le_u32(bin, to + 12 * i),
                    le_u32(bin, to + 12 * i + 4),
                    le_u32(bin, to + 12 * i + 8),
                ]
            })
            .collect();
        let mats: Vec<u32> = (0..nt).map(|i| le_u32(bin, mo + 4 * i)).collect();
        let mats = if mats.iter().all(|&m| Some(&m) == mats.first()) {
            mats.first().map_or(vec![0], |&m| vec![m])
        } else {
            mats
        };
        out.push(MeshData {
            name,
            positions: Arc::new(v3s(po, nv)),
            tris: Arc::new(tris),
            normals: no.map(|o| Arc::new(v3s(o as usize, nv))),
            tri_material: Arc::new(mats),
        });
    }
    Ok(out)
}

/// Read an export back into an instanced scene + moving ids + per-frame transforms.
fn load(dir: &Path) -> Res<(InstancedScene, Vec<u32>, Vec<Vec<Affine>>)> {
    let meta = std::fs::read_to_string(dir.join("scene.json")).map_err(|e| e.to_string())?;
    let bin = std::fs::read(dir.join("scene.bin")).map_err(|e| e.to_string())?;
    let params = std::fs::read_to_string(dir.join("params.txt")).map_err(|e| e.to_string())?;
    let (materials, lights, world, camera) = read_params(&params)?;
    let meshes = read_meshes(&meta, &bin)?;
    let ib = std::fs::read(dir.join("instances.bin")).map_err(|e| e.to_string())?;
    let dj = std::fs::read_to_string(dir.join("dense.json")).map_err(|e| e.to_string())?;
    let frames = json_num(&dj, "frames").unwrap_or(0.0) as usize;
    let mv = dj
        .split("\"moving\":[")
        .nth(1)
        .and_then(|r| r.split(']').next())
        .unwrap_or("");
    let moving: Vec<u32> = mv
        .split(',')
        .filter(|x| !x.is_empty())
        .filter_map(|x| x.parse().ok())
        .collect();
    let n = ib.len() / 56;
    let instances = (0..n)
        .map(|k| Instance {
            mesh: le_u32(&ib, 56 * k),
            object_id: le_u32(&ib, 56 * k + 4),
            transform: get_affine(&ib, 56 * k + 8),
            binding: NONE,
            visible: true,
        })
        .collect();
    let ab = std::fs::read(dir.join("anim.bin")).map_err(|e| e.to_string())?;
    let per = moving.len() * 48;
    let anim = (0..frames)
        .map(|f| {
            (0..moving.len())
                .map(|k| get_affine(&ab, f * per + 48 * k))
                .collect()
        })
        .collect();
    Ok((
        InstancedScene {
            frame: 0,
            meshes,
            instances,
            bindings: vec![],
            materials,
            lights,
            world,
            camera,
            notes: vec![],
        },
        moving,
        anim,
    ))
}

fn settings(spp: u32, bounces: u32, seed: u32) -> RenderSettings {
    let mut s = RenderSettings::tier(Tier::Final);
    s.spp = spp;
    s.max_bounces = bounces;
    s.seed = seed;
    s.denoise = Denoise::None;
    s
}

/// Noise metric: RMS over pixels and channels of (A − B)/√2 for two seeds, relative to the
/// mean pixel value (an estimate of one image's relative per-pixel standard deviation).
fn noise(a: &RenderOutput, b: &RenderOutput) -> f64 {
    let mut s = 0.0;
    let mut m = 0.0;
    for (x, y) in a.color.iter().zip(&b.color) {
        for c in 0..3 {
            let d = f64::from(x[c]) - f64::from(y[c]);
            s += d * d / 2.0;
            m += 0.5 * (f64::from(x[c]) + f64::from(y[c]));
        }
    }
    let n = 3.0 * a.color.len() as f64;
    (s / n).sqrt() / (m / n).max(1e-12)
}

struct Row {
    fields: Vec<(String, String)>,
}

impl Row {
    fn num(&mut self, k: &str, v: f64) {
        self.fields.push((
            k.into(),
            if v.is_finite() {
                format!("{v:.4}")
            } else {
                "null".into()
            },
        ));
    }
    fn s(&mut self, k: &str, v: &str) {
        self.fields
            .push((k.into(), format!("\"{}\"", v.replace('"', "'"))));
    }
    fn raw(&mut self, k: &str, v: String) {
        self.fields.push((k.into(), v));
    }
    fn json(&self) -> String {
        let body: Vec<String> = self
            .fields
            .iter()
            .map(|(k, v)| format!("\"{k}\":{v}"))
            .collect();
        format!("{{{}}}", body.join(","))
    }
}

fn ours(dir: &Path, args: &[String]) -> Res<String> {
    let t_proc = Instant::now();
    let mode = arg_s(args, "--mode").unwrap_or_else(|| "two".into());
    let spp: u32 = arg(args, "--spp", 16);
    let bounces: u32 = arg(args, "--bounces", 4);
    let frames: usize = arg(args, "--frames", 100);
    let anim_spp: u32 = arg(args, "--anim-spp", 1);
    let lod_px: f32 = arg(args, "--lod-px", 1.0);
    let lod_normal: f32 = arg(
        args,
        "--lod-normal",
        forma_render::lod::LodOptions::default().normal_error,
    );
    let img = arg_s(args, "--img");
    // Converged image for the bias comparison (report.py), written as <img>_ref.pfm; untimed.
    let ref_spp: u32 = arg(args, "--ref-spp", 0);
    let mut row = Row { fields: vec![] };
    row.s("renderer", "forma-render");
    row.s("mode", &mode);
    row.num("loadavg_start", loadavg());
    let t = Instant::now();
    let (sc, moving, anim) = load(dir)?;
    let load_ms = ms(t);
    row.num("load_ms", load_ms);
    row.raw("instances", sc.instances.len().to_string());
    row.raw(
        "unique_triangles",
        sc.meshes
            .iter()
            .map(|m| m.tris.len() as u64)
            .sum::<u64>()
            .to_string(),
    );
    row.raw("instanced_triangles", sc.instanced_triangles().to_string());
    row.raw("moving", moving.len().to_string());
    let r = Renderer::new(Backend::Cpu).map_err(|e| e.to_string())?;
    let t = Instant::now();
    let mut flat_scene = None;
    let mut prep = match mode.as_str() {
        "flat" => {
            // A flat scene stores every instanced triangle; refuse what cannot fit.
            let tris = sc.instanced_triangles();
            let est_gb = tris as f64 * 230.0 / 1e9;
            let avail = std::fs::read_to_string("/proc/meminfo")
                .ok()
                .and_then(|m| {
                    m.lines()
                        .find(|l| l.starts_with("MemAvailable"))
                        .map(|l| l.to_string())
                })
                .and_then(|l| {
                    l.split_whitespace()
                        .nth(1)
                        .and_then(|k| k.parse::<f64>().ok())
                })
                .map_or(f64::NAN, |kb| kb / 1e6);
            if est_gb > 0.8 * avail {
                row.s("skipped", &format!("flat BVH of {tris} triangles needs ≈{est_gb:.0} GB (230 B/triangle measured peak), {avail:.1} GB available"));
                return Ok(row.json());
            }
            let fs = sc.flatten();
            let p = instances::prepare_frame(&fs, AccelMode::Flat).map_err(|e| e.to_string())?;
            flat_scene = Some(fs);
            p
        }
        "two" | "lod" => instances::prepare(&sc).map_err(|e| e.to_string())?,
        m => return Err(format!("unknown mode {m}")),
    };
    if mode == "lod" {
        let t = Instant::now();
        forma_render::lod::enable(
            &mut prep,
            &forma_render::lod::LodOptions {
                pixel_error: lod_px,
                normal_error: lod_normal,
                ..Default::default()
            },
        )
        .map_err(|e| e.to_string())?;
        row.num("lod_chain_ms", ms(t));
    }
    let build_ms = ms(t);
    row.num("build_ms", build_ms);
    let lod_eval = mode == "lod" && args.iter().any(|a| a == "--lod-eval");
    let mut full = if lod_eval {
        Some(instances::prepare(&sc).map_err(|e| e.to_string())?)
    } else {
        None
    };
    if let Some(st) = prep.instancing() {
        if let Some(l) = st.lod.as_ref() {
            row.raw("lod_histogram", format!("{:?}", l.histogram));
            row.raw("instanced_triangles_lod", prep.triangle_count().to_string());
            let worst: Vec<String> = l
                .chains
                .iter()
                .map(|c| {
                    format!(
                        "[{}]",
                        c.iter()
                            .map(|x| format!(
                                "{:.3e}/{:.1}°/{}",
                                x.error,
                                x.normal_error.to_degrees(),
                                x.triangles
                            ))
                            .collect::<Vec<_>>()
                            .join(",")
                    )
                })
                .collect();
            row.raw(
                "lod_chains",
                format!("\"{}\"", worst.join(" ").replace('"', "'")),
            );
        }
    }
    if let Some(st) = prep.instancing() {
        let s = st.stats;
        row.num("blas_build_ms", s.blas_build_ms);
        row.num("tlas_build_ms", s.tlas_build_ms);
        row.raw("blas_bytes", s.blas_bytes.to_string());
        row.raw("instance_bytes", s.instance_bytes.to_string());
        row.num(
            "bytes_per_unique_triangle",
            s.blas_bytes as f64 / s.unique_triangles.max(1) as f64,
        );
        row.num(
            "bytes_per_instance",
            s.instance_bytes as f64 / s.instances.max(1) as f64,
        );
    }
    // Time to first pixel: process start → first 1-spp image (load + build + render).
    let first = r
        .render(&prep, &settings(1, bounces, 1))
        .map_err(|e| e.to_string())?;
    row.num("ttfp_ms", ms(t_proc));
    row.num("first_render_ms", first.diagnostics.render_s * 1e3);
    // Noise at `spp` from two seeds; per-sample time.
    let a = r
        .render(&prep, &settings(spp, bounces, 1))
        .map_err(|e| e.to_string())?;
    let b = r
        .render(&prep, &settings(spp, bounces, 2))
        .map_err(|e| e.to_string())?;
    row.raw("spp", spp.to_string());
    row.raw("bounces", bounces.to_string());
    row.num("noise_rel", noise(&a, &b));
    row.num("render_ms", a.diagnostics.render_s * 1e3);
    row.num(
        "ms_per_spp",
        0.5 * (a.diagnostics.render_s + b.diagnostics.render_s) * 1e3 / f64::from(spp),
    );
    row.num(
        "mrays_per_s",
        0.5 * (a.diagnostics.mrays_per_s + b.diagnostics.mrays_per_s),
    );
    if let Some(fp) = full.as_ref() {
        // Image-error budget: PSNR against a 4×-spp full-detail reference (another seed), for
        // full detail and for LOD at the same spp; silhouette = object-id disagreement.
        let reference = r
            .render(fp, &settings(4 * spp, bounces, 9))
            .map_err(|e| e.to_string())?;
        let f1 = r
            .render(fp, &settings(spp, bounces, 1))
            .map_err(|e| e.to_string())?;
        let pf = forma_render::metrics::psnr_linear(&f1.color, &reference.color);
        let pl = forma_render::metrics::psnr_linear(&a.color, &reference.color);
        row.num("lod_psnr_full_db", pf);
        row.num("lod_psnr_lod_db", pl);
        row.num("lod_psnr_loss_db", pf - pl);
        let ids = f1
            .object_id
            .iter()
            .zip(&a.object_id)
            .filter(|(x, y)| x != y)
            .count();
        row.num(
            "lod_silhouette_px_frac",
            ids as f64 / f1.object_id.len() as f64,
        );
    }
    if let (Some(p), true) = (&img, ref_spp > 0) {
        // A distinct seed per mode, so flat and two-level references are independent.
        let seed = match mode.as_str() {
            "flat" => 7,
            "two" => 8,
            _ => 9,
        };
        let t = Instant::now();
        let rf = r
            .render(&prep, &settings(ref_spp, bounces, seed))
            .map_err(|e| e.to_string())?;
        row.raw("ref_spp", ref_spp.to_string());
        row.num("ref_render_ms", ms(t));
        rf.save_pfm(format!("{p}_ref.pfm"))
            .map_err(|e| e.to_string())?;
    }
    if let Some(p) = &img {
        a.save_png(format!("{p}.png")).map_err(|e| e.to_string())?;
        a.save_pfm(format!("{p}.pfm")).map_err(|e| e.to_string())?;
        forma_render::output::png::write_ids(
            Path::new(&format!("{p}_id.png")),
            a.width,
            a.height,
            &a.object_id,
        )
        .map_err(|e| e.to_string())?;
        // Moving-part mask (ids of moving instances) for the silhouette check.
        let mv: std::collections::HashSet<u32> = moving
            .iter()
            .map(|&i| sc.instances[i as usize].object_id)
            .collect();
        let mask: Vec<[f32; 3]> = a
            .object_id
            .iter()
            .map(|id| if mv.contains(id) { [1.0; 3] } else { [0.0; 3] })
            .collect();
        forma_render::output::pfm::write_pfm(
            Path::new(&format!("{p}_mask.pfm")),
            a.width,
            a.height,
            &mask,
        )
        .map_err(|e| e.to_string())?;
        if mode == "lod" {
            let lv = forma_render::lod::level_image(&prep, &a);
            forma_render::output::png::write_srgb(
                Path::new(&format!("{p}_lod.png")),
                a.width,
                a.height,
                &lv,
                0.0,
            )
            .map_err(|e| e.to_string())?;
        }
    }
    // Animation: per frame, move the moving instances and render `anim_spp`.
    let mut accel = Vec::with_capacity(frames);
    let mut total = Vec::with_capacity(frames);
    // Per-frame split: the renderer's own render time (diagnostics) vs the whole call.
    let mut core = Vec::with_capacity(frames);
    let mut call = Vec::with_capacity(frames);
    let mut flicker: Vec<f64> = Vec::new();
    let mut switches = 0usize;
    let level_state = |p: &forma_render::Prepared| -> Vec<u8> {
        p.instancing()
            .and_then(|s| s.lod.as_ref())
            .map(|l| l.prev.clone())
            .unwrap_or_default()
    };
    let mut last_levels = level_state(&prep);
    let mut prev: Option<(RenderOutput, RenderOutput)> = None;
    let mut tf: Vec<Affine> = sc.instances.iter().map(|i| i.transform).collect();
    for f in anim.iter().take(frames) {
        let t = Instant::now();
        for (k, &id) in moving.iter().enumerate() {
            tf[id as usize] = f[k];
        }
        if let Some(fs) = flat_scene.as_mut() {
            // Flat: write the moved world-space copies, refit (or rebuild) the one BVH.
            let mut next = fs.clone();
            let mut mi = 0;
            for (id, inst) in sc.instances.iter().enumerate() {
                if !inst.visible {
                    continue;
                }
                if moving.binary_search(&(id as u32)).is_ok() {
                    let m = &sc.meshes[inst.mesh as usize];
                    let t = tf[id];
                    next.meshes[mi].positions = Arc::new(
                        m.positions
                            .iter()
                            .map(|p| t.point(forma_render::math::V3::from_arr(*p)).arr())
                            .collect(),
                    );
                }
                mi += 1;
            }
            r.update(&mut prep, &next).map_err(|e| e.to_string())?;
        } else {
            instances::set_transforms(&mut prep, &tf).map_err(|e| e.to_string())?;
        }
        let acc_ms = ms(t);
        let lv = level_state(&prep);
        switches += lv.iter().zip(&last_levels).filter(|(a, b)| a != b).count();
        last_levels = lv;
        let tc = Instant::now();
        let o = r
            .render(&prep, &settings(anim_spp, bounces, 3))
            .map_err(|e| e.to_string())?;
        call.push(ms(tc));
        core.push(o.diagnostics.render_s * 1e3);
        accel.push(acc_ms);
        total.push(ms(t));
        if let Some(fp) = full.as_mut() {
            // Flicker: frame-to-frame change of the LOD render not explained by the
            // full-detail render's own change (same seed every frame, so noise is common).
            instances::set_transforms(fp, &tf).map_err(|e| e.to_string())?;
            let of = r
                .render(fp, &settings(anim_spp, bounces, 3))
                .map_err(|e| e.to_string())?;
            if let Some((pl, pf)) = &prev {
                let (mut dl, mut df) = (0.0f64, 0.0f64);
                for i in 0..o.color.len() {
                    for c in 0..3 {
                        dl += (f64::from(o.color[i][c]) - f64::from(pl.color[i][c])).abs();
                        df += (f64::from(of.color[i][c]) - f64::from(pf.color[i][c])).abs();
                    }
                }
                flicker.push(dl / df.max(1e-12));
            }
            prev = Some((o, of));
        }
    }
    if !flicker.is_empty() {
        // Ratio of the LOD sequence's frame-to-frame change to the full-detail sequence's
        // (same seed each frame): 1 = no extra temporal change; popping shows as spikes.
        let mean = flicker.iter().sum::<f64>() / flicker.len() as f64;
        row.num("lod_temporal_ratio_mean", mean);
        row.num(
            "lod_temporal_ratio_max",
            flicker.iter().copied().fold(0.0, f64::max),
        );
        row.raw("lod_level_switches", switches.to_string());
    }
    if !total.is_empty() {
        let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
        let mut sorted = total.clone();
        sorted.sort_by(f64::total_cmp);
        row.raw("anim_frames", total.len().to_string());
        row.raw("anim_spp", anim_spp.to_string());
        row.num("anim_frame_ms_mean", mean(&total));
        row.num("anim_frame_ms_median", sorted[sorted.len() / 2]);
        row.num("anim_accel_ms_mean", mean(&accel));
        row.num("anim_accel_share", mean(&accel) / mean(&total));
        row.num("anim_render_call_ms_mean", mean(&call));
        row.num("anim_render_core_ms_mean", mean(&core));
    }
    row.num("peak_rss_mb", peak_rss_mb());
    row.num("loadavg_end", loadavg());
    row.raw("threads", r.info().cpu_threads.to_string());
    Ok(row.json())
}

/// Traversal only: primary rays (4 per pixel, jittered) and, from their hits, shadow rays toward
/// the first sun (any-hit) and one cosine-distributed bounce ray (closest hit). Reports Mrays/s
/// per kind on all threads; `--mode flat|two`.
fn trace_bench(dir: &Path, args: &[String]) -> Res<String> {
    use forma_render::math::{onb, v3, V3};
    use rayon::prelude::*;
    let mode = arg_s(args, "--mode").unwrap_or_else(|| "two".into());
    let reps: usize = arg(args, "--reps", 3);
    let (sc, _, _) = load(dir)?;
    let prep = if mode == "flat" {
        instances::prepare_frame(&sc.flatten(), AccelMode::Flat).map_err(|e| e.to_string())?
    } else {
        instances::prepare(&sc).map_err(|e| e.to_string())?
    };
    let geo = prep.geo();
    let (w, h) = (sc.camera.resolution[0], sc.camera.resolution[1]);
    let cam = forma_render::scene::camera::pack_camera(&sc.camera);
    let sun = sc
        .lights
        .iter()
        .find_map(|l| match l {
            forma_world::film::Light::Sun { direction, .. } => {
                Some(V3::from_arr(*direction).norm())
            }
            _ => None,
        })
        .unwrap_or(v3(0.3, -0.4, 0.8).norm());
    let mut rays = Vec::new();
    for y in 0..h {
        for x in 0..w {
            for k in 0..4u32 {
                let j = forma_render::rng::pcg_hash(y * w + x + k * 7919);
                let (jx, jy) = ((j & 0xffff) as f32 / 65536.0, (j >> 16) as f32 / 65536.0);
                let r = forma_render::scene::camera::camera_ray(
                    &cam,
                    w,
                    h,
                    x as f32 + jx,
                    y as f32 + jy,
                );
                rays.push((r.o, r.d, r.tmax));
            }
        }
    }
    let time = |f: &(dyn Fn() -> u64 + Sync)| -> (f64, u64) {
        let mut best = f64::MAX;
        let mut n = 0;
        for _ in 0..reps {
            let t = Instant::now();
            n = f();
            best = best.min(t.elapsed().as_secs_f64());
        }
        (best, n)
    };
    let (tp, np) = time(&|| {
        rays.par_iter()
            .map(|&(o, d, tm)| u64::from(geo.trace(o, d, tm, false).tri != NONE))
            .sum::<u64>()
            * 0
            + rays.len() as u64
    });
    // Secondary rays from the hits.
    let hits: Vec<(V3, V3, V3)> = rays
        .par_iter()
        .filter_map(|&(o, d, tm)| {
            let hh = geo.trace(o, d, tm, false);
            (hh.tri != NONE).then(|| {
                let tr = geo.hit_tri(&hh);
                let (p, e) = geo.hit_point(&hh, &tr, o, d);
                let mut n = tr.e1.cross(tr.e2).norm();
                if n.dot(d) > 0.0 {
                    n = n * -1.0;
                }
                (forma_render::accel::trace::offset_by(p, n, e), n, d)
            })
        })
        .collect();
    let (ts, ns) = time(&|| {
        hits.par_iter()
            .map(|&(p, _, _)| u64::from(geo.occluded(p, sun, f32::MAX)))
            .count() as u64
    });
    let bounce: Vec<(V3, V3)> = hits
        .iter()
        .enumerate()
        .map(|(i, &(p, n, _))| {
            let j = forma_render::rng::pcg_hash(i as u32 ^ 0x9e37_79b9);
            let (u1, u2) = ((j & 0xffff) as f32 / 65536.0, (j >> 16) as f32 / 65536.0);
            let (t, b) = onb(n);
            let r = u1.sqrt();
            let ph = 6.283_185 * u2;
            (
                p,
                (t * (r * ph.cos()) + b * (r * ph.sin()) + n * (1.0 - u1).max(0.0).sqrt()).norm(),
            )
        })
        .collect();
    let (tb, nb) = time(&|| {
        bounce
            .par_iter()
            .map(|&(p, d)| u64::from(geo.trace(p, d, f32::MAX, false).tri != NONE))
            .count() as u64
    });
    if let Some(two) = prep.instancing().map(|i| &i.two) {
        let mut st = forma_render::accel::tlas::TraceStats::default();
        for &(p, d) in bounce.iter().take(100_000) {
            two.trace_stats(p, d, f32::MAX, false, &mut st);
        }
        let n = bounce.len().min(100_000) as f64;
        eprintln!(
            "bounce per ray: inner nodes {:.1}, tlas leaves {:.1}, instances {:.1}, blas leaves {:.1}, tris {:.1}",
            st.inner_nodes as f64 / n,
            st.tlas_nodes as f64 / n,
            st.instances as f64 / n,
            st.blas_nodes as f64 / n,
            st.tris as f64 / n
        );
    }
    Ok(format!(
        "{{\"mode\":\"{mode}\",\"primary_mrays\":{:.3},\"shadow_mrays\":{:.3},\"bounce_mrays\":{:.3},\"rays\":[{np},{ns},{nb}],\"threads\":{}}}",
        np as f64 / tp / 1e6,
        ns as f64 / ts / 1e6,
        nb as f64 / tb / 1e6,
        rayon::current_num_threads()
    ))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let res = (|| -> Res<String> {
        let cmd = args
            .get(1)
            .ok_or("usage: dense-bench stats|export|ours …")?;
        let w: u32 = arg(&args, "--w", 480);
        let h: u32 = arg(&args, "--h", 270);
        let seed: u64 = arg(&args, "--seed", 1);
        match cmd.as_str() {
            "stats" => {
                let name = args.get(2).ok_or("scene name")?;
                let t = Instant::now();
                let d = scenes::by_name(name, w, h, seed).ok_or("unknown scene")?;
                let s = &d.scene;
                Ok(format!(
                    "{{\"scene\":\"{name}\",\"gen_ms\":{:.1},\"instances\":{},\"moving\":{},\"unique_meshes\":{},\"unique_triangles\":{},\"instanced_triangles\":{},\"peak_rss_mb\":{:.0}}}",
                    ms(t),
                    s.instances.len(),
                    d.motion.len(),
                    s.meshes.len(),
                    s.meshes.iter().map(|m| m.tris.len() as u64).sum::<u64>(),
                    s.instanced_triangles(),
                    peak_rss_mb()
                ))
            }
            "export" => {
                let name = args.get(2).ok_or("scene name")?;
                let dir = PathBuf::from(args.get(3).ok_or("output dir")?);
                let frames: u32 = arg(&args, "--frames", 100);
                let d = scenes::by_name(name, w, h, seed).ok_or("unknown scene")?;
                export(&d, &dir, frames)?;
                Ok(format!("{{\"exported\":\"{}\"}}", dir.display()))
            }
            "ours" => {
                let dir = PathBuf::from(args.get(2).ok_or("export dir")?);
                ours(&dir, &args)
            }
            "trace" => {
                let dir = PathBuf::from(args.get(2).ok_or("export dir")?);
                trace_bench(&dir, &args)
            }
            _ => Err(format!("unknown command {cmd}")),
        }
    })();
    match res {
        Ok(j) => {
            println!("{j}");
            if let Some(o) = arg_s(&args, "--out") {
                if let Ok(mut f) = std::fs::OpenOptions::new()
                    .create(true)
                    .append(true)
                    .open(o)
                {
                    let _ = writeln!(f, "{j}");
                }
            }
        }
        Err(e) => {
            eprintln!("dense-bench: {e}");
            std::process::exit(1);
        }
    }
}
