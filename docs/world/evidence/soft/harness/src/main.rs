//! `soft-harness cost [cloth|rope|all]` — ms per output frame of cloth and rope, with the load average.
//! `soft-harness render <out_dir> [shot]` — three seeded scenes as contact sheets (forma-render).

use std::sync::Arc;
use std::time::Instant;

use forma_render::{Backend, RenderSettings, Renderer, Tier};
use forma_world::film::{FilmCamera, FrameMesh, FrameScene, Light, SurfaceMaterial, WorldLight};
use forma_world::math::{Pose, M3, V3};
use forma_world::sim::soft::{simulate_soft, SoftOptions, SoftSim};
use forma_world::types::{Body, BodyKind, ColliderShape, MassProps, PhysMaterial, Provenance, TriMeshData, World, WorldRules};
use forma_world::world::soft::{grid_mesh, ClothShape, ClothSpec, Fidelity, Pin, PinAt, RopeSpec, SoftScene};

fn load() -> String {
    std::fs::read_to_string("/proc/loadavg")
        .map(|s| s.split_whitespace().take(3).collect::<Vec<_>>().join(" "))
        .unwrap_or_default()
}

fn body(name: &str, kind: BodyKind, collider: ColliderShape, pose: Pose, mass: f64, inertia: V3, mu: f64) -> Body {
    Body {
        name: name.into(),
        kind,
        mesh: Arc::new(TriMeshData::default()),
        rest: pose,
        collider,
        mass: MassProps { mass, volume: 0.0, com_local: V3::ZERO, inertia_local: M3::from_diagonal(inertia), how: Provenance::Exact },
        material: PhysMaterial { name: "harness".into(), density: 1000.0, friction: mu, restitution: 0.0, how: Provenance::Exact },
        notes: vec![],
    }
}

fn fixed_box(name: &str, c: V3, half: V3, mu: f64) -> Body {
    body(name, BodyKind::Static, ColliderShape::Box { half }, Pose::from_translation(c), 0.0, V3::ZERO, mu)
}

fn dyn_box(name: &str, c: V3, half: V3, m: f64, mu: f64) -> Body {
    let (x, y, z) = (half.x * half.x, half.y * half.y, half.z * half.z);
    body(name, BodyKind::Dynamic, ColliderShape::Box { half }, Pose::from_translation(c), m, V3::new(y + z, x + z, x + y) * (m / 3.0), mu)
}

fn cylinder_points(r: f64, h: f64, n: usize) -> Vec<V3> {
    let mut p = Vec::new();
    for k in 0..n {
        let a = std::f64::consts::TAU * k as f64 / n as f64;
        p.push(V3::new(r * a.cos(), r * a.sin(), -0.5 * h));
        p.push(V3::new(r * a.cos(), r * a.sin(), 0.5 * h));
    }
    p
}

fn world(bodies: Vec<Body>, rules: WorldRules) -> World {
    World { rules, bodies, characters: vec![], fps: 24.0, frame_start: 1 }
}

// ---------------------------------------------------------------- cost

fn cost(what: &str) {
    println!("| case | particles | self-collision | ms/frame (24 fps) | load avg (1/5/15) before → after |");
    println!("|---|---|---|---|---|");
    for n in [5000usize, 10000, 20000].into_iter().filter(|_| what != "rope") {
        for self_col in [false, true] {
            let side = 1.2;
            let m = (n as f64).sqrt().round() as usize;
            let edge = side / (m - 1) as f64;
            let (verts, tris, _) = grid_mesh(V3::new(-0.5 * side, -0.5 * side, 0.75), V3::new(side, 0.0, 0.0), V3::new(0.0, side, 0.0), edge * 0.999, n + 4 * m);
            let w = world(
                vec![
                    fixed_box("ground", V3::new(0.0, 0.0, -0.5), V3::new(3.0, 3.0, 0.5), 0.6),
                    body("ball", BodyKind::Static, ColliderShape::Sphere { r: 0.35 }, Pose::from_translation(V3::new(0.0, 0.0, 0.35)), 0.0, V3::ZERO, 0.5),
                ],
                WorldRules::default(),
            );
            let mut spec = ClothSpec::new("cloth", ClothShape::Mesh { verts, tris }, "cotton");
            spec.self_collision = self_col;
            let mut scene = SoftScene::new();
            scene.add_cloth(spec).expect("cloth");
            let mut o = SoftOptions::for_world(&w);
            o.fidelity = Fidelity::Final;
            let mut sim = SoftSim::new(&w, &scene, &o).expect("sim");
            let np = sim.objects()[0].settings.particles;
            // Drop onto the ball first (contact everywhere afterwards), then time 1 s.
            sim.run_until(0.5);
            let l0 = load();
            let t0 = Instant::now();
            sim.run_until(1.5);
            let ms = t0.elapsed().as_secs_f64() * 1e3 / 24.0;
            println!("| cloth draped on a ball | {np} | {} | {ms:.1} | {l0} → {} |", if self_col { "on" } else { "off" }, load());
        }
    }
    for segs in [100usize, 1000].into_iter().filter(|_| what != "cloth") {
        let s = Fidelity::Final.rope_segment();
        let len = segs as f64 * s;
        let span = 0.8 * len;
        let a = V3::new(-0.5 * span, 0.0, len);
        let b = V3::new(0.5 * span, 0.0, len);
        let w = world(vec![fixed_box("ground", V3::new(0.0, 0.0, -0.5), V3::new(50.0, 50.0, 0.5), 0.6)], WorldRules::default());
        let mut scene = SoftScene::new();
        scene
            .add_rope(RopeSpec::between("rope", a, b, len * (1.0 - 1e-9), V3::Z, "hemp_rope").pin(Pin::world(PinAt::Start)).pin(Pin::world(PinAt::End)))
            .expect("rope");
        let mut o = SoftOptions::for_world(&w);
        o.fidelity = Fidelity::Final;
        o.sim.profile.can_sleep = false;
        let mut sim = SoftSim::new(&w, &scene, &o).expect("sim");
        // Kick it so it swings while timed.
        let h = sim.objects()[0].handle;
        let n = sim.objects()[0].settings.particles;
        {
            let sb = &mut sim.engine_mut().physics_mut().soft_bodies[h];
            for i in 1..n - 1 {
                sb.set_particle_velocity(i, V3::new(0.0, 1.0, 0.0));
            }
        }
        let l0 = load();
        let t0 = Instant::now();
        sim.run_until(1.0);
        let ms = t0.elapsed().as_secs_f64() * 1e3 / 24.0;
        println!("| rope swinging, pinned both ends | {n} ({} segments) | n/a | {ms:.2} | {l0} → {} |", n - 1, load());
    }
}

// ---------------------------------------------------------------- render

fn mat(name: &str, c: [f32; 3], rough: f32) -> SurfaceMaterial {
    SurfaceMaterial { name: name.into(), base_color: c, metallic: 0.0, roughness: rough, emission: [0.0; 3], how: Provenance::Exact }
}

fn f32a(p: V3) -> [f32; 3] {
    [p.x as f32, p.y as f32, p.z as f32]
}

/// World-space render mesh of a collider at `pose` (boxes and convex prisms).
fn collider_mesh(shape: &ColliderShape, pose: &Pose) -> (Vec<V3>, Vec<[u32; 3]>) {
    match shape {
        ColliderShape::Box { half } => {
            let v: Vec<V3> = (0..8)
                .map(|c| pose * V3::new(if c & 1 == 0 { -half.x } else { half.x }, if c & 2 == 0 { -half.y } else { half.y }, if c & 4 == 0 { -half.z } else { half.z }))
                .collect();
            let t = vec![[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]];
            (v, t)
        }
        ColliderShape::Convex { points } => {
            // Prism points come in (bottom, top) pairs around the axis.
            let n = points.len() / 2;
            let mut v: Vec<V3> = points.iter().map(|p| pose * *p).collect();
            let (cb, ct) = (v.len() as u32, v.len() as u32 + 1);
            let lo = points.iter().step_by(2).fold(V3::ZERO, |s, p| s + *p) / n as f64;
            let hi = points.iter().skip(1).step_by(2).fold(V3::ZERO, |s, p| s + *p) / n as f64;
            v.push(pose * lo);
            v.push(pose * hi);
            let mut t = Vec::new();
            for k in 0..n {
                let (b0, t0) = ((2 * k) as u32, (2 * k + 1) as u32);
                let (b1, t1) = ((2 * ((k + 1) % n)) as u32, (2 * ((k + 1) % n) + 1) as u32);
                t.push([b0, b1, t1]);
                t.push([b0, t1, t0]);
                t.push([cb, b1, b0]);
                t.push([ct, t0, t1]);
            }
            (v, t)
        }
        ColliderShape::Sphere { r } => {
            let (nu, nv) = (32, 16);
            let mut v = Vec::new();
            for j in 0..=nv {
                let th = std::f64::consts::PI * j as f64 / nv as f64;
                for i in 0..nu {
                    let ph = std::f64::consts::TAU * i as f64 / nu as f64;
                    v.push(pose * V3::new(r * th.sin() * ph.cos(), r * th.sin() * ph.sin(), r * th.cos()));
                }
            }
            let mut t = Vec::new();
            for j in 0..nv {
                for i in 0..nu {
                    let a = (j * nu + i) as u32;
                    let b = (j * nu + (i + 1) % nu) as u32;
                    let c = ((j + 1) * nu + i) as u32;
                    let d = ((j + 1) * nu + (i + 1) % nu) as u32;
                    t.push([a, c, b]);
                    t.push([b, c, d]);
                }
            }
            (v, t)
        }
        _ => (Vec::new(), Vec::new()),
    }
}

struct Shot {
    name: &'static str,
    world: World,
    scene: SoftScene,
    looks: Vec<(String, [f32; 3], f32)>,
    eye: V3,
    target: V3,
    duration: f64,
    frames: [usize; 4],
}

fn frame_scene(shot: &Shot, run: &forma_world::sim::soft::SoftRun, f: usize, res: [u32; 2]) -> FrameScene {
    let mut camera = FilmCamera::look_at(shot.eye, shot.target, res);
    camera.lens_mm = 35.0;
    let mut scene = FrameScene {
        frame: f as i32,
        meshes: vec![],
        materials: vec![],
        lights: vec![Light::Sun { direction: [0.4, -0.3, 0.87], irradiance: [3.0, 2.9, 2.7], angle: 0.05 }],
        world: WorldLight { radiance: [0.35, 0.4, 0.5] },
        camera,
        notes: vec![],
    };
    for (i, b) in shot.world.bodies.iter().enumerate() {
        let pose = run.rigid.frames[f][i];
        let (v, t) = collider_mesh(&b.collider, &pose);
        if t.is_empty() {
            continue;
        }
        let (c, r) = shot.looks.iter().find(|l| l.0 == b.name).map(|l| (l.1, l.2)).unwrap_or(([0.6, 0.6, 0.6], 0.6));
        scene.materials.push(mat(&b.name, c, r));
        let m = scene.materials.len() as u32 - 1;
        scene.meshes.push(FrameMesh {
            name: b.name.clone(),
            object_id: 1 + i as u32,
            positions: Arc::new(v.iter().map(|p| f32a(*p)).collect()),
            tris: Arc::new(t),
            normals: None,
            tri_material: Arc::new(vec![m]),
            topology_key: 0x5eed_0000 + i as u64,
            deforming: !matches!(b.kind, BodyKind::Static),
        });
    }
    forma_world::film_build::soft::append(&mut scene, &run.objects, &run.frames[f].positions);
    scene
}

fn to_srgb(x: f32) -> u8 {
    let x = x.clamp(0.0, 1.0);
    let s = if x <= 0.003_130_8 { 12.92 * x } else { 1.055 * x.powf(1.0 / 2.4) - 0.055 };
    (s * 255.0 + 0.5) as u8
}

fn render_shot(shot: &Shot, out: &std::path::Path, renderer: &Renderer) {
    let mut o = SoftOptions::for_world(&shot.world);
    o.sim.duration = shot.duration;
    o.sim.seed = 7;
    o.fidelity = Fidelity::Preview;
    let t0 = Instant::now();
    let run = simulate_soft(&shot.world, &shot.scene, &o).expect("simulate");
    let sim_s = t0.elapsed().as_secs_f64();
    let res = [480u32, 320u32];
    let (cw, ch) = (res[0] * 2, res[1] * 2);
    let mut sheet = vec![0u8; (cw * ch * 3) as usize];
    let mut settings = RenderSettings::tier(Tier::Preview);
    settings.seed = 7;
    for (k, &f) in shot.frames.iter().enumerate() {
        let f = f.min(run.frames.len() - 1);
        let fs = frame_scene(shot, &run, f, res);
        let prep = renderer.prepare(&fs).expect("prepare");
        let img = renderer.render(&prep, &settings).expect("render");
        let (ox, oy) = ((k as u32 % 2) * res[0], (k as u32 / 2) * res[1]);
        for y in 0..res[1] {
            for x in 0..res[0] {
                let c = img.color[(y * res[0] + x) as usize];
                let o = (((oy + y) * cw + ox + x) * 3) as usize;
                for ch_ in 0..3 {
                    sheet[o + ch_] = to_srgb(c[ch_]);
                }
            }
        }
    }
    let path = out.join(format!("{}.png", shot.name));
    let file = std::io::BufWriter::new(std::fs::File::create(&path).expect("create"));
    let mut enc = png::Encoder::new(file, cw, ch);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header().expect("header").write_image_data(&sheet).expect("png");
    let findings: Vec<String> = run.findings.findings.iter().map(|f| format!("{} {} {:.4} {}", f.subject, f.code, f.value, f.unit)).collect();
    let times: Vec<String> = shot.frames.iter().map(|f| format!("{:.2}", run.frames[(*f).min(run.frames.len() - 1)].t)).collect();
    let note = format!(
        "{{\"shot\":\"{}\",\"seed\":7,\"fidelity\":\"preview\",\"frame_times_s\":[{}],\"sheet\":\"2x2, left-to-right, top-to-bottom\",\"sim_seconds\":{:.1},\"solver\":\"{}\",\"slept_at\":{:?},\"findings\":{:?},\"load\":\"{}\"}}\n",
        shot.name,
        times.join(","),
        sim_s,
        run.objects.iter().map(|o| o.settings.label()).collect::<Vec<_>>().join(" ; "),
        run.slept_at,
        findings,
        load()
    );
    std::fs::write(out.join(format!("{}.json", shot.name)), note.clone()).expect("note");
    print!("{note}");
}

fn shots() -> Vec<Shot> {
    let mut v = Vec::new();
    // 1. Tablecloth over a set table.
    {
        let top = 0.75;
        let mut bodies = vec![
            fixed_box("floor", V3::new(0.0, 0.0, -0.05), V3::new(3.0, 3.0, 0.05), 0.6),
            fixed_box("table", V3::new(0.0, 0.0, top - 0.02), V3::new(0.6, 0.4, 0.02), 0.5),
        ];
        for (i, (x, y)) in [(-0.5, -0.3), (0.5, -0.3), (-0.5, 0.3), (0.5, 0.3)].iter().enumerate() {
            bodies.push(fixed_box(&format!("leg{i}"), V3::new(*x, *y, 0.5 * (top - 0.04)), V3::new(0.03, 0.03, 0.5 * (top - 0.04)), 0.5));
        }
        // Plates and cups stand on the cloth: placed after it has landed (dynamic, dropped 2 cm).
        let mut w = world(bodies, WorldRules::default());
        w.rules.air_density = 1.225;
        let mut scene = SoftScene::new();
        scene.add_cloth(ClothSpec::over_body(&w, "tablecloth", "table", [1.6, 1.2], 0.03, "cotton").expect("spec")).expect("cloth");
        let skin = 0.008;
        for (i, (x, y)) in [(-0.3, -0.15), (0.3, 0.15)].iter().enumerate() {
            w.bodies.push(body(&format!("plate{i}"), BodyKind::Dynamic, ColliderShape::Convex { points: cylinder_points(0.12, 0.015, 24) }, Pose::from_translation(V3::new(*x, *y, top + skin + 0.06)), 0.4, V3::new(1.4e-3, 1.4e-3, 2.9e-3), 0.4));
            w.bodies.push(body(&format!("cup{i}"), BodyKind::Dynamic, ColliderShape::Convex { points: cylinder_points(0.04, 0.09, 16) }, Pose::from_translation(V3::new(x + 0.18, *y, top + skin + 0.1)), 0.25, V3::new(2.7e-4, 2.7e-4, 2.0e-4), 0.4));
        }
        let looks = vec![
            ("floor".into(), [0.35, 0.3, 0.25], 0.8),
            ("table".into(), [0.45, 0.28, 0.15], 0.5),
            ("plate0".into(), [0.9, 0.9, 0.88], 0.2),
            ("plate1".into(), [0.9, 0.9, 0.88], 0.2),
            ("cup0".into(), [0.2, 0.35, 0.6], 0.3),
            ("cup1".into(), [0.6, 0.2, 0.2], 0.3),
        ];
        v.push(Shot { name: "tablecloth", world: w, scene, looks, eye: V3::new(1.8, -1.6, 1.5), target: V3::new(0.0, 0.0, 0.55), duration: 4.0, frames: [0, 8, 24, 96] });
    }
    // 2. Hanging sign: a board on two ropes from a beam, a weight hung below it.
    {
        let beam_z = 2.0;
        let bodies = vec![
            fixed_box("floor", V3::new(0.0, 0.0, -0.05), V3::new(3.0, 3.0, 0.05), 0.6),
            fixed_box("beam", V3::new(0.0, 0.0, beam_z + 0.05), V3::new(0.8, 0.05, 0.05), 0.5),
            dyn_box("sign", V3::new(0.0, 0.0, 1.35), V3::new(0.35, 0.02, 0.15), 3.0, 0.5),
            dyn_box("weight", V3::new(0.0, 0.0, 0.85), V3::new(0.06, 0.06, 0.06), 2.0, 0.5),
        ];
        let w = world(bodies, WorldRules { air_density: 1.225, ..WorldRules::default() });
        let mut scene = SoftScene::new();
        for (name, x) in [("left", -0.3), ("right", 0.3)] {
            scene
                .add_rope(RopeSpec::new(name, vec![V3::new(x, 0.0, beam_z), V3::new(x * 0.9, 0.0, 1.5)], "hemp_rope").pin(Pin::world(PinAt::Start)).pin(Pin::body(PinAt::End, "sign")))
                .expect("rope");
        }
        scene
            .add_rope(RopeSpec::new("drop", vec![V3::new(0.0, 0.0, 1.2), V3::new(0.0, 0.0, 0.91)], "nylon_rope").pin(Pin::body(PinAt::Start, "sign")).pin(Pin::body(PinAt::End, "weight")))
            .expect("rope");
        let looks = vec![("floor".into(), [0.3, 0.3, 0.3], 0.8), ("beam".into(), [0.35, 0.22, 0.12], 0.6), ("sign".into(), [0.75, 0.6, 0.2], 0.5), ("weight".into(), [0.15, 0.15, 0.17], 0.4)];
        v.push(Shot { name: "hanging_sign", world: w, scene, looks, eye: V3::new(1.2, -2.6, 1.6), target: V3::new(0.0, 0.0, 1.35), duration: 3.0, frames: [0, 6, 18, 72] });
    }
    // 3. Flag in wind.
    {
        let bodies = vec![
            fixed_box("floor", V3::new(0.0, 0.0, -0.05), V3::new(3.0, 3.0, 0.05), 0.6),
            body("pole", BodyKind::Static, ColliderShape::Convex { points: cylinder_points(0.02, 2.6, 12) }, Pose::from_translation(V3::new(0.0, 0.0, 1.3)), 0.0, V3::ZERO, 0.5),
        ];
        let w = world(bodies, WorldRules { air_density: 1.225, wind: V3::new(6.0, 1.0, 0.0), ..WorldRules::default() });
        let corner = V3::new(0.03, 0.0, 1.9);
        let spec = ClothSpec::new("flag", ClothShape::Rect { corner, u: V3::new(0.9, 0.0, 0.0), v: V3::new(0.0, 0.0, 0.6) }, "polyester")
            .pin(Pin::world(PinAt::Nearest(corner)))
            .pin(Pin::world(PinAt::Nearest(corner + V3::new(0.0, 0.0, 0.6))))
            .pin(Pin::world(PinAt::Nearest(corner + V3::new(0.0, 0.0, 0.3))));
        let mut scene = SoftScene::new();
        scene.add_cloth(spec).expect("flag");
        let looks = vec![("floor".into(), [0.3, 0.35, 0.25], 0.9), ("pole".into(), [0.7, 0.7, 0.72], 0.3)];
        v.push(Shot { name: "flag_in_wind", world: w, scene, looks, eye: V3::new(1.0, -3.2, 1.9), target: V3::new(0.45, 0.0, 2.0), duration: 3.0, frames: [0, 12, 36, 72] });
    }
    v
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    match args.get(1).map(String::as_str) {
        Some("cost") => cost(args.get(2).map(String::as_str).unwrap_or("all")),
        Some("render") => {
            let out = std::path::PathBuf::from(args.get(2).cloned().unwrap_or_else(|| ".".into()));
            let renderer = Renderer::new(Backend::Auto).expect("renderer");
            let only = args.get(3).cloned();
            for s in shots().into_iter().filter(|s| only.as_deref().is_none_or(|o| o == s.name)) {
                render_shot(&s, &out, &renderer);
            }
        }
        _ => eprintln!("usage: soft-harness cost [cloth|rope|all] | render <out_dir> [shot]"),
    }
}
