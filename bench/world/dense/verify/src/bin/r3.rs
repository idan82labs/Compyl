//! Round 3 (builder head cfcd123): per-ray `t_err` rejection, floating origin, 4-wide traversal.

use super::*;
use forma_render::scenes::{box_rot, quad};

fn tilt_aff(t: V3) -> Affine {
    Affine::translate(t).compose(&Affine::trs(V3::ZERO, v3(1.0, 0.4, 0.0), 0.3, V3::ONE))
}

/// Shadow-mask comparison helper re-used from `adv`.
fn shadows_vs(reference: &RenderOutput, o: &RenderOutput) -> (f64, f64) {
    let (l, a, _) = super::adv::compare_shadows(reference, o);
    (l, a)
}

/// Instanced ground ×`gs` with boxes of 2–30 mm (instances of a unit cube), tilted, at `t`.
fn inst_ground(t: V3, gs: f32, part_scale: f32) -> InstancedScene {
    let fp = 0.01 * part_scale;
    let r = tilt_aff(t);
    let target = r.point(V3::ZERO);
    let eye = r.point(v3(0.35, -1.6, 0.9) * (6.0 * fp));
    let mut sc = base_scene(192, 120, eye, target);
    sc.camera.clip = [0.05 * f64::from(fp), 5000.0 * f64::from(fp)];
    sc.world.radiance = [0.0; 3];
    sc.materials.push(scenes::mat("g", [0.6, 0.6, 0.6], 0.0, 1.0));
    sc.meshes.push(md("quad", &quad(v3(-0.5, -0.5, 0.0), v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0)), 0));
    sc.meshes.push(md("cube", &box_rot(v3(-0.5, -0.5, 0.0), v3(0.5, 0.5, 1.0), 0.0), 0));
    sc.instances.push(Instance {
        mesh: 0,
        transform: r.compose(&Affine::trs(V3::ZERO, v3(0.0, 0.0, 1.0), 0.0, V3::splat(gs))),
        object_id: 1,
        binding: NONE,
        visible: true,
    });
    for (i, h) in [0.2f32, 0.5, 1.0, 3.0].iter().enumerate() {
        let c = v3((-1.5 + i as f32) * 2.5 * fp, 0.0, 0.0);
        sc.instances.push(Instance {
            mesh: 1,
            transform: r.compose(&Affine::trs(c, v3(0.0, 0.0, 1.0), 0.3, v3(fp, fp, *h * fp))),
            object_id: 2 + i as u32,
            binding: NONE,
            visible: true,
        });
    }
    let e = 30f32.to_radians();
    sc.lights.push(Light::Sun {
        direction: r.vector(v3(-0.6 * e.cos(), 0.8 * e.cos(), e.sin())).norm().arr(),
        irradiance: [3.0; 3],
        angle: 0.0,
    });
    sc
}

pub fn r3(_args: &[String]) {
    let r = cpu();
    let s = settings(16, 0, 3);
    // (c') instanced ground, both paths rendered around the camera.
    for &(gs, ps) in &[(200.0f32, 1.0f32), (1e5, 1.0), (200.0, 0.1)] {
        let reference = r.render(&instances::prepare_at_camera(&inst_ground(V3::ZERO, 2.0, ps)).expect("p"), &s).expect("r");
        for t in [V3::ZERO, v3(1e3, 1e3, 0.0), v3(1e4, 1e4, 0.0), v3(3e4, 0.0, 0.0)] {
            let sc = inst_ground(t, gs, ps);
            let two = r.render(&instances::prepare_at_camera(&sc).expect("p"), &s).expect("r");
            let two_world = r.render(&instances::prepare(&sc).expect("p"), &s).expect("r");
            let flat = r
                .render(&instances::prepare_frame_at_camera(&sc.flatten(), AccelMode::Flat).expect("p"), &s)
                .expect("r");
            let (l2, a2) = shadows_vs(&reference, &two);
            let (lw, aw) = shadows_vs(&reference, &two_world);
            let (lf, af) = shadows_vs(&reference, &flat);
            println!(
                "(c') ground ×{gs:e}, parts {:.0}–{:.0} mm at {:>6.0} m: two-level at camera lost {l2:5.1}% (acne {a2:4.1}%), two-level world coords {lw:5.1}% ({aw:4.1}%), flat at camera {lf:5.1}% ({af:4.1}%)",
                2.0 * ps, 30.0 * ps, t.x
            );
        }
    }
}

/// Does the per-ray `t_err` reject real occluders? Rays from points at distance `h` in front of
/// a large tilted wall (two triangles of half-size `l`) towards it at incidence `θ`; the wall
/// must be hit for every h > 0 (the ray does not start on the wall).
pub fn r3_occluder(_args: &[String]) {
    for &l in &[1.0f32, 100.0, 1e3, 1e4] {
        let mut b = scenes::Builder::new(scenes::camera(v3(0.0, -3.0, 1.0), V3::ZERO, 35.0, 32, 32));
        let m = b.mat(scenes::mat("w", [0.5, 0.5, 0.5], 0.0, 1.0));
        let r = tilt_aff(V3::ZERO);
        let mut wall = quad(v3(-l, -l, 0.0), v3(2.0 * l, 0.0, 0.0), v3(0.0, 2.0 * l, 0.0));
        for p in &mut wall.v {
            *p = r.point(*p);
        }
        b.add("wall", &wall, m, 1);
        let prep = instances::prepare_frame(&b.scene, AccelMode::Flat).expect("p");
        let g = prep.geo();
        let n = r.vector(v3(0.0, 0.0, 1.0)).norm();
        let mut line = format!("wall half-size {l:>6} m:");
        for &cos in &[1.0f32, 0.3, 0.05] {
            let mut first_ok = f32::NAN;
            for k in 0..60 {
                let h = 1e-6f32 * 10f32.powf(k as f32 / 10.0);
                // a point near the wall centre, h in front, ray towards the wall at incidence θ
                let tang = r.vector(v3(1.0, 0.3, 0.0)).norm();
                let d = (n * (-cos) + tang * (1.0 - cos * cos).sqrt()).norm();
                let mut ok = 0;
                for j in 0..20 {
                    let p0 = r.point(v3(0.1 * j as f32 - 1.0, 0.05 * j as f32, 0.0) * l.min(10.0) * 0.1);
                    let o = p0 + n * h;
                    let hit = g.trace(o, d, f32::MAX, false);
                    ok += usize::from(hit.tri != NONE);
                }
                if ok == 20 {
                    first_ok = h;
                    break;
                }
            }
            line += &format!(" cos θ={cos}: hit from h ≥ {first_ok:.1e} m;");
        }
        println!("t_err {line}");
    }
}

/// Floating origin: (1) the same scene at the origin and 1 km / 10 km / 30 km away (world f32
/// geometry, as an engine hands it over); (2) a camera dollying across re-base boundaries:
/// frame-to-frame change on re-base frames vs other frames, fresh prepare vs `update`.
pub fn r3_origin(_args: &[String]) {
    let r = cpu();
    let s = settings(16, 2, 4);
    let mk = |t: V3, cam_dx: f32| {
        let mut sc = dense_common::bolts(128, 80, 60, 5);
        for i in sc.instances.iter_mut() {
            i.transform = Affine::translate(t).compose(&i.transform);
        }
        sc.camera = scenes::camera(t + v3(cam_dx, -9.0, 6.0), t + v3(cam_dx, 0.0, 0.3), 35.0, 128, 80);
        sc
    };
    let o0 = r.render(&instances::prepare_at_camera(&mk(V3::ZERO, 0.0)).expect("p"), &s).expect("r");
    for t in [v3(1e3, 0.0, 0.0), v3(1e4, 1e4, 0.0), v3(3e4, 0.0, 0.0)] {
        let sc = mk(t, 0.0);
        let a = r.render(&instances::prepare_at_camera(&sc).expect("p"), &s).expect("r");
        let f = render(&sc.flatten(), &s); // renderer's own prepare (rebases)
        println!(
            "origin: bolts moved {:.0e} m: two-level at camera vs origin image {:.1} dB (bit-identical {}), flat via Renderer::prepare vs origin {:.1} dB; id px differing {}",
            t.x.max(t.y),
            psnr(&a.color, &o0.color),
            a.color == o0.color,
            psnr(&f.color, &o0.color),
            a.object_id.iter().zip(&o0.object_id).filter(|(x, y)| x != y).count()
        );
    }
    // (2) dolly: camera x from −1.2 m to +1.2 m in 0.1 m steps around t = 10 km (re-base at
    // x = ±0.5 when the rounded camera position changes), scene fixed.
    let t = v3(1e4, 1e4, 0.0);
    let mut prev: Option<(Vec<[f32; 3]>, [f64; 3])> = None;
    let mut prev0: Option<Vec<[f32; 3]>> = None;
    let mut fr = r.prepare(&mk(t, -1.2).flatten()).expect("p");
    for k in 0..25 {
        let dx = -1.2 + 0.1 * k as f32;
        let sc = mk(t, dx);
        let p = instances::prepare_at_camera(&sc).expect("p");
        let a = r.render(&p, &s).expect("r");
        r.update(&mut fr, &sc.flatten()).expect("u");
        let u = r.render(&fr, &s).expect("r");
        let z = r.render(&instances::prepare_at_camera(&mk(V3::ZERO, dx)).expect("p"), &s).expect("r");
        let d = |x: &[[f32; 3]], y: &[[f32; 3]]| mse(x, y).sqrt();
        let (dp, d0) = match (&prev, &prev0) {
            (Some((pa, _)), Some(pz)) => (d(&a.color, pa), d(&z.color, pz)),
            _ => (0.0, 0.0),
        };
        println!(
            "dolly dx={dx:+.1} origin {:?}: Δ frame (10 km) {dp:.5} vs Δ frame (same dolly at the origin) {d0:.5}; 10 km vs origin image {:.1} dB; Renderer::update path origin {:?} vs fresh {:.1} dB",
            p.origin(),
            psnr(&a.color, &z.color),
            fr.origin(),
            psnr(&u.color, &a.color)
        );
        prev = Some((a.color.clone(), p.origin()));
        prev0 = Some(z.color.clone());
    }
}

/// 4-wide vs binary on my scenes: random trees (with degenerate triangles), 10⁵ instances,
/// rays from inside and outside, closest and any-hit.
pub fn r3_wide(_args: &[String]) {
    for (name, sc) in [
        ("tree+degenerate", super::tree_scene_k(81, 400, 64, 64, true).0),
        ("tree clean", super::tree_scene_k(82, 400, 64, 64, false).0),
        ("bolts", dense_common::bolts(64, 64, 2000, 3)),
    ] {
        let p = instances::prepare(&sc).expect("p");
        let st = p.instancing().expect("i");
        let two = &st.two;
        let mut rr = Sm(9);
        let (mut n, mut diff, mut anyd) = (0usize, 0usize, 0usize);
        for _ in 0..300_000 {
            let o = v3(rr.range(-4.0, 4.0), rr.range(-4.0, 4.0), rr.range(-1.0, 4.0));
            let d = v3(rr.range(-1.0, 1.0), rr.range(-1.0, 1.0), rr.range(-1.0, 1.0)).norm();
            let tm = if rr.f() < 0.5 { f32::MAX } else { rr.range(0.01, 3.0) };
            let mut st1 = forma_render::accel::tlas::TraceStats::default();
            let a = two.trace(o, d, tm, false);
            let b = two.trace_stats_binary(o, d, tm, false, &mut st1);
            n += 1;
            if a.tri != b.tri || a.inst != b.inst || a.t.to_bits() != b.t.to_bits() || a.u.to_bits() != b.u.to_bits() || a.v.to_bits() != b.v.to_bits() {
                diff += 1;
            }
            let aa = two.trace(o, d, tm, true).tri != NONE;
            let bb = two.trace_stats_binary(o, d, tm, true, &mut st1).tri != NONE;
            anyd += usize::from(aa != bb);
        }
        println!("wide vs binary {name}: {n} rays, closest hits differing in any bit {diff}, any-hit verdicts differing {anyd}");
    }
}

/// Picture: instanced ground ×1e5 at the origin, two-level vs flat (direct sun).
pub fn r3_acne(_args: &[String]) {
    let r = cpu();
    let s = settings(16, 0, 3);
    let sc = inst_ground(V3::ZERO, 1e5, 1.0);
    let two = r.render(&instances::prepare_at_camera(&sc).expect("p"), &s).expect("r");
    let flat = r.render(&instances::prepare_frame_at_camera(&sc.flatten(), AccelMode::Flat).expect("p"), &s).expect("r");
    let small = r.render(&instances::prepare_at_camera(&inst_ground(V3::ZERO, 2.0, 1.0)).expect("p"), &s).expect("r");
    let (mw, mh, img) = montage(&[&small.color, &two.color, &flat.color], 192, 120);
    save_png(&format!("{}/r3_acne.png", outdir()), mw, mh, &img, 0.0);
    println!("saved");
}

/// Does `Renderer::update` follow the camera when it travels far (no re-prepare)?
pub fn r3_travel(_args: &[String]) {
    let r = cpu();
    let s = settings(16, 0, 3);
    let mk = |t: V3| {
        let mut b = scenes::Builder::new(scenes::camera(t + v3(0.35, -1.6, 0.9) * 0.06, t, 35.0, 192, 120));
        b.scene.camera.clip = [0.003, 50.0];
        let m = b.mat(scenes::mat("g", [0.6, 0.6, 0.6], 0.0, 1.0));
        b.add("ground", &quad(t + v3(-0.2, -0.2, 0.0), v3(0.4, 0.0, 0.0), v3(0.0, 0.4, 0.0)), m, 1);
        for (i, h) in [0.002f32, 0.005, 0.01, 0.03].iter().enumerate() {
            let c = t + v3((-1.5 + i as f32) * 0.025, 0.0, 0.0);
            b.add("box", &box_rot(c - v3(0.005, 0.005, 0.0), c + v3(0.005, 0.005, *h), 0.3), m, 2 + i as u32);
        }
        let e = 30f32.to_radians();
        b.scene.lights.push(Light::Sun { direction: v3(-0.6 * e.cos(), 0.8 * e.cos(), e.sin()).arr(), irradiance: [3.0; 3], angle: 0.0 });
        b.scene
    };
    let reference = r.render(&r.prepare(&mk(V3::ZERO)).expect("p"), &s).expect("r");
    let mut p = r.prepare(&mk(V3::ZERO)).expect("p");
    for x in [1e2f32, 1e3, 1e4, 3e4] {
        let sc = mk(v3(x, 0.0, 0.0));
        r.update(&mut p, &sc).expect("u");
        let a = r.render(&p, &s).expect("r");
        let fresh = r.render(&r.prepare(&sc).expect("p"), &s).expect("r");
        let (l, ac, _) = super::adv::compare_shadows(&reference, &a);
        let (lf, af, _) = super::adv::compare_shadows(&reference, &fresh);
        println!("travel to {x:e} m via Renderer::update: origin {:?}, shadow px lost {l:.1}% acne {ac:.1}%; fresh prepare: lost {lf:.1}% acne {af:.1}%", p.origin());
    }
}

/// Smooth-shaded instanced metal bolts (the warehouse's threaded bolt and its placement:
/// translate · rot_z(·+π/2) · rot_x(π/2)) on a floor, delta sun only. Writes a dense-bench-style
/// export (scene.json/.bin, instances.bin, dense.json, anim.bin) for Cycles and the Mitsuba
/// referee, and ours (two-level, flat, identity-instance two-level) as PFM + object ids.
pub fn r3_bolts(args: &[String]) {
    let dir = std::path::PathBuf::from(&args[0]);
    let smooth = !args.iter().any(|a| a == "--flat");
    let metal = !args.iter().any(|a| a == "--dielectric");
    std::fs::create_dir_all(&dir).expect("dir");
    let mut sc = base_scene(240, 160, v3(0.22, -0.30, 0.22), v3(0.0, 0.0, 0.0));
    sc.camera.clip = [0.01, 10.0];
    sc.world.radiance = [0.0; 3];
    sc.materials.push(scenes::mat("concrete", [0.45, 0.45, 0.43], 0.0, 0.8));
    sc.materials.push(if metal {
        scenes::mat("zinc", [0.8, 0.78, 0.7], 1.0, 0.35)
    } else {
        scenes::mat("plastic", [0.8, 0.78, 0.7], 0.0, 0.35)
    });
    sc.meshes.push(md("floor", &quad(v3(-1.0, -1.0, 0.0), v3(2.0, 0.0, 0.0), v3(0.0, 2.0, 0.0)), 0));
    let mut bolt = t36::bolt(0.012, 0.09, 48, 52);
    if !smooth {
        bolt.n = None;
    }
    sc.meshes.push(t36::mesh_data("bolt", &bolt, 1));
    sc.instances.push(Instance { mesh: 0, transform: Affine::IDENTITY, object_id: 1, binding: NONE, visible: true });
    let rot_z = |a: f32| Affine::trs(V3::ZERO, v3(0.0, 0.0, 1.0), a, V3::ONE);
    let mut rr = Sm(3);
    for k in 0..12u32 {
        let (i, j) = ((k % 4) as f32, (k / 4) as f32);
        let p = v3(-0.12 + 0.08 * i, -0.08 + 0.08 * j, 0.016);
        let t = if k % 3 == 2 {
            // standing, identity rotation: z up
            Affine::translate(v3(p.x, p.y, 0.09))
        } else {
            Affine::translate(p)
                .compose(&rot_z(rr.range(-0.3, 0.3) + std::f32::consts::FRAC_PI_2))
                .compose(&Affine::trs(V3::ZERO, v3(1.0, 0.0, 0.0), std::f32::consts::FRAC_PI_2, V3::ONE))
        };
        sc.instances.push(Instance { mesh: 1, transform: t, object_id: 2 + k, binding: NONE, visible: true });
    }
    sc.lights.push(Light::Sun { direction: v3(0.25916055, -0.4319342, 0.8638684).arr(), irradiance: [2.0, 1.92, 1.76], angle: 0.0 });
    // export
    let fs = FrameScene {
        frame: 0,
        meshes: sc
            .meshes
            .iter()
            .map(|m| forma_world::film::FrameMesh {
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
        materials: sc.materials.clone(),
        lights: sc.lights.clone(),
        world: sc.world,
        camera: sc.camera.clone(),
        notes: vec![],
    };
    forma_render::export::write(&fs, &dir).expect("export");
    let mut ib = Vec::new();
    for i in &sc.instances {
        ib.extend_from_slice(&i.mesh.to_le_bytes());
        ib.extend_from_slice(&i.object_id.to_le_bytes());
        for r in &i.transform.m {
            for c in r {
                ib.extend_from_slice(&c.to_le_bytes());
            }
        }
    }
    std::fs::write(dir.join("instances.bin"), ib).expect("ib");
    std::fs::write(dir.join("anim.bin"), Vec::<u8>::new()).expect("anim");
    std::fs::write(
        dir.join("dense.json"),
        format!("{{\"instances\":{},\"instanced_triangles\":{},\"frames\":0,\"moving\":[]}}", sc.instances.len(), sc.instanced_triangles()),
    )
    .expect("dense");
    let r = cpu();
    let s = settings(1024, 0, 1);
    let outs = [
        ("two", instances::prepare(&sc).expect("p")),
        ("flat", instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("p")),
        ("unique", instances::prepare_frame(&sc.flatten(), AccelMode::TwoLevelUnique).expect("p")),
    ];
    let mut imgs = vec![];
    for (name, p) in &outs {
        let o = r.render(p, &s).expect("r");
        o.save_pfm(dir.join(format!("ours_{name}.pfm"))).expect("pfm");
        let ids: Vec<u8> = o.object_id.iter().map(|&i| i as u8).collect();
        std::fs::write(dir.join(format!("ours_{name}.ids")), ids).expect("ids");
        imgs.push(o);
    }
    let bolt_px = |o: &RenderOutput| {
        let (mut s, mut n) = (0.0, 0);
        for (c, &id) in o.color.iter().zip(&o.object_id) {
            if id >= 2 {
                s += f64::from(c[0] + c[1] + c[2]) / 3.0;
                n += 1;
            }
        }
        s / n.max(1) as f64
    };
    println!(
        "bolts ({}, {}): mean bolt radiance two-level {:.5}, flat {:.5}, identity two-level {:.5}; two-level vs flat {:.1} dB",
        if smooth { "smooth" } else { "flat-shaded" },
        if metal { "metal" } else { "dielectric" },
        bolt_px(&imgs[0]),
        bolt_px(&imgs[1]),
        bolt_px(&imgs[2]),
        psnr(&imgs[0].color, &imgs[1].color)
    );
}

/// T36 scenes, direct light only: pixels the two-level path renders darker than the flat path
/// of the same frame (< 0.7×, flat above 5 % of its 99th percentile) — rotated-instance acne.
pub fn r3_t36_acne(args: &[String]) {
    let r = cpu();
    let s = settings(16, 0, 3);
    for name in args {
        let d = super::t36::by_name(name, 480, 270, 1).expect("scene");
        let two = r.render(&instances::prepare_at_camera(&d.scene).expect("p"), &s).expect("r");
        let flat = r
            .render(&instances::prepare_frame_at_camera(&d.scene.flatten(), AccelMode::Flat).expect("p"), &s)
            .expect("r");
        let mut l: Vec<f32> = flat.color.iter().map(|c| c[1]).collect();
        l.sort_by(f32::total_cmp);
        let p99 = l[l.len() * 99 / 100];
        let (mut n, mut dark, mut bright) = (0usize, 0usize, 0usize);
        for (a, b) in two.color.iter().zip(&flat.color) {
            if b[1] > 0.05 * p99 {
                n += 1;
                dark += usize::from(a[1] < 0.7 * b[1]);
                bright += usize::from(b[1] < 0.7 * a[1]);
            }
        }
        println!("{name}: lit px {n}, two-level darker than flat {:.3}%, brighter {:.3}%", 100.0 * dark as f64 / n as f64, 100.0 * bright as f64 / n as f64);
    }
}
