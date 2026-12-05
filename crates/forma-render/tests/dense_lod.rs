//! Deliverable 5 of the dense track: level of detail. Simplification chains (determinism,
//! watertightness, measured error), per-instance selection by projected pixel error, no popping
//! (monotone levels along a monotone camera path; hysteresis against jitter), the exact switch,
//! and the image-error budget (PSNR loss against full detail) on the machine scene and the
//! bolts scene.

mod common;
mod dense_common;
#[path = "../../../bench/world/dense/src/scenes.rs"]
mod dense_scenes;

use common::{heavy, loadavg, settings};
use dense_common::{bolts, mesh_data};
use forma_render::lod::{self, build_chain, simplify::open_edges, LodOptions};
use forma_render::math::v3;
use forma_render::scene::instances::{self, InstancedScene};
use forma_render::{Backend, RenderOutput, Renderer};

fn opts() -> LodOptions {
    LodOptions::default()
}

/// The bolts test scene with its bolt replaced by a high-resolution one (≈ 5k triangles,
/// threaded smooth shank) in the same place and size.
fn hi_bolts(w: u32, h: u32, n: usize, seed: u64) -> InstancedScene {
    let mut s = bolts(w, h, n, seed);
    let m = dense_scenes::bolt(0.25, 1.2, 48, 24);
    // Shank up: rotate π about x, then lift so the head sits on z = 0.
    let t = forma_render::accel::xform::Affine::translate(v3(0.0, 0.0, 0.175)).compose(
        &forma_render::accel::xform::Affine::trs(
            v3(0.0, 0.0, 0.0),
            v3(1.0, 0.0, 0.0),
            std::f32::consts::PI,
            v3(1.0, 1.0, 1.0),
        ),
    );
    let mut md = mesh_data("bolt_hi", &m, 1);
    md.positions = std::sync::Arc::new(
        md.positions
            .iter()
            .map(|p| t.point(forma_render::math::V3::from_arr(*p)).arr())
            .collect(),
    );
    md.normals = md.normals.map(|n| {
        std::sync::Arc::new(
            n.iter()
                .map(|p| t.vector(forma_render::math::V3::from_arr(*p)).norm().arr())
                .collect(),
        )
    });
    s.meshes[1] = md;
    s
}

#[test]
fn chains_are_deterministic_watertight_and_measured() {
    let cases = [
        (
            "gear (closed, flat shaded)",
            dense_scenes::gear(28, 0.95, 0.25),
        ),
        ("nut (closed, flat shaded)", dense_scenes::nut(0.09, 0.07)),
        (
            "bolt (smooth shank, open seam)",
            dense_scenes::bolt(0.05, 0.35, 48, 24),
        ),
        (
            "sphere (smooth)",
            forma_render::scenes::sphere(v3(0.0, 0.0, 0.0), 1.0, 64, 32, true),
        ),
    ];
    for (name, m) in cases {
        let md = mesh_data(name, &m, 0);
        let a = build_chain(&md, &opts());
        let b = build_chain(&md, &opts());
        assert_eq!(a.len(), b.len(), "{name}: deterministic level count");
        for ((x, ex, _), (y, ey, _)) in a.iter().zip(&b) {
            assert_eq!(
                *x.positions, *y.positions,
                "{name}: deterministic positions"
            );
            assert_eq!(*x.tris, *y.tris, "{name}: deterministic triangles");
            assert_eq!(ex.distance.to_bits(), ey.distance.to_bits());
        }
        let diag = {
            let b = md.bounds();
            (b.max - b.min).len()
        };
        let mut prev_tris = md.tris.len();
        let mut line = format!("{name}: {} tris", md.tris.len());
        for (k, (lv, dev, (open_in, open_out))) in a.iter().enumerate() {
            let err = dev.distance;
            line += &format!(
                " | L{} {} tris, err {:.2e} ({:.3}% of diag), normals {:.1}°, open edges {open_in}→{open_out}",
                k + 1,
                lv.tris.len(),
                err,
                100.0 * err / diag,
                dev.normal_mean.to_degrees()
            );
            assert!(lv.tris.len() < prev_tris, "{name}: each level is smaller");
            assert!(err.is_finite() && err >= 0.0);
            // Watertight input stays watertight; open input gains no open edges.
            assert!(
                open_out <= open_in,
                "{name}: level {} opened the surface",
                k + 1
            );
            prev_tris = lv.tris.len();
        }
        println!("{line}");
        // Errors grow with coarseness (sampled Hausdorff: within 1 % sampling noise).
        for w in a.windows(2) {
            assert!(
                w[1].1.distance >= w[0].1.distance * 0.99,
                "{name}: error not monotone"
            );
        }
        let _ = open_edges;
        if name.contains("closed") {
            assert!(
                a.iter().all(|(_, _, (i, o))| *i == 0 && *o == 0),
                "{name}: closed solid stays closed"
            );
        }
    }
}

/// Selection: every chosen level projects within the pixel budget; far instances go coarse,
/// near ones stay fine; the exact switch restores level 0 everywhere.
#[test]
fn selection_respects_pixel_budget_and_exact_switch() {
    let sc = dense_scenes::machine(320, 180, 5).scene;
    let mut prep = instances::prepare(&sc).expect("prepare");
    lod::enable(&mut prep, &opts()).expect("lod");
    let st = prep.instancing().expect("two-level");
    let l = st.lod.as_ref().expect("lod state");
    println!("level histogram: {:?}", l.histogram);
    assert!(
        l.histogram.iter().skip(1).sum::<usize>() > 0,
        "some instances are coarsened"
    );
    let cam = forma_render::scene::camera::pack_camera(&sc.camera);
    for (id, &b) in st.blas_of.iter().enumerate() {
        let chain = &l.chains[st.mesh_of[id] as usize];
        let lv = chain.iter().find(|x| x.blas == b).expect("level of chain");
        let f = &st.two.fwd[id];
        let wb = f.bounds(&st.two.blas[chain[0].blas as usize].bounds);
        let d = {
            let o = cam.o;
            let c = v3(
                (wb.min.x - o.x).max(0.0).max(o.x - wb.max.x),
                (wb.min.y - o.y).max(0.0).max(o.y - wb.max.y),
                (wb.min.z - o.z).max(0.0).max(o.z - wb.max.z),
            );
            c.len()
        };
        let px = lv.error * f.scale_range().0 / (d * cam.ppx.min(cam.ppy));
        assert!(px <= 1.0 + 1e-4, "instance {id}: {px:.3} px over budget");
        let diam = (wb.max - wb.min).len() / f.scale_range().0;
        let small = diam * f.scale_range().0 / (d * cam.ppx.min(cam.ppy)) <= 4.0;
        assert!(
            small || lv.normal_error <= 0.035 + 1e-6,
            "instance {id}: normal budget"
        );
    }
    lod::disable(&mut prep);
    let st = prep.instancing().expect("two-level");
    assert_eq!(st.blas_of, st.mesh_of, "exact geometry everywhere");
}

/// No popping: along a monotone dolly-out every instance's level never decreases; under small
/// back-and-forth camera jitter, hysteresis keeps levels fixed while the no-hysteresis variant
/// toggles.
#[test]
fn levels_do_not_pop() {
    let base = dense_scenes::machine(320, 180, 6).scene;
    let mut prep = instances::prepare(&base).expect("prepare");
    lod::enable(&mut prep, &opts()).expect("lod");
    let tf: Vec<_> = base.instances.iter().map(|i| i.transform).collect();
    let eye0 = v3(5.5, -9.0, 7.5);
    let dir = (eye0 - v3(0.0, 0.0, 0.3)).norm();
    let level_of = |p: &forma_render::Prepared| -> Vec<usize> {
        let st = p.instancing().expect("two-level");
        let l = st.lod.as_ref().expect("lod");
        st.blas_of
            .iter()
            .enumerate()
            .map(|(id, b)| {
                l.chains[st.mesh_of[id] as usize]
                    .iter()
                    .position(|x| x.blas == *b)
                    .unwrap_or(0)
            })
            .collect()
    };
    let mut prev = level_of(&prep);
    let mut switches = 0;
    for f in 1..40 {
        let eye = eye0 + dir * (0.4 * f as f32);
        let cam = forma_render::scenes::camera(eye, v3(0.0, 0.0, 0.3), 32.0, 320, 180);
        instances::set_camera(&mut prep, &cam);
        instances::set_transforms(&mut prep, &tf).expect("frame");
        let lv = level_of(&prep);
        for (a, b) in prev.iter().zip(&lv) {
            assert!(b >= a, "level decreased while moving away");
            switches += usize::from(a != b);
        }
        prev = lv;
    }
    println!("dolly out: {switches} level switches over 39 frames");
    // Jitter around a fixed distance.
    let count_toggles = |h: f32| {
        let mut p = instances::prepare(&base).expect("prepare");
        lod::enable(
            &mut p,
            &LodOptions {
                hysteresis: h,
                ..opts()
            },
        )
        .expect("lod");
        let mut last = level_of(&p);
        let mut toggles = 0;
        for f in 0..41 {
            // ±0.3 m on a ≈ 18 m camera distance (±1.7 %): inside the 25 % hysteresis band.
            let j = if f % 2 == 0 { 0.3 } else { -0.3 };
            let eye = eye0 + dir * (6.0 + j);
            let cam = forma_render::scenes::camera(eye, v3(0.0, 0.0, 0.3), 32.0, 320, 180);
            instances::set_camera(&mut p, &cam);
            instances::set_transforms(&mut p, &tf).expect("frame");
            let lv = level_of(&p);
            // Frame 0 settles from the enable-time camera; count only the jitter frames.
            if f > 0 {
                toggles += lv.iter().zip(&last).filter(|(a, b)| a != b).count();
            }
            last = lv;
        }
        toggles
    };
    let (with, without) = (count_toggles(0.25), count_toggles(0.0));
    println!(
        "camera jitter ±0.3 m, 40 frames after settling: {with} level toggles with hysteresis 0.25, {without} without"
    );
    assert_eq!(
        with, 0,
        "hysteresis holds levels under jitter inside its band"
    );
    assert!(with <= without);
}

fn psnr(a: &RenderOutput, b: &RenderOutput) -> f64 {
    forma_render::metrics::psnr_linear(&a.color, &b.color)
}

/// Image-error budget at the default setting (1 px): PSNR against a converged full-detail
/// reference loses at most 1 dB relative to full detail at the same spp; silhouette (object-id)
/// disagreement is reported.
#[test]
fn lod_psnr_loss_within_one_db() {
    let full_size = heavy("LOD PSNR budget at 320×180 (running 160×90)");
    let (w, h, spp, ref_spp) = if full_size {
        (320, 180, 64, 1024)
    } else {
        (160, 90, 16, 128)
    };
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    let scenes_: Vec<(&str, InstancedScene)> = vec![
        ("bolts", hi_bolts(w, h, 400, 8)),
        ("machine", dense_scenes::machine(w, h, 1).scene),
    ];
    for (name, sc) in scenes_ {
        let full = instances::prepare(&sc).expect("prepare");
        let mut lodp = instances::prepare(&sc).expect("prepare");
        lod::enable(&mut lodp, &opts()).expect("lod");
        let st = lodp.instancing().expect("two-level");
        let hist = st
            .lod
            .as_ref()
            .map(|l| l.histogram.clone())
            .unwrap_or_default();
        let tri_full = full.triangle_count();
        let tri_lod = lodp.triangle_count();
        let reference = r.render(&full, &settings(ref_spp, 4, 99)).expect("ref");
        let a = r.render(&full, &settings(spp, 4, 1)).expect("full");
        let b = r.render(&lodp, &settings(spp, 4, 1)).expect("lod");
        let (pa, pb) = (psnr(&a, &reference), psnr(&b, &reference));
        let ids = a
            .object_id
            .iter()
            .zip(&b.object_id)
            .filter(|(x, y)| x != y)
            .count();
        println!(
            "LOD {name} {w}x{h} {spp} spp: instanced tris {tri_full} → {tri_lod} ({:.1}%), levels {hist:?}; PSNR vs {ref_spp}-spp reference: full {pa:.2} dB, LOD {pb:.2} dB, loss {:.2} dB; silhouette (object id) differs on {:.3}% px; same-seed PSNR LOD vs full {:.1} dB (loadavg {})",
            100.0 * tri_lod as f64 / tri_full as f64,
            pa - pb,
            100.0 * ids as f64 / a.object_id.len() as f64,
            psnr(&a, &b),
            loadavg()
        );
        assert!(pa - pb <= 1.0, "{name}: LOD costs {:.2} dB", pa - pb);
    }
}
