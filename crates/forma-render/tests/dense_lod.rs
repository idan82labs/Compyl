//! Deliverable 5 of the dense track: level of detail. Simplification chains (determinism,
//! watertightness, measured error), per-instance selection by projected pixel error, no popping
//! (monotone levels along a monotone camera path; no toggles along a hand-held path), the exact
//! switch, and the image-error budget (PSNR loss against full detail) on the machine and the
//! warehouse.

mod common;
mod dense_common;
#[path = "../../../bench/world/dense/src/scenes.rs"]
mod dense_scenes;

use common::{heavy, loadavg, settings};
use dense_common::mesh_data;
use forma_render::lod::{self, build_chain, simplify::open_edges, LodOptions};
use forma_render::math::v3;
use forma_render::scene::instances::{self, InstancedScene};
use forma_render::{Backend, RenderOutput, Renderer};

fn opts() -> LodOptions {
    LodOptions::default()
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

/// No popping: along a monotone dolly-out every instance's level never decreases; along a
/// hand-held camera path (dolly in and out with shake) no instance toggles A→B→A with
/// hysteresis, while the path does make the no-hysteresis variant toggle.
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
    // A hand-held camera path: dolly in from 2× to 0.6× the base distance and back out over
    // 160 frames, with deterministic shake (±1.5 % of the distance per axis, a new offset every
    // frame). A toggle is a level that returns to its previous value within 3 frames (A→B→A),
    // counted per instance after the first frame. Measured with and without hysteresis.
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
        let d0 = (eye0 - v3(0.0, 0.0, 0.3)).len();
        let mut rng = dense_common::Sm(5);
        let mut hist: Vec<Vec<usize>> = Vec::new();
        let (mut toggles, mut changes) = (0usize, 0usize);
        for f in 0..161 {
            let ph = f as f32 / 160.0;
            // 2 → 0.6 → 2 (cosine ease), times the base distance.
            let k = 1.3 + 0.7 * (2.0 * std::f32::consts::PI * ph).cos();
            let shake = v3(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            ) * (0.015 * k * d0);
            let eye = v3(0.0, 0.0, 0.3) + dir * (k * d0) + shake;
            let cam = forma_render::scenes::camera(eye, v3(0.0, 0.0, 0.3), 32.0, 320, 180);
            instances::set_camera(&mut p, &cam);
            instances::set_transforms(&mut p, &tf).expect("frame");
            let lv = level_of(&p);
            if f > 0 {
                let last = &hist[hist.len() - 1];
                changes += lv.iter().zip(last).filter(|(a, b)| a != b).count();
                for back in 2..=3usize.min(hist.len()) {
                    let old = &hist[hist.len() - back];
                    toggles += lv
                        .iter()
                        .zip(old)
                        .zip(last)
                        .filter(|((now, o), l)| now == o && now != l)
                        .count();
                }
            }
            hist.push(lv);
        }
        (toggles, changes)
    };
    let ((with, ch_with), (without, ch_without)) = (count_toggles(0.25), count_toggles(0.0));
    println!(
        "hand-held dolly 2x -> 0.6x -> 2x, 160 frames, ±1.5 % shake: hysteresis 0.25: {with} toggles (A→B→A within 3 frames) among {ch_with} level changes; no hysteresis: {without} toggles among {ch_without} changes"
    );
    assert_eq!(with, 0, "levels toggle along a hand-held camera path");
    assert!(without > 0, "the path exercises the switch distances");
}

fn psnr(a: &RenderOutput, b: &RenderOutput) -> f64 {
    forma_render::metrics::psnr_linear(&a.color, &b.color)
}

/// Image-error budget at the default setting (1 px), on the machine and the warehouse (whose
/// bolts in far bins coarsen). Two measures:
/// * the brief's gate, asserted: PSNR against a `ref_spp` full-detail reference loses at most
///   1 dB relative to full detail at `spp` — relative to Monte-Carlo noise at `spp`, so it
///   tightens as spp grows;
/// * converged, reported met or MISSED against the same 1 dB: the LOD image and an independent
///   full-detail image, both at `ref_spp`, against the reference; the noise-free LOD error
///   (MSE(L,R) − MSE(F,R)) and the loss it would cost at 4× `ref_spp` are printed.
///
/// Silhouette (object-id) disagreement is reported.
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
        ("machine", dense_scenes::machine(w, h, 1).scene),
        ("warehouse", dense_scenes::warehouse(w, h, 1).scene),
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
        // Converged: independent full and LOD images at the reference's spp.
        let fc = r
            .render(&full, &settings(ref_spp, 4, 98))
            .expect("full ref");
        let lc = r.render(&lodp, &settings(ref_spp, 4, 97)).expect("lod ref");
        let mse = |x: &RenderOutput| {
            x.color
                .iter()
                .zip(&reference.color)
                .map(|(p, q)| (0..3).map(|c| f64::from(p[c] - q[c]).powi(2)).sum::<f64>())
                .sum::<f64>()
                / (3 * x.color.len()) as f64
        };
        let (mf, ml) = (mse(&fc), mse(&lc));
        let sys = (ml - mf).max(0.0);
        let loss_c = 10.0 * (ml / mf).log10();
        let loss_4x = 10.0 * ((sys + mf / 4.0) / (mf / 4.0)).log10();
        println!(
            "LOD {name} {w}x{h} {spp} spp: instanced tris {tri_full} → {tri_lod} ({:.1}%), levels {hist:?}; PSNR vs {ref_spp}-spp reference: full {pa:.2} dB, LOD {pb:.2} dB, loss {:.2} dB; at {ref_spp} spp: loss {loss_c:.2} dB (1 dB budget {}), noise-free LOD MSE {sys:.2e} (full-vs-reference MSE {mf:.2e}), projected loss at {} spp {loss_4x:.2} dB; silhouette (object id) differs on {:.3}% px; same-seed PSNR LOD vs full {:.1} dB (loadavg {})",
            100.0 * tri_lod as f64 / tri_full as f64,
            pa - pb,
            if loss_c <= 1.0 { "met" } else { "MISSED" },
            4 * ref_spp,
            100.0 * ids as f64 / a.object_id.len() as f64,
            psnr(&a, &b),
            loadavg()
        );
        assert!(tri_lod < tri_full, "{name}: LOD coarsens nothing");
        assert!(pa - pb <= 1.0, "{name}: LOD costs {:.2} dB", pa - pb);
    }
}
