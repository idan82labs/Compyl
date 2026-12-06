//! Claims 2 and 5: convergence of two-level against flat, energy, leaks, LOD.

use super::*;
use forma_render::lod::{self, LodOptions};

/// Per-pixel, per-channel mean and unbiased variance over runs.
fn moments(runs: &[Vec<[f32; 3]>]) -> (Vec<f64>, Vec<f64>) {
    let k = runs.len() as f64;
    let n = runs[0].len() * 3;
    let mut m = vec![0.0; n];
    let mut v = vec![0.0; n];
    for r in runs {
        for (i, p) in r.iter().enumerate() {
            for c in 0..3 {
                m[3 * i + c] += f64::from(p[c]) / k;
            }
        }
    }
    for r in runs {
        for (i, p) in r.iter().enumerate() {
            for c in 0..3 {
                v[3 * i + c] += (f64::from(p[c]) - m[3 * i + c]).powi(2) / (k - 1.0);
            }
        }
    }
    (m, v)
}

struct ZStats {
    mean_z: f64,
    mean_z2: f64,
    frac4: f64,
    n: usize,
    /// For the power computation: mean of m/σ and of (m/σ)².
    snr1: f64,
    snr2: f64,
    sd_z2: f64,
}

/// Welch statistics between groups A and B (K runs each).
fn zstats(a: &[Vec<[f32; 3]>], b: &[Vec<[f32; 3]>]) -> ZStats {
    let k = a.len() as f64;
    let (ma, va) = moments(a);
    let (mb, vb) = moments(b);
    let mut zs = Vec::with_capacity(ma.len());
    let (mut s1, mut s2) = (0.0, 0.0);
    for i in 0..ma.len() {
        let se = ((va[i] + vb[i]) / k).sqrt();
        if se <= 0.0 {
            if ma[i] != mb[i] {
                zs.push(f64::INFINITY);
            }
            continue;
        }
        zs.push((ma[i] - mb[i]) / se);
        s1 += ma[i] / se;
        s2 += (ma[i] / se).powi(2);
    }
    let n = zs.len();
    let mean_z = zs.iter().sum::<f64>() / n as f64;
    let mean_z2 = zs.iter().map(|z| z * z).sum::<f64>() / n as f64;
    let sd_z2 = (zs.iter().map(|z| (z * z - mean_z2).powi(2)).sum::<f64>() / n as f64).sqrt();
    let frac4 = zs.iter().filter(|z| z.abs() > 4.0).count() as f64 / n as f64;
    ZStats {
        mean_z,
        mean_z2,
        frac4,
        n,
        snr1: s1 / n as f64,
        snr2: s2 / n as f64,
        sd_z2,
    }
}

fn avg(runs: &[Vec<[f32; 3]>]) -> Vec<[f32; 3]> {
    let k = runs.len() as f32;
    let mut out = vec![[0.0f32; 3]; runs[0].len()];
    for r in runs {
        for (o, p) in out.iter_mut().zip(r) {
            for c in 0..3 {
                o[c] += p[c] / k;
            }
        }
    }
    out
}

fn rms(a: &[[f32; 3]], b: &[[f32; 3]]) -> f64 {
    mse(a, b).sqrt()
}

/// Claim 2. `converge <bolts|skewed|character> [K] [N] [bounces]`: K independent runs of N spp
/// for flat (two groups, F1 and F2) and two-level (T); per-pixel Welch z between groups; the
/// RMS difference of the group means for 1, 2, 4, …, K runs (must fall as 1/√spp if unbiased).
pub fn converge(args: &[String]) {
    let name = args.first().map(String::as_str).unwrap_or("bolts");
    let k: usize = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(8);
    let n: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(256);
    let bounces: u32 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(8);
    let (w, h) = (96, 64);
    let (flat, two) = match name {
        "tree" => {
            let mut sc = super::tree_scene_k(61, 300, w, h, false).0;
            sc.world.radiance = [0.3, 0.32, 0.35];
            (
                instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("f"),
                instances::prepare(&sc).expect("t"),
            )
        }
        "bolts" | "skewed" | "scales" => {
            let sc = match name {
                "bolts" => dense_common::bolts(w, h, 150, 11),
                "skewed" => dense_common::skewed(w, h, 12),
                _ => dense_common::scales(w, h),
            };
            (
                instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("f"),
                instances::prepare(&sc).expect("t"),
            )
        }
        _ => {
            let sc = scenes::by_name(name, w, h).expect("scene");
            (
                instances::prepare_frame(&sc, AccelMode::Flat).expect("f"),
                instances::prepare_frame(&sc, AccelMode::TwoLevel).expect("t"),
            )
        }
    };
    let r = cpu();
    let t0 = Instant::now();
    let run = |p: &Prepared, seed: u32| r.render(p, &settings(n, bounces, seed)).expect("r").color;
    let f1: Vec<_> = (0..k).map(|i| run(&flat, 1000 + i as u32)).collect();
    let f2: Vec<_> = (0..k).map(|i| run(&flat, 2000 + i as u32)).collect();
    let tt: Vec<_> = (0..k).map(|i| run(&two, 3000 + i as u32)).collect();
    println!(
        "converge {name}: {w}x{h}, {k} runs x {n} spp per group, {bounces} bounces, {:.0} s, loadavg {}",
        t0.elapsed().as_secs_f64(),
        loadavg()
    );
    for (label, a, b) in [
        ("null  F2 vs F1", &f2, &f1),
        ("test  T  vs F1", &tt, &f1),
        ("test  T  vs F2", &tt, &f2),
    ] {
        let z = zstats(a, b);
        println!(
            "  {label}: mean z {:+.4} (sd under H0 ≈ {:.4}), mean z² {:.4}, |z|>4 {:.4}% of {} px·ch",
            z.mean_z,
            1.0 / (z.n as f64).sqrt(),
            z.mean_z2,
            100.0 * z.frac4,
            z.n
        );
        if label.starts_with("null") {
            // Power: smallest bias the test detects at 5 σ.
            let pn = z.n as f64;
            let eps_global = 5.0 / pn.sqrt() / z.snr1;
            let thr = 5.0 * z.sd_z2 / pn.sqrt();
            let eps_local = (thr / (0.01 * z.snr2)).sqrt();
            println!(
                "  power: detects a global relative bias ≥ {:.3}% (mean z shift 5σ), or a relative bias ≥ {:.1}% confined to 1% of the pixels (mean z² shift 5σ)",
                100.0 * eps_global,
                100.0 * eps_local
            );
        }
    }
    let mut series = vec![];
    let mut kk = 1;
    while kk <= k {
        let (a1, a2, at) = (avg(&f1[..kk]), avg(&f2[..kk]), avg(&tt[..kk]));
        series.push((kk, rms(&a2, &a1), rms(&at, &a1), rms(&at, &a2)));
        kk *= 2;
    }
    for (kk, nn, t1, t2) in &series {
        println!(
            "  {:>6} spp: RMS(F2-F1) {:.3e}  RMS(T-F1) {:.3e}  RMS(T-F2) {:.3e}  ratio {:.3}",
            kk * n as usize,
            nn,
            t1,
            t2,
            0.5 * (t1 + t2) / nn
        );
    }
    let slope = |i: usize| {
        let (x0, x1) = (series[0].0 as f64, series[series.len() - 1].0 as f64);
        let g = |s: &(usize, f64, f64, f64)| match i {
            0 => s.1,
            1 => s.2,
            _ => s.3,
        };
        (g(&series[series.len() - 1]) / g(&series[0])).ln() / (x1 / x0).ln()
    };
    println!(
        "  log-log slope of RMS vs spp (−0.5 if unbiased): F2-F1 {:.3}, T-F1 {:.3}, T-F2 {:.3}",
        slope(0),
        slope(1),
        slope(2)
    );
}

/// Quantify the builder's control: PSNR of flat vs flat with another seed, at the test's own
/// size, against the reported ±1 ulp control PSNR.
pub fn seed_control(args: &[String]) {
    let _ = args;
    let (w, h, spp) = (240, 160, 64);
    let r = cpu();
    for name in ["bolts", "skewed", "character"] {
        let flat = match name {
            "bolts" => dense_common::bolts(w, h, 150, 11).flatten(),
            "skewed" => dense_common::skewed(w, h, 12).flatten(),
            _ => scenes::character(w, h, 0.0),
        };
        let p = instances::prepare_frame(&flat, AccelMode::Flat).expect("f");
        let seed = if name == "character" { 3 } else { 5 };
        let a = r.render(&p, &settings(spp, 8, seed)).expect("r");
        let b = r.render(&p, &settings(spp, 8, seed + 100)).expect("r");
        let c = r
            .render(
                &instances::prepare_frame(&dense_common::shifted(&flat), AccelMode::Flat)
                    .expect("s"),
                &settings(spp, 8, seed),
            )
            .expect("r");
        let ag = |x: &RenderOutput, y: &RenderOutput| dense_common::agreement(x, y);
        let (sp, sf, _) = ag(&a, &b);
        let (cp, cf, _) = ag(&a, &c);
        let gate_floor = cp.min(80.0) - 3.0;
        println!(
            "control {name}: flat vs flat(other seed) {sp:.1} dB / {:.2}% px; flat vs flat(±1 ulp) {cp:.1} dB / {:.2}% px; the relaxed gate accepts two-level images down to {gate_floor:.1} dB with up to {:.2}% px off",
            100.0 * sf,
            100.0 * cf,
            100.0 * (2.0 * cf).min(1.0)
        );
    }
}

/// White furnace with instanced, scaled, mirrored, sheared geometry: environment radiance 1,
/// smooth white dielectric (as `scenes::furnace`), many bounces. Every pixel converges to ≈ 1
/// (the built-in furnace's own value is printed as the reference), for two-level and flat
/// alike, at the origin, scaled ×1e-3 / ×1e3, and moved 1e4 m away.
pub fn furnace(args: &[String]) {
    let spp: u32 = args.first().and_then(|s| s.parse().ok()).unwrap_or(256);
    let (w, h) = (96, 64);
    let r = cpu();
    let s = settings(spp, 64, 4);
    let builtin = render(&scenes::furnace(w, h), &s);
    println!(
        "furnace built-in (one ball): mean {:.5}, loadavg {}",
        mean(&builtin.color),
        loadavg()
    );
    let make = |k: f32, t: V3| {
        let mut rr = Sm(77);
        let mut sc = base_scene(w, h, t + v3(0.0, -2.2, 0.4) * k, t);
        sc.world.radiance = [1.0, 1.0, 1.0];
        sc.camera.clip = [0.01 * f64::from(k), 1000.0 * f64::from(k)];
        sc.materials.push(scenes::mat("white", [1.0, 1.0, 1.0], 0.0, 0.0));
        sc.meshes
            .push(md("ball", &scenes::sphere(V3::ZERO, 0.2, 48, 24, true), 0));
        sc.meshes.push(md("bolt", &dense_common::bolt(12), 0));
        for i in 0..40 {
            let mut tf = random_tf(&mut rr, 0);
            let p = t + v3(rr.range(-1.0, 1.0), rr.range(-1.0, 1.0), rr.range(-0.6, 0.6)) * k;
            for a in 0..3 {
                for b in 0..3 {
                    tf.m[a][b] *= k * 0.6;
                }
            }
            tf.m[0][3] = p.x;
            tf.m[1][3] = p.y;
            tf.m[2][3] = p.z;
            sc.instances.push(Instance {
                mesh: (i % 2) as u32,
                transform: tf,
                object_id: 1 + i,
                binding: NONE,
                visible: true,
            });
        }
        sc
    };
    for (label, k, t) in [
        ("origin", 1.0f32, V3::ZERO),
        ("scale 1e-3", 1e-3, V3::ZERO),
        ("scale 1e3", 1e3, V3::ZERO),
        ("at 1e4 m", 1.0, v3(1e4, 1e4, 0.0)),
    ] {
        let sc = make(k, t);
        let flat = instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("f");
        let two = instances::prepare(&sc).expect("t");
        let a = r.render(&flat, &s).expect("r");
        let b = r.render(&two, &s).expect("r");
        let hitmask: Vec<bool> = a.object_id.iter().map(|&i| i != 0).collect();
        let dev = |o: &RenderOutput| {
            o.color
                .iter()
                .zip(&hitmask)
                .filter(|(p, &m)| m && ((p[0] + p[1] + p[2]) / 3.0 - 1.0).abs() > 0.1)
                .count() as f64
                / hitmask.iter().filter(|&&m| m).count().max(1) as f64
        };
        println!(
            "furnace {label}: objects mean flat {:.5} two-level {:.5} (all px {:.5} / {:.5}); px off by >10%: flat {:.2}% two-level {:.2}%",
            mean_mask(&a.color, &hitmask),
            mean_mask(&b.color, &hitmask),
            mean(&a.color),
            mean(&b.color),
            100.0 * dev(&a),
            100.0 * dev(&b)
        );
    }
}

/// Light leaks at instance boundaries: a closed room assembled from six instances of one unit
/// quad (rotated, scaled, the whole room rotated by an arbitrary angle and moved), lit only from
/// outside (a strong sun and a white sky). Inside, every pixel must be exactly black; any light
/// is a leak through the seams.
pub fn leaks(args: &[String]) {
    let spp: u32 = args.first().and_then(|s| s.parse().ok()).unwrap_or(64);
    let (w, h) = (160, 100);
    let r = cpu();
    for (label, place, grow) in [
        ("origin, seams exact", V3::ZERO, 0.0f32),
        ("origin, panels overlap 1%", V3::ZERO, 0.01),
        ("at 1e3 m, seams exact", v3(1e3, -2e3, 50.0), 0.0),
        ("at 1e3 m, panels overlap 1%", v3(1e3, -2e3, 50.0), 0.01),
    ] {
        let room = Affine::translate(place).compose(&Affine::trs(
            V3::ZERO,
            v3(0.3, 0.5, 0.8),
            0.7,
            V3::ONE,
        ));
        let mut sc = base_scene(w, h, V3::ZERO, v3(1.0, 1.0, 1.0));
        let eye = room.point(v3(-1.6, -1.6, -1.0));
        let target = room.point(v3(1.0, 1.0, 0.6));
        sc.camera = scenes::camera(eye, target, 18.0, w, h);
        sc.world.radiance = [1.0, 1.0, 1.0];
        sc.materials.push(scenes::mat("wall", [0.8, 0.8, 0.8], 0.0, 0.7));
        // unit quad in the xy plane, centred
        sc.meshes.push(md(
            "panel",
            &scenes::quad(v3(-0.5, -0.5, 0.0), v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0)),
            0,
        ));
        // room half-extents (2, 2, 1.5)
        let e = v3(2.0, 2.0, 1.5);
        let g = 1.0 + grow;
        let faces = [
            (v3(0.0, 0.0, -e.z), v3(1.0, 0.0, 0.0), 0.0f32, v3(2.0 * e.x * g, 2.0 * e.y * g, 1.0)),
            (v3(0.0, 0.0, e.z), v3(1.0, 0.0, 0.0), 3.14159265, v3(2.0 * e.x * g, 2.0 * e.y * g, 1.0)),
            (v3(-e.x, 0.0, 0.0), v3(0.0, 1.0, 0.0), 1.57079633, v3(2.0 * e.z * g, 2.0 * e.y * g, 1.0)),
            (v3(e.x, 0.0, 0.0), v3(0.0, 1.0, 0.0), -1.57079633, v3(2.0 * e.z * g, 2.0 * e.y * g, 1.0)),
            (v3(0.0, -e.y, 0.0), v3(1.0, 0.0, 0.0), -1.57079633, v3(2.0 * e.x * g, 2.0 * e.z * g, 1.0)),
            (v3(0.0, e.y, 0.0), v3(1.0, 0.0, 0.0), 1.57079633, v3(2.0 * e.x * g, 2.0 * e.z * g, 1.0)),
        ];
        for (i, (c, ax, ang, s)) in faces.iter().enumerate() {
            sc.instances.push(Instance {
                mesh: 0,
                transform: room.compose(&Affine::trs(*c, *ax, *ang, *s)),
                object_id: 1 + i as u32,
                binding: NONE,
                visible: true,
            });
        }
        // a few bolts on the floor inside
        sc.meshes.push(md("bolt", &dense_common::bolt(10), 0));
        for i in 0..5 {
            sc.instances.push(Instance {
                mesh: 1,
                transform: room.compose(&Affine::trs(
                    v3(-1.0 + 0.5 * i as f32, 0.3, -e.z),
                    v3(0.0, 0.0, 1.0),
                    0.4 * i as f32,
                    V3::splat(0.3),
                )),
                object_id: 10 + i,
                binding: NONE,
                visible: true,
            });
        }
        sc.lights.push(sun(room.vector(v3(0.2, 0.3, 1.0)), 50.0));
        let flat = instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("f");
        let two = instances::prepare(&sc).expect("t");
        let s = settings(spp, 6, 8);
        let a = r.render(&flat, &s).expect("r");
        let b = r.render(&two, &s).expect("r");
        let lit = |o: &RenderOutput| o.color.iter().filter(|p| p[0] + p[1] + p[2] > 0.0).count();
        let miss = |o: &RenderOutput| o.object_id.iter().filter(|&&i| i == 0).count();
        println!(
            "leaks {label}: inside px with any light: flat {} two-level {} of {}; mean flat {:.3e} two-level {:.3e}; camera rays escaping through seams: flat {} two-level {}",
            lit(&a),
            lit(&b),
            a.color.len(),
            mean(&a.color),
            mean(&b.color),
            miss(&a),
            miss(&b)
        );
        if label.starts_with("at 1e3 m, seams exact") {
            save_png(&format!("{}/leaks_two.png", outdir()), w, h, &b.color, 6.0);
        }
    }
}

// ------------------------------------------------------------------------------------- LOD

/// Exact squared distance from point p to triangle (a, b, c) (Ericson, RTCD 5.1.5), in f64.
fn pt_tri(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> f64 {
    let sub = |x: [f64; 3], y: [f64; 3]| [x[0] - y[0], x[1] - y[1], x[2] - y[2]];
    let dot = |x: [f64; 3], y: [f64; 3]| x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
    let add = |x: [f64; 3], y: [f64; 3], s: f64| [x[0] + y[0] * s, x[1] + y[1] * s, x[2] + y[2] * s];
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    let q = if d1 <= 0.0 && d2 <= 0.0 {
        a
    } else {
        let bp = sub(p, b);
        let d3 = dot(ab, bp);
        let d4 = dot(ac, bp);
        if d3 >= 0.0 && d4 <= d3 {
            b
        } else {
            let vc = d1 * d4 - d3 * d2;
            if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
                add(a, ab, d1 / (d1 - d3))
            } else {
                let cp = sub(p, c);
                let d5 = dot(ab, cp);
                let d6 = dot(ac, cp);
                if d6 >= 0.0 && d5 <= d6 {
                    c
                } else {
                    let vb = d5 * d2 - d1 * d6;
                    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
                        add(a, ac, d2 / (d2 - d6))
                    } else {
                        let va = d3 * d6 - d5 * d4;
                        if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
                            add(b, sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6)))
                        } else {
                            let den = 1.0 / (va + vb + vc);
                            let v = vb * den;
                            let w = vc * den;
                            add(add(a, ab, v), ac, w)
                        }
                    }
                }
            }
        }
    };
    let d = sub(p, q);
    dot(d, d)
}

type Tri64 = [[f64; 3]; 3];

fn tris64(m: &MeshData) -> Vec<Tri64> {
    let p = |i: u32| {
        let v = m.positions[i as usize];
        [f64::from(v[0]), f64::from(v[1]), f64::from(v[2])]
    };
    m.tris.iter().map(|t| [p(t[0]), p(t[1]), p(t[2])]).collect()
}

/// Samples on a mesh: all vertices, edge midpoints, and `n` area-weighted random points.
fn samples(t: &[Tri64], n: usize, seed: u64) -> Vec<[f64; 3]> {
    let mut out = vec![];
    let area = |x: &Tri64| {
        let ab = [x[1][0] - x[0][0], x[1][1] - x[0][1], x[1][2] - x[0][2]];
        let ac = [x[2][0] - x[0][0], x[2][1] - x[0][1], x[2][2] - x[0][2]];
        let c = [
            ab[1] * ac[2] - ab[2] * ac[1],
            ab[2] * ac[0] - ab[0] * ac[2],
            ab[0] * ac[1] - ab[1] * ac[0],
        ];
        0.5 * (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt()
    };
    let mut cdf = vec![];
    let mut tot = 0.0;
    for x in t {
        for k in 0..3 {
            out.push(x[k]);
            let j = (k + 1) % 3;
            out.push([
                0.5 * (x[k][0] + x[j][0]),
                0.5 * (x[k][1] + x[j][1]),
                0.5 * (x[k][2] + x[j][2]),
            ]);
        }
        tot += area(x);
        cdf.push(tot);
    }
    let mut r = Sm(seed);
    for _ in 0..n {
        let u = r.d() * tot;
        let i = cdf.partition_point(|&c| c < u).min(t.len() - 1);
        let (mut a, mut b) = (r.d(), r.d());
        if a + b > 1.0 {
            a = 1.0 - a;
            b = 1.0 - b;
        }
        let x = &t[i];
        out.push([
            x[0][0] + a * (x[1][0] - x[0][0]) + b * (x[2][0] - x[0][0]),
            x[0][1] + a * (x[1][1] - x[0][1]) + b * (x[2][1] - x[0][1]),
            x[0][2] + a * (x[1][2] - x[0][2]) + b * (x[2][2] - x[0][2]),
        ]);
    }
    out
}

/// One-sided distance: max over samples of `a` of the exact distance to mesh `b` (brute force).
fn one_sided(a: &[[f64; 3]], b: &[Tri64]) -> f64 {
    use rayon::prelude::*;
    a.par_iter()
        .map(|&p| {
            b.iter()
                .map(|t| pt_tri(p, t[0], t[1], t[2]))
                .fold(f64::INFINITY, f64::min)
        })
        .reduce(|| 0.0, f64::max)
        .sqrt()
}

/// Claim 5: Hausdorff numbers of the LOD chains re-measured with an exact point–triangle
/// distance (vertices, edge midpoints and 20k area-weighted samples per side).
pub fn lod_hausdorff(_args: &[String]) {
    let meshes = [
        ("t36 gear", t36::mesh_data("gear", &t36::gear(28, 0.95, 0.25), 0)),
        ("t36 bolt", t36::mesh_data("bolt", &t36::bolt(0.05, 0.35, 24, 8), 0)),
        (
            "smooth sphere",
            md("sphere", &scenes::sphere(V3::ZERO, 1.0, 64, 32, true), 0),
        ),
        ("t36 warehouse bolt", t36::mesh_data("wbolt", &t36::bolt(0.012, 0.09, 48, 52), 0)),
    ];
    let opts = LodOptions::default();
    for (name, m) in meshes {
        let chain = lod::build_chain(&m, &opts);
        let t0 = tris64(&m);
        let diag = {
            let b = m.bounds();
            (b.max - b.min).len() as f64
        };
        let s0 = samples(&t0, 20_000, 1);
        for (lvl, (lm, dev, open)) in chain.iter().enumerate() {
            let t1 = tris64(lm);
            let s1 = samples(&t1, 20_000, 2);
            let mine = one_sided(&s0, &t1).max(one_sided(&s1, &t0));
            println!(
                "lod {name} level {}: {} -> {} tris; reported Hausdorff {:.4e}, mine {:.4e} (ratio {:.2}, {:.3}% of diagonal); open edges {:?}",
                lvl + 1,
                m.tris.len(),
                lm.tris.len(),
                dev.distance,
                mine,
                mine / f64::from(dev.distance).max(1e-30),
                100.0 * mine / diag,
                open
            );
        }
    }
}

/// Claim 5: per-frame image difference across a camera move, LOD against full detail, same
/// seed per frame. `lod-move <machine|warehouse> [frames] [spp]`.
pub fn lod_move(args: &[String]) {
    let name = args.first().map(String::as_str).unwrap_or("machine");
    let frames: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(48);
    let spp: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(16);
    let (w, h) = (240, 135);
    let d = t36::by_name(name, w, h, 1).expect("scene");
    let (eye0, target, lens) = match name {
        "machine" => (v3(5.5, -9.0, 7.5), v3(0.0, 0.0, 0.3), 32.0),
        _ => (v3(1.2, -30.0, 3.2), v3(-0.5, 0.0, 1.6), 24.0),
    };
    let r = cpu();
    let mut full = instances::prepare(&d.scene).expect("full");
    let mut lodp = instances::prepare(&d.scene).expect("lod");
    lod::enable(&mut lodp, &LodOptions::default()).expect("lod");
    let tf: Vec<Affine> = d.scene.instances.iter().map(|i| i.transform).collect();
    let mut prev: Option<(Vec<[f32; 3]>, Vec<[f32; 3]>)> = None;
    let mut prev_lv: Vec<u8> = vec![];
    let mut rows = vec![];
    let mut sheet = vec![];
    for f in 0..frames {
        // Dolly out from 0.6× to 2.0× the scene's camera distance and back in (pull/push).
        let u = f as f32 / (frames - 1).max(1) as f32;
        let k = if u < 0.5 { 0.6 + 2.8 * u } else { 2.0 - 2.8 * (u - 0.5) };
        let mut cam = scenes::camera(target + (eye0 - target) * k, target, lens, w, h);
        cam.clip = d.scene.camera.clip;
        instances::set_camera(&mut full, &cam);
        instances::set_camera(&mut lodp, &cam);
        instances::set_transforms(&mut full, &tf).expect("t");
        instances::set_transforms(&mut lodp, &tf).expect("t");
        let lv = lodp
            .instancing()
            .and_then(|s| s.lod.as_ref())
            .map(|l| l.prev.clone())
            .unwrap_or_default();
        let sw = if prev_lv.is_empty() {
            0
        } else {
            lv.iter().zip(&prev_lv).filter(|(a, b)| a != b).count()
        };
        prev_lv = lv;
        let s = settings(spp, 4, 5);
        let a = r.render(&full, &s).expect("r");
        let b = r.render(&lodp, &s).expect("r");
        let ids = a
            .object_id
            .iter()
            .zip(&b.object_id)
            .filter(|(x, y)| x != y)
            .count();
        // Error image E = LOD − full (same seed); its frame-to-frame change.
        let e: Vec<[f32; 3]> = b
            .color
            .iter()
            .zip(&a.color)
            .map(|(x, y)| [x[0] - y[0], x[1] - y[1], x[2] - y[2]])
            .collect();
        let (de, df) = match &prev {
            Some((pe, pf)) => (
                e.iter()
                    .zip(pe)
                    .map(|(x, y)| (0..3).map(|c| f64::from((x[c] - y[c]).abs())).sum::<f64>())
                    .sum::<f64>()
                    / e.len() as f64,
                a.color
                    .iter()
                    .zip(pf)
                    .map(|(x, y)| (0..3).map(|c| f64::from((x[c] - y[c]).abs())).sum::<f64>())
                    .sum::<f64>()
                    / e.len() as f64,
            ),
            None => (0.0, 0.0),
        };
        let tris = lodp.triangle_count();
        println!(
            "lod-move {name} frame {f:>2} k={k:.2}: switches {sw:>5}, LOD tris {tris}, PSNR(LOD vs full, same seed) {:.1} dB, silhouette px {:.3}%, |ΔE| {de:.5} vs |Δfull| {df:.5}",
            psnr(&b.color, &a.color),
            100.0 * ids as f64 / a.object_id.len() as f64
        );
        rows.push((f, sw, de, df));
        if f % (frames / 4).max(1) == 0 && sheet.len() < 4 {
            sheet.push(montage(&[&a.color, &b.color, &forma_render::lod::level_image(&lodp, &b)], w, h));
        }
        prev = Some((e, a.color.clone()));
    }
    let sw_frames: Vec<f64> = rows.iter().skip(1).filter(|r| r.1 > 0).map(|r| r.2).collect();
    let quiet: Vec<f64> = rows.iter().skip(1).filter(|r| r.1 == 0).map(|r| r.2).collect();
    let mx = |v: &[f64]| v.iter().copied().fold(0.0, f64::max);
    let mn = |v: &[f64]| v.iter().sum::<f64>() / v.len().max(1) as f64;
    println!(
        "lod-move {name}: frames with switches {} (|ΔE| mean {:.5}, max {:.5}); without {} (|ΔE| mean {:.5}, max {:.5}); loadavg {}",
        sw_frames.len(),
        mn(&sw_frames),
        mx(&sw_frames),
        quiet.len(),
        mn(&quiet),
        mx(&quiet),
        loadavg()
    );
    let (mw, mh, img) = vstack(&sheet);
    save_png(&format!("{}/lod_move_{name}.png", outdir()), mw, mh, &img, 0.0);
}

/// LOD image error at convergence: full and LOD at high spp with independent seeds; the
/// systematic part of the LOD difference is MSE(L, F) − MSE(F', F) (noise removed).
pub fn lod_converged(args: &[String]) {
    let name = args.first().map(String::as_str).unwrap_or("machine");
    let spp: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(256);
    let (w, h) = (240, 135);
    let d = t36::by_name(name, w, h, 1).expect("scene");
    let r = cpu();
    let full = instances::prepare(&d.scene).expect("full");
    let mut lodp = instances::prepare(&d.scene).expect("lod");
    lod::enable(&mut lodp, &LodOptions::default()).expect("lod");
    let s = |seed| settings(spp, 4, seed);
    let f1 = r.render(&full, &s(1)).expect("r");
    let f2 = r.render(&full, &s(2)).expect("r");
    let l1 = r.render(&lodp, &s(3)).expect("r");
    let noise = mse(&f1.color, &f2.color);
    let lm = mse(&l1.color, &f2.color);
    let sys = (lm - noise).max(0.0);
    let peak = 1.0;
    println!(
        "lod-converged {name} {w}x{h} {spp} spp: MSE(F1,F2) {noise:.3e}, MSE(L,F2) {lm:.3e}; systematic LOD MSE {sys:.3e} -> PSNR of the LOD error alone {:.1} dB; PSNR(F1,F2) {:.1} dB, PSNR(L,F2) {:.1} dB (loss {:.2} dB); LOD tris {} of {}",
        10.0 * (peak / sys.max(1e-30)).log10(),
        psnr(&f1.color, &f2.color),
        psnr(&l1.color, &f2.color),
        psnr(&f1.color, &f2.color) - psnr(&l1.color, &f2.color),
        lodp.triangle_count(),
        full.triangle_count()
    );
}
