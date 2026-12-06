//! Controls for the G and P critics: clean models must pass with no false alarm, seeded
//! perturbations must be caught (≥ 95 %). Rates are printed (`--nocapture`) for the report.

use forma_core::math::Vec3;
use forma_core::Scene;
use forma_world::model::{critics, from_scene, Model};
use forma_world::rng::Rng;

const N: usize = 20;

fn model(src: &str) -> Model {
    let mut s = Scene::new();
    s.strict_manifold = false;
    forma_lang::eval_script(&mut s, forma_lang::Dialect::Pipe, src)
        .unwrap_or_else(|e| panic!("{e}\n{src}"));
    from_scene(&s, src, vec![], Vec3::new(0.0, 0.0, -9.80665))
}

fn model_scene(s: &Scene) -> Model {
    from_scene(s, "", vec![], Vec3::new(0.0, 0.0, -9.80665))
}

fn codes(m: &Model) -> Vec<String> {
    critics::run(m)
        .into_iter()
        .map(|f| format!("{}:{}", f.code, f.subject))
        .collect()
}

/// A stand: base, post, cap — every relation seated, edges rounded, finishes set.
fn stand(r: &mut Rng, post_dz: f64, cap_dx: f64, extra: &str) -> String {
    let base_r = r.range(35.0, 50.0);
    let h = r.range(60.0, 110.0);
    format!(
        "units(\"mm\")\nbase = cyl({base_r:.3}, 10, 48) | fillet(\"convex\", 1.5) | finish(\"cast_aluminium\")\n\
         post = cyl(6, {h:.3}, 32) | fillet(\"convex\", 1) | on(base.top) | move(0, 0, {post_dz:.4}) | finish(\"brushed_steel\")\n\
         cap = box(30, 30, 8) | fillet(\"convex\", 1) | on(post.top) | move({cap_dx:.3}, 0, 0) | finish(\"abs_matte\")\n{extra}"
    )
}

/// An open box container with a hinged lid and a stated capacity.
fn bin(r: &mut Rng, wall: f64, axis_sign: f64, cap_scale: f64, fillet: bool) -> String {
    let w = r.range(50.0, 80.0);
    let h = r.range(40.0, 60.0);
    let fill = h * 0.3;
    // Inside: (w − 2 wall)² × (fill − (−h/2 + wall)).
    let inner = (w - 2.0 * wall).powi(2) * (fill + h / 2.0 - wall) / 1000.0 * cap_scale;
    // The process radius (0.8 mm), or less where a thin wall leaves no room for it.
    let f = if fillet {
        format!(" | fillet(\"convex\", {:.3})", (0.4 * wall).min(0.8))
    } else {
        String::new()
    };
    format!(
        "units(\"mm\")\nbox_ = box({w:.3}, {w:.3}, {h:.3}) | shell({wall:.3}){f} | connector(\"hinge\", at=(0, {y:.3}, {z:.3}), axis=({ax}, 0, 0)) | finish(\"cast_aluminium\") | capacity({inner:.4}ml, fill={fill:.3})\n\
         lid = box({lw:.3}, {lw:.3}, 3) | fillet(\"convex\", 0.8) | on(box_.top) | hinge(box_.hinge, range=(0, 100)) | finish(\"cast_aluminium\")\n",
        y = w / 2.0 + 1.0,
        z = h / 2.0 + 1.5,
        ax = -axis_sign,
        lw = w,
    )
}

struct Tally {
    name: &'static str,
    caught: usize,
    total: usize,
    false_alarms: usize,
    clean: usize,
}

fn report(t: &Tally) {
    eprintln!(
        "CONTROL {:<12} negatives caught {}/{} ({:.0} %), positives clean {}/{} (false alarms {})",
        t.name,
        t.caught,
        t.total,
        100.0 * t.caught as f64 / t.total as f64,
        t.clean - t.false_alarms,
        t.clean,
        t.false_alarms
    );
}

fn check(
    name: &'static str,
    code: &str,
    pos: impl Fn(u64) -> Model,
    neg: impl Fn(u64) -> Model,
) -> Tally {
    let mut t = Tally {
        name,
        caught: 0,
        total: N,
        false_alarms: 0,
        clean: 0,
    };
    for seed in 0..N as u64 {
        let p = pos(seed);
        let c = codes(&p);
        t.clean += 1;
        if !c.is_empty() {
            eprintln!("  false alarm ({name}, seed {seed}): {c:?}");
            t.false_alarms += 1;
        }
        let n = neg(seed);
        let c = codes(&n);
        if c.iter().any(|x| x.starts_with(code)) {
            t.caught += 1;
        } else {
            eprintln!("  missed ({name}, seed {seed}): {c:?}");
        }
    }
    report(&t);
    t
}

fn assert_rates(t: &Tally) {
    assert_eq!(
        t.false_alarms, 0,
        "{}: false alarms on clean models",
        t.name
    );
    assert!(
        t.caught * 100 >= t.total * 95,
        "{}: caught {}/{}",
        t.name,
        t.caught,
        t.total
    );
}

#[test]
fn g_contacts_and_overlaps() {
    let pos = |s: u64| model(&stand(&mut Rng::new(s), 0.0, 0.0, ""));
    assert_rates(&check("G_NO_CONTACT", "G_NO_CONTACT", pos, |s| {
        let mut r = Rng::new(1000 + s);
        let d = r.range(0.5, 8.0);
        model(&stand(&mut Rng::new(s), d, 0.0, ""))
    }));
    assert_rates(&check("G_OVERLAP", "G_OVERLAP", pos, |s| {
        let mut r = Rng::new(2000 + s);
        let d = r.range(0.5, 4.0);
        model(&stand(&mut Rng::new(s), -d, 0.0, ""))
    }));
    assert_rates(&check("G_FLOAT", "G_FLOAT", pos, |s| {
        let mut r = Rng::new(3000 + s);
        let x = r.range(80.0, 200.0);
        let z = r.range(-20.0, 100.0);
        model(&stand(
            &mut Rng::new(s),
            0.0,
            0.0,
            &format!("ball = sphere(5) | move({x:.3}, 0, {z:.3}) | finish(\"brass\")\n"),
        ))
    }));
}

#[test]
fn g_mesh_quality() {
    let pos = |s: u64| model(&stand(&mut Rng::new(s), 0.0, 0.0, ""));
    assert_rates(&check("G_OPEN", "G_OPEN", pos, |s| {
        let src = stand(&mut Rng::new(s), 0.0, 0.0, "");
        let mut sc = Scene::new();
        sc.strict_manifold = false;
        forma_lang::eval_script(&mut sc, forma_lang::Dialect::Pipe, &src).unwrap();
        let mut r = Rng::new(4000 + s);
        let mut m = (**sc.get_part("post").unwrap()).clone();
        let k = (r.uniform() * m.faces.len() as f64) as usize % m.faces.len();
        m.faces.remove(k);
        sc.set_part("post", m).unwrap();
        model_scene(&sc)
    }));
    assert_rates(&check("G_SELF_X", "G_SELF_X", pos, |s| {
        let src = stand(&mut Rng::new(s), 0.0, 0.0, "");
        let mut sc = Scene::new();
        sc.strict_manifold = false;
        forma_lang::eval_script(&mut sc, forma_lang::Dialect::Pipe, &src).unwrap();
        let mut r = Rng::new(5000 + s);
        let mut m = (**sc.get_part("cap").unwrap()).clone();
        let mut b = forma_core::primitives::make_box(8.0, 8.0, 40.0, 1);
        let c = m.aabb().center();
        b.translate(c + Vec3::new(r.range(-8.0, 8.0), r.range(-8.0, 8.0), 0.0));
        let off = m.verts.len();
        m.verts.extend(b.verts.iter().copied());
        for f in &b.faces {
            let mut g = f.clone();
            for v in g.verts.iter_mut() {
                *v += off;
            }
            m.faces.push(g);
        }
        sc.set_part("cap", m).unwrap();
        model_scene(&sc)
    }));
    assert_rates(&check("G_RAZOR", "G_RAZOR", pos, |s| {
        model(&stand(&mut Rng::new(s), 0.0, 0.0, "").replace(" | fillet(\"convex\", 1.5)", ""))
    }));
}

#[test]
fn g_thin_and_p_mass() {
    let pos = |s: u64| model(&bin(&mut Rng::new(s), 2.5, 1.0, 1.0, true));
    assert_rates(&check("G_THIN", "G_THIN", pos, |s| {
        let mut r = Rng::new(6000 + s);
        model(&bin(&mut Rng::new(s), r.range(0.4, 1.3), 1.0, 1.0, true))
    }));
    assert_rates(&check("P_MASS", "P_MASS", pos, |s| {
        let mut r = Rng::new(7000 + s);
        let w = r.range(50.0, 90.0);
        model(&format!(
            "{}block = box({w:.3}, {w:.3}, {w:.3}) | fillet(\"convex\", 1) | on(box_.top) | move({:.3}, 0, 0) | finish(\"cast_aluminium\")\n",
            bin(&mut Rng::new(s), 2.5, 1.0, 1.0, true).replace("lid = ", "_lid = "),
            0.0
        ))
    }));
}

#[test]
fn p_mass_spares_solid_forged_and_machined_metal() {
    // A solid steel block (a hammer head, a bar) is a real object: no P_MASS.
    for s in 0..N as u64 {
        let mut r = Rng::new(7500 + s);
        let w = r.range(30.0, 60.0);
        let m = model(&format!(
            "{}block = box({w:.3}, {w:.3}, {w:.3}) | fillet(\"convex\", 1) | on(box_.top) | finish(\"polished_steel\")\n",
            bin(&mut Rng::new(s), 2.5, 1.0, 1.0, true).replace("lid = ", "_lid = "),
        ));
        let c = codes(&m);
        assert!(
            !c.iter().any(|x| x.starts_with("P_MASS")),
            "seed {s}: {c:?}"
        );
    }
}

#[test]
fn p_hinge_capacity_topple() {
    let pos = |s: u64| model(&bin(&mut Rng::new(s), 2.5, 1.0, 1.0, true));
    assert_rates(&check("P_HINGE", "P_HINGE", pos, |s| {
        model(&bin(&mut Rng::new(s), 2.5, -1.0, 1.0, true))
    }));
    assert_rates(&check("P_CAPACITY", "P_CAPACITY", pos, |s| {
        let mut r = Rng::new(8000 + s);
        let k = if r.uniform() < 0.5 {
            r.range(0.5, 0.85)
        } else {
            r.range(1.15, 2.0)
        };
        model(&bin(&mut Rng::new(s), 2.5, 1.0, k, true))
    }));
    let pos_stand = |s: u64| model(&stand(&mut Rng::new(s), 0.0, 0.0, ""));
    assert_rates(&check("P_TOPPLE", "P_TOPPLE", pos_stand, |s| {
        let mut r = Rng::new(9000 + s);
        let dx = r.range(70.0, 160.0) * if r.uniform() < 0.5 { -1.0 } else { 1.0 };
        model(
            &stand(&mut Rng::new(s), 0.0, dx, "")
                .replace("finish(\"abs_matte\")", "finish(\"brass\")")
                .replace("box(30, 30, 8)", "box(60, 60, 30)"),
        )
    }));
}
