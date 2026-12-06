//! Language limits the first modelling trial ran into, and the next traps after them.
//! Each test names the limit it removes.

use forma_core::{MeshInvariants, Scene};
use forma_lang::{eval_script, Dialect};

fn run(script: &str) -> (Scene, forma_core::Observation) {
    let mut s = Scene::new();
    let obs = eval_script(&mut s, Dialect::Pipe, script)
        .unwrap_or_else(|e| panic!("script failed:\n{script}\nerr: {e}"));
    assert!(obs.ok, "expected ok, got: {}", obs.text);
    (s, obs)
}

fn err(script: &str) -> String {
    let mut s = Scene::new();
    eval_script(&mut s, Dialect::Pipe, script).expect_err("should fail")
}

fn size(s: &Scene, p: &str) -> [f64; 3] {
    let b = s.get_part(p).expect("part").aabb().size();
    [b.x, b.y, b.z]
}

fn solid(s: &Scene, p: &str) -> MeshInvariants {
    let inv = MeshInvariants::compute(s.get_part(p).expect("part"));
    assert!(
        inv.is_valid_solid(),
        "{p} not a valid solid: {}",
        inv.summary_line(p)
    );
    inv
}

/// Trial zero: `a + b` on two point lists was an arithmetic error.
#[test]
fn lists_concatenate_and_index() {
    let (s, _) = run(r#"
a = [(0, 0), (2, 0)]
b = [(2, 1), (0, 1)]
pts = a + b
n = len(pts)
last = pts[-1]
p = extrude2d(pts, 0, n) | move(last[0], 0, 0)
"#);
    let sz = size(&s, "p");
    assert!(
        (sz[0] - 2.0).abs() < 1e-9 && (sz[1] - 1.0).abs() < 1e-9 && (sz[2] - 4.0).abs() < 1e-9,
        "{sz:?}"
    );
    let e = err("x = [1, 2] - [1]\np = box(1, 1, 1)");
    assert!(e.contains("line 1") && e.contains("fix:"), "{e}");
    let e = err("x = [1, 2]\ny = x[5]\np = box(1,1,1)");
    assert!(
        e.contains("line 2") && e.contains("out of range") && e.contains("fix:"),
        "{e}"
    );
    let e = err("x = [1, 2] + 3\np = box(1,1,1)");
    assert!(e.contains("[item]"), "{e}");
}

/// Trial zero: `//` comments were "unexpected character '/'".
#[test]
fn double_slash_comments() {
    let (s, _) =
        run("// header\nw = 2 // trailing\nh = 8 / 2 // division still works\np = box(w, 1, h)\n");
    let sz = size(&s, "p");
    assert!((sz[0] - 2.0).abs() < 1e-12 && (sz[2] - 4.0).abs() < 1e-12);
}

/// Trial zero: a 32-point profile macro inside a 10-section loft hit the 2,048 macro-call cap.
/// The cap is now a work budget; runaway fan-out still stops with a clear message.
#[test]
fn macro_call_cap_raised_with_budget() {
    let (s, _) = run(r#"
def pt(i, r) = (r * cosd(i * 360 / 64), r * sind(i * 360 / 64))
def ring(r) = [pt(i, r) for i in range(64)]
secs = [(k * 0.1, ring(1 + 0.02 * k)) for k in range(40)]
p = loft(secs, 64)
"#);
    solid(&s, "p");
    // 40 rings × 64 points = 2,560 macro calls of pt plus 40 of ring: above the old cap of 2,048.
    let e = err(r#"
def a(x) = [x for i in range(500)]
def b(x) = [a(x) for i in range(500)]
def c(x) = [b(x) for i in range(500)]
y = c(1)
p = box(1,1,1)
"#);
    assert!(e.contains("fix:"), "{e}");
    assert!(
        e.contains("budget") || e.contains("limit") || e.contains("exceed"),
        "{e}"
    );
    let e = err("def f(x) = f(x)\ny = f(1)\np = box(1,1,1)");
    assert!(e.contains("recurse") && e.contains("fix:"), "{e}");
}

/// Trial zero: `bevel(..., segs=4)` silently fell back to a chamfer. `fillet` rounds or fails.
#[test]
fn fillet_rounds_or_says_why() {
    let (s, obs) = run("p = box(2, 2, 2) | fillet(\"all\", 0.3)\n");
    let inv = solid(&s, "p");
    assert!(
        obs.warnings.iter().all(|w| !w.contains("chamfer")),
        "{:?}",
        obs.warnings
    );
    let m = s.get_part("p").unwrap();
    assert!(m.faces.iter().any(|f| f.has_tag("fillet")));
    let r: f64 = 0.3;
    let core = 2.0 - 2.0 * r;
    let exact = core.powi(3)
        + 2.0 * r * 3.0 * core * core
        + std::f64::consts::PI * r * r * 3.0 * core
        + 4.0 / 3.0 * std::f64::consts::PI * r.powi(3);
    assert!(
        (inv.volume - exact).abs() / exact < 0.01,
        "{} vs {exact}",
        inv.volume
    );
    // A concave (valley) edge gets material added.
    let (s, _) = run("l = extrude2d([(0,-1),(1,-1),(1,1),(-1,1),(-1,0),(0,0)], 0, 1)\np = l | fillet(\"concave\", 0.2)\n");
    assert!(solid(&s, "p").volume > solid(&s, "l").volume);
    let e = err("p = box(1, 1, 0.1) | fillet(\"all\", 0.2)\n");
    assert!(
        e.contains("line 1") && e.contains("largest radius") && e.contains("fix:"),
        "{e}"
    );
    let e = err("p = box(1, 1, 1) | fillet(\"all\", 0.1, 1)\n");
    assert!(e.contains("chamfer") && e.contains("fix:"), "{e}");
}

/// Trial zero: lofts were faceted between sections. `smooth=` interpolates through them.
#[test]
fn loft_smooth_passes_through_sections() {
    let src = |sm: &str| {
        format!(
            "s = [(0, circle(1, 32)), (1, circle(1.6, 32)), (2, circle(0.8, 32)), (3, circle(1.2, 32))]\np = loft(s, 32{sm})\n"
        )
    };
    let (lin, _) = run(&src(""));
    let (c1, _) = run(&src(", smooth=\"c1\", steps=8"));
    let (c2, _) = run(&src(", smooth=\"c2\", steps=8"));
    let vl = solid(&lin, "p").volume;
    for (sc, name) in [(&c1, "c1"), (&c2, "c2")] {
        let m = sc.get_part("p").unwrap();
        let inv = solid(sc, "p");
        assert!(
            m.verts.len() > lin.get_part("p").unwrap().verts.len() * 3,
            "{name} adds rings"
        );
        // Every original section is still on the surface: a vertex at radius 1.6 at z = 1.
        let hit = m.verts.iter().any(|v| {
            (v.z - 1.0).abs() < 1e-9 && ((v.x * v.x + v.y * v.y).sqrt() - 1.6).abs() < 1e-9
        });
        assert!(hit, "{name} passes through the z=1 section");
        assert!(
            (inv.volume - vl).abs() / vl < 0.1 && inv.volume != vl,
            "{name} volume {} vs linear {vl}",
            inv.volume
        );
    }
    let e = err("p = loft([(0, circle(1)), (1, circle(2))], smooth=\"c3\")\n");
    assert!(e.contains("fix:"), "{e}");
}

/// Trap: unit-suffixed literals (`46mm`, `150ml`) convert to the scene unit.
#[test]
fn unit_literals_convert_to_scene_unit() {
    let (s, _) =
        run("units(\"mm\")\np = box(4.6cm, 46mm, 0.046m)\nv = 150ml\nq = box(v / 1000, 1, 1)\n");
    let sz = size(&s, "p");
    assert!(sz.iter().all(|x| (x - 46.0).abs() < 1e-9), "{sz:?}");
    assert!(
        (size(&s, "q")[0] - 150.0).abs() < 1e-9,
        "150 ml = 150,000 mm³"
    );
    let e = err("p = box(3mmm, 1, 1)\n");
    assert!(e.contains("unknown unit") && e.contains("fix:"), "{e}");
}

/// Trap: degree trigonometry and polar points (trial zero placed the valve with radians by hand).
#[test]
fn degree_trig_and_polar() {
    let (s, _) =
        run("a = sind(30) + cosd(60) + tand(45)\nq = polar(2, 90)\np = box(a, 1 + q[1], 1)\n");
    let sz = size(&s, "p");
    assert!(
        (sz[0] - 2.0).abs() < 1e-12 && (sz[1] - 3.0).abs() < 1e-12,
        "{sz:?}"
    );
    let (s, _) =
        run("m = max([3, 7, 2])\nn = min(4, 1, 9)\nt = sum([1, 2, 3])\np = box(m, n, t)\n");
    assert_eq!(size(&s, "p"), [7.0, 1.0, 6.0]);
}

/// Trap: profiles had to be hand-written (trial zero's rounded octagon was a 30-line expression).
#[test]
fn profile_builders() {
    let (s, _) = run(r#"
o = extrude2d(ngon(8, flat=2, r=0.2), 0, 1)
r = extrude2d(rrect(4, 2, 0.5), 0, 1)
c = extrude2d(circle(1, 64), 0, 1)
q = extrude2d(squircle(2, 2, 4), 0, 1)
e = extrude2d(ellipse(2, 1), 0, 1)
"#);
    for p in ["o", "r", "c", "q", "e"] {
        solid(&s, p);
    }
    // Across flats of the rounded octagon is still 2 (rounding only trims corners).
    let so = size(&s, "o");
    assert!((so[0] - 2.0).abs() < 1e-9, "{so:?}");
    let sr = size(&s, "r");
    assert!(
        (sr[0] - 4.0).abs() < 1e-9 && (sr[1] - 2.0).abs() < 1e-9,
        "{sr:?}"
    );
    let a = solid(&s, "r").volume;
    let exact = 4.0 * 2.0 - (4.0 - std::f64::consts::PI) * 0.25;
    assert!((a - exact).abs() / exact < 2e-3, "{a} vs {exact}");
    let e = err("p = extrude2d(rrect(1, 1, 0.8), 0, 1)\n");
    assert!(e.contains("fix:") && e.contains("r ≤"), "{e}");
}

/// Trap: a cross-section drawn in the side view needed `| rot(90, 0, 0)` and a sign guess.
#[test]
fn extrude2d_in_side_planes() {
    let (s, _) = run(r#"
xz = extrude2d([(0, 0), (3, 0), (0, 2)], 0, 1, plane="xz")
yz = extrude2d([(0, 0), (3, 0), (0, 2)], 0, 1, plane="yz")
"#);
    let a = s.get_part("xz").unwrap().aabb();
    assert!(
        (a.max.x - 3.0).abs() < 1e-12
            && (a.max.z - 2.0).abs() < 1e-12
            && (a.max.y - 1.0).abs() < 1e-12
    );
    let b = s.get_part("yz").unwrap().aabb();
    assert!(
        (b.max.y - 3.0).abs() < 1e-12
            && (b.max.z - 2.0).abs() < 1e-12
            && (b.max.x - 1.0).abs() < 1e-12
    );
    assert!(solid(&s, "xz").volume > 0.0 && solid(&s, "yz").volume > 0.0);
}

/// Trap: a cut that misses, or an add that floats, was silent until a render showed it.
#[test]
fn boolean_no_ops_warn() {
    let (_, obs) = run("p = box(1, 1, 1) | cut(box(0.2, 0.2, 0.2) | move(5, 0, 0))\n");
    assert!(
        obs.warnings
            .iter()
            .any(|w| w.contains("removed nothing") && w.contains("fix:")),
        "{:?}",
        obs.warnings
    );
    let (_, obs) = run("p = box(1, 1, 1) | add(box(0.2, 0.2, 0.2) | move(5, 0, 0))\n");
    assert!(
        obs.warnings
            .iter()
            .any(|w| w.contains("do not touch") && w.contains("fix:")),
        "{:?}",
        obs.warnings
    );
    let (_, obs) = run("p = box(1, 1, 1) | add(box(0.2, 0.2, 2))\n");
    assert!(
        obs.warnings.iter().all(|w| !w.contains("do not touch")),
        "{:?}",
        obs.warnings
    );
}

/// Error messages name the line, the construct and a fix.
#[test]
fn errors_name_line_construct_and_fix() {
    for (src, line) in [
        ("w = 1\np = box(w, 1, zz)\n", "line 2"),
        ("p = box(1, 1, 1) $ 2\n", "line 1"),
        ("a = 1\nb = (1, 2) + 2\np = box(1,1,1)\n", "line 2"),
    ] {
        let e = err(src);
        assert!(e.contains(line) && e.contains("fix:"), "{src:?} -> {e}");
    }
}
