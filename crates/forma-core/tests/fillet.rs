//! True rounded fillets on polyhedral and swept solids (convex and concave edges).

use forma_core::fillet::fillet_edges;
use forma_core::math::Vec3;
use forma_core::ops::bevel_edges_with_warning;
use forma_core::primitives::{make_box, make_cylinder, make_extrude_2d, make_sweep};
use forma_core::{EdgeSelector, MeshInvariants, PolyMesh};
use std::f64::consts::PI;

fn solid(m: &PolyMesh) -> MeshInvariants {
    let inv = MeshInvariants::compute(m);
    assert!(
        inv.is_valid_solid(),
        "not a valid solid: {}",
        inv.summary_line("m")
    );
    inv
}

/// Analytic volume of an a×b×c box with every edge rounded to radius r.
fn rounded_box_volume(a: f64, b: f64, c: f64, r: f64) -> f64 {
    let (x, y, z) = (a - 2.0 * r, b - 2.0 * r, c - 2.0 * r);
    x * y * z
        + 2.0 * r * (x * y + y * z + x * z)
        + PI * r * r * (x + y + z)
        + 4.0 / 3.0 * PI * r.powi(3)
}

#[test]
fn box_all_edges_is_a_rolling_ball_fillet() {
    let b = make_box(2.0, 2.0, 2.0, 1);
    let (m, warn) = bevel_edges_with_warning(&b, &EdgeSelector::All, 0.3, 8, 2).expect("fillet");
    let inv = solid(&m);
    assert!(
        warn.is_none(),
        "box corners are exact ball corners: {warn:?}"
    );
    let exact = rounded_box_volume(2.0, 2.0, 2.0, 0.3);
    let rel = (inv.volume - exact).abs() / exact;
    // 8 chords per quarter circle: inscribed polygon area error 1 - sin(x)/x terms, < 0.5 %.
    assert!(
        rel < 0.005,
        "volume {} vs analytic {exact} ({:.3} %)",
        inv.volume,
        rel * 100.0
    );
    // Every vertex of the rounded region lies on its rolling-ball surface: no vertex is
    // farther than r·(1-cos(π/16)) inside the analytic rounded box (here all on or inside it).
    let r = 0.3;
    let c = 1.0 - r;
    let mut worst: f64 = 0.0;
    for v in &m.verts {
        let q = Vec3::new(v.x.abs().min(c), v.y.abs().min(c), v.z.abs().min(c));
        let d = Vec3::new(v.x.abs(), v.y.abs(), v.z.abs()) - q;
        // distance outward from the core box = r on the exact surface
        worst = worst.max((d.len() - r).abs());
    }
    assert!(
        worst < 1e-9 + r * (1.0 - (PI / 16.0).cos()) * 1.01,
        "max deviation from the ball surface {worst}"
    );
    assert!(m.faces.iter().any(|f| f.has_tag("fillet")));
}

#[test]
fn concave_edge_adds_material() {
    // L-shaped prism: one inside (concave) vertical edge at the origin.
    let l = make_extrude_2d(
        &[
            (0.0, -1.0),
            (1.0, -1.0),
            (1.0, 1.0),
            (-1.0, 1.0),
            (-1.0, 0.0),
            (0.0, 0.0),
        ],
        0.0,
        1.0,
        1,
    )
    .expect("L");
    let v0 = solid(&l).volume;
    let edges = EdgeSelector::parse_simple("concave")
        .expect("sel")
        .select(&l);
    assert_eq!(edges.len(), 1, "one concave edge");
    let r = 0.2;
    let (m, _) = fillet_edges(&l, &edges, r, 8, 2).expect("concave fillet");
    let v1 = solid(&m).volume;
    // Exact for the 8-chord section: the quarter-circle spandrel plus the 8 circular segments
    // the chords leave outside the arc.
    let th = PI / 2.0 / 8.0;
    let added = (1.0 - PI / 4.0) * r * r + 8.0 * 0.5 * r * r * (th - th.sin());
    assert!(v1 > v0, "a concave fillet adds material");
    assert!(
        ((v1 - v0) - added).abs() / added < 1e-6,
        "added {} vs exact {added}",
        v1 - v0
    );
}

#[test]
fn convex_selector_excludes_the_valley() {
    let l = make_extrude_2d(
        &[
            (0.0, -1.0),
            (1.0, -1.0),
            (1.0, 1.0),
            (-1.0, 1.0),
            (-1.0, 0.0),
            (0.0, 0.0),
        ],
        0.0,
        1.0,
        1,
    )
    .expect("L");
    let cx = EdgeSelector::parse_simple("convex")
        .expect("sel")
        .select(&l);
    let sh = EdgeSelector::parse_simple("sharp").expect("sel").select(&l);
    assert_eq!(cx.len() + 1, sh.len());
    let (m, _) = fillet_edges(&l, &sh, 0.1, 4, 2).expect("mixed convex+concave fillet");
    solid(&m);
}

#[test]
fn swept_solid_rims_and_cylinder_caps() {
    // A square section swept along a bend: sharp longitudinal edges and cap rims.
    let prof = [(-0.1, -0.1), (0.1, -0.1), (0.1, 0.1), (-0.1, 0.1)];
    let path: Vec<Vec3> = (0..=12)
        .map(|i| {
            let a = i as f64 / 12.0 * PI / 2.0;
            Vec3::new(a.cos(), 0.0, a.sin())
        })
        .collect();
    let sw = make_sweep(&prof, &path, false, 1).expect("sweep");
    let edges = EdgeSelector::Sharp { min_deg: 35.0 }.select(&sw);
    let (m, _) = fillet_edges(&sw, &edges, 0.03, 4, 2).expect("sweep fillet");
    let inv = solid(&m);
    assert!(inv.volume < solid(&sw).volume);

    let c = make_cylinder(1.0, 2.0, 48, 1);
    let edges = EdgeSelector::Sharp { min_deg: 35.0 }.select(&c);
    let (m, _) = fillet_edges(&c, &edges, 0.15, 6, 2).expect("cylinder cap fillet");
    let inv = solid(&m);
    // Exact: πR²h − 2·(cap rim loss) with rim loss = 2π(R − r(1 − ...)) ... compare loosely to
    // the torus-section formula: loss per rim = (1 − π/4)·r²·2π(R − 0.2234 r).
    let r: f64 = 0.15;
    let ring = 1.0 - (4.0 * r) / (3.0 * PI) * 0.0;
    let loss = 2.0 * (1.0 - PI / 4.0) * r * r * 2.0 * PI * (ring - 0.2234 * r);
    let v_cyl = solid(&c).volume;
    assert!(
        ((v_cyl - inv.volume) - loss).abs() / loss < 0.06,
        "rim loss {} vs {loss}",
        v_cyl - inv.volume
    );
}

#[test]
fn too_large_radius_says_where_and_what_fits() {
    let b = make_box(1.0, 1.0, 0.1, 1);
    let edges = EdgeSelector::All.select(&b);
    let e = fillet_edges(&b, &edges, 0.2, 4, 2).expect_err("0.2 cannot fit on a 0.1 slab");
    assert!(e.contains("largest radius"), "{e}");
    assert!(e.contains("fix:"), "{e}");
}

#[test]
fn bevel_segs_one_keeps_the_old_chamfer() {
    let b = make_box(2.0, 2.0, 2.0, 1);
    let (m, _) = bevel_edges_with_warning(&b, &EdgeSelector::All, 0.3, 1, 2).expect("chamfer");
    solid(&m);
    assert!(!m.faces.iter().any(|f| f.has_tag("fillet")));
}

#[test]
fn shelled_box_rim_slivers_slide_inside_their_plane() {
    // The rim of an open shelled box is triangulated with long thin triangles whose diagonals
    // leave the outer corners at a grazing angle. Coplanar triangles merge first, so corners
    // slide along the rim's mitres, and every section vertex lies on the rolling-ball arc.
    let b = make_box(76.5, 76.5, 48.6, 1);
    let sh = forma_core::ops::shell_solid(&b, 2.5, true, 2).expect("shell");
    let edges = EdgeSelector::Convex { min_deg: 35.0 }.select(&sh);
    let (m, _) = fillet_edges(&sh, &edges, 0.8, 4, 3).expect("rim fillet");
    let inv = solid(&m);
    let v0 = solid(&sh).volume;
    // Removed: the corner regions of 4-strip arcs, r²·(1 − 2·sin 22.5°) per unit of convex
    // edge (outer bottom, outer verticals, outer and inner rim), less at the corners.
    let convex_len = 4.0 * 76.5 + 4.0 * 48.6 + 4.0 * 76.5 + 4.0 * 71.5;
    let per_len = 0.8 * 0.8 * (1.0 - 2.0 * (PI / 8.0).sin());
    let removed = v0 - inv.volume;
    let expect = per_len * convex_len;
    assert!(
        removed > 0.0 && (removed - expect).abs() / expect < 0.02,
        "removed {removed} vs ≈ {expect}"
    );
    // The rim stays flat: every vertex at the top is within the rim plane.
    let top = m.aabb().max.z;
    assert!((top - sh.aabb().max.z).abs() < 1e-9);
    // Outer-rim strip on the −x wall, cut by the plane y = 0: the cut points sit on the arc
    // about (x, z) = (−37.45, 23.5).
    let mut on_arc = 0;
    for f in &m.faces {
        let n = f.verts.len();
        for i in 0..n {
            let (p, q) = (m.verts[f.verts[i]], m.verts[f.verts[(i + 1) % n]]);
            if p.y * q.y >= 0.0 {
                continue;
            }
            let v = p + (q - p) * (p.y / (p.y - q.y));
            if v.x < -37.46 && v.z > 23.51 {
                let d = ((v.x + 37.45).powi(2) + (v.z - 23.5).powi(2)).sqrt();
                assert!((d - 0.8).abs() < 1e-9, "off the arc by {} at {v:?}", d - 0.8);
                on_arc += 1;
            }
        }
    }
    assert!(on_arc >= 3, "{on_arc}");
}
