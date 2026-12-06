//! Defects found by the verification, each as a test that states the correct behaviour.
//! These tests FAIL at the verified head (2ff12a2); they are reports, not repairs.
//!
//!   cd bench/world/collide/verify && cargo test --release

use forma_collide::collider::{narrow_shapes, MAX_CONTACT_PAIR};
use forma_collide::convex::{query, ConvexOptions, Placed};
use forma_collide::query::{time_of_impact, Motion};
use forma_collide::{CollideOptions, PreContact, Shape};

const I: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

fn q(s1: &Shape, p1: [f64; 3], s2: &Shape, p2: [f64; 3]) -> (f64, f64) {
    let r = query(
        &Placed { shape: s1, pos: p1, mat: I },
        &Placed { shape: s2, pos: p2, mat: I },
        &ConvexOptions::default(),
    );
    (r.dist, r.err)
}

fn ncon(s1: &Shape, p1: [f64; 3], s2: &Shape, p2: [f64; 3]) -> usize {
    let mut c = [PreContact::default(); MAX_CONTACT_PAIR];
    narrow_shapes(&mut c, 0.0, s1, &p1, &I, s2, &p2, &I, &CollideOptions::default()).expect("narrow")
}

/// Certified interval must contain the truth. Truth from the independent referee (certified
/// branch and bound over support functions, `collide-verify referee`) and, for the sphere
/// inside the cylinder, the closed form −(min(400 − |(87, 29)|, 400 − 40) + 3).
#[test]
fn convex_query_deep_penetration_reported_as_touching() {
    // sphere r = 3 deep inside a cylinder r = 400, half-length 400 (closed form −311.2939...)
    let cyl = Shape::Cylinder { radius: 400.0, half_length: 400.0 };
    let sph = Shape::Sphere { radius: 3.0 };
    let exact = -((400.0 - (87.0f64 * 87.0 + 29.0 * 29.0).sqrt()).min(360.0) + 3.0);
    let (d, e) = q(&sph, [87.0, 29.0, 40.0], &cyl, [0.0; 3]);
    assert!((d - exact).abs() <= e + 1e-9, "sphere in cylinder: ours {d} ± {e}, exact {exact}");
}

#[test]
fn convex_query_sphere_through_thin_ellipsoid() {
    // referee: [−5.5914420940, −5.5914420939]
    let ell = Shape::Ellipsoid { radii: [17.5, 18.2, 1.6] };
    let sph = Shape::Sphere { radius: 4.0 };
    let (d, e) = q(&ell, [0.0; 3], &sph, [1.8, 0.0, 0.0]);
    assert!((d + 5.591442094).abs() <= e + 1e-8, "ours {d} ± {e}");
}

/// The collision pass drops these contacts entirely (MuJoCo 4.1 reports one each:
/// −5.59 / −311.29 / −311.29 m).
#[test]
fn collision_pass_misses_deep_contacts() {
    let ell = Shape::Ellipsoid { radii: [17.5, 18.2, 1.6] };
    let sph = Shape::Sphere { radius: 4.0 };
    assert!(ncon(&sph, [1.8, 0.0, 0.0], &ell, [0.0; 3]) >= 1, "sphere through thin ellipsoid");
    let big = Shape::Cylinder { radius: 400.0, half_length: 400.0 };
    let cap = Shape::Capsule { radius: 3.0, half_length: 1.0 };
    assert!(ncon(&cap, [87.0, 29.0, 40.0], &big, [0.0; 3]) >= 1, "capsule inside cylinder");
    let small = Shape::Cylinder { radius: 3.0, half_length: 2.0 };
    assert!(ncon(&big, [0.0; 3], &small, [87.0, 29.0, 40.0]) >= 1, "cylinder inside cylinder");
}

/// A 5 mm ball at 1000 m/s grazing a 1 cm plate at 1e-3 rad hits it at t = 0.5 ms; conservative
/// advancement stops after 10,000 iterations and reports no impact (the ball tunnels).
#[test]
fn time_of_impact_grazing_bullet_tunnels() {
    let plate = Shape::Box { half: [1.0, 1.0, 0.005] };
    let r = 0.0025;
    let ang = 1e-3f64;
    let gap = 0.5e-3 * 1000.0 * ang.sin();
    let t = time_of_impact(
        &Shape::Sphere { radius: r },
        &[-0.6, 0.0, 0.005 + r + gap],
        &I,
        &Motion { lin: [1000.0 * ang.cos(), 0.0, -1000.0 * ang.sin()], ang: [0.0; 3] },
        &plate,
        &[0.0; 3],
        &I,
        &Motion::default(),
        1e-3,
        0.0,
        1e-9,
    );
    assert!(matches!(t, Some(t) if (t - 0.5e-3).abs() < 1e-9), "got {t:?}, expected Some(5e-4)");
}

/// An ellipsoid standing upright on the centre of a box, 1 cm into it: the canonical resting
/// contact. MuJoCo 4.1 reports one contact at −0.0099999999; the collision pass reports none
/// and the convex query reports +4e-14 ± 4e-14 (certified "touching").
#[test]
fn ellipsoid_resting_on_box_centre_has_no_contact() {
    let ell = Shape::Ellipsoid { radii: [0.5, 0.5, 1.0] };
    let bx = Shape::Box { half: [1.0, 1.0, 1.0] };
    let (d, e) = q(&ell, [0.0, 0.0, 1.99], &bx, [0.0; 3]);
    assert!((d + 0.01).abs() <= e + 1e-9, "query: ours {d} ± {e}, exact -0.01");
    assert!(ncon(&ell, [0.0, 0.0, 1.99], &bx, [0.0; 3]) >= 1, "collision pass: no contact");
}

/// Same failure in the convex query (`geom_distance`, `body_distance`) for an axis-aligned
/// sphere–box pose (box rotated by ~1e-12 rad): sphere r = 0.055 whose centre is 4.1 mm inside
/// the box's +y face, on the face's centre line. Exact (40 digits): −0.0591288039250470.
#[test]
fn convex_query_sphere_centred_inside_box_face() {
    let r = query(
        &Placed {
            shape: &Shape::Sphere { radius: 0.05501338171827809 },
            pos: [0.4464720340687073, -0.2599056791232945, -0.5997480133263137],
            mat: I,
        },
        &Placed {
            shape: &Shape::Box { half: [0.4058708763473377, 0.662814840086779, 0.25008499229634856] },
            pos: [0.4464720340687073, -0.9186050970033046, -0.5997480133263137],
            mat: [
                1.0, -6.63483542509283e-13, -2.1243465463290873e-13,
                6.634835425095359e-13, 1.0, 1.1905783213825393e-12,
                2.124346546321188e-13, -1.1905783213826802e-12, 1.0,
            ],
        },
        &ConvexOptions::default(),
    );
    let exact = -0.059128803925047005;
    assert!((r.dist - exact).abs() <= r.err + 1e-9, "ours {} ± {}, exact {exact}", r.dist, r.err);
}

/// MuJoCo 4.1 builds the collision hull from every vertex of an OBJ file, including vertices no
/// face references; forma-collide's reader drops them (src/mesh.rs, read_obj), silently changing
/// the geometry. A sphere at (30, 30, 30) is inside MuJoCo's hull (1 contact, depth 1.07 m);
/// ours reports none.
#[test]
fn obj_unreferenced_vertices_are_dropped() {
    let dir = std::env::temp_dir().join("collide_verify_unref");
    std::fs::create_dir_all(&dir).expect("dir");
    let obj = dir.join("unref.obj");
    let cube = "v -1 -1 -1\nv 1 -1 -1\nv 1 1 -1\nv -1 1 -1\nv -1 -1 1\nv 1 -1 1\nv 1 1 1\nv -1 1 1\n";
    let faces = "f 1 2 3\nf 1 3 4\nf 5 6 7\nf 5 7 8\nf 1 2 6\nf 1 6 5\nf 2 3 7\nf 2 7 6\nf 3 4 8\nf 3 8 7\nf 4 1 5\nf 4 5 8\n";
    std::fs::write(&obj, format!("{cube}v 50 50 50\n{faces}")).expect("write");
    let xml = format!(
        r#"<mujoco><asset><mesh name="m" file="{}"/></asset><worldbody>
        <body><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><geom type="mesh" mesh="m"/></body>
        <body pos="30 30 30"><freejoint/><geom type="sphere" size="0.5"/></body></worldbody></mujoco>"#,
        obj.display()
    );
    let m = forma_dyn::mjcf::load_str(&xml).expect("model");
    let mut c = forma_collide::Collider::new(&m, CollideOptions::default()).expect("collider");
    let mut d = forma_dyn::Data::new(&m);
    forma_dyn::smooth::kinematics(&m, &mut d);
    c.update(&d);
    let mut out = Vec::new();
    c.collide(&mut out).expect("collide");
    assert_eq!(out.len(), 1, "MuJoCo reports 1 contact (dist -1.0656)");
}

/// A box-like mesh foot standing exactly level on a box-like mesh floor (yawed, 0.6–2.8 mm
/// deep; MuJoCo's own processed vertices and poses, tests/data/flat_mesh_on_mesh.txt). MuJoCo
/// 4.1 returns the 4-point face manifold on all five poses; the collision pass returns a single
/// corner point on each, so the patch supports no moment (the true centre of pressure is up to
/// 0.12 m away from that point).
#[test]
fn level_mesh_foot_on_mesh_gets_one_point() {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/flat_mesh_on_mesh.txt"))
        .expect("data");
    let mut counts = Vec::new();
    for line in text.lines().filter(|l| !l.trim().is_empty()) {
        let v: Vec<f64> = line.split_whitespace().map(|x| x.parse().expect("num")).collect();
        let mut k = 0;
        let mut geo = || {
            let t = v[k] as usize;
            let pos = [v[k + 4], v[k + 5], v[k + 6]];
            let mut mat = [0.0; 9];
            mat.copy_from_slice(&v[k + 7..k + 16]);
            let np = v[k + 16] as usize;
            let pts: Vec<[f64; 3]> = (0..np).map(|i| [v[k + 17 + 3 * i], v[k + 18 + 3 * i], v[k + 19 + 3 * i]]).collect();
            k += 17 + 3 * np;
            assert_eq!(t, 7);
            (pos, mat, Shape::Convex(std::sync::Arc::new(forma_collide::mesh::ConvexHull::new(&pts).expect("hull"))))
        };
        let (p1, m1, s1) = geo();
        let (p2, m2, s2) = geo();
        let mut c = [PreContact::default(); MAX_CONTACT_PAIR];
        let n = narrow_shapes(&mut c, 0.0, &s1, &p1, &m1, &s2, &p2, &m2, &CollideOptions::default()).expect("narrow");
        counts.push(n);
    }
    assert!(counts.iter().all(|&n| n >= 3), "contacts per level foot: {counts:?} (MuJoCo: 4 each)");
}

/// Re-verification (head 2d15764), fresh fuzz seed 24 with new families: penetrating pairs on
/// MuJoCo 4.1's own poses (tests/data/missed_contacts.txt; truth by the certified referee,
/// 1e-6 m wide; depths 0.27 mm to 80 m) where MuJoCo reports 1–4 contacts and the collision
/// pass reports none. The convex query returns ~1e-14 m with a wide interval, so the
/// certificate is honest but the pass still drops the contact.
#[test]
fn collision_pass_misses_contacts_fresh_seed() {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/missed_contacts.txt"))
        .expect("data");
    let mut missed = Vec::new();
    for (i, line) in text.lines().filter(|l| !l.trim().is_empty()).enumerate() {
        let v: Vec<f64> = line.split_whitespace().map(|x| x.parse().expect("num")).collect();
        let mut k = 0;
        let mut geo = || {
            let t = v[k] as usize;
            let size = [v[k + 1], v[k + 2], v[k + 3]];
            let pos = [v[k + 4], v[k + 5], v[k + 6]];
            let mut mat = [0.0; 9];
            mat.copy_from_slice(&v[k + 7..k + 16]);
            let np = v[k + 16] as usize;
            let pts: Vec<[f64; 3]> = (0..np).map(|i| [v[k + 17 + 3 * i], v[k + 18 + 3 * i], v[k + 19 + 3 * i]]).collect();
            k += 17 + 3 * np;
            let s = match t {
                2 => Shape::Sphere { radius: size[0] },
                3 => Shape::Capsule { radius: size[0], half_length: size[1] },
                4 => Shape::Ellipsoid { radii: size },
                5 => Shape::Cylinder { radius: size[0], half_length: size[1] },
                6 => Shape::Box { half: size },
                _ => Shape::Convex(std::sync::Arc::new(forma_collide::mesh::ConvexHull::new(&pts).expect("hull"))),
            };
            (t, pos, mat, s)
        };
        let a = geo();
        let b = geo();
        let (a, b) = if a.0 > b.0 { (b, a) } else { (a, b) };
        let mut c = [PreContact::default(); MAX_CONTACT_PAIR];
        let n = narrow_shapes(&mut c, 0.0, &a.3, &a.1, &a.2, &b.3, &b.1, &b.2, &CollideOptions::default()).expect("narrow");
        if n == 0 {
            missed.push(i);
        }
    }
    assert!(missed.is_empty(), "no contact on poses {missed:?} (MuJoCo: at least one each)");
}

/// Round 3 (head e4d23be): "undecided pairs get a contact at the deep end". On 25,000 fresh
/// fuzz pairs (seed 32) 46 pairs the certified referee proves separated (truth ≥ the first number
/// in tests/data/spurious_contacts.truth) get an active contact. Worst: a 1.5 cm box against a
/// large mesh, truly 72 µm apart (MuJoCo: no contact, 67 µm), reported 13.8 mm deep — nearly the
/// box's own size, a phantom contact that would kick the body. Statement: no contact deeper than
/// 0.1 mm on a pair that is certainly separated.
#[test]
fn undecided_pairs_get_phantom_deep_contacts() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/");
    let text = std::fs::read_to_string(format!("{dir}spurious_contacts.txt")).expect("data");
    let mut bad = Vec::new();
    for (i, line) in text.lines().filter(|l| !l.trim().is_empty()).enumerate() {
        let v: Vec<f64> = line.split_whitespace().map(|x| x.parse().expect("num")).collect();
        let mut k = 0;
        let mut geo = || {
            let t = v[k] as usize;
            let size = [v[k + 1], v[k + 2], v[k + 3]];
            let pos = [v[k + 4], v[k + 5], v[k + 6]];
            let mut mat = [0.0; 9];
            mat.copy_from_slice(&v[k + 7..k + 16]);
            let np = v[k + 16] as usize;
            let pts: Vec<[f64; 3]> = (0..np).map(|i| [v[k + 17 + 3 * i], v[k + 18 + 3 * i], v[k + 19 + 3 * i]]).collect();
            k += 17 + 3 * np;
            let s = match t {
                2 => Shape::Sphere { radius: size[0] },
                3 => Shape::Capsule { radius: size[0], half_length: size[1] },
                4 => Shape::Ellipsoid { radii: size },
                5 => Shape::Cylinder { radius: size[0], half_length: size[1] },
                6 => Shape::Box { half: size },
                _ => Shape::Convex(std::sync::Arc::new(forma_collide::mesh::ConvexHull::new(&pts).expect("hull"))),
            };
            (t, pos, mat, s)
        };
        let a = geo();
        let b = geo();
        let (a, b) = if a.0 > b.0 { (b, a) } else { (a, b) };
        let mut c = [PreContact::default(); MAX_CONTACT_PAIR];
        let n = narrow_shapes(&mut c, 0.0, &a.3, &a.1, &a.2, &b.3, &b.1, &b.2, &CollideOptions::default()).expect("narrow");
        let deepest = c[..n].iter().map(|x| x.dist).fold(f64::INFINITY, f64::min);
        if deepest < -1e-4 {
            bad.push((i, deepest));
        }
    }
    assert!(bad.is_empty(), "phantom contacts deeper than 0.1 mm on certainly separated pairs: {bad:?}");
}

/// Round 3 (head e4d23be): on fresh pairs (seeds 31 and 32, MuJoCo's own poses), 23 penetrating
/// pairs get a deepest contact more than 1 mm deeper than the certified truth while MuJoCo's is
/// within 1 mm (cylinder–cylinder 0.0696 m deep reported at 11.1 m; cylinder–mesh 46.8 m at
/// 297.8 m), in both `Auto` and `Reference` manifold modes. A contact that deep kicks the body.
#[test]
fn contacts_far_deeper_than_truth() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/");
    let text = std::fs::read_to_string(format!("{dir}overdeep_contacts.txt")).expect("data");
    let truth: Vec<f64> = std::fs::read_to_string(format!("{dir}overdeep_contacts.truth")).expect("truth").lines().map(|l| l.split_whitespace().next().expect("lo").parse().expect("num")).collect();
    let mut bad = Vec::new();
    for (i, line) in text.lines().filter(|l| !l.trim().is_empty()).enumerate() {
        let v: Vec<f64> = line.split_whitespace().map(|x| x.parse().expect("num")).collect();
        let mut k = 0;
        let mut geo = || {
            let t = v[k] as usize;
            let size = [v[k + 1], v[k + 2], v[k + 3]];
            let pos = [v[k + 4], v[k + 5], v[k + 6]];
            let mut mat = [0.0; 9];
            mat.copy_from_slice(&v[k + 7..k + 16]);
            let np = v[k + 16] as usize;
            let pts: Vec<[f64; 3]> = (0..np).map(|i| [v[k + 17 + 3 * i], v[k + 18 + 3 * i], v[k + 19 + 3 * i]]).collect();
            k += 17 + 3 * np;
            let s = match t {
                2 => Shape::Sphere { radius: size[0] },
                3 => Shape::Capsule { radius: size[0], half_length: size[1] },
                4 => Shape::Ellipsoid { radii: size },
                5 => Shape::Cylinder { radius: size[0], half_length: size[1] },
                6 => Shape::Box { half: size },
                _ => Shape::Convex(std::sync::Arc::new(forma_collide::mesh::ConvexHull::new(&pts).expect("hull"))),
            };
            (t, pos, mat, s)
        };
        let a = geo();
        let b = geo();
        let (a, b) = if a.0 > b.0 { (b, a) } else { (a, b) };
        let mut c = [PreContact::default(); MAX_CONTACT_PAIR];
        let n = narrow_shapes(&mut c, 0.0, &a.3, &a.1, &a.2, &b.3, &b.1, &b.2, &CollideOptions::default()).expect("narrow");
        let deepest = c[..n].iter().map(|x| x.dist).fold(f64::INFINITY, f64::min);
        if deepest < truth[i] - 1e-3 {
            bad.push((i, deepest, truth[i]));
        }
    }
    assert!(bad.is_empty(), "contacts more than 1 mm deeper than the certified truth (index, ours, truth lower bound): {bad:?}");
}

/// Round 3: the default `ManifoldMode::Auto` widens the patch with boundary points at distance
/// exactly 0. At MuJoCo's default margin 0 the contract marks them `exclude = dist >=
/// includemargin` = true: they are generated but carry no force, so the wrench coverage that
/// `Auto` is credited with does not reach a solver that follows the contract. A box tilted 1°
/// pressing 1 mm into the floor: every point of the patch should be usable.
#[test]
fn auto_patch_points_are_inactive_at_default_margin() {
    let xml = r#"<mujoco><worldbody><geom type="plane" size="0 0 1"/>
      <body><freejoint/><geom type="box" size="0.1 0.05 0.02"/></body></worldbody></mujoco>"#;
    let m = forma_dyn::mjcf::load_str(xml).expect("model");
    let mut c = forma_collide::Collider::new(&m, CollideOptions::default()).expect("collider");
    let th = 1f64.to_radians();
    let rot = [th.cos(), 0.0, th.sin(), 0.0, 1.0, 0.0, -th.sin(), 0.0, th.cos()];
    // lowest corner 1 mm below the floor
    let low = -(0.1 * th.sin() + 0.02 * th.cos());
    let id = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    c.set_geom_poses(&[[0.0; 3], [0.0, 0.0, -0.001 - low]], &[id, rot]);
    let mut out = Vec::new();
    c.collide(&mut out).expect("collide");
    let inactive: Vec<f64> = out.iter().filter(|k| k.exclude).map(|k| k.dist).collect();
    assert!(inactive.is_empty(), "{} of {} patch contacts are generated inactive (dist {:?})", inactive.len(), out.len(), inactive);
}

/// Round 3: one collision-pass call that does not return. A convex hull of 24 points (87 × 89 ×
/// 1,438 m) and a 1.3 × 3.7 × 1.2 mm box 44 m away, pair margin 1 mm (truth: separated by
/// 8.2e-6 m, inside the margin band; tests/data/stall_pose.txt, fresh fuzz seed 31 with the new
/// families). `narrow_shapes` runs for minutes (the convex query on the same pose also does, at
/// any margin). A collision step must finish: budget 5 s here.
#[test]
fn collision_pass_stalls_on_one_pose() {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/stall_pose.txt")).expect("data");
    let v: Vec<f64> = text.split_whitespace().map(|x| x.parse().expect("num")).collect();
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut k = 0;
        let mut geo = || {
            let t = v[k] as usize;
            let size = [v[k + 1], v[k + 2], v[k + 3]];
            let pos = [v[k + 4], v[k + 5], v[k + 6]];
            let mut mat = [0.0; 9];
            mat.copy_from_slice(&v[k + 7..k + 16]);
            let np = v[k + 16] as usize;
            let pts: Vec<[f64; 3]> = (0..np).map(|i| [v[k + 17 + 3 * i], v[k + 18 + 3 * i], v[k + 19 + 3 * i]]).collect();
            k += 17 + 3 * np;
            let s = if t == 6 { Shape::Box { half: size } } else { Shape::Convex(std::sync::Arc::new(forma_collide::mesh::ConvexHull::new(&pts).expect("hull"))) };
            (t, pos, mat, s)
        };
        let a = geo();
        let b = geo();
        let margin = v[k];
        let (a, b) = if a.0 > b.0 { (b, a) } else { (a, b) };
        let mut c = [PreContact::default(); MAX_CONTACT_PAIR];
        let n = narrow_shapes(&mut c, margin, &a.3, &a.1, &a.2, &b.3, &b.1, &b.2, &CollideOptions::default()).expect("narrow");
        let _ = tx.send(n);
    });
    let r = rx.recv_timeout(std::time::Duration::from_secs(5));
    assert!(r.is_ok(), "narrow_shapes did not return within 5 s");
}
