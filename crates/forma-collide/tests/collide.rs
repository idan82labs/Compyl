//! Unit and degenerate-case tests of forma-collide (no reference engine needed).
#![expect(
    clippy::needless_range_loop,
    reason = "byte-level writers index coordinates explicitly"
)]

use forma_collide::collider::narrow_shapes;
use forma_collide::convex::{query, ConvexOptions, Placed};
use forma_collide::math::{col, dot, mul_mv, norm, quat2mat, sub, IDENTITY, M3, V3};
use forma_collide::mesh::{read_vertices, ConvexHull};
use forma_collide::params::{mix, mix_solimp, mix_solref, FricMix, GeomParams, SolMix, MINMU};
use forma_collide::query::{ray_shape, time_of_impact, Motion};
use forma_collide::shape::point_distance;
use forma_collide::{CollideOptions, Collider, ContactSource, PreContact, Shape};
use std::sync::Arc;

/// The reference (MuJoCo) manifold of a pair.
fn pair(s1: &Shape, p1: V3, m1: M3, s2: &Shape, p2: V3, m2: M3, margin: f64) -> Vec<PreContact> {
    let mut con = vec![PreContact::default(); 8];
    let n = narrow_shapes(
        &mut con,
        margin,
        s1,
        &p1,
        &m1,
        s2,
        &p2,
        &m2,
        &CollideOptions::reference(),
    )
    .expect("narrow");
    con.truncate(n);
    con
}

fn rot(axis: V3, angle: f64) -> M3 {
    let n = norm(&axis);
    let s = (0.5 * angle).sin() / n;
    quat2mat(&[(0.5 * angle).cos(), axis[0] * s, axis[1] * s, axis[2] * s])
}

fn tmp(name: &str) -> std::path::PathBuf {
    let d = std::path::PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("forma_collide_tests");
    std::fs::create_dir_all(&d).expect("tmp dir");
    d.join(name)
}

// ------------------------------------------------------------------------- mesh readers

#[test]
fn obj_reader_keeps_every_vertex() {
    let p = tmp("a.obj");
    std::fs::write(&p, "# cube corner\nv 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nv 9 9 9\nf 1 2 3\nf 1/1/1 2//2 4\nf -5 -4 -2\n").expect("write");
    let v = read_vertices(&p).expect("read");
    // MuJoCo builds the hull from every vertex, including ones no face references
    assert_eq!(v.len(), 5);
    assert!(v.contains(&[9.0, 9.0, 9.0]));
}

#[test]
fn readers_fail_loudly() {
    let bad_obj = tmp("bad.obj");
    std::fs::write(&bad_obj, "v 0 0 0\nf 1 2 3\n").expect("write");
    assert!(read_vertices(&bad_obj).is_err(), "out-of-range face index");
    let bad_stl = tmp("bad.stl");
    std::fs::write(&bad_stl, vec![0u8; 90]).expect("write");
    assert!(read_vertices(&bad_stl).is_err(), "binary STL size mismatch");
    let bad_msh = tmp("bad.msh");
    std::fs::write(
        &bad_msh,
        [4i32, 0, 0, 1]
            .iter()
            .flat_map(|x| x.to_le_bytes())
            .collect::<Vec<u8>>(),
    )
    .expect("write");
    assert!(read_vertices(&bad_msh).is_err(), "MSH truncated");
    assert!(read_vertices(&tmp("missing.obj")).is_err(), "missing file");
    let other = tmp("x.ply");
    std::fs::write(&other, "ply").expect("write");
    assert!(read_vertices(&other).is_err(), "unsupported format");
}

#[test]
fn stl_binary_ascii_and_msh_agree() {
    let tri = [
        [0.0f32, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ];
    let faces = [[0usize, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]];
    // binary STL
    let mut b = vec![0u8; 80];
    b.extend_from_slice(&(faces.len() as u32).to_le_bytes());
    for f in &faces {
        b.extend_from_slice(&[0u8; 12]);
        for &i in f {
            for c in 0..3 {
                b.extend_from_slice(&tri[i][c].to_le_bytes());
            }
        }
        b.extend_from_slice(&[0u8; 2]);
    }
    let pb = tmp("t.stl");
    std::fs::write(&pb, &b).expect("write");
    // ASCII STL
    let mut a = String::from("solid t\n");
    for f in &faces {
        a.push_str(" facet normal 0 0 0\n  outer loop\n");
        for &i in f {
            a.push_str(&format!(
                "   vertex {} {} {}\n",
                tri[i][0], tri[i][1], tri[i][2]
            ));
        }
        a.push_str("  endloop\n endfacet\n");
    }
    a.push_str("endsolid t\n");
    let pa = tmp("ta.stl");
    std::fs::write(&pa, a).expect("write");
    // MSH
    let mut m: Vec<u8> = Vec::new();
    for x in [4i32, 0, 0, 4] {
        m.extend_from_slice(&x.to_le_bytes());
    }
    for v in &tri {
        for c in 0..3 {
            m.extend_from_slice(&v[c].to_le_bytes());
        }
    }
    for f in &faces {
        for &i in f {
            m.extend_from_slice(&(i as i32).to_le_bytes());
        }
    }
    let pm = tmp("t.msh");
    std::fs::write(&pm, &m).expect("write");
    let mut vb = read_vertices(&pb).expect("binary");
    let mut va = read_vertices(&pa).expect("ascii");
    let mut vm = read_vertices(&pm).expect("msh");
    for v in [&mut vb, &mut va, &mut vm] {
        v.sort_by(|x, y| x.partial_cmp(y).expect("finite"));
    }
    assert_eq!(vb.len(), 4, "STL vertices are deduplicated");
    assert_eq!(vb, va);
    assert_eq!(vb, vm);
}

// ------------------------------------------------------------------------------- hulls

fn lcg(s: &mut u64) -> f64 {
    *s = s
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    ((*s >> 11) as f64) / ((1u64 << 53) as f64) * 2.0 - 1.0
}

#[test]
fn hull_of_cube_with_interior_points() {
    let mut pts = Vec::new();
    for i in 0..8 {
        pts.push([
            if i & 1 != 0 { 1.0 } else { -1.0 },
            if i & 2 != 0 { 1.0 } else { -1.0 },
            if i & 4 != 0 { 1.0 } else { -1.0 },
        ]);
    }
    let mut s = 7u64;
    for _ in 0..200 {
        pts.push([0.9 * lcg(&mut s), 0.9 * lcg(&mut s), 0.9 * lcg(&mut s)]);
    }
    // points on faces must not create extra polygons
    pts.push([1.0, 0.3, -0.2]);
    let h = ConvexHull::new(&pts).expect("hull");
    assert_eq!(h.verts.len(), 8);
    assert_eq!(
        h.polys.len(),
        6,
        "coplanar triangles merge into quadrilaterals"
    );
    assert!(h.polys.iter().all(|p| p.len() == 4));
    assert!((h.volume - 8.0).abs() < 1e-12);
    assert!(norm(&h.centroid) < 1e-12);
}

#[test]
fn hull_contains_every_point_and_matches_brute_force_support() {
    let mut s = 11u64;
    for trial in 0..20 {
        let n = 10 + 37 * trial;
        let pts: Vec<V3> = (0..n)
            .map(|_| [lcg(&mut s), 0.3 * lcg(&mut s), 2.0 * lcg(&mut s)])
            .collect();
        let h = ConvexHull::new(&pts).expect("hull");
        for p in &pts {
            for (nn, d) in h.tri_normals.iter().zip(&h.tri_offsets) {
                assert!(dot(nn, p) - d <= 1e-9, "point outside the hull");
            }
        }
        for _ in 0..200 {
            let dir = [lcg(&mut s), lcg(&mut s), lcg(&mut s)];
            let brute = pts.iter().map(|p| dot(p, &dir)).fold(f64::MIN, f64::max);
            let hv = h.verts[h.support_index(&dir, 0)];
            assert!((dot(&hv, &dir) - brute).abs() <= 1e-9, "support mismatch");
        }
    }
}

#[test]
fn degenerate_meshes_fail_loudly() {
    let flat: Vec<V3> = (0..10).map(|i| [i as f64, (i * i) as f64, 0.0]).collect();
    assert!(ConvexHull::new(&flat).is_err(), "coplanar");
    let line: Vec<V3> = (0..10).map(|i| [i as f64, 2.0 * i as f64, 0.0]).collect();
    assert!(ConvexHull::new(&line).is_err(), "collinear");
    assert!(ConvexHull::new(&[[0.0; 3]; 5]).is_err(), "colocated");
}

// ----------------------------------------------------------------------------- mixing

#[test]
fn parameter_mixing_follows_the_reference() {
    let a = GeomParams {
        priority: 0,
        condim: 3,
        friction: [0.5, 0.01, 0.001],
        solref: [0.02, 1.0],
        solimp: [0.9, 0.95, 0.001, 0.5, 2.0],
    };
    let b = GeomParams {
        priority: 0,
        condim: 6,
        friction: [1.5, 0.0, 0.0],
        solref: [0.04, 0.5],
        solimp: [0.8, 0.9, 0.002, 0.4, 3.0],
    };
    let (c, f, sr, si) = mix(&a, &b, SolMix::Average, FricMix::Max);
    assert_eq!(c, 6, "condim: max on equal priority");
    assert_eq!(f, [1.5, 1.5, 0.01, 0.001, 0.001]);
    assert_eq!(sr, [0.03, 0.75], "solref: average");
    assert_eq!(
        si,
        [
            0.5 * (0.9 + 0.8),
            0.5 * (0.95 + 0.9),
            0.5 * (0.001 + 0.002),
            0.5 * (0.5 + 0.4),
            2.5
        ]
    );
    let hi = GeomParams { priority: 2, ..b };
    let (c, f, sr, _) = mix(&a, &hi, SolMix::Average, FricMix::Max);
    assert_eq!((c, sr), (6, [0.04, 0.5]), "higher priority wins");
    assert_eq!(f[2], MINMU, "friction is clamped to mjMINMU");
    // direct (negative) solref mixes by minimum
    assert_eq!(
        mix_solref(&[-100.0, -10.0], &[0.02, 1.0], SolMix::Average),
        [-100.0, -10.0]
    );
    // series rule on two equal standard solrefs is the identity
    let s = mix_solref(&[0.02, 1.0], &[0.02, 1.0], SolMix::Series);
    assert!((s[0] - 0.02).abs() < 1e-15 && (s[1] - 1.0).abs() < 1e-15);
    let si = mix_solimp(
        &[0.9, 0.95, 0.001, 0.5, 2.0],
        &[0.9, 0.95, 0.001, 0.5, 2.0],
        SolMix::Series,
    );
    assert!((si[0] - 0.9).abs() < 1e-15);
    let (_, f, _, _) = mix(&a, &b, SolMix::Average, FricMix::Geometric);
    assert!((f[0] - (0.75f64).sqrt()).abs() < 1e-15);
}

// -------------------------------------------------------------------------- filtering

const FILTER_XML: &str = r#"<mujoco>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 1"/>
    <body name="a" pos="0 0 1">
      <freejoint/>
      <geom name="ga" type="sphere" size="0.1"/>
      <body name="welded" pos="0 0 0.1">
        <geom name="gw" type="sphere" size="0.1"/>
      </body>
      <body name="child" pos="0 0 0.2">
        <joint type="hinge"/>
        <geom name="gc" type="sphere" size="0.1"/>
        <body name="grandchild" pos="0 0 0.2">
          <joint type="hinge"/>
          <geom name="gg" type="sphere" size="0.1"/>
          <geom name="gnone" type="sphere" size="0.1" contype="0" conaffinity="0"/>
        </body>
      </body>
    </body>
    <body name="b" pos="1 0 1">
      <freejoint/>
      <geom name="gb" type="box" size="0.1 0.1 0.1" contype="2" conaffinity="2"/>
    </body>
  </worldbody>
  <contact>
    <exclude body1="a" body2="grandchild"/>
    <pair geom1="gc" geom2="ga" margin="0.1"/>
  </contact>
</mujoco>"#;

#[test]
fn filtering_rules() {
    let m = forma_dyn::mjcf::load_str(FILTER_XML).expect("model");
    let c = Collider::new(&m, CollideOptions::default()).expect("collider");
    let id = |n: &str| m.geoms.iter().position(|g| g.name == n).expect("geom");
    let cand = c.candidate_pairs_all();
    let has = |a: &str, b: &str, explicit: bool| {
        let (x, y) = (id(a), id(b));
        cand.iter().any(|p| {
            ((p.geom1, p.geom2) == (x, y) || (p.geom1, p.geom2) == (y, x))
                && p.pair.is_some() == explicit
        })
    };
    assert!(has("floor", "ga", false), "world collides with a free body");
    assert!(!has("ga", "gw", false), "a welded child is the same body");
    assert!(!has("ga", "gc", false), "parent-child filtered");
    assert!(has("gc", "ga", true), "explicit pair bypasses filters");
    assert!(!has("ga", "gg", false), "excluded body pair");
    assert!(
        has("gw", "gg", false),
        "welded body vs grandchild: not parent-child after welding? (grandparent)"
    );
    assert!(!has("gnone", "floor", false), "contype/conaffinity zero");
    assert!(!has("gb", "ga", false), "bitmask 2 vs 1");
    // filterparent off (the model's own flag; options cannot override it): parent-child
    // pairs appear, world exception unchanged
    let mut m2 = m.clone();
    m2.opt.disable.filterparent = true;
    let c2 = Collider::new(
        &m2,
        CollideOptions {
            filterparent: true,
            ..CollideOptions::default()
        },
    )
    .expect("collider");
    let cand2 = c2.candidate_pairs_all();
    let (x, y) = (id("gc"), id("gg"));
    assert!(cand2
        .iter()
        .any(|p| (p.geom1, p.geom2) == (x, y) || (p.geom1, p.geom2) == (y, x)));
    // contact (or constraint) disabled in the model: no candidates, no contacts
    for which in 0..2 {
        let mut m3 = m.clone();
        if which == 0 {
            m3.opt.disable.contact = true;
        } else {
            m3.opt.disable.constraint = true;
        }
        let mut c3 = Collider::new(&m3, CollideOptions::default()).expect("collider");
        let d3 = forma_dyn::Data::new(&m3);
        let mut out = Vec::new();
        c3.update(&d3);
        c3.collide(&mut out).expect("collide");
        assert!(out.is_empty() && c3.candidate_pairs().expect("pairs").is_empty());
    }
}

// ---------------------------------------------------------------------- degenerate cases

#[test]
fn parallel_faces_give_the_full_face_manifold() {
    let b = Shape::Box {
        half: [0.5, 0.5, 0.5],
    };
    let small = Shape::Box {
        half: [0.2, 0.3, 0.1],
    };
    // small box resting on the big one, faces exactly parallel, 1 mm penetration
    let c = pair(
        &b,
        [0.0; 3],
        IDENTITY,
        &small,
        [0.1, -0.05, 0.599],
        IDENTITY,
        0.0,
    );
    assert_eq!(c.len(), 4);
    for k in &c {
        assert!((k.dist + 0.001).abs() < 1e-15, "{}", k.dist);
        assert_eq!(k.normal, [0.0, 0.0, 1.0]);
    }
    // the same through the convex path (mesh of the box) gives the same polygon
    let mut v = Vec::new();
    for i in 0..8 {
        v.push([
            if i & 1 != 0 { 0.2 } else { -0.2 },
            if i & 2 != 0 { 0.3 } else { -0.3 },
            if i & 4 != 0 { 0.1 } else { -0.1 },
        ]);
    }
    let mesh = Shape::Convex(Arc::new(ConvexHull::new(&v).expect("hull")));
    let cm = pair(
        &b,
        [0.0; 3],
        IDENTITY,
        &mesh,
        [0.1, -0.05, 0.599],
        IDENTITY,
        0.0,
    );
    assert_eq!(cm.len(), 4);
    for k in &cm {
        assert!((k.dist + 0.001).abs() < 1e-12);
    }
}

#[test]
fn edge_edge_boxes() {
    let b = Shape::Box {
        half: [0.5, 0.5, 0.5],
    };
    // two unit cubes, one rotated 45° about x and z, edges crossing with 1 cm penetration
    let r = quat2mat(&{
        let q1 = [
            (std::f64::consts::FRAC_PI_8).cos(),
            (std::f64::consts::FRAC_PI_8).sin(),
            0.0,
            0.0,
        ];
        let q2 = [
            (std::f64::consts::FRAC_PI_8).cos(),
            0.0,
            0.0,
            (std::f64::consts::FRAC_PI_8).sin(),
        ];
        forma_collide::math::mul_quat(&q2, &q1)
    });
    // the edge of the rotated cube reaches down by sqrt(2)/2 along its tilted axis
    let reach = (0..8)
        .map(|i| {
            let l = [
                if i & 1 != 0 { 0.5 } else { -0.5 },
                if i & 2 != 0 { 0.5 } else { -0.5 },
                if i & 4 != 0 { 0.5 } else { -0.5 },
            ];
            mul_mv(&r, &l)[2]
        })
        .fold(f64::MAX, f64::min);
    let z = 0.5 - reach - 0.01;
    let c = pair(&b, [0.0; 3], IDENTITY, &b, [0.0, 0.0, z], r, 0.0);
    assert!(!c.is_empty());
    let deepest = c.iter().map(|k| k.dist).fold(f64::MAX, f64::min);
    assert!((deepest + 0.01).abs() < 1e-9, "{deepest}");
    let q = query(
        &Placed {
            shape: &b,
            pos: [0.0; 3],
            mat: IDENTITY,
        },
        &Placed {
            shape: &b,
            pos: [0.0, 0.0, z],
            mat: r,
        },
        &ConvexOptions::default(),
    );
    assert!((q.dist + 0.01).abs() < 1e-12, "{}", q.dist);
}

#[test]
fn exactly_touching() {
    let s = Shape::Sphere { radius: 0.5 };
    let c = pair(&s, [0.0; 3], IDENTITY, &s, [1.0, 0.0, 0.0], IDENTITY, 0.0);
    assert_eq!(
        c.len(),
        1,
        "touching spheres report a zero-distance contact, as the reference"
    );
    assert_eq!(c[0].dist, 0.0);
    let b = Shape::Box { half: [0.5; 3] };
    let c = pair(
        &Shape::Plane,
        [0.0; 3],
        IDENTITY,
        &b,
        [0.0, 0.0, 0.5],
        IDENTITY,
        0.0,
    );
    assert_eq!(c.len(), 4);
    assert!(c.iter().all(|k| k.dist == 0.0));
    let q = query(
        &Placed {
            shape: &b,
            pos: [0.0; 3],
            mat: IDENTITY,
        },
        &Placed {
            shape: &b,
            pos: [1.0, 0.0, 0.0],
            mat: IDENTITY,
        },
        &ConvexOptions::default(),
    );
    assert!(q.dist.abs() <= 1e-15, "{}", q.dist);
}

#[test]
fn deeply_penetrating_and_concentric() {
    let s = Shape::Sphere { radius: 0.5 };
    let c = pair(
        &s,
        [0.0; 3],
        IDENTITY,
        &s,
        [0.0; 3],
        rot([1.0, 0.0, 0.0], 0.3),
        0.0,
    );
    assert_eq!(c.len(), 1);
    assert_eq!(c[0].dist, -1.0);
    assert!(
        (norm(&c[0].normal) - 1.0).abs() < 1e-15,
        "a unit normal even for coincident centres"
    );
    // sphere centre inside a box: depth = nearest face + radius
    let b = Shape::Box {
        half: [1.0, 2.0, 3.0],
    };
    let c = pair(
        &Shape::Sphere { radius: 0.1 },
        [0.2, 0.0, 0.0],
        IDENTITY,
        &b,
        [0.0; 3],
        IDENTITY,
        0.0,
    );
    assert!((c[0].dist + 0.9).abs() < 1e-15);
    // box deep inside a box (convex path)
    let q = query(
        &Placed {
            shape: &Shape::Box { half: [0.1; 3] },
            pos: [0.3, 0.0, 0.0],
            mat: rot([1.0, 1.0, 0.0], 0.4),
        },
        &Placed {
            shape: &b,
            pos: [0.0; 3],
            mat: IDENTITY,
        },
        &ConvexOptions::default(),
    );
    let reach = (0..3)
        .map(|k| 0.1 * col(&rot([1.0, 1.0, 0.0], 0.4), k)[0].abs())
        .sum::<f64>();
    assert!(
        (q.dist + (1.0 - 0.3) + reach).abs() < 1e-12,
        "{} vs {}",
        q.dist,
        -(0.7 + reach)
    );
}

#[test]
fn size_ratios_from_1e3_to_1e_minus_3() {
    for &s in &[1e-3, 1e-2, 1.0, 1e2, 1e3] {
        // small sphere against a big box and big ellipsoid, and the converse
        let r = 0.1 * s;
        let b = Shape::Box {
            half: [1.0, 1.5, 2.0],
        };
        let c = pair(
            &Shape::Sphere { radius: r },
            [1.0 + 0.5 * r, 0.2, 0.3],
            IDENTITY,
            &b,
            [0.0; 3],
            IDENTITY,
            0.0,
        );
        assert!((c[0].dist + 0.5 * r).abs() <= 1e-15 * (1.0 + s), "s={s}");
        let e = Shape::Ellipsoid {
            radii: [1.0 * s, 0.6 * s, 0.4 * s],
        };
        let p = [0.3 * s, 0.7 * s, -0.2 * s];
        let rr = 0.05;
        let q = query(
            &Placed {
                shape: &Shape::Sphere { radius: rr },
                pos: p,
                mat: IDENTITY,
            },
            &Placed {
                shape: &e,
                pos: [0.0; 3],
                mat: IDENTITY,
            },
            &ConvexOptions::default(),
        );
        let exact = point_distance(&e, &p) - rr;
        assert!(
            (q.dist - exact).abs() <= 1e-11 * (1.0 + s),
            "s={s}: {} vs {exact}",
            q.dist
        );
    }
}

#[test]
fn near_parallel_capsules() {
    let c = Shape::Capsule {
        radius: 0.1,
        half_length: 0.5,
    };
    // within 0.006° of parallel: two contacts (both ends of the overlap)
    let m2 = rot([0.0, 1.0, 0.0], 1e-5);
    let k = pair(&c, [0.0; 3], IDENTITY, &c, [0.19, 0.0, 0.3], m2, 0.0);
    assert_eq!(k.len(), 2);
    // well beyond: one contact
    let m3 = rot([0.0, 1.0, 0.0], 0.01);
    let k = pair(&c, [0.0; 3], IDENTITY, &c, [0.19, 0.0, 0.3], m3, 0.0);
    assert_eq!(k.len(), 1);
    // exactly parallel, distance exact
    let k = pair(&c, [0.0; 3], IDENTITY, &c, [0.19, 0.0, 0.3], IDENTITY, 0.0);
    assert_eq!(k.len(), 2);
    assert!(k.iter().all(|x| (x.dist + 0.01).abs() < 1e-15));
}

// ----------------------------------------------------------- determinism and allocation

const SCENE_XML: &str = r#"<mujoco>
  <worldbody>
    <geom type="plane" size="0 0 1"/>
    <geom type="box" size="0.3 0.3 0.1" pos="0.5 0 0.1"/>
    <body pos="0 0 0.25"><freejoint/><geom type="box" size="0.1 0.2 0.15"/></body>
    <body pos="0.4 0 0.25"><freejoint/><geom type="capsule" size="0.05 0.2"/><geom type="sphere" size="0.08" pos="0 0 0.2"/></body>
    <body pos="-0.3 0 0.08"><freejoint/><geom type="cylinder" size="0.1 0.1"/></body>
    <body pos="0 0.4 0.1"><freejoint/><geom type="ellipsoid" size="0.1 0.15 0.1"/></body>
  </worldbody>
</mujoco>"#;

fn scene() -> (forma_dyn::Model, forma_dyn::Data) {
    let m = forma_dyn::mjcf::load_str(SCENE_XML).expect("model");
    let mut d = forma_dyn::Data::new(&m);
    forma_dyn::smooth::kinematics(&m, &mut d);
    (m, d)
}

fn bytes(c: &[forma_collide::Contact]) -> Vec<u8> {
    let mut b = Vec::new();
    for k in c {
        for x in k.pos.iter().chain(k.frame.iter()).chain([k.dist].iter()) {
            b.extend_from_slice(&x.to_bits().to_le_bytes());
        }
        b.extend_from_slice(&(k.geom[0] as u64).to_le_bytes());
        b.extend_from_slice(&(k.geom[1] as u64).to_le_bytes());
    }
    b
}

#[test]
fn deterministic_bytes() {
    let (m, d) = scene();
    let mut a = Collider::new(&m, CollideOptions::default()).expect("collider");
    let mut b = Collider::new(&m, CollideOptions::default()).expect("collider");
    let (mut ca, mut cb) = (Vec::new(), Vec::new());
    a.contacts(&m, &d, &mut ca).expect("a");
    a.contacts(&m, &d, &mut ca).expect("a again");
    b.contacts(&m, &d, &mut cb).expect("b");
    assert!(!ca.is_empty());
    assert_eq!(bytes(&ca), bytes(&cb));
}

mod alloc_count {
    use std::alloc::{GlobalAlloc, Layout, System};
    use std::cell::Cell;
    thread_local! {
        // per thread: tests run concurrently, each counts only its own allocations
        static ALLOCS: Cell<usize> = const { Cell::new(0) };
    }
    pub fn count() -> usize {
        ALLOCS.with(Cell::get)
    }
    fn bump() {
        // `try_with`: the slot may be gone while a thread is torn down
        let _ = ALLOCS.try_with(|c| c.set(c.get() + 1));
    }
    pub struct Counting;
    // SAFETY: forwards every call to the system allocator unchanged; only counts calls.
    unsafe impl GlobalAlloc for Counting {
        unsafe fn alloc(&self, l: Layout) -> *mut u8 {
            bump();
            // SAFETY: same contract as the caller's.
            unsafe { System.alloc(l) }
        }
        unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
            // SAFETY: `p` was allocated by `System.alloc` with layout `l`.
            unsafe { System.dealloc(p, l) }
        }
        unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
            bump();
            // SAFETY: same contract as the caller's.
            unsafe { System.realloc(p, l, n) }
        }
    }
}
#[global_allocator]
static GLOBAL: alloc_count::Counting = alloc_count::Counting;

#[test]
fn no_allocation_per_pass_after_warm_up() {
    // the counter sees this thread's allocations
    let before = alloc_count::count();
    let v: Vec<u64> = std::hint::black_box(Vec::with_capacity(16));
    assert!(alloc_count::count() > before && v.capacity() >= 16);
    let (n, ncon) = count_pass_allocations(CollideOptions::default());
    assert!(ncon > 0);
    assert_eq!(n, 0, "{n} allocations in 72 passes over 24 moving poses");
}

/// Poses of the test scene with the free bodies moved: spread along x, then y, then z (the
/// sweep axis switches), with rotations; returned as `Data` after kinematics.
fn moving_states(m: &forma_dyn::Model, d0: &forma_dyn::Data, n: usize) -> Vec<forma_dyn::Data> {
    (0..n)
        .map(|k| {
            let mut d = d0.clone();
            let mut q = 0;
            let ax = k % 3;
            for b in 0..4 {
                // free joint: position then quaternion
                d.qpos[q + ax] += 0.6 * b as f64 * ((k / 3) % 2) as f64 + 0.01 * k as f64;
                let a = 0.3 * k as f64 + b as f64;
                d.qpos[q + 3] = (0.5 * a).cos();
                d.qpos[q + 4] = (0.5 * a).sin();
                d.qpos[q + 5] = 0.0;
                d.qpos[q + 6] = 0.0;
                q += 7;
            }
            forma_dyn::smooth::kinematics(m, &mut d);
            d
        })
        .collect()
}

fn count_pass_allocations(opts: CollideOptions) -> (usize, usize) {
    let (m, d0) = scene();
    let states = moving_states(&m, &d0, 24);
    let mut c = Collider::new(&m, opts).expect("collider");
    let mut out = Vec::new();
    for d in &states {
        c.contacts(&m, d, &mut out).expect("warm up");
    }
    // every pass counted (the counter is per thread)
    let before = alloc_count::count();
    let mut ncon = 0;
    for _ in 0..3 {
        for d in &states {
            c.contacts(&m, d, &mut out).expect("pass");
            ncon += out.len();
        }
    }
    (alloc_count::count() - before, ncon)
}

// ------------------------------------------------------------------------------ queries

#[test]
fn ray_casts() {
    let b = Shape::Box {
        half: [1.0, 2.0, 3.0],
    };
    let (t, n) = ray_shape(
        &b,
        &[0.0; 3],
        &IDENTITY,
        &[5.0, 0.5, 0.5],
        &[-1.0, 0.0, 0.0],
        100.0,
    )
    .expect("hit");
    assert!((t - 4.0).abs() < 1e-15 && n == [1.0, 0.0, 0.0]);
    let s = Shape::Sphere { radius: 1.0 };
    let (t, _) = ray_shape(
        &s,
        &[0.0, 0.0, 0.0],
        &IDENTITY,
        &[0.0, 0.0, 5.0],
        &[0.0, 0.0, -1.0],
        100.0,
    )
    .expect("hit");
    assert!((t - 4.0).abs() < 1e-15);
    assert!(ray_shape(
        &s,
        &[0.0; 3],
        &IDENTITY,
        &[0.0, 2.0, 5.0],
        &[0.0, 0.0, -1.0],
        100.0
    )
    .is_none());
    let c = Shape::Cylinder {
        radius: 0.5,
        half_length: 1.0,
    };
    let (t, n) = ray_shape(
        &c,
        &[0.0; 3],
        &IDENTITY,
        &[0.0, 0.0, 3.0],
        &[0.0, 0.0, -1.0],
        100.0,
    )
    .expect("cap");
    assert!((t - 2.0).abs() < 1e-15 && n == [0.0, 0.0, 1.0]);
    let (t, _) = ray_shape(
        &c,
        &[0.0; 3],
        &IDENTITY,
        &[3.0, 0.0, 0.0],
        &[-1.0, 0.0, 0.0],
        100.0,
    )
    .expect("side");
    assert!((t - 2.5).abs() < 1e-15);
    let cap = Shape::Capsule {
        radius: 0.5,
        half_length: 1.0,
    };
    let (t, _) = ray_shape(
        &cap,
        &[0.0; 3],
        &IDENTITY,
        &[0.0, 0.0, 3.0],
        &[0.0, 0.0, -1.0],
        100.0,
    )
    .expect("end");
    assert!((t - 1.5).abs() < 1e-15);
    let e = Shape::Ellipsoid {
        radii: [1.0, 2.0, 3.0],
    };
    let (t, _) = ray_shape(
        &e,
        &[0.0; 3],
        &IDENTITY,
        &[0.0, 5.0, 0.0],
        &[0.0, -1.0, 0.0],
        100.0,
    )
    .expect("ellipsoid");
    assert!((t - 3.0).abs() < 1e-15);
}

#[test]
fn clearance_between_bodies() {
    let (m, d) = scene();
    let mut c = Collider::new(&m, CollideOptions::default()).expect("collider");
    c.update(&d);
    // box body (1) and cylinder body (3): separated along x
    let q = c.body_distance(1, 3).expect("distance");
    assert!(q.dist > 0.0);
    let expect = 0.3 - 0.1 - 0.1; // box half-width 0.1 at x=0, cylinder radius 0.1 at x=-0.3
    assert!((q.dist - expect).abs() < 1e-12, "{}", q.dist);
}

#[test]
fn bullet_through_plate() {
    // a 5 mm ball at 1000 m/s towards a 1 cm plate 0.6 m away; one 1 ms step moves it 1 m
    let ball = Shape::Sphere { radius: 0.005 };
    let plate = Shape::Box {
        half: [0.5, 0.5, 0.005],
    };
    let p0 = [0.0, 0.0, 0.6];
    let v = Motion {
        lin: [0.0, 0.0, -1000.0],
        ang: [0.0; 3],
    };
    let dt = 1e-3;
    // discrete checks at both ends of the step miss the plate entirely
    let at = |t: f64| {
        query(
            &Placed {
                shape: &ball,
                pos: [0.0, 0.0, 0.6 - 1000.0 * t],
                mat: IDENTITY,
            },
            &Placed {
                shape: &plate,
                pos: [0.0; 3],
                mat: IDENTITY,
            },
            &ConvexOptions::default(),
        )
        .dist
    };
    assert!(
        at(0.0) > 0.0 && at(dt) > 0.0,
        "tunnels with discrete checks"
    );
    let t = time_of_impact(
        &ball,
        &p0,
        &IDENTITY,
        &v,
        &plate,
        &[0.0; 3],
        &IDENTITY,
        &Motion::default(),
        dt,
        0.0,
        1e-12,
    )
    .expect("impact found");
    let exact = (0.6 - 0.005 - 0.005) / 1000.0;
    assert!((t - exact).abs() < 1e-14, "{t} vs {exact}");
    // a spinning long bar sweeping through a thin post is caught as well
    let bar = Shape::Box {
        half: [1.0, 0.01, 0.01],
    };
    let post = Shape::Box {
        half: [0.01, 0.01, 1.0],
    };
    let spin = Motion {
        lin: [0.0; 3],
        ang: [0.0, 0.0, 3000.0],
    };
    let t = time_of_impact(
        &bar,
        &[0.0; 3],
        &IDENTITY,
        &spin,
        &post,
        &[0.0, 0.5, 0.0],
        &IDENTITY,
        &Motion::default(),
        dt,
        0.0,
        1e-9,
    );
    assert!(t.is_some(), "rotational sweep");
    // a miss returns None
    assert!(time_of_impact(
        &ball,
        &[2.0, 0.0, 0.6],
        &IDENTITY,
        &v,
        &plate,
        &[0.0; 3],
        &IDENTITY,
        &Motion::default(),
        dt,
        0.0,
        1e-12
    )
    .is_none());
    let _ = sub;
}

// ------------------------------------------------------------------------ patch manifolds

fn patch_pair(s1: &Shape, p1: V3, m1: M3, s2: &Shape, p2: V3, m2: M3) -> Vec<PreContact> {
    let mut con = vec![PreContact::default(); forma_collide::collider::MAX_CONTACT_PAIR];
    let opts = CollideOptions {
        manifold: forma_collide::patch::ManifoldMode::Patch,
        ..CollideOptions::default()
    };
    let n = narrow_shapes(&mut con, 0.0, s1, &p1, &m1, s2, &p2, &m2, &opts).expect("narrow");
    con.truncate(n);
    con
}

#[test]
fn patch_of_sphere_on_plane_is_the_contact_circle() {
    let (r, d) = (0.5, 1e-3);
    let con = patch_pair(
        &Shape::Plane,
        [0.0; 3],
        IDENTITY,
        &Shape::Sphere { radius: r },
        [0.3, -0.2, r - d],
        IDENTITY,
    );
    assert_eq!(con.len(), 1 + forma_collide::patch::PATCH_POINTS);
    let a = (2.0 * r * d - d * d).sqrt();
    for c in &con[1..] {
        let rho = ((c.pos[0] - 0.3).powi(2) + (c.pos[1] + 0.2).powi(2)).sqrt();
        assert!((rho - a).abs() < 1e-6 * a, "rim radius {rho} vs {a}");
        assert!(c.dist < 0.0 && c.dist > -d);
        assert_eq!(c.normal, [0.0, 0.0, 1.0]);
    }
}

#[test]
fn patch_of_resting_box_spans_its_footprint() {
    let h = [0.2, 0.1, 0.05];
    let con = patch_pair(
        &Shape::Plane,
        [0.0; 3],
        IDENTITY,
        &Shape::Box { half: h },
        [0.0, 0.0, h[2] - 1e-4],
        rot([0.0, 0.0, 1.0], 0.3),
    );
    // every point lies in the footprint; the extreme points reach its corners' support
    let m = rot([0.0, 0.0, 1.0], 0.3);
    let mut ext = [0.0f64; 2];
    for c in &con {
        let l = forma_collide::math::mul_mtv(&m, &c.pos);
        assert!(l[0].abs() <= h[0] * (1.0 + 1e-9) && l[1].abs() <= h[1] * (1.0 + 1e-9));
        ext[0] = ext[0].max(l[0].abs());
        ext[1] = ext[1].max(l[1].abs());
    }
    assert!(
        ext[0] > h[0] * (1.0 - 1e-6) && ext[1] > h[1] * (1.0 - 1e-6),
        "{ext:?}"
    );
}

#[test]
fn patch_mode_does_not_allocate_per_pass() {
    let (n, ncon) = count_pass_allocations(CollideOptions {
        manifold: forma_collide::patch::ManifoldMode::Patch,
        ..CollideOptions::default()
    });
    assert!(ncon > 0);
    assert_eq!(
        n, 0,
        "{n} allocations in 72 patch-mode passes over 24 moving poses"
    );
}

// ------------------------------------------------------------------------------- batches

#[test]
fn batch_is_identical_for_any_thread_count() {
    let (m, mut d) = scene();
    let mut c = Collider::new(&m, CollideOptions::default()).expect("collider");
    let ng = c.geoms.len();
    // 37 environments: the scene shifted and tilted a little per environment
    let mut xpos = Vec::new();
    let mut xmat = Vec::new();
    let mut single = Vec::new();
    let mut o = Vec::new();
    for e in 0..37 {
        let q0 = d.qpos.clone();
        for (k, q) in d.qpos.iter_mut().enumerate() {
            *q += 1e-3 * ((e * 7 + k) % 5) as f64;
        }
        forma_dyn::smooth::kinematics(&m, &mut d);
        c.update(&d);
        c.collide(&mut o).expect("single");
        single.push(bytes(&o));
        xpos.extend_from_slice(&c.geom_xpos);
        xmat.extend_from_slice(&c.geom_xmat);
        d.qpos = q0;
    }
    assert_eq!(xpos.len(), 37 * ng);
    for threads in [1, 2, 3, 8] {
        let mut b = forma_collide::batch::Batch::new(&c, threads);
        let mut out = vec![Vec::new(); 37];
        b.collide(&xpos, &xmat, &mut out).expect("batch");
        for (a, s) in out.iter().zip(&single) {
            assert_eq!(bytes(a), *s, "{threads} threads");
        }
    }
    let mut b = forma_collide::batch::Batch::new(&c, 2);
    assert!(b
        .collide(&xpos[1..], &xmat, &mut vec![Vec::new(); 37])
        .is_err());
}

// ---------------------------------------------- height fields, SDFs, triangle meshes

#[test]
fn flat_height_field_matches_the_plane() {
    let hf = forma_collide::hfield::GridHeightField::new([1.0, 1.0, 0.2, 0.1], 5, 5, vec![0.5; 25])
        .expect("field");
    let h = Shape::HeightField(Arc::new(hf));
    let ball = Shape::Sphere { radius: 0.1 };
    let mut con = vec![PreContact::default(); 8];
    let opts = CollideOptions::default();
    // 1 cm deep at (0.13, -0.27): surface at z = 0.1
    let n = narrow_shapes(
        &mut con,
        0.0,
        &h,
        &[0.0; 3],
        &IDENTITY,
        &ball,
        &[0.13, -0.27, 0.19],
        &IDENTITY,
        &opts,
    )
    .expect("hfield");
    assert!(n >= 1);
    let d = con[..n]
        .iter()
        .map(|c| c.dist)
        .fold(f64::INFINITY, f64::min);
    assert!((d + 0.01).abs() < 1e-12, "{d}");
    // separated by 2 cm with a 5 cm margin
    let n = narrow_shapes(
        &mut con,
        0.05,
        &h,
        &[0.0; 3],
        &IDENTITY,
        &ball,
        &[0.0, 0.0, 0.22],
        &IDENTITY,
        &opts,
    )
    .expect("hfield");
    let d = con[..n]
        .iter()
        .map(|c| c.dist)
        .fold(f64::INFINITY, f64::min);
    assert!((d - 0.02).abs() < 1e-12, "{d}");
    // outside the field's rectangle: nothing
    let n = narrow_shapes(
        &mut con,
        0.05,
        &h,
        &[0.0; 3],
        &IDENTITY,
        &ball,
        &[3.0, 0.0, 0.15],
        &IDENTITY,
        &opts,
    )
    .expect("hfield");
    assert_eq!(n, 0);
    assert!(
        forma_collide::hfield::GridHeightField::new([1.0, 1.0, 0.2, 0.1], 5, 5, vec![1.5; 25])
            .is_err()
    );
}

#[test]
fn sdf_sphere_against_box_is_the_box_distance() {
    let f = Shape::Sdf(Arc::new(forma_collide::sdf::SdfSphere { radius: 0.3 }));
    let b = Shape::Box {
        half: [0.1, 0.2, 0.05],
    };
    let m = rot([1.0, 2.0, 3.0], 0.7);
    let c = [0.25, 0.4, -0.2];
    let mut con = vec![PreContact::default(); 8];
    let n = narrow_shapes(
        &mut con,
        1.0,
        &b,
        &c,
        &m,
        &f,
        &[0.0; 3],
        &IDENTITY,
        &CollideOptions::default(),
    )
    .expect("sdf");
    assert!(n >= 1);
    let local = forma_collide::math::mul_mtv(&m, &sub(&[0.0; 3], &c));
    let exact = point_distance(&b, &local) - 0.3;
    assert!(
        (con[0].dist - exact).abs() < 1e-12,
        "{} vs {exact}",
        con[0].dist
    );
    // normal from the box towards the field: towards the origin
    assert!(dot(&con[0].normal, &c) < 0.0);
}

#[test]
fn triangle_mesh_point_and_shape_distance() {
    // a unit cube as 12 triangles (outward)
    let v: Vec<V3> = (0..8)
        .map(|i| [(i & 1) as f64, ((i >> 1) & 1) as f64, ((i >> 2) & 1) as f64])
        .collect();
    let t = vec![
        [0, 2, 3],
        [0, 3, 1],
        [4, 5, 7],
        [4, 7, 6],
        [0, 1, 5],
        [0, 5, 4],
        [2, 6, 7],
        [2, 7, 3],
        [0, 4, 6],
        [0, 6, 2],
        [1, 3, 7],
        [1, 7, 5],
    ];
    let m = forma_collide::trimesh::TriMesh::new(v, t).expect("mesh");
    let r = m.closest_point(&[2.0, 0.5, 0.5]);
    assert!((r.dist - 1.0).abs() < 1e-15);
    assert!((m.signed_distance(&[0.5, 0.5, 0.25]) + 0.25).abs() < 1e-15);
    assert!((m.winding_number(&[0.5, 0.5, 0.5]) - 1.0).abs() < 1e-12);
    let (d, n) = m
        .shape_distance(
            &[0.0; 3],
            &IDENTITY,
            &Shape::Sphere { radius: 0.2 },
            &[0.5, 0.5, 1.5],
            &IDENTITY,
            &ConvexOptions::default(),
        )
        .expect("distance");
    assert!((d.dist - 0.3).abs() < 1e-12, "{}", d.dist);
    assert!((n[2] + 1.0).abs() < 1e-12);
    let mut out = [PreContact::default(); 8];
    let k = m.shape_contacts(
        &[0.0; 3],
        &IDENTITY,
        &Shape::Sphere { radius: 0.2 },
        &[0.5, 0.5, 1.15],
        &IDENTITY,
        0.0,
        &ConvexOptions::default(),
        &mut out,
    );
    assert!(k >= 1 && out[..k].iter().all(|c| c.dist < 0.0));
    assert!(forma_collide::trimesh::TriMesh::new(vec![[0.0; 3]], vec![[0, 1, 2]]).is_err());
}

// --------------------------------------------- deep penetration in non-generic poses

/// Concentric and aligned poses (where GJK's simplex passes through the origin and a naive
/// hand-off to EPA fails): the query's certificate must contain the closed form, and the
/// collision pass must report the contact at that depth.
#[test]
fn deep_penetration_in_symmetric_poses() {
    let cases: Vec<(Shape, V3, Shape, V3, f64)> = vec![
        // sphere centred in a box: depth = smallest half-size + r
        (
            Shape::Sphere { radius: 0.1 },
            [0.0; 3],
            Shape::Box {
                half: [0.5, 0.3, 0.4],
            },
            [0.0; 3],
            -(0.3 + 0.1),
        ),
        // aligned concentric boxes: min over axes of the summed half-sizes
        (
            Shape::Box {
                half: [0.2, 0.1, 0.3],
            },
            [0.0; 3],
            Shape::Box {
                half: [0.5, 0.6, 0.05],
            },
            [0.0; 3],
            -(0.3 + 0.05),
        ),
        // sphere centred in a cylinder
        (
            Shape::Sphere { radius: 0.05 },
            [0.0; 3],
            Shape::Cylinder {
                radius: 0.4,
                half_length: 0.2,
            },
            [0.0; 3],
            -(0.2 + 0.05),
        ),
        // coaxial capsule in a cylinder: radial escape R + r
        (
            Shape::Capsule {
                radius: 0.05,
                half_length: 0.3,
            },
            [0.0; 3],
            Shape::Cylinder {
                radius: 0.2,
                half_length: 1.0,
            },
            [0.0; 3],
            -(0.2 + 0.05),
        ),
        // sphere concentric with an ellipsoid: smallest radius + r
        (
            Shape::Sphere { radius: 0.1 },
            [0.0; 3],
            Shape::Ellipsoid {
                radii: [0.7, 0.5, 0.3],
            },
            [0.0; 3],
            -(0.3 + 0.1),
        ),
        // far from the origin, same geometry
        (
            Shape::Sphere { radius: 0.1 },
            [1e4, -2e4, 3e3],
            Shape::Box {
                half: [0.5, 0.3, 0.4],
            },
            [1e4, -2e4, 3e3],
            -(0.3 + 0.1),
        ),
    ];
    for (k, (s1, p1, s2, p2, exact)) in cases.iter().enumerate() {
        let (a, b) = if s1.type_rank() <= s2.type_rank() {
            ((s1, p1), (s2, p2))
        } else {
            ((s2, p2), (s1, p1))
        };
        let r = query(
            &Placed {
                shape: a.0,
                pos: *a.1,
                mat: IDENTITY,
            },
            &Placed {
                shape: b.0,
                pos: *b.1,
                mat: IDENTITY,
            },
            &ConvexOptions::default(),
        );
        assert!(
            (r.dist - exact).abs() <= r.err + 1e-12,
            "case {k}: query {} ± {} vs {exact}",
            r.dist,
            r.err
        );
        assert!(r.err < 1e-9, "case {k}: certificate {}", r.err);
        let con = pair(a.0, *a.1, IDENTITY, b.0, *b.1, IDENTITY, 0.0);
        let d = con.iter().map(|c| c.dist).fold(f64::INFINITY, f64::min);
        assert!(
            (d - exact).abs() < 1e-9,
            "case {k}: collision pass {d} vs {exact}"
        );
    }
}

// ------------------------------------------------------------------------------ broadphase

#[test]
fn grid_and_sweep_find_the_same_pairs() {
    use forma_collide::broadphase::Sap;
    let mut s = 0x1357_9bdf_2468_ace1u64;
    for scene in 0..20 {
        let n = 200 + 150 * scene;
        let (mut lo, mut hi) = (Vec::new(), Vec::new());
        for k in 0..n {
            let c = [
                10.0 * (lcg(&mut s) - 0.5),
                10.0 * (lcg(&mut s) - 0.5),
                3.0 * lcg(&mut s),
            ];
            // mixed sizes, a few huge and a few empty or unbounded boxes
            let e = if k % 97 == 0 {
                4.0
            } else {
                0.05 + 0.2 * (1.0 + lcg(&mut s))
            };
            if k % 131 == 0 {
                lo.push([f64::INFINITY; 3]);
                hi.push([f64::NEG_INFINITY; 3]);
            } else if k % 173 == 0 {
                lo.push([f64::NEG_INFINITY, c[1] - e, c[2] - e]);
                hi.push([f64::INFINITY, c[1] + e, c[2] + e]);
            } else {
                lo.push([c[0] - e, c[1] - e, c[2] - e]);
                hi.push([c[0] + e, c[1] + 0.5 * e, c[2] + 2.0 * e]);
            }
        }
        let mut sweep = Sap::default();
        sweep.grid_min = usize::MAX;
        let mut grid = Sap::default();
        grid.grid_min = 2;
        let (mut a, mut b) = (Vec::new(), Vec::new());
        sweep.pairs(&lo, &hi, &mut a);
        grid.pairs(&lo, &hi, &mut b);
        assert!(!a.is_empty());
        assert_eq!(
            a,
            b,
            "scene {scene}: {} sweep pairs, {} grid pairs",
            a.len(),
            b.len()
        );
    }
}

// ---- closed-form patch manifolds (the default manifold mode) ----

fn auto_pair(s1: &Shape, p1: V3, m1: M3, s2: &Shape, p2: V3, m2: M3) -> Vec<PreContact> {
    let mut con = vec![PreContact::default(); forma_collide::collider::MAX_CONTACT_PAIR];
    let n = narrow_shapes(
        &mut con,
        0.0,
        s1,
        &p1,
        &m1,
        s2,
        &p2,
        &m2,
        &CollideOptions::default(),
    )
    .expect("narrow");
    con.truncate(n);
    con
}

/// Footprint corners of a box with half sizes `h` yawed by `yaw` about +z, centred at `c`.
fn footprint(h: [f64; 2], yaw: f64, c: [f64; 2]) -> Vec<[f64; 2]> {
    let (cs, sn) = (yaw.cos(), yaw.sin());
    [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]]
        .iter()
        .map(|s| {
            let (x, y) = (s[0] * h[0], s[1] * h[1]);
            [c[0] + cs * x - sn * y, c[1] + sn * x + cs * y]
        })
        .collect()
}

fn near_any(q: [f64; 2], set: &[[f64; 2]], tol: f64) -> bool {
    set.iter()
        .any(|p| (p[0] - q[0]).abs() <= tol && (p[1] - q[1]).abs() <= tol)
}

#[test]
fn auto_box_on_plane_spans_the_footprint() {
    // a level box 1 mm into the plane: its four bottom corners (1 mm deep) and the crossings
    // of its four vertical edges with the plane (on it)
    let (yaw, d) = (0.3, 1e-3);
    let bx = Shape::Box {
        half: [0.3, 0.2, 0.1],
    };
    let pos = [0.1, -0.2, 0.1 - d];
    let con = auto_pair(
        &Shape::Plane,
        [0.0; 3],
        IDENTITY,
        &bx,
        pos,
        rot([0.0, 0.0, 1.0], yaw),
    );
    assert_eq!(con.len(), 8);
    let fp = footprint([0.3, 0.2], yaw, [0.1, -0.2]);
    let deep = con.iter().filter(|c| (c.dist + d).abs() < 1e-12).count();
    // crossings: on the plane, active at half the overlap at the centre (d)
    let on = con
        .iter()
        .filter(|c| (c.dist + 0.5 * d).abs() < 0.01 * d)
        .count();
    assert_eq!((deep, on), (4, 4));
    for c in &con {
        assert!(
            near_any([c.pos[0], c.pos[1]], &fp, 1e-12),
            "{:?} off the footprint corners",
            c.pos
        );
    }
    // the reference manifold: the four corners only
    let r = pair(
        &Shape::Plane,
        [0.0; 3],
        IDENTITY,
        &bx,
        pos,
        rot([0.0, 0.0, 1.0], yaw),
        0.0,
    );
    assert_eq!(r.len(), 4);
}

#[test]
fn auto_capsule_and_cylinder_on_plane_lie_on_the_patch_boundary() {
    let (r, hl, d): (f64, f64, f64) = (0.1, 0.3, 2e-3);
    let w = (r * r - (r - d) * (r - d)).sqrt();
    // capsule lying along x: the patch is the stadium at distance w around the axis segment
    let cap = Shape::Capsule {
        radius: r,
        half_length: hl,
    };
    let lying = rot([0.0, 1.0, 0.0], std::f64::consts::FRAC_PI_2);
    let con = auto_pair(
        &Shape::Plane,
        [0.0; 3],
        IDENTITY,
        &cap,
        [0.0, 0.0, r - d],
        lying,
    );
    // boundary points: active at half the overlap at the manifold's centre (≈ d: the centre
    // may sit slightly off the axis)
    let bnd: Vec<_> = con
        .iter()
        .filter(|c| (c.dist + 0.5 * d).abs() < 0.01 * d)
        .collect();
    assert_eq!(bnd.len(), 16);
    for c in &bnd {
        let dx = (c.pos[0].abs() - hl).max(0.0);
        let e = (dx * dx + c.pos[1] * c.pos[1]).sqrt();
        assert!(
            (e - w).abs() < 1e-12 && c.pos[2].abs() < 1e-15,
            "{:?}: {e} vs {w}",
            c.pos
        );
    }
    let reach = bnd.iter().map(|c| c.pos[0]).fold(f64::MIN, f64::max);
    assert!(
        reach > hl + 0.9 * w,
        "the stadium's end is reached: {reach}"
    );
    // cylinder standing on its cap: the cap disc, radius r
    let cyl = Shape::Cylinder {
        radius: r,
        half_length: hl,
    };
    let con = auto_pair(
        &Shape::Plane,
        [0.0; 3],
        IDENTITY,
        &cyl,
        [0.2, 0.1, hl - d],
        IDENTITY,
    );
    // boundary points: active at half the overlap at the manifold's centre (≈ d: the centre
    // may sit slightly off the axis)
    let bnd: Vec<_> = con
        .iter()
        .filter(|c| (c.dist + 0.5 * d).abs() < 0.01 * d)
        .collect();
    assert_eq!(bnd.len(), 16);
    for c in &bnd {
        let e = ((c.pos[0] - 0.2).powi(2) + (c.pos[1] - 0.1).powi(2)).sqrt();
        assert!((e - r).abs() < 1e-12, "{:?}", c.pos);
    }
    // cylinder lying along x: the rectangle |x| <= hl, |y| <= w, both ends reached
    let con = auto_pair(
        &Shape::Plane,
        [0.0; 3],
        IDENTITY,
        &cyl,
        [0.0, 0.0, r - d],
        lying,
    );
    // boundary points: active at half the overlap at the manifold's centre (≈ d: the centre
    // may sit slightly off the axis)
    let bnd: Vec<_> = con
        .iter()
        .filter(|c| (c.dist + 0.5 * d).abs() < 0.01 * d)
        .collect();
    assert_eq!(bnd.len(), 16);
    for c in &bnd {
        assert!(
            c.pos[0].abs() <= hl + 1e-12 && c.pos[1].abs() <= w + 1e-12,
            "{:?}",
            c.pos
        );
    }
    let xs: Vec<f64> = bnd.iter().map(|c| c.pos[0]).collect();
    let ys: Vec<f64> = bnd.iter().map(|c| c.pos[1]).collect();
    assert!((xs.iter().cloned().fold(f64::MIN, f64::max) - hl).abs() < 1e-12);
    assert!((xs.iter().cloned().fold(f64::MAX, f64::min) + hl).abs() < 1e-12);
    assert!((ys.iter().cloned().fold(f64::MIN, f64::max) - w).abs() < 1e-12);
}

#[test]
fn auto_box_on_box_and_on_mesh_spans_the_footprint() {
    // a small yawed box resting 1 mm deep on a large one, and on the same box as a mesh
    let (yaw, d) = (0.4, 1e-3);
    let lower = Shape::Box {
        half: [0.5, 0.5, 0.1],
    };
    let upper_h = [0.2, 0.1, 0.05];
    let upper = Shape::Box { half: upper_h };
    let pos = [0.05, -0.03, 0.1 + upper_h[2] - d];
    let m = rot([0.0, 0.0, 1.0], yaw);
    let fp = footprint([0.2, 0.1], yaw, [0.05, -0.03]);
    let check = |con: &[PreContact]| {
        let mut hit = [false; 4];
        for c in con {
            let q = [c.pos[0], c.pos[1]];
            assert!(
                near_any(q, &fp, 1e-9),
                "{:?} off the footprint corners",
                c.pos
            );
            for (k, p) in fp.iter().enumerate() {
                hit[k] |= (p[0] - q[0]).abs() <= 1e-9 && (p[1] - q[1]).abs() <= 1e-9;
            }
            assert!((c.dist + d).abs() < 1e-9, "depth {}", c.dist);
        }
        assert!(
            hit.iter().all(|&h| h),
            "every corner of the footprint is a contact"
        );
    };
    check(&auto_pair(&lower, [0.0; 3], IDENTITY, &upper, pos, m));
    let corners: Vec<V3> = (0..8)
        .map(|i| {
            [
                if i & 1 != 0 { upper_h[0] } else { -upper_h[0] },
                if i & 2 != 0 { upper_h[1] } else { -upper_h[1] },
                if i & 4 != 0 { upper_h[2] } else { -upper_h[2] },
            ]
        })
        .collect();
    let mesh = Shape::Convex(Arc::new(ConvexHull::new(&corners).expect("hull")));
    check(&auto_pair(&lower, [0.0; 3], IDENTITY, &mesh, pos, m));
}

#[test]
fn no_allocation_per_pass_with_mesh_patches() {
    // a 32-sided prism mesh on the plane and on a box: the closed-form patches of
    // plane–mesh (edge walk) and box–mesh (triangle hierarchy) run every pass
    let sides = 32;
    let (r, h) = (0.2f64, 0.15f64);
    let mut obj = String::new();
    for z in [-h, h] {
        for k in 0..sides {
            let a = 2.0 * std::f64::consts::PI * k as f64 / sides as f64;
            obj += &format!("v {} {} {}\n", r * a.cos(), r * a.sin(), z);
        }
    }
    for k in 0..sides {
        // OBJ indices: bottom ring a, b; top ring at + sides
        let (a, b) = (k + 1, (k + 1) % sides + 1);
        let (ta, tb) = (a + sides, b + sides);
        obj += &format!("f {a} {b} {tb}\nf {a} {tb} {ta}\n");
        if k > 0 && k + 1 < sides {
            obj += &format!("f 1 {b} {a}\nf {} {ta} {tb}\n", sides + 1);
        }
    }
    let path = tmp("prism32.obj");
    std::fs::write(&path, obj).expect("obj");
    let xml = format!(
        r#"<mujoco><asset><mesh name="m" file="{}"/></asset><worldbody>
        <geom type="plane" size="5 5 0.1"/>
        <geom type="box" size="0.5 0.5 0.1" pos="2 0 0.1"/>
        <body pos="0 0 0.15"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><geom type="mesh" mesh="m"/></body>
        <body pos="2 0 0.35"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><geom type="mesh" mesh="m"/></body>
        </worldbody></mujoco>"#,
        path.display()
    );
    let m = forma_dyn::mjcf::load_str(&xml).expect("model");
    let d0 = forma_dyn::Data::new(&m);
    let states: Vec<forma_dyn::Data> = (0..24)
        .map(|k| {
            let mut d = d0.clone();
            for b in 0..2 {
                let q = 7 * b;
                d.qpos[q + 2] -= 0.001 * (1 + k % 5) as f64;
                let a = 0.02 * k as f64 + 0.1 * b as f64;
                d.qpos[q + 3] = (0.5 * a).cos();
                d.qpos[q + 4] = (0.5 * a).sin();
            }
            forma_dyn::smooth::kinematics(&m, &mut d);
            d
        })
        .collect();
    let mut c = Collider::new(&m, CollideOptions::default()).expect("collider");
    let mut out = Vec::new();
    for d in &states {
        c.contacts(&m, d, &mut out).expect("warm up");
    }
    let before = alloc_count::count();
    let mut ncon = 0;
    for _ in 0..3 {
        for d in &states {
            c.contacts(&m, d, &mut out).expect("pass");
            ncon += out.len();
        }
    }
    let n = alloc_count::count() - before;
    // more than the reference's (at most 4 per pair): the patches are in use
    assert!(ncon > 3 * 24 * 8, "{ncon} contacts");
    assert_eq!(n, 0, "{n} allocations in 72 passes");
}

#[test]
fn auto_mesh_on_mesh_spans_the_footprint() {
    let cube = |h: [f64; 3]| -> Shape {
        let v: Vec<V3> = (0..8)
            .map(|i| {
                [
                    if i & 1 != 0 { h[0] } else { -h[0] },
                    if i & 2 != 0 { h[1] } else { -h[1] },
                    if i & 4 != 0 { h[2] } else { -h[2] },
                ]
            })
            .collect();
        Shape::Convex(Arc::new(ConvexHull::new(&v).expect("hull")))
    };
    let (yaw, d) = (0.4, 1e-3);
    let lower = cube([0.5, 0.5, 0.1]);
    let upper_h = [0.2, 0.1, 0.05];
    let upper = cube(upper_h);
    let pos = [0.05, -0.03, 0.1 + upper_h[2] - d];
    let m = rot([0.0, 0.0, 1.0], yaw);
    let con = auto_pair(&lower, [0.0; 3], IDENTITY, &upper, pos, m);
    let fp = footprint([0.2, 0.1], yaw, [0.05, -0.03]);
    let mut hit = [false; 4];
    for c in &con {
        let q = [c.pos[0], c.pos[1]];
        assert!(
            near_any(q, &fp, 1e-9),
            "{:?} off the footprint corners",
            c.pos
        );
        for (k, p) in fp.iter().enumerate() {
            hit[k] |= (p[0] - q[0]).abs() <= 1e-9 && (p[1] - q[1]).abs() <= 1e-9;
        }
    }
    assert!(
        hit.iter().all(|&h| h),
        "every corner of the footprint is a contact: {con:?}"
    );
}
