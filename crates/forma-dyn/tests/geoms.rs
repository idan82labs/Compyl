//! The collision-geometry contract (`forma_dyn::geom`): structure of the test models (every
//! field is also compared with MuJoCo's compiled arrays by `dyncore s0geom`) and loud failures
//! on what the loader does not parse.

use forma_dyn::model::GeomType;
use forma_dyn::{mjcf, urdf, DynError};

const MODELS: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../bench/world/dyncore/models"
);

#[test]
fn mjcf_contract() {
    let m = mjcf::load_file(format!("{MODELS}/geoms_test.xml")).expect("geoms_test.xml");
    let names: Vec<&str> = m.geoms.iter().map(|g| g.name.as_str()).collect();
    // grouped by body (world, a, b, c), document order within a body
    assert_eq!(
        names,
        ["floor", "post", "a_box", "a_sphere", "b_cap", "b_mesh", "c_ell", "c_mesh", "c_box"]
    );
    assert_eq!(m.body_geoms, vec![(0, 2), (2, 2), (4, 2), (6, 3)]);
    let g = |n: &str| m.geoms.iter().find(|g| g.name == n).expect("geom");
    let floor = g("floor");
    assert_eq!(
        (floor.gtype, floor.body, floor.conaffinity),
        (GeomType::Plane, 0, 3)
    );
    // class defaults and their override
    let a = g("a_box");
    assert_eq!((a.condim, a.priority), (6, 2));
    assert_eq!(a.friction, [0.7, 0.005, 0.0001]);
    assert_eq!(a.solref, [0.01, 0.8]);
    assert_eq!(a.solimp, [0.8, 0.9, 0.002, 0.5, 2.0]);
    assert_eq!((a.margin, a.gap), (0.01, 0.005));
    let s = g("a_sphere");
    assert_eq!((s.condim, s.friction), (1, [0.5, 0.01, 0.0001]));
    // fromto: MuJoCo's z axis points from `to` towards `from`; boxes take size[0] twice
    let cb = g("c_box");
    assert_eq!(cb.size, [0.02, 0.02, 0.1]);
    assert!((cb.pos[1] - 0.1).abs() < 1e-15);
    // meshes: default-class scale, explicit scale, resolved path
    let bm = g("b_mesh");
    assert_eq!(bm.gtype, GeomType::Mesh);
    let mesh = &m.meshes[bm.mesh.expect("mesh index")];
    assert_eq!((mesh.name.as_str(), mesh.scale), ("wedge", [2.0, 1.0, 0.5]));
    assert!(mesh.file.ends_with("meshes/wedge.obj") && mesh.file.is_file());
    assert_eq!(m.meshes[g("c_mesh").mesh.expect("mesh")].scale, [3.0; 3]);
    // pairs sorted by body signature, defaults applied only where not given
    let p: Vec<(usize, usize)> = m.contact_pairs.iter().map(|p| (p.geom1, p.geom2)).collect();
    assert_eq!(p, [(0, 2), (0, 4), (3, 2), (5, 8)]);
    let (dim, fr, ..) = m.contact_pairs[0].resolved();
    assert_eq!((dim, fr), (4, [1.0, 1.0, 0.005, 0.0001, 0.0001]));
    let tuned = &m.contact_pairs[1];
    assert_eq!(tuned.name, "tuned");
    assert_eq!(tuned.friction, Some([0.9, 0.8, 0.01, 0.0001, 0.0001]));
    assert_eq!(tuned.solimp, Some([0.85, 0.9, 0.001, 0.5, 2.0]));
    let ex: Vec<(usize, usize)> = m
        .contact_excludes
        .iter()
        .map(|e| (e.body1, e.body2))
        .collect();
    assert_eq!(ex, [(1, 2), (1, 3)]);
}

#[test]
fn urdf_collisions() {
    let m = urdf::load_file(format!("{MODELS}/urdf_geoms.urdf")).expect("urdf_geoms.urdf");
    let t: Vec<(GeomType, usize)> = m.geoms.iter().map(|g| (g.gtype, g.body)).collect();
    // the root's collision box goes to the world; the fused tool's capsule to `l1`
    assert_eq!(
        t,
        [
            (GeomType::Box, 0),
            (GeomType::Cylinder, 1),
            (GeomType::Sphere, 1),
            (GeomType::Mesh, 1),
            (GeomType::Capsule, 1)
        ]
    );
    assert_eq!(m.geoms[0].size, [0.1, 0.2, 0.3]);
    assert_eq!(m.meshes[0].scale, [2.0; 3]);
}

fn unsupported(xml: &str) -> String {
    match mjcf::load_str(xml) {
        Err(DynError::Unsupported(s)) => s,
        other => panic!("expected Unsupported, got {other:?}"),
    }
}

#[test]
fn fails_loudly() {
    let wrap = |inner: &str| format!("<mujoco><worldbody>{inner}</worldbody></mujoco>");
    for (geom, what) in [
        (r#"<geom type="hfield" hfield="h"/>"#, "hfield"),
        (r#"<geom type="sdf"/>"#, "sdf"),
        (r#"<geom size=".1" solmix="2"/>"#, "solmix"),
        (r#"<geom size=".1" fitscale="1.1"/>"#, "fitscale"),
        (r#"<geom size=".1" fluidshape="ellipsoid"/>"#, "fluidshape"),
        (r#"<geom size=".1" adhesion="1"/>"#, "adhesion"),
        (r#"<geom size=".1" surfacevel="1 0 0"/>"#, "surfacevel"),
        (r#"<geom size=".1" condim="2"/>"#, "condim"),
        (r#"<geom type="mesh"/>"#, "mesh geom without a mesh"),
        (r#"<geom type="mesh" mesh="nope"/>"#, "unknown mesh"),
    ] {
        let e = unsupported(&wrap(geom));
        assert!(e.contains(what), "{what}: {e}");
    }
    let e = unsupported(
        r#"<mujoco><asset><mesh name="m" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/></asset></mujoco>"#,
    );
    assert!(e.contains("vertex") || e.contains("inline"), "{e}");
    let e = unsupported(
        r#"<mujoco><asset><hfield name="h" nrow="2" ncol="2" size="1 1 1 1"/></asset></mujoco>"#,
    );
    assert!(e.contains("hfield"), "{e}");
    let e = unsupported(r#"<mujoco><option><flag override="enable"/></option></mujoco>"#);
    assert!(e.contains("override"), "{e}");
    let e = unsupported(
        r#"<mujoco><worldbody><geom name="g" size=".1"/></worldbody><contact><adhesion/></contact></mujoco>"#,
    );
    assert!(e.contains("adhesion"), "{e}");
    // a mesh file that does not exist is an I/O error, not a silent default
    match mjcf::load_str(r#"<mujoco><asset><mesh file="does/not/exist.stl"/></asset></mujoco>"#) {
        Err(DynError::Io(s)) => assert!(s.contains("not found"), "{s}"),
        other => panic!("expected Io, got {other:?}"),
    }
    // URDF: collision geometry on a fused link without <inertial>
    let u = r#"<robot name="r">
      <link name="base"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1"/></inertial></link>
      <link name="l"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1"/></inertial></link>
      <link name="tip"><collision><geometry><sphere radius="0.1"/></geometry></collision></link>
      <joint name="j" type="continuous"><parent link="base"/><child link="l"/></joint>
      <joint name="f" type="fixed"><parent link="l"/><child link="tip"/></joint>
    </robot>"#;
    match urdf::load_str(u) {
        Err(DynError::Unsupported(s)) => assert!(s.contains("no <inertial>"), "{s}"),
        other => panic!("expected Unsupported, got {other:?}"),
    }
    let u2 = u.replace(
        r#"<sphere radius="0.1"/>"#,
        r#"<mesh filename="package://x/y.stl"/>"#,
    );
    assert!(matches!(urdf::load_str(&u2), Err(DynError::Unsupported(_))));
}

#[test]
fn contact_options_carried() {
    let m = mjcf::load_str(
        r#"<mujoco><option solmix="series" fricmix="geometric"><flag filterparent="disable" multiccd="disable"/></option></mujoco>"#,
    )
    .expect("options");
    assert_eq!(
        (m.opt.solmix, m.opt.fricmix),
        (
            forma_dyn::model::SOLMIX_SERIES,
            forma_dyn::model::FRICMIX_GEOMETRIC
        )
    );
    assert!(m.opt.disable.filterparent && m.opt.disable.multiccd);
    let d = mjcf::load_str("<mujoco/>").expect("defaults");
    assert_eq!((d.opt.solmix, d.opt.fricmix), (0, 0));
    assert!(!d.opt.disable.filterparent && !d.opt.disable.multiccd);
    let e = unsupported(r#"<mujoco><option fricmix="median"/></mujoco>"#);
    assert!(e.contains("fricmix"), "{e}");
}
