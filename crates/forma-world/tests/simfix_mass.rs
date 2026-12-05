//! Regression: overlapping shells must not be reported as exact mass (referee finding F5b).
//! Two closed boxes merged into one mesh that overlap used to integrate the shared volume
//! twice and still claim `Provenance::Exact`. Non-overlapping multi-shell meshes (disjoint,
//! face-touching, a shell with a cavity) stay exact.

use forma_world::math::{Pose, Quat, V3};
use forma_world::oracle;
use forma_world::types::{BodyKind, Provenance, TriMeshData, World, WorldRules};
use forma_world::world::mass::mass_properties;
use forma_world::world::{box_mesh_between, finalize_body, merge_meshes, BodySpec, BuildParams};

fn cube(lo: V3, size: f64) -> TriMeshData {
    box_mesh_between(lo, lo + V3::splat(size))
}

fn flipped(mut m: TriMeshData) -> TriMeshData {
    for t in &mut m.tris {
        t.swap(1, 2);
    }
    m
}

fn transformed(mut m: TriMeshData, p: Pose) -> TriMeshData {
    for v in &mut m.verts {
        *v = p * *v;
    }
    m
}

fn reason(how: &Provenance) -> &str {
    match how {
        Provenance::Estimated { reason } => reason,
        _ => "",
    }
}

#[test]
fn overlapping_shells_are_estimated_with_a_reason() {
    let cases = [
        (
            "partial overlap",
            merge_meshes(&[cube(V3::ZERO, 1.0), cube(V3::splat(0.5), 1.0)]),
        ),
        (
            "coincident duplicate",
            merge_meshes(&[cube(V3::ZERO, 1.0), cube(V3::ZERO, 1.0)]),
        ),
        (
            "nested, both outward",
            merge_meshes(&[cube(V3::ZERO, 1.0), cube(V3::splat(0.25), 0.5)]),
        ),
        (
            "crossing bars",
            merge_meshes(&[
                box_mesh_between(V3::new(-1.0, -0.1, -0.1), V3::new(1.0, 0.1, 0.1)),
                box_mesh_between(V3::new(-0.1, -1.0, -0.1), V3::new(0.1, 1.0, 0.1)),
            ]),
        ),
        (
            "rotated overlap",
            merge_meshes(&[
                cube(V3::splat(-0.5), 1.0),
                transformed(
                    cube(V3::splat(-0.5), 1.0),
                    Pose::from_parts(
                        V3::new(0.6, 0.0, 0.0),
                        Quat::from_rotation_z(std::f64::consts::FRAC_PI_4),
                    ),
                ),
            ]),
        ),
    ];
    for (label, mesh) in cases {
        let r = mass_properties(&mesh, 1000.0);
        assert_eq!(
            reason(&r.props.how),
            "SELF_OVERLAP_HULL",
            "{label}: {:?} {:?}",
            r.props.how,
            r.notes
        );
        assert!(
            r.notes.iter().any(|n| n.starts_with("MESH_SELF_OVERLAP")),
            "{label}: {:?}",
            r.notes
        );
    }
}

#[test]
fn non_overlapping_multi_shell_meshes_stay_exact() {
    let cases = [
        (
            "disjoint",
            merge_meshes(&[cube(V3::ZERO, 1.0), cube(V3::new(3.0, 0.0, 0.0), 1.0)]),
            2.0,
        ),
        (
            "stacked, sharing a face",
            merge_meshes(&[cube(V3::ZERO, 1.0), cube(V3::new(0.0, 0.0, 1.0), 1.0)]),
            2.0,
        ),
        (
            "side by side, sharing a face",
            merge_meshes(&[cube(V3::ZERO, 1.0), cube(V3::new(1.0, 0.0, 0.0), 1.0)]),
            2.0,
        ),
        (
            "glued along an edge",
            merge_meshes(&[cube(V3::ZERO, 1.0), cube(V3::new(1.0, 1.0, 0.0), 1.0)]),
            2.0,
        ),
        (
            "hollow box (inward cavity)",
            merge_meshes(&[cube(V3::ZERO, 1.0), flipped(cube(V3::splat(0.25), 0.5))]),
            1.0 - 0.125,
        ),
        (
            "far from the origin",
            merge_meshes(&[
                cube(V3::splat(1000.0), 1.0),
                cube(V3::new(1002.0, 1000.0, 1000.0), 1.0),
            ]),
            2.0,
        ),
    ];
    for (label, mesh, volume) in cases {
        let r = mass_properties(&mesh, 1000.0);
        assert_eq!(r.props.how, Provenance::Exact, "{label}: {:?}", r.notes);
        assert!(
            (r.props.volume - volume).abs() < 1e-9 * volume.max(1.0),
            "{label}: volume {} vs {volume}",
            r.props.volume
        );
    }
}

#[test]
fn oracle_mass_of_an_overlapping_body_is_not_exact() {
    let mesh = merge_meshes(&[cube(V3::ZERO, 0.2), cube(V3::new(0.1, 0.0, 0.0), 0.2)]);
    let mut s = BodySpec::new("lump", mesh, Pose::IDENTITY);
    s.kind = Some(BodyKind::Dynamic);
    s.material = Some("oak".into());
    let w = World {
        bodies: vec![finalize_body(
            s,
            &WorldRules::default(),
            &BuildParams::default(),
        )],
        fps: 24.0,
        ..Default::default()
    };
    let m = oracle::mass(&w, "lump").expect("mass");
    assert!(
        matches!(&m.how, Provenance::Estimated { reason } if reason.contains("SELF_OVERLAP")),
        "{:?}",
        m.how
    );
    // The hull of the two cubes (0.3 × 0.2 × 0.2) at oak density, not 2 × 0.008 m³.
    assert!((m.value - 750.0 * 0.012).abs() < 1e-9, "{}", m.value);
}
