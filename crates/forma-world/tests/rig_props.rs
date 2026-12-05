//! Track H: property test over seeded random rigs (style, proportions, A/T pose, bone roll,
//! yaw inside the armature, armature object transform, fingers, soles, skin).

use std::collections::BTreeMap;

use forma_world::math::{Pose, V3};
use forma_world::rig::fixtures;
use forma_world::rig::{build_character, map_roles, BuildOptions, Overrides};
use forma_world::skeleton::Role;

fn side(r: Role) -> i8 {
    let s = format!("{r:?}");
    s.starts_with("Left") as i8 - s.starts_with("Right") as i8
}

#[test]
fn random_rigs_never_swap_sides_and_reproduce_rest() {
    let n = 200u64;
    let mut pushable = 0;
    let mut exact = 0;
    for seed in 0..n {
        let f = fixtures::random(seed);
        let r = map_roles(&f.dump, &Overrides::default());
        let truth_role: BTreeMap<&str, Role> =
            f.truth.iter().map(|(k, v)| (v.as_str(), *k)).collect();
        for m in &r.mapped {
            if let Some(t) = truth_role.get(m.bone.as_str()) {
                assert_eq!(
                    side(*t),
                    side(m.role),
                    "seed {seed} {:?}: {:?} -> {} ({t:?})",
                    f.spec.style,
                    m.role,
                    m.bone
                );
            }
        }
        if Role::REQUIRED.iter().all(|role| {
            r.bone(*role).is_some() && r.bone(*role) == f.truth.get(role).map(String::as_str)
        }) {
            exact += 1;
        }
        if !r.ok_for_push {
            continue;
        }
        pushable += 1;
        let mass = 50.0 + seed as f64 * 0.1;
        let c = build_character(
            &f.dump,
            &r,
            &BuildOptions {
                mass: Some(mass),
                ..Default::default()
            },
        )
        .unwrap_or_else(|e| panic!("seed {seed}: {e}"));
        let sk = &c.skeleton;
        let w = sk.fk(&sk.rest_frame(c.root_rest));
        let wa = f.dump.world_from_armature;
        for (j, joint) in sk.joints.iter().enumerate() {
            let b = f
                .dump
                .bones
                .iter()
                .find(|b| b.name == joint.name)
                .expect("bone");
            let err = (w[j].translation - wa.transform_point(b.head)).length();
            assert!(err < 1e-9, "seed {seed}: {} off by {err:e}", joint.name);
            let qe = 1.0 - (wa * b.rest).rotation.dot(w[j].rotation).abs();
            assert!(qe < 1e-12, "seed {seed}: {} rot off by {qe:e}", joint.name);
        }
        assert!((sk.total_mass() - mass).abs() < 1e-9, "seed {seed}");
        assert!(
            (c.height - f.spec.height).abs() < 1e-9,
            "seed {seed}: {}",
            c.height
        );
        let wl = sk.fk(&sk.rest_frame(Pose::IDENTITY));
        for p in sk.contact_positions(&wl) {
            assert!(p.dot(V3::Z).abs() < 1e-9, "seed {seed}: contact {p:?}");
        }
    }
    println!("{exact}/{n} rigs: all 15 required roles exact; {pushable}/{n} ok_for_push");
    assert_eq!(exact, n, "required roles not all recovered");
    assert_eq!(pushable, n);
}
