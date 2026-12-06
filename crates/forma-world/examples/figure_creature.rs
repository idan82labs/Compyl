//! A non-human biped (a ratite) through the engine's imported-rig path: role mapping by
//! construction, character mass from the voxel union, a 6 m walk planned on flat ground, the
//! pelvis kept up or not, the motion lint, and a rig dump summary.
//!
//! `cargo run --release -p forma-world --example figure_creature`

use forma_world::math::{Pose, Quat, V3};

fn walk_world() -> forma_world::types::World {
    use forma_world::math::{Pose, Quat, V3};
    use forma_world::types::{
        Body, BodyKind, ColliderShape, MassProps, PhysMaterial, Provenance, TriMeshData, World,
        WorldRules,
    };
    let half = V3::new(10.0, 10.0, 0.1);
    let verts: Vec<V3> = (0..8)
        .map(|i| {
            V3::new(
                if i & 1 == 0 { -half.x } else { half.x },
                if i & 2 == 0 { -half.y } else { half.y },
                if i & 4 == 0 { -half.z } else { half.z },
            )
        })
        .collect();
    let tris = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    let est = || Provenance::Estimated {
        reason: "T35".into(),
    };
    World {
        rules: WorldRules::default(),
        bodies: vec![Body {
            name: "floor".into(),
            kind: BodyKind::Static,
            mesh: std::sync::Arc::new(TriMeshData {
                verts,
                tris,
                watertight: true,
            }),
            rest: Pose::from_parts(V3::new(0.0, 0.0, -0.1), Quat::IDENTITY),
            collider: ColliderShape::Box { half },
            mass: MassProps {
                mass: 0.0,
                volume: 8.0 * half.x * half.y * half.z,
                com_local: V3::ZERO,
                inertia_local: forma_world::math::M3::IDENTITY,
                how: est(),
            },
            material: PhysMaterial {
                name: "wood".into(),
                density: 600.0,
                friction: 0.6,
                restitution: 0.2,
                how: est(),
            },
            notes: vec![],
        }],
        characters: vec![],
        fps: 24.0,
        frame_start: 1,
    }
}

fn main() {
    let c = forma_figure::creature::ratite(2.1, 105.0).expect("ratite");
    println!(
        "ratite: height {:.3} m, mass {:.1} kg, {} bones, {} vertices, part-radius scale {:.3}",
        c.height,
        c.mass,
        c.skeleton.bones.len(),
        c.positions.len(),
        c.girth
    );
    let facing_x = Pose::from_parts(V3::ZERO, Quat::from_rotation_z(std::f64::consts::FRAC_PI_2));
    let (ch, roles) =
        forma_world::figure::creature::character(&c, "ozzy", facing_x).expect("character");
    println!(
        "roles mapped: {} (unmapped {:?}, ambiguous {}, blockers {:?})",
        roles.mapped.len(),
        roles.unmapped,
        roles.ambiguous.len(),
        roles.blockers
    );
    let flat = walk_world();
    let acts = [forma_world::motion::Action::Walk {
        to: forma_world::motion::Target::Point(V3::new(6.0, 0.0, 0.0)),
        speed: forma_world::motion::Speed::Auto,
    }];
    match forma_world::motion::plan(
        &flat,
        &ch,
        &acts,
        &forma_world::motion::PlanOptions::default(),
    ) {
        Ok(p) => {
            let h = ch
                .skeleton
                .joint(forma_world::skeleton::Role::Hips)
                .expect("hips");
            let rest = ch.skeleton.fk(&ch.skeleton.rest_frame(ch.root_rest))[h]
                .translation
                .z;
            let zs: Vec<f64> = p
                .clip
                .frames
                .iter()
                .map(|f| ch.skeleton.fk(f)[h].translation.z)
                .collect();
            let low = zs.iter().copied().fold(f64::INFINITY, f64::min);
            let end = p
                .clip
                .frames
                .last()
                .map(|f| ch.skeleton.fk(f)[h].translation)
                .unwrap_or(V3::ZERO);
            println!("walk 6 m: {} frames, pelvis rest {:.3} m, min {:.3} m ({:.2} of rest), end pelvis at x {:.2} m", p.clip.frames.len(), rest, low, low / rest, end.x);
        }
        Err(e) => println!("walk 6 m: plan error: {e}"),
    }
}
