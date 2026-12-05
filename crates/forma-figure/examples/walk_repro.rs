//! Reproduction for the lead (motion/rig owners): pelvis height over a planned 3 m walk for
//! the built-in mannequin (hand-built character) and for characters built through the import
//! path (`map_roles` → `build_character`): the Mixamo-style rig fixture and an engine figure.
//! On this revision the import-path characters walk with the pelvis near the floor while the
//! motion lint reports no posture failure.
//!
//! `cargo run --release -p forma-figure --example walk_repro`

use std::sync::Arc;

use forma_world::math::{Pose, Quat, V3};
use forma_world::motion::{plan, Action, PlanOptions, Speed, Target};
use forma_world::rig::{build_character, fixtures, map_roles, BuildOptions, Overrides};
use forma_world::skeleton::{Character, Role};
use forma_world::types::{
    Body, BodyKind, ColliderShape, MassProps, PhysMaterial, Provenance, TriMeshData, World,
    WorldRules,
};

fn floor() -> Body {
    let half = V3::new(10.0, 10.0, 0.1);
    let c = V3::new(0.0, 0.0, -0.1);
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
        reason: "REPRO".into(),
    };
    Body {
        name: "floor".into(),
        kind: BodyKind::Static,
        mesh: Arc::new(TriMeshData {
            verts,
            tris,
            watertight: true,
        }),
        rest: Pose::from_parts(c, Quat::IDENTITY),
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
    }
}

fn pelvis(name: &str, w: &World, ch: &Character) {
    let acts = [Action::Walk {
        to: Target::Point(V3::new(3.0, 0.0, 0.0)),
        speed: Speed::Auto,
    }];
    let h = ch.skeleton.joint(Role::Hips).expect("hips");
    let rest = ch.skeleton.fk(&ch.skeleton.rest_frame(ch.root_rest))[h]
        .translation
        .z;
    match plan(w, ch, &acts, &PlanOptions::default()) {
        Ok(p) => {
            let zs: Vec<String> = p
                .clip
                .frames
                .iter()
                .step_by(12)
                .map(|f| format!("{:.2}", ch.skeleton.fk(f)[h].translation.z))
                .collect();
            println!(
                "{name:10} pelvis rest {rest:.2} m, clip every 12 frames: {}",
                zs.join(" ")
            );
            println!("{name:10} frame 0 hips loc {:?}", p.clip.frames[0].loc[h]);
        }
        Err(e) => println!("{name:10} plan error {e}"),
    }
}

fn main() {
    let w = World {
        rules: WorldRules::default(),
        bodies: vec![floor()],
        characters: vec![],
        fps: 24.0,
        frame_start: 1,
    };
    let facing_x = Pose::from_parts(V3::ZERO, Quat::from_rotation_z(std::f64::consts::FRAC_PI_2));
    pelvis(
        "mannequin",
        &w,
        &forma_world::mannequin::mannequin("m", 1.68, 62.0, facing_x),
    );
    let mut s = fixtures::mixamo().spec;
    s.world_from_armature = facing_x;
    s.soles = true;
    s.skin = true;
    let f = fixtures::build(&s);
    let r = map_roles(&f.dump, &Overrides::default());
    pelvis(
        "mixamo",
        &w,
        &build_character(&f.dump, &r, &BuildOptions::default()).expect("mixamo"),
    );
    let prep = forma_world::figure::prep().expect("assets");
    let fc = forma_world::figure::make(&prep, "f", "female age=30 height=1.68m seed=21", facing_x)
        .expect("figure");
    pelvis("figure", &w, &fc.character);
}
