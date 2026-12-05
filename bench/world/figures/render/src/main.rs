//! Picture panels for the figures evidence, rendered with the engine's path tracer
//! (`forma-render`, CPU): eight sampled people front and side, one figure at three densities,
//! the standard-pose deformation sheet (LBS and DQS), and a walking strobe from a planned
//! clip. Panels are PNGs; `bench/world/figures/compose_sheets.py` lays them out.
//!
//! ```text
//! cargo run --release --manifest-path bench/world/figures/render/Cargo.toml -- <out_dir>
//! ```

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use forma_figure::figure::{Figure, Prep};
use forma_figure::math::{Quat as FQuat, Xform, V3 as FV3};
use forma_figure::quality::{self, Method, Motion};
use forma_figure::skin::{self, Pose as SkinPose};
use forma_figure::subdiv::{subdivide, Dense};
use forma_figure::FigureSpec;
use forma_render::{Backend, Denoise, RenderSettings, Renderer, Tier};
use forma_world::film::{FilmCamera, FrameMesh, FrameScene, Light, SurfaceMaterial, WorldLight};
use forma_world::math::{Pose, Quat, V3};
use forma_world::types::Provenance;

fn srgb_to_lin(c: f64) -> f32 {
    (if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }) as f32
}

fn mat(name: &str, srgb: [f64; 3], rough: f32) -> SurfaceMaterial {
    SurfaceMaterial {
        name: name.into(),
        base_color: [
            srgb_to_lin(srgb[0]),
            srgb_to_lin(srgb[1]),
            srgb_to_lin(srgb[2]),
        ],
        metallic: 0.0,
        roughness: rough,
        emission: [0.0; 3],
        how: Provenance::Exact,
    }
}

fn mesh(name: &str, id: u32, pos: &[FV3], tris: &[[u32; 3]], material: u32) -> FrameMesh {
    let n = skin::normals(pos, tris);
    FrameMesh {
        name: name.into(),
        object_id: id,
        positions: Arc::new(
            pos.iter()
                .map(|p| [p.x as f32, p.y as f32, p.z as f32])
                .collect(),
        ),
        tris: Arc::new(tris.to_vec()),
        normals: Some(Arc::new(
            n.iter()
                .map(|p| [p.x as f32, p.y as f32, p.z as f32])
                .collect(),
        )),
        tri_material: Arc::new(vec![material]),
        topology_key: id as u64,
        deforming: false,
    }
}

fn floor(id: u32, half: f32, cx: f32) -> FrameMesh {
    FrameMesh {
        name: "floor".into(),
        object_id: id,
        positions: Arc::new(vec![
            [cx - half, -half, 0.0],
            [cx + half, -half, 0.0],
            [cx + half, half, 0.0],
            [cx - half, half, 0.0],
        ]),
        tris: Arc::new(vec![[0, 1, 2], [0, 2, 3]]),
        normals: None,
        tri_material: Arc::new(vec![1]),
        topology_key: 9_999,
        deforming: false,
    }
}

fn render(meshes: Vec<FrameMesh>, cam: FilmCamera, out: &Path, spp: u32) {
    let scene = FrameScene {
        frame: 1,
        meshes,
        materials: vec![
            mat("skin", forma_figure::clothes::SKIN_SRGB, 0.45),
            mat("floor", [0.55, 0.55, 0.55], 0.8),
        ],
        lights: vec![
            Light::Sun {
                direction: [0.45, -0.75, 0.62],
                irradiance: [2.6, 2.5, 2.4],
                angle: 0.1,
            },
            Light::Sun {
                direction: [-0.7, -0.2, 0.4],
                irradiance: [0.6, 0.62, 0.7],
                angle: 0.3,
            },
        ],
        world: WorldLight {
            radiance: [0.35, 0.37, 0.42],
        },
        camera: cam,
        notes: vec![],
    };
    let r = Renderer::new(Backend::Cpu).expect("renderer");
    let prep = r.prepare(&scene).expect("prepare");
    let mut s = RenderSettings::tier(Tier::Preview);
    s.spp = spp;
    s.denoise = Denoise::Atrous;
    let img = r.render(&prep, &s).expect("render");
    img.save_png(out).expect("png");
}

fn cam(eye: V3, target: V3, w: u32, h: u32, lens: f64) -> FilmCamera {
    let mut c = FilmCamera::look_at(eye, target, [w, h]);
    c.lens_mm = lens;
    c
}

fn tris(f: &Figure) -> Vec<[u32; 3]> {
    f.tris()
}

fn main() {
    let out = PathBuf::from(
        std::env::args()
            .nth(1)
            .unwrap_or_else(|| "docs/world/evidence/figures/panels".into()),
    );
    fs::create_dir_all(&out).expect("out");
    let prep = Prep::load_default().expect("assets");

    // 1. Eight sampled people (same seeds as the T35 samples), front and side.
    for i in 0..8u64 {
        let male = i % 2 == 0;
        let stmt = format!(
            "{} vary=1 seed={}",
            if male { "male" } else { "female" },
            1000 + i
        );
        let f =
            forma_figure::build(&prep, &FigureSpec::parse(&stmt).expect("spec")).expect("build");
        let t = tris(&f);
        let h = f.anthro.stature;
        let tgt = V3::new(0.0, 0.0, 0.5 * h);
        for (view, eye) in [
            ("front", V3::new(0.0, -6.0, 0.55 * h)),
            ("side", V3::new(6.0, 0.0, 0.55 * h)),
        ] {
            render(
                vec![mesh("body", 1, &f.positions, &t, 0), floor(2, 3.0, 0.0)],
                cam(eye, tgt, 240, 400, 70.0),
                &out.join(format!("person_{i}_{view}.png")),
                48,
            );
        }
        println!(
            "person {i}: {stmt} -> {:.3} m {:.1} kg",
            f.anthro.stature, f.anthro.mass
        );
    }

    // 2. One figure at three densities (shoulder and hand close-up).
    let f = forma_figure::build(
        &prep,
        &FigureSpec::parse("male age=30 height=1.80m seed=5").expect("spec"),
    )
    .expect("build");
    let base = Dense::from_figure(&f);
    let hand = f
        .skeleton
        .bone("wrist.L")
        .map(|b| b.head)
        .unwrap_or(FV3::ZERO);
    let gh = f
        .skeleton
        .bone("upperarm01.L")
        .map(|b| b.head)
        .unwrap_or(FV3::ZERO);
    for level in [0usize, 2, 3] {
        let d = subdivide(&base, level);
        let t = d.tris();
        let target = V3::new(
            0.5 * (hand.x + gh.x),
            0.5 * (hand.y + gh.y),
            0.5 * (hand.z + gh.z),
        );
        render(
            vec![mesh("body", 1, &d.pos, &t, 0)],
            cam(target + V3::new(0.9, -1.4, 0.25), target, 360, 360, 50.0),
            &out.join(format!("density_{level}.png")),
            48,
        );
        println!("density level {level}: {} triangles", d.triangles());
    }

    // 3. Standard-pose deformation sheet (left arm and leg), LBS and DQS.
    let poses: [(Motion, f64); 7] = [
        (Motion::ElbowFlexion, 0.0),
        (Motion::ElbowFlexion, 140.0),
        (Motion::KneeFlexion, 140.0),
        (Motion::ShoulderAbduction, 150.0),
        (Motion::HipFlexion, 110.0),
        (Motion::WristTwist, 80.0),
        (Motion::WristTwist, -80.0),
    ];
    let t = tris(&f);
    for (m, a) in poses {
        for method in [Method::Lbs, Method::Dqs] {
            let p = quality::posed(&f, m, a, method);
            let centre = match m {
                Motion::ElbowFlexion | Motion::WristTwist => {
                    f.skeleton.bone("lowerarm01.L").map(|b| b.head)
                }
                Motion::KneeFlexion => f.skeleton.bone("lowerleg01.L").map(|b| b.head),
                Motion::ShoulderAbduction => f.skeleton.bone("upperarm01.L").map(|b| b.head),
                Motion::HipFlexion => f.skeleton.bone("upperleg01.L").map(|b| b.head),
            }
            .unwrap_or(FV3::ZERO);
            let tg = V3::new(centre.x, centre.y, centre.z);
            let eye = match m {
                Motion::ElbowFlexion | Motion::KneeFlexion | Motion::HipFlexion => {
                    tg + V3::new(2.2, 0.0, 0.1)
                }
                _ => tg + V3::new(0.6, -2.0, 0.2),
            };
            render(
                vec![mesh("body", 1, &p, &t, 0)],
                cam(eye, tg, 300, 300, 50.0),
                &out.join(format!(
                    "pose_{}_{}_{}.png",
                    m.code(),
                    a as i64,
                    method.code()
                )),
                32,
            );
        }
    }

    // 4. Walking strobe: a planned 6 m walk, eight frames skinned onto the figure.
    let flat = forma_world::types::World {
        rules: forma_world::types::WorldRules::default(),
        bodies: vec![floor_body()],
        characters: vec![],
        fps: 24.0,
        frame_start: 1,
    };
    let facing_x = Pose::from_parts(V3::ZERO, Quat::from_rotation_z(std::f64::consts::FRAC_PI_2));
    let fc = forma_world::figure::make(
        &prep,
        "walker",
        "female age=30 height=1.68m seed=21",
        facing_x,
    )
    .expect("walker");
    let acts = [forma_world::motion::Action::Walk {
        to: forma_world::motion::Target::Point(V3::new(6.0, 0.0, 0.0)),
        speed: forma_world::motion::Speed::Auto,
    }];
    let plan = forma_world::motion::plan(
        &flat,
        &fc.character,
        &acts,
        &forma_world::motion::PlanOptions::default(),
    )
    .expect("plan");
    let fig = &fc.figure;
    let ft = tris(fig);
    let mut meshes = Vec::new();
    let n = plan.clip.frames.len();
    for (k, fi) in (0..8).map(|k| (k, k * (n - 1) / 7)) {
        let pose = skin_pose(fig, &fc.character, &plan.clip.frames[fi]);
        let mats = skin::matrices(&fig.skeleton, &pose);
        let p = skin::dqs(&fig.positions, &fig.weights, &mats);
        meshes.push(mesh(&format!("walker_{k}"), 10 + k as u32, &p, &ft, 0));
    }
    meshes.push(floor(2, 8.0, 3.0));
    render(
        meshes,
        cam(
            V3::new(1.5, -7.5, 1.6),
            V3::new(1.5, 0.0, 0.85),
            960,
            360,
            35.0,
        ),
        &out.join("walk_strobe.png"),
        48,
    );
    println!("walk strobe: 6 m, {n} frames, 8 shown");
}

fn floor_body() -> forma_world::types::Body {
    use forma_world::types::{Body, BodyKind, ColliderShape, MassProps, PhysMaterial, TriMeshData};
    let (lo, hi) = (V3::new(-10.0, -10.0, -0.2), V3::new(10.0, 10.0, 0.0));
    let c = (lo + hi) * 0.5;
    let half = (hi - lo) * 0.5;
    let verts: Vec<V3> = (0..8)
        .map(|i| {
            V3::new(
                if i & 1 == 0 { lo.x } else { hi.x },
                if i & 2 == 0 { lo.y } else { hi.y },
                if i & 4 == 0 { lo.z } else { hi.z },
            ) - c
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
            how: Provenance::Estimated {
                reason: "PICTURE".into(),
            },
        },
        material: PhysMaterial {
            name: "wood".into(),
            density: 600.0,
            friction: 0.6,
            restitution: 0.2,
            how: Provenance::Estimated {
                reason: "PICTURE".into(),
            },
        },
        notes: vec![],
    }
}

/// Map a planned frame (rotations of the mapped joints in their rest frames, root motion on
/// the root joint) onto the figure's full skeleton; unmapped bones stay at rest.
fn skin_pose(
    f: &Figure,
    ch: &forma_world::skeleton::Character,
    fr: &forma_world::skeleton::PoseFrame,
) -> SkinPose {
    let mut p = SkinPose::rest(f.skeleton.bones.len());
    let fq = |q: Quat| FQuat {
        w: q.w,
        x: q.x,
        y: q.y,
        z: q.z,
    };
    let fv = |v: V3| FV3::new(v.x, v.y, v.z);
    let root = Xform::new(fq(fr.root.rotation), fv(fr.root.translation));
    let mut root_shift = FV3::ZERO;
    for (j, joint) in ch.skeleton.joints.iter().enumerate() {
        let Some(b) = f.skeleton.index(&joint.name) else {
            continue;
        };
        let rr = f.skeleton.bones[b].rest.rot;
        let r = fq(fr.rot[j]);
        p.delta[b] = (rr * r * rr.conj()).normalize();
        let loc = fv(fr.loc[j]);
        if loc.length() > 0.0 {
            root_shift += rr.rotate(loc);
        }
    }
    p.root = root * Xform::new(FQuat::IDENTITY, root_shift);
    p
}
