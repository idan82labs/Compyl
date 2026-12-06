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

fn mesh_multi(name: &str, id: u32, pos: &[FV3], tris: &[[u32; 3]], tri_mat: Vec<u32>) -> FrameMesh {
    let mut m = mesh(name, id, pos, tris, 0);
    m.tri_material = Arc::new(tri_mat);
    m
}

fn look_mat(l: &forma_figure::features::Look) -> SurfaceMaterial {
    mat(&l.name, l.srgb, l.roughness as f32)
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
    render_with(
        meshes,
        vec![
            mat("skin", forma_figure::clothes::SKIN_SRGB, 0.45),
            mat("floor", [0.55, 0.55, 0.55], 0.8),
        ],
        cam,
        out,
        spp,
    );
}

fn render_with(
    meshes: Vec<FrameMesh>,
    materials: Vec<SurfaceMaterial>,
    cam: FilmCamera,
    out: &Path,
    spp: u32,
) {
    let scene = FrameScene {
        frame: 1,
        meshes,
        materials,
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

/// Hair ribbons (1.2 × the strand radius: with child strands the hair closes without
/// straw-wide ribbons) and their per-triangle shade buckets.
fn rib3(h: &forma_figure::hair::Hair) -> (Vec<FV3>, Vec<[u32; 3]>, Vec<u8>) {
    let (p, t) = forma_figure::hair::ribbons(h, 1.2);
    (p, t, forma_figure::hair::ribbon_shades(h))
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
    match std::env::args().nth(2).as_deref() {
        Some("dressed") => {
            dressed(&prep, &out);
            hair_styles(&prep, &out);
            return;
        }
        Some("people") => {
            dressed(&prep, &out);
            return;
        }
        Some("faces") => {
            faces(&prep, &out);
            expressions(&prep, &out);
            return;
        }
        Some("expressions") => {
            expressions(&prep, &out);
            return;
        }
        Some("grasp") => {
            grasps(&prep, &out);
            return;
        }
        Some("range") => {
            range(&prep, &out);
            return;
        }
        Some("hair") => {
            hair_styles(&prep, &out);
            return;
        }
        Some("list") => {
            // list <file> <tag>: each statement front and side.
            let file = std::env::args().nth(3).expect("statement file");
            let tag = std::env::args().nth(4).unwrap_or_else(|| "list".into());
            for (i, stmt) in fs::read_to_string(&file)
                .expect("read")
                .lines()
                .filter(|l| !l.trim().is_empty())
                .enumerate()
            {
                for view in ["front", "side"] {
                    match person_panel(
                        &prep,
                        stmt,
                        Posed::APose,
                        view,
                        1,
                        &out.join(format!("{tag}_{i:02}_{view}.png")),
                    ) {
                        Ok(line) => println!("{tag} {i} {view}: {line}"),
                        Err(e) => println!("{tag} {i} {view}: {stmt}: {e}"),
                    }
                }
            }
            return;
        }
        Some("twelve") => {
            twelve(&prep, &out);
            return;
        }
        _ => {}
    }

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

/// Skin regions, skin materials, and the eye and mouth parts (with their positions).
struct Extras {
    skin_looks: Vec<forma_figure::features::Look>,
    region: Vec<forma_figure::dermis::Region>,
    parts: Vec<(Vec<FV3>, forma_figure::features::Part)>,
}

fn extras(prep: &Prep, f: &Figure) -> Extras {
    use forma_figure::{dermis, features};
    let sk = dermis::SkinSpec::of(f);
    let (_, iris) = features::iris(f.spec.eyes.as_deref(), sk.melanin, f.spec.seed).expect("iris");
    let eyes = features::eyes(prep, f, iris).expect("eyes");
    let wet = features::wet_line(f, &eyes, 0.0025);
    let hs = forma_figure::hair::HairSpec::of(f).expect("hair");
    let scalp = forma_figure::hair::scalp_quads(f, &hs);
    let region = dermis::regions(f, &wet, &scalp);
    let mouth = features::mouth(prep, f).expect("mouth");
    Extras {
        skin_looks: sk.looks_with_hair(hs.srgb()),
        region,
        parts: vec![
            (eyes.mesh.pos.clone(), eyes),
            (mouth.mesh.pos.clone(), mouth),
        ],
    }
}

/// A dressed, haired figure as meshes and materials (skin 0, floor 1, then one per garment and
/// the hair); visible skin only.
fn dressed_meshes(
    f: &Figure,
    pos: &[FV3],
    garments: &[(Vec<FV3>, Vec<[u32; 3]>, [f64; 3], f64)],
    hair: &(Vec<FV3>, Vec<[u32; 3]>, Vec<u8>),
    hair_srgb: [f64; 3],
    hidden: &[bool],
    extras: &Extras,
    id0: u32,
    meshes: &mut Vec<FrameMesh>,
    mats: &mut Vec<SurfaceMaterial>,
) {
    // Skin: one material per region (appended after the scene's first two materials).
    let looks = &extras.skin_looks;
    let m0 = mats.len() as u32;
    mats.extend(looks.iter().map(look_mat));
    let mut t = Vec::new();
    let mut tm = Vec::new();
    for (qi, q) in f.quads.iter().enumerate() {
        if hidden[qi] {
            continue;
        }
        let r = forma_figure::dermis::Region::ALL
            .iter()
            .position(|x| *x == extras.region[qi])
            .unwrap_or(0) as u32;
        t.push([q[0], q[1], q[2]]);
        t.push([q[0], q[2], q[3]]);
        tm.push(m0 + r);
        tm.push(m0 + r);
    }
    meshes.push(mesh_multi("body", id0, pos, &t, tm));
    // Eyes and mouth: per-face materials; clear (transmissive) faces are skipped (the
    // engine's renderer has no transmission).
    for (k, (pp, part)) in extras.parts.iter().enumerate() {
        let m0 = mats.len() as u32;
        mats.extend(part.looks.iter().map(look_mat));
        let mut t = Vec::new();
        let mut tm = Vec::new();
        for (q, &m) in part.mesh.quads.iter().zip(&part.face_material) {
            if part.looks[m as usize].transmission > 0.5 {
                continue;
            }
            t.push([q[0], q[1], q[2]]);
            t.push([q[0], q[2], q[3]]);
            tm.push(m0 + m as u32);
            tm.push(m0 + m as u32);
        }
        meshes.push(mesh_multi(
            &format!("part{id0}_{k}"),
            id0 + 60 + k as u32,
            pp,
            &t,
            tm,
        ));
    }
    for (k, (p, tr, c, r)) in garments.iter().enumerate() {
        let m = mats.len() as u32;
        mats.push(mat(&format!("cloth{id0}_{k}"), *c, *r as f32));
        meshes.push(mesh(
            &format!("cloth{id0}_{k}"),
            id0 + 1 + k as u32,
            p,
            tr,
            m,
        ));
    }
    if !hair.1.is_empty() {
        // Three shades of the hair colour (per strand, ±15 %): hair is not one flat colour.
        let m = mats.len() as u32;
        for (k, x) in [0.85, 1.0, 1.15].iter().enumerate() {
            let c = hair_srgb.map(|v| (v * x).min(1.0));
            mats.push(mat(&format!("hair{id0}_{k}"), c, 0.35));
        }
        let tm: Vec<u32> = hair.2.iter().map(|&b| m + u32::from(b)).collect();
        meshes.push(mesh_multi(
            &format!("hair{id0}"),
            id0 + 40,
            &hair.0,
            &hair.1,
            tm,
        ));
    }
}

/// Slice 2 panels: clothed people with hair (front and three-quarter, 2× resolution), the
/// hair styles as head close-ups, and a clothed figure in deep poses.
fn dressed(prep: &Prep, out: &Path) {
    use forma_figure::garment;
    use forma_figure::hair::{self, HairSpec};
    let people = [
        (
            "female age=29 height=1.66m seed=201",
            "jeans, t-shirt, sneakers",
            "long brown",
        ),
        (
            "male age=41 height=1.80m seed=202",
            "shirt, trousers, jacket, shoes",
            "short dark_brown short_beard",
        ),
        (
            "female age=52 height=1.62m mass=74kg seed=203",
            "dress, shoes",
            "bob auburn",
        ),
        (
            "male age=24 height=1.76m build=athletic seed=204",
            "t-shirt, shorts, sneakers",
            "short_curly black",
        ),
        (
            "female age=35 height=1.71m seed=205",
            "long-sleeve shirt, skirt, shoes",
            "ponytail blonde",
        ),
        (
            "male age=67 height=1.72m mass=88kg seed=206",
            "shirt, trousers, shoes",
            "short grey stubble",
        ),
    ];
    let base = [0.0f64];
    let _ = base;
    for (i, (stmt, wear, hw)) in people.iter().enumerate() {
        let full = format!("{stmt} wearing=\"{wear}\" hair=\"{hw}\"");
        let spec = FigureSpec::parse(&full).expect("spec");
        let f = forma_figure::build(prep, &spec).expect("build");
        let worn = garment::dress(&f, &spec.outfit()).expect("dress");
        let mut hidden = vec![false; f.quads.len()];
        for w in &worn {
            for &q in &w.drape.hides {
                hidden[q as usize] = true;
            }
        }
        let hs = HairSpec::of(&f).expect("hair");
        let hr = hair::generate(&f, &hs).expect("hair");
        let rib = rib3(&hr);
        let ex = extras(prep, &f);
        let gs: Vec<_> = worn
            .iter()
            .map(|w| {
                (
                    w.mesh.pos.clone(),
                    w.mesh.tris(),
                    w.drape.fabric.srgb,
                    w.drape.fabric.roughness,
                )
            })
            .collect();
        let h = f.anthro.stature;
        for (view, eye, w, hgt) in [
            ("front", V3::new(0.0, -5.5, 0.55 * h), 520, 1040),
            ("threequarter", V3::new(3.2, -4.4, 0.62 * h), 520, 1040),
            ("head", V3::new(0.35, -0.75, h - 0.08), 520, 520),
        ] {
            let mut meshes = Vec::new();
            let mut mats = vec![
                mat("skin", forma_figure::clothes::SKIN_SRGB, 0.45),
                mat("floor", [0.55, 0.55, 0.55], 0.8),
            ];
            dressed_meshes(
                &f,
                &f.positions,
                &gs,
                &rib,
                hs.srgb(),
                &hidden,
                &ex,
                1,
                &mut meshes,
                &mut mats,
            );
            meshes.push(floor(99, 3.0, 0.0));
            let (tgt, lens) = if view == "head" {
                (V3::new(0.0, 0.0, h - 0.11), 50.0)
            } else {
                (V3::new(0.0, 0.0, 0.5 * h), 50.0)
            };
            render_with(
                meshes,
                mats,
                cam(eye, tgt, w, hgt, lens),
                &out.join(format!("dressed_{i}_{view}.png")),
                64,
            );
        }
        println!(
            "dressed {i}: {full} | garments {} | hair {} strands {:?}",
            worn.len(),
            hr.strands.len(),
            hs.style
        );
    }
}

/// The hair styles on one head, front and back.
fn hair_styles(prep: &Prep, out: &Path) {
    use forma_figure::hair::{self, HairSpec, Style};
    let f = forma_figure::build(
        prep,
        &FigureSpec::parse("female age=30 height=1.68m seed=210").expect("spec"),
    )
    .expect("build");
    let h = f.anthro.stature;
    let ex = extras(prep, &f);
    let mut cols = [
        (0.82, 0.12),
        (0.28, 0.25),
        (0.66, 0.62),
        (0.95, 0.05),
        (0.48, 0.25),
        (0.18, 0.02),
    ]
    .into_iter()
    .cycle();
    for st in Style::ALL {
        let mut hs = HairSpec::new(st, 5);
        let (m, r) = cols.next().unwrap_or((0.8, 0.1));
        hs.melanin = m;
        hs.redness = r;
        let hr = hair::generate(&f, &hs).expect("hair");
        let rib = rib3(&hr);
        for (view, eye) in [
            ("front", V3::new(0.25, -0.8, h - 0.06)),
            ("back", V3::new(-0.45, 0.7, h - 0.04)),
        ] {
            let mut meshes = Vec::new();
            let mut mats = vec![
                mat("skin", forma_figure::clothes::SKIN_SRGB, 0.45),
                mat("floor", [0.55, 0.55, 0.55], 0.8),
            ];
            let hidden = vec![false; f.quads.len()];
            dressed_meshes(
                &f,
                &f.positions,
                &[],
                &rib,
                hs.srgb(),
                &hidden,
                &ex,
                1,
                &mut meshes,
                &mut mats,
            );
            render_with(
                meshes,
                mats,
                cam(eye, V3::new(0.0, 0.0, h - 0.14), 400, 400, 50.0),
                &out.join(format!("hair_{}_{view}.png", st.word())),
                48,
            );
        }
    }
    println!("hair styles: {}", Style::ALL.len());
}

/// Head close-ups over the skin tones (eyes, lips, wet line, hair), front and side.
fn faces(prep: &Prep, out: &Path) {
    use forma_figure::hair::{self, HairSpec};
    let people = [
        "female age=26 skin=very_light eyes=blue hair=\"long red\" seed=301",
        "male age=33 skin=light eyes=green hair=\"short light_brown stubble\" seed=302",
        "female age=45 skin=medium eyes=hazel hair=\"bob dark_brown\" seed=303",
        "male age=29 skin=olive eyes=brown hair=\"buzz black\" seed=304",
        "female age=38 skin=brown eyes=dark_brown hair=\"afro black\" seed=305",
        "male age=58 skin=very_dark eyes=dark_brown hair=\"short grey short_beard\" seed=306",
    ];
    for (i, stmt) in people.iter().enumerate() {
        let f = forma_figure::build(prep, &FigureSpec::parse(stmt).expect("spec")).expect("build");
        let hs = HairSpec::of(&f).expect("hair");
        let hr = hair::generate(&f, &hs).expect("hair");
        let rib = rib3(&hr);
        let ex = extras(prep, &f);
        let hidden = vec![false; f.quads.len()];
        let h = f.anthro.stature;
        for (view, eye) in [
            ("front", V3::new(0.12, -0.62, h - 0.09)),
            ("side", V3::new(0.6, -0.25, h - 0.08)),
        ] {
            let mut meshes = Vec::new();
            let mut mats = vec![
                mat("skin", forma_figure::clothes::SKIN_SRGB, 0.45),
                mat("floor", [0.55, 0.55, 0.55], 0.8),
            ];
            dressed_meshes(
                &f,
                &f.positions,
                &[],
                &rib,
                hs.srgb(),
                &hidden,
                &ex,
                1,
                &mut meshes,
                &mut mats,
            );
            render_with(
                meshes,
                mats,
                cam(eye, V3::new(0.0, -0.02, h - 0.12), 520, 520, 85.0),
                &out.join(format!("face_{i}_{view}.png")),
                64,
            );
        }
        println!("face {i}: {stmt}");
    }
}

/// The expressions and two gazes on two faces, skinned (body, eyes, mouth, hair follow the
/// head and eye bones).
fn expressions(prep: &Prep, out: &Path) {
    use forma_figure::face::{self, Expression};
    use forma_figure::hair::{self, HairSpec};
    for (k, stmt) in [
        "female age=31 skin=light eyes=green hair=\"ponytail auburn\" seed=311",
        "male age=44 skin=brown eyes=brown hair=\"buzz black\" seed=312",
    ]
    .iter()
    .enumerate()
    {
        let f = forma_figure::build(prep, &FigureSpec::parse(stmt).expect("spec")).expect("build");
        let hs = HairSpec::of(&f).expect("hair");
        let hr = hair::generate(&f, &hs).expect("hair");
        let rib = rib3(&hr);
        let ex0 = extras(prep, &f);
        let hidden = vec![false; f.quads.len()];
        let h = f.anthro.stature;
        let mut cases: Vec<(String, Vec<(Expression, f64)>, (f64, f64))> = Expression::ALL
            .iter()
            .map(|e| (e.word().to_string(), vec![(*e, 1.0)], (0.0, 0.0)))
            .collect();
        cases.push(("gaze_left".into(), vec![], (30.0, 0.0)));
        cases.push(("gaze_up".into(), vec![], (0.0, 20.0)));
        for (name, mix, gaze) in cases {
            let pose = face::expression_pose(&f, &mix, gaze);
            let mats = skin::matrices(&f.skeleton, &pose);
            let p = skin::dqs(&f.positions, &f.weights, &mats);
            let parts: Vec<_> = ex0
                .parts
                .iter()
                .map(|(_, part)| {
                    (
                        skin::dqs(&part.mesh.pos, &part.mesh.weights, &mats),
                        part.clone(),
                    )
                })
                .collect();
            let ex = Extras {
                skin_looks: ex0.skin_looks.clone(),
                region: ex0.region.clone(),
                parts,
            };
            let mut meshes = Vec::new();
            let mut mats_r = vec![
                mat("skin", forma_figure::clothes::SKIN_SRGB, 0.45),
                mat("floor", [0.55, 0.55, 0.55], 0.8),
            ];
            dressed_meshes(
                &f,
                &p,
                &[],
                &rib,
                hs.srgb(),
                &hidden,
                &ex,
                1,
                &mut meshes,
                &mut mats_r,
            );
            render_with(
                meshes,
                mats_r,
                cam(
                    V3::new(0.1, -0.6, h - 0.1),
                    V3::new(0.0, -0.02, h - 0.13),
                    400,
                    400,
                    85.0,
                ),
                &out.join(format!("expr_{k}_{name}.png")),
                48,
            );
        }
        println!("expressions {k}: {stmt}");
    }
}

/// Triangle mesh of a grasp shape in armature space.
fn shape_mesh(g: &forma_figure::grasp::Grasp) -> (Vec<FV3>, Vec<[u32; 3]>) {
    use forma_figure::grasp::Shape;
    let mut p = Vec::new();
    let mut t = Vec::new();
    let tf = |q: FV3| g.object_pos + g.object_rot.rotate(q);
    match g.shape {
        Shape::Sphere { radius } => {
            let (nu, nv) = (32u32, 16u32);
            for j in 0..=nv {
                let th = std::f64::consts::PI * j as f64 / nv as f64;
                for i in 0..nu {
                    let ph = std::f64::consts::TAU * i as f64 / nu as f64;
                    p.push(tf(FV3::new(
                        th.sin() * ph.cos(),
                        th.sin() * ph.sin(),
                        th.cos(),
                    ) * radius));
                }
            }
            for j in 0..nv {
                for i in 0..nu {
                    let a = j * nu + i;
                    let b = j * nu + (i + 1) % nu;
                    t.push([a, b, b + nu]);
                    t.push([a, b + nu, a + nu]);
                }
            }
        }
        Shape::Cylinder { radius, length } => {
            let n = 32u32;
            for e in [-0.5, 0.5] {
                for i in 0..n {
                    let ph = std::f64::consts::TAU * i as f64 / n as f64;
                    p.push(tf(FV3::new(
                        e * length,
                        radius * ph.cos(),
                        radius * ph.sin(),
                    )));
                }
            }
            for i in 0..n {
                let j = (i + 1) % n;
                t.push([i, j, j + n]);
                t.push([i, j + n, i + n]);
            }
        }
        Shape::Box { half } => {
            for k in 0..8 {
                p.push(tf(FV3::new(
                    if k & 1 == 0 { -half[0] } else { half[0] },
                    if k & 2 == 0 { -half[1] } else { half[1] },
                    if k & 4 == 0 { -half[2] } else { half[2] },
                )));
            }
            for q in [
                [0, 2, 3, 1],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [2, 6, 7, 3],
                [0, 4, 6, 2],
                [1, 3, 7, 5],
            ] {
                t.push([q[0], q[1], q[2]]);
                t.push([q[0], q[2], q[3]]);
            }
        }
    }
    (p, t)
}

/// Grasps of the three shapes, hand close-ups from two sides.
fn grasps(prep: &Prep, out: &Path) {
    use forma_figure::grasp::{self, Shape};
    let f = forma_figure::build(
        prep,
        &FigureSpec::parse("male age=40 height=1.85m seed=52").expect("spec"),
    )
    .expect("build");
    let t = tris(&f);
    for (name, s) in [
        (
            "cyl20",
            Shape::Cylinder {
                radius: 0.02,
                length: 0.14,
            },
        ),
        (
            "cyl35",
            Shape::Cylinder {
                radius: 0.035,
                length: 0.22,
            },
        ),
        (
            "box",
            Shape::Box {
                half: [0.03, 0.05, 0.015],
            },
        ),
        ("sphere", Shape::Sphere { radius: 0.04 }),
    ] {
        let g = grasp::grasp(&f, s, "L").expect("grasp");
        let pose = g.pose(&f);
        let mats = skin::matrices(&f.skeleton, &pose);
        let p = skin::dqs(&f.positions, &f.weights, &mats);
        let (sp, st) = shape_mesh(&g);
        let c = g.object_pos;
        let tg = V3::new(c.x, c.y, c.z);
        for (view, d) in [
            ("a", V3::new(0.25, -0.3, 0.1)),
            ("b", V3::new(-0.3, -0.05, -0.25)),
        ] {
            render_with(
                vec![mesh("body", 1, &p, &t, 0), mesh("obj", 2, &sp, &st, 2)],
                vec![
                    mat("skin", forma_figure::clothes::SKIN_SRGB, 0.45),
                    mat("floor", [0.55, 0.55, 0.55], 0.8),
                    mat("object", [0.2, 0.45, 0.8], 0.4),
                ],
                cam(tg + d, tg, 360, 360, 50.0),
                &out.join(format!("grasp_{name}_{view}.png")),
                24,
            );
        }
        println!(
            "grasp {name}: pen {:.2} mm touching {:?}",
            g.penetration * 1e3,
            g.touching
        );
    }
}

/// The range of people side by side: children, thin and very heavy adults, an elderly stance,
/// a limb difference, and the non-human biped; dressed and haired by default.
fn range(prep: &Prep, out: &Path) {
    use forma_figure::bvh::Bvh;
    use forma_figure::garment;
    use forma_figure::hair;
    use forma_figure::person::Person;
    let people = [
        "female age=2 seed=401",
        "male age=6 seed=402",
        "female age=11 seed=403",
        "male age=15 seed=404",
        "female height=1.68m mass=46kg seed=405",
        "male height=1.75m mass=140kg seed=406",
        "female age=82 seed=407 hair=\"bun grey\"",
        "male age=35 limb=below_elbow_left wearing=\"t-shirt, shorts, sneakers\" seed=408",
    ];
    let mut meshes = Vec::new();
    let mut mats = vec![
        mat("skin", forma_figure::clothes::SKIN_SRGB, 0.45),
        mat("floor", [0.55, 0.55, 0.55], 0.8),
    ];
    let mut x = 0.0;
    let gap = 0.75;
    for (i, stmt) in people.iter().enumerate() {
        let p = Person::make(prep, &FigureSpec::parse(stmt).expect("spec")).expect("person");
        let f = &p.figure;
        let pose = forma_figure::posture::stance(f);
        let m = skin::matrices(&f.skeleton, &pose);
        let sp = skin::dqs(&f.positions, &f.weights, &m);
        let dfm_tris = f.tris();
        let nb = forma_figure::contact::neighbours(sp.len(), &dfm_tris);
        let sn = garment::smooth_normals(&sp, &dfm_tris, &nb);
        let body = Bvh::new(&sp, &dfm_tris);
        let shift = FV3::new(x, 0.0, 0.0);
        let mv = |v: &[FV3]| v.iter().map(|q| *q + shift).collect::<Vec<_>>();
        let gs: Vec<_> = p
            .worn
            .iter()
            .map(|w| {
                (
                    mv(&garment::pose(w, &m, &sp, &sn, &body)),
                    w.mesh.tris(),
                    w.drape.fabric.srgb,
                    w.drape.fabric.roughness,
                )
            })
            .collect();
        let (hp, ht, hs3) = rib3(&p.hair);
        let head = f.skeleton.index("head").unwrap_or(0);
        let hp: Vec<FV3> = hp.iter().map(|q| m[head].apply(*q) + shift).collect();
        let parts: Vec<_> = [&p.eyes, &p.mouth]
            .iter()
            .map(|part| {
                (
                    mv(&skin::dqs(&part.mesh.pos, &part.mesh.weights, &m)),
                    (*part).clone(),
                )
            })
            .collect();
        let ex = Extras {
            skin_looks: p.skin_looks(),
            region: p.regions.clone(),
            parts,
        };
        dressed_meshes(
            f,
            &mv(&sp),
            &gs,
            &(hp, ht, hs3),
            p.hair_spec.srgb(),
            &p.hidden,
            &ex,
            1 + 100 * i as u32,
            &mut meshes,
            &mut mats,
        );
        println!(
            "range {i}: {stmt}: {:.2} m {:.1} kg",
            f.anthro.stature, f.anthro.mass
        );
        x += gap + 0.25 * (f.anthro.mass / 70.0);
    }
    // The ratite.
    let c = forma_figure::creature::ratite(2.1, 105.0).expect("ratite");
    let shift = FV3::new(x + 0.4, 0.0, 0.0);
    let cp: Vec<FV3> = c.positions.iter().map(|q| *q + shift).collect();
    let ct: Vec<[u32; 3]> = c
        .quads
        .iter()
        .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
        .collect();
    let cm = mats.len() as u32;
    mats.push(mat("ratite", [0.32, 0.27, 0.22], 0.7));
    meshes.push(mesh("ratite", 9000, &cp, &ct, cm));
    let w = x + 0.8;
    meshes.push(floor(9999, (w as f32) + 2.0, (w / 2.0) as f32));
    render_with(
        meshes,
        mats,
        cam(
            V3::new(w / 2.0, -11.0, 1.3),
            V3::new(w / 2.0, 0.0, 1.0),
            2400,
            720,
            40.0,
        ),
        &out.join("range.png"),
        64,
    );
}

/// Poses for the comparison panels.
#[derive(Clone, Copy, PartialEq)]
enum Posed {
    APose,
    Walk,
    Seated,
    Smile,
}

/// Rotation of the left bone of a standard motion and its mirror on the right bone.
fn both(f: &Figure, m: Motion, left: f64, right: f64, p: &mut SkinPose) {
    let l = quality::pose_for(f, m, left);
    let r = quality::pose_for(f, m, right);
    for (i, b) in f.skeleton.bones.iter().enumerate() {
        if l.delta[i].angle() > 1e-9 {
            p.delta[i] = l.delta[i];
        }
        if r.delta[i].angle() > 1e-9 {
            if let Some(j) = f.skeleton.index(&b.name.replace(".L", ".R")) {
                let q = r.delta[i];
                // Mirror across the sagittal plane: an axial vector (x, y, z) → (x, −y, −z).
                p.delta[j] = FQuat {
                    w: q.w,
                    x: q.x,
                    y: -q.y,
                    z: -q.z,
                };
            }
        }
    }
}

fn pose_of(f: &Figure, k: Posed) -> SkinPose {
    let mut p = SkinPose::rest(f.skeleton.bones.len());
    match k {
        // Standing: relaxed hands, and the age's posture.
        Posed::APose => p = forma_figure::posture::stance(f),
        Posed::Smile => {
            p = forma_figure::face::expression_pose(
                f,
                &[(forma_figure::face::Expression::Smile, 1.0)],
                (0.0, 0.0),
            );
        }
        Posed::Walk => {
            // Mid-stride: left leg forward, right leg behind with the knee bending; arms
            // hanging and swinging opposite.
            p = forma_figure::posture::stance(f);
            both(f, Motion::HipFlexion, 22.0, -12.0, &mut p);
            both(f, Motion::KneeFlexion, 6.0, 28.0, &mut p);
            both(f, Motion::ShoulderAbduction, 8.0, 8.0, &mut p);
            both(f, Motion::ElbowFlexion, 15.0, 25.0, &mut p);
        }
        Posed::Seated => {
            p = forma_figure::posture::stance(f);
            both(f, Motion::HipFlexion, 88.0, 88.0, &mut p);
            both(f, Motion::KneeFlexion, 88.0, 88.0, &mut p);
            both(f, Motion::ShoulderAbduction, 8.0, 8.0, &mut p);
            both(f, Motion::ElbowFlexion, 40.0, 40.0, &mut p);
        }
    }
    p
}

/// One person (garments, hair, eyes, mouth) in a pose and a view; returns a one-line summary.
fn person_panel(
    prep: &Prep,
    stmt: &str,
    k: Posed,
    view: &str,
    scale: u32,
    out: &Path,
) -> Result<String, String> {
    use forma_figure::bvh::Bvh;
    use forma_figure::garment;
    use forma_figure::hair;
    use forma_figure::person::Person;
    let p = Person::make(prep, &FigureSpec::parse(stmt).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    let f = &p.figure;
    let pose = pose_of(f, k);
    let m = skin::matrices(&f.skeleton, &pose);
    let d = quality::Deformer::new(f);
    let hip = f
        .skeleton
        .bone("upperleg01.L")
        .map_or(FV3::ZERO, |b| b.head);
    let mut sp = if k == Posed::APose || k == Posed::Smile {
        skin::dqs(&f.positions, &f.weights, &m)
    } else {
        d.deform(&pose, Method::Contact, hip)
    };
    // Feet on the floor (seated: on the floor in front of a seat).
    let lift = sp.iter().map(|q| q.z).fold(f64::INFINITY, f64::min);
    for q in &mut sp {
        q.z -= lift;
    }
    let shift = FV3::new(0.0, 0.0, -lift);
    let dfm_tris = f.tris();
    let nb = forma_figure::contact::neighbours(sp.len(), &dfm_tris);
    let sn = garment::smooth_normals(&sp, &dfm_tris, &nb);
    let body = Bvh::new(&sp, &dfm_tris);
    let mv = |v: &[FV3]| v.iter().map(|q| *q + shift).collect::<Vec<_>>();
    let unlift = |v: &[FV3]| v.iter().map(|q| *q - shift).collect::<Vec<_>>();
    let sp_world = unlift(&sp);
    let gs: Vec<_> = p
        .worn
        .iter()
        .map(|w| {
            (
                mv(&garment::pose(
                    w,
                    &m,
                    &sp_world,
                    &sn,
                    &Bvh::new(&sp_world, &dfm_tris),
                )),
                w.mesh.tris(),
                w.drape.fabric.srgb,
                w.drape.fabric.roughness,
            )
        })
        .collect();
    let _ = body;
    let (hp, ht, hs3) = rib3(&p.hair);
    let head = f.skeleton.index("head").unwrap_or(0);
    let hp: Vec<FV3> = hp.iter().map(|q| m[head].apply(*q) + shift).collect();
    let parts: Vec<_> = [&p.eyes, &p.mouth]
        .iter()
        .map(|part| {
            (
                mv(&skin::dqs(&part.mesh.pos, &part.mesh.weights, &m)),
                (*part).clone(),
            )
        })
        .collect();
    let ex = Extras {
        skin_looks: p.skin_looks(),
        region: p.regions.clone(),
        parts,
    };
    let mut meshes = Vec::new();
    let mut mats = vec![
        mat("skin", forma_figure::clothes::SKIN_SRGB, 0.45),
        mat("floor", [0.55, 0.55, 0.55], 0.8),
    ];
    dressed_meshes(
        f,
        &sp,
        &gs,
        &(hp, ht, hs3),
        p.hair_spec.srgb(),
        &p.hidden,
        &ex,
        1,
        &mut meshes,
        &mut mats,
    );
    meshes.push(floor(99, 3.0, 0.0));
    let h = f.anthro.stature;
    if k == Posed::Seated {
        // A plain seat under the thighs, its top just below the posed buttocks.
        let seat_top = sp
            .iter()
            .zip(&f.positions)
            .filter(|(_, r)| r.z > 0.4 * h && r.z < 0.55 * h)
            .map(|(q, _)| q.z)
            .fold(f64::INFINITY, f64::min);
        let (sx, sy, sz) = (0.24, 0.22, (seat_top - 0.005).max(0.1) / 2.0);
        let c = FV3::new(0.0, 0.08, sz);
        let corners: Vec<FV3> = (0..8)
            .map(|i| {
                FV3::new(
                    c.x + if i & 1 == 1 { sx } else { -sx },
                    c.y + if i & 2 == 2 { sy } else { -sy },
                    c.z + if i & 4 == 4 { sz } else { -sz },
                )
            })
            .collect();
        let q = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let t: Vec<[u32; 3]> = q
            .iter()
            .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
            .collect();
        let mi = mats.len() as u32;
        mats.push(mat("seat", [0.36, 0.25, 0.16], 0.6));
        meshes.push(mesh("seat", 98, &corners, &t, mi));
    }
    let top = sp.iter().map(|q| q.z).fold(f64::NEG_INFINITY, f64::max);
    let (eye, tgt, w, hh, lens) = match (k, view) {
        (Posed::Smile, _) => (
            V3::new(0.0, -0.62, top - 0.11),
            V3::new(0.0, 0.0, top - 0.12),
            520,
            520,
            60.0,
        ),
        (_, "side") => (
            V3::new(5.5, -0.2, 0.5 * top + 0.05),
            V3::new(0.0, 0.0, 0.5 * top),
            300,
            600,
            85.0,
        ),
        (_, "threequarter") => (
            V3::new(3.6, -4.2, 0.55 * top),
            V3::new(0.0, 0.0, 0.5 * top),
            300,
            600,
            75.0,
        ),
        _ => (
            V3::new(0.0, -5.5, 0.5 * top + 0.05),
            V3::new(0.0, 0.0, 0.5 * top),
            300,
            600,
            85.0,
        ),
    };
    render_with(
        meshes,
        mats,
        cam(eye, tgt, w * scale, hh * scale, lens),
        out,
        48,
    );
    Ok(format!("{stmt}: {:.2} m {:.1} kg", h, f.anthro.mass))
}

/// The same twelve people for the comparison: four skin tones × three builds, both sexes, two
/// ages; A-pose front and side, walking mid-stride, seated, and a smiling head close-up, at 2×.
fn twelve(prep: &Prep, out: &Path) {
    let tones = ["light", "olive", "brown", "very_dark"];
    let builds = [
        ("slim", "jeans, t-shirt, sneakers"),
        ("average", "shirt, trousers, shoes"),
        ("heavy", "long-sleeve shirt, skirt, shoes"),
    ];
    let mut k = 0;
    let mut list = String::new();
    for (ti, tone) in tones.iter().enumerate() {
        for (bi, (build, wear)) in builds.iter().enumerate() {
            let sex = if (ti + bi) % 2 == 0 { "female" } else { "male" };
            let age = if (ti * 3 + bi) % 4 < 2 { 28 } else { 61 };
            let wear = if sex == "male" && wear.contains("skirt") {
                "long-sleeve shirt, trousers, shoes"
            } else {
                wear
            };
            let stmt = format!(
                "{sex} age={age} build={build} skin={tone} wearing=\"{wear}\" seed={}",
                700 + k
            );
            list.push_str(&stmt);
            list.push('\n');
            for (pk, view, name) in [
                (Posed::APose, "front", "front"),
                (Posed::APose, "side", "side"),
                (Posed::Walk, "threequarter", "walk"),
                (Posed::Seated, "threequarter", "seated"),
                (Posed::Smile, "front", "smile"),
            ] {
                match person_panel(
                    prep,
                    &stmt,
                    pk,
                    view,
                    2,
                    &out.join(format!("twelve_{k:02}_{name}.png")),
                ) {
                    Ok(l) => println!("twelve {k} {name}: {l}"),
                    Err(e) => println!("twelve {k} {name}: {stmt}: {e}"),
                }
            }
            k += 1;
        }
    }
    fs::write(out.join("twelve.txt"), list).expect("list");
}
