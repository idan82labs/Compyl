//! World-Bench physics referee (tracks T1, T2, T3): scene generator and engine runner.
//!
//! Every scene is generated procedurally from `(suite, seed[, variant])` using only shapes
//! that MuJoCo can represent exactly (boxes, spheres, capsules). The engine is run on the
//! scene and one JSON document per scene is written per line to `--out`. The document holds
//! the full scene description (every body: shape, pose, mass, COM, inertia, friction,
//! restitution, kind; gravity; step) and the engine's answer (poses, verdicts, margins,
//! provenance, wall time). The Python referee in `bench/world/physics/` reads that file,
//! rebuilds the same scene in the reference and compares. Nothing in here judges the
//! engine; analytic values and outcome classes are computed on the Python side.
//!
//! ```text
//! cargo run --release -p forma-world --example bench_physics -- t1 --out t1.jsonl
//! cargo run --release -p forma-world --example bench_physics -- t2 --out t2.jsonl
//! cargo run --release -p forma-world --example bench_physics -- t3mass --out t3a.jsonl
//! cargo run --release -p forma-world --example bench_physics -- t3stab --out t3b.jsonl
//! cargo run --release -p forma-world --example bench_physics -- t3prov --out t3c.jsonl
//! ```

use std::error::Error;
use std::f64::consts::PI;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::sync::Arc;
use std::time::Instant;

use serde_json::{json, Value};

use forma_world::math::{Pose, Quat, M3, V3};
use forma_world::oracle::dynamic::{stable_with, StableOptions};
use forma_world::oracle::statics::{analyze, StaticParams};
use forma_world::oracle::{self, stable_static};
use forma_world::rng::Rng;
use forma_world::sim::{simulate, InitialVelocity, SimOptions, SimProfile};
use forma_world::types::{
    Body, BodyKind, ColliderShape, Finding, MassProps, PhysMaterial, Provenance, Trajectory,
    TriMeshData, World, WorldRules,
};
use forma_world::world::mass::{check_mesh, mass_properties};
use forma_world::world::{box_mesh, finalize_body, BodySpec, BuildParams};

type Res<T> = Result<T, Box<dyn Error>>;

const G_MOON: f64 = 1.62;

// ------------------------------------------------------------------ small helpers

fn v3j(v: V3) -> Value {
    json!([v.x, v.y, v.z])
}

fn m3j(m: M3) -> Value {
    let c = m.to_cols_array_2d();
    json!([
        [c[0][0], c[1][0], c[2][0]],
        [c[0][1], c[1][1], c[2][1]],
        [c[0][2], c[1][2], c[2][2]]
    ])
}

fn posej(p: &Pose) -> Value {
    let q = p.rotation;
    json!({"p": v3j(p.translation), "q": [q.w, q.x, q.y, q.z]})
}

/// Rotation by `ang` about `axis` (portable trig).
fn qaa(axis: V3, ang: f64) -> Quat {
    let a = axis.normalize();
    let s = libm::sin(0.5 * ang);
    Quat::from_xyzw(a.x * s, a.y * s, a.z * s, libm::cos(0.5 * ang)).normalize()
}

fn kind_tag(k: BodyKind) -> &'static str {
    match k {
        BodyKind::Static => "static",
        BodyKind::Dynamic => "dynamic",
        BodyKind::Kinematic => "kinematic",
    }
}

fn prov_json(p: &Provenance) -> Value {
    match p {
        Provenance::Exact => json!({"tag": "exact"}),
        Provenance::Simulated { seed, dt } => json!({"tag": "simulated", "seed": seed, "dt": dt}),
        Provenance::Estimated { reason } => json!({"tag": "estimated", "reason": reason}),
    }
}

fn collider_json(c: &ColliderShape) -> Value {
    match c {
        ColliderShape::Box { half } => json!({"type": "box", "half": v3j(*half)}),
        ColliderShape::Sphere { r } => json!({"type": "sphere", "r": r}),
        ColliderShape::Capsule {
            half_height,
            r,
            axis,
        } => json!({"type": "capsule", "half_height": half_height, "r": r, "axis": v3j(*axis)}),
        ColliderShape::Convex { points } => json!({"type": "convex", "n": points.len()}),
        ColliderShape::TriMesh => json!({"type": "trimesh"}),
        ColliderShape::Compound(parts) => json!({
            "type": "compound",
            "parts": parts.iter().map(|(p, s)| json!({"pose": posej(p), "shape": collider_json(s)})).collect::<Vec<_>>()
        }),
    }
}

fn finding_json(f: &Finding) -> Value {
    json!({
        "code": f.code,
        "severity": format!("{:?}", f.severity).to_lowercase(),
        "subject": f.subject,
        "value": f.value,
        "limit": f.limit,
        "unit": f.unit,
        "message": f.message,
        "how": prov_json(&f.how),
    })
}

fn profile_json(p: &SimProfile) -> Value {
    json!({
        "name": p.name, "dt": p.dt, "substeps": p.substeps, "h": p.h(),
        "contact_hz": p.contact_hz, "static_contact_hz": p.static_contact_hz,
        "can_sleep": p.can_sleep, "gyroscopic": p.gyroscopic, "label": p.label(),
    })
}

fn rules(g: V3, seed: u64) -> WorldRules {
    WorldRules {
        gravity: g,
        seed,
        ..WorldRules::default()
    }
}

fn earth() -> V3 {
    V3::new(0.0, 0.0, -forma_world::math::G_EARTH)
}

fn moon() -> V3 {
    V3::new(0.0, 0.0, -G_MOON)
}

/// Uniformly random rotation (Shoemake).
fn random_quat(r: &mut Rng) -> Quat {
    let (u1, u2, u3) = (r.uniform(), r.uniform(), r.uniform());
    let a = (1.0 - u1).sqrt();
    let b = u1.sqrt();
    Quat::from_xyzw(
        a * libm::sin(2.0 * PI * u2),
        a * libm::cos(2.0 * PI * u2),
        b * libm::sin(2.0 * PI * u3),
        b * libm::cos(2.0 * PI * u3),
    )
    .normalize()
}

fn random_axis(r: &mut Rng) -> V3 {
    loop {
        let v = V3::new(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0));
        let l = v.length();
        if l > 0.1 && l <= 1.0 {
            return v / l;
        }
    }
}

// ------------------------------------------------------------------ bodies

/// A body plus its exact primitive in the body frame (what the reference builds).
struct BodyDef {
    body: Body,
    shape: Value,
    built_via: &'static str,
}

/// Box through the production path (`finalize_body` on a closed box mesh). Static boxes get
/// the engine's static collider (`TriMesh`); dynamic boxes are detected as `Box` primitives.
#[expect(
    clippy::too_many_arguments,
    reason = "scene-builder helper; a parameter struct would only rename the same eight fields"
)]
fn make_box(
    name: &str,
    half: V3,
    pose: Pose,
    kind: BodyKind,
    mass: Option<f64>,
    mu: f64,
    e: f64,
    wr: &WorldRules,
) -> BodyDef {
    let spec = BodySpec {
        name: name.to_string(),
        mesh: box_mesh(half),
        pose,
        kind: Some(kind),
        mass,
        friction: Some(mu),
        restitution: Some(e),
        material: Some("wood".into()),
    };
    let body = finalize_body(spec, wr, &BuildParams::default());
    // finalize_body moves the frame origin to the COM; the box centre in the body frame:
    let centre = body.rest.inverse_transform_point(pose.translation);
    BodyDef {
        body,
        shape: json!({"type": "box", "half": v3j(half), "center": v3j(centre)}),
        built_via: "finalize_body",
    }
}

fn direct_material(mu: f64, e: f64, density: f64) -> PhysMaterial {
    PhysMaterial {
        name: "bench".into(),
        density,
        friction: mu,
        restitution: e,
        how: Provenance::Exact,
    }
}

/// Solid sphere with closed-form mass properties (the contract's primitive collider).
fn make_sphere(name: &str, r: f64, mass: f64, pose: Pose, mu: f64, e: f64) -> BodyDef {
    let vol = 4.0 / 3.0 * PI * r * r * r;
    let body = Body {
        name: name.into(),
        kind: BodyKind::Dynamic,
        mesh: Arc::new(TriMeshData::default()),
        rest: pose,
        collider: ColliderShape::Sphere { r },
        mass: MassProps {
            mass,
            volume: vol,
            com_local: V3::ZERO,
            inertia_local: M3::from_diagonal(V3::splat(0.4 * mass * r * r)),
            how: Provenance::Exact,
        },
        material: direct_material(mu, e, mass / vol),
        notes: vec![],
    };
    BodyDef {
        body,
        shape: json!({"type": "sphere", "r": r, "center": [0.0, 0.0, 0.0]}),
        built_via: "direct",
    }
}

/// Solid capsule along local Z (core half length `hh`), closed-form inertia.
fn make_capsule(name: &str, r: f64, hh: f64, density: f64, pose: Pose, mu: f64, e: f64) -> BodyDef {
    let mc = density * PI * r * r * 2.0 * hh;
    let mh = density * 2.0 / 3.0 * PI * r * r * r;
    let mass = mc + 2.0 * mh;
    let i_axis = mc * r * r / 2.0 + 2.0 * (0.4 * mh * r * r);
    let d = hh + 3.0 * r / 8.0;
    let i_perp = mc * (r * r / 4.0 + hh * hh / 3.0) + 2.0 * mh * (83.0 / 320.0 * r * r + d * d);
    let body = Body {
        name: name.into(),
        kind: BodyKind::Dynamic,
        mesh: Arc::new(TriMeshData::default()),
        rest: pose,
        collider: ColliderShape::Capsule {
            half_height: hh,
            r,
            axis: V3::Z,
        },
        mass: MassProps {
            mass,
            volume: mass / density,
            com_local: V3::ZERO,
            inertia_local: M3::from_diagonal(V3::new(i_perp, i_perp, i_axis)),
            how: Provenance::Exact,
        },
        material: direct_material(mu, e, density),
        notes: vec![],
    };
    BodyDef {
        body,
        shape: json!({"type": "capsule", "r": r, "half_height": hh, "axis": [0.0, 0.0, 1.0], "center": [0.0, 0.0, 0.0]}),
        built_via: "direct",
    }
}

fn body_json(d: &BodyDef) -> Value {
    let b = &d.body;
    json!({
        "name": b.name,
        "kind": kind_tag(b.kind),
        "pose": posej(&b.rest),
        "shape": d.shape,
        "engine_collider": collider_json(&b.collider),
        "built_via": d.built_via,
        "mass": b.mass.mass,
        "volume": b.mass.volume,
        "com_local": v3j(b.mass.com_local),
        "inertia_local": m3j(b.mass.inertia_local),
        "mass_how": prov_json(&b.mass.how),
        "friction": b.material.friction,
        "restitution": b.material.restitution,
        "notes": b.notes,
    })
}

// ------------------------------------------------------------------ scenes

struct Scene {
    suite: &'static str,
    id: String,
    family: String,
    seed: u64,
    variant: u32,
    rules: WorldRules,
    defs: Vec<BodyDef>,
    duration: f64,
    fps: f64,
    profile: SimProfile,
    initial: Vec<InitialVelocity>,
    drives: Option<Trajectory>,
    meta: Value,
}

impl Scene {
    fn new(suite: &'static str, id: impl Into<String>, family: &str, rules: WorldRules) -> Self {
        Self {
            suite,
            id: id.into(),
            family: family.into(),
            seed: rules.seed,
            variant: 0,
            rules,
            defs: Vec::new(),
            duration: 8.0,
            fps: 10.0,
            profile: SimProfile::accurate(),
            initial: Vec::new(),
            drives: None,
            meta: json!({}),
        }
    }

    fn world(&self) -> World {
        World {
            rules: self.rules.clone(),
            bodies: self.defs.iter().map(|d| d.body.clone()).collect(),
            characters: Vec::new(),
            fps: 24.0,
            frame_start: 1,
        }
    }

    fn describe(&self) -> Value {
        json!({
            "suite": self.suite,
            "id": self.id,
            "family": self.family,
            "seed": self.seed,
            "variant": self.variant,
            "gravity": v3j(self.rules.gravity),
            "dt": self.profile.dt,
            "profile": profile_json(&self.profile),
            "duration": self.duration,
            "bodies": self.defs.iter().map(body_json).collect::<Vec<_>>(),
            "initial": self.initial.iter().map(|iv| json!({
                "body": iv.body, "linvel": v3j(iv.linvel), "angvel": v3j(iv.angvel)
            })).collect::<Vec<_>>(),
            "driven": self.drives.as_ref().map(|d| json!({
                "names": d.names, "fps": d.fps,
                "frames": d.frames.iter().map(|f| f.iter().map(posej).collect::<Vec<_>>()).collect::<Vec<_>>()
            })),
            "meta": self.meta,
        })
    }

    /// Runs `simulate` and returns the scene document with the engine's answer.
    fn run(&self) -> Res<Value> {
        let world = self.world();
        let opts = SimOptions {
            duration: self.duration,
            fps: self.fps,
            profile: self.profile.clone(),
            seed: self.seed,
            drives: self.drives.clone(),
            initial: self.initial.clone(),
            contact_events: false,
            ..SimOptions::default()
        };
        let t0 = Instant::now();
        let tr = simulate(&world, &opts)?;
        let wall_ms = t0.elapsed().as_secs_f64() * 1e3;
        let mut doc = self.describe();
        let last = tr.frames.last().ok_or("empty trajectory")?;
        let traj: serde_json::Map<String, Value> = tr
            .names
            .iter()
            .enumerate()
            .filter(|(i, _)| world.bodies[*i].kind != BodyKind::Static)
            .map(|(i, n)| {
                let p: Vec<Value> = tr.frames.iter().map(|f| v3j(f[i].translation)).collect();
                let q: Vec<Value> = tr
                    .frames
                    .iter()
                    .map(|f| {
                        let r = f[i].rotation;
                        json!([r.w, r.x, r.y, r.z])
                    })
                    .collect();
                (n.clone(), json!({"p": p, "q": q}))
            })
            .collect();
        doc["engine"] = json!({
            "final": tr.names.iter().zip(last).map(|(n, p)| json!({"name": n, "pose": posej(p)})).collect::<Vec<_>>(),
            "trajectory": {"fps": tr.fps, "bodies": traj},
            "provenance": tr.how.as_ref().map(prov_json),
            "wall_ms": wall_ms,
            "label": self.profile.label(),
        });
        Ok(doc)
    }

    /// Variant `v > 0`: jitter every dynamic body's pose (1 mm, 0.5° σ) and friction
    /// (log-normal σ 0.05). Used to locate scenes that sit near an outcome threshold.
    fn perturb(&mut self, v: u32) {
        if v == 0 {
            return;
        }
        self.variant = v;
        let mut r = Rng::stream(self.seed ^ 0x005E_ED0F_7E57, u64::from(v));
        for d in &mut self.defs {
            if d.body.kind != BodyKind::Dynamic {
                continue;
            }
            let dp = V3::new(r.normal(), r.normal(), r.normal()) * 0.001;
            let ax = random_axis(&mut r);
            let ang = r.normal() * 0.5f64.to_radians();
            let mu_f = libm::exp(0.05 * r.normal());
            d.body.rest.translation += dp;
            d.body.rest.rotation = (qaa(ax, ang) * d.body.rest.rotation).normalize();
            d.body.material.friction *= mu_f;
        }
    }
}

// ------------------------------------------------------------------ T1: analytic

fn t1_scenes() -> Vec<Scene> {
    let mut out = Vec::new();
    let ns = || SimProfile::accurate().without_sleep();

    // Free fall (Earth, Moon).
    for (tag, g) in [("earth", earth()), ("moon", moon())] {
        let wr = rules(g, 1);
        let mut s = Scene::new("t1", format!("free_fall_{tag}"), "free_fall", wr);
        s.defs.push(make_sphere(
            "ball",
            0.1,
            1.0,
            Pose::from_translation(V3::new(0.3, -0.2, 100.0)),
            0.5,
            0.0,
        ));
        s.duration = 1.0;
        s.fps = 240.0;
        s.profile = ns();
        out.push(s);
    }

    // Projectile (no floor, no air).
    for (tag, g, deg) in [
        ("earth_45", earth(), 45.0f64),
        ("earth_30", earth(), 30.0),
        ("moon_45", moon(), 45.0),
    ] {
        let wr = rules(g, 2);
        let mut s = Scene::new("t1", format!("projectile_{tag}"), "projectile", wr);
        let v0 = 10.0;
        let a = deg.to_radians();
        s.defs.push(make_sphere(
            "ball",
            0.05,
            0.5,
            Pose::from_translation(V3::new(0.0, 0.0, 100.0)),
            0.5,
            0.0,
        ));
        s.initial.push(InitialVelocity {
            body: "ball".into(),
            linvel: V3::new(v0 * libm::cos(a), 0.0, v0 * libm::sin(a)),
            angvel: V3::ZERO,
        });
        let tof = 2.0 * v0 * libm::sin(a) / g.length();
        s.duration = (tof + 0.2).ceil();
        s.fps = 240.0;
        s.profile = ns();
        s.meta = json!({"v0": v0, "alpha_deg": deg});
        out.push(s);
    }

    // Incline: slide (k = 0.5, 0.9), stick/slip threshold (k = 0.95, 0.98, 1.02, 1.05).
    let incline_case = |id: String, g: V3, theta_deg: f64, k: f64, dur: f64| {
        let wr = rules(g, 3);
        let th = theta_deg.to_radians();
        let mu = k * libm::tan(th);
        let rot = qaa(V3::Y, th);
        let n = rot * V3::Z;
        let down = rot * V3::X;
        let mut s = Scene::new("t1", id, "incline", wr.clone());
        s.defs.push(make_box(
            "incline",
            V3::new(3.0, 1.0, 0.05),
            Pose::from_parts(-n * 0.05, rot),
            BodyKind::Static,
            None,
            mu,
            0.0,
            &wr,
        ));
        let h = 0.1;
        s.defs.push(make_box(
            "block",
            V3::splat(h),
            Pose::from_parts(down * -2.0 + n * h, rot),
            BodyKind::Dynamic,
            Some(1.0),
            mu,
            0.0,
            &wr,
        ));
        s.duration = dur;
        s.fps = 240.0;
        s.profile = ns();
        s.meta = json!({"theta_deg": theta_deg, "k": k});
        s
    };
    for k in [0.5, 0.9] {
        out.push(incline_case(
            format!("incline_slide_k{k}"),
            earth(),
            30.0,
            k,
            1.5,
        ));
    }
    out.push(incline_case(
        "incline_slide_moon_k0.5".into(),
        moon(),
        30.0,
        0.5,
        3.0,
    ));
    for k in [0.95, 0.98, 1.02, 1.05] {
        out.push(incline_case(
            format!("incline_threshold_k{k}"),
            earth(),
            30.0,
            k,
            2.0,
        ));
    }

    // Rolling sphere, 20°, μ 0.8 (Earth, Moon).
    for (tag, g, dur) in [("earth", earth(), 1.5), ("moon", moon(), 3.0)] {
        let wr = rules(g, 4);
        let th = 20f64.to_radians();
        let rot = qaa(V3::Y, th);
        let n = rot * V3::Z;
        let down = rot * V3::X;
        let mut s = Scene::new("t1", format!("rolling_sphere_{tag}"), "rolling", wr.clone());
        s.defs.push(make_box(
            "incline",
            V3::new(3.0, 1.0, 0.05),
            Pose::from_parts(-n * 0.05, rot),
            BodyKind::Static,
            None,
            0.8,
            0.0,
            &wr,
        ));
        s.defs.push(make_sphere(
            "ball",
            0.1,
            1.0,
            Pose::from_parts(down * -2.0 + n * 0.1, rot),
            0.8,
            0.0,
        ));
        s.duration = dur;
        s.fps = 240.0;
        s.profile = ns();
        out.push(s);
    }

    // Restitution: ball dropped 1 m onto the floor, e = 0.5 and 0.8 on both bodies.
    for e in [0.5, 0.8] {
        let wr = rules(earth(), 5);
        let mut s = Scene::new("t1", format!("restitution_e{e}"), "restitution", wr.clone());
        s.defs.push(make_box(
            "floor",
            V3::new(2.0, 2.0, 0.05),
            Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
            BodyKind::Static,
            None,
            0.5,
            e,
            &wr,
        ));
        s.defs.push(make_sphere(
            "ball",
            0.1,
            1.0,
            Pose::from_translation(V3::new(0.0, 0.0, 1.1)),
            0.5,
            e,
        ));
        s.duration = 3.0;
        s.fps = 240.0;
        s.profile = ns();
        out.push(s);
    }

    // Tipping on a plane that tilts at 1°/s (plate driven kinematically).
    {
        let wr = rules(earth(), 6);
        let mut s = Scene::new("t1", "tipping_tilt_plane", "tipping", wr.clone());
        let plate_half = V3::new(1.0, 1.0, 0.05);
        s.defs.push(make_box(
            "plate",
            plate_half,
            Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
            BodyKind::Dynamic,
            Some(50.0),
            1.5,
            0.0,
            &wr,
        ));
        let half = V3::new(0.1, 0.1, 0.2);
        s.defs.push(make_box(
            "block",
            half,
            Pose::from_translation(V3::new(0.0, 0.0, 0.2)),
            BodyKind::Dynamic,
            Some(1.0),
            1.5,
            0.0,
            &wr,
        ));
        let fps = 60.0;
        let dur = 40.0;
        let rate = 1f64.to_radians();
        let plate_rest = s.defs[0].body.rest;
        let frames: Vec<Vec<Pose>> = (0..=(dur * fps) as usize)
            .map(|f| {
                let q = qaa(V3::Y, rate * f as f64 / fps);
                vec![Pose::from_parts(q * plate_rest.translation, q)]
            })
            .collect();
        s.drives = Some(Trajectory {
            fps,
            names: vec!["plate".into()],
            frames,
            events: Vec::new(),
            how: None,
        });
        s.duration = dur;
        s.fps = fps;
        s.profile = ns();
        s.meta = json!({"tilt_rate_deg_s": 1.0, "axis": [0, 1, 0]});
        out.push(s);
    }

    // Edge-balance release: box (w 0.2, h 0.4) on its edge at θc ± 1°, ± 2°.
    for d in [-2.0f64, -1.0, 1.0, 2.0] {
        let wr = rules(earth(), 7);
        let half = V3::new(0.1, 0.1, 0.2);
        let tc = libm::atan(half.x / half.z);
        let a = tc + d.to_radians();
        let rot = qaa(V3::Y, a);
        // Pivot edge (local +x, -z) on the floor at x = 0.
        let piv_local = V3::new(half.x, 0.0, -half.z);
        let centre = -(rot * piv_local);
        let mut s = Scene::new(
            "t1",
            format!("edge_balance_{d:+}deg"),
            "edge_balance",
            wr.clone(),
        );
        s.defs.push(make_box(
            "floor",
            V3::new(2.0, 2.0, 0.05),
            Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
            BodyKind::Static,
            None,
            0.8,
            0.0,
            &wr,
        ));
        s.defs.push(make_box(
            "block",
            half,
            Pose::from_parts(centre, rot),
            BodyKind::Dynamic,
            Some(1.0),
            0.8,
            0.0,
            &wr,
        ));
        s.duration = 3.0;
        s.fps = 60.0;
        s.profile = ns();
        s.meta = json!({"offset_deg": d});
        out.push(s);
    }

    // Ten 1 m cubes, μ 0.5, 10 s (production profile: sleeping on).
    {
        let wr = rules(earth(), 8);
        let mut s = Scene::new("t1", "stack10", "stack10", wr.clone());
        s.defs.push(make_box(
            "floor",
            V3::new(4.0, 4.0, 0.05),
            Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
            BodyKind::Static,
            None,
            0.5,
            0.0,
            &wr,
        ));
        for k in 0..10 {
            s.defs.push(make_box(
                &format!("cube{k}"),
                V3::splat(0.5),
                Pose::from_translation(V3::new(0.0, 0.0, 0.5 + k as f64)),
                BodyKind::Dynamic,
                Some(100.0),
                0.5,
                0.0,
                &wr,
            ));
        }
        s.duration = 10.0;
        s.fps = 24.0;
        s.profile = SimProfile::accurate();
        out.push(s);
    }

    // Torque-free asymmetric box spun about its intermediate axis (zero gravity).
    {
        let wr = rules(V3::ZERO, 9);
        let mut s = Scene::new("t1", "energy_torque_free", "energy", wr.clone());
        s.defs.push(make_box(
            "brick",
            V3::new(0.05, 0.1, 0.2),
            Pose::IDENTITY,
            BodyKind::Dynamic,
            Some(1.0),
            0.5,
            0.0,
            &wr,
        ));
        s.initial.push(InitialVelocity {
            body: "brick".into(),
            linvel: V3::ZERO,
            angvel: V3::new(0.01, 4.0, 0.01),
        });
        s.duration = 10.0;
        s.fps = 240.0;
        s.profile = ns();
        out.push(s);
    }

    // Head-on collision of two spheres in zero gravity, e = 1 and e = 0.
    for e in [1.0, 0.0] {
        let wr = rules(V3::ZERO, 10);
        let mut s = Scene::new("t1", format!("collision_e{e}"), "collision", wr);
        s.defs.push(make_sphere(
            "a",
            0.1,
            1.0,
            Pose::from_translation(V3::new(-0.5, 0.0, 0.0)),
            0.0,
            e,
        ));
        s.defs.push(make_sphere(
            "b",
            0.1,
            2.0,
            Pose::from_translation(V3::new(0.5, 0.0, 0.0)),
            0.0,
            e,
        ));
        s.initial.push(InitialVelocity {
            body: "a".into(),
            linvel: V3::new(2.0, 0.0, 0.0),
            angvel: V3::ZERO,
        });
        s.initial.push(InitialVelocity {
            body: "b".into(),
            linvel: V3::new(-0.5, 0.0, 0.0),
            angvel: V3::ZERO,
        });
        s.duration = 1.0;
        s.fps = 240.0;
        s.profile = ns();
        out.push(s);
    }
    out
}

// ------------------------------------------------------------------ T2: cross-engine

fn floor(wr: &WorldRules, mu: f64) -> BodyDef {
    make_box(
        "floor",
        V3::new(50.0, 50.0, 0.05),
        Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
        BodyKind::Static,
        None,
        mu,
        0.0,
        wr,
    )
}

fn box_mass(half: V3, density: f64) -> f64 {
    8.0 * half.x * half.y * half.z * density
}

fn fam_stack(s: &mut Scene, r: &mut Rng) {
    let wr = s.rules.clone();
    s.defs.push(floor(&wr, r.range(0.4, 0.9)));
    let n = 3 + (r.uniform() * 4.0) as usize;
    let mut z = 0.0;
    let mut c = V3::ZERO;
    let mut prev: Option<V3> = None;
    for k in 0..n {
        let half = V3::new(r.range(0.08, 0.2), r.range(0.08, 0.2), r.range(0.04, 0.12));
        if let Some(ph) = prev {
            c.x += r.range(-0.9, 0.9) * ph.x;
            c.y += r.range(-0.9, 0.9) * ph.y;
        }
        let yaw = r.range(-0.26, 0.26);
        let mu = r.range(0.3, 0.9);
        s.defs.push(make_box(
            &format!("box{k}"),
            half,
            Pose::from_parts(V3::new(c.x, c.y, z + half.z), qaa(V3::Z, yaw)),
            BodyKind::Dynamic,
            Some(box_mass(half, 500.0)),
            mu,
            0.0,
            &wr,
        ));
        z += 2.0 * half.z;
        prev = Some(half);
    }
}

fn fam_topple(s: &mut Scene, r: &mut Rng) {
    let wr = s.rules.clone();
    s.defs.push(floor(&wr, r.range(0.5, 0.9)));
    let mut tilts = Vec::new();
    for (k, x0) in [-0.6f64, 0.6].iter().enumerate() {
        let w = r.range(0.08, 0.16);
        let d = r.range(0.08, 0.2);
        let h = r.range(0.2, 0.5);
        let half = V3::new(0.5 * w, 0.5 * d, 0.5 * h);
        let tc = libm::atan(w / h);
        let a = (tc * r.range(0.6, 1.4)).min(40f64.to_radians());
        let yaw = r.range(-PI, PI);
        let qz = qaa(V3::Z, yaw);
        let rot = (qz * qaa(V3::Y, a)).normalize();
        let piv_world = rot * V3::new(half.x, 0.0, -half.z);
        let centre = V3::new(*x0, 0.0, 0.0) - piv_world;
        s.defs.push(make_box(
            &format!("block{k}"),
            half,
            Pose::from_parts(centre, rot),
            BodyKind::Dynamic,
            Some(box_mass(half, 600.0)),
            r.range(0.5, 0.9),
            0.0,
            &wr,
        ));
        tilts.push(json!({"tilt_deg": a.to_degrees(), "critical_deg": tc.to_degrees()}));
    }
    s.meta = json!({"edge": tilts});
}

fn fam_ramp(s: &mut Scene, r: &mut Rng) {
    let wr = s.rules.clone();
    let mu_ramp = r.range(0.3, 0.9);
    s.defs.push(floor(&wr, 0.6));
    s.defs.push(make_box(
        "platform",
        V3::new(1.4, 0.6, 0.2),
        Pose::from_translation(V3::new(0.4, 0.0, 0.2)),
        BodyKind::Static,
        None,
        mu_ramp,
        0.0,
        &wr,
    ));
    let th = r.range(10.0, 40.0).to_radians();
    let rot = qaa(V3::Y, th);
    let n = rot * V3::Z;
    let down = rot * V3::X;
    let foot = V3::new(-0.8, 0.0, 0.4);
    let len = 1.2;
    let t_half = 0.025;
    let top_mid = foot - down * (0.5 * len);
    s.defs.push(make_box(
        "ramp",
        V3::new(0.5 * len, 0.35, t_half),
        Pose::from_parts(top_mid - n * t_half, rot),
        BodyKind::Static,
        None,
        mu_ramp,
        0.0,
        &wr,
    ));
    let items = 1 + (r.uniform() * 3.0) as usize;
    let slots = [0.6, 0.85, 1.08];
    let lanes = [-0.2, 0.0, 0.2];
    for k in 0..items {
        let sdist = slots[k];
        let surf = foot - down * sdist + V3::new(0.0, lanes[(k + r.next_u64() as usize) % 3], 0.0);
        let mu = r.range(0.2, 0.9);
        let pick = r.uniform();
        let def = if pick < 0.6 {
            let half = V3::new(r.range(0.04, 0.1), r.range(0.04, 0.1), r.range(0.03, 0.12));
            make_box(
                &format!("item{k}"),
                half,
                Pose::from_parts(surf + n * half.z, rot),
                BodyKind::Dynamic,
                Some(box_mass(half, 700.0)),
                mu,
                0.0,
                &wr,
            )
        } else if pick < 0.8 {
            let rad = r.range(0.04, 0.08);
            make_sphere(
                &format!("item{k}"),
                rad,
                4.0 / 3.0 * PI * rad.powi(3) * 700.0,
                Pose::from_parts(surf + n * rad, rot),
                mu,
                0.0,
            )
        } else {
            let rad = r.range(0.03, 0.05);
            let hh = r.range(0.05, 0.12);
            let q = (rot * qaa(V3::X, -PI / 2.0)).normalize();
            make_capsule(
                &format!("item{k}"),
                rad,
                hh,
                700.0,
                Pose::from_parts(surf + n * rad, q),
                mu,
                0.0,
            )
        };
        s.defs.push(def);
    }
    s.meta = json!({"theta_deg": th.to_degrees(), "platform_top": 0.4});
}

fn random_item(name: &str, r: &mut Rng, pose: Pose, mu: f64) -> BodyDef {
    let pick = r.uniform();
    if pick < 0.5 {
        let half = V3::new(
            r.range(0.03, 0.08),
            r.range(0.03, 0.08),
            r.range(0.02, 0.08),
        );
        make_box(
            name,
            half,
            pose,
            BodyKind::Dynamic,
            Some(box_mass(half, 600.0)),
            mu,
            0.0,
            &WorldRules::default(),
        )
    } else if pick < 0.75 {
        let rad = r.range(0.03, 0.06);
        make_sphere(
            name,
            rad,
            4.0 / 3.0 * PI * rad.powi(3) * 600.0,
            pose,
            mu,
            0.0,
        )
    } else {
        let rad = r.range(0.02, 0.04);
        let hh = r.range(0.03, 0.08);
        make_capsule(name, rad, hh, 600.0, pose, mu, 0.0)
    }
}

fn fam_tray(s: &mut Scene, r: &mut Rng) {
    let wr = s.rules.clone();
    s.defs.push(floor(&wr, 0.6));
    let mu_t = r.range(0.3, 0.8);
    s.defs.push(make_box(
        "table",
        V3::new(0.8, 0.8, 0.25),
        Pose::from_translation(V3::new(0.0, 0.0, 0.25)),
        BodyKind::Static,
        None,
        mu_t,
        0.0,
        &wr,
    ));
    let walls = [
        (
            "tray_floor",
            V3::new(0.3, 0.25, 0.01),
            V3::new(0.0, 0.0, 0.51),
        ),
        (
            "tray_wx+",
            V3::new(0.01, 0.25, 0.04),
            V3::new(0.29, 0.0, 0.56),
        ),
        (
            "tray_wx-",
            V3::new(0.01, 0.25, 0.04),
            V3::new(-0.29, 0.0, 0.56),
        ),
        (
            "tray_wy+",
            V3::new(0.3, 0.01, 0.04),
            V3::new(0.0, 0.24, 0.56),
        ),
        (
            "tray_wy-",
            V3::new(0.3, 0.01, 0.04),
            V3::new(0.0, -0.24, 0.56),
        ),
    ];
    for (n, h, c) in walls {
        s.defs.push(make_box(
            n,
            h,
            Pose::from_translation(c),
            BodyKind::Static,
            None,
            mu_t,
            0.0,
            &wr,
        ));
    }
    let n = 3 + (r.uniform() * 4.0) as usize;
    for k in 0..n {
        let p = V3::new(
            r.range(-0.45, 0.45),
            r.range(-0.4, 0.4),
            0.75 + 0.22 * k as f64 + r.range(0.0, 0.1),
        );
        let q = random_quat(r);
        let mu = r.range(0.3, 0.8);
        s.defs.push(random_item(
            &format!("item{k}"),
            r,
            Pose::from_parts(p, q),
            mu,
        ));
    }
    s.meta = json!({
        "tray_inner": {"x": [-0.28, 0.28], "y": [-0.23, 0.23], "z_floor": 0.52, "z_rim": 0.6},
        "table_top": 0.5
    });
}

fn fam_shelf(s: &mut Scene, r: &mut Rng) {
    let wr = s.rules.clone();
    s.defs.push(floor(&wr, 0.6));
    let mu_s = r.range(0.3, 0.8);
    let tau = if r.uniform() < 0.5 {
        0.0
    } else {
        r.range(3.0, 12.0).to_radians()
    };
    // Shelf frame: origin at the board's top-centre, +Y back, tilted forward by `tau`.
    let shelf = Pose::from_parts(V3::new(0.0, 0.0, 1.0), qaa(V3::X, tau));
    let place = |local: Pose| shelf * local;
    s.defs.push(make_box(
        "shelf_board",
        V3::new(0.6, 0.18, 0.015),
        place(Pose::from_translation(V3::new(0.0, 0.0, -0.015))),
        BodyKind::Static,
        None,
        mu_s,
        0.0,
        &wr,
    ));
    s.defs.push(make_box(
        "shelf_back",
        V3::new(0.6, 0.01, 0.15),
        place(Pose::from_translation(V3::new(0.0, 0.19, 0.12))),
        BodyKind::Static,
        None,
        mu_s,
        0.0,
        &wr,
    ));
    let n = 4 + (r.uniform() * 5.0) as usize;
    let slot = 1.1 / n as f64;
    for k in 0..n {
        let xc = -0.55 + slot * (k as f64 + 0.5);
        let mu = r.range(0.15, 0.8);
        let pick = r.uniform();
        let maxw = 0.5 * slot - 0.006;
        let def = if pick < 0.6 {
            let half = V3::new(
                r.range(0.02, 0.06).min(maxw),
                r.range(0.02, 0.06),
                r.range(0.03, 0.12),
            );
            let y = r.range(-0.2, 0.12);
            make_box(
                &format!("item{k}"),
                half,
                place(Pose::from_translation(V3::new(xc, y, half.z))),
                BodyKind::Dynamic,
                Some(box_mass(half, 600.0)),
                mu,
                0.0,
                &wr,
            )
        } else if pick < 0.8 {
            let rad = r.range(0.02, 0.05).min(maxw);
            let y = r.range(-0.14, 0.12);
            make_sphere(
                &format!("item{k}"),
                rad,
                4.0 / 3.0 * PI * rad.powi(3) * 600.0,
                place(Pose::from_translation(V3::new(xc, y, rad))),
                mu,
                0.0,
            )
        } else {
            let rad = r.range(0.015, 0.03);
            let hh = (r.range(0.02, 0.06)).min(maxw - rad).max(0.005);
            let y = r.range(-0.14, 0.12);
            // Lying along the shelf (local X).
            let q = qaa(V3::Y, PI / 2.0);
            make_capsule(
                &format!("item{k}"),
                rad,
                hh,
                600.0,
                place(Pose::from_parts(V3::new(xc, y, rad), q)),
                mu,
                0.0,
            )
        };
        s.defs.push(def);
    }
    s.meta = json!({"tilt_deg": tau.to_degrees(), "front_edge_local_y": -0.18});
}

const T2_FAMILIES: [&str; 5] = ["stack", "topple", "ramp", "tray", "shelf"];

fn t2_scene(family_idx: usize, seed: u64, variant: u32) -> Scene {
    let fam = T2_FAMILIES[family_idx];
    let wr = rules(earth(), seed);
    let mut s = Scene::new("t2", format!("{fam}_{seed:02}"), fam, wr);
    let mut r = Rng::stream(0x7E57_0002 + family_idx as u64, seed);
    match fam {
        "stack" => fam_stack(&mut s, &mut r),
        "topple" => fam_topple(&mut s, &mut r),
        "ramp" => fam_ramp(&mut s, &mut r),
        "tray" => fam_tray(&mut s, &mut r),
        _ => fam_shelf(&mut s, &mut r),
    }
    s.duration = 8.0;
    s.fps = 10.0;
    s.profile = SimProfile::accurate();
    s.perturb(variant);
    s
}

// ------------------------------------------------------------------ T3a: mass properties

fn transform_mesh(m: &TriMeshData, p: &Pose) -> TriMeshData {
    TriMeshData {
        verts: m.verts.iter().map(|v| p.transform_point(*v)).collect(),
        tris: m.tris.clone(),
        watertight: m.watertight,
    }
}

/// Extrusion of a polygon (CCW in XY, star-shaped about `centre`) between z0 and z1.
fn extrude(poly: &[(f64, f64)], centre: (f64, f64), z0: f64, z1: f64) -> TriMeshData {
    let n = poly.len() as u32;
    let mut verts = Vec::new();
    for &(x, y) in poly {
        verts.push(V3::new(x, y, z0));
    }
    for &(x, y) in poly {
        verts.push(V3::new(x, y, z1));
    }
    verts.push(V3::new(centre.0, centre.1, z0));
    verts.push(V3::new(centre.0, centre.1, z1));
    let (cb, ct) = (2 * n, 2 * n + 1);
    let mut tris = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        tris.push([cb, j, i]); // bottom, facing -Z
        tris.push([ct, n + i, n + j]); // top, facing +Z
        tris.push([i, j, n + j]);
        tris.push([i, n + j, n + i]);
    }
    TriMeshData {
        verts,
        tris,
        watertight: true,
    }
}

fn torus(rr: f64, r: f64, nu: usize, nv: usize) -> TriMeshData {
    let mut verts = Vec::new();
    for i in 0..nu {
        let u = 2.0 * PI * i as f64 / nu as f64;
        for j in 0..nv {
            let v = 2.0 * PI * j as f64 / nv as f64;
            let rho = rr + r * libm::cos(v);
            verts.push(V3::new(
                rho * libm::cos(u),
                rho * libm::sin(u),
                r * libm::sin(v),
            ));
        }
    }
    let id = |i: usize, j: usize| ((i % nu) * nv + (j % nv)) as u32;
    let mut tris = Vec::new();
    for i in 0..nu {
        for j in 0..nv {
            let (a, b, c, d) = (id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1));
            tris.push([a, b, c]);
            tris.push([a, c, d]);
        }
    }
    TriMeshData {
        verts,
        tris,
        watertight: true,
    }
}

fn hull_mesh(points: &[V3]) -> Res<TriMeshData> {
    let (v, t) = rapier3d_f64::parry::transformation::try_convex_hull(points)
        .map_err(|e| format!("hull: {e:?}"))?;
    Ok(TriMeshData {
        verts: v,
        tris: t,
        watertight: true,
    })
}

fn invert(m: &TriMeshData) -> TriMeshData {
    TriMeshData {
        verts: m.verts.clone(),
        tris: m.tris.iter().map(|t| [t[0], t[2], t[1]]).collect(),
        watertight: m.watertight,
    }
}

fn merge(a: &TriMeshData, b: &TriMeshData) -> TriMeshData {
    forma_world::world::merge_meshes(&[a.clone(), b.clone()])
}

/// Box with every face carrying its own four vertices (split seams, 24 vertices).
fn split_box(half: V3) -> TriMeshData {
    let b = box_mesh(half);
    let mut verts = Vec::new();
    let mut tris = Vec::new();
    for t in &b.tris {
        let base = verts.len() as u32;
        for &i in t {
            verts.push(b.verts[i as usize]);
        }
        tris.push([base, base + 1, base + 2]);
    }
    TriMeshData {
        verts,
        tris,
        watertight: true,
    }
}

fn random_pose(r: &mut Rng, span: f64) -> Pose {
    Pose::from_parts(
        V3::new(
            r.range(-span, span),
            r.range(-span, span),
            r.range(-span, span),
        ),
        random_quat(r),
    )
}

fn t3_meshes() -> Res<Vec<(String, TriMeshData)>> {
    let mut r = Rng::stream(0x7E57_0003, 0);
    let mut out: Vec<(String, TriMeshData)> = Vec::new();
    for k in 0..4 {
        let half = V3::new(r.range(0.05, 1.0), r.range(0.05, 1.0), r.range(0.05, 1.0));
        let off = V3::new(r.range(-2.0, 2.0), r.range(-2.0, 2.0), r.range(-2.0, 2.0));
        out.push((
            format!("box_axis_{k}"),
            transform_mesh(&box_mesh(half), &Pose::from_translation(off)),
        ));
    }
    for k in 0..4 {
        let half = V3::new(r.range(0.05, 1.0), r.range(0.05, 1.0), r.range(0.05, 1.0));
        let p = random_pose(&mut r, 3.0);
        out.push((format!("box_rot_{k}"), transform_mesh(&box_mesh(half), &p)));
    }
    for (k, sides) in [3usize, 5, 6, 8].iter().enumerate() {
        let rad = r.range(0.1, 0.8);
        let poly: Vec<(f64, f64)> = (0..*sides)
            .map(|i| {
                let a = 2.0 * PI * i as f64 / *sides as f64;
                (rad * libm::cos(a), rad * libm::sin(a))
            })
            .collect();
        let m = extrude(&poly, (0.0, 0.0), -0.3, r.range(0.1, 0.9));
        let p = random_pose(&mut r, 2.0);
        out.push((format!("prism{sides}_rot_{k}"), transform_mesh(&m, &p)));
    }
    for k in 0..10 {
        let npts = 8 + (r.uniform() * 60.0) as usize;
        let scale = V3::new(r.range(0.1, 1.5), r.range(0.1, 1.5), r.range(0.1, 1.5));
        let pts: Vec<V3> = (0..npts)
            .map(|_| {
                V3::new(
                    r.range(-1.0, 1.0) * scale.x,
                    r.range(-1.0, 1.0) * scale.y,
                    r.range(-1.0, 1.0) * scale.z,
                )
            })
            .collect();
        let m = hull_mesh(&pts)?;
        let p = random_pose(&mut r, 4.0);
        out.push((format!("hull{npts}_{k}"), transform_mesh(&m, &p)));
    }
    let l_shape = [
        (0.0, 0.0),
        (2.0, 0.0),
        (2.0, 0.5),
        (0.5, 0.5),
        (0.5, 1.5),
        (0.0, 1.5),
    ];
    for k in 0..2 {
        let m = extrude(&l_shape, (0.25, 0.25), 0.0, 0.4);
        let p = random_pose(&mut r, 2.0);
        out.push((format!("l_shape_{k}"), transform_mesh(&m, &p)));
    }
    let star: Vec<(f64, f64)> = (0..10)
        .map(|i| {
            let a = 2.0 * PI * i as f64 / 10.0;
            let rad = if i % 2 == 0 { 1.0 } else { 0.4 };
            (rad * libm::cos(a), rad * libm::sin(a))
        })
        .collect();
    for k in 0..2 {
        let m = extrude(&star, (0.0, 0.0), -0.1, 0.2);
        let p = random_pose(&mut r, 2.0);
        out.push((format!("star_prism_{k}"), transform_mesh(&m, &p)));
    }
    for k in 0..2 {
        let m = torus(r.range(0.5, 1.0), r.range(0.1, 0.3), 32, 16);
        let p = random_pose(&mut r, 2.0);
        out.push((format!("torus_{k}"), transform_mesh(&m, &p)));
    }
    let hollow = merge(
        &box_mesh(V3::new(0.5, 0.4, 0.3)),
        &invert(&transform_mesh(
            &box_mesh(V3::new(0.3, 0.2, 0.1)),
            &Pose::from_translation(V3::new(0.1, 0.05, 0.0)),
        )),
    );
    out.push(("hollow_box_offset_cavity".into(), hollow));
    out.push((
        "box_far_translated_1e3".into(),
        transform_mesh(
            &box_mesh(V3::new(0.3, 0.2, 0.1)),
            &Pose::from_translation(V3::new(1000.0, -700.0, 300.0)),
        ),
    ));
    out.push((
        "thin_plate_100to1".into(),
        transform_mesh(
            &box_mesh(V3::new(1.0, 0.5, 0.01)),
            &Pose::from_parts(V3::new(0.2, 0.1, 0.0), qaa(V3::new(1.0, 2.0, 3.0), 0.7)),
        ),
    ));
    out.push((
        "tetrahedron".into(),
        hull_mesh(&[
            V3::new(0.0, 0.0, 0.0),
            V3::new(1.0, 0.1, 0.0),
            V3::new(0.2, 0.9, 0.1),
            V3::new(0.3, 0.2, 0.7),
        ])?,
    ));
    out.push((
        "split_seam_box".into(),
        transform_mesh(
            &split_box(V3::new(0.4, 0.3, 0.2)),
            &random_pose(&mut r, 1.0),
        ),
    ));
    out.push((
        "inward_wound_box".into(),
        invert(&box_mesh(V3::new(0.4, 0.3, 0.2))),
    ));
    Ok(out)
}

fn mesh_json(m: &TriMeshData) -> Value {
    json!({
        "verts": m.verts.iter().map(|v| v3j(*v)).collect::<Vec<_>>(),
        "tris": m.tris,
    })
}

fn mass_record(name: &str, m: &TriMeshData, density: f64) -> Value {
    let t0 = Instant::now();
    let rep = mass_properties(m, density);
    let us = t0.elapsed().as_secs_f64() * 1e6;
    let c = &rep.check;
    json!({
        "suite": "t3mass",
        "id": name,
        "density": density,
        "mesh": mesh_json(m),
        "engine": {
            "mass": rep.props.mass,
            "volume": rep.props.volume,
            "com": v3j(rep.props.com_local),
            "inertia_about_com_mesh_axes": m3j(rep.props.inertia_local),
            "how": prov_json(&rep.props.how),
            "notes": rep.notes,
            "check": {
                "watertight": c.watertight, "inward": c.inward,
                "boundary_edges": c.boundary_edges, "non_manifold_edges": c.non_manifold_edges,
                "misoriented_edges": c.misoriented_edges, "degenerate_tris": c.degenerate_tris,
                "signed_volume": c.signed_volume,
            },
            "wall_us": us,
        }
    })
}

// ------------------------------------------------------------------ T3b: stability

const T3_FAMILIES: [&str; 4] = ["pedestal", "stack", "overhang", "ramp"];

fn t3_scene(family_idx: usize, seed: u64, variant: u32) -> Scene {
    let fam = T3_FAMILIES[family_idx];
    let wr = rules(earth(), seed);
    let mut s = Scene::new("t3stab", format!("{fam}_{seed:03}"), fam, wr.clone());
    let mut r = Rng::stream(0x7E57_0030 + family_idx as u64, seed);
    s.defs.push(floor(&wr, r.range(0.4, 0.9)));
    match fam {
        "pedestal" => {
            let pw = r.range(0.03, 0.08);
            let pd = r.range(0.03, 0.08);
            s.defs.push(make_box(
                "pedestal",
                V3::new(pw, pd, 0.2),
                Pose::from_translation(V3::new(0.0, 0.0, 0.2)),
                BodyKind::Static,
                None,
                r.range(0.4, 0.9),
                0.0,
                &wr,
            ));
            let half = V3::new(
                r.range(0.09, 0.15),
                r.range(0.09, 0.15),
                r.range(0.03, 0.15),
            );
            let dx = (pw + r.range(-0.03, 0.03)) * if r.uniform() < 0.5 { -1.0 } else { 1.0 };
            let dy = r.range(-0.5, 0.5) * pd;
            s.defs.push(make_box(
                "top",
                half,
                Pose::from_translation(V3::new(dx, dy, 0.4 + half.z)),
                BodyKind::Dynamic,
                Some(box_mass(half, 500.0)),
                r.range(0.4, 0.9),
                0.0,
                &wr,
            ));
            s.meta = json!({"pedestal_half": [pw, pd], "offset": [dx, dy]});
        }
        "stack" => {
            let n = 2 + (r.uniform() * 3.0) as usize;
            let mut z = 0.0;
            let mut c = V3::ZERO;
            let mut prev: Option<V3> = None;
            for k in 0..n {
                let half = V3::new(r.range(0.06, 0.16), r.range(0.06, 0.16), r.range(0.03, 0.1));
                if let Some(ph) = prev {
                    c.x += r.range(-1.1, 1.1) * ph.x;
                    c.y += r.range(-0.6, 0.6) * ph.y;
                }
                s.defs.push(make_box(
                    &format!("box{k}"),
                    half,
                    Pose::from_translation(V3::new(c.x, c.y, z + half.z)),
                    BodyKind::Dynamic,
                    Some(box_mass(half, 500.0)),
                    r.range(0.4, 0.9),
                    0.0,
                    &wr,
                ));
                z += 2.0 * half.z;
                prev = Some(half);
            }
        }
        "overhang" => {
            s.defs.push(make_box(
                "table",
                V3::new(0.5, 0.5, 0.35),
                Pose::from_translation(V3::new(0.0, 0.0, 0.35)),
                BodyKind::Static,
                None,
                r.range(0.4, 0.9),
                0.0,
                &wr,
            ));
            let half = V3::new(r.range(0.04, 0.2), r.range(0.04, 0.15), r.range(0.02, 0.2));
            let f = r.range(0.3, 0.7);
            let cx = 0.5 - half.x + 2.0 * half.x * f;
            s.defs.push(make_box(
                "item",
                half,
                Pose::from_translation(V3::new(cx, r.range(-0.2, 0.2), 0.7 + half.z)),
                BodyKind::Dynamic,
                Some(box_mass(half, 500.0)),
                r.range(0.4, 0.9),
                0.0,
                &wr,
            ));
            s.meta = json!({"overhang_fraction": f});
        }
        _ => {
            let th = r.range(5.0, 40.0).to_radians();
            let rot = qaa(V3::Y, th);
            let n = rot * V3::Z;
            let tan = libm::tan(th);
            let slide_test = r.uniform() < 0.5;
            let (half, mu) = if slide_test {
                let half = V3::new(
                    r.range(0.05, 0.15),
                    r.range(0.05, 0.15),
                    r.range(0.02, 0.06),
                );
                // ensure it cannot topple: w/h >= 2.5 tanθ is not guaranteed; keep it flat.
                (half, tan / r.range(0.7, 1.3))
            } else {
                // Tall block, friction well above the slope: topple test.
                let w = r.range(0.04, 0.12);
                let ratio = r.range(0.7, 1.3); // tanθ / (w/h)
                let h = (w * ratio / tan).min(0.8);
                (
                    V3::new(0.5 * w, r.range(0.04, 0.1), 0.5 * h),
                    tan * 1.6 + 0.1,
                )
            };
            let surf_rel = V3::new(0.0, 0.0, 0.6);
            s.defs.push(make_box(
                "incline",
                V3::new(1.0, 0.5, 0.05),
                Pose::from_parts(surf_rel - n * 0.05, rot),
                BodyKind::Static,
                None,
                mu,
                0.0,
                &wr,
            ));
            s.defs.push(make_box(
                "block",
                half,
                Pose::from_parts(surf_rel + n * half.z, rot),
                BodyKind::Dynamic,
                Some(box_mass(half, 500.0)),
                mu,
                0.0,
                &wr,
            ));
            s.meta = json!({"theta_deg": th.to_degrees(), "mu": mu, "test": if slide_test {"slide"} else {"topple"}});
        }
    }
    s.duration = 5.0;
    s.fps = 10.0;
    s.profile = SimProfile::accurate();
    s.perturb(variant);
    s
}

fn static_details(world: &World) -> Value {
    let a = analyze(world, &StaticParams::default());
    let per: Vec<Value> = a
        .bodies
        .iter()
        .map(|b| {
            json!({
                "body": world.bodies[b.body].name,
                "supporters": b.supporters.iter().map(|&j| world.bodies[j].name.clone()).collect::<Vec<_>>(),
                "margin": b.margin,
                "tip_angle_deg": b.tip_angle.map(f64::to_degrees),
                "slope_deg": b.slope.to_degrees(),
                "mu": b.mu,
                "planar_support": b.planar_support,
                "load_mass": b.load_mass,
                "how": prov_json(&b.how),
            })
        })
        .collect();
    json!(per)
}

fn t3_stab_doc(s: &Scene, with_dynamic: bool) -> Res<Value> {
    let world = s.world();
    let mut doc = s.describe();
    let t0 = Instant::now();
    let st = stable_static(&world);
    let static_ms = t0.elapsed().as_secs_f64() * 1e3;
    let mut eng = json!({
        "static": {
            "findings": st.findings.iter().map(finding_json).collect::<Vec<_>>(),
            "details": static_details(&world),
            "wall_ms": static_ms,
        }
    });
    if with_dynamic {
        let t1 = Instant::now();
        let dy = stable_with(&world, &StableOptions::for_world(&world))?;
        let dyn_ms = t1.elapsed().as_secs_f64() * 1e3;
        eng["dynamic"] = json!({
            "findings": dy.report.findings.iter().map(finding_json).collect::<Vec<_>>(),
            "nominal": dy.nominal.bodies.iter().map(|b| json!({
                "body": b.name, "verdict": b.verdict.tag(), "disp": b.disp, "tilt": b.tilt,
                "final_pose": posej(&b.final_pose)
            })).collect::<Vec<_>>(),
            "nominal_how": prov_json(&dy.nominal.how),
            "ensemble": dy.ensemble.bodies.iter().map(|b| json!({
                "body": b.name, "majority": b.majority.tag(), "counts": b.counts, "mixed": b.mixed,
                "sensitivity": b.sensitivity
            })).collect::<Vec<_>>(),
            "ensemble_n": dy.ensemble.n,
            "ensemble_profile": dy.ensemble.profile,
            "ensemble_how": prov_json(&dy.ensemble.how),
            "wall_ms": dyn_ms,
        });
    }
    doc["engine"] = eng;
    Ok(doc)
}

// ------------------------------------------------------------------ T3c: provenance probes

/// Deliberately broken or unusual meshes: `(name, mesh, physically closed solid?)`.
fn broken_meshes() -> Vec<(String, TriMeshData, &'static str)> {
    let b = box_mesh(V3::new(0.2, 0.15, 0.1));
    let mut open = b.clone();
    open.tris.pop();
    let mut flipped = b.clone();
    flipped.tris[3] = [flipped.tris[3][0], flipped.tris[3][2], flipped.tris[3][1]];
    let mut dup = b.clone();
    let t = dup.tris[0];
    dup.tris.push(t);
    let flat = TriMeshData {
        verts: vec![
            V3::new(0.0, 0.0, 0.0),
            V3::new(1.0, 0.0, 0.0),
            V3::new(1.0, 1.0, 0.0),
            V3::new(0.0, 1.0, 0.0),
        ],
        tris: vec![[0, 1, 2], [0, 2, 3], [0, 2, 1], [0, 3, 2]],
        watertight: true,
    };
    let overlap = merge(
        &box_mesh(V3::new(0.2, 0.2, 0.2)),
        &transform_mesh(
            &box_mesh(V3::new(0.2, 0.2, 0.2)),
            &Pose::from_translation(V3::new(0.2, 0.0, 0.0)),
        ),
    );
    let mut open_claims = b.clone();
    open_claims.tris.truncate(10);
    open_claims.watertight = true; // the caller's flag must be ignored
    vec![
        ("open_box_one_tri_missing".into(), open, "open"),
        ("flipped_one_triangle".into(), flipped, "bad_winding"),
        ("duplicated_triangle".into(), dup, "non_manifold"),
        ("flat_zero_volume".into(), flat, "flat"),
        (
            "open_box_flag_claims_watertight".into(),
            open_claims,
            "open",
        ),
        (
            "overlapping_closed_shells".into(),
            overlap,
            "self_intersecting",
        ),
        (
            "split_seam_box".into(),
            split_box(V3::new(0.2, 0.15, 0.1)),
            "closed",
        ),
        ("inward_wound_box".into(), invert(&b), "closed"),
        ("closed_box".into(), b, "closed"),
    ]
}

fn t3_prov_docs() -> Res<Vec<Value>> {
    let mut docs = Vec::new();
    // 1. Mass answers for unusual meshes, also through finalize_body and the oracle queries.
    for (name, m, class) in broken_meshes() {
        let mut rec = mass_record(&name, &m, 700.0);
        rec["suite"] = json!("t3prov");
        rec["class"] = json!(class);
        let wr = rules(earth(), 0);
        let spec = BodySpec {
            name: name.clone(),
            mesh: m.clone(),
            pose: Pose::from_translation(V3::new(0.0, 0.0, 0.5)),
            kind: Some(BodyKind::Dynamic),
            mass: None,
            friction: Some(0.5),
            restitution: Some(0.0),
            material: Some("wood".into()),
        };
        let body = finalize_body(spec, &wr, &BuildParams::default());
        let world = World {
            rules: wr,
            bodies: vec![body],
            characters: Vec::new(),
            fps: 24.0,
            frame_start: 1,
        };
        let qm = oracle::mass(&world, &name)?;
        let qc = oracle::com(&world, &name)?;
        let qi = oracle::inertia(&world, &name)?;
        rec["oracle_answers"] = json!({
            "mass": prov_json(&qm.how), "com": prov_json(&qc.how), "inertia": prov_json(&qi.how),
            "body_notes": world.bodies[0].notes,
            "check_after_finalize": check_mesh(&world.bodies[0].mesh).watertight,
        });
        docs.push(rec);
    }
    // 2. A toppling body whose mass is estimated (open mesh): static finding must not be exact.
    {
        let wr = rules(earth(), 0);
        let mut open = box_mesh(V3::new(0.1, 0.1, 0.2));
        open.tris.truncate(10); // top face missing
        let fl = finalize_body(
            BodySpec {
                name: "floor".into(),
                mesh: box_mesh(V3::new(1.0, 1.0, 0.05)),
                pose: Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
                kind: Some(BodyKind::Static),
                mass: None,
                friction: Some(0.6),
                restitution: Some(0.0),
                material: None,
            },
            &wr,
            &BuildParams::default(),
        );
        let ped = finalize_body(
            BodySpec {
                name: "pedestal".into(),
                mesh: box_mesh(V3::new(0.03, 0.03, 0.2)),
                pose: Pose::from_translation(V3::new(0.0, 0.0, 0.2)),
                kind: Some(BodyKind::Static),
                mass: None,
                friction: Some(0.6),
                restitution: Some(0.0),
                material: None,
            },
            &wr,
            &BuildParams::default(),
        );
        let item = finalize_body(
            BodySpec {
                name: "open_item".into(),
                mesh: open,
                pose: Pose::from_translation(V3::new(0.08, 0.0, 0.6)),
                kind: Some(BodyKind::Dynamic),
                mass: Some(1.0),
                friction: Some(0.6),
                restitution: Some(0.0),
                material: None,
            },
            &wr,
            &BuildParams::default(),
        );
        let world = World {
            rules: wr,
            bodies: vec![fl, ped, item],
            characters: Vec::new(),
            fps: 24.0,
            frame_start: 1,
        };
        let st = stable_static(&world);
        let dy = stable_with(&world, &StableOptions::for_world(&world))?;
        docs.push(json!({
            "suite": "t3prov",
            "id": "toppling_open_mesh_body",
            "class": "estimated_mass_finding",
            "mass_how": prov_json(&world.bodies[2].mass.how),
            "static_findings": st.findings.iter().map(finding_json).collect::<Vec<_>>(),
            "dynamic_findings": dy.report.findings.iter().map(finding_json).collect::<Vec<_>>(),
        }));
    }
    // 3. A clearly stable scene: what does a silent "stable" answer carry?
    {
        let wr = rules(earth(), 0);
        let mut s = Scene::new("t3prov", "silent", "silent", wr.clone());
        s.defs.push(floor(&wr, 0.6));
        s.defs.push(make_box(
            "crate",
            V3::new(0.2, 0.2, 0.1),
            Pose::from_translation(V3::new(0.0, 0.0, 0.1)),
            BodyKind::Dynamic,
            Some(5.0),
            0.6,
            0.0,
            &wr,
        ));
        let world = s.world();
        let st = stable_static(&world);
        let dy = stable_with(&world, &StableOptions::for_world(&world))?;
        docs.push(json!({
            "suite": "t3prov",
            "id": "silent_stable_scene",
            "class": "silent_answer",
            "static_findings": st.findings.iter().map(finding_json).collect::<Vec<_>>(),
            "dynamic_findings": dy.report.findings.iter().map(finding_json).collect::<Vec<_>>(),
            "dynamic_nominal_how": prov_json(&dy.nominal.how),
            "dynamic_ensemble_how": prov_json(&dy.ensemble.how),
        }));
    }
    Ok(docs)
}

// ------------------------------------------------------------------ repro: sleeping past the tipping point

/// A box (w 0.2, h 0.4, μ 0.8) released at rest on its bottom edge `delta` degrees past the
/// critical angle `atan(w/h)` is past its balance point and must topple. Runs `simulate`
/// with the production `accurate` profile (sleeping on) and with sleeping off, and the
/// `settle` query, and reports the final tilt and whether the engine put the body to sleep.
fn repro_sleep() -> Res<Vec<Value>> {
    use forma_world::sim::{settle, SettleOptions};
    let mut out = Vec::new();
    for delta in [0.05f64, 0.1, 0.25, 0.5, 1.0, 2.0] {
        let wr = rules(earth(), 7);
        let half = V3::new(0.1, 0.1, 0.2);
        let tc = libm::atan(half.x / half.z);
        let a = tc + delta.to_radians();
        let rot = qaa(V3::Y, a);
        let centre = -(rot * V3::new(half.x, 0.0, -half.z));
        let mut s = Scene::new(
            "repro",
            format!("edge_past_critical_{delta}deg"),
            "repro",
            wr.clone(),
        );
        s.defs.push(floor(&wr, 0.8));
        s.defs.push(make_box(
            "block",
            half,
            Pose::from_parts(centre, rot),
            BodyKind::Dynamic,
            Some(1.0),
            0.8,
            0.0,
            &wr,
        ));
        let world = s.world();
        let mut row = json!({"delta_deg": delta, "release_tilt_deg": a.to_degrees(), "critical_deg": tc.to_degrees()});
        for (tag, prof) in [
            ("sleep_on", SimProfile::accurate()),
            ("sleep_off", SimProfile::accurate().without_sleep()),
        ] {
            let tr = simulate(
                &world,
                &SimOptions {
                    duration: 5.0,
                    fps: 10.0,
                    profile: prof,
                    contact_events: false,
                    ..SimOptions::default()
                },
            )?;
            let q = tr.frames.last().ok_or("empty")?[1].rotation;
            let tilt = forma_world::sim::queries::vec_angle(q * V3::Z, V3::Z).to_degrees();
            row[tag] = json!({"final_tilt_deg": tilt});
        }
        let st = settle(&world, &SettleOptions::default())?;
        if let Some(b) = st.bodies.first() {
            row["settle_query"] = json!({
                "verdict": b.verdict.tag(), "tilt_deg": b.tilt.to_degrees(), "asleep": b.asleep,
                "t_end": st.t_end,
            });
        }
        out.push(row);
    }
    Ok(out)
}

/// A sphere (r 0.03) falls from 0.4 m above the top of a static box, its centre offset
/// diagonally from the box's vertical edge so that the closest approach to the edge is
/// `gap` (it never touches geometrically). Reports the horizontal speed it picks up.
fn repro_graze() -> Res<Vec<Value>> {
    let mut out = Vec::new();
    for gap_mm in [0.25f64, 0.5, 1.0, 1.5, 2.0, 3.0, 5.0] {
        let wr = rules(earth(), 11);
        let r = 0.03;
        let off = (r + gap_mm * 1e-3) / std::f64::consts::SQRT_2;
        let mut s = Scene::new("repro", format!("graze_{gap_mm}mm"), "repro", wr.clone());
        s.defs.push(make_box(
            "block",
            V3::new(0.1, 0.1, 0.1),
            Pose::from_translation(V3::new(0.0, 0.0, 0.1)),
            BodyKind::Static,
            None,
            0.5,
            0.0,
            &wr,
        ));
        s.defs.push(make_sphere(
            "ball",
            r,
            0.1,
            Pose::from_translation(V3::new(0.1 + off, 0.1 + off, 0.6)),
            0.5,
            0.0,
        ));
        let mut box_world = s.world();
        box_world.bodies[0].collider = ColliderShape::Box {
            half: V3::new(0.1, 0.1, 0.1),
        };
        for (tag, prof, world) in [
            ("accurate", SimProfile::accurate(), s.world()),
            ("fast", SimProfile::fast(), s.world()),
            (
                "accurate_static_box_collider",
                SimProfile::accurate(),
                box_world.clone(),
            ),
        ] {
            let tr = simulate(
                &world,
                &SimOptions {
                    duration: 0.6,
                    fps: 60.0,
                    profile: prof,
                    contact_events: false,
                    ..SimOptions::default()
                },
            )?;
            let n = tr.frames.len();
            let (a, b) = (
                tr.frames[n - 2][1].translation,
                tr.frames[n - 1][1].translation,
            );
            let v = (b - a) * 60.0;
            let row = json!({"gap_mm": gap_mm, "profile": tag,
                "horizontal_speed_m_s": (v.x * v.x + v.y * v.y).sqrt(),
                "final_xy": [b.x, b.y], "start_xy": [0.1 + off, 0.1 + off]});
            out.push(row);
        }
    }
    Ok(out)
}

/// Diagnostic: the dynamic oracle's ensemble on one T3 placement under different profiles and
/// perturbation settings, plus single unperturbed `settle` runs per profile.
fn diag_ensemble(fam: usize, seed: u64) -> Res<Vec<Value>> {
    use forma_world::sim::{ensemble, settle, EnsembleOptions, Perturbation, SettleOptions};
    let s = t3_scene(fam, seed, 0);
    let world = s.world();
    let mut out = Vec::new();
    for (pname, prof) in [
        ("accurate", SimProfile::accurate()),
        ("fast", SimProfile::fast()),
        ("fast_nosleep", SimProfile::fast().without_sleep()),
        ("stiff_stack", SimProfile::stiff_stack()),
    ] {
        let so = SettleOptions {
            profile: prof.clone(),
            max_time: 5.0,
            ..SettleOptions::default()
        };
        let st = settle(&world, &so)?;
        out.push(
            json!({"run": "settle_unperturbed", "profile": pname, "t_end": st.t_end,
            "bodies": st.bodies.iter().map(|b| json!({"body": b.name, "verdict": b.verdict.tag(),
                "disp_cm": b.disp * 100.0, "tilt_deg": b.tilt.to_degrees()})).collect::<Vec<_>>()}),
        );
        for (perturb_name, pert) in [
            ("default", Perturbation::default()),
            ("none", Perturbation::none()),
            (
                "pose_only",
                Perturbation {
                    friction_ln_sigma: 0.0,
                    restitution_abs: 0.0,
                    mass_rel: 0.0,
                    com_frac: 0.0,
                    ..Perturbation::default()
                },
            ),
            (
                "com_only",
                Perturbation {
                    com_frac: 0.01,
                    ..Perturbation::none()
                },
            ),
        ] {
            let mut eo = EnsembleOptions {
                seed: world.rules.seed,
                perturb: pert,
                n: 32,
                ..EnsembleOptions::default()
            };
            eo.settle.profile = prof.clone();
            let rep = ensemble(&world, &eo)?;
            out.push(json!({"run": "ensemble", "profile": pname, "perturb": perturb_name,
                "bodies": rep.bodies.iter().map(|b| json!({"body": b.name, "majority": b.majority.tag(), "counts": b.counts})).collect::<Vec<_>>()}));
        }
    }
    Ok(out)
}

// ------------------------------------------------------------------ main

fn arg_value(args: &[String], key: &str) -> Option<String> {
    args.iter()
        .position(|a| a == key)
        .and_then(|i| args.get(i + 1).cloned())
}

fn main() -> Res<()> {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).cloned().unwrap_or_default();
    let out_path = arg_value(&args, "--out").ok_or("--out FILE is required")?;
    let variants: u32 = arg_value(&args, "--variants")
        .map(|v| v.parse())
        .transpose()?
        .unwrap_or(6);
    let per_family: u64 = arg_value(&args, "--per-family")
        .map(|v| v.parse())
        .transpose()?
        .unwrap_or(0);
    // Diagnostic only: the same scenes with engine sleeping disabled.
    let no_sleep = args.iter().any(|a| a == "--no-sleep");
    let mut out = BufWriter::new(File::create(&out_path)?);
    let mut emit = |v: Value| -> Res<()> {
        serde_json::to_writer(&mut out, &v)?;
        out.write_all(b"\n")?;
        Ok(())
    };
    match cmd.as_str() {
        "t1" => {
            for s in t1_scenes() {
                eprintln!("t1 {}", s.id);
                emit(s.run()?)?;
            }
        }
        "t2" => {
            let n = if per_family > 0 { per_family } else { 12 };
            for (fi, fam) in T2_FAMILIES.iter().enumerate() {
                for seed in 0..n {
                    for v in 0..=variants {
                        let mut s = t2_scene(fi, seed, v);
                        if no_sleep {
                            s.profile = s.profile.clone().without_sleep();
                            s.id = format!("{}_nosleep", s.id);
                        }
                        if v == 0 {
                            eprintln!("t2 {fam} {seed}");
                        }
                        emit(s.run()?)?;
                    }
                }
            }
        }
        "t3mass" => {
            let mut r = Rng::stream(0x7E57_0004, 0);
            for (name, m) in t3_meshes()? {
                emit(mass_record(&name, &m, r.range(100.0, 8000.0)))?;
            }
        }
        "t3stab" => {
            let n = if per_family > 0 { per_family } else { 50 };
            let with_dynamic = !args.iter().any(|a| a == "--no-dynamic");
            for (fi, fam) in T3_FAMILIES.iter().enumerate() {
                for seed in 0..n {
                    eprintln!("t3stab {fam} {seed}");
                    emit(t3_stab_doc(&t3_scene(fi, seed, 0), with_dynamic)?)?;
                    for v in 1..=variants {
                        let mut d = t3_scene(fi, seed, v).describe();
                        d["engine"] = Value::Null;
                        emit(d)?;
                    }
                }
            }
        }
        "repro-sleep" => {
            for d in repro_sleep()? {
                emit(d)?;
            }
        }
        "repro-graze" => {
            for d in repro_graze()? {
                emit(d)?;
            }
        }
        "diag-ensemble" => {
            let fam: usize = arg_value(&args, "--family")
                .map(|v| v.parse())
                .transpose()?
                .unwrap_or(1);
            let seed: u64 = arg_value(&args, "--seed")
                .map(|v| v.parse())
                .transpose()?
                .unwrap_or(43);
            for d in diag_ensemble(fam, seed)? {
                emit(d)?;
            }
        }
        "t3prov" => {
            for d in t3_prov_docs()? {
                emit(d)?;
            }
        }
        _ => {
            return Err(format!(
                "unknown command '{cmd}' (t1 | t2 | t3mass | t3stab | t3prov) --out FILE"
            )
            .into())
        }
    }
    Ok(())
}
