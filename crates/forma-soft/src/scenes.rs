//! Standard scenarios used by the gates, the benchmark binary and the evidence renders. Each
//! returns a [`Scene`]: the soft world, its rigid side and the frame timing.

use crate::collide::{Geom, Obstacle, Pose};
use crate::coupling::{Body, RigidSet};
use crate::material::{Fabric, Rope};
use crate::mesh::{rope_line, ClothMesh, Frame};
use crate::model::{ClothOptions, SceneBuilder};
use crate::real::{Real, V3};
use crate::world::{Params, SleepParams, SoftWorld};

/// A runnable scenario.
pub struct Scene<R: Real> {
    pub name: &'static str,
    pub world: SoftWorld<R>,
    pub rigid: RigidSet<R>,
    /// Frame length (s): 30 fps output unless stated.
    pub dt: f64,
    /// Seconds to simulate for the standard run.
    pub duration: f64,
}

impl<R: Real> Scene<R> {
    pub fn step(&mut self) {
        let dt = self.dt;
        self.world.step(dt, &mut self.rigid);
    }
}

fn ground<R: Real>(mu: f64) -> Obstacle<R> {
    Obstacle::new("ground", Geom::Plane, Pose::at(V3::zero()), mu, 0.8 * mu)
}

/// Square cloth of `n × n` vertices and side `size` centred above (0, 0) at height `z`.
pub fn square(size: f64, n: usize, z: f64) -> ClothMesh {
    ClothMesh::grid(
        size,
        size,
        n,
        n,
        Frame::horizontal([-0.5 * size, -0.5 * size, z]),
    )
}

/// Cloth dropped on a sphere: 1.2 m square, sphere r = 0.3 m on the ground.
pub fn drape_sphere<R: Real>(n: usize, fabric: &Fabric, self_collision: bool) -> Scene<R> {
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &square(1.2, n, 0.66),
        fabric,
        &ClothOptions {
            name: "cloth".into(),
            ..Default::default()
        },
    );
    let mut w = SoftWorld::new(
        b.build(),
        Params {
            self_collision,
            ..Default::default()
        },
    );
    w.obstacles.push(Obstacle::new(
        "sphere",
        Geom::Sphere { r: R::f(0.3) },
        Pose::at(V3::from_f64([0.0, 0.0, 0.3])),
        0.4,
        0.3,
    ));
    w.obstacles.push(ground(0.5));
    Scene {
        name: "drape_sphere",
        world: w,
        rigid: RigidSet::new(),
        dt: 1.0 / 30.0,
        duration: 3.0,
    }
}

/// Cloth dropped on a box (0.5 m cube on the ground).
pub fn drape_box<R: Real>(n: usize, fabric: &Fabric, self_collision: bool) -> Scene<R> {
    let mut b = SceneBuilder::new();
    b.add_cloth(&square(1.2, n, 0.56), fabric, &ClothOptions::default());
    let mut w = SoftWorld::new(
        b.build(),
        Params {
            self_collision,
            sleep: Some(SleepParams::default()),
            ..Default::default()
        },
    );
    w.obstacles.push(Obstacle::new(
        "box",
        Geom::Box {
            h: V3::splat(R::f(0.25)),
            round: R::f(0.005),
        },
        Pose::at(V3::from_f64([0.0, 0.0, 0.25])),
        0.4,
        0.3,
    ));
    w.obstacles.push(ground(0.5));
    Scene {
        name: "drape_box",
        world: w,
        rigid: RigidSet::new(),
        dt: 1.0 / 30.0,
        duration: 6.0,
    }
}

/// Tablecloth: 1.8 × 1.4 m cotton over a 1.2 × 0.8 m table top at 0.75 m.
pub fn tablecloth<R: Real>(nu: usize, fabric: &Fabric, self_collision: bool) -> Scene<R> {
    let nv = ((nu as f64) * 1.4 / 1.8).round() as usize;
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &ClothMesh::grid(1.8, 1.4, nu, nv, Frame::horizontal([-0.9, -0.7, 0.80])),
        fabric,
        &ClothOptions::default(),
    );
    let mut w = SoftWorld::new(
        b.build(),
        Params {
            self_collision,
            sleep: Some(SleepParams::default()),
            ..Default::default()
        },
    );
    w.obstacles.push(Obstacle::new(
        "table",
        Geom::Box {
            h: V3::from_f64([0.6, 0.4, 0.02]),
            round: R::f(0.004),
        },
        Pose::at(V3::from_f64([0.0, 0.0, 0.73])),
        0.4,
        0.3,
    ));
    w.obstacles.push(ground(0.5));
    Scene {
        name: "tablecloth",
        world: w,
        rigid: RigidSet::new(),
        dt: 1.0 / 30.0,
        duration: 4.0,
    }
}

/// Flag 1.5 × 1.0 m pinned along its hoist edge, wind 8 m/s along +X with 30 % gusts.
pub fn flag<R: Real>(nu: usize, fabric: &Fabric) -> Scene<R> {
    let nv = ((nu as f64) * 1.0 / 1.5).round().max(2.0) as usize;
    let mesh = ClothMesh::grid(1.5, 1.0, nu, nv, Frame::vertical([0.0, 0.0, 3.0]));
    let mut b = SceneBuilder::new();
    b.add_cloth(&mesh, fabric, &ClothOptions::default());
    for i in mesh.select(|uv| uv[0] < 1e-9) {
        b.pin(i as usize);
    }
    let mut w = SoftWorld::new(
        b.build(),
        Params {
            self_collision: true,
            wind: [8.0, 0.0, 0.0],
            gust: 0.3,
            ..Default::default()
        },
    );
    w.obstacles.push(Obstacle::new(
        "pole",
        Geom::Capsule {
            hl: R::f(1.6),
            r: R::f(0.02),
        },
        Pose::at(V3::from_f64([-0.025, 0.0, 1.6])),
        0.3,
        0.2,
    ));
    Scene {
        name: "flag",
        world: w,
        rigid: RigidSet::new(),
        dt: 1.0 / 30.0,
        duration: 4.0,
    }
}

/// Hanging sign: a 0.6 × 0.4 × 0.02 m, 2 kg board hung from two hooks by two 0.5 m ropes.
pub fn hanging_sign<R: Real>(segments: usize) -> Scene<R> {
    let mut rope = Rope::polyester_10mm();
    if std::env::var("NOEI").is_ok() {
        rope.ei = 0.0;
    }
    let mut b = SceneBuilder::new();
    let hooks = [[-0.25, 0.0, 2.0], [0.25, 0.0, 2.0]];
    let mut ends = Vec::new();
    for (k, hk) in hooks.iter().enumerate() {
        let bottom = [hk[0], 0.0, 1.5];
        let base = b.add_rope(
            &rope_line(*hk, bottom, segments),
            &rope,
            if k == 0 { "rope_l" } else { "rope_r" },
        );
        b.pin(base);
        ends.push(base + segments);
    }
    let mut rigid = RigidSet::new();
    // board top at z = 1.5, pushed 3 cm sideways so it swings
    let mut board = Body::cuboid("sign", [0.3, 0.01, 0.2], 2.0, [0.0, 0.0, 1.3]);
    board.pose.v = V3::from_f64([0.0, 0.4, 0.0]);
    let bi = rigid.add(board);
    let mut w = SoftWorld::new(
        b.build(),
        Params {
            sleep: Some(SleepParams::default()),
            ..Default::default()
        },
    );
    for e in ends {
        w.attach(e, bi, &rigid);
    }
    Scene {
        name: "hanging_sign",
        world: w,
        rigid,
        dt: 1.0 / 30.0,
        duration: 4.0,
    }
}

/// Five 0.8 m sheets dropped flat, 3 cm apart, onto a 0.4 m box (layering stability).
pub fn stack<R: Real>(n: usize, fabric: &Fabric) -> Scene<R> {
    let mut b = SceneBuilder::new();
    for k in 0..5 {
        let z = 0.44 + 0.03 * k as f64;
        let mut m = square(0.8, n, z);
        // rotate alternate sheets by a few degrees so the folds differ
        let a = 0.15 * k as f64;
        for p in &mut m.pos {
            let (x, y) = (p[0], p[1]);
            p[0] = x * a.cos() - y * a.sin();
            p[1] = x * a.sin() + y * a.cos();
        }
        b.add_cloth(
            &m,
            fabric,
            &ClothOptions {
                name: format!("sheet{k}"),
                ..Default::default()
            },
        );
    }
    let mut w = SoftWorld::new(
        b.build(),
        Params {
            self_collision: true,
            sleep: Some(SleepParams::default()),
            ..Default::default()
        },
    );
    w.obstacles.push(Obstacle::new(
        "box",
        Geom::Box {
            h: V3::from_f64([0.2, 0.2, 0.2]),
            round: R::f(0.005),
        },
        Pose::at(V3::from_f64([0.0, 0.0, 0.2])),
        0.4,
        0.3,
    ));
    w.obstacles.push(ground(0.5));
    Scene {
        name: "stack",
        world: w,
        rigid: RigidSet::new(),
        dt: 1.0 / 30.0,
        duration: 4.0,
    }
}

/// A 0.3 kg box (0.15 m cube) dropped onto a 1 m cotton square held at its four corners.
pub fn box_on_held_cloth<R: Real>(n: usize, fabric: &Fabric) -> Scene<R> {
    let mesh = square(1.0, n, 1.0);
    let mut b = SceneBuilder::new();
    b.add_cloth(&mesh, fabric, &ClothOptions::default());
    let corners = mesh
        .select(|uv| (uv[0] < 1e-9 || uv[0] > 1.0 - 1e-9) && (uv[1] < 1e-9 || uv[1] > 1.0 - 1e-9));
    for c in corners {
        b.pin(c as usize);
    }
    b.tethers(
        0,
        1.0 + crate::model::LONG_RANGE_TENSION / fabric.stretch_u.min(fabric.stretch_v),
    );
    let mut rigid = RigidSet::new();
    rigid.add(Body::cuboid(
        "box",
        [0.075, 0.075, 0.075],
        0.3,
        [0.0, 0.0, 1.2],
    ));
    let w = SoftWorld::new(
        b.build(),
        Params {
            self_collision: true,
            sleep: Some(SleepParams::default()),
            ..Default::default()
        },
    );
    Scene {
        name: "box_on_held_cloth",
        world: w,
        rigid,
        dt: 1.0 / 30.0,
        duration: 3.0,
    }
}

/// A cloth lying on the ground, one edge attached to a kinematic bar that drags it along +X
/// at 0.5 m/s for 2 s and then stops.
pub fn cloth_dragged<R: Real>(n: usize, fabric: &Fabric) -> Scene<R> {
    let mesh = square(1.0, n, 0.003);
    let mut b = SceneBuilder::new();
    b.add_cloth(&mesh, fabric, &ClothOptions::default());
    let mut rigid = RigidSet::new();
    let bar = rigid.add(
        Body::cuboid("bar", [0.02, 0.6, 0.02], 1.0, [0.52, 0.0, 0.03])
            .make_kinematic([0.5, 0.0, 0.0]),
    );
    let mut w = SoftWorld::new(
        b.build(),
        Params {
            self_collision: true,
            sleep: Some(SleepParams::default()),
            ..Default::default()
        },
    );
    for i in mesh.select(|uv| uv[0] > 1.0 - 1e-9) {
        w.attach(i as usize, bar, &rigid);
    }
    w.obstacles.push(ground(0.5));
    Scene {
        name: "cloth_dragged",
        world: w,
        rigid,
        dt: 1.0 / 30.0,
        duration: 4.0,
    }
}

/// A rope whose top is pulled up at 0.2 m/s lifts a 1 kg box off the ground.
pub fn rope_lifts_mass<R: Real>(segments: usize) -> Scene<R> {
    let mut rope = Rope::polyester_10mm();
    if std::env::var("NOEI").is_ok() {
        rope.ei = 0.0;
    }
    let mut b = SceneBuilder::new();
    let base = b.add_rope(
        &rope_line([0.0, 0.0, 1.1], [0.0, 0.0, 0.1], segments),
        &rope,
        "rope",
    );
    b.pin(base);
    let mut rigid = RigidSet::new();
    let bx = rigid.add(Body::cuboid(
        "mass",
        [0.05, 0.05, 0.05],
        1.0,
        [0.0, 0.0, 0.05],
    ));
    rigid.ground = Some((R::ZERO, R::f(0.6), R::f(0.5)));
    let mut w = SoftWorld::new(
        b.build(),
        Params {
            sleep: Some(SleepParams::default()),
            ..Default::default()
        },
    );
    w.attach(base + segments, bx, &rigid);
    w.kin_vel[base] = V3::from_f64([0.0, 0.0, 0.2]);
    Scene {
        name: "rope_lifts_mass",
        world: w,
        rigid,
        dt: 1.0 / 30.0,
        duration: 4.0,
    }
}
