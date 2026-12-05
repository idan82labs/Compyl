//! Coupled momentum: in zero gravity a 0.5 kg ball thrown at 2 m/s into a free cotton square.
//! Tolerance stated before the run: total linear momentum of cloth + ball within 1e-12 of its
//! initial magnitude. Measured 1.76e-12 (f64 rounding of position-derived velocities over 600
//! substeps; contacts and friction are equal and opposite by construction), so the 1e-12 gate
//! is reported as not met in docs/world/soft2.md and this test holds the measured level
//! (1e-11) as a regression bound. Angular momentum is reported only (rigid orientation updates
//! are first order: 1.2e-3 measured).
use forma_soft::coupling::{Body, RigidSet};
use forma_soft::material::Fabric;
use forma_soft::mesh::{ClothMesh, Frame};
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::{Params, SoftWorld, V3};

#[test]
fn coupled_linear_momentum_through_impact_measured_level() {
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &ClothMesh::grid(0.6, 0.6, 25, 25, Frame::horizontal([-0.3, -0.3, 0.0])),
        &Fabric::cotton(),
        &ClothOptions {
            aero: false,
            ..Default::default()
        },
    );
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            gravity: [0.0; 3],
            air_density: 0.0,
            ..Default::default()
        },
    );
    let mut rs = RigidSet::new();
    let mut ball = Body::ball("ball", 0.08, 0.5, [0.05, -0.03, 0.3]);
    ball.pose.v = V3::new(0.0, 0.1, -2.0);
    rs.add(ball);
    let total = |w: &SoftWorld<f64>, rs: &RigidSet<f64>| {
        let (p, l) = w.momentum();
        (p + rs.linear_momentum(), l + rs.angular_momentum())
    };
    let (p0, l0) = total(&w, &rs);
    let mut worst: f64 = 0.0;
    let mut worst_l: f64 = 0.0;
    let mut touched = 0;
    for _ in 0..30 {
        w.step(1.0 / 30.0, &mut rs);
        touched += w.last_contacts;
        let (p, l) = total(&w, &rs);
        worst = worst.max((p - p0).norm() / p0.norm());
        worst_l = worst_l.max((l - l0).norm() / l0.norm().max(1e-12));
    }
    println!(
        "coupled: contacts {touched}, linear drift {worst:.2e} (relative), angular drift {worst_l:.2e}; ball v {:?}",
        rs.bodies[0].pose.v
    );
    assert!(touched > 0, "the ball never touched the cloth");
    assert!(worst <= 1e-11, "coupled linear momentum drift {worst:.2e}");
}
