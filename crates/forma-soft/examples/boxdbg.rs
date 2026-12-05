use forma_soft::material::Fabric;
use forma_soft::scenes;
fn main() {
    let mode = std::env::args().nth(1).unwrap_or_default();
    let mut s = scenes::box_on_held_cloth::<f64>(41, &Fabric::cotton());
    if mode.contains("noself") {
        s.world.params.self_collision = false;
        s.world.selfcol.enabled = false;
    }
    if mode.contains("nofeat") {
        std::env::set_var("NOFEAT", "1");
    }
    let nt = s.world.model.tether.iter().filter(|t| t.is_some()).count();
    println!(
        "tethered particles {nt}, dists {}",
        s.world.model.dists.len()
    );
    for f in 0..40 {
        s.step();
        let b = &s.rigid.bodies[0];
        let nan = (0..s.world.model.n())
            .filter(|&i| !s.world.model.x.get(i).is_finite())
            .count();
        let vmax = s
            .world
            .model
            .v
            .iter()
            .map(|v| v.norm())
            .fold(0.0f64, |a, b| if b > a || b.is_nan() { b } else { a });
        println!(
            "{f}: box z {:.4} vz {:.4} w {:.3} | cloth vmax {:.3} nan {nan} contacts {}",
            b.pose.p.z,
            b.pose.v.z,
            b.pose.w.norm(),
            vmax,
            s.world.last_contacts
        );
    }
}
