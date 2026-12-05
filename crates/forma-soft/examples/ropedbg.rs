use forma_soft::scenes;
fn main() {
    let mut s = scenes::rope_lifts_mass::<f64>(41);
    for f in 0..120 {
        s.step();
        let b = &s.rigid.bodies[0];
        let m = &s.world.model;
        let vmax = m.v.iter().map(|v| v.norm()).fold(0.0f64, f64::max);
        let top = m.x.get(0);
        let end = m.x.get(m.n() - 1);
        println!(
            "{f}: body z {:.4} vz {:.4} | top z {:.4} end z {:.4} gap {:.2e} vmax {:.3}",
            b.pose.p.z,
            b.pose.v.z,
            top.z,
            end.z,
            (end - (b.pose.p + b.pose.q.rotate(s.world.attachments[0].local))).norm(),
            vmax
        );
    }
}
