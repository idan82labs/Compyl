use forma_soft::scenes;
fn main() {
    let mut s = scenes::hanging_sign::<f64>(
        std::env::var("SEG")
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(41),
    );
    if std::env::var("NOSPIN").is_ok() {
        s.rigid.bodies[0].pose.v = forma_soft::V3::zero();
    }
    if std::env::var("NOSLEEP").is_ok() {
        s.world.params.sleep = None;
    }
    println!(
        "chains {} attachments {:?}",
        s.world.model.chains.len(),
        s.world
            .attachments
            .iter()
            .map(|a| a.particle)
            .collect::<Vec<_>>()
    );
    for f in 0..60 {
        s.step();
        let b = &s.rigid.bodies[0];
        let m = &s.world.model;
        let vmax = m.v.iter().map(|v| v.norm()).fold(0.0f64, f64::max);
        let gap: f64 = s
            .world
            .attachments
            .iter()
            .map(|a| (m.x.get(a.particle) - (b.pose.p + b.pose.q.rotate(a.local))).norm())
            .fold(0.0, f64::max);
        let rl = (m.x.get(0) - m.x.get(s.world.attachments[0].particle)).norm();
        if f % 4 == 0 {
            println!("rope0 len {rl:.4} {f}: board z {:.4} v {:.3} w {:.3} | rope vmax {:.3} attach gap {:.2e}", b.pose.p.z, b.pose.v.norm(), b.pose.w.norm(), vmax, gap);
        }
    }
}
