#![expect(
    clippy::unwrap_used,
    reason = "measurement example: panics on malformed arguments"
)]
use forma_soft::material::Fabric;
use forma_soft::scenes;
fn main() {
    let n: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(141);
    let sub: usize = std::env::args()
        .nth(2)
        .and_then(|s| s.parse().ok())
        .unwrap_or(20);
    let mut s = scenes::drape_sphere::<f64>(n, &Fabric::cotton(), false);
    s.world.params.substeps = sub;
    let mode = std::env::args().nth(3).unwrap_or_default();
    if mode == "nofric" {
        for o in &mut s.world.obstacles {
            o.mu_s = 0.0;
            o.mu_k = 0.0;
        }
        for c in &mut s.world.model.contact {
            c.mu_s = 0.0;
            c.mu_k = 0.0;
        }
    }
    if mode == "noobs" {
        s.world.obstacles.clear();
    }
    if mode == "noair" {
        s.world.params.air_density = 0.0;
    }
    if let Some(w) = mode.strip_prefix("lim") {
        s.world.params.limit_passes = w.parse().unwrap_or(1);
    }
    if let Some(w) = mode.strip_prefix("sor") {
        s.world.params.sor = w.parse().unwrap_or(1.0);
    }
    for f in 0..60 {
        s.step();
        if f % 6 != 5 {
            continue;
        }
        let m = &s.world.model;
        let mut st: Vec<(f64, f64)> = m
            .membranes
            .items
            .iter()
            .map(|c| {
                let p = [
                    m.x.get(c.v[0] as usize),
                    m.x.get(c.v[1] as usize),
                    m.x.get(c.v[2] as usize),
                ];
                let f0 = p[0] * c.c[0][0] + p[1] * c.c[1][0] + p[2] * c.c[2][0];
                let f1 = p[0] * c.c[0][1] + p[1] * c.c[1][1] + p[2] * c.c[2][1];
                let cen = (p[0] + p[1] + p[2]) * (1.0 / 3.0);
                ((f0.norm() - 1.0).max(f1.norm() - 1.0), cen.z)
            })
            .collect();
        st.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        let q = |f: f64| st[((st.len() - 1) as f64 * f) as usize].0;
        println!(
            "frame {f}: p50 {:.2e} p99 {:.2e} p99.9 {:.2e} max {:.2e} at z={:.3}",
            q(0.5),
            q(0.99),
            q(0.999),
            st.last().unwrap().0,
            st.last().unwrap().1
        );
    }
}
