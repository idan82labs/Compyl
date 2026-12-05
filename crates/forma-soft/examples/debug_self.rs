//! Debug aid: run the sphere drape until the referee finds a self-intersection, then report
//! the offending pairs and whether the solver had them as candidates.
use forma_soft::coupling::NoRigid;
use forma_soft::material::Fabric;
use forma_soft::metrics;
use forma_soft::scenes;

fn main() {
    let n: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(41);
    let mut s = scenes::drape_sphere::<f64>(n, &Fabric::cotton(), true);
    let ns = s.world.params.substeps;
    let h = s.dt / ns as f64;
    for step in 0..(ns * 60) {
        // one substep at a time
        s.world.params.substeps = 1;
        s.world.step(h, &mut NoRigid);
        let pos: Vec<_> = (0..s.world.model.n())
            .map(|i| s.world.model.x.get(i))
            .collect();
        let k = metrics::self_intersections(&pos, &s.world.model.tris, &s.world.model.edges);
        if k > 0 {
            println!(
                "substep {step}: {k} crossings, pairs {} stats {:?}",
                s.world.selfcol.pairs.len(),
                s.world.selfcol.stats
            );
            // find crossing edges and tris
            let m = &s.world.model;
            let mut shown = 0;
            for (ei, e) in m.edges.iter().enumerate() {
                for (ti, t) in m.tris.iter().enumerate() {
                    if t.contains(&e[0]) || t.contains(&e[1]) {
                        continue;
                    }
                    let (p, q) = (pos[e[0] as usize], pos[e[1] as usize]);
                    if metrics::segment_crosses_triangle(
                        p,
                        q,
                        pos[t[0] as usize],
                        pos[t[1] as usize],
                        pos[t[2] as usize],
                        0.0,
                    ) {
                        let prev = &m.x_prev;
                        let had_vt = s
                            .world
                            .selfcol
                            .pairs
                            .iter()
                            .filter(|pp| {
                                !pp.ee && (pp.v[0] == e[0] || pp.v[0] == e[1]) && pp.v[1..] == t[..]
                            })
                            .count();
                        let te = [[t[0], t[1]], [t[1], t[2]], [t[2], t[0]]];
                        let had_ee = te
                            .iter()
                            .filter(|f| {
                                s.world.selfcol.pairs.iter().any(|pp| {
                                    pp.ee && {
                                        let a = [pp.v[0].min(pp.v[1]), pp.v[0].max(pp.v[1])];
                                        let b = [pp.v[2].min(pp.v[3]), pp.v[2].max(pp.v[3])];
                                        let x = [e[0].min(e[1]), e[0].max(e[1])];
                                        let y = [f[0].min(f[1]), f[0].max(f[1])];
                                        (a == x && b == y) || (a == y && b == x)
                                    }
                                })
                            })
                            .count();
                        println!("  unresolved so far {}", s.world.unresolved_crossings);
                        for f in te.iter() {
                            let ids = [e[0], e[1], f[0], f[1]].map(|i| i as usize);
                            let pre = ids.map(|i| m.x_prev[i]);
                            let cur = ids.map(|i| pos[i]);
                            println!(
                                "    EE {:?}-{:?} crossed_between={} pre={:?} cur={:?}",
                                e,
                                f,
                                forma_soft::selfcol::crossed_between(true, &pre, &cur),
                                pre.map(|v| [v.x, v.y, v.z]),
                                cur.map(|v| [v.x, v.y, v.z])
                            );
                        }
                        let dprev = |i: u32| (pos[i as usize] - prev[i as usize]).norm();
                        println!("  edge {ei} {:?} x tri {ti} {:?}: vt_pairs={had_vt} ee_pairs_of_edge={had_ee} disp_e=({:.4},{:.4}) disp_t=({:.4},{:.4},{:.4}) vel_e={:.3}",
                            e, t, dprev(e[0]), dprev(e[1]), dprev(t[0]), dprev(t[1]), dprev(t[2]), m.v[e[0] as usize].norm());
                        shown += 1;
                        if shown > 6 {
                            return;
                        }
                    }
                }
            }
            return;
        }
    }
    println!("no crossing in 60 frames");
}
