//! Referee for OBJ frame sequences from either solver (ours: `soft2-bench --obj`; Blender:
//! `bench/world/soft2/blender_cloth.py --out`): per frame, edge–triangle self-intersections of
//! the cloth, vertices inside the scene's obstacles (signed distance < 0), and the largest
//! vertex speed between consecutive frames (30 fps). Independent of both solvers' collision
//! code (`metrics.rs`: own grid, own orientation predicate).
//!
//! cargo run --release -p forma-soft --example referee -- <scene> <dir> [every]
use forma_soft::material::Fabric;
use forma_soft::mesh::edges_and_hinges;
use forma_soft::metrics;
use forma_soft::scenes;
use forma_soft::V3;

/// Vertices and triangles of one OBJ frame.
type Frame = (Vec<V3<f64>>, Vec<[u32; 3]>);

fn read(path: &str) -> Option<Frame> {
    let s = std::fs::read_to_string(path).ok()?;
    let mut v = Vec::new();
    let mut t = Vec::new();
    for l in s.lines() {
        let mut it = l.split_whitespace();
        match it.next() {
            Some("v") => {
                let c: Vec<f64> = it.take(3).filter_map(|x| x.parse().ok()).collect();
                v.push(V3::new(c[0], c[1], c[2]));
            }
            Some("f") => {
                let c: Vec<u32> = it
                    .filter_map(|x| x.split('/').next()?.parse::<u32>().ok())
                    .collect();
                for k in 1..c.len() - 1 {
                    t.push([c[0] - 1, c[k] - 1, c[k + 1] - 1]);
                }
            }
            _ => {}
        }
    }
    Some((v, t))
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let scene = a.get(1).cloned().unwrap_or_default();
    let dir = a.get(2).cloned().unwrap_or_default();
    let every: usize = a.get(3).and_then(|s| s.parse().ok()).unwrap_or(1);
    let fab = Fabric::cotton();
    let obstacles = match scene.as_str() {
        "drape_sphere" => scenes::drape_sphere::<f64>(5, &fab, false).world.obstacles,
        "drape_box" => scenes::drape_box::<f64>(5, &fab, false).world.obstacles,
        "tablecloth" => scenes::tablecloth::<f64>(5, &fab, false).world.obstacles,
        "stack" => scenes::stack::<f64>(5, &fab).world.obstacles,
        _ => Vec::new(),
    };
    let mut prev: Option<Vec<V3<f64>>> = None;
    let mut f = 0;
    let (mut worst_x, mut worst_p, mut frames) = (0usize, 0usize, 0usize);
    let mut last_speed = 0.0;
    while let Some((v, t)) = read(&format!("{dir}/f{f:04}.obj")) {
        let (edges, _) = edges_and_hinges(&t);
        let x = metrics::self_intersections(&v, &t, &edges);
        let p = metrics::obstacle_penetrations(&v, &obstacles, 0.0);
        let speed = prev
            .as_ref()
            .map(|q| {
                q.iter()
                    .zip(&v)
                    .map(|(a, b)| (*a - *b).norm())
                    .fold(0.0, f64::max)
                    * 30.0
                    / every as f64
            })
            .unwrap_or(0.0);
        println!(
            "frame {f}: self_intersections {x} obstacle_penetrations {p} max_speed {speed:.4e}"
        );
        worst_x = worst_x.max(x);
        worst_p = worst_p.max(p);
        last_speed = speed;
        frames += 1;
        prev = Some(v);
        f += every;
    }
    println!("referee {scene} {dir}: frames {frames} worst_self_intersections {worst_x} worst_obstacle_penetrations {worst_p} final_max_speed {last_speed:.4e}");
}
