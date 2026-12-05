//! Plain-text export of trajectories for plotting against analytic curves.

use std::fmt::Write as _;

use crate::types::Trajectory;

/// Long-format CSV, one row per (frame, body):
/// `frame,t,body,x,y,z,qx,qy,qz,qw`. Numbers use Rust's shortest round-trip formatting,
/// so the file reproduces the poses bit-for-bit. Body names containing `,` or `"` are quoted.
pub fn to_csv(traj: &Trajectory) -> String {
    let mut s = String::from("frame,t,body,x,y,z,qx,qy,qz,qw\n");
    let names: Vec<String> = traj.names.iter().map(|n| quote(n)).collect();
    for (f, poses) in traj.frames.iter().enumerate() {
        let t = if traj.fps > 0.0 {
            f as f64 / traj.fps
        } else {
            0.0
        };
        for (name, p) in names.iter().zip(poses) {
            let (v, q) = (p.translation, p.rotation);
            let _ = writeln!(
                s,
                "{f},{t},{name},{},{},{},{},{},{},{}",
                v.x, v.y, v.z, q.x, q.y, q.z, q.w
            );
        }
    }
    s
}

/// CSV of contact events: `t,a,b,began,impulse,px,py,pz,nx,ny,nz`.
pub fn events_to_csv(traj: &Trajectory) -> String {
    let mut s = String::from("t,a,b,began,impulse,px,py,pz,nx,ny,nz\n");
    for e in &traj.events {
        let _ = writeln!(
            s,
            "{},{},{},{},{},{},{},{},{},{},{}",
            e.t,
            quote(&e.a),
            quote(&e.b),
            e.began,
            e.impulse,
            e.point.x,
            e.point.y,
            e.point.z,
            e.normal.x,
            e.normal.y,
            e.normal.z
        );
    }
    s
}

fn quote(n: &str) -> String {
    if n.contains([',', '"', '\n']) {
        format!("\"{}\"", n.replace('"', "\"\""))
    } else {
        n.to_string()
    }
}
