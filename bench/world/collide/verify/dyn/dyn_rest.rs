//! Round 3b: does the contact activation rule add energy or resting jitter? Bodies resting for
//! 10 s under the dynamics core's contact solver (`forma_dyn::forward::step_with`, built from the
//! lead's branch) with forma-collide's default (`Auto`) and reference manifolds.
//! Box on a static box, box on a plane, box-like mesh foot on a plane, mesh foot on a box;
//! released level, 0.5 mm above, and tilted 1° (settles onto its face).
//! Reported after 2 s of settling: max |v| (m/s), max |ω| (rad/s), drift of the centre (m) and
//! the largest rise of mechanical energy between any two later samples (J) — at rest it must not rise.

use forma_collide::patch::ManifoldMode;
use forma_collide::{CollideOptions, Collider};
use forma_dyn::{forward, mjcf, Data};

const FOOT_OBJ: &str = "v -0.1 -0.05 -0.02\nv 0.1 -0.05 -0.02\nv 0.1 0.05 -0.02\nv -0.1 0.05 -0.02\n\
v -0.1 -0.05 0.02\nv 0.1 -0.05 0.02\nv 0.1 0.05 0.02\nv -0.1 0.05 0.02\n\
v 0.03 0.01 -0.02\nv -0.04 -0.02 -0.02\nv 0.0 0.05 0.0\nv 0.1 0.0 0.01\n\
f 1 2 3\nf 1 3 4\nf 5 7 6\nf 5 8 7\nf 1 6 2\nf 1 5 6\nf 2 7 3\nf 2 6 7\nf 3 8 4\nf 3 7 8\nf 4 5 1\nf 4 8 5\n";

fn scene(kind: &str, z0: f64, tilt_deg: f64) -> String {
    let dir = std::env::temp_dir().join("collide_verify_rest");
    std::fs::create_dir_all(&dir).expect("dir");
    let obj = dir.join("foot.obj");
    std::fs::write(&obj, FOOT_OBJ).expect("obj");
    let body_geom = if kind.starts_with("mesh") {
        r#"<geom type="mesh" mesh="foot"/>"#.to_string()
    } else {
        r#"<geom type="box" size="0.1 0.05 0.02"/>"#.to_string()
    };
    let ground = if kind.ends_with("plane") {
        r#"<geom type="plane" size="0 0 1"/>"#
    } else {
        r#"<geom type="box" size="0.3 0.3 0.1" pos="0 0 -0.1"/>"#
    };
    format!(
        r#"<mujoco><compiler angle="degree"/><option timestep="0.002"/><asset><mesh name="foot" file="{}"/></asset>
        <worldbody>{ground}<body pos="0.02 -0.01 {z0}" euler="{tilt_deg} 0 0"><freejoint/>
        <inertial pos="0 0 0" mass="1" diaginertia="0.001 0.0035 0.0042"/>{body_geom}</body></worldbody></mujoco>"#,
        obj.display()
    )
}

fn energy(d: &Data) -> f64 {
    // free joint: qvel = [v (world), ω (local)]; mass 1, diagonal inertia
    let v = &d.qvel;
    let ke = 0.5 * (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) + 0.5 * (0.001 * v[3] * v[3] + 0.0035 * v[4] * v[4] + 0.0042 * v[5] * v[5]);
    ke + 9.81 * d.qpos[2]
}

fn run(kind: &str, start: &str, mode: ManifoldMode) -> String {
    let tilt = if start == "tilted1deg" { 1.0 } else { 0.0 };
    let z0 = 0.02 + if start == "above0.5mm" { 0.0005 } else { 0.0 } + if tilt > 0.0 { 0.05 * (tilt as f64).to_radians().sin() } else { 0.0 };
    let m = mjcf::load_str(&scene(kind, z0, tilt)).expect("model");
    let mut c = Collider::new(&m, CollideOptions { manifold: mode, ..CollideOptions::default() }).expect("collider");
    let mut d = Data::new(&m);
    let (mut vmax, mut wmax, mut erise, mut emin) = (0.0f64, 0.0f64, 0.0f64, f64::INFINITY);
    let mut p_settle = [0.0; 3];
    let mut ncon = 0usize;
    let steps = 5000; // 10 s
    for i in 0..steps {
        if let Err(e) = forward::step_with(&m, &mut d, &mut c) {
            return format!("{kind:<11} {start:<11} {mode:?}: step failed: {e}");
        }
        if i == 1000 {
            p_settle = [d.qpos[0], d.qpos[1], d.qpos[2]];
        }
        if i >= 1000 {
            let v = (d.qvel[0].powi(2) + d.qvel[1].powi(2) + d.qvel[2].powi(2)).sqrt();
            let w = (d.qvel[3].powi(2) + d.qvel[4].powi(2) + d.qvel[5].powi(2)).sqrt();
            vmax = vmax.max(v);
            wmax = wmax.max(w);
            let e = energy(&d);
            emin = emin.min(e);
            erise = erise.max(e - emin);
            ncon = d.contacts.len();
        }
        if !d.qpos.iter().all(|x| x.is_finite()) {
            return format!("{kind:<11} {start:<11} {mode:?}: diverged at step {i}");
        }
    }
    let drift = ((d.qpos[0] - p_settle[0]).powi(2) + (d.qpos[1] - p_settle[1]).powi(2) + (d.qpos[2] - p_settle[2]).powi(2)).sqrt();
    format!(
        "{kind:<11} {start:<11} {:<9} contacts {ncon:>2}  max|v| {vmax:.2e}  max|w| {wmax:.2e}  drift 8 s {drift:.2e} m  energy rise {erise:.2e} J  z {:.6}",
        format!("{mode:?}"),
        d.qpos[2]
    )
}

#[test]
fn resting_bodies_10s() {
    for kind in ["box-box", "box-plane", "mesh-plane", "mesh-box"] {
        for start in ["level", "above0.5mm", "tilted1deg"] {
            for mode in [ManifoldMode::Auto, ManifoldMode::Reference] {
                println!("{}", run(kind, start, mode));
            }
        }
    }
}
