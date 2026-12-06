//! `charness rest`: a box at rest on the plane and a box at rest on a box, Forma profile (both
//! cones), 10 s at h = 2 ms from exact touching: resting height error at the end and the largest
//! speed over the last 9 s (resting jitter), and whether any contact force acts at a distance
//! (the largest positive `dist` of a contact with non-zero normal force).

use forma_dyn::contact::reference::ReferenceContacts;
use forma_dyn::model::{Cone, ContactProfile};
use forma_dyn::{forward, mjcf, Data};

pub fn rest() {
    let scenes = [
        ("box on plane", r#"<body pos="0 0 0.05"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="1"/></body>"#, 0.05, 2usize),
        ("box on box", r#"<body pos="0 0 0.05"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="1"/></body><body pos="0.01 0 0.15"><freejoint/><geom type="box" size="0.08 0.08 0.05" mass="2"/></body>"#, 0.15, 9),
    ];
    for cone in [Cone::Elliptic, Cone::Pyramidal] {
        let p = ContactProfile { cone, ..ContactProfile::forma() };
        for (label, body, z0, zi) in scenes {
            let xml = format!(r#"<mujoco><option timestep="0.002"/><worldbody><geom type="plane" size="0 0 1"/>{body}</worldbody></mujoco>"#);
            let m = mjcf::load_str_with(&xml, &p).expect("scene");
            let mut d = Data::new(&m);
            let mut src = ReferenceContacts::new();
            let (mut vmax, mut far) = (0.0f64, f64::NEG_INFINITY);
            for k in 0..5000 {
                forward::step_with(&m, &mut d, &mut src).expect("step");
                if k >= 500 {
                    vmax = d.qvel.iter().fold(vmax, |a, x| a.max(x.abs()));
                }
                for (i, c) in d.contacts.iter().enumerate() {
                    if forma_dyn::solver::contact_force(&m, &d, i)[0] != 0.0 {
                        far = far.max(c.dist);
                    }
                }
            }
            println!(
                "{cone:?} {label}: height error {:+.4e} m (top body z − {z0}), max |q̇| over 1–10 s {vmax:.2e}, largest dist of a contact carrying force {far:+.3e} m",
                d.qpos[zi] - z0
            );
        }
    }
}
