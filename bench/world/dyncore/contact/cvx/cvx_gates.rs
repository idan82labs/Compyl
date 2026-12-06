use forma_dyn::contact::reference::ReferenceContacts;
use forma_dyn::model::{Cone, ContactProfile};
use forma_dyn::{forward, mjcf, Data};
const G: f64 = 9.81;
fn main() {
    let p = ContactProfile { cone: Cone::Elliptic, ..ContactProfile::forma() };
    // 1. incline creep and slide
    for mu in [0.2f64, 0.6, 1.2] {
        for k in [0.97f64, 1.03] {
            let th = (k * mu).atan();
            let xml = format!(r#"<mujoco><option timestep="0.001" gravity="{} 0 {}"/><worldbody>
<geom type="plane" size="0 0 1" friction="{mu} 0.005 0.0001"/>
<body pos="0 0 0.05"><freejoint/><geom type="box" size="0.08 0.05 0.05" mass="2" friction="{mu} 0.005 0.0001"/></body>
</worldbody></mujoco>"#, G * th.sin(), -G * th.cos());
            let m = mjcf::load_str_with(&xml, &p).unwrap();
            let mut d = Data::new(&m);
            let mut src = ReferenceContacts::new();
            let (mut x300, mut v300, mut zmax) = (0.0, 0.0, f64::NEG_INFINITY);
            for i in 0..1000 {
                forward::step_with(&m, &mut d, &mut src).unwrap();
                if i == 299 { x300 = d.qpos[0]; v300 = d.qvel[0]; }
                if i >= 300 { zmax = zmax.max(d.qpos[2]); }
            }
            let t = 0.7;
            let acc = 2.0 * (d.qpos[0] - x300 - v300 * t) / (t * t);
            let a0 = (G * (th.sin() - mu * th.cos())).max(0.0);
            println!("incline μ={mu} k={k}: a {acc:.6} vs {a0:.6} (Δ {:.2e}); final |v_x| {:.2e}; max z − 0.05 after 0.3 s {:+.3e} m", acc - a0, d.qvel[0].abs(), zmax - 0.05);
        }
    }
    // 2. resting sphere penetration
    let xml = r#"<mujoco><option timestep="0.002"/><worldbody><geom type="plane" size="0 0 1"/>
<body pos="0 0 0.1"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body></worldbody></mujoco>"#;
    let m = mjcf::load_str_with(xml, &p).unwrap();
    let mut d = Data::new(&m);
    let mut src = ReferenceContacts::new();
    for _ in 0..1000 { forward::step_with(&m, &mut d, &mut src).unwrap(); }
    println!("resting sphere: penetration {:.4e} m, max |q̇| {:.2e}", d.qpos[2] - 0.1, d.qvel.iter().fold(0.0f64, |a, x| a.max(x.abs())));
    // 3. gliding: box launched at 2 m/s on a flat plane, μ = 0.5
    let xml = r#"<mujoco><option timestep="0.002"/><worldbody><geom type="plane" size="0 0 1" friction="0.5 0.005 0.0001"/>
<body pos="0 0 0.05"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="1" friction="0.5 0.005 0.0001"/></body></worldbody></mujoco>"#;
    let m = mjcf::load_str_with(xml, &p).unwrap();
    let mut d = Data::new(&m);
    let mut src = ReferenceContacts::new();
    for _ in 0..100 { forward::step_with(&m, &mut d, &mut src).unwrap(); }
    d.qvel[0] = 2.0;
    let (x0, mut zmax, mut stop) = (d.qpos[0], f64::NEG_INFINITY, None);
    for i in 0..500 {
        forward::step_with(&m, &mut d, &mut src).unwrap();
        zmax = zmax.max(d.qpos[2]);
        if stop.is_none() && d.qvel[0].abs() < 1e-6 { stop = Some(i); }
    }
    println!("slide 2 m/s, μ 0.5: distance {:.5} m vs v²/(2μg) {:.5}; max z − 0.05 while sliding {:+.3e} m; stopped at step {stop:?}", d.qpos[0] - x0, 4.0 / (2.0 * 0.5 * G), zmax - 0.05);
}
