//! `charness dethash`: the verifier's `verify_contact_determinism_threads` workload (its scene,
//! initial velocities and FNV-1a hash of `Data::state_bytes` after 2,000 steps) for all four
//! profiles, on the calling thread and on four threads; build in debug and release and compare.

use forma_dyn::contact::reference::ReferenceContacts;
use forma_dyn::model::{Cone, ContactProfile};
use forma_dyn::{forward, mjcf, Data, Model};

const DET_SCENE: &str = r#"<mujoco><option timestep="0.002"/><worldbody><geom type="plane" size="0 0 1" contype="3" conaffinity="3"/>
<body pos="0 0 0.3"><freejoint/><geom type="sphere" size="0.1" mass="1" condim="6" contype="2" conaffinity="2"/></body>
<body pos="0.15 0.02 0.6"><freejoint/><geom type="capsule" size="0.04 0.1" mass="0.7" condim="4" contype="2" conaffinity="2"/></body>
<body pos="-0.3 0 0.05"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="2"/></body>
<body pos="-0.29 0.01 0.2"><freejoint/><geom type="box" size="0.08 0.08 0.05" mass="1"/></body>
</worldbody></mujoco>"#;

fn hash_run(m: &Model, n: usize) -> u64 {
    let mut d = Data::new(m);
    for (i, v) in d.qvel.iter_mut().enumerate() {
        *v = 0.7 * ((i as f64) * 1.7 + 0.4).sin();
    }
    let mut src = ReferenceContacts::new();
    for _ in 0..n {
        forward::step_with(m, &mut d, &mut src).expect("step");
    }
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in d.state_bytes() {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

pub fn dethash() {
    let f = ContactProfile::forma();
    let mj = ContactProfile::mujoco_defaults();
    let profiles = [
        ("forma elliptic", ContactProfile { cone: Cone::Elliptic, ..f }),
        ("forma pyramidal", ContactProfile { cone: Cone::Pyramidal, ..f }),
        ("mujoco elliptic", ContactProfile { cone: Cone::Elliptic, ..mj }),
        ("mujoco pyramidal", ContactProfile { cone: Cone::Pyramidal, ..mj }),
    ];
    for (label, p) in profiles {
        let m = std::sync::Arc::new(mjcf::load_str_with(DET_SCENE, &p).expect("scene"));
        let h0 = hash_run(&m, 2000);
        let mut same = true;
        let mut counts = Vec::new();
        for nt in [1usize, 2, 4, 8] {
        let hs: Vec<u64> = (0..nt)
            .map(|_| {
                let m = std::sync::Arc::clone(&m);
                std::thread::spawn(move || hash_run(&m, 2000))
            })
            .collect::<Vec<_>>()
            .into_iter()
            .map(|j| j.join().expect("thread"))
            .collect();
        same &= hs.iter().all(|h| *h == h0);
        counts.push(nt);
        }
        println!(
            "{} {label}: {h0:016x}; concurrent runs on {counts:?} threads {}",
            if cfg!(debug_assertions) { "debug" } else { "release" },
            if same { "all identical" } else { "DIFFER" }
        );
    }
}
