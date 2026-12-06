//! Verifier: does stepping allocate? (`dyn_slice1.md`: "stepping allocates nothing".)
//! A counting global allocator; models are warmed up, then 1,000 steps are counted.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering};

use forma_dyn::constraint::{Constraint, Coupling};
use forma_dyn::model::Integrator;
use forma_dyn::{forward, mjcf, Data, Model};

struct Counting;
static ALLOCS: AtomicUsize = AtomicUsize::new(0);

// SAFETY: forwards to the system allocator unchanged; only counts calls.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        ALLOCS.fetch_add(1, Ordering::Relaxed);
        // SAFETY: same contract as the caller's
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        // SAFETY: same contract as the caller's
        unsafe { System.dealloc(p, l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        ALLOCS.fetch_add(1, Ordering::Relaxed);
        // SAFETY: same contract as the caller's
        unsafe { System.realloc(p, l, n) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

/// The counter is global: the tests of this file run one at a time.
static SERIAL: std::sync::Mutex<()> = std::sync::Mutex::new(());

const TREE: &str = r#"<mujoco><option timestep="0.001"/><worldbody>
  <body pos="0 0 1"><freejoint/><inertial pos="0 0 0" mass="3" diaginertia="0.1 0.2 0.15"/>
    <body pos="0.2 0 0"><joint type="ball" damping="0.1"/><inertial pos="0.1 0 0" mass="1" diaginertia="0.01 0.02 0.02"/>
      <body pos="0.2 0 0"><joint name="h" type="hinge" axis="0 1 0" range="-1 1" damping="0.2"/>
        <inertial pos="0.1 0 0" mass="0.5" diaginertia="0.004 0.005 0.005"/></body></body>
    <body pos="-0.2 0 0"><joint name="s" type="slide" axis="1 0 0" stiffness="10"/>
      <inertial pos="0 0 0" mass="0.3" diaginertia="0.001 0.001 0.001"/></body>
  </body></worldbody>
  <actuator><position joint="h" kp="20" kv="1"/><motor joint="s" gear="2"/></actuator></mujoco>"#;

fn count(m: &Model, label: &str) -> usize {
    let mut d = Data::new(m);
    d.ctrl.fill(0.3);
    for _ in 0..200 {
        forward::step(m, &mut d);
    }
    let a0 = ALLOCS.load(Ordering::Relaxed);
    for k in 0..1000 {
        if let Some(c) = d.ctrl.first_mut() {
            *c = (k as f64 * 0.01).sin();
        }
        forward::step(m, &mut d);
    }
    let n = ALLOCS.load(Ordering::Relaxed) - a0;
    println!("{label}: {n} allocations in 1,000 steps");
    n
}

#[test]
fn verify_step_allocations() {
    let _g = SERIAL
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let mut total = 0;
    for (name, i) in [
        ("Euler", Integrator::Euler),
        ("implicitfast", Integrator::ImplicitFast),
        ("RK4", Integrator::Rk4),
        ("variational", Integrator::Variational),
    ] {
        let mut m = mjcf::load_str(TREE).expect("tree");
        m.opt.integrator = i;
        total += count(&m, &format!("tree with limit, {name}"));
    }
    // hard constraints: a gear coupling plus a closed loop
    let fb = r#"<mujoco><option gravity="0 0 -9.81" timestep="0.001"/><worldbody>
      <body name="a"><joint type="hinge" axis="0 1 0"/><inertial pos="0 0 -0.25" mass="0.5" diaginertia="0.01 0.01 0.01"/>
        <body name="c" pos="0 0 -0.5"><joint type="hinge" axis="0 1 0"/><inertial pos="0.15 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></body>
      <body name="b" pos="0.3 0 0"><joint type="hinge" axis="0 1 0"/><inertial pos="0 0 -0.25" mass="0.5" diaginertia="0.01 0.01 0.01"/></body>
      <body name="g1" pos="1 0 0"><joint type="hinge" axis="0 0 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body>
      <body name="g2" pos="1.2 0 0"><joint type="hinge" axis="0 0 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.02"/></body>
      </worldbody><actuator><motor joint="g1joint" gear="1"/></actuator></mujoco>"#
        .replace(r#"<actuator><motor joint="g1joint" gear="1"/></actuator>"#, "");
    for (name, i) in [
        ("Euler", Integrator::Euler),
        ("RK4", Integrator::Rk4),
        ("variational", Integrator::Variational),
    ] {
        let mut m = mjcf::load_str(&fb).expect("fb");
        let c = Constraint::connect(&m, "loop", 2, 3, &[0.3, 0.0, -0.5]);
        m.add_constraint(c).expect("c");
        m.add_constraint(Constraint::coupling(
            "gear",
            4,
            Some(3),
            Coupling::Gear { ratio: -2.0 },
        ))
        .expect("g");
        m.opt.integrator = i;
        total += count(&m, &format!("four-bar + gear, hard, {name}"));
    }
    assert_eq!(total, 0, "stepping allocated");
}

/// Stepping with contacts (reference narrowphase, convex solve, warm starts), both profiles
/// and both cones, on a scene whose contact set changes (bouncing and rolling bodies):
/// after a warm-up, 1,000 steps allocate nothing.
#[test]
fn verify_contact_step_allocations() {
    let _g = SERIAL
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    use forma_dyn::contact::reference::ReferenceContacts;
    use forma_dyn::model::{Cone, ContactProfile};
    let xml = r#"<mujoco><option timestep="0.002"/><worldbody><geom type="plane" size="0 0 1" contype="3" conaffinity="3"/>
<body pos="0 0 0.3"><freejoint/><geom type="sphere" size="0.1" mass="1" condim="6" contype="2" conaffinity="2"/></body>
<body pos="0.15 0.02 0.6"><freejoint/><geom type="capsule" size="0.04 0.1" mass="0.7" condim="4" contype="2" conaffinity="2"/></body>
<body pos="-0.3 0 0.05"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="2"/></body>
<body pos="-0.29 0.01 0.4"><freejoint/><geom type="box" size="0.08 0.08 0.05" mass="1"/></body>
<body pos="0.5 0 0.5"><joint type="hinge" axis="0 1 0" range="-1 1"/><geom type="capsule" fromto="0 0 0 0.3 0 -0.4" size="0.03" mass="1"/></body>
</worldbody></mujoco>"#;
    let mut total = 0;
    for (label, p) in [
        ("forma elliptic", ContactProfile::forma()),
        (
            "forma pyramidal",
            ContactProfile {
                cone: Cone::Pyramidal,
                ..ContactProfile::forma()
            },
        ),
        ("mujoco pyramidal", ContactProfile::mujoco_defaults()),
        (
            "mujoco elliptic",
            ContactProfile {
                cone: Cone::Elliptic,
                ..ContactProfile::mujoco_defaults()
            },
        ),
    ] {
        let m = mjcf::load_str_with(xml, &p).expect("scene");
        let mut d = Data::new(&m);
        for (i, v) in d.qvel.iter_mut().enumerate() {
            *v = 0.7 * ((i as f64) * 1.7 + 0.4).sin();
        }
        let mut src = ReferenceContacts::new();
        for _ in 0..500 {
            forward::step_with(&m, &mut d, &mut src).expect("step");
        }
        let a0 = ALLOCS.load(Ordering::Relaxed);
        let mut ncon_max = 0;
        for _ in 0..1000 {
            forward::step_with(&m, &mut d, &mut src).expect("step");
            ncon_max = ncon_max.max(d.contacts.len());
        }
        let n = ALLOCS.load(Ordering::Relaxed) - a0;
        // split: the narrowphase alone, at the current state, with a warmed buffer
        use forma_dyn::contact::ContactSource;
        let mut buf = Vec::with_capacity(64);
        src.contacts(&m, &d, &mut buf).expect("contacts");
        let a1 = ALLOCS.load(Ordering::Relaxed);
        for _ in 0..1000 {
            src.contacts(&m, &d, &mut buf).expect("contacts");
        }
        let nn = ALLOCS.load(Ordering::Relaxed) - a1;
        // and the solve alone: forward with the contacts already in Data (a replaying source)
        struct Replay(Vec<forma_dyn::contact::Contact>);
        impl ContactSource for Replay {
            fn contacts(
                &mut self,
                _: &forma_dyn::Model,
                _: &Data,
                out: &mut Vec<forma_dyn::contact::Contact>,
            ) -> Result<(), forma_dyn::DynError> {
                out.clear();
                out.extend_from_slice(&self.0);
                Ok(())
            }
        }
        let mut rep = Replay(buf.clone());
        forward::forward_with(&m, &mut d, &mut rep).expect("fwd");
        let a2 = ALLOCS.load(Ordering::Relaxed);
        for _ in 0..1000 {
            forward::forward_with(&m, &mut d, &mut rep).expect("fwd");
        }
        let ns = ALLOCS.load(Ordering::Relaxed) - a2;
        println!("contact scene, {label}: {n} allocations in 1,000 steps (up to {ncon_max} contacts); narrowphase alone {nn} per 1,000 calls; forward with replayed contacts {ns} per 1,000 calls ({} contacts)", buf.len());
        total += n;
    }
    assert_eq!(total, 0, "contact stepping allocated");
}
