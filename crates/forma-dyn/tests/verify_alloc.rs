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
