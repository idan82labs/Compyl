//! Regression: `stable()` false positives and vote splitting (referee finding F3).
//!
//! * `stack_043` (T3b family 1, seed 43) is a four-box stack that stands; the old `fast`
//!   ensemble made the upper boxes topple in most rollouts and `stable()` reported them.
//! * `ramp_049` fails to rest in 37 of 64 rollouts (slides, topples, falls) yet `rests` was
//!   the single most frequent verdict, so `stable()` was silent.
//!
//! Uses only APIs that exist on `world/main-dev`, so it runs (and fails) there; the decision
//! rule's unit test lives in `simfix_provenance.rs`.

mod sim_common;

use forma_world::math::{Pose, Quat, V3};
use forma_world::oracle::dynamic::stable;
use forma_world::types::{Severity, World};
use forma_world::world::box_mesh;
use sim_common::{dyn_box, fixed_mesh, g_earth, world};

fn floor(mu: f64) -> forma_world::types::Body {
    fixed_mesh(
        "floor",
        box_mesh(V3::new(50.0, 50.0, 0.05)),
        Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
        mu,
        0.0,
    )
}

fn stack_043(seed: u64) -> World {
    let boxes = [
        (
            V3::new(0.10287455, 0.12958386, 0.09434666),
            V3::new(0.0, 0.0, 0.09434666),
            5.0309,
            0.6659,
        ),
        (
            V3::new(0.11913775, 0.07843225, 0.03665313),
            V3::new(0.01764649, -0.00496522, 0.22534646),
            1.36998,
            0.47715,
        ),
        (
            V3::new(0.10736589, 0.0842821, 0.07646235),
            V3::new(0.09488785, 0.03375099, 0.33846194),
            2.76764,
            0.68538,
        ),
        (
            V3::new(0.14387398, 0.14773654, 0.05402822),
            V3::new(0.10262861, 0.06572959, 0.4689525),
            4.59357,
            0.78659,
        ),
    ];
    let mut bodies = vec![floor(0.4506)];
    for (k, (half, p, m, mu)) in boxes.into_iter().enumerate() {
        bodies.push(dyn_box(
            &format!("box{k}"),
            half,
            m,
            Pose::from_translation(p),
            mu,
            0.0,
        ));
    }
    let mut w = world(g_earth(), bodies);
    w.rules.seed = seed;
    w
}

fn ramp_049(seed: u64) -> World {
    let q = Quat::from_xyzw(0.0, 0.25070986, 0.0, 0.96806227).normalize();
    let mut w = world(
        g_earth(),
        vec![
            floor(0.65903),
            fixed_mesh(
                "incline",
                box_mesh(V3::new(1.0, 0.5, 0.05)),
                Pose::from_parts(V3::new(-0.02427028, 0.0, 0.55628554), q),
                0.54224,
                0.0,
            ),
            dyn_box(
                "block",
                V3::new(0.11147432, 0.13789604, 0.02551772),
                1.56902,
                Pose::from_parts(V3::new(0.01238644, 0.0, 0.62230986), q),
                0.54224,
                0.0,
            ),
        ],
    );
    w.rules.seed = seed;
    w
}

#[test]
fn standing_stack_043_is_not_reported_unstable() {
    for seed in [43, 7] {
        let r = stable(&stack_043(seed));
        let fails: Vec<_> = r
            .findings
            .iter()
            .filter(|f| f.severity == Severity::Fail)
            .collect();
        assert!(fails.is_empty(), "seed {seed}: {fails:#?}");
    }
}

#[test]
fn ramp_049_that_fails_to_rest_in_most_rollouts_is_reported() {
    let r = stable(&ramp_049(49));
    let f = r
        .findings
        .iter()
        .find(|f| f.subject == "block" && f.severity == Severity::Fail)
        .unwrap_or_else(|| panic!("no failure for block: {:#?}", r.findings));
    assert!(f.value > 0.5, "{f:?}");
    assert!(f.fix.is_some());
}
