//! The projection's parametrisation reproduces the lint's track exactly: keys from a clip,
//! interpolated and differenced by `wbto::traj`, equal `idyn::analyze`'s states on the same
//! clip; and a clip written back from keys is re-read to the same keys.

mod motion_support;

use forma_world::idyn::{analyze, IdynOptions, Model, ModelOptions};
use forma_world::math::V3;
use forma_world::motion::{plan, Action, PlanOptions, Speed, Target};
use forma_world::wbto::traj::{sample_qs, states, Keys};
use motion_support::*;

fn max_abs_diff(a: &[Vec<f64>], b: &[Vec<f64>]) -> f64 {
    a.iter()
        .zip(b)
        .flat_map(|(x, y)| x.iter().zip(y).map(|(p, q)| (p - q).abs()))
        .fold(0.0, f64::max)
}

fn quat_dist(a: &[Vec<f64>], b: &[Vec<f64>], model: &Model) -> f64 {
    // Compare rotations up to sign.
    let mut worst: f64 = 0.0;
    for (x, y) in a.iter().zip(b) {
        for i in 0..3 {
            worst = worst.max((x[i] - y[i]).abs());
        }
        let mut adr = vec![3usize];
        adr.extend(model.bodies[1..].iter().map(|bd| bd.qpos_adr));
        for a0 in adr {
            let d: f64 = (0..4).map(|j| x[a0 + j] * y[a0 + j]).sum();
            worst = worst.max(1.0 - d.abs());
        }
    }
    worst
}

#[test]
fn keys_reproduce_the_lint_track_and_states() {
    let w = world(vec![floor()], 9.80665);
    let ch = man_at(0.0, 0.0, 0.0);
    let p = plan(
        &w,
        &ch,
        &[Action::Walk {
            to: Target::Point(V3::new(1.5, 0.0, 0.0)),
            speed: Speed::Auto,
        }],
        &PlanOptions::default(),
    )
    .expect("plan");
    let clip = &p.clip;
    let d = analyze(&w, &ch, clip, &IdynOptions::default()).expect("analyze");
    let model = Model::build(&ch, &ModelOptions::new(w.rules.gravity)).expect("model");
    let keys = Keys::from_clip(&model, &ch.skeleton, clip, 120.0);
    assert_eq!(keys.k, d.states.k);
    let smp = keys.interpolate();
    let qs = sample_qs(&model, &smp);
    let (v, a) = states(&model, &smp, keys.dt);
    assert_eq!(qs.len(), d.states.q.len());
    let dq = quat_dist(&qs, &d.states.q, &model);
    let dv = max_abs_diff(&v, &d.states.v);
    let da = max_abs_diff(&a, &d.states.a);
    let amax = d
        .states
        .a
        .iter()
        .flatten()
        .fold(0.0f64, |m, x| m.max(x.abs()));
    println!("q diff {dq:.2e}, v diff {dv:.2e}, a diff {da:.2e} (max |a| {amax:.1})");
    assert!(dq < 1e-12, "q differs by {dq:.3e}");
    assert!(dv < 1e-8, "v differs by {dv:.3e}");
    assert!(da < 1e-6 * amax.max(1.0), "a differs by {da:.3e}");

    // Writing the keys back as a clip and re-reading gives the same keys, and the written
    // clip's lint track is the keys' interpolation.
    let back = keys.to_clip(&model, &ch.skeleton, clip).expect("to_clip");
    let k2 = Keys::from_clip(&model, &ch.skeleton, &back, 120.0);
    let q1: Vec<Vec<f64>> = (0..keys.len()).map(|f| keys.q(&model, f)).collect();
    let q2: Vec<Vec<f64>> = (0..k2.len()).map(|f| k2.q(&model, f)).collect();
    let dk = quat_dist(&q1, &q2, &model);
    assert!(dk < 1e-12, "round trip differs by {dk:.3e}");
    let d2 = analyze(&w, &ch, &back, &IdynOptions::default()).expect("analyze back");
    let dq2 = quat_dist(&qs, &d2.states.q, &model);
    let da2 = max_abs_diff(&a, &d2.states.a);
    println!("written clip: q diff {dq2:.2e}, a diff {da2:.2e}");
    assert!(dq2 < 1e-12 && da2 < 1e-6 * amax.max(1.0));

    // The internal clip (one frame per sample) has the same states.
    let internal = keys
        .to_internal_clip(&model, &ch.skeleton, clip, &smp)
        .expect("internal");
    let d3 = analyze(&w, &ch, &internal, &IdynOptions::default()).expect("analyze internal");
    assert_eq!(d3.states.k, 1);
    let dq3 = quat_dist(&qs, &d3.states.q, &model);
    let da3 = max_abs_diff(&a, &d3.states.a);
    println!("internal clip: q diff {dq3:.2e}, a diff {da3:.2e}");
    assert!(dq3 < 1e-12 && da3 < 1e-6 * amax.max(1.0));
}

#[test]
fn gauss_newton_gradient_matches_finite_differences() {
    // The assembled gradient (all cost terms, augmented-Lagrangian penalties included) against
    // a central difference of the cost along random directions: keys and forces together,
    // keys only, forces only, per key block (base translation, base rotation, joints), and
    // keys with the M11 pop rows active.
    use forma_world::wbto::{solve::gradient_check, Options, Schedule};
    let w = world(vec![floor()], 9.80665);
    let ch = man_at(0.0, 0.0, 0.0);
    let p = plan(
        &w,
        &ch,
        &[Action::Walk {
            to: Target::Point(V3::new(1.0, 0.0, 0.0)),
            speed: Speed::Auto,
        }],
        &PlanOptions::default(),
    )
    .expect("plan");
    let sched = Schedule::from_plan(&p, &ch);
    let o = Options::default();
    // Mode 6 alone: every other term switched off, so only the M11 rows remain.
    let pops_only = Options {
        w_effort: 0.0,
        w_acc: 0.0,
        w_acc_lin: 0.0,
        w_posture: 0.0,
        w_base: 0.0,
        w_base_rot: 0.0,
        w_effector: 0.0,
        w_force: 0.0,
        w_ramp: 0.0,
        rom: false,
        ..Options::default()
    };
    for mode in 0..7usize {
        let (oo, rho) = if mode == 6 {
            (&pops_only, Some([1e-12; 5]))
        } else {
            (&o, None)
        };
        // The cost has penalty kinks, so a central difference at one fixed step carries a
        // truncation error that depends on the clip (measured on the walk: 4e-3 at h = 1e-3,
        // 2e-4 at 1e-4, 4e-6 at 1e-5, 5e-8 at 3e-6 for the base-translation block). The check
        // is therefore the best agreement over a short ladder of steps, at the same tolerance.
        let mut best = (f64::INFINITY, 0.0, 0.0);
        for h in [1e-4, 1e-5, 3e-6] {
            let (a, n) =
                gradient_check(&w, &ch, &p.clip, &sched, oo, 200.0, h, mode, rho).expect("check");
            let rel = (a - n).abs() / n.abs().max(1e-12);
            println!("mode {mode} h {h:.0e}: analytic {a:.6e} numeric {n:.6e} rel {rel:.2e}");
            if rel < best.0 {
                best = (rel, a, n);
            }
        }
        assert!(
            best.0 < 1e-4,
            "mode {mode}: analytic {:.6e} vs numeric {:.6e}",
            best.1,
            best.2
        );
    }
}
