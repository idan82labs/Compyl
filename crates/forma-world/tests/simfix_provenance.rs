//! Regression: every oracle answer carries its provenance (referee finding F5a), and the
//! dynamic oracle's decision rule does not split the failure vote (finding F3).
//!
//! `stable()` and `stable_static()` keep their signatures (a [`Report`] that is silent when
//! stable, so a "stable" answer had no provenance at all). The `*_answer` variants return an
//! [`Answer<Report>`] whose `how` is present whether or not there are findings. This file
//! does not compile on `world/main-dev`, where those entry points do not exist.

mod sim_common;

use forma_world::math::{Pose, V3};
use forma_world::oracle::dynamic::{
    failure_verdict, stable, stable_answer, stable_with, StableOptions,
};
use forma_world::oracle::stable_static;
use forma_world::oracle::statics::{combine_provenance, stable_static_answer};
use forma_world::sim::{BodyOutcome, SimProfile, Verdict};
use forma_world::types::{BodyKind, ColliderShape, Provenance, World, WorldRules};
use forma_world::world::{box_mesh_between, finalize_body, merge_meshes, BodySpec, BuildParams};
use sim_common::{dyn_box, fixed_box, g_earth, world};

fn calm() -> World {
    world(
        g_earth(),
        vec![
            fixed_box(
                "floor",
                V3::new(5.0, 5.0, 0.05),
                Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
                0.6,
                0.0,
            ),
            dyn_box(
                "crate",
                V3::new(0.2, 0.2, 0.1),
                2.0,
                Pose::from_translation(V3::new(0.0, 0.0, 0.1)),
                0.6,
                0.0,
            ),
        ],
    )
}

fn sim_dt() -> f64 {
    SimProfile::stiff_stack().dt
}

#[test]
fn stable_answer_has_simulated_provenance_even_when_silent() {
    let w = calm();
    let a = stable_answer(&w);
    assert!(a.value.findings.is_empty(), "{:#?}", a.value.findings);
    assert_eq!(
        a.how,
        Provenance::Simulated {
            seed: w.rules.seed,
            dt: sim_dt()
        }
    );
    // Old entry point unchanged: same report.
    assert_eq!(stable(&w).findings.len(), a.value.findings.len());
    let r = stable_with(&w, &StableOptions::for_world(&w)).expect("stable");
    assert_eq!(r.answer().how, r.how);
    assert_eq!(r.how, r.ensemble.how);
}

#[test]
fn stable_answer_of_an_unbuildable_world_is_estimated() {
    let mut w = calm();
    w.bodies[1].collider = ColliderShape::Box {
        half: V3::new(-0.2, 0.2, 0.1),
    };
    let a = stable_answer(&w);
    assert!(
        a.value.findings.iter().any(|f| f.code == "SIM_ERROR"),
        "{:#?}",
        a.value.findings
    );
    assert_eq!(
        a.how,
        Provenance::Estimated {
            reason: "SIM_ERROR".into()
        }
    );
}

fn mk(
    name: &str,
    mesh: forma_world::types::TriMeshData,
    kind: BodyKind,
) -> forma_world::types::Body {
    let mut s = BodySpec::new(name, mesh, Pose::IDENTITY);
    s.kind = Some(kind);
    s.material = Some("oak".into());
    finalize_body(s, &WorldRules::default(), &BuildParams::default())
}

#[test]
fn stable_static_answer_has_provenance_even_when_silent() {
    let floor = || {
        mk(
            "floor",
            box_mesh_between(V3::new(-3.0, -3.0, -0.1), V3::new(3.0, 3.0, 0.0)),
            BodyKind::Static,
        )
    };
    let block = mk(
        "block",
        box_mesh_between(V3::new(-0.1, -0.1, 0.0), V3::new(0.1, 0.1, 0.2)),
        BodyKind::Dynamic,
    );
    let w = World {
        bodies: vec![floor(), block],
        fps: 24.0,
        ..Default::default()
    };
    let a = stable_static_answer(&w);
    assert!(a.value.findings.is_empty(), "{:#?}", a.value.findings);
    assert_eq!(a.how, Provenance::Exact);
    assert_eq!(stable_static(&w).findings.len(), a.value.findings.len());

    // Overlapping shells: the body's mass is estimated, and so is the stability answer.
    let lump = mk(
        "lump",
        merge_meshes(&[
            box_mesh_between(V3::new(-0.1, -0.1, 0.0), V3::new(0.1, 0.1, 0.2)),
            box_mesh_between(V3::new(-0.05, -0.1, 0.0), V3::new(0.15, 0.1, 0.2)),
        ]),
        BodyKind::Dynamic,
    );
    let w = World {
        bodies: vec![floor(), lump],
        fps: 24.0,
        ..Default::default()
    };
    let a = stable_static_answer(&w);
    match &a.how {
        Provenance::Estimated { reason } => {
            assert!(reason.contains("MASS_ESTIMATED lump"), "{reason}")
        }
        other => panic!("expected estimated, got {other:?}"),
    }
}

#[test]
fn combined_provenance_is_the_weakest_part() {
    let est = |r: &str| Provenance::Estimated { reason: r.into() };
    let sim = Provenance::Simulated { seed: 3, dt: 0.01 };
    assert_eq!(combine_provenance([]), Provenance::Exact);
    assert_eq!(
        combine_provenance([&Provenance::Exact, &Provenance::Exact]),
        Provenance::Exact
    );
    assert_eq!(
        combine_provenance([&Provenance::Exact, &est("B,A"), &est("A")]),
        est("A,B")
    );
    assert_eq!(
        combine_provenance([&est("A"), &sim, &Provenance::Exact]),
        sim
    );
}

fn outcome(counts: &[(Verdict, usize)]) -> (BodyOutcome, usize) {
    let mut c = [0usize; 5];
    for (v, k) in counts {
        c[v.index()] = *k;
    }
    let n: usize = c.iter().sum();
    // Majority as the ensemble computes it: most frequent, ties to the later verdict.
    let mut majority = Verdict::ALL[0];
    for v in Verdict::ALL {
        if c[v.index()] >= c[majority.index()] {
            majority = v;
        }
    }
    let b = BodyOutcome {
        name: "b".into(),
        counts: c,
        p: c.map(|k| k as f64 / n as f64),
        ci: [(0.0, 1.0); 5],
        majority,
        mixed: true,
        sensitivity: 0.0,
        mean_disp: 0.0,
        max_disp: 0.0,
    };
    (b, n)
}

#[test]
fn failure_vote_is_not_split_by_failure_mode() {
    // ramp_049's split: rests is the single most frequent verdict, but it fails in 39/64.
    let (b, n) = outcome(&[
        (Verdict::Rests, 25),
        (Verdict::Slides, 4),
        (Verdict::Topples, 19),
        (Verdict::Falls, 14),
        (Verdict::StillMoving, 2),
    ]);
    assert_eq!(b.majority, Verdict::Rests);
    assert_eq!(failure_verdict(&b, n), Some(Verdict::Topples));

    let (b, n) = outcome(&[(Verdict::Rests, 32), (Verdict::Topples, 32)]);
    assert_eq!(failure_verdict(&b, n), Some(Verdict::Topples));
    let (b, n) = outcome(&[(Verdict::Rests, 33), (Verdict::Topples, 31)]);
    assert_eq!(failure_verdict(&b, n), None);
    let (b, n) = outcome(&[(Verdict::Rests, 64)]);
    assert_eq!(failure_verdict(&b, n), None);
}
