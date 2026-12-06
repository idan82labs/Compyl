# Walking: no claim (planner collapse open)

This track makes **no walking claim** until the motion planner's collapse is fixed (the
verifier's condition 7). What is kept is the reproduction and the failing state.

- `crates/forma-world/tests/figure_walk.rs` (flat 6 m and stairs up, sampled figures through
  the imported-rig path) **fails** and is left failing, not ignored: on 2026-12-06 the short
  (1.52 m, 57 kg) and tall (1.95 m, 105 kg) figures' stairs clips drift, penetrate and float
  (`M1_DRIFT`, `M2_PENETRATION`, `M3_FLOAT`, `M3_BODY_FLOAT`).
  `cargo test -p forma-world --release --features figure-assets --test figure_walk -- --nocapture`
- The verifier's own repro, `bench/world/figures/verify/dump/tests/planner_collapse.rs` (a pruned
  figure rig that collapses the pelvis on a flat walk, and a 1 nm rigid move that changes the
  walk), fails as the verifier wrote it.
  `cd bench/world/figures/verify/dump && cargo test --release --test planner_collapse`
- Earlier observation (slice 1, first 40 survey figures, 6 m flat): the planner kept the pelvis
  up for about half and put it near the floor for the rest, without a motion-lint failure; the
  outcome flips with small changes of the character and the frame-0 hips `loc` reaches hundreds
  of metres — a numerical failure in planning, not in the rig mapping (engine FK of the clip and
  our skinning agree to 1e-3 m). `cargo run --release -p forma-figure --example walk_repro`.

`src/motion` is not this track's; reported to the motion owner.
