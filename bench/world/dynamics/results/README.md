# idyn evidence (MuJoCo 4.1.0)

Regenerate the inputs with
`FORMA_BLENDER_PY=<python with mujoco> cargo test -p forma-world --test idyn_mujoco -- --nocapture`
(writes `target/tmp/idyn_referee/**`), then run `exec_spike.py` on each `clip_<stem>` directory.

* `referee_*.result.json`: the `referee.py` output. `random` covers 3 rigs × 400 seeded states,
  with the inverse relative error and a forward round trip on 34 states per rig. `clip` checks
  the labels along a planned clip: FK, inverse with contacts, forward, and open-loop windows.
* `exec_<stem>_<assist>_hz<f>.json`: the L3 execution spike, one run each. The summary is
  `exec_summary.txt`.
* `m10_probe.txt`: M10 on the planner's scenario clips for both rigs (the ignored test
  `probe_m10_scenarios`).

## Execution spike criterion

The comparable criterion is the one used in the literature. A clip survives if the simulated
pelvis height stays within 0.25 m of the reference at every label row from the first frame. We
report that with:

* time to failure;
* MPJPE: the world distance of body origins (joint centres) to `body_pos`, in mm, measured
  until failure;
* the clip's longest flight, i.e. the longest run with no active contact in the labels.

Control setup:

* Feed-forward is the labelled `qfrc` on the ball joints.
* PD on top, with gains `ωn²·I` and `2ζωn·I`, where `I = 1/diag(M⁻¹)` at frame 0.
* Simulation runs at 1.92 kHz with the implicitfast integrator, against the exported world
  geometry and friction.

Root assistance levels:

* `none`: the base is moved only by contacts.
* `residual`: adds the labelled base residual wrench.
* `full`: adds a 6-D root spring at twice the joint frequency.

The stricter "time upright" diagnostic, which uses 60 % of stance height and 60° of tilt,
gives false positives during deep landing squats.

These numbers are not comparable one-to-one with tracker benchmarks. Here n = 4 clips, the
character is the engine's, and the feed-forward comes from the clip's own inverse dynamics. There
is no learned policy.
