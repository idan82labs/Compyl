# Track `expect` benchmarks: T30 (no-look) and T31 (five sessions, one house)

Everything here is generated deterministically by the runner; worlds are not stored.

```bash
cargo run --release -p forma-world --example expect_bench -- package OUT   # OUT/t30, OUT/t31
cargo run --release -p forma-world --example expect_bench -- scale 100000  # query/expectation timings
cargo test -p forma-world --test expect_t30 --test expect_t31 -- --nocapture   # scripted references
```

## T30 — no-look (`t30/`)

* `OUT/t30/world.json` (schema `forma.graph-export/1`), `questions.json` (30 questions, the two
  cameras; no truth), `truth.json` (kept from agents), `fix_tasks.json` (20 briefs, no paths).
* Arms: (a) our `ask`/`world` with images disabled — `t30/brief_noimages.txt`; (b) only the six
  rendered views in `t30/views/` (4 orthographic + 2 camera perspectives, 1024 px, rendered
  by `t30/render_views.py` with Blender/Cycles on the CPU from `world.json`) —
  `t30/brief_images.txt`; (c) Blender Python on the same world (`bench/world/scale/
  export_blend.py world.json world.blend`) — `t30/brief_blender.txt`.
* Grading, independent of the engine (own box geometry and ray casting over the export):
  answers as `{"answers":[{"id":1,"answer":0.42}, ...]}` →
  `expect_bench grade-t30 answers.json`; fixes: export the edited world to the same schema
  and run `expect_bench check-t30 world.json`.
* Views note: the camera views are square at 1024 px with the camera's horizontal field of
  view (the questions' cameras are 16:9); the orthographic views cover the whole world.

## T31 — five sessions, one house (`t31/`)

* `OUT/t31/world.json` (2,000-object house + 312-part workshop), `sessions.json` (the 8 prose
  requirements of session 1, the 40 edits in 5 sessions).
* Arms: ours — `t31/brief_ours.txt` (context reset between sessions; resume with one call);
  Blender Python with a notes file allowed — `t31/brief_blender.txt`.
* Grading: `expect_bench check-t31 world.json` on the final world (11 checks: the 8
  requirements and three mechanism checks), computed from the export only.
