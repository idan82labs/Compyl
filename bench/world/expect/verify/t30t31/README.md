# Verifier: T30 / T31 packages (claim 6)

Package regenerated with `target/release/examples/expect_bench package OUT` (release build of
branch head 1a8e0c9). Scripted references reproduced with
`cargo test --release -p forma-world --test expect_t30 --test expect_t31 -- --nocapture`:

* T30: 30/30 questions, 33 calls, 814 in + 3,797 out tokens (engine estimator); 20/20 fixes,
  52 calls, 5,029 tokens. Same numbers as the builder's doc.
* T31: 11 checks intact after 40 edits; resume briefs 92 / 444 / 471 / 477 / 462 tokens
  (estimator); the final brief is 454 (estimator) = **411 o200k_base** tokens (tiktoken,
  offline). Same numbers as the builder's doc.

## Fairness of the arms

| point | finding |
|---|---|
| same questions | yes, the three arms get the same `questions.json` |
| same information | **no**. The image arm gets six unlabelled 1024-px views; the questions name things by full path (`building_1/floor_2/apt_2/living/wall_shelf`). The top view shows the whole 2-building world (each apartment ≈ 45 px wide, a 0.1 m book ≈ 1.5 px), the ortho views cannot separate the three stacked floors, and nothing in any picture carries a name. The image arm cannot even locate most subjects. |
| camera views | the two camera questions are defined on 16:9 frames (1920×1080); the image arm gets square 1024² renders with the horizontal FOV, i.e. a different frame. Q28 asks about `machine_2/can` from `cam_workshop`, which looks at machine_3: the can is out of frame (trivial "false"). |
| duplicate questions | Q25 = Q29 and Q26 = Q30 verbatim (same truth): 28 distinct questions, not 30. |
| leading wording | the no-image brief lists the verbs the reference uses, including `touching A tol=0.5m`, which is exactly the "within 0.5 m" question family. |
| names alone | `names_only.py` (paths only: no positions, sizes, masses, cameras) gets **16/30** with `expect_bench grade-t30` (on/count/near/supported/fits/between/visible families answered from names and everyday priors). All three distance truths are 0.125 m (one generator constant), so a constant guess reaches 19/30. Volume questions need only box arithmetic on the JSON. |
| fix tasks | the scripted reference is handed the subject path or the engine's own finding code (`find all where finding=<code>`, or a prepared `expect` line naming `machine_4/wheel_1a`); the briefs given to agents have no path. 20/20 is by construction of the script. |
| T31 edits | the edits are written in the engine's own statement language (`move … by`, `make … like … at`); the Blender arm must translate them. Several threats are undone by the next session's own scripted edits (nightstand_r ±0.4 m, jar_2 material, book_3 ±0.3 m, lamp_r ±2.5 m, chair_4 ±0.6 m, fridge ±1.6 m, table rename): the negative control still breaks 7 of 11 checks, so the test is not empty, but it is easier than "40 quiet threats". |
| T31 brief | "at risk first" ranks count claims with margin 0 (`has 12 bolts: margin 0`) ahead of real geometric margins; the ordering conveys little risk. Goal 3 duplicates goal 2. |
| image cost | 8,214 tokens per six-view look is an estimate from published per-image rates (not measured); consistent with the doc. |

## 20 questions of my own (`own_questions.py`)

Occlusion, behind/under, fits-where, what-blocks (door swing, walkway), between, reach, what-if,
on the T30 world with the two cameras added as camera nodes. Truth from this file's own geometry
(oriented boxes, LP intersection, own ray caster at 320×180). A scripted reference picks the
minimum `ask` statements.

`python3 own_questions.py OUT/t30 own_questions_results.json`:
**19/20 correct, 1 with no verb** ("which things lie behind the table as seen from cam_living"),
21 calls, **2,197 o200k tokens** in+out for all 20. Honest caveat: I wrote these questions after
reading the verb list, and most map onto one verb (supported, hides, visible, on, in way of,
corridor, distance+size, clearance, between, reach, size); "behind" and general free-space
("is there room for X anywhere in the room") have no verb.
