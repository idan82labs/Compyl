# Forma World — status of record (lead, 2026-12-06)

Rule for this file: a grade moves only on work that is **merged on the integration branch and
confirmed by an independent verifier or a lead-run trial with an independent checker**. Builders'
own numbers are listed as "claimed". Target for every line: B+ or better.

## Scorecard

| area | grade | evidence that counts | what blocks B+ |
|---|---|---|---|
| Dense articulated models | **D** (was F) | Walker trial round 1 (held-out task, independent kinematic checker, lead re-check): the engine's assembly text form produced a 349-part, 121-revolute-joint walking machine, FAIL 0 / WARN 1 (90 joint overlaps, no bores). The Blender Python arm: 407 parts, FAIL 0 / WARN 0. Ours cost more: 362k vs 278k context tokens, 126 vs 54 tool calls, and the picture is cruder. | cost below Blender's; bores and clearances; branch control for loops; the edit round; a sweep that finishes |
| Characters | **F** | Body measurements hold on fresh survey rows (verifier round 2). Verifier's reading of the pictures: "not yet people". | skin and hair shading in our renderer; inversion-free joints; clothes; a blind picture comparison |
| Model realism | **D** | slice 1 merged; slice 2 (shape quality) unfinished | slice 2, then the official modelling trial |
| Agent efficiency vs Blender | **D** | Language verifier round 2, fresh tasks: median 123 vs 164.5 tokens per task against tight Blender scripts, truth 170/179 vs 179/179, 10 meaning-changing repairs, 24/40 destructive statements without a dry run. Not merged. Walker trial: ours costlier (above). | safety conditions; a real-agent trial at three sizes |
| Understanding at scale | **D** (was "incomplete") | First held-out set: scripted detection 374/412 = 0.91. **Second held-out set (second author, turned buildings, one y-up theme): 0.35 on the worlds where both tools finished, with 9,256 false claims of 10,175 from the finder** — no better than that author's naive baseline (0.32). Cause shown with a public world: turning a clean world 17° creates 1,125 false overlap failures. Cold start after a context reset: 440 tokens, readable to ~98k things (verifier). | rigid-motion and up-axis invariance; the missing kinds; real-agent trial of record on the second set |
| Physics | **C** | Tree dynamics and primitive contact at MuJoCo parity, merged and verified (round 3): elliptic cone, box–box on 960 poses with 0 mismatches, 0 allocations, deterministic. Speed: 1.4× MuJoCo (parity profile), 3.2–5.2× (own hard-contact profiles), 100-box pile 38× to 3,000× slower. Loop mechanisms: two measured defects (energy gain on an over-constrained linkage; branch departure at a dead centre). Collision: original blocker closed, three new ones (phantom contacts, over-deep contacts, a non-returning call); not merged. | islands and sparse solve; the loop defects; collision merge |
| Motion | **D+** | Independent referee: 5 of 13 scenarios pass (target ≥ 10/12). | foot contact data, obstacle-aware steps, the referee table |
| Render speed | **C−** | Verifier round 3 (not merged; one blocker: self-shadowing on rotated instances): against Cycles, per-sample and equal-error parity on two of three scenes, 4–7× at equal error on the third, first pixel 3–8×, animation 1.2–6×. | the blocker; ≥ 3× at equal error on every scene |
| Materials | **D** | Slice 1 merged, not independently verified. Claimed: mean FLIP 0.033 vs Cycles on 62 balls; coverage 91 % (target 95 % missed). No coat, sheen, glass, subsurface, hair. | a verifier pass; slice 2 (brief written) |
| Cloth | **D** | Own solver with self-contact; 2.6–3.8 s per frame at contact (claimed). | contact convergence and speed; a verifier pass |
| Rigour | **B+** | Every track has an independent verifier; held-out sets from two authors; measured gaps are marked in tests by the lead with numbers. | — |

Overall: **D+**.

## What the verifiers overturned (kept here on purpose)
- Language: "91 vs 225 tokens, never costlier" did not reproduce (123 vs 164.5; costlier on 31 of 170).
- Expectations: set queries were bound to the first set's conventions.
- Finder: 0.91 on the first held-out set does not carry to turned buildings (0.35, precision ≈ 7 %).
- Contact: speed targets missed by 1.4–5×, far more on piles.
- Collision: the fix for dropped contacts introduced phantom and over-deep contacts.
- Render: the verifier withdrew one of its own findings (bolt brightness: its referee's error).

## Stopped work
All builder and verifier workers stopped on 2026-12-06 at about 07:10 UTC when the account's weekly
limit for the worker model was reached (reset 2026-12-12 09:00 UTC). Their pushed branches are intact;
the fix lists they hold are in each track's `docs/world/evidence/<track>/VERIFY.md`.
