# Foreign worlds — development split

Worlds written by an independent author who never saw the engine's generators, detectors,
tests or results (only `bench/world/scale/SCHEMA.md` and the T28 task wording). They exist
because the engine's first scale benchmark graded itself: its detectors were scored on defect
kinds its own generator planted.

First measurement on this author's CLEAN worlds (engine at the World Graph slice-1 state,
`open` + `ask brief`): 304 false FAIL on a clean 1,000-part office, 329 FAIL + 710 WARN on a
clean 1,000-part restaurant. That is the number this split is for.

- `worlds/<theme>_<N>_s<seed>.json` — the world an agent is given (`forma.graph-export/1`);
  `.clean.json` — the same world before defects were planted (decoys included);
  `.truth.json` — defects (22 kinds), decoys (10 kinds), acceptance predicates. `c29` worlds
  are fully clean. Themes here: office, workshop; sizes 10² and 10³ (10⁴ worlds are generated
  on the lead's machine, not stored).
- `scorer/score_heldout.py` (+ `hwlib.py`): the author's scorer and physical checks.
  `python3 score_heldout.py --clean C.clean.json --truth C.truth.json --result final.json --claims claims.txt`

Rules
- This is a development split. The test of record uses other themes, other seeds and a
  second author's set, none of which are in this repository. Special-casing these themes or
  this author's names will show there.
- Do not edit these files. The generator is deliberately not included.
