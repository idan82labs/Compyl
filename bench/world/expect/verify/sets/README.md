# Verifier's set-question and `propose` test (claims 3–5 of the expect verification)

Written by the verifier; no engine generator, planter or detector was read before the
generator was written (only `query/sets.rs` to learn the reply format and `query/import.rs`
for the schema). Worlds are not stored (regenerate; deterministic).

```bash
B=target/release/examples/expect_bench     # cargo build --release -p forma-world --example expect_bench
python3 gen_places.py OUT                  # OUT/{bare,annotated}/<theme>_<size>_s<seed>.json + .truth.json; OUT/*_twins/ clean twins
python3 score_places.py OUT/bare $B score_bare.json            # the builder's 4 questions, every reply line graded
python3 score_places.py OUT/annotated $B score_annotated.json
FOREIGN_Q="ask outliers budget=100000;ask attachments budget=20000;ask loads budget=20000;ask entry budget=20000" \
  python3 score_places.py OUT10k/bare $B scorebig_bare.json      # larger budgets (clamped to 4000 by the engine)
python3 report_places.py score_bare.json score_annotated.json    # results/report_places.txt
python3 propose_places.py OUT bare $B prop_bare.json             # results/propose_*.txt
```

* Themes: clinic, school (classroom block), warehouse, flat; sizes 10², 10³, 10⁴ things;
  seeds 101, 102 (defective), 199 (fully clean). Every third wing is turned 25°.
* Naming: Blender-like `Chair.004`, `Door.001`, `.L` / `.R`; hierarchy site / wing / level /
  [unit] / room / set / object / part. Properties: none except load limits (`rated_load_kg`).
  `annotated` = the same worlds with the development-split author's keys and spellings
  (`room_type`, `capacity_kg`, `category: structure`, `door_N`, `_l` / `_r`).
* 13 planted kinds × 3 magnitudes (blatant / clear / marginal, `MAG` in `gen_places.py`):
  381 defects per style. Decoys: pillar in a row, long bench that fits the door, gas cylinder
  lying in a cradle (unambiguous); chairs upside down on desks after class, an empty carton
  among full ones, a projector on a ceiling mount (contestable — reported separately).
* Grading (`score_places.py`): a reply line is TP when its thing is one of the defect's paths
  and its attribute is the defect's kind (`ACCEPT`), WRONG_KIND when the path matches but not
  the kind, DECOY when on a decoy path, else FP. The builder's reference reading is applied
  (confidence ≥ 0.6 for recall/precision; an over-limit load whose largest share comes from a
  thing claimed for mass is dropped). Tokens: tiktoken `o200k_base`.
* `fixtures/clinic_100_s199.json` (bare, clean) is used by
  `crates/forma-world/tests/expect_verify_sets.rs`.
