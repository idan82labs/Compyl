# bench/world/lang — benchmarks of the lang track

See `docs/world/lang.md` §9 for the method and the tables.

| file | what |
|---|---|
| `lang_bench.rs` | runner (`cargo run --release -p forma-world --example lang_bench -- edits\|t32\|latency\|corpus\|demo --out DIR`) |
| `edit_suite.py` | edit suite: JSON whole-file, JSON Patch and Blender Python reference solutions, grading, tokens, report, briefs |
| `truth.py` | independent truth checks (exported records only) |
| `blend_runner.py`, `dump_blend.py`, `export_blend_fast.py` | Blender arm (bpy as a module) |
| `t32_programme.txt`, `t32_check.py` | T32 district programme and its independent rule check |
| `two_columns.py` | the generated-vs-foreign summary table |
| `spellings.py`, `card_tokens.py`, `gbnf_check.py` | token costs of syntax choices, the card and statements; GBNF validation with XGrammar |
| `results/` | the runs reported in the doc (`edit_suite.md/json`, `edit_suite_foreign.md/json`, `edit_two_columns.md`, `edit_tasks.json`, `edit_tasks_foreign.json`, `t32_summary.json`, `t32_check.txt`, `error_corpus.json`) |
| `briefs/` | the 200 edit tasks as plain-text briefs for real agents, one file per interface (`foreign_*` for the foreign worlds) |

Python: `tiktoken` (and `xgrammar` for `gbnf_check.py`); Blender arm: a Python with `bpy`
(`pip install bpy`), passed as `--blender`. Large outputs go to the `--out` directory.
