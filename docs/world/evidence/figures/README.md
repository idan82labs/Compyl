# Figures evidence (T35), 2026-12-05

All produced on this machine (4 CPUs, no GPU) from the commands named in each file. Assets:
`bench/world/figures/fetch_assets.sh` (sha256-pinned, not committed).

| file | what | command |
|---|---|---|
| `t35.md`, `anthropometry.csv` | 200 survey figures: requested vs realised, population spread vs ANSUR II, rig defects, build time, segment masses vs de Leva, deformation at standard poses, walk planning | `cargo run --release -p forma-figure --example t35 -- <dir> 200` |
| `deformation.csv` | every pose × method × figure | same |
| `density.md`, `densities.png` | Catmull–Clark levels 0–3, timing, memory, posed validity | `--example density`, `--example pictures` |
| `walk.md`, `walk.png` | flat walk and stairs vs reference rigs; planner collapse | `cargo test -p forma-world --release --test figure_walk -- --nocapture`; `--example walk_repro` |
| `blender.md` | bridge round trip; independent checker with positive and negative controls | `bench/world/figures/bridge_roundtrip.py`, `check_blend.py`, `make_controls.py` |
| `clothes.md` | tights and eyes, culling, poke-through per pose | `--example clothes` |
| `tokens.md` | tokens to create and to query a figure (o200k_base, cl100k_base) | `forma-world world/ask` + tiktoken |
| `people.png` | 8 sampled people front/side: engine path tracer (rows 1–2) and Cycles (rows 3–4) | `--example pictures`; `bench/world/figures/cycles_panels.py`; `compose_sheets.py` |
| `poses.png` | standard poses, LBS (top) and DQS (bottom) | `--example pictures` |

Baseline package for the Blender-agent trials: `bench/world/figures/baseline/briefs.md` (eight
people, variants with and without MPFB) and `bench/world/figures/check_blend.py` (any .blend).
The agent trials themselves are the lead's to run.
