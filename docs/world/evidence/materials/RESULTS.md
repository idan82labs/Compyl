# Materials track — gate results

Code head for every gate: `9f349ad` (later commits change only `bench/world/materials/` and
docs). Machine: 4 cores shared with other worktrees; `CARGO_BUILD_JOBS=2`; load averages are
the 1-minute value. No GPU: the GPU path runs on the llvmpipe software adapter only.

| gate | command | result |
|---|---|---|
| fmt | `cargo fmt -p forma-render -p forma-world --check` | pass (exit 0) |
| clippy | `cargo clippy -p forma-render -p forma-world --all-targets` | pass, 0 warnings |
| clippy gpu | `cargo clippy -p forma-render --features gpu --all-targets` | pass, 0 warnings |
| world tests | `cargo test -p forma-world --no-fail-fast` (debug) | pass: 62 binaries, 289 passed, 0 failed, 39 ignored (all pre-existing `#[ignore]`, none added); 21:37 → 22:18, load 19.2 |
| render tests (debug) | `cargo test -p forma-render --no-fail-fast` | pass: 14 binaries, 48 passed, 0 failed (heavy Cycles/perf tests print SKIP in debug) |
| render tests (release + gpu) | `cargo test -p forma-render --release --features gpu` per binary (`--lib`, `--test core/gpu/naga/perf/tex_*`), then `--test cycles -- --test-threads=1` | lib 1/1, core 12/12, gpu 8/8, naga 2/2, **perf 2/3 (1 fail, pre-existing)**, tex_cost 2/2, tex_gpu 6/6, tex_hints 5/5, tex_principled 5/5, tex_regress 1/1, tex_sample 6/6, cycles 5/5 (load 15–31) |

The single release `--no-fail-fast` run was split per binary because the shell's 2-hour
limit killed it twice while Cycles rendered its 4096-spp oracle references from an empty
cache (640×360 cornell: 4473 s at load 22; character: 1986 s at load 31).

**Failing test (pre-existing, unchanged):** `perf::t_i3_noise_scaling_character` — RMSE
slope −0.703 over 4..256 spp (threshold −0.5 ± 0.05), load 16.63. Same number as before
this track. `t_i3_noise_scaling_cornell`: −0.485 (pass).

Cycles oracle (release): T-I1 cornell lum 1.0005 / PSNR 36.8 dB, character lum 1.0001 /
47.0 dB; lights sun / point / spot / area / ellipse / world lum 0.9999 / 1.0001 / 0.9986 /
1.0002 / 1.0005 / 0.9999; T-D1 à-trous +10.0 / +2.7 dB; T-U5 RMS ≤ 0.0002 px. Skipped by
build features or scale (as on `world/main-dev`): T-D1 OIDN part (`oidn`), T-G3 (`hw-rt`),
T-I2 (nightly).

GPU vs CPU (llvmpipe): T-G1 lights 91.9–111.5 dB, cornell 106.7 dB; `tex_gpu` HDRI 109.3,
base colour 138.5, normal map 143.6, alpha 152.0, Principled v2 153.7, all features 88.2 dB,
0 px over the bar.

Cost (`tex_cost`, release, 128×96, 32 spp, load 16.6): constant 227.9 ms, v2 constants
×1.28, textured ×1.65, textured + HDRI ×1.58. Texture memory: 4K four-map 341.3 MiB of
texels, peak RSS 1125 MB, mip build + pack 8.0 s (load 16.9); 1K 21.3 MiB.

Logs (not committed): the session scratch directory `work/materials/gates2` and `gates4`.
