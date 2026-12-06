# Brief: the twelve-person comparison, for a fresh agent

You are given this repository and nothing else. Make the same twelve people the figures track
made, in the same poses, with the engine's own tools, so the two sets of pictures can be put
side by side. Do not look at the track's pictures before you have made yours.

## The people

Four skin tones × three builds; sexes and ages alternate as listed (28 and 61 years). Use
these statements exactly (they are also written by the render program to `twelve.txt`):

```text
female age=28 build=slim skin=light wearing="jeans, t-shirt, sneakers" seed=700
male age=28 build=average skin=light wearing="shirt, trousers, shoes" seed=701
female age=61 build=heavy skin=light wearing="long-sleeve shirt, skirt, shoes" seed=702
male age=61 build=slim skin=olive wearing="jeans, t-shirt, sneakers" seed=703
female age=28 build=average skin=olive wearing="shirt, trousers, shoes" seed=704
male age=28 build=heavy skin=olive wearing="long-sleeve shirt, trousers, shoes" seed=705
female age=61 build=slim skin=brown wearing="jeans, t-shirt, sneakers" seed=706
male age=61 build=average skin=brown wearing="shirt, trousers, shoes" seed=707
female age=28 build=heavy skin=brown wearing="long-sleeve shirt, skirt, shoes" seed=708
male age=28 build=slim skin=very_dark wearing="jeans, t-shirt, sneakers" seed=709
female age=61 build=average skin=very_dark wearing="shirt, trousers, shoes" seed=710
male age=61 build=heavy skin=very_dark wearing="long-sleeve shirt, trousers, shoes" seed=711
```

## The poses and pictures (each at 2×: 600 × 1200 px bodies, 1040 × 1040 px heads)

1. Neutral A-pose (the rest pose), front.
2. Neutral A-pose, side (from the figure's left).
3. Walking, mid-stride (left hip flexed 22°, right hip extended 12°, right knee 28°, left
   knee 6°; arms lowered to 8° abduction, elbows 15° / 25°), three-quarter view.
4. Seated on a plain seat (hips and knees 88°, arms lowered, elbows 40°), three-quarter.
5. Head close-up, smiling (the `smile` expression at full strength), front.

## Tools (use only these)

- `bench/world/figures/fetch_assets.sh` once (third-party assets, sha256-checked; nothing
  third-party may be committed).
- `forma-figure person <dir> <name> <map_size> "<statement>"` writes the whole person
  (`forma-figure/2`: body, garments, hair, eyes, mouth, skin maps, expression poses).
- `world make <name> : person …` and `ask <name>` in the engine (`forma-world`).
- The render program `bench/world/figures/render` (`cargo run --release --manifest-path
  bench/world/figures/render/Cargo.toml -- <out_dir> twelve`), which poses with
  `quality::pose_for` (standard motions, mirrored to the right side) and the shipping
  deformation (dual quaternion + contact pass + local volume), and renders with the engine's
  CPU path tracer. Or the Blender bridge (`blender/forma_bridge/figure.py`, fixed commands) if
  Blender is installed: import the `forma-figure/2` file and pose the bones.

## What to check and report (one line per person and pose)

- The statement parses and builds; the report line (`FIGURE …`, solved residuals, any
  `EXTRAPOLATED` levers, `ERR IMPLAUSIBLE` refusals) is copied verbatim.
- Visual critique in plain words, per picture: does the body read as this sex, age and build
  (not muscular for an average woman, not a balloon for a heavy one)? Skin tone as named?
  Eyes, brows, lashes, lips and nails visible? Toes separated? Hair plausible at the
  close-up? Garments without skin poking through? Joints at the walk and seated poses without
  pinching, collapse or limbs passing into the body?
- Times: build ms, person ms, render s.
- Anything that fails: say so, with the command and its output. Do not tune a statement to
  make a picture look better; the statements above are fixed.

## Constraints

Edit nothing outside your own output directory. No network beyond the fetch script's hosts.
Name no AI model anywhere. Report in under 500 words with the picture paths.
