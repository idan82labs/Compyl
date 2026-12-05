# forma-world: agent reference

Physics for a Blender scene. You say what rests on what; the engine computes the numbers,
checks the physics and writes to a working copy. Your file is never changed.

Call `forma-world <tool> "<text>" [--json] [--seed N] [--session DIR]` or use MCP
(`forma-world mcp`). Tools: `world`, `ask`, `act`, `shot`, `tx`.
Separate statements with `;` or newlines. Units: m, kg, s, degrees, m/s²; numbers may carry
`cm mm g ms`. Quote names with spaces: `"Cube 001"`.

## world: open, change, place, check

```text
world open shot.blend
world show
world show mug
world set gravity=1.62
world set gravity=(0,0,-3.7) fps=24 seed=7
world set mug.mass=0.35 mug.material=ceramic table.role=static crate.friction=0.6
world set mug.mass=auto
world set Armature.bone.LeftFoot=foot.L
world place mug on(table)
world place mug on(table) near(lamp, 0.1, 0.4) facing(chair)
world check
```

- `open` also takes a `.fp` script or a scene-pull folder; reopening an unchanged file keeps
  your settings.
- `set` keys: `gravity fps seed`, `<body>.mass|material|role|friction|restitution`,
  `<armature>.mass`, `<armature>.bone.<Role>=<bone>`. `auto` removes your setting.
  Precedence: your setting > the file's rigid-body settings > engine guess.
- `place` relations: `on(T)` `in(T)` are hard (supported, no penetration); `against(T, gap)`
  `near(T, max)` `near(T, min, max)` `facing(T, deg)` `aligned(T, x|y)` `beside(T, gap)` are
  soft. The solver picks the pose; an impossible request is refused with the reason.
- `check` re-tests placed relations and the stability of every dynamic body.

## ask: read-only questions

```text
ask mass(mug) com(mug) inertia(mug) dims(mug) where(mug)
ask distance(mug, lamp); supports(mug); relations(mug)
ask stable()
ask stable(mug)
ask stable(sim, seeds=32)
ask tip(mug); slide(mug)
ask settle(seeds=64)
ask drop(mug, z=1.5)
ask predict(ball, v=(2,0,0), t=2)
ask los(CAM_main, mug)
ask fits(sofa, hole=(0.9,2)); fits(mug, box=(0.1,0.1,0.12)); fits(book, shelf)
ask affordances(kind=seat)
ask findings(); materials(); lint(hero)
```

`stable()` is the instant static check; `stable(sim, seeds=N)` and `settle(seeds=N)` run N
perturbed simulations. `drop(x, z=1.5)` releases x with its base at height z (`h=` raises it
by h). `predict` launches x at `v` m/s (spin `w` rad/s) and lists events for `t` s. Word form
works too: `ask mass mug`.

## Reading replies

```
WORLD r3 shot.blend blender=5.3 fps=24 g=(0,0,-9.81) bodies=5 (static 2, dynamic 3) chars=1
 FAIL TOPPLES book: COM is 6.0 cm outside its support on table (move ≥6.0 cm toward -X) -> world place book on(table)
 WARN MASS_EST crate: open mesh: 12 kg = hull volume × wood density [estimated] -> world set crate.mass=12
```

- Header: revision `rN` (+1 per change). Then FAIL (physically wrong), WARN (guessed or
  fragile), answers. No FAIL/WARN lines: nothing is wrong.
- `-> …` is a literal fix command. A number in it is the engine's estimate; use the true
  value when you know it.
- Tags: none = exact or declared (by you or the file); `[estimated]` = tables, hulls,
  defaults; `[simulated]` = seeded simulation (same seed, same answer).
- `ERR PARSE col N` shows a valid example; unknown names list the closest ones.
  `… +N more (cmd)`: the list was cut; run cmd.

## Idioms

1. After `open`, clear every FAIL (run its `->` command), then `world check`.
2. Place by relation, never by coordinates: `world place mug on(table) near(laptop, 0.2)`.
3. Make numbers you care about exact: `world set crate.mass=12`.
4. Before relying on a fragile setup: `ask stable(sim, seeds=32)`.

## act: character actions and props

```text
act hero: walk(to=chair) > sit(on=chair) > reach(R, mug)
act hero: walk(to=door, speed=slow) > turn(angle=180) seed=3 n=8
act hero: jump(to=crate) > look(at=lamp) dry
act hero: wait(1.5) > stand() force
act props: simulate(t=5)
act report
```

- Actions, chained with `>`: `walk(to=T, speed=slow|fast|m/s)` `turn(angle=deg)` `turn(to=T)`
  `sit(on=seat)` `stand()` `wait(s)` `reach(L|R, T)` `jump(to=T)` `look(at=T)`. T is a body
  name or `(x, y, z)`; prefer names.
- `act` plans `n` seeded candidates, lints each (skating, penetration, balance, friction,
  joint limits, target reached) and keeps the best. Without FAIL it writes the clip, reads it
  back from Blender and reports the bake error. With FAIL nothing is written: `ERR LINT_FAIL`
  plus literal commands for more candidates (`n=8`) or `force` (a decision, not a fix).
- Options: `seed=N` `n=1..32` (4) `variation=0..1` `dry` (never write) `force`.
- `props: simulate(t=s)` writes the dynamic bodies' motion. `report`: full lint report.

```
ACT hero r2 9.08s 218f f1-f218 seed=7 cand 3/4  LINT FAIL 9F 4W skate 0mm/f pen 0.8mm zmp 12.1cm  bake 3.5e-5deg/3.6e-4mm  push mp_afd09e4182fb
 FAIL M6_FRICTION floor: f142-f143 needs mu 2.99, 'floor' has 0.62: feet would slip
```

## shot: camera, light, render

```text
shot preflight
shot fix
shot fix(FRAME_RANGE)
shot frame(hero, medium) light(three_point)
shot frame(mug, close, low)
shot check
shot render(proof)
shot render(preview, frame=12)
shot render(final, frames=1-48) renderer=engine
shot status
```

- `preflight`: what would go wrong in a render. `fix` applies safe fixes; one that changes
  the look is listed as `-> shot fix(ID)` and runs only when named.
- `frame(subject, wide|full|medium|close|ecu, eye|low|high)` sets the camera;
  `light(three_point|studio_soft|overcast)`. `check` measures coverage and occlusion.
- `render(proof)`: a 6-frame contact sheet (path returned) with coverage, occlusion, clipping
  and exposure key; applies the exposure fix (`render(proof, exposure=keep)` skips it).
  `render(preview)`: one frame, 640 px. `render(labels, frame=12)` (engine only): object ID,
  depth (mm) and normal PNGs from one ray per pixel, no shading. `render(final)` runs in the
  background; `status` reports progress.
- `renderer=auto|engine|blender` (default `auto`). `engine` is the built-in path tracer
  (binary `forma-studio`; elsewhere `ERR NOT_AVAILABLE`). `auto` uses it for
  proofs, previews and labels; finals go to Cycles (engine finals are not yet at parity). Each reply names renderer,
  device, samples and time; `WARN APPROXIMATED` lists what the engine approximated.

## tx: changes, revert, checkpoints

```text
tx list
tx revert last
tx revert mp_afd0
tx checkpoint before_sit
tx restore before_sit
```

Every write (`world place`, `act`, `shot` fixes, camera, light, exposure) is one change with
an id. `revert <id|prefix|last>` returns the scene exactly to its state before that change.
`checkpoint` saves the working copy and settings; `restore` returns to them.
