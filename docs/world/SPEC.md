# forma-world: agent reference

Physics for a Blender scene. You say what rests on what; the engine computes the numbers,
checks the physics and writes to a working copy. Your file is never changed.

Call `forma-world <tool> "<text>" [--json] [--seed N] [--session DIR]`. Tools: `world`, `ask`.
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
ask findings(); materials()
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

## act (reserved)

Character actions (`act hero: walk(to=chair) > sit(on=chair)`). Not in this build.

## shot (reserved)

Camera, light, preflight and render. Not in this build.

## tx (reserved)

Checkpoints and revert. Not in this build.
