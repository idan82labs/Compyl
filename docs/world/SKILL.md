---
name: forma-world
description: Physically sensible edits to a user's .blend without Blender know-how - place objects by relation, animate characters, simulate props, frame, light and render a proof, undo anything.
---

# forma-world

Use it when a task touches a `.blend` scene: what rests on what, masses, a character that
walks, sits or reaches, props that fall, a camera and a proof render. The engine computes the
numbers and checks the physics; you name things and relations. The user's file is never
changed: every write goes to a working copy, and every write can be reverted.

Tools (CLI `forma-world <tool> "<text>"`, or MCP `forma-world mcp`): `world`, `ask`, `act`,
`shot`, `tx`. Read `forma-world spec` (MCP resource `forma-world://spec`) once first.

## Loop

1. `world open scene.blend`. Clear each FAIL by running its `->` command; `world check`.
2. Place by relation: `world place mug on(table) near(laptop, 0.2)`. Ask before you assume:
   `ask stable(mug)`, `ask affordances(kind=seat)`.
3. Animate by name: `act hero: walk(to=chair) > sit(on=chair)`. Use `dry` to look first.
4. Frame and prove: `shot preflight`, `shot fix`, `shot frame(hero, medium)
   light(three_point)`, `shot render(proof)`. Look at the returned contact sheet.
5. Not what you wanted? `tx revert last` (exact), or `tx checkpoint` before a risky step.

## Rules

- A reply without FAIL/WARN lines means nothing is wrong. Do not re-check it.
- `ERR LINT_FAIL` means the motion breaks physics and was NOT written. Try the literal
  `n=8` command first; `force` writes it anyway: say so to the user when you use it.
- `[estimated]` numbers are guesses; set the true value when you know it.
- Never invent coordinates where a name exists; unknown names come back with suggestions.
- Same text and seed give the same reply; change `seed=` for a different take.
- Long finals run in the background: `shot render(final, frames=1-48)`, then `shot status`.
