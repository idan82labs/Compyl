# What the figures track needs from the render track for skin

Our people look plastic in the engine's path tracer because it draws them with one flat colour
per skin region: no texture, no bump, no subsurface. Everything below already exists on our
side and is exported; what is missing is the renderer taking it. `crates/forma-render` is not
this track's, so this is a request, not a patch.

## What we already produce (per person, `forma-figure/2`, `export.rs`)

| item | where | content |
|---|---|---|
| region materials | `materials[]`, `face_material[q]` | 12 regions (face, cheeks, nose, lips, palms, soles, nails, elbows, knees, lid margins, scalp, body); each `base_color` (display sRGB), `roughness`, `subsurface_weight`, `subsurface_radius` [r, g, b] in metres (mean free path from the chromophore optics, typically 2.05 / 0.62 / 0.34 mm) |
| albedo map | `skin.maps.albedo` (PNG, sRGB, 2048² default) | melanin and blood mottling, region transitions |
| roughness map | `skin.maps.roughness` (PNG, linear) | per texel |
| height map | `skin.maps.height` (PNG, linear, `bump_distance` 0.4 mm) | pores: 0.7 mm cells on the face, 1.2 mm elsewhere |
| UVs | `uvs`, `face_uvs[q]` | the asset's UV layout, per quad corner |

Blender takes all of it (bridge `figure.py`: Principled BSDF with the maps and bump, random-walk
subsurface).

## What the engine's renderer needs to take (smallest useful steps, in order)

1. **Textured base colour**: per-corner UVs on a mesh and a texture lookup for `base_color`
   (bilinear, sRGB → linear). This alone removes most of the "plastic" look (mottling, lips,
   nails, palms).
2. **Bump from a height map** (finite differences in UV space, `bump_distance` scale) and a
   roughness map. Pores and fine relief at close range.
3. **Subsurface for skin**: the cheapest physically based option the integrator can carry —
   either (a) Burley normalized diffusion as a BSSRDF evaluated by importance-sampled probe
   rays around the hit point (disk sampling, per-channel radius `d = subsurface_radius`), or
   (b) a random walk inside the closed body mesh with per-channel extinction from the same
   radii. Driven per material by `subsurface_weight` and `subsurface_radius`; nothing else is
   needed from us. Without it skin under studio lights reads as painted.

## How we would check it (figures side)

- The same head close-up and A-pose front panels (`sheet_twelve.jpg`) rendered with 1, then
  1+2, then 1+2+3, beside Blender Cycles from the same exchange file; ITA° of the rendered
  cheek patch against the tone's computed ITA° (`skin.md`), within ±5°.
- Pores visible at 2× head close-ups, invisible at full-body distance (no aliasing shimmer).
