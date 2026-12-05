# Film snapshot (`film_build`): evidence

Blender: `bpy` 5.3.0 module. Regenerate with
`FORMA_BLENDER_PY=… FORMA_FILM_EVIDENCE=$PWD/docs/world/evidence/film cargo test --release -p forma-world --test film_camera --test film_silhouette`.

| proof | test | gate | measured |
|---|---|---|---|
| Skinning vs Blender's evaluated mesh, 6 poses each (rest, moderate, extreme bends, large random, hip offset, deep crouch); FK path and pulled-sample path | `film_skin::skinning_matches_blender` | ≤ 0.1 mm @ 1.7 m | mixamo 0.00036, mixamo ×1.1 scaled 0.00058, rigify (B-bones flattened in Blender) 0.00097, film_smooth (UE-style, 8 influences, twist bones, unweighted badge, armature moved/turned/scaled) 0.00057 mm |
| Same, not gated (Blender is not straight-bone LBS) | | reported | rigify with B-bones 73.3 mm; Preserve Volume (dual quaternion) 50.1 mm |
| T7 (a) `FilmCamera::project` vs `world_to_camera_view`, 50 seeded cameras × 9 points | `film_camera` | ≤ 0.01 px | rms 1.09e-4, max 2.98e-4 px (n = 450) |
| T7 (b) Workbench render centroid vs projected silhouette centroid | `film_camera` | ≤ 0.5 px RMS | rms 0.111, max 0.141 px (n = 387; 63 crowded/tiny spheres skipped). Constant offset (0.033, −0.105) px across every camera kind: render sampling, not the camera model |
| Silhouette IoU, skinned character, 10 poses × 5 cameras (shift, pixel aspect ≠ 1, vertical fit, ortho) | `film_silhouette` | ≥ 0.98 per image | AA off: min 0.99875, mean 0.99988; 8× AA, alpha ≥ 0.5: min 0.98905, mean 0.99745 |
| `FrameBuilder` vs Blender on `film_scene`, frames 1/12/24 | `film_frame` | rigid 0.01 mm, skin 0.1 mm, camera 0.01 px | rigid 8.6e-8 m, skinned body (pulled bone samples) 3.8e-7 m, camera 1.1e-4 px (225 probes), light poses 8.7e-8; object set, light set, powers, sizes, world radiance exact |
| Raster vs analytic ray casts (3 cameras) | `film_unit` | boxes: ≤ 2 px differ | boxes 0 px differ, depth ≤ 3.6e-7 m; sphere (256×128 UV) 0–2 px missed of 4.7k–8.6k, 0 extra, depth within the tessellation bound |

Timings (release, one core): skinning 240,832 tris / 120k verts 19.0 ms; whole
`FrameBuilder::frame` at 240,834 tris 26.8 ms; ID raster 1920×1080 of it 38.0 ms; raster of
the 11.5k-tri character at ~480×360 1.5 ms.

Files: `t7_overlay.png` (our projected centres as crosses on Blender's renders),
`t7_error_histogram.png` (+ `.txt`; red line = gate), `t7_results.json`,
`silhouette_diff_p*_c*.png` (white both, red Blender only, cyan ours only; AA off; the worst
image is p7_c3), `silhouette_results.json` (every image, both AA settings).

Known gaps (Blender shows, the snapshot does not carry): B-bone curvature, dual-quaternion
skinning, modifiers before/after the armature, shape keys, sharp edges and custom split
normals (smooth shading is per vertex; Blender's vertex normals come from polygons, ours
from triangles: about 0.015° at rest, up to tens of degrees p99 on flat-ish quads under
extreme bends), textures and node graphs (Estimated provenance), area-light spread, square
spots, `normalize = false` power (formula from RNA, not render-checked), particles, hair,
volumes, curves/text objects.
