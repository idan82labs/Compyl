| scenario | target check found | coverage b->a | occlusion b->a | key (0.18) b->a | EV off a | clipped % b->a | black b->a | target closed | actions | after pass |
|---|---|---|---|---|---|---|---|---|---|---|
| no_camera | yes | n/a -> 0.096 | n/a -> 0.000 | n/a -> 0.180 | 0.000 | n/a -> 0.000 | n/a -> no | yes | camera.push; EV -0.29 | PASS |
| subject_out_of_frame | yes | 0.000 -> 0.096 | none -> 0.000 | none -> 0.180 | 0.000 | 0.000 -> 0.000 | no -> no | yes | camera.push; EV -0.29 | PASS |
| occluded_by_wall | yes | 0.055 -> 0.081 | 1.000 -> 0.000 | 0.244 -> 0.180 | 0.000 | 0.000 -> 0.000 | no -> no | yes | camera.push; EV +0.51 | PASS |
| near_clip_slices_subject | yes | 0.055 -> 0.055 | 0.000 -> 0.000 | 0.019 -> 0.180 | -0.000 | 0.000 -> 0.000 | no -> no | yes | fix:CLIP_PLANES; EV -0.24 | PASS |
| far_clip_cuts_set | yes | 0.055 -> 0.055 | 0.000 -> 0.000 | 0.050 -> 0.180 | -0.000 | 0.000 -> 0.000 | no -> no | yes | fix:CLIP_PLANES; EV -0.24 | PASS |
| lights_disabled_black | yes | 0.055 -> 0.055 | 0.000 -> 0.000 | 0.000 -> 0.180 | -0.000 | 0.000 -> 0.000 | yes -> no | yes | lighting.apply; EV +0.65 | PASS |
| lights_100x_too_bright | yes | 0.055 -> 0.055 | 0.000 -> 0.000 | 20.201 -> 0.180 | -0.000 | 37.245 -> 0.000 | no -> no | yes | fix:EXPOSURE; lighting.apply; EV +0.65 | PASS |
| standard_view_blown | yes | 0.055 -> 0.055 | 0.000 -> 0.000 | 1.157 -> 0.180 | -0.000 | 36.586 -> 0.000 | no -> no | NO | fix:EXPOSURE; EV -2.68 | FAIL |
| armature_rest_position | yes | 0.056 -> 0.055 | 0.000 -> 0.000 | 0.214 -> 0.180 | -0.000 | 0.000 -> 0.000 | no -> no | yes | fix:REST_POSITION_ON; EV -0.24 | PASS |
| resolution_50pct | yes | 0.055 -> 0.055 | 0.000 -> 0.000 | 0.212 -> 0.180 | -0.000 | 0.000 -> 0.000 | no -> no | yes | fix:RES_PERCENT; EV -0.24 | PASS |
| simplify_left_on | yes | 0.055 -> 0.055 | 0.000 -> 0.000 | 0.212 -> 0.180 | -0.000 | 0.000 -> 0.000 | no -> no | yes | fix:SIMPLIFY_LEFT_ON; EV -0.24 | PASS |
| absurd_samples_no_adaptive | yes | 0.055 -> 0.055 | 0.000 -> 0.000 | 0.212 -> 0.180 | -0.000 | 0.000 -> 0.000 | no -> no | yes | fix:SAMPLES_ABSURD; EV -0.24 | PASS |
| dof_focused_far_behind | yes | 0.055 -> 0.055 | 0.000 -> 0.000 | 0.210 -> 0.180 | -0.000 | 0.000 -> 0.000 | no -> no | yes | fix:DOF_UNFOCUSED; EV -0.24 | PASS |
| frame_range_short | yes | 0.055 -> 0.055 | 0.000 -> 0.000 | 0.212 -> 0.180 | -0.000 | 0.000 -> 0.000 | no -> no | NO | EV -0.24 | FAIL |
| denoiser_off_low_samples | yes | 0.055 -> 0.055 | 0.000 -> 0.000 | 0.212 -> 0.180 | -0.000 | 0.000 -> 0.000 | no -> no | yes | fix:DENOISE_OFF; EV -0.24 | PASS |

13/15 scenarios pass after the pipeline (7/15 passed before).
