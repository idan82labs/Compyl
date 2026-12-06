# Expressions and gaze

`cargo run --release -p forma-figure --example expressions` (2026-12-06): 20 sampled faces (seeds 7000–7019), each expression at intensity 1, dual-quaternion skinned. Ranges over the 20 faces. Landmarks: the vertices most weighted to the mouth-corner (levator05.L), lip-centre (oris05, oris01), lid (orbicularis03/04.L, margin nearest the eye's front) and brow (oculi01.L) bones.

| expression | mouth corner travel mm | lip landmark distance mm | lid gap (vertical) mm | brow lift mm |
|---|---|---|---|---|
gaze (35.0, 0.0): pupil direction yaw 38.8° pitch -8.6°
gaze (0.0, 25.0): pupil direction yaw 3.9° pitch 16.4°
gaze (60.0, 0.0): pupil direction yaw 38.8° pitch -8.6°
| neutral | 0.0–0.0 | 12.9–15.1 | 6.0–9.9 | 0.0–0.0 |
| smile | 6.2–7.8 | 16.1–18.6 | 5.7–9.5 | 0.0–0.0 |
| frown | 0.5–1.7 | 13.4–15.7 | 6.0–9.9 | -3.5–-2.9 |
| surprise | 2.9–3.6 | 26.6–30.0 | 6.7–10.3 | 4.9–5.8 |
| blink | 0.0–0.0 | 12.9–15.1 | 0.3–2.0 | 0.0–0.0 |
| jaw_open | 7.2–9.0 | 47.3–54.3 | 6.0–9.9 | 0.0–0.0 |

Gaze: the pupil direction at rest is (3.9°, −8.6°) from the eye bone head; a 35° yaw request gives 38.8° (34.9° of turn), a 25° pitch request 16.4° (25.0°); 60° is clamped to the 35° limit. Lip landmark distance at neutral is the landmarks' spacing (12.8–15.1 mm), not an opening; jaw open adds 34–39 mm. Critique: the smile pulls the upper lip more than it lifts the corners; the frown is subtle. Renders: `expressions.png`.
