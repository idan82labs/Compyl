# Skin colour from chromophores

`cargo run --release -p forma-figure --example skin_tones` (2026-12-06). Model and citations: `crates/forma-figure/src/dermis.rs`; the 4 % stratum-corneum term is the one calibrated value. Blood fraction 0.7 % (figures sample 0.5–0.9 %).

| tone | melanin | albedo R G B (linear) | L* | a* | b* | ITA ° | category | mean free path R G B mm |
|---|---|---|---|---|---|---|---|---|
| very_light | 0.020 | 0.545 0.353 0.320 | 68.9 | 11.6 | 8.5 | 65.9 | very light | 2.05 0.62 0.34 |
| light | 0.045 | 0.504 0.310 0.250 | 65.5 | 11.7 | 12.8 | 50.6 | light | 2.05 0.62 0.34 |
| medium | 0.090 | 0.438 0.247 0.165 | 60.0 | 12.2 | 18.5 | 28.5 | intermediate | 2.05 0.62 0.34 |
| olive | 0.130 | 0.387 0.203 0.118 | 55.7 | 12.9 | 21.7 | 14.8 | tan | 2.05 0.62 0.34 |
| brown | 0.190 | 0.323 0.154 0.079 | 50.1 | 14.0 | 23.7 | 0.2 | brown | 2.05 0.62 0.34 |
| dark | 0.280 | 0.249 0.107 0.054 | 43.3 | 15.1 | 22.5 | -16.6 | brown | 2.05 0.62 0.34 |
| very_dark | 0.400 | 0.179 0.073 0.043 | 36.6 | 15.1 | 17.5 | -37.4 | dark | 2.05 0.62 0.34 |

ITA categories (Chardon et al. 1991; Del Bino & Bernerd 2013): very light > 55°, light 41–55°, intermediate 28–41°, tan 10–28°, brown −30…10°, dark < −30°. Six categories are covered by seven tones (`dark`, 0.28, falls in brown). Without the stratum term the darkest tone had b* ≈ 34 (orange); measured dark skin is about 13–20.

Regions (melanin ×, blood ×, roughness): body 1/1/0.58, face 1/1.15/0.52, cheeks 1/1.7/0.52, nose 1/1.5/0.46, lips 0.85/3.5/0.36, palms 0.3/1.3/0.55, soles 0.3/1.1/0.6, nails 0.15/2.0/0.18 (+35 % keratin white), elbows 1.25/0.9/0.58, knees 1.2/0.9/0.56, lid margins 0.5/2.0/0.08, scalp tinted 60 % toward the hair colour.

Baked maps (`forma-figure person <dir> <name> 2048 …`): albedo (sRGB), roughness and height (bump, pores 0.7 mm cells on the face, 1.2 mm elsewhere), 2048² (≈ 0.9 mm per texel over the body's UV layout), islands dilated 4 texels; PNG written by our own encoder (stored deflate, 12.6 MB albedo, 4.2 MB each other).
