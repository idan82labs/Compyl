# Hair: styles, strands, points inside the body, scalp coverage

Command: `cargo run --release -p forma-figure --example hair -- <dir>` (2026-12-06; one figure, male 1.78 m, seed 41).
Scalp guides now carry child strands (2 for short styles, 3 for loose, 5 wider ones for tied styles) offset across the strand and gathered toward the tip (clumping 0.7), only on the outside of their guide; every strand has a lightness factor 0.85–1.15. Coverage: of the scalp skin facing each standard view (front, side, back; orthographic), the share visible through the hair ribbons at 1.2 × the strand radius. Gate ≤ 2 % for loose styles (stated before measuring); buzz cuts show the scalp by nature.

 style | strands | ms | scalp/beard points inside body | scalp visible front / side / back (ribbons ×1.2; gate ≤ 2 %) 
---|---|---|---|---
 bald | 220 | 16 | 0 (0.00 %) | 0.0 / 0.0 / 0.0 % 
 buzz | 9220 | 95 | 1 (0.00 %) | 35.5 / 36.5 / 48.6 % 
 short | 18220 | 172 | 108 (0.09 %) | 1.6 / 0.8 / 0.3 % 
 short_curly | 18220 | 306 | 233 (0.12 %) | 1.4 / 0.0 / 0.0 % 
 medium | 20220 | 248 | 148 (0.07 %) | 0.5 / 0.0 / 0.0 % 
 bob | 20220 | 290 | 127 (0.06 %) | 0.7 / 0.0 / 0.0 % 
 long | 18220 | 421 | 225 (0.07 %) | 0.9 / 0.0 / 0.3 % 
 long_curly | 18220 | 906 | 3877 (0.88 %) | 0.5 / 0.0 / 0.0 % 
 afro | 28220 | 712 | 242 (0.03 %) | 3.0 / 0.0 / 0.0 % 
 ponytail | 27220 | 345 | 217 (0.04 %) | 18.4 / 3.5 / 0.0 % 
 bun | 27220 | 180 | 235 (0.05 %) | 17.5 / 3.5 / 0.3 % 
 short | 27220 | 322 | 108 (0.08 %) | 1.6 / 0.8 / 0.3 % 
 short | 24220 | 241 | 108 (0.07 %) | 1.6 / 0.8 / 0.3 % 
 buzz | 15220 | 285 | 1 (0.00 %) | 35.5 / 36.5 / 48.6 % 

Not met: afro front 3.0 %; ponytail and bun 17–18 % from the front — mostly the band at the front hairline in front of the first roots, which hair pulled back leaves bare (8 wider children per guide only bring it to 14 % and put 0.2 % of points inside the head, so 5 are kept); long curly 0.88 % of points inside the body (curls over the shoulders).
