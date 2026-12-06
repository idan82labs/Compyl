# Hair styles

`cargo run --release -p forma-figure --example hair -- <dir>` (2026-12-06), male 1.78 m (seed 41), one style at a time; brows (140 strands) and lashes (80) in every row. 'Inside' counts scalp and beard points inside the body (brows and lashes sit at the eye openings, where a parity test is undefined).

| style | beard | strands | points | length m | ms | scalp/beard points inside body |
|---|---|---|---|---|---|---|
| bald | none | 220 | 660 | 2 | 15 | 0 (0.00 %) |
| buzz | none | 9220 | 27596 | 59 | 89 | 2 (0.01 %) |
| short | none | 6220 | 41943 | 307 | 141 | 29 (0.07 %) |
| short_curly | none | 6220 | 65552 | 596 | 285 | 1 (0.00 %) |
| medium | none | 5220 | 54399 | 720 | 229 | 10 (0.02 %) |
| bob | none | 5220 | 54099 | 776 | 242 | 6 (0.01 %) |
| long | none | 4720 | 76013 | 1620 | 400 | 3 (0.00 %) |
| long_curly | none | 4720 | 110741 | 2145 | 900 | 0 (0.00 %) |
| afro | none | 7220 | 173262 | 1995 | 734 | 8 (0.00 %) |
| ponytail | none | 4720 | 98940 | 2013 | 311 | 0 (0.00 %) |
| bun | none | 4720 | 85531 | 1559 | 190 | 0 (0.00 %) |
| short | stubble | 15220 | 59943 | 324 | 266 | 46 (0.08 %) |
| short | short | 12220 | 77943 | 376 | 286 | 34 (0.04 %) |
| buzz | full | 15220 | 63596 | 255 | 249 | 2 (0.00 %) |

Renders: `hair.png` (engine ribbons, front and back).
