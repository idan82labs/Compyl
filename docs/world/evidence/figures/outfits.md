# Outfits: poke-through at 22 standard poses and the deepest hollow at rest

Command: `cargo run --release -p forma-figure --example outfit -- <dir>` (2026-12-06). Poke-through: visible skin through the outfit, gate 3 mm. Hollow: the deepest point of a garment inside the convex hull of its own section (1 cm sections; trunk from the hip joints to the armpits, limbs normal to their axes, sleeve roots within 13 cm of the shoulder excluded), gate 3 mm.

| body | outfit | garments (mass g) | hidden skin quads | poses | worst poke mm (pose) | poke > 3 mm | deepest hollow mm (garment; gate 3) |
|---|---|---|---|---|---|---|---|
| slim | casual | underwear 16, socks 51, t-shirt 109, jeans 424, sneakers 801 | 5993 | 22 | 0.0 (-) | 0 | 0.3 (underwear) | dress 140 ms
| slim | office | underwear 16, socks 51, shirt 107, trousers 311, jacket 315, shoes 801 | 7137 | 22 | 0.0 (-) | 0 | 0.4 (jacket) | dress 166 ms
| slim | dress | underwear 16, dress 73, shoes 801 | 2553 | 22 | 0.0 (-) | 0 | 0.5 (dress) | dress 71 ms
| slim | summer | underwear 16, t-shirt 109, shorts 90, skirt 91, sneakers 801 | 2865 | 22 | 0.0 (-) | 0 | 0.3 (underwear) | dress 105 ms
| average | casual | underwear 19, socks 56, t-shirt 129, jeans 465, sneakers 839 | 5998 | 22 | 2.1 (hip_flex 0°, 1 vertices) | 0 | 0.4 (jeans) | dress 134 ms
| average | office | underwear 19, socks 56, shirt 131, trousers 355, jacket 383, shoes 839 | 7142 | 22 | 0.0 (-) | 0 | 0.2 (jacket) | dress 163 ms
| average | dress | underwear 19, dress 88, shoes 839 | 2575 | 22 | 0.0 (-) | 0 | 0.4 (dress) | dress 74 ms
| average | summer | underwear 19, t-shirt 129, shorts 99, skirt 98, sneakers 839 | 2850 | 22 | 0.0 (-) | 0 | 0.4 (t-shirt) | dress 104 ms
| heavy | casual | underwear 17, socks 58, t-shirt 146, jeans 512, sneakers 841 | 5738 | 22 | 0.0 (-) | 0 | 0.2 (t-shirt) | dress 132 ms
| heavy | office | underwear 17, socks 58, shirt 147, trousers 392, jacket 449, shoes 841 | 6327 | 22 | 0.0 (-) | 0 | 0.3 (trousers) | dress 174 ms
| heavy | dress | underwear 17, dress 102, shoes 841 | 2438 | 22 | 0.0 (-) | 0 | 0.2 (dress) | dress 81 ms
| heavy | summer | underwear 17, t-shirt 146, shorts 104, skirt 106, sneakers 841 | 2632 | 22 | 0.0 (-) | 0 | 0.2 (t-shirt) | dress 113 ms
