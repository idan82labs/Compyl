# Garments: poke-through over the standard poses

`cargo run --release -p forma-figure --example outfit -- <dir>` (2026-12-06): three bodies (slim female 1.70 m, average male 1.78 m, heavy male 1.74 m 112 kg) × four outfits, 22 standard poses each with contact skinning; garments re-posed from their attachment at each pose. Poke = a hidden skin vertex whose outward ray (two of three jittered) escapes past every garment and all other skin; depth = distance to the nearest garment. Gate 3 mm.

| body | outfit | garments (mass g) | hidden skin quads | poses | worst poke mm (pose) | poke > 3 mm |
|---|---|---|---|---|---|---|
| slim | casual | underwear 15, socks 51, t-shirt 101, jeans 398, sneakers 816 | 6178 | 22 | 0.0 (-) | 0 | dress 132 ms
| slim | office | underwear 15, socks 51, shirt 103, trousers 290, jacket 306, shoes 816 | 7926 | 22 | 0.0 (-) | 0 | dress 147 ms
| slim | dress | underwear 15, dress 69, shoes 816 | 2733 | 22 | 0.0 (-) | 0 | dress 81 ms
| slim | summer | underwear 15, t-shirt 101, shorts 84, skirt 89, sneakers 816 | 3000 | 22 | 0.0 (-) | 0 | dress 96 ms
| average | casual | underwear 17, socks 56, t-shirt 124, jeans 426, sneakers 856 | 6221 | 22 | 0.0 (-) | 0 | dress 119 ms
| average | office | underwear 17, socks 56, shirt 129, trousers 309, jacket 387, shoes 856 | 8151 | 22 | 0.0 (-) | 0 | dress 191 ms
| average | dress | underwear 17, dress 87, shoes 856 | 2705 | 22 | 0.0 (-) | 0 | dress 68 ms
| average | summer | underwear 17, t-shirt 124, shorts 89, skirt 93, sneakers 856 | 2963 | 22 | 0.0 (-) | 0 | dress 97 ms
| heavy | casual | underwear 19, socks 54, t-shirt 163, jeans 469, sneakers 847 | 5801 | 22 | 0.0 (-) | 0 | dress 110 ms
| heavy | office | underwear 19, socks 54, shirt 172, trousers 332, jacket 546, shoes 847 | 6907 | 22 | 0.0 (-) | 0 | dress 141 ms
| heavy | dress | underwear 19, dress 110, shoes 847 | 2579 | 22 | 0.0 (-) | 0 | dress 70 ms
| heavy | summer | underwear 19, t-shirt 163, shorts 99, skirt 106, sneakers 847 | 2684 | 22 | 0.0 (-) | 0 | dress 96 ms

Result: no skin shows through any outfit in any pose (0 of 264 body × outfit × pose cases above 3 mm). History: a loose t-shirt cuff once showed the skin just inside it (17 mm); culling now keeps skin within 3 × the hem's stand-off + 1 cm of every hem.
