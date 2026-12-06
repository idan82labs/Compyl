# Grasps

`cargo run --release -p forma-figure --example grasp` (2026-12-06). Gate: penetration ≤ 2 mm (deepest skin point inside the object, dual-quaternion-skinned hand).

| figure | hand | object | penetration mm | chains touching (T I M R L) | contacts | ms |
|---|---|---|---|---|---|---|
| female age=30 height=1.60m seed=51 | L | cylinder r20 mm (handle) | 0.00 | xxxx. | 4 | 2 |
| female age=30 height=1.60m seed=51 | L | cylinder r35 mm (bottle) | 0.00 | xxxxx | 5 | 2 |
| female age=30 height=1.60m seed=51 | L | box 60x30x100 mm | 1.62 | xxxxx | 7 | 2 |
| female age=30 height=1.60m seed=51 | L | sphere r40 mm | 0.00 | x.xx. | 3 | 2 |
| female age=30 height=1.60m seed=51 | R | cylinder r20 mm (handle) | 0.00 | xxxx. | 4 | 2 |
| female age=30 height=1.60m seed=51 | R | cylinder r35 mm (bottle) | 0.00 | xxxxx | 5 | 2 |
| female age=30 height=1.60m seed=51 | R | box 60x30x100 mm | 1.62 | xxxxx | 7 | 3 |
| female age=30 height=1.60m seed=51 | R | sphere r40 mm | 0.00 | x.xx. | 3 | 2 |
| male age=40 height=1.85m seed=52 | L | cylinder r20 mm (handle) | 0.00 | xxx.. | 3 | 2 |
| male age=40 height=1.85m seed=52 | L | cylinder r35 mm (bottle) | 0.00 | xxxxx | 5 | 2 |
| male age=40 height=1.85m seed=52 | L | box 60x30x100 mm | 0.91 | xxxxx | 8 | 3 |
| male age=40 height=1.85m seed=52 | L | sphere r40 mm | 0.00 | x.xx. | 3 | 1 |
| male age=40 height=1.85m seed=52 | R | cylinder r20 mm (handle) | 0.00 | xxx.. | 3 | 2 |
| male age=40 height=1.85m seed=52 | R | cylinder r35 mm (bottle) | 0.00 | xxxxx | 5 | 2 |
| male age=40 height=1.85m seed=52 | R | box 60x30x100 mm | 0.91 | xxxxx | 8 | 2 |
| male age=40 height=1.85m seed=52 | R | sphere r40 mm | 0.00 | x.xx. | 3 | 1 |
| male age=55 mass=105kg seed=53 | L | cylinder r20 mm (handle) | 0.00 | xxx.. | 4 | 2 |
| male age=55 mass=105kg seed=53 | L | cylinder r35 mm (bottle) | 0.00 | xxxxx | 5 | 2 |
| male age=55 mass=105kg seed=53 | L | box 60x30x100 mm | 1.66 | xxxxx | 7 | 2 |
| male age=55 mass=105kg seed=53 | L | sphere r40 mm | 0.00 | x.xx. | 3 | 1 |
| male age=55 mass=105kg seed=53 | R | cylinder r20 mm (handle) | 0.00 | xxx.. | 4 | 2 |
| male age=55 mass=105kg seed=53 | R | cylinder r35 mm (bottle) | 0.00 | xxxxx | 5 | 2 |
| male age=55 mass=105kg seed=53 | R | box 60x30x100 mm | 1.66 | xxxxx | 7 | 2 |
| male age=55 mass=105kg seed=53 | R | sphere r40 mm | 0.00 | x.xx. | 3 | 1 |
worst penetration 1.66 mm (gate 2 mm)
