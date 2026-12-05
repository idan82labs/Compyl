| scene | renderer | load ms | build ms | peak RSS MB | TTFP ms | ms/spp | noise@16 | time to Cycles' noise ms | anim frame ms (mean) | accel share |
|---|---|---|---|---|---|---|---|---|---|---|
| machine | ours flat | 6.4 | 896.9 | 406 | 1079.6 | 133.8 | 0.3086 | 3294 | 328.9 | 0.3813 |
| machine | ours two | 7.2 | 2.5 | 40 | 148.2 | 101.3 | 0.3086 | 1817 | 135.8 | 0.0050 |
| machine | ours lod | 5.9 | 16.3 | 60 | 145.8 | 91.3 | 0.3106 | 1672 | 127.5 | 0.0058 |
| machine | Cycles CPU | 119.1 | 67.6 (sync+BVH) | 383 | 667.2 | 62.7 | 0.2917 | 1072 | 199.7 | — |
| warehouse | ours flat | skipped: flat BVH of 1041734162 triangles needs ≈240 GB (230 B/triangle measured peak), 15.8 GB available | | | | | | | | |
| warehouse | ours two | 15.6 | 56.8 | 85 | 170.5 | 67.8 | 0.0675 | 308 | 117.1 | 0.2965 |
| warehouse | ours lod | 14.9 | 269.6 | 147 | 424.5 | 61.4 | 0.0675 | 497 | 121.8 | 0.3239 |
| warehouse | Cycles CPU | 374.0 | 418.7 (sync+BVH) | 579 | 1232.2 | 71.4 | 0.1402 | 1561 | 698.3 | — |
| street | ours flat | 413.5 | 10282.4 | 3526 | 11101.7 | 343.2 | 0.2127 | 15416 | 1414.8 | 0.7222 |
| street | ours two | 366.4 | 1780.3 | 1355 | 2460.2 | 258.9 | 0.2128 | 5656 | 310.7 | 0.0008 |
| street | ours lod | 371.1 | 25455.1 | 3290 | 27896.5 | 269.8 | 0.2128 | 29495 | 312.6 | 0.0011 |
| street | Cycles CPU | 6396.9 | 1344.8 (sync+BVH) | 2766 | 8297.3 | 181.9 | 0.2200 | 4255 | 1429.9 | — |
