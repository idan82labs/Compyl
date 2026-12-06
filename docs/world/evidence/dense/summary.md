| scene | renderer | load ms | build ms | peak RSS MB | TTFP ms | ms/spp | noise@16 | time to Cycles' noise ms | anim frame ms (mean) | accel share |
|---|---|---|---|---|---|---|---|---|---|---|
| machine | ours flat | 8.5 | 1246.3 | 408 | 1484.8 | 135.0 | 0.3085 | 3663 | 369.5 | 0.4092 |
| machine | ours two | 7.4 | 2.6 | 41 | 109.2 | 72.2 | 0.3084 | 1295 | 94.8 | 0.0099 |
| machine | ours lod | 7.7 | 180.5 | 81 | 280.4 | 68.8 | 0.3108 | 1430 | 88.5 | 0.0119 |
| machine | Cycles CPU | 155.9 | 81.3 (sync+BVH) | 379 | 313.9 | 75.9 | 0.2917 | 1296 | 121.8 | — |
| warehouse | ours flat | skipped: flat BVH of 1041734162 triangles needs ≈240 GB (230 B/triangle measured peak), 15.7 GB available | | | | | | | | |
| warehouse | ours two | 19.9 | 82.7 | 120 | 174.3 | 45.3 | 0.0700 | 292 | 107.4 | 0.4560 |
| warehouse | ours lod | 19.5 | 999.0 | 204 | 1144.7 | 42.5 | 0.0692 | 1190 | 110.4 | 0.4773 |
| warehouse | Cycles CPU | 520.1 | 601.1 (sync+BVH) | 568 | 1210.4 | 88.3 | 0.1304 | 2015 | 651.6 | — |
| street | ours flat | 428.3 | 12957.1 | 3526 | 13867.7 | 374.5 | 0.2144 | 18648 | 2035.3 | 0.7645 |
| street | ours two | 629.3 | 2719.0 | 2706 | 3618.2 | 216.9 | 0.2144 | 6016 | 264.1 | 0.0013 |
| street | ours lod | 451.8 | 53643.7 | 6999 | 57028.7 | 221.4 | 0.2144 | 57008 | 264.7 | 0.0019 |
| street | Cycles CPU | 8621.9 | 1900.1 (sync+BVH) | 2876 | 10775.5 | 252.3 | 0.2200 | 5937 | 1303.6 | — |

Equal error against converged references (16 spp, Cycles' error as the target):

| scene | ours mode | converged mean ratio ours/Cycles | systematic RMS (rel.) | spp to Cycles' error (own ref) | ratio (own ref) | spp to Cycles' error (Cycles ref) | ratio (Cycles ref) |
|---|---|---|---|---|---|---|---|
| machine | flat | 1.0002 | 0.0000 | 16.6 | 0.37× | 17.1 | 0.36× |
| machine | two | 1.0001 | 0.0000 | 16.6 | 1.08× | 17.1 | 1.05× |
| machine | lod | 1.0001 | 0.0575 | 16.6 | 0.98× | 18.0 | 0.91× |
| machine | lod (converged) | noise-free LOD MSE 1.90e-04, loss at the reference spp 3.55 dB | | | | | |
| warehouse | two | 0.9867 | 0.0943 | 4.5 | 6.98× | 10.3 | 3.68× |
| warehouse | lod | 0.9868 | 0.0940 | 4.4 | 1.70× | 10.0 | 1.42× |
| street | flat | 1.0037 | 0.0291 | 15.4 | 0.32× | 15.6 | 0.32× |
| street | two | 1.0038 | 0.0282 | 15.4 | 0.98× | 15.6 | 0.97× |
| street | lod | 1.0036 | 0.0282 | 15.4 | 0.10× | 15.6 | 0.10× |
| street | lod (converged) | noise-free LOD MSE 0.00e+00, loss at the reference spp -0.12 dB | | | | | |
