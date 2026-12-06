| scene | renderer | load ms | build ms | peak RSS MB | TTFP ms | ms/spp | noise@16 | time to Cycles' noise ms | anim frame ms (mean) | accel share |
|---|---|---|---|---|---|---|---|---|---|---|
| machine | ours flat | 9.5 | 1298.2 | 423 | 1511.2 | 148.8 | 0.3085 | 3962 | 382.3 | 0.4115 |
| machine | ours two | 22.1 | 4.0 | 40 | 211.7 | 126.2 | 0.3084 | 2262 | 172.2 | 0.0054 |
| machine | ours lod | 9.5 | 180.2 | 75 | 361.0 | 123.0 | 0.3108 | 2415 | 163.2 | 0.0063 |
| machine | Cycles CPU | 165.5 | 1107.7 (sync+BVH) | 378 | 1356.3 | 82.4 | 0.2917 | 2426 | 124.8 | — |
| warehouse | ours flat | skipped: flat BVH of 1041734162 triangles needs ≈240 GB (230 B/triangle measured peak), 15.8 GB available | | | | | | | | |
| warehouse | ours two | 22.8 | 72.0 | 84 | 214.2 | 86.7 | 0.0715 | 433 | 155.8 | 0.2879 |
| warehouse | ours lod | 23.5 | 1051.7 | 182 | 1259.6 | 82.5 | 0.0715 | 1395 | 162.3 | 0.3137 |
| warehouse | Cycles CPU | 495.4 | 649.9 (sync+BVH) | 570 | 1240.6 | 94.7 | 0.1402 | 2164 | 698.6 | — |
| street | ours flat | 428.6 | 12538.6 | 3528 | 13473.1 | 406.3 | 0.2144 | 18714 | 2001.3 | 0.7831 |
| street | ours two | 565.0 | 2379.8 | 1347 | 3347.6 | 357.2 | 0.2144 | 7808 | 398.0 | 0.0008 |
| street | ours lod | 456.4 | 44919.4 | 3276 | 48007.9 | 333.8 | 0.2144 | 49993 | 393.6 | 0.0011 |
| street | Cycles CPU | 8446.2 | 1900.3 (sync+BVH) | 2870 | 10582.0 | 233.6 | 0.2200 | 5638 | 1353.1 | — |

Equal error against converged references (16 spp, Cycles' error as the target):

| scene | ours mode | converged mean ratio ours/Cycles | systematic RMS (rel.) | spp to Cycles' error (own ref) | ratio (own ref) | spp to Cycles' error (Cycles ref) | ratio (Cycles ref) |
|---|---|---|---|---|---|---|---|
| machine | flat | 1.0002 | 0.0000 | 16.6 | 0.64× | 17.1 | 0.63× |
| machine | two | 1.0001 | 0.0000 | 16.6 | 1.15× | 17.1 | 1.12× |
| machine | lod | 1.0001 | 0.0575 | 16.6 | 1.09× | 18.0 | 1.01× |
| machine | lod (converged) | noise-free LOD MSE 1.90e-04, loss at the reference spp 3.55 dB | | | | | |
| warehouse | two | 1.0080 | 0.1216 | 4.1 | 5.11× | 18.9 | 1.26× |
| warehouse | lod | 1.0081 | 0.1215 | 4.0 | 1.57× | 18.8 | 0.83× |
| street | flat | 1.0037 | 0.0291 | 15.4 | 0.30× | 15.6 | 0.30× |
| street | two | 1.0038 | 0.0282 | 15.4 | 0.72× | 15.6 | 0.71× |
| street | lod | 1.0036 | 0.0282 | 15.4 | 0.11× | 15.6 | 0.11× |
| street | lod (converged) | noise-free LOD MSE 0.00e+00, loss at the reference spp -0.12 dB | | | | | |
