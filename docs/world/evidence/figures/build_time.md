# Build time: 100 sampled survey figures (female/male vary=1 seed=7001..7100)

Command: `figure-verify-dump time <statements>` (the verifier's dump crate), one process,
figures built one after another, 2026-12-06, 4-core machine with a background load average
of about 2.4 (timings move by about 10 percent between runs).

| configuration | median ms | p95 ms | max ms |
|---|---|---|---|
| Jacobian columns on the machine's cores (shipping) | 153 | 197 | 209 |
| one thread, before the digit-triangle cache and the parallel Jacobian | 189 | 277 | 393 |

Gate: p95 < 200 ms — met with the parallel Jacobian (by 3 ms), missed on one thread.

Per figure, shipping configuration (build_ms, wall ms, statement):

```
146.8 967.2 male vary=1 seed=7001
177.6 177.6 female vary=1 seed=7002
154.3 154.3 male vary=1 seed=7003
127.6 127.6 female vary=1 seed=7004
153.0 153.0 male vary=1 seed=7005
118.3 118.3 female vary=1 seed=7006
139.0 139.0 male vary=1 seed=7007
134.5 134.5 female vary=1 seed=7008
151.8 151.8 male vary=1 seed=7009
183.7 183.7 female vary=1 seed=7010
199.6 199.6 male vary=1 seed=7011
148.5 148.5 female vary=1 seed=7012
129.2 129.2 male vary=1 seed=7013
157.9 157.9 female vary=1 seed=7014
120.3 120.3 male vary=1 seed=7015
146.3 146.3 female vary=1 seed=7016
175.0 175.0 male vary=1 seed=7017
160.0 160.0 female vary=1 seed=7018
208.8 208.8 male vary=1 seed=7019
101.7 101.7 female vary=1 seed=7020
110.2 110.2 male vary=1 seed=7021
128.2 128.2 female vary=1 seed=7022
199.9 200.0 male vary=1 seed=7023
144.3 144.4 female vary=1 seed=7024
192.9 192.9 male vary=1 seed=7025
157.6 157.6 female vary=1 seed=7026
125.5 125.5 male vary=1 seed=7027
129.6 129.6 female vary=1 seed=7028
182.3 182.4 male vary=1 seed=7029
204.8 204.8 female vary=1 seed=7030
140.9 140.9 male vary=1 seed=7031
153.7 153.7 female vary=1 seed=7032
156.5 156.6 male vary=1 seed=7033
119.6 119.6 female vary=1 seed=7034
149.3 149.3 male vary=1 seed=7035
163.3 163.3 female vary=1 seed=7036
120.2 120.2 male vary=1 seed=7037
191.3 191.4 female vary=1 seed=7038
132.8 132.8 male vary=1 seed=7039
140.0 140.0 female vary=1 seed=7040
159.6 159.6 male vary=1 seed=7041
141.4 141.4 female vary=1 seed=7042
174.2 174.2 male vary=1 seed=7043
135.8 135.8 female vary=1 seed=7044
141.5 141.5 male vary=1 seed=7045
155.6 155.6 female vary=1 seed=7046
168.4 168.4 male vary=1 seed=7047
135.2 135.2 female vary=1 seed=7048
123.8 123.8 male vary=1 seed=7049
149.9 149.9 female vary=1 seed=7050
145.4 145.4 male vary=1 seed=7051
152.0 152.0 female vary=1 seed=7052
119.0 119.0 male vary=1 seed=7053
176.6 176.6 female vary=1 seed=7054
185.7 185.7 male vary=1 seed=7055
108.0 108.0 female vary=1 seed=7056
177.2 177.2 male vary=1 seed=7057
155.4 155.4 female vary=1 seed=7058
160.7 160.7 male vary=1 seed=7059
113.5 113.5 female vary=1 seed=7060
153.6 153.6 male vary=1 seed=7061
138.8 138.8 female vary=1 seed=7062
178.0 178.0 male vary=1 seed=7063
138.4 138.4 female vary=1 seed=7064
150.9 150.9 male vary=1 seed=7065
190.7 190.7 female vary=1 seed=7066
179.9 179.9 male vary=1 seed=7067
126.6 126.7 female vary=1 seed=7068
167.1 167.1 male vary=1 seed=7069
143.7 143.7 female vary=1 seed=7070
197.3 197.3 male vary=1 seed=7071
131.9 131.9 female vary=1 seed=7072
174.8 174.9 male vary=1 seed=7073
134.2 134.3 female vary=1 seed=7074
196.5 196.5 male vary=1 seed=7075
98.4 98.4 female vary=1 seed=7076
154.2 154.2 male vary=1 seed=7077
155.8 155.8 female vary=1 seed=7078
166.6 166.6 male vary=1 seed=7079
109.1 109.1 female vary=1 seed=7080
162.4 162.4 male vary=1 seed=7081
103.6 103.7 female vary=1 seed=7082
155.9 155.9 male vary=1 seed=7083
136.5 136.5 female vary=1 seed=7084
172.2 172.2 male vary=1 seed=7085
128.6 128.7 female vary=1 seed=7086
185.5 185.5 male vary=1 seed=7087
178.4 178.4 female vary=1 seed=7088
189.4 189.4 male vary=1 seed=7089
127.9 127.9 female vary=1 seed=7090
152.9 152.9 male vary=1 seed=7091
161.1 161.1 female vary=1 seed=7092
161.1 161.1 male vary=1 seed=7093
158.2 158.2 female vary=1 seed=7094
150.6 150.6 male vary=1 seed=7095
159.3 159.3 female vary=1 seed=7096
190.8 190.8 male vary=1 seed=7097
152.2 152.2 female vary=1 seed=7098
191.0 191.0 male vary=1 seed=7099
179.0 179.0 female vary=1 seed=7100
```
