| class | column | tasks | ours ok | blender ok | json ok | ours | blender | json_patch | json_whole | blender/ours |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| add | generated | 25 | 25 | 25 | 25 | 110 | 534 | 92198 | 184294 | 4.9 |
| add | foreign | 24 | 24 | 24 | 24 | 122 | 491 | 89348 | 178601 | 4.0 |
| bulk | generated | 25 | 25 | 25 | 25 | 109 | 219 | 92370 | 184222 | 2.0 |
| bulk | foreign | 24 | 24 | 24 | 24 | 50 | 225 | 89366 | 178526 | 4.5 |
| conditional | generated | 25 | 25 | 25 | 25 | 247 | 227 | 93404 | 184142 | 0.9 |
| conditional | foreign | 24 | 24 | 24 | 24 | 55 | 238 | 89350 | 178526 | 4.3 |
| move | generated | 25 | 25 | 25 | 25 | 78 | 277 | 92141 | 184222 | 3.6 |
| move | foreign | 24 | 24 | 24 | 24 | 100 | 279 | 89330 | 178537 | 2.7 |
| remove | generated | 25 | 25 | 25 | 25 | 105 | 258 | 92180 | 183704 | 2.5 |
| remove | foreign | 24 | 24 | 24 | 24 | 142 | 257 | 89292 | 177521 | 2.0 |
| replace | generated | 25 | 25 | 25 | 25 | 94 | 221 | 92133 | 184222 | 2.4 |
| replace | foreign | 18 | 18 | 18 | 18 | 166 | 277 | 89927 | 179719 | 1.6 |
| resize | generated | 25 | 25 | 25 | 25 | 54 | 158 | 92172 | 184254 | 2.9 |
| resize | foreign | 24 | 24 | 24 | 24 | 76 | 155 | 89298 | 178534 | 2.3 |
| retarget | generated | 25 | 25 | 25 | 25 | 186 | 422 | 92150 | 184230 | 2.3 |
| retarget | foreign | 24 | 24 | 24 | 24 | 139 | 423 | 89302 | 178537 | 3.0 |
| **all** | generated | 200 | 200 | 200 | 200 | 103 | 256 | 92150 | 184222 | 2.5 |
| **all** | foreign | 186 | 186 | 186 | 186 | 99 | 259 | 89303 | 178526 | 3.3 |

generated: tasks where ours costs more tokens than the Blender script: 19/200

foreign: tasks where ours costs more tokens than the Blender script: 5/186
