| class | world (things) | ours ok | ours tokens | ours calls (confirms) | Blender ok | Blender tokens | × ours | JSON-grep tokens | JSON calls |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| add | apartments_3000_73 (2955) | 8/8 | 129 | 1.00 (0) | 8/8 | 517 | 4.0 | 1653 | 2 |
| add | factory_1000_72 (1042) | 8/8 | 129 | 1.00 (0) | 8/8 | 511 | 4.0 | 2490 | 2 |
| bulk | apartments_3000_73 (2955) | 8/8 | 44 | 1.00 (0) | 8/8 | 95 | 2.2 | 535 | 2 |
| bulk | factory_1000_72 (1042) | 8/8 | 87 | 1.50 (4) | 8/8 | 92 | 1.1 | 2611 | 2 |
| bulk | warehouse_400_71 (427) | 8/8 | 141 | 1.88 (7) | 8/8 | 95 | 0.7 | 2761 | 2 |
| conditional | apartments_3000_73 (2955) | 8/8 | 51 | 1.00 (0) | 8/8 | 105 | 2.1 | 717 | 2 |
| conditional | factory_1000_72 (1042) | 3/8 | 50 | 1.38 (3) | 3/8 | 101 | 2.0 | 5343 | 2 |
| conditional | warehouse_400_71 (427) | 8/8 | 102 | 1.00 (0) | 8/8 | 105 | 1.0 | 1793 | 2 |
| move | apartments_3000_73 (2955) | 8/8 | 174 | 1.00 (0) | 8/8 | 235 | 1.4 | 1653 | 2 |
| move | factory_1000_72 (1042) | 8/8 | 104 | 1.00 (0) | 8/8 | 233 | 2.2 | 2504 | 2 |
| move | warehouse_400_71 (427) | 8/8 | 168 | 1.00 (0) | 8/8 | 237 | 1.4 | 1117 | 2 |
| remove | apartments_3000_73 (2955) | 8/8 | 123 | 2.00 (8) | 8/8 | 227 | 1.8 | 1964 | 2 |
| remove | factory_1000_72 (1042) | 8/8 | 145 | 2.00 (8) | 8/8 | 223 | 1.5 | 2375 | 2 |
| remove | warehouse_400_71 (427) | 8/8 | 158 | 2.00 (8) | 8/8 | 227 | 1.4 | 953 | 2 |
| replace | apartments_3000_73 (2955) | 6/8 | 160 | 1.00 (0) | 8/8 | 50 | 0.3 | 233 | 2 |
| replace | factory_1000_72 (1042) | 5/8 | 139 | 1.00 (0) | 8/8 | 48 | 0.3 | 234 | 2 |
| replace | warehouse_400_71 (427) | 7/8 | 173 | 1.00 (0) | 8/8 | 52 | 0.3 | 243 | 2 |
| resize | apartments_3000_73 (2955) | 8/8 | 48 | 1.00 (0) | 8/8 | 54 | 1.1 | 265 | 2 |
| resize | factory_1000_72 (1042) | 8/8 | 42 | 1.00 (0) | 8/8 | 50 | 1.2 | 257 | 2 |
| resize | warehouse_400_71 (427) | 8/8 | 85 | 1.00 (0) | 8/8 | 56 | 0.7 | 265 | 2 |
| retarget | apartments_3000_73 (2955) | 8/8 | 205 | 1.00 (0) | 8/8 | 412 | 2.0 | 1693 | 3 |
| retarget | factory_1000_72 (1042) | 5/8 | 166 | 1.00 (0) | 8/8 | 408 | 2.5 | 2542 | 3 |
| retarget | warehouse_400_71 (427) | 8/8 | 72 | 1.00 (0) | 8/8 | 416 | 5.8 | 1000 | 3 |

all 184 tasks: ours truth 170, Blender 179, JSON 179
median tokens: ours 119, Blender 105, JSON-grep 1107
calls: ours mean 1.21 (tasks with >1 call: 38; confirms 38), Blender 1, JSON mean 2.13
tasks where ours costs more tokens than Blender (both correct): 31/170; median per-task Blender/ours 1.44
one-time session cost: card 898 o200k tokens (ours); Blender/JSON need only a naming/schema line (~40-60)

failures:
- ours war027 replace: part lib/box != lib/deck | ["set zone_1/rack_2/bay_4/level_4/box_2 part=deck => ERR UNKNOWN_NAME L1 set: no part 'deck' (a library part or an archetype with a size) (near: desk)"]
- ours fac064 retarget: footprint not on the support's top | ['put hall_2/line_1/machine_3/workpiece_2 on hall_3/line_1/machine_3/bench => ERR NO_ROOM L1 put: no free spot for hall_2/line_1/machine_3/workpiece_2 on hall_3/line_1/machine_3/']
- ours fac067 retarget: footprint not on the support's top | ['put hall_1/line_1/machine_4/workpiece_1 on hall_4/line_1/machine_2/bench => ERR NO_ROOM L1 put: no free spot for hall_1/line_1/machine_4/workpiece_1 on hall_4/line_1/machine_2/']
- ours fac068 retarget: footprint not on the support's top | ['put hall_2/line_1/machine_2/workpiece_1 on hall_3/line_1/machine_1/bench => ERR NO_ROOM L1 put: no free spot for hall_2/line_1/machine_2/workpiece_1 on hall_3/line_1/machine_1/']
- ours fac083 replace: part lib/workpiece != lib/housing | ["set hall_1/line_2/machine_4/workpiece_1 part=housing => ERR UNKNOWN_NAME L1 set: no part 'housing' (a library part or an archetype with a size)"]
- ours fac084 replace: part lib/bench != lib/panel | ["set hall_1/line_1/machine_6/bench part=panel => ERR UNKNOWN_NAME L1 set: no part 'panel' (a library part or an archetype with a size)"]
- ours fac087 replace: part lib/workpiece != lib/panel | ["set hall_1/line_1/machine_4/workpiece_1 part=panel => ERR UNKNOWN_NAME L1 set: no part 'panel' (a library part or an archetype with a size)"]
- ours fac096 conditional: nothing addressed | ["set bolts in hall_2/line_1 where elevation>1.5m material=steel => ERR EMPTY L1 set: nothing matches 'bolts in hall_2/line_1 where elevation>1.5m'"]
- blender fac096 conditional: nothing addressed
- ours fac098 conditional: nothing addressed | ["set panels in hall_1/line_2 where elevation>1.5m material=steel => ERR EMPTY L1 set: nothing matches 'panels in hall_1/line_2 where elevation>1.5m'"]
- blender fac098 conditional: nothing addressed
- ours fac099 conditional: nothing addressed | ["set bolts in hall_3/line_1 where elevation>0.8m material=pine => ERR EMPTY L1 set: nothing matches 'bolts in hall_3/line_1 where elevation>0.8m'"]
- blender fac099 conditional: nothing addressed
- ours fac100 conditional: nothing addressed | ["set bolts in hall_2/line_1 where elevation>1.0m material=pine => ERR EMPTY L1 set: nothing matches 'bolts in hall_2/line_1 where elevation>1m'"]
- blender fac100 conditional: nothing addressed
- ours fac102 conditional: nothing addressed | ["set bolts in hall_2/line_2 where elevation>1.5m material=glass => ERR EMPTY L1 set: nothing matches 'bolts in hall_2/line_2 where elevation>1.5m'"]
- blender fac102 conditional: nothing addressed
- ours apa149 replace: part lib/counter_2000x600x900 != lib/counter | ['set building_1/floor_6/apt_2/kitchen/jar_1 part=counter => r1 jar_1 part lib/jar->lib/counter_2000x600x900 · 35 nodes 0.87ms']
- ours apa151 replace: part lib/counter_2000x600x900 != lib/counter | ['set building_1/floor_3/apt_2/kitchen/jar_2 part=counter => r1 jar_2 part lib/jar->lib/counter_2000x600x900 · 27 nodes 0.67ms']
