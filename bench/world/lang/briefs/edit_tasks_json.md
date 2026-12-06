# Edit tasks for real agents — interface: json

You edit the world as a JSON scene file (schema forma.graph-export/1: nodes with path, part, position (base centre, m), rotation_xyzw, scale, material; library parts carry box_min/box_max). Edit the file in place. Use as few calls and tokens as you can.

Each task starts from a fresh copy of its world. The world file is named after `world`.

## t000 (move, world apartments_150_21, 148 things)
Move building_1/floor_1/apt_1/living/table by (-0.15, 0.19, 0) m, together with everything resting on it.

## t001 (retarget, world apartments_150_21, 148 things)
Put building_1/floor_1/apt_3/living/book_1 on building_1/floor_1/apt_3/bedroom/bed (resting on its top, touching nothing else).

## t002 (resize, world apartments_150_21, 148 things)
Make building_1/floor_1/apt_2/living/chair_1 73 cm tall (keep its base and its centre in plan).

## t003 (replace, world apartments_150_21, 148 things)
Replace building_1/floor_1/apt_1/kitchen/stool_1 by a chair (library part lib/chair) at the same place, under the same name.

## t004 (bulk, world apartments_150_21, 148 things)
Make every chair under building_1/floor_1 walnut.

## t005 (conditional, world apartments_150_21, 148 things)
Under building_1, every book whose bottom is higher than 1 m above the ground becomes glass; leave the others.

## t006 (add, world apartments_150_21, 148 things)
Add a new lamp (library part lib/lamp) named building_1/floor_1/apt_1/bedroom/lamp_new_6, resting on building_1/floor_1/apt_1/bedroom/bed and touching nothing else.

## t007 (remove, world apartments_150_21, 148 things)
Remove building_1/floor_1/apt_2/kitchen/counter and everything resting on it (directly or on top of those).

## t008 (move, world apartments_150_21, 148 things)
Move building_1/floor_1/apt_3/living/sofa by (0.08000000000000002, -0.010000000000000009, 0) m, together with everything resting on it.

## t009 (retarget, world apartments_150_21, 148 things)
Put building_1/floor_1/apt_3/bedroom/lamp_r on building_1/floor_1/apt_3/bedroom/bed (resting on its top, touching nothing else).

## t010 (resize, world apartments_150_21, 148 things)
Make building_1/floor_1/apt_2/living/table 77 cm tall (keep its base and its centre in plan).

## t011 (replace, world apartments_150_21, 148 things)
Replace building_1/floor_1/apt_3/living/chair_4 by a stool (library part lib/stool) at the same place, under the same name.

## t012 (bulk, world apartments_150_21, 148 things)
Make every chair under building_1/floor_1 steel.

## t013 (conditional, world apartments_150_21, 148 things)
Under building_1, every jar whose bottom is higher than 0.5 m above the ground becomes plastic; leave the others.

## t014 (add, world apartments_150_21, 148 things)
Add a new lamp (library part lib/lamp) named building_1/floor_1/apt_1/living/lamp_new_14, resting on building_1/floor_1/apt_1/living/table and touching nothing else.

## t015 (remove, world apartments_150_21, 148 things)
Remove building_1/floor_1/apt_2/living/wall_shelf and everything resting on it (directly or on top of those).

## t016 (move, world apartments_150_21, 148 things)
Move building_1/floor_1/apt_3/living/bookcase by (-0.22999999999999998, -0.07, 0) m, together with everything resting on it.

## t017 (retarget, world apartments_150_21, 148 things)
Put building_1/floor_1/apt_3/living/book_3 on building_1/floor_1/apt_3/bedroom/bed (resting on its top, touching nothing else).

## t018 (resize, world apartments_150_21, 148 things)
Make building_1/floor_1/apt_2/kitchen/stool_2 76 cm tall (keep its base and its centre in plan).

## t019 (replace, world apartments_150_21, 148 things)
Replace building_1/floor_1/apt_1/kitchen/stool_2 by a chair (library part lib/chair) at the same place, under the same name.

## t020 (bulk, world apartments_150_21, 148 things)
Make every chair under building_1/floor_1 walnut.

## t021 (conditional, world apartments_150_21, 148 things)
Under building_1, every book whose bottom is higher than 1.4 m above the ground becomes ceramic; leave the others.

## t022 (add, world apartments_150_21, 148 things)
Add a new lamp (library part lib/lamp) named building_1/floor_1/apt_1/living/lamp_new_22, resting on building_1/floor_1/apt_1/living/table and touching nothing else.

## t023 (remove, world apartments_150_21, 148 things)
Remove building_1/floor_1/apt_2/living/wall_shelf and everything resting on it (directly or on top of those).

## t024 (move, world apartments_150_21, 148 things)
Move building_1/floor_1/apt_3/living/bookcase by (0.06, -0.15000000000000002, 0) m, together with everything resting on it.

## t025 (retarget, world apartments_150_21, 148 things)
Put building_1/floor_1/apt_1/kitchen/jar_3 on building_1/floor_1/apt_1/living/table (resting on its top, touching nothing else).

## t026 (resize, world apartments_150_21, 148 things)
Make building_1/floor_1/apt_3/kitchen/stool_2 50 cm tall (keep its base and its centre in plan).

## t027 (replace, world apartments_150_21, 148 things)
Replace building_1/floor_1/apt_3/living/chair_2 by a stool (library part lib/stool) at the same place, under the same name.

## t028 (bulk, world apartments_150_21, 148 things)
Make every chair under building_1/floor_1 steel.

## t029 (conditional, world apartments_150_21, 148 things)
Under building_1, every book whose bottom is higher than 1.4 m above the ground becomes paper; leave the others.

## t030 (add, world apartments_150_21, 148 things)
Add a new lamp (library part lib/lamp) named building_1/floor_1/apt_3/bedroom/lamp_new_30, resting on building_1/floor_1/apt_3/bedroom/bed and touching nothing else.

## t031 (remove, world apartments_150_21, 148 things)
Remove building_1/floor_1/apt_2/kitchen/counter and everything resting on it (directly or on top of those).

## t032 (move, world apartments_150_21, 148 things)
Move building_1/floor_1/apt_2/bedroom/bed by (-0.06, 0.009999999999999981, 0) m, together with everything resting on it.

## t033 (retarget, world apartments_150_21, 148 things)
Put building_1/floor_1/apt_2/bedroom/lamp_l on building_1/floor_1/apt_2/bedroom/bed (resting on its top, touching nothing else).

## t034 (resize, world apartments_150_21, 148 things)
Make building_1/floor_1/apt_3/kitchen/stool_2 80 cm tall (keep its base and its centre in plan).

## t035 (replace, world apartments_150_21, 148 things)
Replace building_1/floor_1/apt_1/living/chair_4 by a stool (library part lib/stool) at the same place, under the same name.

## t036 (bulk, world apartments_150_21, 148 things)
Make every chair under building_1/floor_1 walnut.

## t037 (conditional, world apartments_150_21, 148 things)
Under building_1, every jar whose bottom is higher than 0.5 m above the ground becomes paper; leave the others.

## t038 (add, world apartments_150_21, 148 things)
Add a new lamp (library part lib/lamp) named building_1/floor_1/apt_1/living/lamp_new_38, resting on building_1/floor_1/apt_1/living/table and touching nothing else.

## t039 (remove, world apartments_150_21, 148 things)
Remove building_1/floor_1/apt_2/living/side_table and everything resting on it (directly or on top of those).

## t040 (move, world apartments_150_21, 148 things)
Move building_1/floor_1/apt_1/bedroom/bed by (0.25, -0.15000000000000002, 0) m, together with everything resting on it.

## t041 (retarget, world apartments_150_21, 148 things)
Put building_1/floor_1/apt_2/bedroom/lamp_l on building_1/floor_1/apt_2/bedroom/bed (resting on its top, touching nothing else).

## t042 (resize, world apartments_150_21, 148 things)
Make building_1/floor_1/apt_2/kitchen/stool_3 71 cm tall (keep its base and its centre in plan).

## t043 (replace, world apartments_150_21, 148 things)
Replace building_1/floor_1/apt_2/living/chair_1 by a stool (library part lib/stool) at the same place, under the same name.

## t044 (bulk, world apartments_150_21, 148 things)
Make every chair under building_1/floor_1 walnut.

## t045 (conditional, world apartments_150_21, 148 things)
Under building_1, every book whose bottom is higher than 1 m above the ground becomes ceramic; leave the others.

## t046 (add, world apartments_150_21, 148 things)
Add a new lamp (library part lib/lamp) named building_1/floor_1/apt_2/living/lamp_new_46, resting on building_1/floor_1/apt_2/living/table and touching nothing else.

## t047 (remove, world apartments_150_21, 148 things)
Remove building_1/floor_1/apt_3/living/wall_shelf and everything resting on it (directly or on top of those).

## t048 (move, world apartments_150_21, 148 things)
Move building_1/floor_1/apt_3/living/side_table by (-0.10999999999999999, 0.18, 0) m, together with everything resting on it.

## t049 (retarget, world apartments_150_21, 148 things)
Put building_1/floor_1/apt_2/kitchen/jar_2 on building_1/floor_1/apt_2/living/table (resting on its top, touching nothing else).

## t050 (resize, world apartments_150_21, 148 things)
Make building_1/floor_1/apt_3/kitchen/stool_1 55 cm tall (keep its base and its centre in plan).

## t051 (replace, world apartments_150_21, 148 things)
Replace building_1/floor_1/apt_1/kitchen/stool_2 by a chair (library part lib/chair) at the same place, under the same name.

## t052 (bulk, world apartments_150_21, 148 things)
Make every chair under building_1/floor_1 pine.

## t053 (conditional, world apartments_150_21, 148 things)
Under building_1, every jar whose bottom is higher than 0.5 m above the ground becomes glass; leave the others.

## t054 (add, world apartments_150_21, 148 things)
Add a new lamp (library part lib/lamp) named building_1/floor_1/apt_1/bedroom/lamp_new_54, resting on building_1/floor_1/apt_1/bedroom/bed and touching nothing else.

## t055 (remove, world apartments_150_21, 148 things)
Remove building_1/floor_1/apt_1/living/side_table and everything resting on it (directly or on top of those).

## t056 (move, world apartments_150_21, 148 things)
Move building_1/floor_1/apt_3/living/bookcase by (0.25, 0.01999999999999999, 0) m, together with everything resting on it.

## t057 (retarget, world apartments_150_21, 148 things)
Put building_1/floor_1/apt_1/kitchen/jar_1 on building_1/floor_1/apt_1/bedroom/bed (resting on its top, touching nothing else).

## t058 (resize, world apartments_150_21, 148 things)
Make building_1/floor_1/apt_3/bedroom/wardrobe 209 cm tall (keep its base and its centre in plan).

## t059 (replace, world apartments_150_21, 148 things)
Replace building_1/floor_1/apt_2/living/chair_3 by a stool (library part lib/stool) at the same place, under the same name.

## t060 (bulk, world apartments_150_21, 148 things)
Make every chair under building_1/floor_1 walnut.

## t061 (conditional, world apartments_150_21, 148 things)
Under building_1, every book whose bottom is higher than 0.5 m above the ground becomes glass; leave the others.

## t062 (add, world apartments_150_21, 148 things)
Add a new lamp (library part lib/lamp) named building_1/floor_1/apt_2/bedroom/lamp_new_62, resting on building_1/floor_1/apt_2/bedroom/bed and touching nothing else.

## t063 (remove, world apartments_150_21, 148 things)
Remove building_1/floor_1/apt_2/living/side_table and everything resting on it (directly or on top of those).

## t064 (move, world apartments_150_21, 148 things)
Move building_1/floor_1/apt_1/living/table by (0.09000000000000002, 0.08000000000000002, 0) m, together with everything resting on it.

## t065 (retarget, world apartments_150_21, 148 things)
Put building_1/floor_1/apt_2/living/book_2 on building_1/floor_1/apt_2/living/table (resting on its top, touching nothing else).

## t066 (resize, world apartments_150_21, 148 things)
Make building_1/floor_1/apt_1/living/table 89 cm tall (keep its base and its centre in plan).

## t067 (replace, world apartments_150_21, 148 things)
Replace building_1/floor_1/apt_3/living/chair_4 by a stool (library part lib/stool) at the same place, under the same name.

## t068 (bulk, world apartments_150_21, 148 things)
Make every chair under building_1/floor_1 walnut.

## t069 (conditional, world apartments_150_21, 148 things)
Under building_1, every book whose bottom is higher than 1 m above the ground becomes glass; leave the others.

## t070 (add, world apartments_150_21, 148 things)
Add a new lamp (library part lib/lamp) named building_1/floor_1/apt_2/bedroom/lamp_new_70, resting on building_1/floor_1/apt_2/bedroom/bed and touching nothing else.

## t071 (remove, world apartments_150_21, 148 things)
Remove building_1/floor_1/apt_1/living/wall_shelf and everything resting on it (directly or on top of those).

## t072 (move, world apartments_150_21, 148 things)
Move building_1/floor_1/apt_2/living/table by (0.21000000000000002, 0.14, 0) m, together with everything resting on it.

## t073 (retarget, world apartments_150_21, 148 things)
Put building_1/floor_1/apt_2/living/book_4 on building_1/floor_1/apt_2/living/table (resting on its top, touching nothing else).

## t074 (resize, world apartments_150_21, 148 things)
Make building_1/floor_1/apt_3/living/chair_3 75 cm tall (keep its base and its centre in plan).

## t075 (replace, world apartments_150_21, 148 things)
Replace building_1/floor_1/apt_1/living/chair_1 by a stool (library part lib/stool) at the same place, under the same name.

## t076 (bulk, world apartments_150_21, 148 things)
Make every chair under building_1/floor_1 oak.

## t077 (conditional, world apartments_150_21, 148 things)
Under building_1, every book whose bottom is higher than 0.5 m above the ground becomes glass; leave the others.

## t078 (add, world apartments_150_21, 148 things)
Add a new lamp (library part lib/lamp) named building_1/floor_1/apt_2/living/lamp_new_78, resting on building_1/floor_1/apt_2/living/table and touching nothing else.

## t079 (remove, world apartments_150_21, 148 things)
Remove building_1/floor_1/apt_2/living/side_table and everything resting on it (directly or on top of those).

## t080 (move, world apartments_1000_22, 985 things)
Move building_1/floor_4/apt_3/living/table by (0.29, 0.009999999999999981, 0) m, together with everything resting on it.

## t081 (retarget, world apartments_1000_22, 985 things)
Put building_1/floor_2/apt_2/kitchen/jar_4 on building_1/floor_2/apt_2/bedroom/bed (resting on its top, touching nothing else).

## t082 (resize, world apartments_1000_22, 985 things)
Make building_1/floor_4/apt_3/bedroom/bed 61 cm tall (keep its base and its centre in plan).

## t083 (replace, world apartments_1000_22, 985 things)
Replace building_1/floor_5/apt_3/kitchen/stool_3 by a chair (library part lib/chair) at the same place, under the same name.

## t084 (bulk, world apartments_1000_22, 985 things)
Make every chair under building_1/floor_3 pine.

## t085 (conditional, world apartments_1000_22, 985 things)
Under building_1, every jar whose bottom is higher than 1 m above the ground becomes plastic; leave the others.

## t086 (add, world apartments_1000_22, 985 things)
Add a new lamp (library part lib/lamp) named building_1/floor_4/apt_3/bedroom/lamp_new_86, resting on building_1/floor_4/apt_3/bedroom/bed and touching nothing else.

## t087 (remove, world apartments_1000_22, 985 things)
Remove building_1/floor_2/apt_4/kitchen/counter and everything resting on it (directly or on top of those).

## t088 (move, world apartments_1000_22, 985 things)
Move building_1/floor_1/apt_3/living/side_table by (-0.09999999999999998, -0.18000000000000002, 0) m, together with everything resting on it.

## t089 (retarget, world apartments_1000_22, 985 things)
Put building_1/floor_1/apt_1/living/book_1 on building_1/floor_1/apt_1/living/table (resting on its top, touching nothing else).

## t090 (resize, world apartments_1000_22, 985 things)
Make building_1/floor_5/apt_2/kitchen/stool_1 81 cm tall (keep its base and its centre in plan).

## t091 (replace, world apartments_1000_22, 985 things)
Replace building_1/floor_2/apt_4/living/chair_2 by a stool (library part lib/stool) at the same place, under the same name.

## t092 (bulk, world apartments_1000_22, 985 things)
Make every chair under building_1/floor_2 walnut.

## t093 (conditional, world apartments_1000_22, 985 things)
Under building_1, every jar whose bottom is higher than 1.4 m above the ground becomes ceramic; leave the others.

## t094 (add, world apartments_1000_22, 985 things)
Add a new lamp (library part lib/lamp) named building_1/floor_4/apt_3/bedroom/lamp_new_94, resting on building_1/floor_4/apt_3/bedroom/bed and touching nothing else.

## t095 (remove, world apartments_1000_22, 985 things)
Remove building_1/floor_4/apt_3/living/wall_shelf and everything resting on it (directly or on top of those).

## t096 (move, world apartments_1000_22, 985 things)
Move building_1/floor_4/apt_2/living/table by (0.19, 0.01999999999999999, 0) m, together with everything resting on it.

## t097 (retarget, world apartments_1000_22, 985 things)
Put building_1/floor_5/apt_3/living/book_3 on building_1/floor_5/apt_3/living/table (resting on its top, touching nothing else).

## t098 (resize, world apartments_1000_22, 985 things)
Make building_1/floor_3/apt_1/kitchen/stool_2 75 cm tall (keep its base and its centre in plan).

## t099 (replace, world apartments_1000_22, 985 things)
Replace building_1/floor_3/apt_3/kitchen/stool_1 by a chair (library part lib/chair) at the same place, under the same name.

## t100 (bulk, world apartments_1000_22, 985 things)
Make every chair under building_1/floor_2 pine.

## t101 (conditional, world apartments_1000_22, 985 things)
Under building_1, every book whose bottom is higher than 1.4 m above the ground becomes glass; leave the others.

## t102 (add, world apartments_1000_22, 985 things)
Add a new lamp (library part lib/lamp) named building_1/floor_5/apt_3/bedroom/lamp_new_102, resting on building_1/floor_5/apt_3/bedroom/bed and touching nothing else.

## t103 (remove, world apartments_1000_22, 985 things)
Remove building_1/floor_1/apt_3/living/wall_shelf and everything resting on it (directly or on top of those).

## t104 (move, world apartments_1000_22, 985 things)
Move building_1/floor_3/apt_1/living/side_table by (0.27999999999999997, -0.11000000000000001, 0) m, together with everything resting on it.

## t105 (retarget, world apartments_1000_22, 985 things)
Put building_1/floor_4/apt_4/kitchen/jar_4 on building_1/floor_4/apt_4/living/table (resting on its top, touching nothing else).

## t106 (resize, world apartments_1000_22, 985 things)
Make building_1/floor_2/apt_4/kitchen/stool_1 62 cm tall (keep its base and its centre in plan).

## t107 (replace, world apartments_1000_22, 985 things)
Replace building_1/floor_5/apt_2/living/chair_4 by a stool (library part lib/stool) at the same place, under the same name.

## t108 (bulk, world apartments_1000_22, 985 things)
Make every chair under building_1/floor_2 steel.

## t109 (conditional, world apartments_1000_22, 985 things)
Under building_1, every jar whose bottom is higher than 1.4 m above the ground becomes paper; leave the others.

## t110 (add, world apartments_1000_22, 985 things)
Add a new lamp (library part lib/lamp) named building_1/floor_5/apt_4/living/lamp_new_110, resting on building_1/floor_5/apt_4/living/table and touching nothing else.

## t111 (remove, world apartments_1000_22, 985 things)
Remove building_1/floor_1/apt_4/living/wall_shelf and everything resting on it (directly or on top of those).

## t112 (move, world apartments_1000_22, 985 things)
Move building_1/floor_4/apt_3/living/sofa by (0.10000000000000003, 0.04999999999999999, 0) m, together with everything resting on it.

## t113 (retarget, world apartments_1000_22, 985 things)
Put building_1/floor_3/apt_3/living/book_1 on building_1/floor_3/apt_3/living/table (resting on its top, touching nothing else).

## t114 (resize, world apartments_1000_22, 985 things)
Make building_1/floor_3/apt_4/living/chair_1 95 cm tall (keep its base and its centre in plan).

## t115 (replace, world apartments_1000_22, 985 things)
Replace building_1/floor_2/apt_4/living/chair_3 by a stool (library part lib/stool) at the same place, under the same name.

## t116 (bulk, world apartments_1000_22, 985 things)
Make every chair under building_1/floor_4 oak.

## t117 (conditional, world apartments_1000_22, 985 things)
Under building_1, every jar whose bottom is higher than 0.5 m above the ground becomes glass; leave the others.

## t118 (add, world apartments_1000_22, 985 things)
Add a new lamp (library part lib/lamp) named building_1/floor_5/apt_4/living/lamp_new_118, resting on building_1/floor_5/apt_4/living/table and touching nothing else.

## t119 (remove, world apartments_1000_22, 985 things)
Remove building_1/floor_1/apt_2/kitchen/counter and everything resting on it (directly or on top of those).

## t120 (move, world apartments_1000_22, 985 things)
Move building_1/floor_3/apt_3/living/side_table by (0.10000000000000003, -0.07, 0) m, together with everything resting on it.

## t121 (retarget, world apartments_1000_22, 985 things)
Put building_1/floor_3/apt_3/living/book_2 on building_1/floor_3/apt_3/living/table (resting on its top, touching nothing else).

## t122 (resize, world apartments_1000_22, 985 things)
Make building_1/floor_2/apt_4/living/chair_4 74 cm tall (keep its base and its centre in plan).

## t123 (replace, world apartments_1000_22, 985 things)
Replace building_1/floor_4/apt_1/living/chair_3 by a stool (library part lib/stool) at the same place, under the same name.

## t124 (bulk, world apartments_1000_22, 985 things)
Make every chair under building_1/floor_4 steel.

## t125 (conditional, world apartments_1000_22, 985 things)
Under building_1, every jar whose bottom is higher than 1 m above the ground becomes plastic; leave the others.

## t126 (add, world apartments_1000_22, 985 things)
Add a new lamp (library part lib/lamp) named building_1/floor_4/apt_4/living/lamp_new_126, resting on building_1/floor_4/apt_4/living/table and touching nothing else.

## t127 (remove, world apartments_1000_22, 985 things)
Remove building_1/floor_1/apt_3/living/wall_shelf and everything resting on it (directly or on top of those).

## t128 (move, world apartments_1000_22, 985 things)
Move building_1/floor_2/apt_1/living/sofa by (0.16999999999999998, -0.11000000000000001, 0) m, together with everything resting on it.

## t129 (retarget, world apartments_1000_22, 985 things)
Put building_1/floor_4/apt_4/kitchen/jar_4 on building_1/floor_4/apt_4/bedroom/bed (resting on its top, touching nothing else).

## t130 (resize, world apartments_1000_22, 985 things)
Make building_1/floor_1/apt_1/living/chair_1 101 cm tall (keep its base and its centre in plan).

## t131 (replace, world apartments_1000_22, 985 things)
Replace building_1/floor_5/apt_3/living/chair_2 by a stool (library part lib/stool) at the same place, under the same name.

## t132 (bulk, world apartments_1000_22, 985 things)
Make every chair under building_1/floor_2 oak.

## t133 (conditional, world apartments_1000_22, 985 things)
Under building_1, every book whose bottom is higher than 1.4 m above the ground becomes plastic; leave the others.

## t134 (add, world apartments_1000_22, 985 things)
Add a new lamp (library part lib/lamp) named building_1/floor_5/apt_3/living/lamp_new_134, resting on building_1/floor_5/apt_3/living/table and touching nothing else.

## t135 (remove, world apartments_1000_22, 985 things)
Remove building_1/floor_5/apt_3/living/side_table and everything resting on it (directly or on top of those).

## t136 (move, world apartments_1000_22, 985 things)
Move building_1/floor_5/apt_4/living/bookcase by (0.06, 0.10999999999999999, 0) m, together with everything resting on it.

## t137 (retarget, world apartments_1000_22, 985 things)
Put building_1/floor_1/apt_4/living/book_2 on building_1/floor_1/apt_4/living/table (resting on its top, touching nothing else).

## t138 (resize, world apartments_1000_22, 985 things)
Make building_1/floor_2/apt_2/bedroom/bed 46 cm tall (keep its base and its centre in plan).

## t139 (replace, world apartments_1000_22, 985 things)
Replace building_1/floor_2/apt_4/living/chair_2 by a stool (library part lib/stool) at the same place, under the same name.

## t140 (bulk, world apartments_1000_22, 985 things)
Make every chair under building_1/floor_5 steel.

## t141 (conditional, world apartments_1000_22, 985 things)
Under building_1, every book whose bottom is higher than 1 m above the ground becomes plastic; leave the others.

## t142 (add, world apartments_1000_22, 985 things)
Add a new lamp (library part lib/lamp) named building_1/floor_1/apt_4/bedroom/lamp_new_142, resting on building_1/floor_1/apt_4/bedroom/bed and touching nothing else.

## t143 (remove, world apartments_1000_22, 985 things)
Remove building_1/floor_3/apt_1/living/wall_shelf and everything resting on it (directly or on top of those).

## t144 (move, world apartments_1000_22, 985 things)
Move building_1/floor_2/apt_3/living/bookcase by (0.26000000000000006, 0, 0) m, together with everything resting on it.

## t145 (retarget, world apartments_1000_22, 985 things)
Put building_1/floor_4/apt_2/kitchen/jar_2 on building_1/floor_4/apt_2/bedroom/bed (resting on its top, touching nothing else).

## t146 (resize, world apartments_1000_22, 985 things)
Make building_1/floor_3/apt_4/living/chair_1 91 cm tall (keep its base and its centre in plan).

## t147 (replace, world apartments_1000_22, 985 things)
Replace building_1/floor_5/apt_3/kitchen/stool_1 by a chair (library part lib/chair) at the same place, under the same name.

## t148 (bulk, world apartments_1000_22, 985 things)
Make every chair under building_1/floor_5 pine.

## t149 (conditional, world apartments_1000_22, 985 things)
Under building_1, every book whose bottom is higher than 1 m above the ground becomes glass; leave the others.

## t150 (add, world apartments_10000_23, 9850 things)
Add a new lamp (library part lib/lamp) named building_1/floor_4/apt_1/living/lamp_new_150, resting on building_1/floor_4/apt_1/living/table and touching nothing else.

## t151 (remove, world apartments_10000_23, 9850 things)
Remove building_3/floor_3/apt_1/kitchen/counter and everything resting on it (directly or on top of those).

## t152 (move, world apartments_10000_23, 9850 things)
Move building_2/floor_6/apt_2/living/sofa by (-0.18, -0.1, 0) m, together with everything resting on it.

## t153 (retarget, world apartments_10000_23, 9850 things)
Put building_5/floor_10/apt_1/living/book_5 on building_5/floor_10/apt_1/bedroom/bed (resting on its top, touching nothing else).

## t154 (resize, world apartments_10000_23, 9850 things)
Make building_4/floor_2/apt_4/living/chair_3 108 cm tall (keep its base and its centre in plan).

## t155 (replace, world apartments_10000_23, 9850 things)
Replace building_1/floor_8/apt_1/living/chair_4 by a stool (library part lib/stool) at the same place, under the same name.

## t156 (bulk, world apartments_10000_23, 9850 things)
Make every chair under building_5/floor_1 oak.

## t157 (conditional, world apartments_10000_23, 9850 things)
Under building_5, every book whose bottom is higher than 1 m above the ground becomes plastic; leave the others.

## t158 (add, world apartments_10000_23, 9850 things)
Add a new lamp (library part lib/lamp) named building_3/floor_4/apt_4/living/lamp_new_158, resting on building_3/floor_4/apt_4/living/table and touching nothing else.

## t159 (remove, world apartments_10000_23, 9850 things)
Remove building_4/floor_1/apt_4/living/side_table and everything resting on it (directly or on top of those).

## t160 (move, world apartments_10000_23, 9850 things)
Move building_3/floor_4/apt_3/living/sofa by (0.21000000000000002, -0.15000000000000002, 0) m, together with everything resting on it.

## t161 (retarget, world apartments_10000_23, 9850 things)
Put building_2/floor_8/apt_4/living/book_3 on building_2/floor_8/apt_4/bedroom/bed (resting on its top, touching nothing else).

## t162 (resize, world apartments_10000_23, 9850 things)
Make building_3/floor_4/apt_3/living/chair_1 100 cm tall (keep its base and its centre in plan).

## t163 (replace, world apartments_10000_23, 9850 things)
Replace building_4/floor_8/apt_1/kitchen/stool_1 by a chair (library part lib/chair) at the same place, under the same name.

## t164 (bulk, world apartments_10000_23, 9850 things)
Make every chair under building_1/floor_5 steel.

## t165 (conditional, world apartments_10000_23, 9850 things)
Under building_2, every jar whose bottom is higher than 0.5 m above the ground becomes paper; leave the others.

## t166 (add, world apartments_10000_23, 9850 things)
Add a new lamp (library part lib/lamp) named building_2/floor_10/apt_4/living/lamp_new_166, resting on building_2/floor_10/apt_4/living/table and touching nothing else.

## t167 (remove, world apartments_10000_23, 9850 things)
Remove building_1/floor_5/apt_1/living/wall_shelf and everything resting on it (directly or on top of those).

## t168 (move, world apartments_10000_23, 9850 things)
Move building_3/floor_7/apt_1/living/side_table by (0.25, -0.17, 0) m, together with everything resting on it.

## t169 (retarget, world apartments_10000_23, 9850 things)
Put building_1/floor_4/apt_3/living/vase on building_1/floor_4/apt_3/living/table (resting on its top, touching nothing else).

## t170 (resize, world apartments_10000_23, 9850 things)
Make building_5/floor_10/apt_3/kitchen/fridge 164 cm tall (keep its base and its centre in plan).

## t171 (replace, world apartments_10000_23, 9850 things)
Replace building_2/floor_6/apt_3/living/chair_1 by a stool (library part lib/stool) at the same place, under the same name.

## t172 (bulk, world apartments_10000_23, 9850 things)
Make every chair under building_3/floor_4 oak.

## t173 (conditional, world apartments_10000_23, 9850 things)
Under building_3, every jar whose bottom is higher than 0.5 m above the ground becomes paper; leave the others.

## t174 (add, world apartments_10000_23, 9850 things)
Add a new lamp (library part lib/lamp) named building_5/floor_10/apt_1/bedroom/lamp_new_174, resting on building_5/floor_10/apt_1/bedroom/bed and touching nothing else.

## t175 (remove, world apartments_10000_23, 9850 things)
Remove building_5/floor_3/apt_3/living/wall_shelf and everything resting on it (directly or on top of those).

## t176 (move, world apartments_10000_23, 9850 things)
Move building_5/floor_7/apt_2/living/sofa by (0.25, 0.06, 0) m, together with everything resting on it.

## t177 (retarget, world apartments_10000_23, 9850 things)
Put building_4/floor_2/apt_3/living/book_3 on building_4/floor_2/apt_3/bedroom/bed (resting on its top, touching nothing else).

## t178 (resize, world apartments_10000_23, 9850 things)
Make building_1/floor_1/apt_4/bedroom/wardrobe 187 cm tall (keep its base and its centre in plan).

## t179 (replace, world apartments_10000_23, 9850 things)
Replace building_3/floor_9/apt_3/kitchen/stool_1 by a chair (library part lib/chair) at the same place, under the same name.

## t180 (bulk, world apartments_10000_23, 9850 things)
Make every chair under building_5/floor_1 oak.

## t181 (conditional, world apartments_10000_23, 9850 things)
Under building_2, every book whose bottom is higher than 1 m above the ground becomes ceramic; leave the others.

## t182 (add, world apartments_10000_23, 9850 things)
Add a new lamp (library part lib/lamp) named building_5/floor_3/apt_2/bedroom/lamp_new_182, resting on building_5/floor_3/apt_2/bedroom/bed and touching nothing else.

## t183 (remove, world apartments_10000_23, 9850 things)
Remove building_2/floor_1/apt_3/living/side_table and everything resting on it (directly or on top of those).

## t184 (move, world apartments_10000_23, 9850 things)
Move building_4/floor_6/apt_1/living/side_table by (0.25, 0.13, 0) m, together with everything resting on it.

## t185 (retarget, world apartments_10000_23, 9850 things)
Put building_3/floor_5/apt_4/living/vase on building_3/floor_5/apt_4/bedroom/bed (resting on its top, touching nothing else).

## t186 (resize, world apartments_10000_23, 9850 things)
Make building_3/floor_6/apt_4/kitchen/stool_2 55 cm tall (keep its base and its centre in plan).

## t187 (replace, world apartments_10000_23, 9850 things)
Replace building_2/floor_3/apt_3/living/chair_2 by a stool (library part lib/stool) at the same place, under the same name.

## t188 (bulk, world apartments_10000_23, 9850 things)
Make every chair under building_1/floor_9 steel.

## t189 (conditional, world apartments_10000_23, 9850 things)
Under building_4, every book whose bottom is higher than 1.4 m above the ground becomes ceramic; leave the others.

## t190 (add, world apartments_10000_23, 9850 things)
Add a new lamp (library part lib/lamp) named building_2/floor_5/apt_2/bedroom/lamp_new_190, resting on building_2/floor_5/apt_2/bedroom/bed and touching nothing else.

## t191 (remove, world apartments_10000_23, 9850 things)
Remove building_5/floor_8/apt_1/living/wall_shelf and everything resting on it (directly or on top of those).

## t192 (move, world apartments_10000_23, 9850 things)
Move building_5/floor_5/apt_1/living/sofa by (0.22000000000000003, 0.14, 0) m, together with everything resting on it.

## t193 (retarget, world apartments_10000_23, 9850 things)
Put building_1/floor_6/apt_4/bedroom/lamp_r on building_1/floor_6/apt_4/bedroom/bed (resting on its top, touching nothing else).

## t194 (resize, world apartments_10000_23, 9850 things)
Make building_2/floor_8/apt_3/living/chair_1 96 cm tall (keep its base and its centre in plan).

## t195 (replace, world apartments_10000_23, 9850 things)
Replace building_2/floor_1/apt_3/living/chair_3 by a stool (library part lib/stool) at the same place, under the same name.

## t196 (bulk, world apartments_10000_23, 9850 things)
Make every chair under building_4/floor_9 oak.

## t197 (conditional, world apartments_10000_23, 9850 things)
Under building_2, every jar whose bottom is higher than 1 m above the ground becomes paper; leave the others.

## t198 (add, world apartments_10000_23, 9850 things)
Add a new lamp (library part lib/lamp) named building_1/floor_7/apt_4/living/lamp_new_198, resting on building_1/floor_7/apt_4/living/table and touching nothing else.

## t199 (remove, world apartments_10000_23, 9850 things)
Remove building_4/floor_9/apt_3/living/wall_shelf and everything resting on it (directly or on top of those).
