# Edit tasks for real agents — interface: json

You edit the world as a JSON scene file (schema forma.graph-export/1: nodes with path, part, position (base centre, m), rotation_xyzw, scale, material; library parts carry box_min/box_max). Edit the file in place. Use as few calls and tokens as you can.

Each task starts from a fresh copy of its world. The world file is named after `world`.

## f000 (move, world office_1000_c29, 1013 things)
Move site/building_1/open_plan_5/cluster_2/desk_6/chair/base by (0.13, -0.13, 0) m, together with everything resting on it.

## f001 (move, world office_1000_c29, 1013 things)
Move site/building_1/open_plan_2/cluster_1/desk_1/monitor by (0.04999999999999999, 0.15999999999999998, 0) m, together with everything resting on it.

## f002 (retarget, world office_1000_c29, 1013 things)
Put site/building_1/open_plan_3/cluster_1/desk_2/mug on site/building_1/open_plan_3/cluster_1/desk_2/chair/seat (resting on its top, touching nothing else).

## f003 (retarget, world office_1000_c29, 1013 things)
Put site/building_1/open_plan_4/cluster_2/desk_6/mug on site/building_1/open_plan_4/cluster_2/desk_6/chair/seat (resting on its top, touching nothing else).

## f004 (resize, world office_1000_c29, 1013 things)
Make site/building_1/open_plan_1/cluster_1/partition_2 46 cm tall (keep its base and its centre in plan).

## f005 (resize, world office_1000_c29, 1013 things)
Make site/building_1/corridor/door_1 227 cm tall (keep its base and its centre in plan).

## f006 (replace, world office_1000_c29, 1013 things)
Replace site/building_1/storage_1/shelving_1/level_1/archive_box_4 by a use of library part library/products/binder with the same bottom centre (29.15, 0.51, 0.3) m, under the same name.

## f007 (replace, world office_1000_c29, 1013 things)
Replace site/building_1/storage_1/shelving_1/level_3/archive_box_4 by a use of library part library/products/binder with the same bottom centre (29.507, 0.511, 1.2) m, under the same name.

## f008 (bulk, world office_1000_c29, 1013 things)
Make every thing named base_<n> or base under site/building_1/open_plan_2/cluster_1 oak.

## f009 (bulk, world office_1000_c29, 1013 things)
Make every thing named ceiling_<n> or ceiling under site/building_1 walnut.

## f010 (conditional, world office_1000_c29, 1013 things)
Under site/building_1/open_plan_2/cluster_2, every thing named leg_<n> or leg whose bottom is higher than -0.05 m above the ground becomes oak; leave the others.

## f011 (conditional, world office_1000_c29, 1013 things)
Under site/building_1/open_plan_4/cluster_2, every thing named keyboard_<n> or keyboard whose bottom is higher than 0.69 m above the ground becomes walnut; leave the others.

## f012 (add, world office_1000_c29, 1013 things)
Add a copy of site/building_1/open_plan_3/cluster_1/desk_5/chair/back named site/building_1/open_plan_3/cluster_1/desk_5/chair/back_new_12, resting on site/building_1/open_plan_3/cluster_1/desk_5/chair/seat and touching nothing else.

## f013 (add, world office_1000_c29, 1013 things)
Add a copy of site/building_1/open_plan_1/cluster_1/desk_2/chair/back named site/building_1/open_plan_1/cluster_1/desk_1/chair/back_new_13, resting on site/building_1/open_plan_1/cluster_1/desk_1/chair/seat and touching nothing else.

## f014 (remove, world office_1000_c29, 1013 things)
Remove site/building_1/open_plan_1/cluster_1/desk_1/top and everything resting on it (directly or on top of those).

## f015 (remove, world office_1000_c29, 1013 things)
Remove site/building_1/open_plan_2/cluster_1/desk_5/leg_2 and everything resting on it (directly or on top of those).

## f016 (move, world office_1000_s21, 1019 things)
Move site/building_1/open_plan_2/cluster_1/desk_4/leg_1 by (0.1, 0.13, 0) m, together with everything resting on it.

## f017 (move, world office_1000_s21, 1019 things)
Move site/building_1/open_plan_5/cluster_1/desk_5/chair/base by (0.13, -0.04000000000000001, 0) m, together with everything resting on it.

## f018 (retarget, world office_1000_s21, 1019 things)
Put site/building_1/storage_1/shelving_1/level_4/binder_10 on site/building_1/storage_1/step_ladder (resting on its top, touching nothing else).

## f019 (retarget, world office_1000_s21, 1019 things)
Put site/building_1/open_plan_5/cluster_1/desk_2/keyboard on site/building_1/open_plan_5/cluster_1/desk_5/chair/seat (resting on its top, touching nothing else).

## f020 (resize, world office_1000_s21, 1019 things)
Make site/building_1/open_plan_2/door_1 204 cm tall (keep its base and its centre in plan).

## f021 (resize, world office_1000_s21, 1019 things)
Make site/building_1/open_plan_5/door_1 183 cm tall (keep its base and its centre in plan).

## f022 (replace, world office_1000_s21, 1019 things)
Replace site/building_1/kitchen_1/counter/cup_1 by a use of library part library/products/archive_box with the same bottom centre (24.406, 0.227, 0.9) m, under the same name.

## f023 (replace, world office_1000_s21, 1019 things)
Replace site/building_1/storage_1/shelving_1/level_2/binder_12 by a use of library part library/products/archive_box with the same bottom centre (29.413, 0.553, 0.75) m, under the same name.

## f024 (bulk, world office_1000_s21, 1019 things)
Make every thing named leg_<n> or leg under site/building_1/open_plan_1/cluster_1 steel.

## f025 (bulk, world office_1000_s21, 1019 things)
Make every thing named column_<n> or column under site/building_1/open_plan_2/cluster_1 oak.

## f026 (conditional, world office_1000_s21, 1019 things)
Under site/building_1/open_plan_2/cluster_1, every thing named monitor_neck_<n> or monitor_neck whose bottom is higher than 0.71 m above the ground becomes steel; leave the others.

## f027 (conditional, world office_1000_s21, 1019 things)
Under site/building_1/open_plan_1/cluster_2, every thing named leg_<n> or leg whose bottom is higher than -0.05 m above the ground becomes glass; leave the others.

## f028 (add, world office_1000_s21, 1019 things)
Add a copy of site/building_1/open_plan_4/cluster_2/desk_2/chair/back named site/building_1/open_plan_4/cluster_2/desk_2/chair/back_new_28, resting on site/building_1/open_plan_4/cluster_2/desk_2/chair/seat and touching nothing else.

## f029 (add, world office_1000_s21, 1019 things)
Add a copy of site/building_1/storage_1/shelving_1/level_4/binder_5 named site/building_1/storage_1/binder_new_29, resting on site/building_1/storage_1/step_ladder and touching nothing else.

## f030 (remove, world office_1000_s21, 1019 things)
Remove site/building_1/open_plan_2/cluster_1/desk_3/chair/column and everything resting on it (directly or on top of those).

## f031 (remove, world office_1000_s21, 1019 things)
Remove site/building_1/meeting_2/table/leg_1 and everything resting on it (directly or on top of those).

## f032 (move, world office_1000_s22, 1009 things)
Move site/building_1/open_plan_3/cluster_1/desk_5/chair/seat by (0.08999999999999997, 0.15999999999999998, 0) m, together with everything resting on it.

## f033 (move, world office_1000_s22, 1009 things)
Move site/building_1/open_plan_3/cluster_2/desk_4/chair/seat by (-0.2, 0.09999999999999998, 0) m, together with everything resting on it.

## f034 (retarget, world office_1000_s22, 1009 things)
Put site/building_1/open_plan_1/cluster_1/desk_2/keyboard on site/building_1/open_plan_1/cluster_1/desk_1/chair/seat (resting on its top, touching nothing else).

## f035 (retarget, world office_1000_s22, 1009 things)
Put site/building_1/open_plan_4/cluster_1/desk_6/keyboard on site/building_1/open_plan_4/cluster_1/desk_6/chair/seat (resting on its top, touching nothing else).

## f036 (resize, world office_1000_s22, 1009 things)
Make site/building_1/open_plan_5/cluster_1/desk_6/leg_1 78 cm tall (keep its base and its centre in plan).

## f037 (resize, world office_1000_s22, 1009 things)
Make site/building_1/open_plan_1/cluster_1/desk_5/chair/column 40 cm tall (keep its base and its centre in plan).

## f038 (replace, world office_1000_s22, 1009 things)
Replace site/building_1/storage_1/shelving_1/level_2/binder_15 by a use of library part library/products/archive_box with the same bottom centre (29.63, 0.56, 0.75) m, under the same name.

## f039 (replace, world office_1000_s22, 1009 things)
Replace site/building_1/storage_1/shelving_1/level_2/binder_3 by a use of library part library/products/archive_box with the same bottom centre (28.53, 0.56, 0.75) m, under the same name.

## f040 (bulk, world office_1000_s22, 1009 things)
Make every thing named keyboard_<n> or keyboard under site/building_1/open_plan_5/cluster_1 oak.

## f041 (bulk, world office_1000_s22, 1009 things)
Make every thing named monitor_base_<n> or monitor_base under site/building_1/open_plan_1/cluster_1 walnut.

## f042 (conditional, world office_1000_s22, 1009 things)
Under site/building_1/open_plan_2/cluster_2, every thing named monitor_<n> or monitor whose bottom is higher than 0.96 m above the ground becomes walnut; leave the others.

## f043 (conditional, world office_1000_s22, 1009 things)
Under site/building_1/open_plan_1/cluster_2, every thing named mug_<n> or mug whose bottom is higher than 0.69 m above the ground becomes walnut; leave the others.

## f044 (add, world office_1000_s22, 1009 things)
Add a copy of site/building_1/open_plan_3/cluster_1/desk_1/mug named site/building_1/open_plan_3/cluster_1/desk_2/chair/mug_new_44, resting on site/building_1/open_plan_3/cluster_1/desk_2/chair/seat and touching nothing else.

## f045 (add, world office_1000_s22, 1009 things)
Add a copy of site/building_1/open_plan_4/cluster_2/desk_1/mug named site/building_1/open_plan_4/cluster_2/desk_1/chair/mug_new_45, resting on site/building_1/open_plan_4/cluster_2/desk_1/chair/seat and touching nothing else.

## f046 (remove, world office_1000_s22, 1009 things)
Remove site/building_1/print_room_1/paper_stack/box_1 and everything resting on it (directly or on top of those).

## f047 (remove, world office_1000_s22, 1009 things)
Remove site/building_1/open_plan_3/cluster_1/desk_5/top and everything resting on it (directly or on top of those).

## f048 (move, world office_100_c29, 111 things)
Move site/office_1/office/cluster_1/desk_3/chair/seat by (0.04999999999999999, 0.07, 0) m, together with everything resting on it.

## f049 (move, world office_100_c29, 111 things)
Move site/office_1/office/cluster_1/desk_3/monitor by (-0.18000000000000002, -0.19, 0) m, together with everything resting on it.

## f050 (retarget, world office_100_c29, 111 things)
Put site/office_1/store_room/paper_stack/box_2 on site/office_1/meeting_room/chair_2_l (resting on its top, touching nothing else).

## f051 (retarget, world office_100_c29, 111 things)
Put site/office_1/office/cluster_1/desk_3/keyboard on site/office_1/office/cluster_1/desk_2/chair/seat (resting on its top, touching nothing else).

## f052 (resize, world office_100_c29, 111 things)
Make site/office_1/meeting_room/chair_3_r 84 cm tall (keep its base and its centre in plan).

## f053 (resize, world office_100_c29, 111 things)
Make site/office_1/meeting_room/door_1 176 cm tall (keep its base and its centre in plan).

## f054 (bulk, world office_100_c29, 111 things)
Make every thing named wall_<n> or wall under site/office_1/store_room glass.

## f055 (bulk, world office_100_c29, 111 things)
Make every thing named monitor_neck_<n> or monitor_neck under site/office_1/office/cluster_1 steel.

## f056 (conditional, world office_100_c29, 111 things)
Under site/office_1/office/cluster_1, every thing named back_<n> or back whose bottom is higher than 0.47 m above the ground becomes glass; leave the others.

## f057 (conditional, world office_100_c29, 111 things)
Under site/office_1/office/cluster_1, every thing named monitor_base_<n> or monitor_base whose bottom is higher than 0.69 m above the ground becomes oak; leave the others.

## f058 (add, world office_100_c29, 111 things)
Add a copy of site/office_1/office/cluster_1/desk_4/keyboard named site/office_1/office/cluster_1/desk_4/chair/keyboard_new_58, resting on site/office_1/office/cluster_1/desk_4/chair/seat and touching nothing else.

## f059 (add, world office_100_c29, 111 things)
Add a copy of site/office_1/office/cluster_1/desk_2/mug named site/office_1/office/cluster_1/desk_2/chair/mug_new_59, resting on site/office_1/office/cluster_1/desk_2/chair/seat and touching nothing else.

## f060 (remove, world office_100_c29, 111 things)
Remove site/office_1/office/cluster_1/desk_4/top and everything resting on it (directly or on top of those).

## f061 (remove, world office_100_c29, 111 things)
Remove site/office_1/office/cluster_1/desk_4/top and everything resting on it (directly or on top of those).

## f062 (move, world office_100_s21, 111 things)
Move site/office_1/meeting_room/chair_1_l by (0.12, 0.14, 0) m, together with everything resting on it.

## f063 (move, world office_100_s21, 111 things)
Move site/office_1/office/cluster_1/desk_2/top by (-0.13, 0.06, 0) m, together with everything resting on it.

## f064 (retarget, world office_100_s21, 111 things)
Put site/office_1/office/cluster_1/desk_4/keyboard on site/office_1/office/cluster_1/desk_4/chair/seat (resting on its top, touching nothing else).

## f065 (retarget, world office_100_s21, 111 things)
Put site/office_1/meeting_room/chair_2_l on site/office_1/meeting_room/chair_1_r (resting on its top, touching nothing else).

## f066 (resize, world office_100_s21, 111 things)
Make site/office_1/office/cluster_1/desk_4/chair/column 44 cm tall (keep its base and its centre in plan).

## f067 (resize, world office_100_s21, 111 things)
Make site/office_1/office/door_1 221 cm tall (keep its base and its centre in plan).

## f068 (bulk, world office_100_s21, 111 things)
Make every thing named door_<n> or door under site/office_1 steel.

## f069 (bulk, world office_100_s21, 111 things)
Make every thing named keyboard_<n> or keyboard under site/office_1/office/cluster_1 steel.

## f070 (conditional, world office_100_s21, 111 things)
Under site/office_1/office/cluster_1, every thing named monitor_base_<n> or monitor_base whose bottom is higher than 0.69 m above the ground becomes oak; leave the others.

## f071 (conditional, world office_100_s21, 111 things)
Under site/office_1/office/cluster_1, every thing named seat_<n> or seat whose bottom is higher than 0.4 m above the ground becomes walnut; leave the others.

## f072 (add, world office_100_s21, 111 things)
Add a copy of site/office_1/office/cluster_1/desk_3/mug named site/office_1/office/cluster_1/desk_3/mug_new_72, resting on site/office_1/office/cluster_1/desk_3/top and touching nothing else.

## f073 (add, world office_100_s21, 111 things)
Add a copy of site/office_1/store_room/shelving_1/level_1/archive_box_3 named site/office_1/store_room/shelving_1/level_2/archive_box_new_73, resting on site/office_1/store_room/shelving_1/level_2/board and touching nothing else.

## f074 (remove, world office_100_s21, 111 things)
Remove site/office_1/store_room/paper_stack/box_1 and everything resting on it (directly or on top of those).

## f075 (remove, world office_100_s21, 111 things)
Remove site/office_1/office/cluster_1/desk_1/monitor_base and everything resting on it (directly or on top of those).

## f076 (move, world office_100_s22, 109 things)
Move site/office_1/office/cluster_1/desk_3/keyboard by (-0.17, -0.010000000000000009, 0) m, together with everything resting on it.

## f077 (move, world office_100_s22, 109 things)
Move site/office_1/office/cluster_1/desk_4/chair/back by (0.19, 0.08000000000000002, 0) m, together with everything resting on it.

## f078 (retarget, world office_100_s22, 109 things)
Put site/office_1/office/cluster_1/desk_1/keyboard on site/office_1/office/cluster_1/desk_1/chair/seat (resting on its top, touching nothing else).

## f079 (retarget, world office_100_s22, 109 things)
Put site/office_1/store_room/shelving_1/level_1/archive_box_6 on site/office_1/meeting_room/chair_3_l (resting on its top, touching nothing else).

## f080 (resize, world office_100_s22, 109 things)
Make site/office_1/office/wall_2 79 cm tall (keep its base and its centre in plan).

## f081 (resize, world office_100_s22, 109 things)
Make site/office_1/office/cluster_1/desk_2/leg_1 79 cm tall (keep its base and its centre in plan).

## f082 (bulk, world office_100_s22, 109 things)
Make every thing named seat_<n> or seat under site/office_1/office/cluster_1 walnut.

## f083 (bulk, world office_100_s22, 109 things)
Make every thing named archive_box_<n> or archive_box under site/office_1/store_room/shelving_1/level_1 oak.

## f084 (conditional, world office_100_s22, 109 things)
Under site/office_1/store_room/shelving_1/level_2, every thing named archive_box_<n> or archive_box whose bottom is higher than 0.85 m above the ground becomes oak; leave the others.

## f085 (conditional, world office_100_s22, 109 things)
Under site/office_1/office/lights, every thing named pendant_<n> or pendant whose bottom is higher than 2.4 m above the ground becomes walnut; leave the others.

## f086 (add, world office_100_s22, 109 things)
Add a copy of site/office_1/office/cluster_1/desk_4/chair/back named site/office_1/office/cluster_1/desk_4/chair/back_new_86, resting on site/office_1/office/cluster_1/desk_4/chair/seat and touching nothing else.

## f087 (add, world office_100_s22, 109 things)
Add a copy of site/office_1/office/cluster_1/desk_1/chair/back named site/office_1/office/cluster_1/desk_1/chair/back_new_87, resting on site/office_1/office/cluster_1/desk_1/chair/seat and touching nothing else.

## f088 (remove, world office_100_s22, 109 things)
Remove site/office_1/store_room/paper_stack/box_1 and everything resting on it (directly or on top of those).

## f089 (remove, world office_100_s22, 109 things)
Remove site/office_1/office/cluster_1/desk_3/monitor_neck and everything resting on it (directly or on top of those).

## f090 (move, world workshop_1000_c29, 1027 things)
Move site/building_1/hall/bay_6/vehicle/wheel_1 by (0.08999999999999997, -0.04000000000000001, 0) m, together with everything resting on it.

## f091 (move, world workshop_1000_c29, 1027 things)
Move site/building_1/office/chair/seat by (-0.1, 0.03, 0) m, together with everything resting on it.

## f092 (retarget, world workshop_1000_c29, 1027 things)
Put site/building_2/parts_store/rack_2/level_1/filter_5 on site/building_2/office/desk (resting on its top, touching nothing else).

## f093 (retarget, world workshop_1000_c29, 1027 things)
Put site/building_2/parts_store/rack_2/level_3/bulb_box_14 on site/building_2/hall/pallet_2/carton_3 (resting on its top, touching nothing else).

## f094 (resize, world workshop_1000_c29, 1027 things)
Make site/building_2/parts_store/rack_1/level_4/oil_can_4 32 cm tall (keep its base and its centre in plan).

## f095 (resize, world workshop_1000_c29, 1027 things)
Make site/building_1/hall/bench_2/leg_1 72 cm tall (keep its base and its centre in plan).

## f096 (replace, world workshop_1000_c29, 1027 things)
Replace site/building_1/parts_store/rack_1/level_1/filter_4 by a use of library part library/products/bulb_box with the same bottom centre (38.16, 0.7, 0.3) m, under the same name.

## f097 (replace, world workshop_1000_c29, 1027 things)
Replace site/building_1/parts_store/rack_1/level_5/filter_1 by a use of library part library/products/bulb_box with the same bottom centre (37.71, 0.7, 2.3) m, under the same name.

## f098 (bulk, world workshop_1000_c29, 1027 things)
Make every thing named peg_<n> or peg under site/building_1/hall/bench_8/tool_board oak.

## f099 (bulk, world workshop_1000_c29, 1027 things)
Make every thing named arm_rear_r_<n> or arm_rear_r under site/building_1/hall steel.

## f100 (conditional, world workshop_1000_c29, 1027 things)
Under site/building_2/hall, every thing named board_<n> or board whose bottom is higher than 1 m above the ground becomes steel; leave the others.

## f101 (conditional, world workshop_1000_c29, 1027 things)
Under site/building_1/hall, every thing named arm_rear_r_<n> or arm_rear_r whose bottom is higher than -0.05 m above the ground becomes steel; leave the others.

## f102 (add, world workshop_1000_c29, 1027 things)
Add a copy of site/building_1/parts_store/rack_1/level_3/bulb_box_10 named site/building_1/hall/bulb_box_new_102, resting on site/building_1/hall/parts_washer and touching nothing else.

## f103 (add, world workshop_1000_c29, 1027 things)
Add a copy of site/building_1/hall/bench_12/spanner_8 named site/building_1/hall/pallet_2/spanner_new_103, resting on site/building_1/hall/pallet_2/carton_3 and touching nothing else.

## f104 (remove, world workshop_1000_c29, 1027 things)
Remove site/building_1/hall/bench_10/tool_board/peg_4 and everything resting on it (directly or on top of those).

## f105 (remove, world workshop_1000_c29, 1027 things)
Remove site/building_1/hall/bench_2/leg_4 and everything resting on it (directly or on top of those).

## f106 (move, world workshop_1000_s21, 1031 things)
Move site/building_2/hall/bench_3/grinder by (0.14999999999999997, -0.12000000000000001, 0) m, together with everything resting on it.

## f107 (move, world workshop_1000_s21, 1031 things)
Move site/building_1/hall/bay_6/toolbox by (0.09999999999999998, -0.1, 0) m, together with everything resting on it.

## f108 (retarget, world workshop_1000_s21, 1031 things)
Put site/building_1/hall/bench_5/spanner_10 on site/building_1/hall/drums/drum_1 (resting on its top, touching nothing else).

## f109 (retarget, world workshop_1000_s21, 1031 things)
Put site/building_2/hall/bench_6/tool_board/tool_2 on site/building_2/hall/tyres_2/tyre_4 (resting on its top, touching nothing else).

## f110 (resize, world workshop_1000_s21, 1031 things)
Make site/building_1/hall/bench_12/tool_board/tool_2 24 cm tall (keep its base and its centre in plan).

## f111 (resize, world workshop_1000_s21, 1031 things)
Make site/building_1/hall/bench_10/tool_board/tool_4 25 cm tall (keep its base and its centre in plan).

## f112 (replace, world workshop_1000_s21, 1031 things)
Replace site/building_1/parts_store/rack_2/level_3/bulb_box_3 by a use of library part library/products/filter with the same bottom centre (40.14, 0.71, 1.3) m, under the same name.

## f113 (replace, world workshop_1000_s21, 1031 things)
Replace site/building_1/parts_store/rack_2/level_4/oil_can_3 by a use of library part library/products/bulb_box with the same bottom centre (40.2, 0.7, 1.8) m, under the same name.

## f114 (bulk, world workshop_1000_s21, 1031 things)
Make every thing named oil_can_<n> or oil_can under site/building_1/parts_store/rack_2/level_4 glass.

## f115 (bulk, world workshop_1000_s21, 1031 things)
Make every thing named bulb_box_<n> or bulb_box under site/building_1/parts_store/rack_2/level_3 oak.

## f116 (conditional, world workshop_1000_s21, 1031 things)
Under site/building_1/parts_store/rack_1/level_5, every thing named filter_<n> or filter whose bottom is higher than 2.25 m above the ground becomes steel; leave the others.

## f117 (conditional, world workshop_1000_s21, 1031 things)
Under site/building_2/hall/bench_7/tool_board, every thing named peg_<n> or peg whose bottom is higher than 1.45 m above the ground becomes steel; leave the others.

## f118 (add, world workshop_1000_s21, 1031 things)
Add a copy of site/building_1/parts_store/rack_1/level_2/brake_pads_3 named site/building_1/hall/drums/brake_pads_new_118, resting on site/building_1/hall/drums/drum_4 and touching nothing else.

## f119 (add, world workshop_1000_s21, 1031 things)
Add a copy of site/building_2/hall/bench_2/spanner_5 named site/building_2/hall/drums/spanner_new_119, resting on site/building_2/hall/drums/drum_1 and touching nothing else.

## f120 (remove, world workshop_1000_s21, 1031 things)
Remove site/building_1/hall/bench_1/leg_3 and everything resting on it (directly or on top of those).

## f121 (remove, world workshop_1000_s21, 1031 things)
Remove site/building_1/hall/bench_12/tool_board/peg_6 and everything resting on it (directly or on top of those).

## f122 (move, world workshop_1000_s22, 1032 things)
Move site/building_1/hall/bay_6/vehicle/wheel_4 by (-0.15000000000000002, 0.009999999999999981, 0) m, together with everything resting on it.

## f123 (move, world workshop_1000_s22, 1032 things)
Move site/building_1/hall/bay_8/vehicle/wheel_4 by (-0.05000000000000002, 0.19, 0) m, together with everything resting on it.

## f124 (retarget, world workshop_1000_s22, 1032 things)
Put site/building_1/parts_store/rack_2/level_1/filter_3 on site/building_1/parts_store/ladder (resting on its top, touching nothing else).

## f125 (retarget, world workshop_1000_s22, 1032 things)
Put site/building_1/hall/bench_10/spanner_8 on site/building_1/hall/tyres_1/tyre_4 (resting on its top, touching nothing else).

## f126 (resize, world workshop_1000_s22, 1032 things)
Make site/building_2/hall/bench_5/leg_3 89 cm tall (keep its base and its centre in plan).

## f127 (resize, world workshop_1000_s22, 1032 things)
Make site/building_1/hall/bench_6/tool_board/tool_3 26 cm tall (keep its base and its centre in plan).

## f128 (replace, world workshop_1000_s22, 1032 things)
Replace site/building_2/parts_store/rack_2/level_1/filter_6 by a use of library part library/products/brake_pads with the same bottom centre (70.298, 0.694, 0.3) m, under the same name.

## f129 (replace, world workshop_1000_s22, 1032 things)
Replace site/building_1/hall/bench_8/spanner_6 by a use of library part library/products/filter with the same bottom centre (19.738, 15.3, 0.9) m, under the same name.

## f130 (bulk, world workshop_1000_s22, 1032 things)
Make every thing named vise_<n> or vise under site/building_1/hall glass.

## f131 (bulk, world workshop_1000_s22, 1032 things)
Make every thing named filter_<n> or filter under site/building_1/parts_store/rack_2/level_5 steel.

## f132 (conditional, world workshop_1000_s22, 1032 things)
Under site/building_1/hall/bench_8/tool_board, every thing named tool_<n> or tool whose bottom is higher than 1.47 m above the ground becomes walnut; leave the others.

## f133 (conditional, world workshop_1000_s22, 1032 things)
Under site/building_1/hall/bench_5, every thing named spanner_<n> or spanner whose bottom is higher than 0.85 m above the ground becomes walnut; leave the others.

## f134 (add, world workshop_1000_s22, 1032 things)
Add a copy of site/building_1/hall/bench_4/spanner_1 named site/building_1/hall/drums/spanner_new_134, resting on site/building_1/hall/drums/drum_6 and touching nothing else.

## f135 (add, world workshop_1000_s22, 1032 things)
Add a copy of site/building_1/hall/bench_10/tool_board/tool_5 named site/building_1/hall/drums/tool_new_135, resting on site/building_1/hall/drums/drum_1 and touching nothing else.

## f136 (remove, world workshop_1000_s22, 1032 things)
Remove site/building_2/parts_store/rack_2/level_3/bulb_box_8 and everything resting on it (directly or on top of those).

## f137 (remove, world workshop_1000_s22, 1032 things)
Remove site/building_1/hall/bench_8/tool_board/peg_5 and everything resting on it (directly or on top of those).

## f138 (move, world workshop_100_c29, 88 things)
Move site/garage_1/garage/tyres/tyre_2 by (0.2, -0.2, 0) m, together with everything resting on it.

## f139 (move, world workshop_100_c29, 88 things)
Move site/garage_1/garage/vehicle/wheel_3 by (-0.05000000000000002, 0.19, 0) m, together with everything resting on it.

## f140 (retarget, world workshop_100_c29, 88 things)
Put site/garage_1/garage/shelving/level_3/filter_8 on site/garage_1/garage/tyres/tyre_4 (resting on its top, touching nothing else).

## f141 (retarget, world workshop_100_c29, 88 things)
Put site/garage_1/garage/cone_2_r on site/garage_1/garage/toolbox (resting on its top, touching nothing else).

## f142 (resize, world workshop_100_c29, 88 things)
Make site/garage_1/garage/bench/leg_1 101 cm tall (keep its base and its centre in plan).

## f143 (resize, world workshop_100_c29, 88 things)
Make site/garage_1/garage/bench/tool_board/tool_2 26 cm tall (keep its base and its centre in plan).

## f144 (replace, world workshop_100_c29, 88 things)
Replace site/garage_1/garage/shelving/level_3/filter_14 by a use of library part library/products/spanner with the same bottom centre (1.1, 3.37, 1.5) m, under the same name.

## f145 (replace, world workshop_100_c29, 88 things)
Replace site/garage_1/garage/bench/spanner_8 by a use of library part library/products/filter with the same bottom centre (3.065, 6.3, 0.9) m, under the same name.

## f146 (bulk, world workshop_100_c29, 88 things)
Make every thing named oil_can_<n> or oil_can under site/garage_1/garage/shelving/level_2 walnut.

## f147 (bulk, world workshop_100_c29, 88 things)
Make every thing named wall_<n> or wall under site/garage_1/garage steel.

## f148 (conditional, world workshop_100_c29, 88 things)
Under site/garage_1/garage/shelving/level_3, every thing named filter_<n> or filter whose bottom is higher than 1.45 m above the ground becomes walnut; leave the others.

## f149 (conditional, world workshop_100_c29, 88 things)
Under site/garage_1/garage/tyres, every thing named tyre_<n> or tyre whose bottom is higher than 0.39 m above the ground becomes steel; leave the others.

## f150 (add, world workshop_100_c29, 88 things)
Add a copy of site/garage_1/garage/bench/spanner_3 named site/garage_1/garage/tyres/spanner_new_150, resting on site/garage_1/garage/tyres/tyre_4 and touching nothing else.

## f151 (add, world workshop_100_c29, 88 things)
Add a copy of site/garage_1/garage/shelving/level_2/oil_can_7 named site/garage_1/garage/tyres/oil_can_new_151, resting on site/garage_1/garage/tyres/tyre_4 and touching nothing else.

## f152 (remove, world workshop_100_c29, 88 things)
Remove site/garage_1/garage/bench/tool_board/peg_1 and everything resting on it (directly or on top of those).

## f153 (remove, world workshop_100_c29, 88 things)
Remove site/garage_1/garage/bench/leg_1 and everything resting on it (directly or on top of those).

## f154 (move, world workshop_100_s21, 91 things)
Move site/garage_1/garage/jack_stand by (-0.17, -0.08000000000000002, 0) m, together with everything resting on it.

## f155 (move, world workshop_100_s21, 91 things)
Move site/garage_1/garage/tyres/tyre_1 by (0.1, 0.09999999999999998, 0) m, together with everything resting on it.

## f156 (retarget, world workshop_100_s21, 91 things)
Put site/garage_1/garage/bench/spanner_4 on site/garage_1/garage/pallet/carton_1 (resting on its top, touching nothing else).

## f157 (retarget, world workshop_100_s21, 91 things)
Put site/garage_1/garage/bench/tool_board/tool_4 on site/garage_1/garage/toolbox (resting on its top, touching nothing else).

## f158 (resize, world workshop_100_s21, 91 things)
Make site/garage_1/garage/wall_2 67 cm tall (keep its base and its centre in plan).

## f159 (resize, world workshop_100_s21, 91 things)
Make site/garage_1/garage/jack_stand 50 cm tall (keep its base and its centre in plan).

## f160 (replace, world workshop_100_s21, 91 things)
Replace site/garage_1/garage/shelving/level_1/filter_1 by a use of library part library/products/spanner with the same bottom centre (1.094, 1.866, 0.3) m, under the same name.

## f161 (replace, world workshop_100_s21, 91 things)
Replace site/garage_1/garage/shelving/level_2/oil_can_3 by a use of library part library/products/filter with the same bottom centre (1.1, 2.39, 0.9) m, under the same name.

## f162 (bulk, world workshop_100_s21, 91 things)
Make every thing named leg_<n> or leg under site/garage_1/garage/bench oak.

## f163 (bulk, world workshop_100_s21, 91 things)
Make every thing named spanner_<n> or spanner under site/garage_1/garage/bench glass.

## f164 (conditional, world workshop_100_s21, 91 things)
Under site/garage_1/garage/bench, every thing named leg_<n> or leg whose bottom is higher than -0.05 m above the ground becomes oak; leave the others.

## f165 (conditional, world workshop_100_s21, 91 things)
Under site/garage_1/garage/shelving/level_2, every thing named oil_can_<n> or oil_can whose bottom is higher than 0.85 m above the ground becomes walnut; leave the others.

## f166 (add, world workshop_100_s21, 91 things)
Add a copy of site/garage_1/garage/bench/spanner_2 named site/garage_1/garage/spanner_new_166, resting on site/garage_1/garage/toolbox and touching nothing else.

## f167 (add, world workshop_100_s21, 91 things)
Add a copy of site/garage_1/garage/bench/tool_board/tool_2 named site/garage_1/garage/pallet/tool_new_167, resting on site/garage_1/garage/pallet/carton_1 and touching nothing else.

## f168 (remove, world workshop_100_s21, 91 things)
Remove site/garage_1/garage/tyres/tyre_2 and everything resting on it (directly or on top of those).

## f169 (remove, world workshop_100_s21, 91 things)
Remove site/garage_1/garage/tyres/tyre_3 and everything resting on it (directly or on top of those).

## f170 (move, world workshop_100_s22, 99 things)
Move site/garage_1/garage/vehicle/cabin by (-0.19, -0.19, 0) m, together with everything resting on it.

## f171 (move, world workshop_100_s22, 99 things)
Move site/garage_1/garage/vehicle/wheel_3 by (0.10999999999999999, 0.14, 0) m, together with everything resting on it.

## f172 (retarget, world workshop_100_s22, 99 things)
Put site/garage_1/garage/jack_stand on site/garage_1/garage/pallet/carton_2 (resting on its top, touching nothing else).

## f173 (retarget, world workshop_100_s22, 99 things)
Put site/garage_1/garage/shelving/level_1/filter_2 on site/garage_1/garage/toolbox (resting on its top, touching nothing else).

## f174 (resize, world workshop_100_s22, 99 things)
Make site/garage_1/garage/bench/leg_2 73 cm tall (keep its base and its centre in plan).

## f175 (resize, world workshop_100_s22, 99 things)
Make site/garage_1/garage/shelving/post_2 200 cm tall (keep its base and its centre in plan).

## f176 (replace, world workshop_100_s22, 99 things)
Replace site/garage_1/garage/shelving/level_1/filter_5 by a use of library part library/products/oil_can with the same bottom centre (1.093, 2.477, 0.3) m, under the same name.

## f177 (replace, world workshop_100_s22, 99 things)
Replace site/garage_1/garage/bench/spanner_5 by a use of library part library/products/filter with the same bottom centre (2.87, 6.3, 0.9) m, under the same name.

## f178 (bulk, world workshop_100_s22, 99 things)
Make every thing named leg_<n> or leg under site/garage_1/garage/bench walnut.

## f179 (bulk, world workshop_100_s22, 99 things)
Make every thing named spanner_<n> or spanner under site/garage_1/garage/bench steel.

## f180 (conditional, world workshop_100_s22, 99 things)
Under site/garage_1/garage/shelving/level_2, every thing named oil_can_<n> or oil_can whose bottom is higher than 0.85 m above the ground becomes oak; leave the others.

## f181 (conditional, world workshop_100_s22, 99 things)
Under site/garage_1/garage/tyres, every thing named tyre_<n> or tyre whose bottom is higher than 0.39 m above the ground becomes steel; leave the others.

## f182 (add, world workshop_100_s22, 99 things)
Add a copy of site/garage_1/garage/bench/tool_board/tool_5 named site/garage_1/garage/pallet/tool_new_182, resting on site/garage_1/garage/pallet/carton_1 and touching nothing else.

## f183 (add, world workshop_100_s22, 99 things)
Add a copy of site/garage_1/garage/bench/spanner_10 named site/garage_1/garage/pallet/spanner_new_183, resting on site/garage_1/garage/pallet/carton_2 and touching nothing else.

## f184 (remove, world workshop_100_s22, 99 things)
Remove site/garage_1/garage/bench/tool_board/peg_3 and everything resting on it (directly or on top of those).

## f185 (remove, world workshop_100_s22, 99 things)
Remove site/garage_1/garage/pallet/pallet and everything resting on it (directly or on top of those).
