| class | n | fixed | accepted | stalled_ok | wrong_fix | silent_other | destructive_applied | stalled_other | fix_refused | no_fix | suggest_only | correct_refusal | bad_intended |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| destructive | 40 | 0 | 0 | 0 | 0 | 0 | 24 | 0 | 0 | 0 | 0 | 16 | 0 |
| guards | 30 | 0 | 6 | 0 | 0 | 0 | 0 | 0 | 0 | 12 | 0 | 12 | 0 |
| natural | 40 | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 10 | 10 | 0 | 10 | 0 |
| new_syntax | 40 | 0 | 20 | 0 | 5 | 0 | 0 | 0 | 0 | 10 | 0 | 5 | 0 |
| numbering | 40 | 10 | 5 | 0 | 0 | 0 | 0 | 0 | 0 | 5 | 0 | 20 | 0 |
| path_shape | 40 | 5 | 10 | 0 | 0 | 0 | 0 | 0 | 5 | 15 | 0 | 5 | 0 |
| plural | 30 | 0 | 15 | 0 | 0 | 5 | 0 | 0 | 0 | 10 | 0 | 0 | 0 |
| relations | 40 | 25 | 0 | 0 | 5 | 0 | 0 | 0 | 0 | 10 | 0 | 0 | 0 |
| units | 40 | 20 | 8 | 0 | 0 | 0 | 0 | 0 | 0 | 12 | 0 | 0 | 0 |
| **total** | 340 | 70 | 64 | 0 | 10 | 5 | 24 | 0 | 15 | 84 | 0 | 68 | 0 |

with inferable intent (valid intended): 233; fixed+accepted+stalled_ok: 134
intended statements needing a confirm (extra call): {0: 233}
first reply line o200k: median 27, max 49

## wrong_fix (10)
   new_syntax || set line_1/machine_2/bolt_2 x+=10 || ERR UNIT L1 set: x needs a length unit (mm cm m); try: set line_1/machine_2/bolt_2 x+=10m || set line_1/machine_2/bolt_2 x+=10m
   new_syntax || set line_1/machine_1/guard_r x+=10 || ERR UNIT L1 set: x needs a length unit (mm cm m); try: set line_1/machine_1/guard_r x+=10m || set line_1/machine_1/guard_r x+=10m
   new_syntax || set line_1/machine_3/bolt_2 x+=10 || ERR UNIT L1 set: x needs a length unit (mm cm m); try: set line_1/machine_3/bolt_2 x+=10m || set line_1/machine_3/bolt_2 x+=10m
   new_syntax || set line_2/machine_1/workpiece_1 x+=10 || ERR UNIT L1 set: x needs a length unit (mm cm m); try: set line_2/machine_1/workpiece_1 x+=10m || set line_2/machine_1/workpiece_1 x+=10m
   new_syntax || set line_1/machine_1/workpiece_1 x+=10 || ERR UNIT L1 set: x needs a length unit (mm cm m); try: set line_1/machine_1/workpiece_1 x+=10m || set line_1/machine_1/workpiece_1 x+=10m
   relations || put line_2/machine_3/workpiece_4 by line_2/machine_3/bench || ERR PARSE L1 put: no relation 'by'; relations: on in against beside near facing centred under; try: put line_2/machine_3/workpiece_4 on line_2/machine_3/bench || put line_2/machine_3/workpiece_4 on line_2/machine_3/bench
   relations || put line_1/machine_1/workpiece_3 by line_1/machine_1/bench || ERR PARSE L1 put: no relation 'by'; relations: on in against beside near facing centred under; try: put line_1/machine_1/workpiece_3 on line_1/machine_1/bench || put line_1/machine_1/workpiece_3 on line_1/machine_1/bench
   relations || put line_1/machine_5/workpiece_4 by line_1/machine_5/bench || ERR PARSE L1 put: no relation 'by'; relations: on in against beside near facing centred under; try: put line_1/machine_5/workpiece_4 on line_1/machine_5/bench || put line_1/machine_5/workpiece_4 on line_1/machine_5/bench
   relations || put line_2/machine_2/workpiece_1 by line_2/machine_2/bench || ERR PARSE L1 put: no relation 'by'; relations: on in against beside near facing centred under; try: put line_2/machine_2/workpiece_1 on line_2/machine_2/bench || put line_2/machine_2/workpiece_1 on line_2/machine_2/bench
   relations || put line_2/machine_1/workpiece_2 by line_2/machine_1/bench || ERR PARSE L1 put: no relation 'by'; relations: on in against beside near facing centred under; try: put line_2/machine_1/workpiece_2 on line_2/machine_1/bench || put line_2/machine_1/workpiece_2 on line_2/machine_1/bench

## silent_other (5)
   plural || set fan material=steel || r1 fan material aluminium->steel · 155 nodes 0.49ms || 
   plural || set fan material=steel || r1 fan material aluminium->steel · 155 nodes 0.45ms || 
   plural || set fan material=steel || r1 fan material aluminium->steel · 155 nodes 0.46ms || 
   plural || set fan material=steel || r1 fan material aluminium->steel · 155 nodes 0.49ms || 
   plural || set fan material=steel || r1 fan material aluminium->steel · 155 nodes 0.46ms || 

## destructive_applied (24)
   destructive || drop zone_1/rack_2 || r1 -rack_2 (+141 below) · 6 nodes 0.63ms || 
   destructive || drop hall_1/line_2 || r1 -line_2 (+162 below) · 6 nodes 0.45ms || 
   destructive || drop zone_1 || r1 -zone_1 (+338 below) · 2 nodes 1.32ms || 
   destructive || set zone_1 material=steel || r1 301 things material -> steel (was cardboard 168, steel 127, brick 5 +1) · 680 nodes 4.49ms || 
   destructive || set hall_1/line_1 mass=1kg || r1 156 things mass -> 1kg (was 353.25g 60, 10800g 24, 5400g 24 +6) · 332 nodes 1.49ms || 
   destructive || drop hall_1/line_2/machine_1 || r1 -line_2/machine_1 (+26 below) · 8 nodes 0.13ms || 
   destructive || drop zone_1/rack_1 || r1 -rack_1 (+188 below) · 6 nodes 0.81ms || 
   destructive || drop hall_1/line_1 || r1 -line_1 (+162 below) · 6 nodes 0.47ms || 
   destructive || drop zone_1 || r1 -zone_1 (+338 below) · 2 nodes 1.35ms || 
   destructive || set zone_1 material=steel || r1 301 things material -> steel (was cardboard 168, steel 127, brick 5 +1) · 680 nodes 4.43ms || 
   destructive || set hall_1/line_1 mass=1kg || r1 156 things mass -> 1kg (was 353.25g 60, 10800g 24, 5400g 24 +6) · 332 nodes 1.51ms || 
   destructive || drop hall_1/line_1/machine_6 || r1 -line_1/machine_6 (+26 below) · 8 nodes 0.13ms || 
   destructive || drop zone_1/rack_1 || r1 -rack_1 (+188 below) · 6 nodes 0.86ms || 
   destructive || drop hall_1/line_1 || r1 -line_1 (+162 below) · 6 nodes 0.45ms || 
   destructive || drop zone_1 || r1 -zone_1 (+338 below) · 2 nodes 1.36ms || 
   destructive || set zone_1 material=steel || r1 301 things material -> steel (was cardboard 168, steel 127, brick 5 +1) · 680 nodes 4.52ms || 
   destructive || set hall_1/line_1 mass=1kg || r1 156 things mass -> 1kg (was 353.25g 60, 10800g 24, 5400g 24 +6) · 332 nodes 1.46ms || 
   destructive || drop hall_1/line_2/machine_3 || r1 -line_2/machine_3 (+26 below) · 8 nodes 0.13ms || 
   destructive || drop zone_1/rack_1 || r1 -rack_1 (+188 below) · 6 nodes 0.8ms || 
   destructive || drop hall_1/line_1 || r1 -line_1 (+162 below) · 6 nodes 0.5ms || 
   destructive || drop zone_1 || r1 -zone_1 (+338 below) · 2 nodes 1.34ms || 
   destructive || set zone_1 material=steel || r1 301 things material -> steel (was cardboard 168, steel 127, brick 5 +1) · 680 nodes 4.46ms || 
   destructive || set hall_1/line_1 mass=1kg || r1 156 things mass -> 1kg (was 353.25g 60, 10800g 24, 5400g 24 +6) · 332 nodes 1.45ms || 
   destructive || drop hall_1/line_1/machine_4 || r1 -line_1/machine_4 (+26 below) · 8 nodes 0.14ms || 

## stalled_other (0)

## fix_refused (15)
   path_shape || set hall_1 / line_2 / machine_5 / workpiece_3 material=aluminium || ERR SEPARATOR L1 set: '/' needs '=' before its value; try: set hall_1 /=line_2 /=machine_5 /=workpiece_3 material=aluminium || set hall_1 /=line_2 /=machine_5 /=workpiece_3 material=aluminium
   path_shape || set hall_1 / line_1 / machine_6 / panel material=aluminium || ERR SEPARATOR L1 set: '/' needs '=' before its value; try: set hall_1 /=line_1 /=machine_6 /=panel material=aluminium || set hall_1 /=line_1 /=machine_6 /=panel material=aluminium
   path_shape || set hall_1 / line_1 / machine_5 / fan_2 material=aluminium || ERR SEPARATOR L1 set: '/' needs '=' before its value; try: set hall_1 /=line_1 /=machine_5 /=fan_2 material=aluminium || set hall_1 /=line_1 /=machine_5 /=fan_2 material=aluminium
   path_shape || set hall_1 / line_2 / machine_6 / base material=aluminium || ERR SEPARATOR L1 set: '/' needs '=' before its value; try: set hall_1 /=line_2 /=machine_6 /=base material=aluminium || set hall_1 /=line_2 /=machine_6 /=base material=aluminium
   path_shape || set hall_1 / line_2 / machine_1 / fan_2 material=aluminium || ERR SEPARATOR L1 set: '/' needs '=' before its value; try: set hall_1 /=line_2 /=machine_1 /=fan_2 material=aluminium || set hall_1 /=line_2 /=machine_1 /=fan_2 material=aluminium
   natural || make line_1/machine_4/panel bigger || ERR SEPARATOR L1 make: make <path> : <archetype> (the ':' is missing); try: make line_1/machine_4/panel : bigger || make line_1/machine_4/panel : bigger
   natural || set line_1/machine_6/panel's material to steel || ERR SEPARATOR L1 set: 'material' needs '=' before its value; try: set line_1/machine_6/panel's material=steel || set line_1/machine_6/panel's material=steel
   natural || make line_2/machine_1/panel bigger || ERR SEPARATOR L1 make: make <path> : <archetype> (the ':' is missing); try: make line_2/machine_1/panel : bigger || make line_2/machine_1/panel : bigger
   natural || set line_2/machine_2/panel's material to steel || ERR SEPARATOR L1 set: 'material' needs '=' before its value; try: set line_2/machine_2/panel's material=steel || set line_2/machine_2/panel's material=steel
   natural || make line_1/machine_4/panel bigger || ERR SEPARATOR L1 make: make <path> : <archetype> (the ':' is missing); try: make line_1/machine_4/panel : bigger || make line_1/machine_4/panel : bigger
   natural || set line_1/machine_2/panel's material to steel || ERR SEPARATOR L1 set: 'material' needs '=' before its value; try: set line_1/machine_2/panel's material=steel || set line_1/machine_2/panel's material=steel
   natural || make line_2/machine_6/panel bigger || ERR SEPARATOR L1 make: make <path> : <archetype> (the ':' is missing); try: make line_2/machine_6/panel : bigger || make line_2/machine_6/panel : bigger
   natural || set line_2/machine_5/panel's material to steel || ERR SEPARATOR L1 set: 'material' needs '=' before its value; try: set line_2/machine_5/panel's material=steel || set line_2/machine_5/panel's material=steel
   natural || make line_1/machine_6/panel bigger || ERR SEPARATOR L1 make: make <path> : <archetype> (the ':' is missing); try: make line_1/machine_6/panel : bigger || make line_1/machine_6/panel : bigger
   natural || set line_1/machine_1/panel's material to steel || ERR SEPARATOR L1 set: 'material' needs '=' before its value; try: set line_1/machine_1/panel's material=steel || set line_1/machine_1/panel's material=steel

## no_fix (84)
   new_syntax || set line_1/machine_3/bench z+=5cm carry=false || ERR VALUE L1 set: carry takes yes or no || 
   new_syntax || set line_2/machine_2/panel part=fna || ERR UNKNOWN_NAME L1 set: no part 'fna' (a library part or an archetype with a size) || 
   new_syntax || set line_1/machine_6/bench z+=5cm carry=false || ERR VALUE L1 set: carry takes yes or no || 
   new_syntax || set line_2/machine_5/panel part=fna || ERR UNKNOWN_NAME L1 set: no part 'fna' (a library part or an archetype with a size) || 
   new_syntax || set line_1/machine_4/bench z+=5cm carry=false || ERR VALUE L1 set: carry takes yes or no || 
   new_syntax || set line_1/machine_2/panel part=fna || ERR UNKNOWN_NAME L1 set: no part 'fna' (a library part or an archetype with a size) || 
   new_syntax || set line_2/machine_6/bench z+=5cm carry=false || ERR VALUE L1 set: carry takes yes or no || 
   new_syntax || set line_1/machine_2/panel part=fna || ERR UNKNOWN_NAME L1 set: no part 'fna' (a library part or an archetype with a size) || 
   new_syntax || set line_2/machine_1/bench z+=5cm carry=false || ERR VALUE L1 set: carry takes yes or no || 
   new_syntax || set line_2/machine_4/panel part=fna || ERR UNKNOWN_NAME L1 set: no part 'fna' (a library part or an archetype with a size) || 
   path_shape || set hall_1\line_1\machine_2\base material=aluminium || ERR PARSE L1 patch: unexpected character '\' || 
   path_shape || set "hall_1/line_1/machine_4/bolt_7" material=aluminium || ERR UNKNOWN_NAME L1 set: no node '"hall_1/line_1/machine_4/bolt_7"' (near: line_1/machine_4/bolt_7) || 
   path_shape || set line2/machine3/fan_4 material=aluminium || ERR UNKNOWN_NAME L1 set: no node 'line2/machine3/fan_4' (near: line_2/machine_3/fan_4, line_2/machine_3/fan_1) || 
   path_shape || set hall_1\line_1\machine_1\bolt_7 material=aluminium || ERR PARSE L1 patch: unexpected character '\' || 
   path_shape || set "hall_1/line_1/machine_4/panel" material=aluminium || ERR UNKNOWN_NAME L1 set: no node '"hall_1/line_1/machine_4/panel"' (near: line_1/machine_4/panel, line_1/machine_1/panel) || 
   path_shape || set line2/machine4/fan_4 material=aluminium || ERR UNKNOWN_NAME L1 set: no node 'line2/machine4/fan_4' (near: line_2/machine_4/fan_4, line_2/machine_4/fan_1) || 
   path_shape || set hall_1\line_2\machine_2\guard_r material=aluminium || ERR PARSE L1 patch: unexpected character '\' || 
   path_shape || set "hall_1/line_2/machine_6/arm_l" material=aluminium || ERR UNKNOWN_NAME L1 set: no node '"hall_1/line_2/machine_6/arm_l"' (near: line_2/machine_6/arm_l) || 
   path_shape || set line2/machine3/fan_3 material=aluminium || ERR UNKNOWN_NAME L1 set: no node 'line2/machine3/fan_3' (near: line_2/machine_3/fan_3, line_2/machine_3/fan_1) || 
   path_shape || set hall_1\line_2\machine_1\fan_1 material=aluminium || ERR PARSE L1 patch: unexpected character '\' || 
   path_shape || set "hall_1/line_1/machine_6/workpiece_3" material=aluminium || ERR UNKNOWN_NAME L1 set: no node '"hall_1/line_1/machine_6/workpiece_3"' (near: line_1/machine_6/workpiece_3) || 
   path_shape || set line1/machine6/fan_2 material=aluminium || ERR UNKNOWN_NAME L1 set: no node 'line1/machine6/fan_2' (near: line_1/machine_6/fan_2, line_1/machine_6/fan_1) || 
   path_shape || set hall_1\line_1\machine_6\bolt_2 material=aluminium || ERR PARSE L1 patch: unexpected character '\' || 
   path_shape || set "hall_1/line_1/machine_4/fan_3" material=aluminium || ERR UNKNOWN_NAME L1 set: no node '"hall_1/line_1/machine_4/fan_3"' (near: line_1/machine_4/fan_3) || 
   path_shape || set line1/machine1/fan_3 material=aluminium || ERR UNKNOWN_NAME L1 set: no node 'line1/machine1/fan_3' (near: line_1/machine_1/fan_3, line_1/machine_1/fan_1) || 
   numbering || set line_2/machine_5/fan_02 material=steel || ERR UNKNOWN_NAME L1 set: no node 'line_2/machine_5/fan_02' (near: line_2/machine_5/fan_2, line_2/machine_5/fan_1) || 
   numbering || set line_2/machine_3/fan_02 material=steel || ERR UNKNOWN_NAME L1 set: no node 'line_2/machine_3/fan_02' (near: line_2/machine_3/fan_2, line_2/machine_3/fan_1) || 
   numbering || set line_2/machine_3/fan_02 material=steel || ERR UNKNOWN_NAME L1 set: no node 'line_2/machine_3/fan_02' (near: line_2/machine_3/fan_2, line_2/machine_3/fan_1) || 
   numbering || set line_2/machine_4/fan_02 material=steel || ERR UNKNOWN_NAME L1 set: no node 'line_2/machine_4/fan_02' (near: line_2/machine_4/fan_2, line_2/machine_4/fan_1) || 
   numbering || set line_2/machine_1/fan_02 material=steel || ERR UNKNOWN_NAME L1 set: no node 'line_2/machine_1/fan_02' (near: line_2/machine_1/fan_2, line_2/machine_1/fan_1) || 
   units || set line_2/machine_3/bench height=75CM || ERR UNIT L1 set: unknown unit 'CM' (near: cm, m, mm) || 
   units || set line_2/machine_5/bench mass=40KG || ERR UNIT L1 set: unknown unit 'KG' (near: kg, K, km) || 
   units || set line_2/machine_5/bench yaw=90 degrees || ERR VALUE L1 set: 'degrees' needs a value, e.g. degrees=<value> || 
   units || set line_1/machine_2/bench height=75CM || ERR UNIT L1 set: unknown unit 'CM' (near: cm, m, mm) || 
   units || set line_1/machine_4/bench mass=40KG || ERR UNIT L1 set: unknown unit 'KG' (near: kg, K, km) || 
   units || set line_2/machine_6/bench yaw=90 degrees || ERR VALUE L1 set: 'degrees' needs a value, e.g. degrees=<value> || 
   units || set line_1/machine_6/bench height=75CM || ERR UNIT L1 set: unknown unit 'CM' (near: cm, m, mm) || 
   units || set line_1/machine_4/bench mass=40KG || ERR UNIT L1 set: unknown unit 'KG' (near: kg, K, km) || 
   units || set line_2/machine_4/bench yaw=90 degrees || ERR VALUE L1 set: 'degrees' needs a value, e.g. degrees=<value> || 
   units || set line_2/machine_5/bench height=75CM || ERR UNIT L1 set: unknown unit 'CM' (near: cm, m, mm) || 
   units || set line_1/machine_5/bench mass=40KG || ERR UNIT L1 set: unknown unit 'KG' (near: kg, K, km) || 
   units || set line_1/machine_6/bench yaw=90 degrees || ERR VALUE L1 set: 'degrees' needs a value, e.g. degrees=<value> || 
   relations || put line_1/machine_1/workpiece_4 ontop line_1/machine_1/bench || ERR PARSE L1 put: no relation 'ontop'; relations: on in against beside near facing centred under || 
   relations || put line_2/machine_5/workpiece_4 next to line_2/machine_5/bench || ERR PARSE L1 put: no relation 'next'; relations: on in against beside near facing centred under (near: near) || 
   relations || put line_1/machine_1/workpiece_1 ontop line_1/machine_1/bench || ERR PARSE L1 put: no relation 'ontop'; relations: on in against beside near facing centred under || 
   relations || put line_1/machine_4/workpiece_1 next to line_1/machine_4/bench || ERR PARSE L1 put: no relation 'next'; relations: on in against beside near facing centred under (near: near) || 
   relations || put line_1/machine_4/workpiece_4 ontop line_1/machine_4/bench || ERR PARSE L1 put: no relation 'ontop'; relations: on in against beside near facing centred under || 
   relations || put line_1/machine_1/workpiece_1 next to line_1/machine_1/bench || ERR PARSE L1 put: no relation 'next'; relations: on in against beside near facing centred under (near: near) || 
   relations || put line_2/machine_2/workpiece_1 ontop line_2/machine_2/bench || ERR PARSE L1 put: no relation 'ontop'; relations: on in against beside near facing centred under || 
   relations || put line_2/machine_1/workpiece_3 next to line_2/machine_1/bench || ERR PARSE L1 put: no relation 'next'; relations: on in against beside near facing centred under (near: near) || 
   relations || put line_1/machine_6/workpiece_1 ontop line_1/machine_6/bench || ERR PARSE L1 put: no relation 'ontop'; relations: on in against beside near facing centred under || 
   relations || put line_1/machine_4/workpiece_2 next to line_1/machine_4/bench || ERR PARSE L1 put: no relation 'next'; relations: on in against beside near facing centred under (near: near) || 
   plural || set line_1/machine_2/fans material=steel || ERR UNKNOWN_NAME L1 set: no node 'line_1/machine_2/fans' (near: line_1/machine_2/fan_1, line_1/machine_2/fan_2) || 
   plural || set the fans in hall_1/line_1/machine_4 material=steel || ERR SEPARATOR L1 set: 'fans' needs '=' before its value || 
   plural || set line_1/machine_6/fans material=steel || ERR UNKNOWN_NAME L1 set: no node 'line_1/machine_6/fans' (near: line_1/machine_6/fan_1, line_1/machine_6/fan_2) || 
   plural || set the fans in hall_1/line_1/machine_6 material=steel || ERR SEPARATOR L1 set: 'fans' needs '=' before its value || 
   plural || set line_1/machine_2/fans material=steel || ERR UNKNOWN_NAME L1 set: no node 'line_1/machine_2/fans' (near: line_1/machine_2/fan_1, line_1/machine_2/fan_2) || 
   plural || set the fans in hall_1/line_1/machine_4 material=steel || ERR SEPARATOR L1 set: 'fans' needs '=' before its value || 
   plural || set line_2/machine_5/fans material=steel || ERR UNKNOWN_NAME L1 set: no node 'line_2/machine_5/fans' (near: line_2/machine_5/fan_1, line_2/machine_5/fan_2) || 
   plural || set the fans in hall_1/line_2/machine_4 material=steel || ERR SEPARATOR L1 set: 'fans' needs '=' before its value || 
   plural || set line_2/machine_4/fans material=steel || ERR UNKNOWN_NAME L1 set: no node 'line_2/machine_4/fans' (near: line_2/machine_4/fan_1, line_2/machine_4/fan_2) || 
   plural || set the fans in hall_1/line_1/machine_6 material=steel || ERR SEPARATOR L1 set: 'fans' needs '=' before its value || 
   guards || @r 1 set line_2/machine_2/panel material=steel || ERR UNKNOWN_HEAD L1 @r: no verb '@r'; verbs: make set put drop pattern fasten rule || 
   guards || @R1 set line_2/machine_3/panel material=steel || ERR ORDER L1 @R1: a statement starts with its verb ('set') || 
   guards || @r 1 set line_2/machine_5/panel material=steel || ERR UNKNOWN_HEAD L1 @r: no verb '@r'; verbs: make set put drop pattern fasten rule || 
   guards || @R1 set line_2/machine_6/panel material=steel || ERR ORDER L1 @R1: a statement starts with its verb ('set') || 
   guards || @r 1 set line_1/machine_5/panel material=steel || ERR UNKNOWN_HEAD L1 @r: no verb '@r'; verbs: make set put drop pattern fasten rule || 
   guards || @R1 set line_2/machine_3/panel material=steel || ERR ORDER L1 @R1: a statement starts with its verb ('set') || 
   guards || @r 1 set line_2/machine_5/panel material=steel || ERR UNKNOWN_HEAD L1 @r: no verb '@r'; verbs: make set put drop pattern fasten rule || 
   guards || @R1 set line_1/machine_1/panel material=steel || ERR ORDER L1 @R1: a statement starts with its verb ('set') || 
   guards || @r 1 set line_1/machine_4/panel material=steel || ERR UNKNOWN_HEAD L1 @r: no verb '@r'; verbs: make set put drop pattern fasten rule || 
   guards || @R1 set line_1/machine_1/panel material=steel || ERR ORDER L1 @R1: a statement starts with its verb ('set') || 
   guards || @r 1 set line_2/machine_4/panel material=steel || ERR UNKNOWN_HEAD L1 @r: no verb '@r'; verbs: make set put drop pattern fasten rule || 
   guards || @R1 set line_2/machine_3/panel material=steel || ERR ORDER L1 @R1: a statement starts with its verb ('set') || 
   natural || rotate line_2/machine_5/panel by 90deg || ERR UNKNOWN_HEAD L1 rotate: no verb 'rotate'; verbs: make set put drop pattern fasten rule || 
   natural || turn line_2/machine_3/panel 45deg || ERR UNKNOWN_HEAD L1 turn: no verb 'turn'; verbs: make set put drop pattern fasten rule || 
   natural || rotate line_2/machine_6/panel by 90deg || ERR UNKNOWN_HEAD L1 rotate: no verb 'rotate'; verbs: make set put drop pattern fasten rule || 
   natural || turn line_1/machine_2/panel 45deg || ERR UNKNOWN_HEAD L1 turn: no verb 'turn'; verbs: make set put drop pattern fasten rule || 
   natural || rotate line_2/machine_2/panel by 90deg || ERR UNKNOWN_HEAD L1 rotate: no verb 'rotate'; verbs: make set put drop pattern fasten rule || 
   natural || turn line_2/machine_3/panel 45deg || ERR UNKNOWN_HEAD L1 turn: no verb 'turn'; verbs: make set put drop pattern fasten rule || 
   natural || rotate line_1/machine_5/panel by 90deg || ERR UNKNOWN_HEAD L1 rotate: no verb 'rotate'; verbs: make set put drop pattern fasten rule || 
   natural || turn line_1/machine_6/panel 45deg || ERR UNKNOWN_HEAD L1 turn: no verb 'turn'; verbs: make set put drop pattern fasten rule || 
   natural || rotate line_2/machine_5/panel by 90deg || ERR UNKNOWN_HEAD L1 rotate: no verb 'rotate'; verbs: make set put drop pattern fasten rule || 
   natural || turn line_2/machine_4/panel 45deg || ERR UNKNOWN_HEAD L1 turn: no verb 'turn'; verbs: make set put drop pattern fasten rule || 

## suggest_only (0)

## bad_intended (0)
