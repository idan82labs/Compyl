| class | n | fixed | accepted | wrong_fix | guess_fix | fix_fails | no_fix | correct_refusal | silent_other | guard_passed | bad_intended |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ambiguous | 45 | 0 | 0 | 0 | 0 | 0 | 0 | 45 | 0 | 0 | 0 |
| kinds | 45 | 0 | 0 | 0 | 8 | 0 | 4 | 30 | 3 | 0 | 0 |
| missing | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 40 | 0 | 0 | 0 |
| mixed | 45 | 23 | 6 | 0 | 0 | 0 | 16 | 0 | 0 | 0 | 0 |
| names | 46 | 23 | 0 | 0 | 16 | 0 | 0 | 7 | 0 | 0 | 0 |
| natural | 45 | 7 | 0 | 0 | 0 | 8 | 26 | 4 | 0 | 0 | 0 |
| order | 45 | 35 | 0 | 0 | 0 | 0 | 10 | 0 | 0 | 0 | 0 |
| stale | 45 | 0 | 9 | 0 | 0 | 0 | 0 | 18 | 0 | 18 | 0 |
| typo | 45 | 37 | 1 | 3 | 0 | 0 | 2 | 0 | 2 | 0 | 0 |
| units | 45 | 27 | 0 | 4 | 8 | 0 | 6 | 0 | 0 | 0 | 0 |
| **total** | 446 | 152 | 16 | 7 | 32 | 8 | 64 | 144 | 5 | 18 | 0 |

with inferable intent: 249; fixed+accepted: 168
first error line tokens (o200k): median 30, p90 48, max 55; over 60: 0

## wrong_fix (7)
   typo || set apt_2/kitchen/jar_2 height=90mc || ERR UNIT L1 set: unknown unit 'mc'; try: set apt_2/kitchen/jar_2 height=90m (near: m, mm, mg) || set apt_2/kitchen/jar_2 height=90m
   typo || set apt_1/living/chair_2 height=70xm || ERR UNIT L1 set: unknown unit 'xm'; try: set apt_1/living/chair_2 height=70m (near: m, cm, mm) || set apt_1/living/chair_2 height=70m
   typo || set apt_2/kitchen/jar_3 height=70mc || ERR UNIT L1 set: unknown unit 'mc'; try: set apt_2/kitchen/jar_3 height=70m (near: m, mm, mg) || set apt_2/kitchen/jar_3 height=70m
   units || set apt_2/living/chair_2 yaw=1.57 || ERR UNIT L1 set: yaw needs a angle unit (deg); try: set apt_2/living/chair_2 yaw=1.57deg || set apt_2/living/chair_2 yaw=1.57deg
   units || set apt_1/living/chair_2 yaw=1.57 || ERR UNIT L1 set: yaw needs a angle unit (deg); try: set apt_1/living/chair_2 yaw=1.57deg || set apt_1/living/chair_2 yaw=1.57deg
   units || set apt_2/living/chair_2 yaw=1.57 || ERR UNIT L1 set: yaw needs a angle unit (deg); try: set apt_2/living/chair_2 yaw=1.57deg || set apt_2/living/chair_2 yaw=1.57deg
   units || set apt_3/living/chair_2 yaw=1.57 || ERR UNIT L1 set: yaw needs a angle unit (deg); try: set apt_3/living/chair_2 yaw=1.57deg || set apt_3/living/chair_2 yaw=1.57deg

## guess_fix (32)
   units || set apt_2/living/table height=75kg || ERR DIM L1 set: height takes a length, not a mass (kg); try: set apt_2/living/table height=75cm || set apt_2/living/table height=75cm
   units || set apt_1/living/table height=75kg || ERR DIM L1 set: height takes a length, not a mass (kg); try: set apt_1/living/table height=75cm || set apt_1/living/table height=75cm
   units || set apt_3/living/table height=75kg || ERR DIM L1 set: height takes a length, not a mass (kg); try: set apt_3/living/table height=75cm || set apt_3/living/table height=75cm
   units || set apt_3/living/table height=75kg || ERR DIM L1 set: height takes a length, not a mass (kg); try: set apt_3/living/table height=75cm || set apt_3/living/table height=75cm
   units || set apt_1/living/table height=75kg || ERR DIM L1 set: height takes a length, not a mass (kg); try: set apt_1/living/table height=75cm || set apt_1/living/table height=75cm
   units || set apt_3/living/table height=75kg || ERR DIM L1 set: height takes a length, not a mass (kg); try: set apt_3/living/table height=75cm || set apt_3/living/table height=75cm
   units || set apt_3/living/table height=75kg || ERR DIM L1 set: height takes a length, not a mass (kg); try: set apt_3/living/table height=75cm || set apt_3/living/table height=75cm
   units || set apt_2/living/table height=75kg || ERR DIM L1 set: height takes a length, not a mass (kg); try: set apt_2/living/table height=75cm || set apt_2/living/table height=75cm
   names || drop apt_3/bedroom/lamp || ERR UNKNOWN_NAME L1 drop: no node 'apt_3/bedroom/lamp'; try: drop apt_3/bedroom/lamp_l (near: apt_3/bedroom/lamp_l) || drop apt_3/bedroom/lamp_l
   names || set apt_2/kitchen/table material=oak || ERR UNKNOWN_NAME L1 set: no node 'apt_2/kitchen/table'; try: set lib/table material=oak (near: lib/table, lib/side_table) || set lib/table material=oak
   names || put apt_9/living/table on apt_3/living/table || ERR UNKNOWN_NAME L1 put: no node 'apt_9/living/table'; try: put apt_1/living/table on apt_3/living/table (near: apt_1/living/table) || put apt_1/living/table on apt_3/living/table
   names || drop apt_3/kitchen/stool_7 || ERR UNKNOWN_NAME L1 drop: no node 'apt_3/kitchen/stool_7'; try: drop apt_3/kitchen/stool_1 (near: apt_3/kitchen/stool_1) || drop apt_3/kitchen/stool_1
   names || drop apt_2/living/rug || ERR UNKNOWN_NAME L1 drop: no node 'apt_2/living/rug'; try: drop lib/bag (near: bag) || drop lib/bag
   names || drop apt_1/kitchen/table || ERR UNKNOWN_NAME L1 drop: no node 'apt_1/kitchen/table'; try: drop lib/table (near: lib/table, lib/side_table) || drop lib/table
   names || put apt_2/bedroom/lamp on apt_2/living/table || ERR UNKNOWN_NAME L1 put: no node 'apt_2/bedroom/lamp'; try: put apt_2/bedroom/lamp_l on apt_2/living/table (near: apt_2/bedroom/lamp_l) || put apt_2/bedroom/lamp_l on apt_2/living/table
   names || put apt_2/kitchen/stool_7 on apt_2/living/table || ERR UNKNOWN_NAME L1 put: no node 'apt_2/kitchen/stool_7'; try: put apt_2/kitchen/stool_1 on apt_2/living/table || put apt_2/kitchen/stool_1 on apt_2/living/table
   names || put apt_2/living/book_9 on apt_2/living/table || ERR UNKNOWN_NAME L1 put: no node 'apt_2/living/book_9'; try: put apt_2/living/book_1 on apt_2/living/table (near: apt_2/living/book_1) || put apt_2/living/book_1 on apt_2/living/table
   names || set apt_1/kitchen/jar_8 material=oak || ERR UNKNOWN_NAME L1 set: no node 'apt_1/kitchen/jar_8'; try: set apt_1/kitchen/jar_1 material=oak (near: apt_1/kitchen/jar_1) || set apt_1/kitchen/jar_1 material=oak
   names || set apt_1/living/book_9 material=oak || ERR UNKNOWN_NAME L1 set: no node 'apt_1/living/book_9'; try: set apt_1/living/book_1 material=oak (near: apt_1/living/book_1) || set apt_1/living/book_1 material=oak
   names || set apt_2/kitchen/table material=oak || ERR UNKNOWN_NAME L1 set: no node 'apt_2/kitchen/table'; try: set lib/table material=oak (near: lib/table, lib/side_table) || set lib/table material=oak
   names || drop apt_2/kitchen/stool_7 || ERR UNKNOWN_NAME L1 drop: no node 'apt_2/kitchen/stool_7'; try: drop apt_2/kitchen/stool_1 (near: apt_2/kitchen/stool_1) || drop apt_2/kitchen/stool_1
   names || drop apt_2/living/chair_9 || ERR UNKNOWN_NAME L1 drop: no node 'apt_2/living/chair_9'; try: drop apt_2/living/chair_1 (near: apt_2/living/chair_1) || drop apt_2/living/chair_1
   names || put apt_2/living/book_9 on apt_2/living/table || ERR UNKNOWN_NAME L1 put: no node 'apt_2/living/book_9'; try: put apt_2/living/book_1 on apt_2/living/table (near: apt_2/living/book_1) || put apt_2/living/book_1 on apt_2/living/table
   names || drop apt_1/living/chair_9 || ERR UNKNOWN_NAME L1 drop: no node 'apt_1/living/chair_9'; try: drop apt_1/living/chair_1 (near: apt_1/living/chair_1) || drop apt_1/living/chair_1
   kinds || set apt_1/living/table yaw=90cm || ERR DIM L1 set: yaw takes a angle, not a length (cm); try: set apt_1/living/table yaw=90deg || set apt_1/living/table yaw=90deg
   kinds || set apt_1/living/table yaw=90cm || ERR DIM L1 set: yaw takes a angle, not a length (cm); try: set apt_1/living/table yaw=90deg || set apt_1/living/table yaw=90deg
   kinds || set apt_1/living/table yaw=90cm || ERR DIM L1 set: yaw takes a angle, not a length (cm); try: set apt_1/living/table yaw=90deg || set apt_1/living/table yaw=90deg
   kinds || set apt_3/living/table yaw=90cm || ERR DIM L1 set: yaw takes a angle, not a length (cm); try: set apt_3/living/table yaw=90deg || set apt_3/living/table yaw=90deg
   kinds || set apt_3/living/table yaw=90cm || ERR DIM L1 set: yaw takes a angle, not a length (cm); try: set apt_3/living/table yaw=90deg || set apt_3/living/table yaw=90deg
   kinds || set apt_1/living/table yaw=90cm || ERR DIM L1 set: yaw takes a angle, not a length (cm); try: set apt_1/living/table yaw=90deg || set apt_1/living/table yaw=90deg
   kinds || set apt_3/living/table yaw=90cm || ERR DIM L1 set: yaw takes a angle, not a length (cm); try: set apt_3/living/table yaw=90deg || set apt_3/living/table yaw=90deg
   kinds || set apt_3/living/table yaw=90cm || ERR DIM L1 set: yaw takes a angle, not a length (cm); try: set apt_3/living/table yaw=90deg || set apt_3/living/table yaw=90deg

## silent_other (5)
   typo || set apt_2/kitchen/stool_2 material=bbeech || r1 apt_2/kitchen/stool_2 material wood->bbeech · 18 nodes 0.06ms || 
   typo || set apt_1/living/table material=ssteel || r1 apt_1/living/table material wood->ssteel · 22 nodes 0.07ms || 
   kinds || put apt_2/kitchen on apt_2/living/table || r1 apt_2/kitchen on apt_2/living/table · 211 nodes 0.47ms || 
   kinds || put apt_1/kitchen on apt_1/living/table || r1 apt_1/kitchen on apt_1/living/table · 211 nodes 0.46ms || 
   kinds || put apt_1/kitchen on apt_1/living/table || r1 apt_1/kitchen on apt_1/living/table · 211 nodes 0.45ms || 

## fix_fails (8)
   natural || put apt_2/living/vase on top of apt_2/living/table || ERR SEPARATOR L1 put: 'of' needs '=' before its value; try: put apt_2/living/vase on top of=apt_2/living/table || put apt_2/living/vase on top of=apt_2/living/table
   natural || put apt_2/living/vase on top of apt_2/living/table || ERR SEPARATOR L1 put: 'of' needs '=' before its value; try: put apt_2/living/vase on top of=apt_2/living/table || put apt_2/living/vase on top of=apt_2/living/table
   natural || put apt_3/living/vase on top of apt_3/living/table || ERR SEPARATOR L1 put: 'of' needs '=' before its value; try: put apt_3/living/vase on top of=apt_3/living/table || put apt_3/living/vase on top of=apt_3/living/table
   natural || put apt_2/living/vase on top of apt_2/living/table || ERR SEPARATOR L1 put: 'of' needs '=' before its value; try: put apt_2/living/vase on top of=apt_2/living/table || put apt_2/living/vase on top of=apt_2/living/table
   natural || put apt_3/living/vase on top of apt_3/living/table || ERR SEPARATOR L1 put: 'of' needs '=' before its value; try: put apt_3/living/vase on top of=apt_3/living/table || put apt_3/living/vase on top of=apt_3/living/table
   natural || put apt_1/living/vase on top of apt_1/living/table || ERR SEPARATOR L1 put: 'of' needs '=' before its value; try: put apt_1/living/vase on top of=apt_1/living/table || put apt_1/living/vase on top of=apt_1/living/table
   natural || put apt_2/living/vase on top of apt_2/living/table || ERR SEPARATOR L1 put: 'of' needs '=' before its value; try: put apt_2/living/vase on top of=apt_2/living/table || put apt_2/living/vase on top of=apt_2/living/table
   natural || put apt_1/living/vase on top of apt_1/living/table || ERR SEPARATOR L1 put: 'of' needs '=' before its value; try: put apt_1/living/vase on top of=apt_1/living/table || put apt_1/living/vase on top of=apt_1/living/table

## guard_passed (18)
   stale || @r0 put apt_1/living/vase on apt_1/living/table || r2 apt_1/living/vase on apt_1/living/table · 26 nodes 0.07ms || 
   stale || @r9 set apt_3/living/sofa material=leather || r2 apt_3/living/sofa material fabric->leather · 22 nodes 0.06ms || 
   stale || @r0 put apt_1/living/vase on apt_1/living/table || r2 apt_1/living/vase on apt_1/living/table · 26 nodes 0.06ms || 
   stale || @r9 set apt_2/living/sofa material=leather || r2 apt_2/living/sofa material fabric->leather · 22 nodes 0.08ms || 
   stale || @r0 put apt_2/living/vase on apt_2/living/table || r2 apt_2/living/vase on apt_2/living/table · 26 nodes 0.07ms || 
   stale || @r9 set apt_2/living/sofa material=leather || r2 apt_2/living/sofa material fabric->leather · 22 nodes 0.06ms || 
   stale || @r0 put apt_1/living/vase on apt_1/living/table || r2 apt_1/living/vase on apt_1/living/table · 26 nodes 0.07ms || 
   stale || @r9 set apt_3/living/sofa material=leather || r2 apt_3/living/sofa material fabric->leather · 22 nodes 0.06ms || 
   stale || @r0 put apt_3/living/vase on apt_3/living/table || r2 apt_3/living/vase on apt_3/living/table · 26 nodes 0.07ms || 
   stale || @r9 set apt_3/living/sofa material=leather || r2 apt_3/living/sofa material fabric->leather · 22 nodes 0.06ms || 
   stale || @r0 put apt_2/living/vase on apt_2/living/table || r2 apt_2/living/vase on apt_2/living/table · 26 nodes 0.07ms || 
   stale || @r9 set apt_1/living/sofa material=leather || r2 apt_1/living/sofa material fabric->leather · 22 nodes 0.06ms || 
   stale || @r0 put apt_3/living/vase on apt_3/living/table || r2 apt_3/living/vase on apt_3/living/table · 26 nodes 0.07ms || 
   stale || @r9 set apt_2/living/sofa material=leather || r2 apt_2/living/sofa material fabric->leather · 22 nodes 0.06ms || 
   stale || @r0 put apt_2/living/vase on apt_2/living/table || r2 apt_2/living/vase on apt_2/living/table · 26 nodes 0.09ms || 
   stale || @r9 set apt_2/living/sofa material=leather || r2 apt_2/living/sofa material fabric->leather · 22 nodes 0.08ms || 
   stale || @r0 put apt_1/living/vase on apt_1/living/table || r2 apt_1/living/vase on apt_1/living/table · 26 nodes 0.06ms || 
   stale || @r9 set apt_2/living/sofa material=leather || r2 apt_2/living/sofa material fabric->leather · 22 nodes 0.06ms || 

## bad_intended (0)

## no_fix (64)
   typo || set apt_3/bedroom/nightstand_l material=beeco || ERR VALUE L1 set: no material 'beeco' || 
   typo || set apt_1/living/chair_3 material=beecch || ERR VALUE L1 set: no material 'beecch' || 
   units || set apt_3/kitchen/fridge mass=90 kg || ERR VALUE L1 set: 'kg' needs a value, e.g. kg=<value> || 
   units || set apt_2/kitchen/fridge mass=90 kg || ERR VALUE L1 set: 'kg' needs a value, e.g. kg=<value> || 
   units || set apt_3/kitchen/fridge mass=90 kg || ERR VALUE L1 set: 'kg' needs a value, e.g. kg=<value> || 
   units || set apt_2/kitchen/fridge mass=90 kg || ERR VALUE L1 set: 'kg' needs a value, e.g. kg=<value> || 
   units || set apt_2/kitchen/fridge mass=90 kg || ERR VALUE L1 set: 'kg' needs a value, e.g. kg=<value> || 
   units || set apt_2/kitchen/fridge mass=90 kg || ERR VALUE L1 set: 'kg' needs a value, e.g. kg=<value> || 
   order || drop apt_1/living/vase apt_1/living/chair_1 || ERR PARSE L1 drop: unexpected 'apt_1/living/chair_1' after the statement || 
   order || drop apt_2/living/vase apt_2/living/chair_1 || ERR PARSE L1 drop: unexpected 'apt_2/living/chair_1' after the statement || 
   order || drop apt_2/living/vase apt_2/living/chair_1 || ERR PARSE L1 drop: unexpected 'apt_2/living/chair_1' after the statement || 
   order || drop apt_1/living/vase apt_1/living/chair_1 || ERR PARSE L1 drop: unexpected 'apt_1/living/chair_1' after the statement || 
   order || drop apt_1/living/vase apt_1/living/chair_1 || ERR PARSE L1 drop: unexpected 'apt_1/living/chair_1' after the statement || 
   order || drop apt_2/living/vase apt_2/living/chair_1 || ERR PARSE L1 drop: unexpected 'apt_2/living/chair_1' after the statement || 
   order || drop apt_3/living/vase apt_3/living/chair_1 || ERR PARSE L1 drop: unexpected 'apt_3/living/chair_1' after the statement || 
   order || drop apt_2/living/vase apt_2/living/chair_1 || ERR PARSE L1 drop: unexpected 'apt_2/living/chair_1' after the statement || 
   order || drop apt_3/living/vase apt_3/living/chair_1 || ERR PARSE L1 drop: unexpected 'apt_3/living/chair_1' after the statement || 
   order || drop apt_3/living/vase apt_3/living/chair_1 || ERR PARSE L1 drop: unexpected 'apt_3/living/chair_1' after the statement || 
   kinds || put apt_2/living/vase in apt_2/living/table || ERR VALUE L1 put: apt_2/living/table is a thing; put … on apt_2/living/table || 
   kinds || put apt_3/living/vase in apt_3/living/table || ERR VALUE L1 put: apt_3/living/table is a thing; put … on apt_3/living/table || 
   kinds || put apt_2/living/vase in apt_2/living/table || ERR VALUE L1 put: apt_2/living/table is a thing; put … on apt_2/living/table || 
   kinds || put apt_1/living/vase in apt_1/living/table || ERR VALUE L1 put: apt_1/living/table is a thing; put … on apt_1/living/table || 
   mixed || world set apt_2/living/table material=oak || ERR ORDER L1 world: a statement starts with its verb ('set') || 
   mixed || set apt_3/living/table mass=30kg material=oak gravity=1.62m/s2 || ERR UNKNOWN_KEY L1 set: 'gravity' is a world rule: rule gravity=1.62m/s2 || 
   mixed || set apt_2/living/table mass=30kg material=oak gravity=1.62m/s2 || ERR UNKNOWN_KEY L1 set: 'gravity' is a world rule: rule gravity=1.62m/s2 || 
   mixed || world set apt_1/living/table material=oak || ERR ORDER L1 world: a statement starts with its verb ('set') || 
   mixed || world set apt_1/living/table material=oak || ERR ORDER L1 world: a statement starts with its verb ('set') || 
   mixed || set apt_3/living/table.mass=30 || ERR UNIT L1 set: mass needs a mass unit (kg g) || 
   mixed || set apt_3/living/table.mass=30 || ERR UNIT L1 set: mass needs a mass unit (kg g) || 
   mixed || set apt_3/living/table mass=30kg material=oak gravity=1.62m/s2 || ERR UNKNOWN_KEY L1 set: 'gravity' is a world rule: rule gravity=1.62m/s2 || 
   mixed || set apt_2/living/table mass=30kg material=oak gravity=1.62m/s2 || ERR UNKNOWN_KEY L1 set: 'gravity' is a world rule: rule gravity=1.62m/s2 || 
   mixed || set apt_2/living/table mass=30kg material=oak gravity=1.62m/s2 || ERR UNKNOWN_KEY L1 set: 'gravity' is a world rule: rule gravity=1.62m/s2 || 
   mixed || set apt_3/living/table mass=30kg material=oak gravity=1.62m/s2 || ERR UNKNOWN_KEY L1 set: 'gravity' is a world rule: rule gravity=1.62m/s2 || 
   mixed || world set apt_1/living/table material=oak || ERR ORDER L1 world: a statement starts with its verb ('set') || 
   mixed || world set apt_1/living/table material=oak || ERR ORDER L1 world: a statement starts with its verb ('set') || 
   mixed || set apt_1/living/table.mass=30 || ERR UNIT L1 set: mass needs a mass unit (kg g) || 
   mixed || set apt_3/living/table.mass=30 || ERR UNIT L1 set: mass needs a mass unit (kg g) || 
   mixed || set apt_1/living/table.mass=30 || ERR UNIT L1 set: mass needs a mass unit (kg g) || 
   natural || set apt_1/living/table height = 80 cm || ERR VALUE L1 set: 'cm' needs a value, e.g. cm=<value> || 
   natural || set apt_3/living/table material to oak || ERR SEPARATOR L1 set: 'material' needs '=' before its value || 
   natural || move apt_2/living/vase onto apt_2/living/table || WORLD r0 || 
   natural || move apt_1/living/vase onto apt_1/living/table || WORLD r0 || 
   natural || please drop apt_1/living/vase || ERR ORDER L1 please: a statement starts with its verb ('drop') || 
   natural || set apt_1/living/table material to oak || ERR SEPARATOR L1 set: 'material' needs '=' before its value || 
   natural || set apt_2/living/table material to oak || ERR SEPARATOR L1 set: 'material' needs '=' before its value || 
   natural || set apt_3/living/table height = 80 cm || ERR VALUE L1 set: 'cm' needs a value, e.g. cm=<value> || 
   natural || move apt_1/living/vase onto apt_1/living/table || WORLD r0 || 
   natural || set apt_1/living/table height = 80 cm || ERR VALUE L1 set: 'cm' needs a value, e.g. cm=<value> || 
   natural || set apt_2/living/table material to oak || ERR SEPARATOR L1 set: 'material' needs '=' before its value || 
   natural || please drop apt_3/living/vase || ERR ORDER L1 please: a statement starts with its verb ('drop') || 
   natural || set apt_2/living/table height = 80 cm || ERR VALUE L1 set: 'cm' needs a value, e.g. cm=<value> || 
   natural || move apt_3/living/vase onto apt_3/living/table || WORLD r0 || 
   natural || set apt_1/living/table height to 80cm || ERR SEPARATOR L1 set: 'height' needs '=' before its value || 
   natural || set apt_1/living/table material to oak || ERR SEPARATOR L1 set: 'material' needs '=' before its value || 
   natural || set apt_2/living/table height to 80cm || ERR SEPARATOR L1 set: 'height' needs '=' before its value || 
   natural || please drop apt_2/living/vase || ERR ORDER L1 please: a statement starts with its verb ('drop') || 
   natural || set apt_3/living/table height to 80cm || ERR SEPARATOR L1 set: 'height' needs '=' before its value || 
   natural || move apt_2/living/vase onto apt_2/living/table || WORLD r0 || 
   natural || move apt_1/living/vase onto apt_1/living/table || WORLD r0 || 
   natural || set apt_2/living/table height = 80 cm || ERR VALUE L1 set: 'cm' needs a value, e.g. cm=<value> || 
   natural || set apt_1/living/table height = 80 cm || ERR VALUE L1 set: 'cm' needs a value, e.g. cm=<value> || 
   natural || set apt_2/living/table height to 80cm || ERR SEPARATOR L1 set: 'height' needs '=' before its value || 
   natural || move apt_2/living/vase onto apt_2/living/table || WORLD r0 || 
   natural || set apt_3/living/table material to oak || ERR SEPARATOR L1 set: 'material' needs '=' before its value || 
