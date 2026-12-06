CARD: o200k_base 900, cl100k_base 902
GBNF: o200k_base 1160, cl100k_base 1157
EBNF: o200k_base 632, cl100k_base 629

COMMON (23 statements)
| statement | o200k | cl100k |
|---|---:|---:|
| `set table height=75cm` | 6 | 6 |
| `set kitchen/table material=oak` | 6 | 6 |
| `set cup mass=350g` | 6 | 6 |
| `set lamp pos=(1,2,0)m` | 10 | 10 |
| `set chair_3 yaw=90deg` | 8 | 8 |
| `set table height~normal(740mm,15mm)` | 12 | 12 |
| `set kitchen/chair_* material=oak` | 8 | 8 |
| `set chairs where material=pine material=oak` | 9 | 9 |
| `put cup on table` | 4 | 4 |
| `put vase on kitchen/shelf` | 6 | 6 |
| `put crate in garage` | 4 | 4 |
| `put sofa against wall_n` | 5 | 5 |
| `put lamp beside bed gap=5cm` | 8 | 8 |
| `drop kitchen/chair_3` | 6 | 6 |
| `drop things on table` | 4 | 4 |
| `make kitchen/table : table` | 5 | 5 |
| `make kitchen/island : island oak` | 7 | 7 |
| `make garage/crate : crate` | 6 | 6 |
| `pattern chair around table count=6` | 7 | 7 |
| `rule gravity=1.62m/s2` | 9 | 9 |
| `@r41 set table height=75cm` | 9 | 9 |
| `make kitchen/chair_5 : like chair_1` | 11 | 11 |
| `make garage/box 40x30x20cm` | 11 | 11 |
max: {'o200k_base': 12, 'cl100k_base': 12}

BULK (6 statements)
| statement | o200k | cl100k |
|---|---:|---:|
| `make shelf/books : books count=40 varied seed=7` | 12 | 12 |
| `pattern bolt grid 4 x 3 step=50mm` | 12 | 12 |
| `make garage/box : box 40cm x 30cm x 20cm` | 17 | 17 |
| `set rooms where stem=kitchen and area>=12m2 floor=tile` | 15 | 15 |
| `make each/island : island for each rooms where stem=kitchen and area>=12m2` | 19 | 19 |
| `set table height~normal(740mm,15mm) material~choice(oak,beech)` | 21 | 21 |
max: {'o200k_base': 21, 'cl100k_base': 21}

GATES (o200k_base): card 900 <= 900: True; common over 12: none
