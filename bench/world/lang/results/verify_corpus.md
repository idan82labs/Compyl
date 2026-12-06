| class | n | fixed | accepted | wrong_fix | guess_fix | fix_fails | no_fix | correct_refusal | silent_other | guard_passed | bad_intended |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ambiguous | 45 | 0 | 0 | 0 | 0 | 0 | 0 | 45 | 0 | 0 | 0 |
| kinds | 45 | 4 | 0 | 0 | 0 | 0 | 0 | 41 | 0 | 0 | 0 |
| missing | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 40 | 0 | 0 | 0 |
| mixed | 45 | 39 | 6 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| names | 46 | 23 | 0 | 0 | 0 | 0 | 0 | 23 | 0 | 0 | 0 |
| natural | 45 | 41 | 0 | 0 | 0 | 0 | 0 | 4 | 0 | 0 | 0 |
| order | 45 | 45 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| stale | 45 | 0 | 9 | 0 | 0 | 0 | 0 | 36 | 0 | 0 | 0 |
| typo | 45 | 38 | 1 | 0 | 0 | 0 | 6 | 0 | 0 | 0 | 0 |
| units | 45 | 37 | 0 | 0 | 0 | 0 | 0 | 8 | 0 | 0 | 0 |
| **total** | 446 | 227 | 16 | 0 | 0 | 0 | 6 | 197 | 0 | 0 | 0 |

with inferable intent: 249; fixed+accepted: 243
first error line tokens (o200k): median 33, p90 49, max 56; over 60: 0

## wrong_fix (0)

## guess_fix (0)

## silent_other (0)

## fix_fails (0)

## guard_passed (0)

## bad_intended (0)

## no_fix (6)
   typo || set apt_2/kitchen/jar_2 height=90mc || ERR UNIT L1 set: unknown unit 'mc' (near: m, mm, mg) || 
   typo || set apt_1/living/chair_2 height=70xm || ERR UNIT L1 set: unknown unit 'xm' (near: m, cm, mm) || 
   typo || set apt_2/kitchen/jar_3 height=70mc || ERR UNIT L1 set: unknown unit 'mc' (near: m, mm, mg) || 
   typo || set apt_2/bedroom/nightstand_r height=70cmm || ERR UNIT L1 set: unknown unit 'cmm' (near: cm, mm) || 
   typo || set apt_1/bedroom/lamp_r height=75cmm || ERR UNIT L1 set: unknown unit 'cmm' (near: cm, mm) || 
   typo || set apt_3/living/chair_3 height=75cn || ERR UNIT L1 set: unknown unit 'cn' (near: cm, in, N) || 
