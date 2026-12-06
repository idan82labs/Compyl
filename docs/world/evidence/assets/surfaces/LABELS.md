# Usable-surface labels: convention (written before labelling)

Every library asset of a furniture category (chair, sofa, stool, bench, ottoman, cabinet,
shelving, rack, dining_table, coffee_table, side_table, desk, bed, cart), drawn from four
sides by `surface_labels.py render`, captioned with id only. Per asset the labeller writes:

* `seat` — 1 when a person can sit on it (a seat cushion or seat board 0.3–0.7 m up on
  chairs, sofas, stools, benches, ottomans); 0 otherwise.
* `top` — 1 when its highest part (other than a backrest, arm or headboard) has a flat area
  a small object (a cup, a lamp) can stand on: table tops, cabinet tops, shelf tops, stool
  seats with no back count as tops. Beds: the mattress counts as the top.
* `levels` — further heights below the top, reachable from outside without opening a door
  or drawer, where an object can be put: open shelves, a desk's open under-shelf, a
  cart's lower deck. Closed compartments behind doors and drawers do not count.
* `compartments` — the number of separate open places at those levels (a level split by
  dividers into three cubbies counts 3).
* Unsure cases get `confidence: low` and a note.
