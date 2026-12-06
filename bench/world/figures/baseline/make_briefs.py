#!/usr/bin/env python3
"""Write the eight person briefs for the Blender-agent baseline from the T35 samples.

    python3 make_briefs.py <anthropometry.csv> > briefs.md

The first eight rows of the engine's T35 anthropometry table (seeds 1000-1007) give the
requested targets; each brief states them in plain words, once for a Blender agent with
Python only and once for one that may use the MPFB add-on. The same file is the input of
the engine run (`world make person_k : person <statement>`), so both sides get the same ask.
"""
import csv
import sys

rows = list(csv.DictReader(open(sys.argv[1])))[:8]
print("# Figures baseline: eight people for a Blender agent\n")
print("Each person is one task. Deliver `person_<k>.blend` containing one skinned mesh driven by "
      "one armature (metres, Z up, facing -Y, standing on z = 0). Measured afterwards by "
      "`bench/world/figures/check_blend.py` (stature, mass estimate, rig validity, deformation).\n")
print("Variant A: Blender with Python only (no add-ons). Variant B: the MPFB add-on may be used.\n")
for k, r in enumerate(rows):
    sex = "man" if r["sex"] == "m" else "woman"
    f = lambda c: float(r[c])
    print(f"## person_{k}\n")
    print(f"An adult {sex}, about 30 years old: stature {f('stature_req'):.3f} m, body mass "
          f"{f('mass_req'):.1f} kg, shoulder (biacromial) breadth {100 * f('shoulders_req'):.1f} cm, "
          f"standing hip breadth {100 * f('hips_req'):.1f} cm, crotch height {100 * f('legs_req'):.1f} cm, "
          f"upper-arm (acromion-radiale) length {100 * f('arms_req'):.1f} cm, foot length "
          f"{100 * f('feet_req'):.1f} cm. Rigged for walking: spine, neck, head, arms with hands "
          f"and five fingers, legs with feet and toes; every vertex weighted; joint limits "
          f"anatomical. Neutral standing pose, arms relaxed. Dressed (slice 2): t-shirt, "
          f"trousers and sneakers over underwear and socks, cloth not passing through skin in "
          f"the standard poses; {'short' if sex == 'man' else 'long'} hair; eyes with iris and "
          f"cornea, teeth and tongue; the face posable to neutral, smile, blink and jaw open "
          f"(one keyframe each, named by timeline markers).\n")
    print(f"Engine statement: `world make person_{k} : person {'male' if r['sex'] == 'm' else 'female'} "
          f"vary=1 seed={r['seed']} wearing \"t-shirt, trousers, sneakers\" "
          f"hair={'short' if r['sex'] == 'm' else 'long'}`\n")
