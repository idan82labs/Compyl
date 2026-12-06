#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Round 2, claim 8: three fresh rooms written by the verifier (bedroom, living room,
classroom), one statement per call through the engine CLI; refusals recorded. The scenes are
then checked by verify_scenes.py.   python rooms_r2.py --bin ... --out DIR"""
import argparse, json, os, re, shutil, subprocess

ROOMS = {
 "bedroom": [
  "room 4x4.5m h=2.7m door=s:1.2",
  "add abo_b0719snksy as bed on floor against wall_n",
  "add ph_classicnightstand_01 as stand_1 on floor against wall_n near bed max=0.3m",
  "add ph_painted_wooden_nightstand as stand_2 on floor against wall_n near bed max=0.3m",
  "add abo_b07374sbfm as lamp_1 on stand_1",
  "add abo_b07374m818 as lamp_2 on stand_2",
  "add ph_gothiccabinet_01 as wardrobe on floor against wall_e",
  "add abo_b075z7hqhy as desk on floor against wall_w",
  "add ph_dining_chair_02 as chair on floor facing desk near desk max=0.4m",
  "add abo_b06xdd4ytd as rug on floor centred",
  "add ph_book_encyclopedia_set_01 as books on desk",
  "add ph_ceramic_vase_02 as vase on desk",
 ],
 "living": [
  "room 5x6m h=2.7m door=e",
  "add abo_b071fmsy5m as sofa on floor against wall_s",
  "add ph_modern_coffee_table_02 as ctable on floor near sofa max=0.5m",
  "add abo_b07124wczy as arm_1 on floor facing ctable near ctable max=0.6m",
  "add abo_b07124wczy as arm_2 on floor facing ctable near ctable max=0.6m",
  "add ph_side_table_01 as side on floor near sofa max=0.3m",
  "add abo_b07374sbfl as floorlamp on floor near sofa max=0.5m",
  "add abo_b075z6ys1z as shelf on floor against wall_n",
  "add gso_crayola_crayons_24_count as item_1 on shelf",
  "add ph_ceramic_vase_04 as item_2 on shelf",
  "add gso_bradshaw_international_11642_7_qt_mp_plastic_bow as bowl on ctable",
  "scatter 3 ph_food_apple_01 inside bowl as fruit seed=3",
  "add ph_potted_plant_04 as plant on side",
 ],
 "classroom": [
  "room 6x7m h=3m door=w:2",
  "add ph_schooldesk_01 as desk on floor against wall_n row=4 spacing=0.3m",
  "add ph_schoolchair_01 as chair_1 on floor facing desk_1 near desk_1 max=0.4m",
  "add ph_schoolchair_01 as chair_2 on floor facing desk_2 near desk_2 max=0.4m",
  "add ph_schoolchair_01 as chair_3 on floor facing desk_3 near desk_3 max=0.4m",
  "add ph_schoolchair_01 as chair_4 on floor facing desk_4 near desk_4 max=0.4m",
  "add ph_metal_office_desk as teacher on floor centred",
  "add ph_standing_chalkboard_01 as board on floor against wall_s",
  "add ph_metal_trash_can as bin on floor against wall_e",
  "add ph_potted_plant_02 as plant on floor against wall_e",
  "add ph_clipboard as clip on teacher",
  "add gso_cole_hardware_mug_classic_blue as mug on teacher",
 ],
}


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--bin", required=True); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    log = []
    for name, stmts in ROOMS.items():
        s = os.path.join(a.out, f"scene_{name}")
        shutil.rmtree(s, ignore_errors=True)
        for t in stmts:
            p = subprocess.run([a.bin, "world", t, "--session", s], capture_output=True, text=True)
            m = re.search(r"ERR (\w+)", p.stdout)
            log.append({"room": name, "text": t, "ok": p.returncode == 0, "err": m.group(1) if m else None,
                        "reply": " | ".join(x.strip() for x in p.stdout.strip().splitlines()[1:3])})
            print(json.dumps(log[-1])[:260], flush=True)
    json.dump(log, open(os.path.join(a.out, "rooms_r2_log.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
