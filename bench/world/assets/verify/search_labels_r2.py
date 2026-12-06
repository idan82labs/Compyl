#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Round 2 relevance labels for queries_r2.txt (labelled from rank-shuffled lists).
Same format as search_labels.py: rel = returned aliases judged relevant, pool = rule for every
relevant asset in the library (None = nothing in the library answers the ask).
    python search_labels_r2.py --lib DIR --sheet sheet_r2.json --out labels_r2.json"""
import argparse, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import search_tools as st  # noqa
import search_labels as sl  # noqa

R2 = {
 1: ([], ("box", r"plastic crate")),
 2: ([], ("side_table|tableware", r"console|bowl|dish")),
 3: ([], ("box|basket", r"storage|crate|basket|chest|container|bin")),
 4: (["chair_17", "bench_4", "chair_9", "chair_4"], ("chair|bench|sofa", r".")),
 5: ([], ("ladder|stool", r".")),
 6: (["wall_light_2", "wall_light_3"], ("lamp|wall_light", r".")),
 7: ([], ("basket", r"wicker|basket")),
 8: ([], None),
 9: ([], ("planter", r".")),
 10: ([], ("rack", r".")),
 11: (["chair_17"], ("chair", r"lounge|recliner")),
 12: ([], ("chair", r"arm")),
 13: (["stool_9", "stool_5", "stool_11", "stool_4"], ("stool", r"counter|bar|metal stool 0[13]")),
 14: (["bench_2", "bench_1"], ("bench", r"storage")),
 15: (["cabinet_7", "cabinet_8"], ("cabinet", r"sideboard|buffet")),
 16: (["lamp_2", "lamp_6", "lamp_5", "lamp_9"], ("lamp", r"bedside|table|desk|pipe")),
 17: (["ceiling_light_9", "ceiling_light_11"], ("ceiling_light", r"hanging|pendant|ceiling lamp")),
 18: (["lamp_6", "lamp_2", "lamp_9"], ("lamp", r"table|desk|pipe|bedside")),
 19: (["shelving_4"], ("shelving", r".")),
 20: (["shelving_2", "shelving_4", "shelving_12", "shelving_10", "shelving_7"], ("shelving", r".")),
 21: ([], None),
 22: (["box_19"], ("box", r"chest")),
 23: (["basket_6", "basket_7"], ("basket", r"wicker")),
 24: ([], None),
 25: (["box_13", "box_17"], ("box", r"plastic")),
 26: (["tableware_7", "tableware_20", "tableware_10"], ("tableware", r"bowl")),
 27: (["tableware_16"], ("tableware", r"plate")),
 28: (["baked_food_4", "baked_food_1"], ("baked_food", r"cake")),
 29: (["tableware_3"], ("tableware", r"stacking cups|goblet")),
 30: ([], ("bottle", r"thermos")),
 31: (["bottle_1", "bottle_2"], ("bottle", r"thermos")),
 32: (["produce_8"], ("produce", r"pear")),
 33: (["produce_9"], ("produce", r"pomegranate")),
 34: ([], None),
 35: ([], None),
 36: (["electronics_17"], ("electronics", r"gamepad|controller")),
 37: ([], ("electronics", r"radio|boombox")),
 38: (["electronics_31"], ("electronics", r"camera")),
 39: (["electronics_28", "electronics_18"], ("electronics", r"microscope")),
 40: (["electronics_22", "electronics_8", "electronics_12"], ("electronics", r"cassette|boombox")),
 41: (["hand_tool_17", "hand_tool_22", "hand_tool_3"], ("hand_tool", r"hammer")),
 42: (["hand_tool_8", "hand_tool_20"], ("hand_tool", r"hatchet|axe")),
 43: (["hand_tool_14"], ("hand_tool", r"hacksaw")),
 44: (["garden_tool_7"], ("garden_tool", r"spade")),
 45: ([], None),
 46: ([], None),
 47: (["outdoor_prop_6"], ("outdoor_prop", r"extinguisher")),
 48: (["outdoor_prop_8"], ("outdoor_prop", r"lifebuoy")),
 49: (["outdoor_prop_2", "outdoor_prop_1"], ("outdoor_prop", r"barrier")),
 50: (["street_light_3"], ("street_light", r"street lamp")),
 51: (["figurine_15", "figurine_16"], ("figurine|wall_decor", r"picture frame")),
 52: (["wall_decor_1"], ("wall_decor", r"mirror")),
 53: (["figurine_10", "figurine_6", "figurine_3", "figurine_2", "figurine_8"], ("figurine", r"statue|bust")),
 54: ([], ("figurine", r"horse")),
 55: (["toy_19"], ("toy", r"chess")),
 56: (["toy_17", "toy_1", "toy_18", "toy_22"], ("toy", r"game|sungka|chess")),
 57: (["shoe_2", "shoe_1"], ("shoe", r"gel1140|challenger|gelace|gelblur|geldirt")),
 58: (["shoe_11"], ("shoe", r"boot")),
 59: (["personal_item_4"], ("personal_item", r"hat")),
 60: (["personal_item_16"], ("personal_item", r"suitcase")),
}

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--lib", required=True); ap.add_argument("--sheet", required=True); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    recs = st.records(a.lib); al = st.aliases(recs)
    json.dump(sl.build(R2, a.sheet, recs, al), open(a.out, "w"), indent=1)
