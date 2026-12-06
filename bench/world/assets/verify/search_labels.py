#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verifier's relevance labels for claim 7 (labelled from rank-shuffled lists, see
search_tools.py blind). `rel` = aliases among the returned results judged relevant (the
right kind of object for the ask; scale errors are judged elsewhere, not here).
`pool` = (category regex, name regex[, name exclude]) selecting every relevant asset in
the library, for recall; hard filters of the query are applied to the pool too. An empty
pool means the library has nothing that answers the ask.

    python search_labels.py --lib DIR --out labels_builder.json labels_new.json
"""
import argparse, json, os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import search_tools as st  # noqa

B = {  # builder's 60 queries
 1: (["chair_1"], ("chair", r"office|swivel")),
 2: (["chair_6", "chair_9", "chair_8", "chair_13"], ("chair", r"arm ?chair")),
 3: (["chair_20", "chair_14", "chair_21"], ("chair", r"dining|painted wooden chair|woodenchair|gallinera")),
 4: (["stool_6", "stool_1"], ("stool", r"bar")),
 5: (["sofa_2", "sofa_13", "sofa_9", "sofa_10", "sofa_3"], ("sofa", r".")),
 6: (["sofa_6", "sofa_11", "sofa_7", "sofa_4"], ("sofa", r".")),
 7: (["ottoman_3", "ottoman_2", "ottoman_1", "ottoman_5"], ("ottoman", r".", r"chair")),
 8: (["bench_3", "bench_4", "bench_1", "bench_5", "bench_2"], ("bench", r".")),
 9: (["bed_6", "bed_8", "bed_7", "bed_3", "bed_1"], ("bed", r".")),
 10: (["dining_table_15", "dining_table_13", "dining_table_9", "dining_table_12", "dining_table_11"], ("dining_table", r".", r"coffee")),
 11: (["coffee_table_6", "coffee_table_3", "coffee_table_7", "coffee_table_4", "coffee_table_2"], ("coffee_table|dining_table", r"coffee|tea table|woodentable_01")),
 12: (["side_table_5", "side_table_8", "side_table_7"], ("side_table", r".", r"console")),
 13: (["desk_7", "desk_4", "desk_1"], ("desk", r".")),
 14: (["shelving_1", "shelving_5", "shelving_3", "shelving_2", "shelving_7"], ("shelving", r"book|shel")),
 15: (["shelving_2", "shelving_7", "shelving_4", "shelving_12", "shelving_3"], ("shelving", r".")),
 16: (["cabinet_11", "cabinet_6", "cabinet_18"], ("cabinet", r"drawer|dresser|commode|chest")),
 17: (["cart_1"], ("cart", r"coffee|kitchen")),
 18: (["lamp_4", "lamp_7"], ("lamp", r"standing|floor")),
 19: (["lamp_1", "lamp_6", "lamp_2", "lamp_3", "lamp_9"], ("lamp", r"desk|table|pipe")),
 20: (["ceiling_light_7", "ceiling_light_5", "ceiling_light_4", "ceiling_light_6", "ceiling_light_11"], ("ceiling_light", r".")),
 21: (["wall_light_1", "wall_light_3", "wall_light_2"], ("wall_light", r".")),
 22: (["small_light_1", "small_light_15", "small_light_2"], ("small_light", r"candle")),
 23: (["small_light_5", "small_light_16", "small_light_4"], ("small_light", r"lantern")),
 24: (["cookware_7", "cookware_9", "cookware_6"], ("cookware", r"pot")),
 25: (["cookware_5"], ("cookware", r"fry|brass pan|skillet")),
 26: (["tableware_11", "tableware_1"], ("tableware", r"mug")),
 27: (["tableware_7"], ("tableware", r"bowl")),
 28: (["tableware_16", "tableware_14"], ("tableware", r"plate|saucer|dish")),
 29: ([], ("tableware", r"tea set")),
 30: (["bottle_3"], ("bottle", r"wine")),
 31: (["produce_8", "produce_9", "produce_3", "produce_5", "produce_6"], ("produce", r"apple|banana|kiwi|lime|lemon|lychee|pear|pomegranate|avocado")),
 32: (["produce_2"], ("produce", r"apple")),
 33: (["baked_food_3", "baked_food_2"], ("baked_food", r"bun|bread|croissant")),
 34: ([], None),
 35: (["appliance_8"], ("appliance", r"kettle")),
 36: (["electronics_8", "electronics_29"], ("electronics", r"radio|boombox")),
 37: (["electronics_26", "electronics_25"], ("electronics", r"television")),
 38: (["electronics_10", "electronics_31"], ("electronics", r"camera")),
 39: (["clock_2", "clock_1", "wall_decor_10", "wall_decor_11"], ("clock|wall_decor|floor_clock", r"clock")),
 40: (["hand_tool_22", "hand_tool_17", "hand_tool_3"], ("hand_tool", r"hammer")),
 41: (["hand_tool_15", "hand_tool_16", "hand_tool_5"], ("hand_tool", r"screwdriver")),
 42: (["hand_tool_1", "hand_tool_12", "hand_tool_2"], ("hand_tool", r"wrench")),
 43: (["power_tool_2", "power_tool_3", "power_tool_1"], ("power_tool", r"drill")),
 44: (["workshop_2"], ("workshop", r"toolbox")),
 45: (["ladder_3", "ladder_1", "ladder_2"], ("ladder", r".")),
 46: (["garden_tool_9"], ("garden_tool", r"watering")),
 47: (["planter_13", "planter_2", "planter_15", "planter_3", "planter_4"], ("planter|vase", r"plant|pot|flower")),
 48: (["potted_plant_7", "potted_plant_6", "potted_plant_4", "potted_plant_5", "potted_plant_3"], ("potted_plant", r".")),
 49: (["vase_12", "vase_6", "vase_13", "vase_11", "vase_5"], ("vase", r"vase")),
 50: (["basket_2", "basket_1", "basket_7", "basket_4", "basket_5"], ("basket", r"basket")),
 51: (["box_21", "box_22", "box_20", "box_14"], ("box", r"crate", r"plastic")),
 52: (["barrel_3", "barrel_2", "barrel_4", "barrel_5", "barrel_1"], ("barrel", r".")),
 53: (["bin_1"], ("bin|basket", r"trash|waste")),
 54: (["book_1"], ("book", r"book|encyclopedia")),
 55: (["stationery_7"], ("stationery", r"notebook|notepad")),
 56: (["toy_13", "toy_3", "toy_8", "toy_5", "toy_7"], ("toy", r".")),
 57: (["toy_17", "toy_16", "toy_22", "toy_18", "toy_1"], ("toy", r"game|board|chess|dart")),
 58: (["sports_2", "sports_1", "sports_4", "sports_5"], ("sports", r"ball(?! bat)|football", r"bat")),
 59: (["shoe_8", "shoe_9", "shoe_2", "shoe_1", "shoe_11"], ("shoe|packaged_food", r"asics|shoe|boot|billfish|mako|slip on")),
 60: (["rug_2", "rug_3", "rug_4", "rug_1"], ("rug", r".")),
}
N = {  # verifier's 60 new queries
 1: ([], ("stool", r"wooden stool 02")),
 2: ([], ("chair", r"dining|painted wooden|school|monobloc|green chair|woodenchair|gallinera")),
 3: (["bench_5"], ("sofa|bench", r"loveseat|bench|sofa 01|sofa 02")),
 4: (["lamp_4", "lamp_6", "lamp_2", "lamp_9"], ("lamp", r".")),
 5: (["side_table_8", "side_table_3", "side_table_4"], ("side_table", r"nightstand|bedside")),
 6: (["sofa_12", "sofa_3", "sofa_11", "sofa_2", "sofa_10"], ("sofa", r".")),
 7: (["shelving_9", "shelving_8", "shelving_7", "shelving_11", "shelving_12"], ("shelving", r"book|shel")),
 8: (["cabinet_12"], ("cabinet", r"wardrobe|armoire|gothic cabinet")),
 9: (["cabinet_2", "cabinet_11", "cabinet_18"], ("cabinet", r"chest of|drawer|dresser", r"kolva")),
 10: (["tableware_1", "tableware_11"], ("tableware", r"mug")),
 11: (["cookware_9"], ("cookware", r"enamel|saucepan")),
 12: (["cookware_1"], ("cookware", r"baking|cake pan|bundt")),
 13: ([], ("tableware", r"goblet")),
 14: (["utensil_1"], ("utensil", r"cutting")),
 15: (["utensil_2"], ("utensil", r"spoon")),
 16: (["produce_1"], ("produce", r"banana")),
 17: (["produce_6"], ("produce", r"lime|lemon")),
 18: (["produce_12", "produce_11"], ("produce", r"onion|potato|ginger")),
 19: (["electronics_15"], ("electronics", r"laptop")),
 20: (["electronics_3"], ("electronics", r"keyboard")),
 21: (["electronics_4", "electronics_2"], ("electronics", r"speaker")),
 22: (["electronics_6", "electronics_1"], ("electronics", r"router")),
 23: ([], ("electronics", r"phone")),
 24: (["appliance_5", "appliance_3", "appliance_2"], ("appliance", r"fan")),
 25: (["appliance_9"], ("appliance", r"microwave")),
 26: (["outdoor_prop_6"], ("outdoor_prop", r"extinguisher")),
 27: (["hand_tool_7", "hand_tool_14"], ("hand_tool", r"saw")),
 28: (["hand_tool_18", "hand_tool_13"], ("hand_tool", r"pliers")),
 29: (["hand_tool_19", "hand_tool_20", "hand_tool_8", "hand_tool_21"], ("hand_tool", r"axe|hatchet")),
 30: (["garden_tool_8"], ("garden_tool", r"spade|trowel|shovel")),
 31: (["garden_tool_10", "garden_tool_5"], ("garden_tool", r"broom")),
 32: (["basket_9", "basket_8"], ("basket", r"bucket")),
 33: (["box_11"], ("box", r"cardboard")),
 34: (["box_10", "box_12"], ("box", r"ammo|cheese|chest|lunch|pencil case")),
 35: (["potted_plant_1", "potted_plant_7", "potted_plant_2", "potted_plant_3"], ("potted_plant", r".")),
 36: (["potted_plant_1", "potted_plant_2", "potted_plant_3", "potted_plant_4"], ("potted_plant", r"succulent|iceplant|leipoldtia|othonna")),
 37: (["wall_decor_4", "wall_decor_5", "wall_decor_6", "wall_decor_8", "wall_decor_7"], ("wall_decor|figurine", r"picture frame")),
 38: (["wall_decor_1", "wall_decor_2", "wall_decor_3", "wall_decor_9"], ("wall_decor", r"mirror")),
 39: (["pillow_2", "pillow_3", "pillow_1", "pillow_4"], ("pillow", r".")),
 40: (["shoe_6", "shoe_2", "shoe_9", "shoe_1", "shoe_8"], ("shoe", r"asics")),
 41: (["shoe_11"], ("shoe", r"boot")),
 42: ([], None),
 43: (["toy_13", "toy_9"], ("toy", r"lego|blocks")),
 44: (["instrument_1"], ("instrument", r".")),
 45: (["sports_5", "sports_4"], ("sports", r"^football|dirty football")),
 46: (["chair_5"], ("chair", r"wood")),
 47: (["dining_table_11", "dining_table_9", "dining_table_14"], ("dining_table", r".", r"coffee")),
 48: (["desk_3", "desk_8", "desk_5", "desk_2"], ("desk", r".")),
 49: (["lamp_5", "lamp_9", "lamp_3", "lamp_6", "lamp_2"], ("lamp", r".")),
 50: (["tableware_7"], ("tableware", r"bowl")),
 51: (["chair_22"], ("chair", r".")),
 52: (["stool_10", "stool_8", "stool_14", "stool_13"], ("stool", r".")),
 53: (["box_17", "basket_8", "box_14", "box_13", "basket_9"], ("box|basket|bin|barrel|planter", r".")),
 54: (["stool_9", "stool_11", "stool_10"], ("stool", r"metal")),
 55: (["sofa_8"], ("sofa", r"leather")),
 56: ([], ("vase", r"glass")),
 57: (["bench_4"], ("bench", r"street|outdoor|picnic")),
 58: (["street_light_4", "street_light_3"], ("street_light", r"street")),
 59: ([], ("outdoor_prop", r"cone")),
 60: (["tableware_11"], ("tableware", r"mug")),
}


def build(labels, sheet, recs, al):
    rows = {r["q"]: r for r in json.load(open(sheet))}
    out = {}
    for q, (rel, pool) in labels.items():
        ids = []
        if pool:
            crx, nrx = re.compile(pool[0]), re.compile(pool[1], re.I)
            nex = re.compile(pool[2], re.I) if len(pool) > 2 else None
            for i, r in recs.items():
                if crx.fullmatch(r["category"]) and nrx.search(r["name"]) and not (nex and nex.search(r["name"])):
                    if all(st.ok(st.FIELD[f](r), op, v) for f, op, v in st.filters(rows[q]["query"])):
                        ids.append(i)
        relids = [al[x] for x in rel]
        out[str(q)] = {"relevant": relids, "pool": sorted(set(ids) | set(relids))}
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--lib", required=True)
    ap.add_argument("--sheets", nargs=2, required=True)
    ap.add_argument("--out", nargs=2, required=True)
    a = ap.parse_args()
    recs = st.records(a.lib)
    al = st.aliases(recs)
    for lab, sheet, out in ((B, a.sheets[0], a.out[0]), (N, a.sheets[1], a.out[1])):
        json.dump(build(lab, sheet, recs, al), open(out, "w"), indent=1)
