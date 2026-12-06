#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Relevance pools for the fresh held-out queries (queries.txt), written from the library
listing (category, name, measured size) after the queries and the search code were frozen
and before the search was run on them. A result is relevant when it is in the pool.
Scored with the same P@1 / P@5 rules as search_rescore.py.

    FORMA_ASSET_LIB=... python pools.py --bin target/release/forma-world --out DIR
"""

import argparse
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "verify"))
import search_tools as st  # noqa: E402


def C(cats, name=r".", ex=None, test=None):
    cr, nr = re.compile(cats), re.compile(name, re.I)
    xr = re.compile(ex, re.I) if ex else None

    def f(r):
        if not cr.fullmatch(r["category"]) or not nr.search(r["name"]):
            return False
        if xr and xr.search(r["name"]):
            return False
        return test is None or test(r)
    return f


def U(*fs):
    return lambda r: any(f(r) for f in fs)


def H(r):
    return r["dims"]["obb"][2]


def L(r):
    return r["dims"]["obb"][0]


SEATS = "chair|sofa|stool|bench|ottoman"
TABLES = "dining_table|coffee_table|side_table|desk"
POOLS = {
    "armchair": C("chair", r"arm ?chair|accent chair|lounge|club|barrel|tufted|upholstered|sascha|cheyanne|ashbury|sloane|hawthorne|revolve|lauren|kristin"),
    "cupboard": C("cabinet|rack", r".", r"drawer$|chest of"),
    "bookcase": C("shelving", r"book|shel|rack"),
    "couch": C("sofa"),
    "end table": U(C("side_table", r".", r"console"), C("dining_table", r"nightstand|night")),
    "bedside table": C("side_table|dining_table|cabinet", r"nightstand|bedside|night", None),
    "kitchen table": C("dining_table", r"dining|wooden table|round wooden|painted wooden table|kitchen"),
    "writing desk": C("desk"),
    "footstool": C("ottoman|stool", r".", None, lambda r: H(r) <= 0.5),
    "bar stool": C("stool", r"bar|metal stool 01|metal stool 03|drafting|swivel|malida|sophia"),
    "floor lamp": C("lamp", r".", None, lambda r: H(r) >= 1.2),
    "pendant light": C("ceiling_light"),
    "candle": C("small_light", r"candle"),
    "flashlight": C("small_light", r"flashlight|torch|searchlight"),
    "frying pan": C("cookware", r"fry|skillet|brass pan"),
    "cooking pot": C("cookware", r"pot"),
    "coffee mug": C("tableware", r"mug"),
    "dinner plate": C("tableware", r"plate"),
    "wine bottle": C("bottle", r"wine"),
    "fruit": C("produce", r"banana|apple|avocado|kiwi|lime|lychee|pear|pomegranate|lemon"),
    "bread": C("baked_food", r"bun|bread|croissant"),
    "kettle": C("appliance|tableware", r"kettle"),
    "radio": C("electronics", r"radio|boombox|transceiver"),
    "camera": C("electronics", r"camera"),
    "alarm clock": None,
    "hammer": C("hand_tool", r"hammer"),
    "screwdriver": C("hand_tool", r"screwdriver"),
    "power drill": C("power_tool", r"drill 01"),
    "shovel": C("garden_tool", r"spade|shovel"),
    "flower pot": C("planter|vase", r"pot|planter|container|cup b4|bowl|flora|garden pot"),
    "houseplant": C("potted_plant", r"potted plant|succulent"),
    "storage crate": C("box", r"crate|container|storage bin"),
    "trash can": C("bin|basket|bag", r"trash|waste"),
    "cushion": C("pillow"),
    "carpet": C("rug"),
    "shoes": C("shoe|packaged_food", r"asics|billfish|mako|boot|shoe"),
    "toy": C("toy"),
    "ball": C("sports", r"ball(?! bat)|football", r"bat"),
    "picture frame": C("wall_decor|figurine", r"picture frame|frame"),
    "statue": C("figurine", r"statue|bust|gnome|elephant|head"),
    "metal stool": C("stool", r"metal"),
    "wooden table": C(TABLES, r"wood|oak|reclaimed|picnic|gallinera|tea table"),
    "glass vase": None,
    "red chair": None,
    "leather armchair": C("chair", r"leather"),
    "round table": C(TABLES, r"round|oval"),
    "something to sit on": C(SEATS, r".", None, None),
    "somewhere to put a lamp": C(TABLES + "|cabinet|shelving", r".", None, lambda r: 0.3 <= H(r) <= 1.2),
    "a chair for a child": C("chair|stool", r"school|child|kid", None),
    "a bed for one person": C("bed", r"single|day bed|old bed frame"),
    "something to carry water": C("bottle|can_bottle|garden_tool|tableware|basket", r"thermos|jerrycan|watering|jug|bucket|bottle gallon"),
    "a container that holds 5 litres": C("can_bottle|box|basket|tableware|bottle|cookware|bin", r"5 litre|jerrycan|bucket|container|crate|storage bin|bowl|pot|jug|gallon",
                                         None, lambda r: max([c["capacity_l"] for c in r["containers"]] or [0]) >= 5),
    "lamp where height>1.2m": C("lamp", r".", None, lambda r: H(r) > 1.2),
    "table where height<0.5m": C(TABLES, r".", None, lambda r: H(r) < 0.5),
    "chair where mass<5kg": C("chair", r".", None, lambda r: r["mass"]["value"] < 5),
    "small box": C("box", r"box|crate|container|bin|chest", None, lambda r: max(r["dims"]["obb"]) <= 0.4),
    "large plant": C("plant|potted_plant", r".", None, lambda r: H(r) >= 1.0),
    "tall cabinet": C("cabinet", r".", None, lambda r: H(r) >= 1.5),
    "low shelf": C("shelving", r".", None, lambda r: H(r) <= 1.2),
    "ceramic bowl": C("tableware|planter", r"bowl", r"plastic|wooden"),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    lib = os.environ["FORMA_ASSET_LIB"]
    recs = st.records(lib)
    al = st.aliases(recs)
    queries = [q.strip() for q in open(os.path.join(HERE, "queries.txt"))
               if q.strip() and not q.startswith("#")]
    assert set(queries) == set(POOLS), set(queries) ^ set(POOLS)
    os.makedirs(a.out, exist_ok=True)
    rows = st.run_queries(a.bin, queries, os.path.join(a.out, "sq"), al)
    p1, p5, per, none_n, none_ok = [], [], [], 0, 0
    for r in rows:
        f = POOLS[r["query"]]
        pool = {i for i, rec in recs.items() if f and f(rec)}
        ids = [al[x] for x in r["results"][:5]]
        if not pool:
            none_n += 1
            none_ok += not ids
            per.append({"q": r["q"], "query": r["query"], "answerless": True, "returned": len(ids)})
            continue
        hits = [i in pool for i in ids]
        p1.append(bool(hits and hits[0]))
        p5.append(sum(hits) / len(ids) if ids else 0.0)
        per.append({"q": r["q"], "query": r["query"], "results": r["results"][:5], "hits": hits,
                    "pool": len(pool)})
    summ = {"queries": len(rows), "scored": len(p1), "P@1": round(sum(p1) / len(p1), 3),
            "P@5": round(sum(p5) / len(p5), 3), "answerless": none_n,
            "answerless_returning_nothing": none_ok}
    json.dump({"summary": summ, "per_query": per}, open(os.path.join(a.out, "fresh_score.json"), "w"),
              indent=1)
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
