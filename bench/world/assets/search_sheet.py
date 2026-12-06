#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Test T37 search: 60 fixed queries through the agent surface (``forma-world ask``); the
top-5 results go to a sheet for the lead to label (relevant / not relevant). The engine's
author does not grade its own search. Also measures reply size in the engine's budget
unit (its conservative estimate) and, when ``tiktoken`` is installed, in o200k tokens.

    python search_sheet.py --bin target/release/forma-world --out DIR
"""

import argparse
import csv
import json
import os
import re
import subprocess


def est(s):
    """Same conservative estimate as catalog::tokens in the engine."""
    t, i = 0, 0
    while i < len(s):
        c = s[i]
        j = i + 1
        if c.isascii() and c.isalpha():
            while j < len(s) and s[j].isascii() and s[j].isalpha():
                j += 1
            t += -(-(j - i) // 5)
        elif c.isdigit():
            while j < len(s) and s[j].isdigit():
                j += 1
            t += -(-(j - i) // 3)
        elif not (c.isspace() and j < len(s) and s[j].isascii() and s[j].isalpha()):
            t += 1
        i = j
    return t

QUERIES = [
    '"office chair" where height<1.2m and mass<20kg', "armchair", "dining chair", "bar stool",
    "sofa where length>2m", "small sofa where length<1.8m", "ottoman", "bench",
    "bed", "dining table where height>0.7m", "coffee table", "side table where height<0.6m",
    "desk where length>1.4m", "bookcase where height>1.5m", "shelf where has=shelf",
    "cabinet with drawers", "kitchen cart", "floor lamp where height>1.2m", "desk lamp",
    "ceiling light", "wall sconce", "candle", "lantern", "cooking pot", "frying pan",
    "mug", "bowl where capacity>0.5l", "plate", "teapot", "wine bottle", "fruit", "apple",
    "bread", "cereal box", "kettle", "radio", "television", "camera", "clock",
    "hammer", "screwdriver", "wrench", "drill", "toolbox", "ladder", "watering can",
    "flower pot", "potted plant", "vase where height>0.3m", "basket", "wooden crate",
    "barrel", "trash can", "book", "notebook", "toy where size<0.2m", "board game",
    "ball", "shoe", "rug",
]

# Plain-language needs read as tests on measured affordances (assets::afford); labelled by
# the lead like the main sheet.
FUNCTIONAL = [
    "something a child can sit on", "something an adult can sit on", "somewhere to lie down",
    "holds 2 litres", "holds 300 ml", "a basket that holds 300 ml", "fits under a 0.7 m desk",
    "a stool that fits under a 0.75 m counter", "something to put a lamp on",
    "something I can carry with one hand that holds 0.5 l", "something one person can carry",
    "a box that fits under a 0.4 m bed",
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--functional", action="store_true",
                    help="run the 12 plain-language need queries instead of the 60")
    a = ap.parse_args()
    queries = FUNCTIONAL if a.functional else QUERIES
    tag = "functional_" if a.functional else ""
    os.makedirs(a.out, exist_ok=True)
    try:
        import tiktoken
        enc = tiktoken.get_encoding("o200k_base")
    except Exception:  # tokenizer not available: only the budget unit is reported
        enc = None
    assert len(QUERIES) == 60, len(QUERIES)
    rows, sizes = [], []
    for qi, q in enumerate(queries):
        p = subprocess.run([a.bin, "ask", f"assets {q}", "--session", os.path.join(a.out, "s")],
                           capture_output=True, text=True)
        lines = p.stdout.rstrip("\n").splitlines()
        body = lines[1:]  # drop the tool header
        text = "\n".join(body)
        budget_units = sum(est(" " + l.strip()) + 1 for l in body)
        o200k = len(enc.encode(text)) if enc else None
        sizes.append({"query": q, "budget_units": budget_units, "o200k": o200k,
                      "lines": len(body)})
        results = [l.strip() for l in body[1:]]
        for rank in range(5):
            line = results[rank] if rank < len(results) else ""
            rows.append({"q": qi + 1, "query": q, "rank": rank + 1,
                         "asset": line.split(" ")[0] if line else "", "line": line,
                         "relevant (lead: y/n)": ""})
    with open(os.path.join(a.out, f"{tag}search_sheet.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    summary = {
        "queries": len(queries),
        "empty_results": sum(1 for s in sizes if s["lines"] <= 1),
        "max_budget_units": max(s["budget_units"] for s in sizes),
        "mean_budget_units": round(sum(s["budget_units"] for s in sizes) / len(sizes), 1),
        "max_o200k": max((s["o200k"] or 0) for s in sizes) if enc else None,
        "mean_o200k": round(sum(s["o200k"] for s in sizes) / len(sizes), 1) if enc else None,
        "over_120_budget_units": sum(s["budget_units"] > 120 for s in sizes),
        "over_120_o200k": sum((s["o200k"] or 0) > 120 for s in sizes) if enc else None,
        "o200k_above_estimate": sum((s["o200k"] or 0) > s["budget_units"] for s in sizes)
        if enc else None,
        "sizes": sizes,
    }
    json.dump(summary, open(os.path.join(a.out, f"{tag}search_summary.json"), "w"), indent=1)
    print(json.dumps({k: v for k, v in summary.items() if k != "sizes"}, indent=1))


if __name__ == "__main__":
    main()
