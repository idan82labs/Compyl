#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Re-scores search on the verifier's query sets with the verifier's own relevance rules
(`verify/search_labels.py`: the assets the verifier judged relevant plus the rule-defined
pool of every relevant asset in the library). Not re-labelled by hand: an asset counts as
relevant when the verifier's label or pool contains it. Queries whose pool is empty (the
library has no answer) are scored separately: right when the reply lists nothing.

    FORMA_ASSET_LIB=... python search_rescore.py --bin target/release/forma-world --out DIR
"""

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "verify"))

import search_labels as sl  # noqa: E402
import search_tools as st  # noqa: E402

BUILDER_QUERIES = None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    lib = os.environ["FORMA_ASSET_LIB"]
    recs = st.records(lib)
    al = st.aliases(recs)
    sys.path.insert(0, HERE)
    import search_sheet
    sets = {
        "builder_60": (search_sheet.QUERIES, sl.B),
        "verifier_60": ([l.strip() for l in open(os.path.join(HERE, "verify", "queries_new.txt"))
                         if l.strip() and not l.startswith("#")], sl.N),
    }
    os.makedirs(a.out, exist_ok=True)
    summary = {}
    for name, (queries, labels) in sets.items():
        rows = st.run_queries(a.bin, queries, os.path.join(a.out, "sq"), al)
        sheet = os.path.join(a.out, f"{name}_results.json")
        json.dump(rows, open(sheet, "w"), indent=1)
        lab = sl.build(labels, sheet, recs, al)
        p1, p5, none_ok, none_n, per = [], [], 0, 0, []
        for r in rows:
            L = lab[str(r["q"])]
            rel = set(L["relevant"]) | set(L["pool"])
            ids = [al[x] for x in r["results"][:5]]
            if not rel:
                none_n += 1
                none_ok += not ids
                per.append({"q": r["q"], "query": r["query"], "answerless": True, "returned": len(ids)})
                continue
            hits = [i in rel for i in ids]
            p1.append(bool(hits and hits[0]))
            p5.append(sum(hits) / len(ids) if ids else 0.0)
            per.append({"q": r["q"], "query": r["query"], "results": r["results"][:5], "hits": hits})
        summary[name] = {"queries": len(rows), "scored": len(p1),
                         "P@1": round(sum(p1) / len(p1), 3), "P@5": round(sum(p5) / len(p5), 3),
                         "answerless": none_n, "answerless_returning_nothing": none_ok}
        json.dump({"summary": summary[name], "per_query": per},
                  open(os.path.join(a.out, f"{name}_score.json"), "w"), indent=1)
    json.dump(summary, open(os.path.join(a.out, "rescore_summary.json"), "w"), indent=1)
    print(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main()
