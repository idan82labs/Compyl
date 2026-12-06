"""Agreement between the published GBNF (XGrammar) and the engine's parser on the verifier's
statements. usage: python gbnf_agree.py <harness out jsonl with 'text' and 'parses'> ...
A statement the parser accepts but the grammar rejects cannot be produced under constrained
decoding; one the grammar accepts but the parser rejects is a grammar hole."""
import os, re, sys, json
import xgrammar as xgr
from xgrammar.testing import _is_grammar_accept_string as accepts

R = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "crates", "forma-world")
card = open(os.path.join(R, "src", "lang", "card.rs")).read()
gbnf = re.search(r'GBNF: &str = r#"(.*?)"#;', card, re.S).group(1)
g = xgr.Grammar.from_ebnf(gbnf, root_rule_name="root")
both = pa_only = ga_only = neither = 0
for f in sys.argv[1:]:
    for l in open(f):
        j = json.loads(l)
        t = j["text"]
        if t.strip().startswith("ask "):
            continue
        p = j["parses"]
        a = accepts(g, t)
        if p and a: both += 1
        elif p and not a:
            pa_only += 1; print("parser yes, GBNF no :", t)
        elif a and not p:
            ga_only += 1; print("GBNF yes, parser no :", t)
        else: neither += 1
print(f"both accept {both}; parser only {pa_only}; GBNF only {ga_only}; both reject {neither}")
