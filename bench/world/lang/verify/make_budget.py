"""Jobs for the reply-budget check: single-node and bulk edits with notable consequences,
random budgets 20-330. Writes jobs/d_budget.jsonl. Deterministic (seed 7)."""
import json, os, random
r = random.Random(7)
A = ["apt_1", "apt_2", "apt_3"]
T = ["living/table", "living/sofa", "living/wall_shelf", "kitchen/counter", "kitchen/fridge", "bedroom/bed", "living/bookcase", "living/chair_1"]
E = []
for i in range(300):
    a = r.choice(A); t = f"{a}/{r.choice(T)}"
    e = r.choice([
        f"set {t} height={r.choice([40, 75, 150, 250])}cm",
        f"set {t} material={r.choice(['oak', 'steel', 'glass'])}",
        f"set {t} pos=({r.uniform(0, 5):.2f},{r.uniform(0, 5):.2f},0)m",
        f"drop {t}",
        f"set {t} scale={r.choice([0.5, 2, 3])}",
        f"set things in {a} material=steel",
        f"set things where stem=book z=3m",
        f"set chairs scale=3",
        f"drop things on {a}/kitchen/counter",
        f"rule gravity=(0,{r.choice([9.81, -9.81])},0)m/s2",
        f"set {t} mass=1kg",
    ])
    E.append({"id": f"b{i:03d}", "world": "apt150", "text": f"{e} budget={r.randint(20, 330)}"})
os.makedirs(os.path.join(os.path.dirname(__file__), "jobs"), exist_ok=True)
with open(os.path.join(os.path.dirname(__file__), "jobs", "d_budget.jsonl"), "w") as f:
    for j in E:
        f.write(json.dumps(j) + "\n")
print(len(E))
