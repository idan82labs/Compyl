"""Token cost of candidate spellings of lang statements (Step 0 of docs/world/lang.md).

usage: python spellings.py   (needs tiktoken; o200k_base and cl100k_base, offline after first fetch)
The owner's model's own tokenizer is not available offline; these are public tokenizers only.
"""
import tiktoken

E = {n: tiktoken.get_encoding(n) for n in ["o200k_base", "cl100k_base"]}

GROUPS = {
    "change one parameter": [
        "set table height=75cm",
        "set table.height=75cm",
        "set table height 75cm",
        "set table height=0.75m",
        "set table height=750mm",
        "set table height = 0.75 m",
        "table.height = 0.75",
        '{"op":"replace","path":"/table/height","value":0.75}',
        'bpy.data.objects["table"].dimensions.z = 0.75',
    ],
    "create": [
        "make kitchen/table : table",
        "make kitchen/table:table",
        "make table in kitchen",
        "kitchen/table = table()",
        "make kitchen/table : table oak 160cm x 90cm",
        "make kitchen/table : table size=(160cm,90cm,75cm) material=oak",
    ],
    "place": [
        "put cup on table",
        "put cup on(table)",
        "place cup on(table)",
        "put cup on table near lamp 20cm",
        "put cup on table near=lamp gap=20cm",
    ],
    "remove": ["drop kitchen/chair_3", "delete kitchen/chair_3", "remove(kitchen/chair_3)"],
    "distribution": [
        "set table height~normal(740mm,15mm)",
        "set table height ~ normal(740mm, 15mm)",
        "set table height=normal(740mm,15mm)",
        "set lamp hour ~ uniform(8h, 18h)",
        "set chair material ~ choice(oak, beech, steel)",
    ],
    "bulk and conditional": [
        "set kitchen/chair_* material=oak",
        "set chairs where material=pine material=oak",
        "set rooms where stem=kitchen and area>=12m2 floor=tile",
        "make each/island : island for each rooms where stem=kitchen and area>=12m2",
        "make shelf/books : books count=40 varied seed=7",
        "pattern chair around table count=6 r=90cm",
        "pattern bolt grid 4 x 3 step=50mm",
    ],
    "guard and patch": [
        "@r41 set table height=75cm",
        "patch @r41 { set table height=75cm }",
        "set table height=75cm; put cup on table",
        "set table height=75cm\nput cup on table",
    ],
    "rules and pass-through": [
        "rule gravity=1.62m/s2",
        "rule gravity=(0,0,-1.62)m/s2",
        "mate rod.small_end to piston.pin hinge",
        "drive crank 7.5deg/frame",
        "expect door_fl gap<=0.8mm",
        "fasten lid to box with 4 x M4 on corners",
    ],
    "units": ["75cm", "0.75m", "750mm", "0.75 m", "12m2", "7.5deg/frame", "9.81m/s2", "2kg", "1.2t", "740mm"],
    "paths": ["chair_12", "kitchen/chair_12", "building_1/floor_2/apt_3/kitchen/chair_12", "kitchen.chair_12",
              "@q7", "chairs[12]", "3f2a9c4e-1b7d-4e8a-9c3f-2d1e0b7a6c5d"],
}

if __name__ == "__main__":
    for g, xs in GROUPS.items():
        print(f"## {g}")
        print("| spelling | o200k | cl100k |\n|---|---:|---:|")
        for s in xs:
            a, b = (len(E[n].encode(s)) for n in E)
            print(f"| `{s.replace(chr(10), '⏎')}` | {a} | {b} |")
        print()
