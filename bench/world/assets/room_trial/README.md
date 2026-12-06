# Room trial (T37): engine tools vs Blender Python, same assets

Three briefs in plain words (`office.json`, `kitchen_diner.json`, `workshop.json`, field
`brief`), two arms, one tool-agnostic referee. The lead runs the official trial with fresh
agents; the asset builder only did a dry run of the engine arm (`dryrun/`).

## Arms

| | Engine arm | Blender-Python arm |
|---|---|---|
| Tools | `forma-world world …` and `forma-world ask …` (CLI or MCP), `docs/world/assets.md` §7 as the reference card | a Python with `bpy` (Blender as a module), free to write and run any script |
| Assets | the asset cache folders `models/`, `hdris/`, `materials/`, searched with `ask assets …` | the same folders `models/`, `hdris/`, `materials/` |
| Published metadata | `published_metadata.json` (same file) | `published_metadata.json`: per model the source's name, its category and ours, published dimensions with their axis note, ABO listing dimensions, tags, licence, file path (`fetch.py published`) |
| Engine measurements | the engine's sidecars through `ask`/`world` (the thing under test) | none |
| Not given to either | listing weights, the lock file (it carries listing weights), the verifier's references | same |
| Output | `world save <name>.blend` and `world render <name>.png` | a saved `<name>.blend` and a Cycles render with an HDRI from `hdris/` |
| Budget | same wall-clock limit, same model, same instructions about realism | same |

Conventions both arms are given (the referee relies on them, nothing else):

1. Room surfaces are objects named `floor*`, `wall*`, `ceiling*`; the room is the brief's size
   with the inner floor at z = 0 and walls on its edges (x = ±w/2, y = ±d/2), door openings
   as in the brief (`wall` n/e/s/w, `offset` along the wall from its centre, `width`).
2. Every placed object (or collection instance) is named after its role word in the brief's
   `required` list, with an optional suffix: `desk_1`, `chair_2`, `shelfitem_5`.
3. Metres, Z up, one scene per brief.

## Referee

    FORMA_BLENDER_PY python referee.py --blend office.blend --brief office.json --out office_report.json

Reports, with tolerances fixed in `referee.py` (`TOL`) before any result: penetrations deeper
than 1 mm, floating objects (gap under the lowest points > 3 mm), tipping (centre outside the
contact polygon), objects in the 0.9 m door zone, roles not reachable through a walkway of the
brief's width, role counts below the minimum, and sizes outside the role's range (± 50 %).
`valid` is true only when every list is empty. Validated by `referee_controls.py`: one
positive and seven negative controls, each detected as planted
(`docs/world/evidence/assets/referee/referee_controls.json`).

## Measured per run

Referee report; tool calls; input and output tokens (o200k); wall-clock time; then a blind
picture comparison of the two renders per brief by people who do not know which arm made
which (the lead's protocol).
