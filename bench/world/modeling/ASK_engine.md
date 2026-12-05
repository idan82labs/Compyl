# The ask (identical for every entrant)

Model and animate a **cutaway inline four-cylinder, four-stroke engine** (single overhead camshaft,
two valves per cylinder) as a manufacturer's display model: dense, detailed, and with every moving
part moving correctly.

Moving parts that must exist and move: crankshaft (with counterweights and a flywheel), 4
connecting rods, 4 pistons (with ring grooves and wrist pins), camshaft with 8 lobes, 8 poppet
valves with springs and retainers, and a timing drive (two sprockets/pulleys and a belt or chain;
the belt may be static, the sprockets must turn). Static parts: a cutaway block (so the pistons and
crank are visible), a cutaway head, oil pan, and fasteners (bolts with heads) wherever a real
engine has them. Firing order 1-3-4-2.

Real-world size and plausible dimensions (for example bore 80 mm, stroke 80–90 mm, rod length
130–150 mm; you choose and declare them). Metres, Z up, crankshaft axis along X, cylinders
vertical, the engine resting on z = 0.

**Motion.** One full four-stroke cycle = 720° of crank rotation over frames 1–97 at 24 fps
(frame 1 = 0°, cylinder 1 at top dead centre; frame 97 = 720°; constant speed, 7.5° per frame).
- Each piston moves on its cylinder axis exactly as the slider-crank geometry dictates for your
  declared crank radius and rod length; each rod stays attached to its crank pin and wrist pin.
- The camshaft turns at exactly half crank speed; each valve opens only when its lobe pushes it,
  and is closed otherwise; intake/exhaust timing consistent with the firing order.
- No moving part passes through another part at any frame (pistons vs valves, rods vs block,
  counterweights vs pistons).

**Density and detail.** This is the point of the trial: aim for a model a product photographer
would accept — bevelled edges, fillets, bolt heads, ring grooves, cooling/structural ribs, bearing
caps, spring coils, sprocket teeth. As a guide, well over 100 separate parts and several hundred
thousand to millions of triangles, without wasting them on flat faces.

## Manifest (required; it is how the result is checked, whatever tool built it)
Write `assembly.json` next to the model:

    {"units":"m","fps":24,"frames":[1,97],"crank_deg_per_frame":7.5,
     "params":{"bore":..,"stroke":..,"crank_radius":..,"rod_length":..,"cylinder_spacing":..,
               "deck_height":..,"valve_lift_max":..,"firing_order":[1,3,4,2]},
     "parts":[{"name":"piston_1","object":"<object name in the file>","moving":true}, ...],
     "joints":[{"name":"..","type":"revolute|prismatic|fixed|coupling",
                "parent":"<part>","child":"<part>","axis":[x,y,z],"origin":[x,y,z],
                "ratio":<for couplings, child turns per parent turn>}, ...]}

Every moving object must be listed; object names must match the file. The main moving parts
must use exactly these `name`s: `crankshaft`, `camshaft`, `piston_1`..`piston_4`, `rod_1`..`rod_4`,
`valve_in_1`..`valve_in_4`, `valve_ex_1`..`valve_ex_4` (cylinder 1 is at the timing-drive end);
other parts are named freely. Parts that move rigidly with one of these (pins, rings, flywheel,
retainers) are either the same object or listed as moving parts with a `fixed` joint to it. For a
revolute joint `origin` is a point on the axis in world coordinates at frame 1; for a prismatic
joint `axis` is the sliding direction in world coordinates. The checker samples all 97
frames and measures: piston height against the slider-crank formula from your declared
parameters, rod end-point attachment error, cam/crank ratio, valve lift against lobe phase,
interpenetration between moving parts and against static parts, part count, joint count and
triangle count.

## How it is looked at
Same fixed studio for every entrant (backdrop, lights, camera, Cycles):

    PY=/tmp/claude-0/s/929233847937/scratchpad/work/baseline/venv/bin/python
    $PY -I /tmp/claude-0/s/929233847937/scratchpad/work/mech_trial/tools/studio_shot.py \
        --in <your .blend or .glb> --out <dir> --name look --views hero --res 960x540 --spp 48 --frames 1

`--frames 1,25,49` renders several frames; other views: front, right, back, left, top, low. Each
look takes one to several minutes on this shared machine (4 cores, heavily loaded), so look
sparingly. The studio removes your cameras and lights and keeps geometry, materials and animation.

## Deliver (in your directory)
1. The model file with the animation in it, its source (script or program), and `assembly.json`.
2. Final renders: `--out <dir>/final --name final --views hero,front --res 1280x720 --spp 96 --frames 1,13,25,37,49,73`.
3. `iterations.log`: one line per evaluation of your source and per look, written as you go.
4. Final reply (≤ 300 words): parts and joints counts, triangles, declared dimensions, how the
   motion is produced (constraints, drivers, baked keys, simulation), evaluations and looks used,
   source size in characters, what you could not achieve and why, and honest ratings 1–10 for
   (a) visual realism and (b) confidence that the motion is mechanically correct.

Stop when you judge it done, or after at most 40 evaluations + looks in total. Work alone; no
network, no downloaded assets, no other 3D tools than the ones your brief names. Do not read any
other entrant's directory.
