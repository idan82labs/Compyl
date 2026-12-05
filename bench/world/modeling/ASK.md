# The ask (identical for every entrant)

Model an **ultra-realistic classic stovetop moka pot** (3-cup espresso maker) at real-world size:
an octagonal, faceted cast-aluminium boiler base; an octagonal upper chamber that flares toward
the top and has a pouring spout; a hinged lid with a small black knob; a black heat-resistant
handle attached to the upper chamber; a brass safety valve on the boiler; and the visible seam /
collar where the two halves screw together.

The bar is a product photograph: correct proportions and dimensions, bevelled and softened
edges (no razor-sharp CG edges), wall thickness where an opening shows it, parts that actually
touch where they attach, plausible materials (cast aluminium, black phenolic plastic, brass).

Conventions: metres, Z up, the pot stands on z = 0, its handle points toward +X and the spout
toward -X, so the camera's hero view (from front-left) shows spout, body and handle.

## How it is judged
The lead renders every entrant with the same fixed studio (backdrop, lights, camera, Cycles):

    PY=/tmp/claude-0/s/929233847937/scratchpad/work/baseline/venv/bin/python
    $PY -I /tmp/claude-0/s/929233847937/scratchpad/work/model_trial/tools/studio_shot.py \
        --in <your model file> --out <dir> --name look --views hero --res 960x540 --spp 64

You may run that yourself to look at your work (open the PNG with the Read tool) as often as you
like; each look takes about a minute on this shared machine. Other views: front, right, back,
left, top, low. The studio removes any cameras and lights of your own and keeps your geometry
and materials.

## Deliver
1. The final model file and its source (program or script) in your directory.
2. Final renders: run the studio with
   `--out <your dir>/final --name final --views hero,front,right,back,top --res 1280x720 --spp 160`.
3. `iterations.log` in your directory: one line per evaluation of your source and per look
   (`<n> eval|look <what you changed or checked>`), written as you go.
4. Final reply (≤ 250 words): what you built (parts, key dimensions in mm), how many evaluations
   and looks you used, size of the final source in characters, what you could not achieve with
   your toolset and why, and your own honest rating of realism from 1 (toy) to 10 (photograph).

Stop when you judge it done, or after at most 30 evaluations + looks in total. Work alone; no
network, no downloaded assets or textures, no other 3D tools than the ones your brief names.
Do not read the other entrant's directory.
