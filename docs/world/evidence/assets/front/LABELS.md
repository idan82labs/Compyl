# Front-direction labels: convention (written before labelling)

100 assets, every k-th id of the sorted library (`front_labels.py render`), five pictures each
(from +x, −x, +y, −y, 15° above horizontal, and from the top). The labeller sees only the
pictures and the id, never the engine's answer, and writes one of `+x -x +y -y none`:

* **front** = the side a person faces when using it or the side meant to face the room:
  the seat edge of chairs, sofas, benches, stools with a back; the open side of shelving and
  bookcases; the door or drawer side of cabinets and appliances; the knee-space side of
  desks; the screen or dial side of displays, radios, clocks, cameras (lens side); the toe of
  a shoe; the face of a toy figure or a printed box's main face when clearly distinct.
* **none** = no single facing side: round or rotationally symmetric things (plates, bowls,
  bottles, cans, vases, fruit, lamps with round shades), tables without a distinguished side,
  loose tools and utensils, balls, boxes with identical faces.
* If two opposite sides are equally plausible: `none`.
