units("mm")
# rounded octagon, sharp circumradius R, corner radius rc, vertices at k*45 deg (vertex on +X / -X)
def oct(R, rc=4) = [((R - rc / cos(pi / 8)) * cos((pi / 4 * (((i + 0.5) / 4) - (atan(tan(pi * ((i + 0.5) / 4 - 0.5))) / pi + 0.5)))) + rc * cos((pi / 4 * (((i + 0.5) / 4) + (atan(tan(pi * ((i + 0.5) / 4 - 0.5))) / pi + 0.5) / 3 - 2 / 3))), (R - rc / cos(pi / 8)) * sin((pi / 4 * (((i + 0.5) / 4) - (atan(tan(pi * ((i + 0.5) / 4 - 0.5))) / pi + 0.5)))) + rc * sin((pi / 4 * (((i + 0.5) / 4) + (atan(tan(pi * ((i + 0.5) / 4 - 0.5))) / pi + 0.5) / 3 - 2 / 3)))) for i in range(32)]
def sq(a, b) = [(a * sqrt(abs(cos((i + 0.5) * pi / 16))) * cos((i + 0.5) * pi / 16) / abs(cos((i + 0.5) * pi / 16)), b * sqrt(abs(sin((i + 0.5) * pi / 16))) * sin((i + 0.5) * pi / 16) / abs(sin((i + 0.5) * pi / 16))) for i in range(32)]

# ---------- boiler (lower chamber), z 0..66 ----------
boiler = loft([(0, oct(44.6, 5)), (0.7, oct(46.2, 4.6)), (2.2, oct(47.0, 4.2)), (4.5, oct(47.2, 4)), (58, oct(37.8, 4)), (62, oct(37.0, 4)), (64.6, oct(36.2, 3.6)), (66, oct(34.6, 3))], segs=32)
  | add(cyl(31, 3.4, segs=64, z0=64.5))
  | smooth(angle=30)
  | mat("cast_aluminium", color=(0.62, 0.62, 0.61), metallic=1.0, roughness=0.30)

# ---------- upper chamber (collector), z 66.6..137 ----------
_up = loft([(66.6, oct(36.6, 3)), (67.6, oct(38.2, 3.6)), (68.6, oct(38.7, 4)), (75.8, oct(38.7, 4)), (76.9, oct(38.3, 4)), (78.0, oct(37.1, 4)), (79.0, oct(36.8, 4)), (133.0, oct(45.0, 4)), (135.2, oct(45.5, 4)), (136.5, oct(45.4, 4)), (137.0, oct(44.6, 3.6))], segs=32)
_inner = loft([(69.6, oct(33.4, 1.5)), (79.0, oct(34.1, 1.5)), (133.0, oct(42.3, 1.5)), (140, oct(43.2, 1.5))], segs=32)
def under(dz=0) = extrude2d([(-30, 105.6 + dz), (-75, 152.85 + dz), (-75, 60), (-30, 60)], -30, 30) | rot(90, 0, 0)
_spout = extrude2d([(-35, -15), (-41, -12.2), (-58, -1.0), (-58.6, 0), (-58, 1.0), (-41, 12.2), (-35, 15)], 104, 140)
  | cut(under(0))
_chan = extrude2d([(-37, -12.4), (-41.5, -9.8), (-55.6, -0.7), (-56.2, 0), (-55.6, 0.7), (-41.5, 9.8), (-37, 12.4)], 100, 150)
  | cut(under(3.6))
_lug = box(12, 12, 24, at=(45, 0, 125)) | bevel(vertical, 2.5) | bevel(sharp, 0.8)
_lug2 = box(12, 12, 12, at=(40, 0, 80)) | bevel(vertical, 2.5) | bevel(sharp, 0.8)
upper = _up | add(_spout) | add(_lug) | add(_lug2) | cut(_inner) | cut(_chan)
  | cut(extrude2d([(70, 137), (-40, 137), (-80, 142), (-80, 170), (70, 170)], -60, 60) | rot(90, 0, 0))
  | smooth(angle=30)
  | mat("cast_aluminium", color=(0.62, 0.62, 0.61), metallic=1.0, roughness=0.30)

# ---------- lid ----------
lid = loft([(137.0, oct(45.2, 3.6)), (137.6, oct(46.0, 4)), (138.9, oct(46.0, 4)), (139.7, oct(45.0, 4)), (142.5, oct(37, 4)), (144.6, oct(26, 4)), (145.4, oct(16, 3))], segs=32)
  | add(box(10, 9, 2.6, at=(49, 0, 138.3)))
  | add(cyl(3.0, 10, segs=24, axis=y, at=(51.5, 0, 139.2)))
  | smooth(angle=30)
  | mat("cast_aluminium_lid", color=(0.66, 0.66, 0.65), metallic=1.0, roughness=0.24)

knob = revolve([(0, 144.8), (5.5, 144.8), (5.8, 145.6), (4.2, 147.0), (3.8, 149.0), (5.6, 151.5), (7.2, 153.5), (7.4, 155.0), (6.6, 156.4), (4.5, 157.2), (0, 157.4)], segs=48)
  | move(-6, 0, 0)
  | smooth(angle=40)
  | mat("phenolic_black", color=(0.025, 0.025, 0.025), metallic=0.0, roughness=0.38)

# ---------- handle ----------
handle = sweep(sq(8.0, 7.4), nurbs([(44, 0, 126), (62, 0, 129.5), (77, 0, 125), (83, 0, 110), (80, 0, 94), (69, 0, 83.5), (42, 0, 80)], degree=3, segs=56), scale_end=0.88)
  | smooth(angle=40)
  | mat("phenolic_black", color=(0.025, 0.025, 0.025), metallic=0.0, roughness=0.38)

# ---------- brass safety valve on boiler facet ----------
valve = cyl(6.2, 4.0, segs=6, axis=x, at=(2.0, 0, 0))
  | add(cyl(5.0, 2.4, segs=40, axis=x, at=(5.0, 0, 0)))
  | add(cyl(3.2, 2.6, segs=32, axis=x, at=(7.2, 0, 0)))
  | add(cyl(1.4, 2.0, segs=20, axis=x, at=(9.2, 0, 0)))
  | rot(0, -9, 0) | rot(0, 0, -112.5)
  | move(37.0 * cos(-112.5 * pi / 180), 37.0 * sin(-112.5 * pi / 180), 34)
  | smooth(angle=40)
  | mat("brass", color=(0.76, 0.63, 0.40), metallic=1.0, roughness=0.30)
