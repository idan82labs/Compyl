// Stovetop moka pot, 3 cups: octagonal cast-aluminium boiler and collector, hinged lid,
// phenolic handle and knob, brass safety valve.
units("mm")
param base_w = 84mm in 70mm..100mm
param waist_w = 66mm in 56mm..76mm
param top_w = 80mm in 66mm..96mm
param wall = 2.2mm in 1.5mm..4mm
param corner = 7mm in 3mm..12mm

def oct(w, z) = (z, ngon(8, flat=w, r=corner, segs=4))

boiler = loft([oct(base_w, 0), oct(base_w - 1, 6), oct(waist_w + 10, 52), oct(waist_w, 66)], 64, smooth="c1") | shell(wall) | fillet("convex", 0.6) | finish("cast_aluminium", wear=0.3, seed=3) | capacity(150ml, fill=33)
collector = loft([oct(waist_w, 0), oct(waist_w + 6, 20), oct(top_w, 62)], 64, smooth="c1") | shell(wall) | fillet("convex", 0.6) | connector("hinge", at=(0, top_w / 2 + 2, 32.5), axis=(-1, 0, 0)) | attach(boiler.top, at="bottom") | finish("cast_aluminium", wear=0.3, seed=4)
lid = extrude2d(ngon(8, flat=top_w + 2, r=corner, segs=4), 0, 3) | fillet("convex", 1) | on(collector.top) | hinge(collector.hinge, range=(0, 60)) | finish("cast_aluminium", wear=0.2, seed=5)
knob = extrude2d(circle(9, 48), 0, 12) | fillet("convex", 3) | coaxial(lid) | on(lid.top) | finish("phenolic_black", wear=0.2)
handle = sweep(rrect(12, 20, 5), [(0, 0, 0), (16, 0, 3), (28, 0, -8), (33, 0, -30), (30, 0, -54), (22, 0, -68)]) | fillet("convex", 2) | connector("root", at=(0, 0, 0), axis=(-1, 0, 0)) | onto(collector, az=90, z=112, gap=-1.5, at="root") | through(collector) | finish("phenolic_black", wear=0.3, fingerprints=0.2)
spout = extrude2d([(0, -9), (0, 9), (16, 2), (16, -2)], 0, 14, plane="xy") | fillet("convex", 1.5) | onto(collector, az=-90, z=118, gap=-1) | through(collector) | finish("cast_aluminium", wear=0.3, seed=6)
valve = cyl(5, 7, 32) | rot(0, 90, 0) | fillet("convex", 1) | onto(boiler, az=0, z=36, gap=-0.5) | through(boiler) | finish("brass", wear=0.4)
