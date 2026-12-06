// 20 oz claw hammer standing on its head, handle up (as it is stood on a bench): drop-forged steel head on an oak handle (second object, a tool).
units("mm")
param hl = 330mm in 280mm..400mm
param face_r = 15mm in 12mm..18mm
def oval(z, a, b) = (z, ellipse(a, b, 48))
handle = loft([oval(0, 16, 12), oval(10, 17.5, 13), oval(40, 16, 12), oval(hl * 0.6, 12, 8.5), oval(hl - 50, 12.5, 9), oval(hl - 20, 13, 9.5)], 48, smooth="c1") | fillet("convex", 1.5) | rot(180, 0, 0) | finish("oak", grain=0.6, seed=11)
def cheek() = box(26, 24, 40) | fillet("convex", 3) | move(0, 0, hl - 30)
def neck() = cyl(face_r - 2, 52, 48) | fillet("convex", 1) | rot(0, 90, 0) | move(40, 0, hl - 25)
def face() = cyl(face_r, 10, 48) | rot(0, 90, 0) | fillet("convex", 1.5) | move(70, 0, hl - 25)
def claw() = sweep([(-11, -6), (11, -6), (11, 6), (3, 6), (0, 0), (-3, 6), (-11, 6)], [(-10, 0, 0), (-35, 0, -2), (-60, 0, -10), (-82, 0, -24), (-96, 0, -40)]) | fillet("convex", 1) | move(0, 0, hl - 18)
head = cheek() | union(neck()) | union(face()) | union(claw()) | rot(180, 0, 0) | finish("polished_steel", wear=0.3, seed=12) | through(handle)
