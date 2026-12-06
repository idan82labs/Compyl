//! Box colliders: sphere : box, capsule : box, box : box.
//!
//! These follow MuJoCo 4.1's `engine_collision_box.c` (Apache-2.0, Copyright 2021 DeepMind
//! Technologies Limited) operation for operation, so contact counts, manifold points,
//! normals and distances match MuJoCo up to rounding. Normals point from geom 1 to geom 2.

use crate::contact::PreContact;
use crate::math::{
    add, add_scl, clip, cross, dot, mul_mtm, mul_mtv, mul_mv, normalize, scl, sqrt, sub, transpose,
    M3, MAXVAL, MINVAL, V3,
};
use crate::primitive::GeomFrame;

fn clamp_vec(v: &mut V3, limit: &[f64; 3]) {
    for i in 0..3 {
        if limit[i] > 0.0 {
            v[i] = clip(v[i], -limit[i], limit[i]);
        }
    }
}

pub(crate) fn sphere_box_raw(
    con: &mut PreContact,
    margin: f64,
    pos1: &V3,
    r1: f64,
    pos2: &V3,
    mat2: &M3,
    size2: &[f64; 3],
) -> usize {
    let tmp = sub(pos1, pos2);
    let center = mul_mtv(mat2, &tmp);
    let mut clamped = center;
    clamp_vec(&mut clamped, size2);
    let mut deepest = center;
    let mut t = sub(&clamped, &center);
    let mut dist = normalize(&mut t);
    if dist - r1 > margin {
        return 0;
    }
    let pos;
    if dist <= MINVAL {
        let mut closest = (size2[0] + size2[1] + size2[2]) * 2.0;
        let mut k = 0usize;
        for i in 0..6 {
            let s = if i % 2 == 1 { 1.0 } else { -1.0 };
            let v = (s * size2[i / 2] - center[i / 2]).abs();
            if closest > v {
                closest = v;
                k = i;
            }
        }
        let mut nearest = [0.0; 3];
        nearest[k / 2] = if k % 2 == 1 { -1.0 } else { 1.0 };
        pos = add_scl(&center, &nearest, (r1 - closest) / 2.0);
        con.normal = mul_mv(mat2, &nearest);
        dist = -closest;
    } else {
        deepest = add_scl(&deepest, &t, r1);
        let mut p = [0.0; 3];
        p = add_scl(&p, &clamped, 0.5);
        p = add_scl(&p, &deepest, 0.5);
        pos = p;
        con.normal = mul_mv(mat2, &t);
    }
    let w = mul_mv(mat2, &pos);
    con.pos = add(&w, pos2);
    con.dist = dist - r1;
    con.tangent = [0.0; 3];
    1
}

/// Sphere : box (1 contact).
pub fn sphere_box(con: &mut [PreContact], margin: f64, g1: GeomFrame, g2: GeomFrame) -> usize {
    sphere_box_raw(
        &mut con[0],
        margin,
        g1.pos,
        g1.size[0],
        g2.pos,
        g2.mat,
        g2.size,
    )
}

fn segment_box_depth(n: &mut V3, p: &V3, u: &V3, l: f64, h: &[f64; 3]) -> f64 {
    let mut depth = MAXVAL;
    for k in 0..6 {
        let mut e = [0.0; 3];
        let mut c = [0.0; 3];
        e[k % 3] = 1.0;
        c[k % 3] = 1.0;
        if k >= 3 {
            c = cross(&e, u);
            if normalize(&mut c) < MINVAL {
                continue;
            }
        }
        let cp = dot(&c, p);
        let d =
            (h[0] * c[0]).abs() + (h[1] * c[1]).abs() + (h[2] * c[2]).abs() + l * dot(&c, u).abs()
                - cp.abs();
        if d < depth {
            depth = d;
            *n = scl(&c, if cp < 0.0 { -1.0 } else { 1.0 });
        }
    }
    depth
}

/// Capsule : box (up to 2 contacts).
pub fn capsule_box(con: &mut [PreContact], margin: f64, g1: GeomFrame, g2: GeomFrame) -> usize {
    capsule_box_raw(
        con, margin, g1.pos, g1.mat, g1.size, g2.pos, g2.mat, g2.size,
    )
}

#[expect(
    clippy::too_many_arguments,
    reason = "the raw collider signature of the reference"
)]
fn capsule_box_raw(
    con: &mut [PreContact],
    margin: f64,
    pos1: &V3,
    mat1: &M3,
    size1: &[f64; 3],
    pos2: &V3,
    mat2: &M3,
    size2: &[f64; 3],
) -> usize {
    let halflength = size1[1];
    let mut secondpos = -4.0;
    let t1 = sub(pos1, pos2);
    let pos = mul_mtv(mat2, &t1);
    let caxis = [mat1[2], mat1[5], mat1[8]];
    let axis = mul_mtv(mat2, &caxis);
    let halfaxis = scl(&axis, halflength);

    // centerline inside the box: shift out until touching, collide, shift contacts back
    let mut out = [0.0; 3];
    let mut shift = segment_box_depth(&mut out, &pos, &axis, halflength, size2);
    if shift > 0.0 {
        shift += size1[0];
        let dif = mul_mv(mat2, &out);
        let p1 = add_scl(pos1, &dif, shift);
        let n = capsule_box_raw(con, margin + shift, &p1, mat1, size1, pos2, mat2, size2);
        for c in con.iter_mut().take(n) {
            c.dist -= shift;
            c.pos = add_scl(&c.pos, &dif, -shift / 2.0);
        }
        return n;
    }

    let mut axisdir = 0i32;
    if halfaxis[0] > 0.0 {
        axisdir += 1;
    }
    if halfaxis[1] > 0.0 {
        axisdir += 2;
    }
    if halfaxis[2] > 0.0 {
        axisdir += 4;
    }

    let mut bestdistmax = margin + 2.0 * (size1[0] + halflength + size2[0] + size2[1] + size2[2]);
    bestdistmax *= bestdistmax;
    let mut bestdist = bestdistmax;
    let mut bestsegmentpos = 0.0;
    let mut bestboxpos = 0.0;
    let mut cltype = -4i32;
    let mut clface = 0i32;
    let mut clcorner = 0i32;
    let mut cledge = 0i32;

    // a face of the box closest to a capsule end
    let mut i = -1i32;
    while i <= 1 {
        let mut tmp1 = add_scl(&pos, &halfaxis, i as f64);
        let tmp2 = tmp1;
        let mut c1 = 0;
        let mut c2 = -1i32;
        for j in 0..3 {
            if tmp1[j] < -size2[j] {
                c1 += 1;
                c2 = j as i32;
                tmp1[j] = -size2[j];
            } else if tmp1[j] > size2[j] {
                c1 += 1;
                c2 = j as i32;
                tmp1[j] = size2[j];
            }
        }
        if c1 <= 1 {
            let d = sub(&tmp1, &tmp2);
            let dist = dot(&d, &d);
            if dist < bestdist {
                bestdist = dist;
                bestsegmentpos = i as f64;
                cltype = -2 + i;
                clface = c2;
            }
        }
        i += 2;
    }

    // box edges against the capsule segment
    for j in 0..3usize {
        for i in 0..8i32 {
            if (i & (1 << j)) != 0 {
                continue;
            }
            let mut tmp3 = [
                if i & 1 != 0 { 1.0 } else { -1.0 } * size2[0],
                if i & 2 != 0 { 1.0 } else { -1.0 } * size2[1],
                if i & 4 != 0 { 1.0 } else { -1.0 } * size2[2],
            ];
            tmp3[j] = 0.0;
            let dif = sub(&tmp3, &pos);
            let ma = size2[j] * size2[j];
            let mb = -size2[j] * halfaxis[j];
            let mc = size1[1] * size1[1];
            let u = -size2[j] * dif[j];
            let v = dot(&halfaxis, &dif);
            let det = ma * mc - mb * mb;
            if det.abs() < MINVAL {
                continue;
            }
            let idet = 1.0 / det;
            let mut x1 = (mc * u - mb * v) * idet;
            let mut x2 = (ma * v - mb * u) * idet;
            let mut s1 = 1;
            let mut s2 = 1;
            if x1 > 1.0 {
                x1 = 1.0;
                s1 = 2;
                x2 = (v - mb) * (1.0 / mc);
            } else if x1 < -1.0 {
                x1 = -1.0;
                s1 = 0;
                x2 = (v + mb) * (1.0 / mc);
            }
            if x2 > 1.0 {
                x2 = 1.0;
                s2 = 2;
                x1 = (u - mb) * (1.0 / ma);
                if x1 > 1.0 {
                    x1 = 1.0;
                    s1 = 2;
                } else if x1 < -1.0 {
                    x1 = -1.0;
                    s1 = 0;
                }
            } else if x2 < -1.0 {
                x2 = -1.0;
                s2 = 0;
                x1 = (u + mb) * (1.0 / ma);
                if x1 > 1.0 {
                    x1 = 1.0;
                    s1 = 2;
                } else if x1 < -1.0 {
                    x1 = -1.0;
                    s1 = 0;
                }
            }
            let mut d = sub(&tmp3, &pos);
            d = add_scl(&d, &halfaxis, -x2);
            d[j] += size2[j] * x1;
            let dd = dot(&d, &d);
            let c1 = s1 * 3 + s2;
            if dd < bestdist - MINVAL {
                bestdist = dd;
                bestsegmentpos = x2;
                bestboxpos = x1;
                let c2 = c1 / 6;
                clcorner = i + (1 << j) * c2;
                cledge = j as i32;
                cltype = c1;
            }
        }
    }
    let _ = bestdist;

    if cltype == -4 {
        return 0;
    }

    'skip: {
        if cltype >= 0 && cltype / 3 != 1 {
            // closest to a corner of the box
            let mut c1 = axisdir ^ clcorner;
            if c1 == 0 || c1 == 7 {
                break 'skip;
            }
            let (mul, de, dp);
            if c1 == 1 || c1 == 2 || c1 == 4 {
                mul = 1.0;
                de = 1.0 - bestsegmentpos;
                dp = 1.0 + bestsegmentpos;
            } else {
                // c1 is 3, 5 or 6
                mul = -1.0;
                c1 = 7 - c1;
                dp = 1.0 - bestsegmentpos;
                de = 1.0 + bestsegmentpos;
            }
            let (ax, ax1, ax2) = match c1 {
                1 => (0usize, 1usize, 2usize),
                2 => (1, 2, 0),
                _ => (2, 0, 1),
            };
            if axis[ax] * axis[ax] > 0.5 {
                secondpos = de;
                let e1 = 2.0 * size2[ax] / halfaxis[ax].abs();
                if e1 < secondpos {
                    secondpos = e1;
                }
                secondpos *= mul;
            } else {
                secondpos = dp;
                let e1 = 2.0 * size2[ax1] / halfaxis[ax1].abs();
                if e1 < secondpos {
                    secondpos = e1;
                }
                let e1 = 2.0 * size2[ax2] / halfaxis[ax2].abs();
                if e1 < secondpos {
                    secondpos = e1;
                }
                secondpos *= -mul;
            }
        } else if cltype >= 0 && cltype / 3 == 1 {
            // on the box's edge
            let mut c1 = axisdir ^ clcorner;
            c1 &= 7 - (1 << cledge);
            if c1 != 1 && c1 != 2 && c1 != 4 {
                break 'skip;
            }
            let (mut ax1, mut ax2) = match cledge {
                0 => (1usize, 2usize),
                1 => (2, 0),
                _ => (0, 1),
            };
            let ax = cledge as usize;
            if axis[ax1].abs() > axis[ax2].abs() {
                ax1 = ax2;
            }
            ax2 = 3 - ax - ax1;
            let mul;
            if c1 & (1 << ax2) != 0 {
                mul = 1.0;
                secondpos = 1.0 - bestsegmentpos;
            } else {
                mul = -1.0;
                secondpos = 1.0 + bestsegmentpos;
            }
            let e1 = 2.0 * size2[ax2] / halfaxis[ax2].abs();
            if e1 < secondpos {
                secondpos = e1;
            }
            let e2 = if ((axisdir & (1 << ax)) != 0) == ((c1 & (1 << ax2)) != 0) {
                1.0 - bestboxpos
            } else {
                1.0 + bestboxpos
            };
            let e1 = size2[ax] * e2 / halfaxis[ax].abs();
            if e1 < secondpos {
                secondpos = e1;
            }
            secondpos *= mul;
        } else if cltype < 0 {
            // a capsule end is closest to a face of the box
            if clface == -1 {
                break 'skip;
            }
            let mul = if cltype == -3 { 1.0 } else { -1.0 };
            secondpos = 2.0;
            let tmp1 = add_scl(&pos, &halfaxis, -mul);
            for i in 0..3usize {
                if i as i32 != clface {
                    let e1 = (size2[i] - tmp1[i]) / halfaxis[i] * mul;
                    if e1 > 0.0 && e1 < secondpos {
                        secondpos = e1;
                    }
                    let e1 = (-size2[i] - tmp1[i]) / halfaxis[i] * mul;
                    if e1 > 0.0 && e1 < secondpos {
                        secondpos = e1;
                    }
                }
            }
            secondpos *= mul;
        }
    }

    // sphere at the first contact point
    let tmp1 = add_scl(&pos, &halfaxis, bestsegmentpos);
    let mut tmp2 = mul_mv(mat2, &tmp1);
    tmp2 = add(&tmp2, pos2);
    let mut n = sphere_box_raw(&mut con[0], margin, &tmp2, size1[0], pos2, mat2, size2);
    if secondpos > -3.0 {
        let tmp1 = add_scl(&pos, &halfaxis, secondpos + bestsegmentpos);
        let mut tmp2 = mul_mv(mat2, &tmp1);
        tmp2 = add(&tmp2, pos2);
        n += sphere_box_raw(&mut con[n], margin, &tmp2, size1[0], pos2, mat2, size2);
    }
    n
}

const BOXBOX_SEPEPS: f64 = 1e-13;
const BOXBOX_PAREPS: f64 = 1e-16;
const BOXBOX_SGNEPS: f64 = 1e-9;
const BOXBOX_DUPEPS: f64 = 1e-14;
const BOXBOX_EDGEBIAS: f64 = 1e-6;
const BOXBOX_MAXVERT: usize = 12;

type Poly = [[f64; 3]; BOXBOX_MAXVERT];

/// Clip `poly[cur]` against `sign·v[coord] <= limit` (Sutherland–Hodgman); swaps `cur` only
/// when a vertex is outside.
fn clip_half_plane(
    nin: usize,
    poly: &mut [Poly; 2],
    cur: &mut usize,
    coord: usize,
    sign: f64,
    limit: f64,
) -> usize {
    let mut d = [0.0; BOXBOX_MAXVERT];
    let mut all_inside = true;
    for k in 0..nin {
        d[k] = sign * poly[*cur][k][coord] - limit;
        all_inside &= d[k] <= 0.0;
    }
    if all_inside {
        return nin;
    }
    let input = poly[*cur];
    let out = &mut poly[1 - *cur];
    let mut nout = 0;
    for k in 0..nin {
        let p = input[k];
        let k1 = if k + 1 == nin { 0 } else { k + 1 };
        let (dp, dq) = (d[k], d[k1]);
        if dp <= 0.0 && nout < BOXBOX_MAXVERT {
            out[nout] = p;
            nout += 1;
        }
        if ((dp < 0.0 && dq > 0.0) || (dp > 0.0 && dq < 0.0)) && nout < BOXBOX_MAXVERT {
            let q = input[k1];
            let t = dp / (dp - dq);
            out[nout] = [
                p[0] + t * (q[0] - p[0]),
                p[1] + t * (q[1] - p[1]),
                p[2] + t * (q[2] - p[2]),
            ];
            nout += 1;
        }
    }
    *cur = 1 - *cur;
    nout
}

/// Box : box (separating-axis test, then a clipped face manifold of up to 8 points or one
/// edge–edge contact).
/// MuJoCo's `mjc_BoxBox`. With `face_override` (MuJoCo's behaviour) an edge–edge axis within
/// 5 % of the best face axis and nearly parallel to it (|cos| > 0.99) is replaced by the face
/// axis, which keeps the face manifold but reports a depth up to 5 % deeper than the minimal
/// translation; without it (the default here) the axis of least penetration is used, so the
/// deepest point is the exact separating-axis depth.
pub fn box_box(
    con: &mut [PreContact],
    margin: f64,
    g1: GeomFrame,
    g2: GeomFrame,
    face_override: bool,
) -> usize {
    let (pos1, mat1, size1, pos2, mat2, size2) = (g1.pos, g1.mat, g1.size, g2.pos, g2.mat, g2.size);
    let pos21 = mul_mtv(mat1, &sub(pos2, pos1));
    let pos12 = mul_mtv(mat2, &sub(pos1, pos2));
    let rot = mul_mtm(mat1, mat2);
    let mut rotabs = [0.0; 9];
    for i in 0..9 {
        rotabs[i] = rot[i].abs();
    }

    let septol =
        margin + BOXBOX_SEPEPS * (size1[0] + size1[1] + size1[2] + size2[0] + size2[1] + size2[2]);
    let mut sep_best = -MAXVAL;
    let mut code: i32 = -1;

    for i in 0..3 {
        let radius2 =
            rotabs[3 * i] * size2[0] + rotabs[3 * i + 1] * size2[1] + rotabs[3 * i + 2] * size2[2];
        let sep = pos21[i].abs() - size1[i] - radius2;
        if sep > septol {
            return 0;
        }
        if sep > sep_best {
            sep_best = sep;
            code = i as i32;
        }
    }
    for j in 0..3 {
        let radius1 = rotabs[j] * size1[0] + rotabs[3 + j] * size1[1] + rotabs[6 + j] * size1[2];
        let sep = pos12[j].abs() - size2[j] - radius1;
        if sep > septol {
            return 0;
        }
        if sep > sep_best {
            sep_best = sep;
            code = 3 + j as i32;
        }
    }
    let sep_face = sep_best;
    let code_face = code;

    for i in 0..3 {
        for j in 0..3 {
            let (i1, i2) = ((i + 1) % 3, (i + 2) % 3);
            let mut ax1 = -rot[3 * i2 + j];
            let mut ax2 = rot[3 * i1 + j];
            let norm2 = ax1 * ax1 + ax2 * ax2;
            if norm2 < BOXBOX_PAREPS {
                continue;
            }
            let inv = 1.0 / sqrt(norm2);
            ax1 *= inv;
            ax2 *= inv;
            let radius1 = size1[i1] * ax1.abs() + size1[i2] * ax2.abs();
            let (j1, j2) = ((j + 1) % 3, (j + 2) % 3);
            let a2_1 = ax1 * rot[3 * i1 + j1] + ax2 * rot[3 * i2 + j1];
            let a2_2 = ax1 * rot[3 * i1 + j2] + ax2 * rot[3 * i2 + j2];
            let radius2 = size2[j1] * a2_1.abs() + size2[j2] * a2_2.abs();
            let sep = (ax1 * pos21[i1] + ax2 * pos21[i2]).abs() - radius1 - radius2;
            if sep > septol {
                return 0;
            }
            if sep - BOXBOX_EDGEBIAS * sep.abs() > sep_best && sep > sep_face {
                sep_best = sep;
                code = 6 + 3 * i as i32 + j as i32;
            }
        }
    }
    if code < 0 {
        return 0;
    }

    if code >= 6 {
        let i = ((code - 6) / 3) as usize;
        let j = ((code - 6) % 3) as usize;
        let (i1, i2) = ((i + 1) % 3, (i + 2) % 3);
        let mut axis = [0.0; 3];
        axis[i1] = -rot[3 * i2 + j];
        axis[i2] = rot[3 * i1 + j];
        normalize(&mut axis);
        let face_dot = if code_face < 3 {
            axis[code_face as usize].abs()
        } else {
            let f = (code_face - 3) as usize;
            (axis[0] * rot[f] + axis[1] * rot[3 + f] + axis[2] * rot[6 + f]).abs()
        };
        if face_override && face_dot > 0.99 && sep_best < sep_face + 0.05 * sep_face.abs() + MINVAL
        {
            code = code_face;
        }
    }

    // stage 2a: edge-edge
    if code >= 6 {
        let i = ((code - 6) / 3) as usize;
        let j = ((code - 6) % 3) as usize;
        let (i1, i2) = ((i + 1) % 3, (i + 2) % 3);
        let (j1, j2) = ((j + 1) % 3, (j + 2) % 3);
        let mut axis = [0.0; 3];
        axis[i1] = -rot[3 * i2 + j];
        axis[i2] = rot[3 * i1 + j];
        normalize(&mut axis);
        if dot(&axis, &pos21) < 0.0 {
            axis = scl(&axis, -1.0);
        }
        let a2 = [
            axis[0] * rot[0] + axis[1] * rot[3] + axis[2] * rot[6],
            axis[0] * rot[1] + axis[1] * rot[4] + axis[2] * rot[7],
            axis[0] * rot[2] + axis[1] * rot[5] + axis[2] * rot[8],
        ];
        let ambig = BOXBOX_SGNEPS;
        let mut amb1: i32 = -1;
        let mut amb2: i32 = -1;
        if axis[i1].abs() < ambig {
            amb1 = i1 as i32;
        } else if axis[i2].abs() < ambig {
            amb1 = i2 as i32;
        }
        if a2[j1].abs() < ambig {
            amb2 = j1 as i32;
        } else if a2[j2].abs() < ambig {
            amb2 = j2 as i32;
        }
        let d2 = [rot[j], rot[3 + j], rot[6 + j]];
        let b = d2[i];
        let denom = 1.0 - b * b;
        let mut w1 = [0.0; 3];
        let mut w2 = [0.0; 3];
        let mut best_d2 = MAXVAL;
        for v1 in 0..(if amb1 >= 0 { 2 } else { 1 }) {
            for v2 in 0..(if amb2 >= 0 { 2 } else { 1 }) {
                let mut c1 = [0.0; 3];
                c1[i1] = if axis[i1] >= 0.0 {
                    size1[i1]
                } else {
                    -size1[i1]
                };
                c1[i2] = if axis[i2] >= 0.0 {
                    size1[i2]
                } else {
                    -size1[i2]
                };
                if amb1 >= 0 && v1 == 1 {
                    c1[amb1 as usize] = -c1[amb1 as usize];
                }
                let mut cc = [0.0; 3];
                cc[j1] = if a2[j1] >= 0.0 { -size2[j1] } else { size2[j1] };
                cc[j2] = if a2[j2] >= 0.0 { -size2[j2] } else { size2[j2] };
                if amb2 >= 0 && v2 == 1 {
                    cc[amb2 as usize] = -cc[amb2 as usize];
                }
                let mut c2 = mul_mv(&rot, &cc);
                c2 = add(&c2, &pos21);
                let e = sub(&c2, &c1);
                let d1e = e[i];
                let d2e = dot(&d2, &e);
                let mut s = if denom < MINVAL {
                    0.0
                } else {
                    (d1e - b * d2e) / denom
                };
                s = clip(s, -size1[i], size1[i]);
                let t = clip(b * s - d2e, -size2[j], size2[j]);
                s = clip(d1e + b * t, -size1[i], size1[i]);
                let mut p1 = c1;
                p1[i] += s;
                let p2 = add_scl(&c2, &d2, t);
                let gap = sub(&p2, &p1);
                let gap2 = dot(&gap, &gap);
                if gap2 < best_d2 {
                    best_d2 = gap2;
                    w1 = p1;
                    w2 = p2;
                }
            }
        }
        let gap = sub(&w2, &w1);
        let dist = dot(&gap, &axis);
        if dist > septol {
            return 0;
        }
        let mid = [
            0.5 * (w1[0] + w2[0]),
            0.5 * (w1[1] + w2[1]),
            0.5 * (w1[2] + w2[2]),
        ];
        let t = mul_mv(mat1, &mid);
        con[0] = PreContact {
            dist,
            pos: add(&t, pos1),
            normal: mul_mv(mat1, &axis),
            tangent: [0.0; 3],
        };
        return 1;
    }

    // stage 2b: face contact
    let ref1 = code < 3;
    let a = if ref1 {
        code as usize
    } else {
        (code - 3) as usize
    };
    let (sizeref, sizeinc, posref, matref, posoi) = if ref1 {
        (size1, size2, pos1, mat1, pos21)
    } else {
        (size2, size1, pos2, mat2, pos12)
    };
    let rinc = if ref1 { rot } else { transpose(&rot) };
    let sgn = if posoi[a] >= 0.0 { 1.0 } else { -1.0 };
    let mut binc = 0usize;
    for k in 1..3 {
        if rinc[3 * a + k].abs() > rinc[3 * a + binc].abs() {
            binc = k;
        }
    }
    let tinc = if sgn * rinc[3 * a + binc] > 0.0 {
        -1.0
    } else {
        1.0
    };
    let ax = (a + 1) % 3;
    let ay = (a + 2) % 3;
    let bu = (binc + 1) % 3;
    let bv = (binc + 2) % 3;
    let mut cx = [0.0; 3];
    let mut du = [0.0; 3];
    let mut dv = [0.0; 3];
    for r in 0..3 {
        let c = if r == 0 {
            ax
        } else if r == 1 {
            ay
        } else {
            a
        };
        cx[r] = posoi[c] + tinc * sizeinc[binc] * rinc[3 * c + binc];
        du[r] = sizeinc[bu] * rinc[3 * c + bu];
        dv[r] = sizeinc[bv] * rinc[3 * c + bv];
    }
    cx[2] = sgn * cx[2] - sizeref[a];
    du[2] *= sgn;
    dv[2] *= sgn;
    const CORNER_SIGN: [[f64; 2]; 4] = [[1.0, 1.0], [-1.0, 1.0], [-1.0, -1.0], [1.0, -1.0]];
    let mut poly: [Poly; 2] = [[[0.0; 3]; BOXBOX_MAXVERT]; 2];
    for (k, cs) in CORNER_SIGN.iter().enumerate() {
        let (su, sv) = (cs[0], cs[1]);
        poly[0][k] = [
            cx[0] + su * du[0] + sv * dv[0],
            cx[1] + su * du[1] + sv * dv[1],
            cx[2] + su * du[2] + sv * dv[2],
        ];
    }
    let mut cur = 0usize;
    let mut nvert = 4;
    nvert = clip_half_plane(nvert, &mut poly, &mut cur, 0, 1.0, sizeref[ax]);
    nvert = clip_half_plane(nvert, &mut poly, &mut cur, 0, -1.0, sizeref[ax]);
    nvert = clip_half_plane(nvert, &mut poly, &mut cur, 1, 1.0, sizeref[ay]);
    nvert = clip_half_plane(nvert, &mut poly, &mut cur, 1, -1.0, sizeref[ay]);

    let mut accepted = [[0.0; 3]; BOXBOX_MAXVERT];
    let mut naccept = 0;
    let dupe2 = BOXBOX_DUPEPS * (sizeref[ax] * sizeref[ax] + sizeref[ay] * sizeref[ay]);
    for k in 0..nvert {
        let v = poly[cur][k];
        if v[2] > margin {
            continue;
        }
        let mut dupe = false;
        for q in accepted.iter().take(naccept) {
            let dx = q[0] - v[0];
            let dy = q[1] - v[1];
            if dx * dx + dy * dy < dupe2 {
                dupe = true;
                break;
            }
        }
        if !dupe {
            accepted[naccept] = v;
            naccept += 1;
        }
    }
    if naccept == 0 {
        return 0;
    }
    // MuJoCo's box-box returns at most 8 points (mj_maxContact); a clipped quadrilateral has at
    // most 8 vertices, so this never truncates.
    let naccept = naccept.min(con.len());
    let nsign = if ref1 { sgn } else { -sgn };
    let normal = [
        nsign * matref[a],
        nsign * matref[3 + a],
        nsign * matref[6 + a],
    ];
    for k in 0..naccept {
        let v = accepted[k];
        let mut posc = [0.0; 3];
        posc[ax] = v[0];
        posc[ay] = v[1];
        posc[a] = sgn * (sizeref[a] + 0.5 * v[2]);
        let t = mul_mv(matref, &posc);
        con[k] = PreContact {
            dist: v[2],
            pos: add(&t, posref),
            normal,
            tangent: [0.0; 3],
        };
    }
    naccept
}
