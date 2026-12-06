//! Analytic colliders for planes, spheres, capsules and cylinders.
//!
//! These follow MuJoCo 4.1's `engine_collision_primitive.c` (Apache-2.0, Copyright 2021
//! DeepMind Technologies Limited) operation for operation, so that each contact — count,
//! position, normal, distance and tangent hint — is the one MuJoCo produces, up to rounding.
//! Every collider takes the two geom frames (`pos`, row-major `mat` whose columns are the axes)
//! and MuJoCo sizes, writes up to its documented number of contacts and returns the count.
//! Normals point from geom 1 to geom 2.

use crate::contact::PreContact;
use crate::math::{
    add, add_scl, clip, col, cross, dot, mul_mv, normalize, scl, sqrt, sub, M3, MINVAL, V3,
};

/// Raw geom frame and size, as MuJoCo passes `pos`, `mat`, `size` to a collider.
#[derive(Clone, Copy, Debug)]
pub struct GeomFrame<'a> {
    pub pos: &'a V3,
    pub mat: &'a M3,
    pub size: &'a [f64; 3],
}

pub(crate) fn plane_sphere_raw(
    con: &mut PreContact,
    margin: f64,
    pos1: &V3,
    mat1: &M3,
    pos2: &V3,
    radius: f64,
) -> usize {
    let normal = col(mat1, 2);
    let tmp = sub(pos2, pos1);
    let cdist = dot(&tmp, &normal);
    if cdist > margin + radius {
        return 0;
    }
    con.normal = normal;
    con.dist = cdist - radius;
    let t = scl(&normal, -con.dist / 2.0 - radius);
    con.pos = add(pos2, &t);
    con.tangent = [0.0; 3];
    1
}

/// Plane : sphere (1 contact).
pub fn plane_sphere(con: &mut [PreContact], margin: f64, g1: GeomFrame, g2: GeomFrame) -> usize {
    plane_sphere_raw(&mut con[0], margin, g1.pos, g1.mat, g2.pos, g2.size[0])
}

/// Plane : capsule (up to 2 contacts, tangent along the capsule axis).
pub fn plane_capsule(con: &mut [PreContact], margin: f64, g1: GeomFrame, g2: GeomFrame) -> usize {
    let axis = col(g2.mat, 2);
    let segment = scl(&axis, g2.size[1]);
    let e1 = add(g2.pos, &segment);
    let n1 = plane_sphere_raw(&mut con[0], margin, g1.pos, g1.mat, &e1, g2.size[0]);
    let e2 = sub(g2.pos, &segment);
    let n2 = plane_sphere_raw(&mut con[n1], margin, g1.pos, g1.mat, &e2, g2.size[0]);
    if n1 > 0 {
        con[0].tangent = axis;
    }
    if n2 > 0 {
        con[n1].tangent = axis;
    }
    n1 + n2
}

/// Plane : cylinder (up to 4 contacts: the deepest rim point, the opposite cap's rim point and
/// two points at ±60° on the near rim).
pub fn plane_cylinder(con: &mut [PreContact], margin: f64, g1: GeomFrame, g2: GeomFrame) -> usize {
    let (pos1, mat1, pos2, mat2, size2) = (g1.pos, g1.mat, g2.pos, g2.mat, g2.size);
    let normal = col(mat1, 2);
    let mut axis = col(mat2, 2);
    let mut prjaxis = dot(&normal, &axis);
    if prjaxis > 0.0 {
        axis = scl(&axis, -1.0);
        prjaxis = -prjaxis;
    }
    let mut vec = sub(pos2, pos1);
    let dist0 = dot(&vec, &normal);
    let tmp = cross(&axis, &normal);
    vec = cross(&axis, &tmp);
    let eps_sqr = MINVAL * MINVAL;
    let len_sqr = dot(&vec, &vec);
    if len_sqr >= eps_sqr {
        let s = size2[0] / sqrt(len_sqr);
        vec = [vec[0] * s, vec[1] * s, vec[2] * s];
    } else {
        vec = [mat2[0] * size2[0], mat2[3] * size2[0], mat2[6] * size2[0]];
    }
    let prjvec = dot(&vec, &normal);
    axis = scl(&axis, size2[1]);
    prjaxis *= size2[1];

    let mut cnt = 0;
    if dist0 + prjaxis + prjvec <= margin {
        let d = dist0 + prjaxis + prjvec;
        let mut p = add(pos2, &vec);
        p = add(&p, &axis);
        p = add_scl(&p, &normal, -d * 0.5);
        con[cnt] = PreContact {
            dist: d,
            pos: p,
            normal,
            tangent: [0.0; 3],
        };
        cnt += 1;
    } else {
        return 0;
    }
    if dist0 - prjaxis + prjvec <= margin {
        let d = dist0 - prjaxis + prjvec;
        let mut p = add(pos2, &vec);
        p = sub(&p, &axis);
        p = add_scl(&p, &normal, -d * 0.5);
        con[cnt] = PreContact {
            dist: d,
            pos: p,
            normal,
            tangent: [0.0; 3],
        };
        cnt += 1;
    }
    let prjvec1 = -prjvec * 0.5;
    if dist0 + prjaxis + prjvec1 <= margin {
        let mut vec1 = cross(&vec, &axis);
        normalize(&mut vec1);
        vec1 = scl(&vec1, size2[0] * sqrt(3.0) / 2.0);
        let d = dist0 + prjaxis + prjvec1;
        let mut p = add(pos2, &vec1);
        p = add(&p, &axis);
        p = add_scl(&p, &vec, -0.5);
        p = add_scl(&p, &normal, -d * 0.5);
        con[cnt] = PreContact {
            dist: d,
            pos: p,
            normal,
            tangent: [0.0; 3],
        };
        cnt += 1;
        let mut p = sub(pos2, &vec1);
        p = add(&p, &axis);
        p = add_scl(&p, &vec, -0.5);
        p = add_scl(&p, &normal, -d * 0.5);
        con[cnt] = PreContact {
            dist: d,
            pos: p,
            normal,
            tangent: [0.0; 3],
        };
        cnt += 1;
    }
    cnt
}

/// Plane : box (up to 4 contacts: the deepest corners below the box centre).
pub fn plane_box(con: &mut [PreContact], margin: f64, g1: GeomFrame, g2: GeomFrame) -> usize {
    let (pos1, mat1, pos2, mat2, size2) = (g1.pos, g1.mat, g2.pos, g2.mat, g2.size);
    let norm = col(mat1, 2);
    let dif = sub(pos2, pos1);
    let dist = dot(&dif, &norm);
    let mut cnt = 0;
    for i in 0..8 {
        let v = [
            if i & 1 != 0 { size2[0] } else { -size2[0] },
            if i & 2 != 0 { size2[1] } else { -size2[1] },
            if i & 4 != 0 { size2[2] } else { -size2[2] },
        ];
        let corner = mul_mv(mat2, &v);
        let ldist = dot(&norm, &corner);
        if dist + ldist > margin || ldist > 0.0 {
            continue;
        }
        let d = dist + ldist;
        let c = add(&corner, pos2);
        let off = scl(&norm, -d / 2.0);
        con[cnt] = PreContact {
            dist: d,
            pos: add(&c, &off),
            normal: norm,
            tangent: [0.0; 3],
        };
        cnt += 1;
        if cnt >= 4 {
            return 4;
        }
    }
    cnt
}

#[expect(
    clippy::too_many_arguments,
    reason = "the raw collider signature of the reference"
)]
pub(crate) fn sphere_sphere_raw(
    con: &mut PreContact,
    margin: f64,
    pos1: &V3,
    mat1: &M3,
    r1: f64,
    pos2: &V3,
    mat2: &M3,
    r2: f64,
) -> usize {
    let dif = sub(pos1, pos2);
    let cdist_sqr = dot(&dif, &dif);
    let min_dist = margin + r1 + r2;
    if cdist_sqr > min_dist * min_dist {
        return 0;
    }
    con.dist = sqrt(cdist_sqr) - r1 - r2;
    let mut n = sub(pos2, pos1);
    let len = normalize(&mut n);
    if len < MINVAL {
        n = cross(&col(mat1, 2), &col(mat2, 2));
        normalize(&mut n);
    }
    con.normal = n;
    let p = scl(&n, r1 + con.dist / 2.0);
    con.pos = add(&p, pos1);
    con.tangent = [0.0; 3];
    1
}

/// Sphere : sphere (1 contact).
pub fn sphere_sphere(con: &mut [PreContact], margin: f64, g1: GeomFrame, g2: GeomFrame) -> usize {
    sphere_sphere_raw(
        &mut con[0],
        margin,
        g1.pos,
        g1.mat,
        g1.size[0],
        g2.pos,
        g2.mat,
        g2.size[0],
    )
}

/// Sphere : capsule (1 contact).
pub fn sphere_capsule(con: &mut [PreContact], margin: f64, g1: GeomFrame, g2: GeomFrame) -> usize {
    let len = g2.size[1];
    let axis = col(g2.mat, 2);
    let vec = sub(g1.pos, g2.pos);
    let x = clip(dot(&axis, &vec), -len, len);
    let mut v = scl(&axis, x);
    v = add(&v, g2.pos);
    sphere_sphere_raw(
        &mut con[0],
        margin,
        g1.pos,
        g1.mat,
        g1.size[0],
        &v,
        g2.mat,
        g2.size[0],
    )
}

/// Sphere : cylinder (1 contact: side, cap or rim).
pub fn sphere_cylinder(con: &mut [PreContact], margin: f64, g1: GeomFrame, g2: GeomFrame) -> usize {
    let (pos1, mat1, size1, pos2, mat2, size2) = (g1.pos, g1.mat, g1.size, g2.pos, g2.mat, g2.size);
    let radius = size2[0];
    let height = size2[1];
    let axis = col(mat2, 2);
    let vec = sub(pos1, pos2);
    let x = dot(&axis, &vec);
    let a_proj = scl(&axis, x);
    let p_proj = sub(&vec, &a_proj);
    let p_proj_sqr = dot(&p_proj, &p_proj);
    let mut collide_side = x.abs() < height;
    let mut collide_cap = p_proj_sqr < radius * radius;
    if collide_side && collide_cap {
        let dist_cap = height - x.abs();
        let dist_radius = radius - sqrt(p_proj_sqr);
        if dist_cap < dist_radius {
            collide_side = false;
        } else {
            collide_cap = false;
        }
    }
    if collide_side {
        let c = add(&a_proj, pos2);
        return sphere_sphere_raw(
            &mut con[0],
            margin,
            pos1,
            mat1,
            size1[0],
            &c,
            mat2,
            size2[0],
        );
    }
    if collide_cap {
        let flipmat: M3 = [
            -mat2[0], mat2[1], -mat2[2], -mat2[3], mat2[4], -mat2[5], -mat2[6], mat2[7], -mat2[8],
        ];
        let (pos_cap, mat_cap) = if x > 0.0 {
            (add_scl(pos2, &axis, height), *mat2)
        } else {
            (add_scl(pos2, &axis, -height), flipmat)
        };
        let n = plane_sphere_raw(&mut con[0], margin, &pos_cap, &mat_cap, pos1, size1[0]);
        if n > 0 {
            con[0].normal = scl(&con[0].normal, -1.0);
        }
        return n;
    }
    let pp = scl(&p_proj, size2[0] / sqrt(p_proj_sqr));
    let mut v = scl(&axis, if x > 0.0 { height } else { -height });
    v = add(&v, &pp);
    v = add(&v, pos2);
    sphere_sphere_raw(&mut con[0], margin, pos1, mat1, size1[0], &v, mat2, 0.0)
}

/// Capsule : capsule (1 contact, or 2 when the axes are parallel within 0.006°).
pub fn capsule_capsule(con: &mut [PreContact], margin: f64, g1: GeomFrame, g2: GeomFrame) -> usize {
    let (pos1, mat1, size1, pos2, mat2, size2) = (g1.pos, g1.mat, g1.size, g2.pos, g2.mat, g2.size);
    let axis1 = [mat1[2] * size1[1], mat1[5] * size1[1], mat1[8] * size1[1]];
    let axis2 = [mat2[2] * size2[1], mat2[5] * size2[1], mat2[8] * size2[1]];
    let p1 = sub(pos1, &axis1);
    let p2 = add(pos1, &axis1);
    let q1 = sub(pos2, &axis2);
    let q2 = add(pos2, &axis2);
    let mut w = [0.0; 4];
    let n = seg_weights(&mut w, &p1, &p2, &q1, &q2);
    let mut ncon = 0;
    for i in 0..n {
        let mut v1 = [0.0; 3];
        let mut v2 = [0.0; 3];
        for k in 0..3 {
            v1[k] = p1[k] + w[2 * i] * (p2[k] - p1[k]);
            v2[k] = q1[k] + w[2 * i + 1] * (q2[k] - q1[k]);
        }
        ncon += sphere_sphere_raw(
            &mut con[ncon],
            margin,
            &v1,
            mat1,
            size1[0],
            &v2,
            mat2,
            size2[0],
        );
    }
    ncon
}

fn clamp_seg(w: &mut [f64], s: f64, t: f64, s0: f64, s1: f64) {
    if t < 0.0 {
        w[0] = clip(s0, 0.0, 1.0);
        w[1] = 0.0;
    } else if t > 1.0 {
        w[0] = clip(s1, 0.0, 1.0);
        w[1] = 1.0;
    } else {
        w[0] = s;
        w[1] = t;
    }
}

/// Barycentric weights `{s1, t1, s2, t2}` of the closest points of segments `ab` and `cd`
/// (MuJoCo's `mjc_segWeights`); returns 2 for (near-)parallel segments.
pub fn seg_weights(w: &mut [f64; 4], a: &V3, b: &V3, c: &V3, d: &V3) -> usize {
    let sin2 = 1e-8;
    let ab = sub(b, a);
    let cd = sub(d, c);
    let ca = sub(a, c);
    let dot1 = dot(&ab, &ab);
    let dot2 = dot(&cd, &cd);
    let dot3 = dot(&cd, &ca);
    let dot4 = dot(&ab, &ca);
    let dot5 = dot(&ab, &cd);
    if dot1 <= MINVAL && dot2 <= MINVAL {
        w[0] = 0.0;
        w[1] = 0.0;
        return 1;
    }
    if dot1 <= MINVAL {
        w[0] = 0.0;
        w[1] = clip(dot3 / dot2, 0.0, 1.0);
        return 1;
    }
    if dot2 <= MINVAL {
        w[0] = clip(-dot4 / dot1, 0.0, 1.0);
        w[1] = 0.0;
        return 1;
    }
    let s0 = -dot4 / dot1;
    let s1 = (dot5 - dot4) / dot1;
    let cr = cross(&ab, &cd);
    let det = dot(&cr, &cr);
    if det > sin2 * dot1 * dot2 {
        let cross_ca = cross(&cd, &ca);
        let s = clip(dot(&cr, &cross_ca) / det, 0.0, 1.0);
        clamp_seg(&mut w[0..2], s, (dot5 * s + dot3) / dot2, s0, s1);
        return 1;
    }
    clamp_seg(&mut w[0..2], 0.0, dot3 / dot2, s0, s1);
    clamp_seg(&mut w[2..4], 1.0, (dot5 + dot3) / dot2, s0, s1);
    2
}
