//! Our own skinning: linear blend (LBS) and dual-quaternion (DQS, Kavan et al. 2008) over the
//! figure's normalised weights.

use crate::math::{Quat, Xform, V3};
use crate::rig::{Skeleton, SkinWeights};

/// A pose: per bone, a rotation in armature space about the bone's rest head, applied on top
/// of its parent's motion (identity = rest). `root` moves the whole armature.
#[derive(Clone, Debug)]
pub struct Pose {
    pub delta: Vec<Quat>,
    pub root: Xform,
}

impl Pose {
    pub fn rest(n: usize) -> Pose {
        Pose {
            delta: vec![Quat::IDENTITY; n],
            root: Xform::IDENTITY,
        }
    }
}

/// Skinning transforms `posed_from_rest` per bone.
pub fn matrices(skel: &Skeleton, pose: &Pose) -> Vec<Xform> {
    let mut out: Vec<Xform> = Vec::with_capacity(skel.bones.len());
    for (i, b) in skel.bones.iter().enumerate() {
        let r = pose.delta.get(i).copied().unwrap_or(Quat::IDENTITY);
        // T(h) R T(−h)
        let local = Xform::new(r, b.head - r.rotate(b.head));
        let parent = match b.parent {
            Some(p) => out[p],
            None => pose.root,
        };
        out.push(parent * local);
    }
    out
}

/// Linear blend skinning.
pub fn lbs(pos: &[V3], w: &SkinWeights, m: &[Xform]) -> Vec<V3> {
    (0..pos.len())
        .map(|v| {
            let mut s = V3::ZERO;
            for (b, wt) in w.of(v) {
                s += m[b].apply(pos[v]) * wt;
            }
            s
        })
        .collect()
}

/// Unit dual quaternion `real + ε dual`.
#[derive(Clone, Copy, Debug)]
struct Dq {
    r: Quat,
    d: Quat,
}

fn qscale(q: Quat, s: f64) -> Quat {
    Quat {
        w: q.w * s,
        x: q.x * s,
        y: q.y * s,
        z: q.z * s,
    }
}

fn qadd(a: Quat, b: Quat) -> Quat {
    Quat {
        w: a.w + b.w,
        x: a.x + b.x,
        y: a.y + b.y,
        z: a.z + b.z,
    }
}

fn to_dq(x: &Xform) -> Dq {
    let r = x.rot.normalize();
    let t = Quat {
        w: 0.0,
        x: x.trans.x,
        y: x.trans.y,
        z: x.trans.z,
    };
    Dq {
        r,
        d: qscale(t * r, 0.5),
    }
}

/// Dual-quaternion skinning (sign-aligned to the strongest influence, then normalised).
pub fn dqs(pos: &[V3], w: &SkinWeights, m: &[Xform]) -> Vec<V3> {
    let dqs: Vec<Dq> = m.iter().map(to_dq).collect();
    (0..pos.len()).map(|v| dq_blend(pos, w, &dqs, v)).collect()
}

/// Dual-quaternion skinning of the listed vertices only (same result as [`dqs`] there).
pub fn dqs_subset(pos: &[V3], w: &SkinWeights, m: &[Xform], verts: &[usize]) -> Vec<V3> {
    let dqs: Vec<Dq> = m.iter().map(to_dq).collect();
    verts.iter().map(|&v| dq_blend(pos, w, &dqs, v)).collect()
}

fn dq_blend(pos: &[V3], w: &SkinWeights, dqs: &[Dq], v: usize) -> V3 {
    let mut acc_r = Quat {
        w: 0.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    let mut acc_d = acc_r;
    let mut pivot: Option<Quat> = None;
    for (b, wt) in w.of(v) {
        let q = dqs[b];
        let p = *pivot.get_or_insert(q.r);
        let s = if p.dot(q.r) < 0.0 { -wt } else { wt };
        acc_r = qadd(acc_r, qscale(q.r, s));
        acc_d = qadd(acc_d, qscale(q.d, s));
    }
    let n = (acc_r.dot(acc_r)).sqrt();
    if n < 1e-12 {
        return pos[v];
    }
    let r = qscale(acc_r, 1.0 / n);
    let d = qscale(acc_d, 1.0 / n);
    // t = 2 d r*
    let t = d * r.conj();
    r.rotate(pos[v]) + V3::new(2.0 * t.x, 2.0 * t.y, 2.0 * t.z)
}

/// Area-weighted vertex normals of a triangle mesh.
pub fn normals(pos: &[V3], tris: &[[u32; 3]]) -> Vec<V3> {
    let mut n = vec![V3::ZERO; pos.len()];
    for t in tris {
        let a = pos[t[0] as usize];
        let b = pos[t[1] as usize];
        let c = pos[t[2] as usize];
        let f = (b - a).cross(c - a);
        for &i in t {
            n[i as usize] += f;
        }
    }
    n.into_iter().map(|x| x.normalize_or(V3::Z)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Xform;

    #[test]
    fn dq_round_trip_rigid() {
        let x = Xform::new(
            Quat::from_axis_angle(V3::new(0.2, 1.0, -0.4), 1.3),
            V3::new(0.3, -0.2, 0.9),
        );
        let w = SkinWeights {
            start: vec![0, 1],
            bone: vec![0],
            weight: vec![1.0],
        };
        let p = [V3::new(0.1, 0.5, -0.3)];
        let a = dqs(&p, &w, &[x]);
        let b = x.apply(p[0]);
        assert!((a[0] - b).length() < 1e-12, "{:?} {:?}", a[0], b);
    }
}
