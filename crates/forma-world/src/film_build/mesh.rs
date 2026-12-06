//! Shading layout (smooth/flat split) and topology keys shared by rigid and skinned meshes.

use std::sync::Arc;

use crate::math::V3;

use super::skin::{to_f32, vertex_normals_masked};

/// How a source mesh becomes a [`crate::film::FrameMesh`]: Blender shades smooth faces with
/// vertex normals and flat faces with the face normal. All-smooth meshes keep their
/// vertices; all-flat meshes keep them and carry no normals; mixed meshes get private
/// copies of the corners of flat faces so both kinds can share one normal array.
#[expect(
    clippy::rc_buffer,
    reason = "shared with `film::FrameMesh`, whose fields are `Arc<Vec<_>>`"
)]
#[derive(Clone, Debug)]
pub(crate) struct ShadeLayout {
    /// Output vertex → source vertex (`None`: identity).
    pub src: Option<Arc<Vec<u32>>>,
    pub tris: Arc<Vec<[u32; 3]>>,
    pub kind: ShadeKind,
    /// Per output triangle: smooth? (only for `Mixed`).
    smooth: Option<Arc<Vec<bool>>>,
    pub topology_key: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ShadeKind {
    Smooth,
    Flat,
    Mixed,
}

impl ShadeLayout {
    pub fn new(
        n_verts: usize,
        tris: &[[u32; 3]],
        smooth: Option<&[bool]>,
        default_smooth: bool,
    ) -> Self {
        let flags: Vec<bool> = match smooth {
            Some(s) if s.len() == tris.len() => s.to_vec(),
            _ => vec![default_smooth; tris.len()],
        };
        let n_smooth = flags.iter().filter(|&&b| b).count();
        let kind = if n_smooth == tris.len() && !tris.is_empty() {
            ShadeKind::Smooth
        } else if n_smooth == 0 {
            ShadeKind::Flat
        } else {
            ShadeKind::Mixed
        };
        let (src, out_tris, n_out) = if kind == ShadeKind::Mixed {
            let mut src: Vec<u32> = (0..n_verts as u32).collect();
            let mut out = Vec::with_capacity(tris.len());
            for (t, &s) in tris.iter().zip(&flags) {
                if s {
                    out.push(*t);
                } else {
                    let base = src.len() as u32;
                    src.extend_from_slice(t);
                    out.push([base, base + 1, base + 2]);
                }
            }
            let n = src.len();
            (Some(Arc::new(src)), out, n)
        } else {
            (None, tris.to_vec(), n_verts)
        };
        let topology_key = topology_key(n_out, &out_tris);
        Self {
            src,
            tris: Arc::new(out_tris),
            kind,
            smooth: (kind == ShadeKind::Mixed).then(|| Arc::new(flags)),
            topology_key,
        }
    }

    /// Output positions from source positions.
    pub fn expand(&self, p: &[V3]) -> Vec<V3> {
        match &self.src {
            None => p.to_vec(),
            Some(s) => s.iter().map(|&i| p[i as usize]).collect(),
        }
    }

    /// Shading normals for output positions `p` (already expanded), `None` for flat meshes.
    pub fn normals(&self, p: &[V3]) -> Option<Vec<[f32; 3]>> {
        match self.kind {
            ShadeKind::Flat => None,
            ShadeKind::Smooth => Some(vertex_normals_masked(p, &self.tris, None)),
            ShadeKind::Mixed => {
                let mask = self.smooth.as_deref().map(Vec::as_slice);
                let mut n = vertex_normals_masked(p, &self.tris, mask);
                for (t, &s) in self.tris.iter().zip(mask.unwrap_or(&[])) {
                    if !s {
                        let [a, b, c] = t.map(|i| p[i as usize]);
                        let f = to_f32((b - a).cross(c - a).normalize_or(V3::Z));
                        for &i in t {
                            n[i as usize] = f;
                        }
                    }
                }
                Some(n)
            }
        }
    }
}

/// FNV-1a over the vertex count and the triangle list: equal keys ⇔ equal topology.
pub(crate) fn topology_key(n_verts: usize, tris: &[[u32; 3]]) -> u64 {
    const PRIME: u64 = 0x0000_0100_0000_01b3;
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mut eat = |bytes: &[u8]| {
        for &b in bytes {
            h ^= u64::from(b);
            h = h.wrapping_mul(PRIME);
        }
    };
    eat(&(n_verts as u64).to_le_bytes());
    eat(&(tris.len() as u64).to_le_bytes());
    for t in tris {
        for i in t {
            eat(&i.to_le_bytes());
        }
    }
    h
}

/// film/2 per-corner attributes of one rigid object, in the loader's mesh-local frame
/// (object matrix `K` applied, corners permuted like the triangles of mirrored objects), plus
/// the world-space copy at the rest pose (materials track).
#[expect(
    clippy::rc_buffer,
    reason = "shared with `film::MeshSurface`, whose fields are `Arc<Vec<_>>`"
)]
#[derive(Clone, Debug)]
pub(crate) struct CornerSurface {
    uv_sets: Vec<crate::film::UvSet>,
    local_tangents: Option<Vec<[f32; 4]>>,
    colors: Option<Arc<Vec<[f32; 4]>>>,
    rest: Arc<crate::film::MeshSurface>,
}

impl CornerSurface {
    /// `uv_names`: the scene's UV map order ([`crate::bridge::materials::SurfaceDump`]).
    /// Returns the surface and machine codes for anything approximated.
    pub fn new(
        c: &crate::bridge::materials::CornerDump,
        obj: Option<&crate::bridge::materials::ObjectSurface>,
        uv_names: &[String],
        rest: &crate::math::Pose,
    ) -> (Self, Vec<String>) {
        let mut codes = c.codes.clone();
        let mirrored = obj.is_some_and(|o| o.mirrored);
        let perm = |i: usize| -> usize {
            if mirrored {
                let (t, k) = (i / 3, i % 3);
                3 * t + [0, 2, 1][k]
            } else {
                i
            }
        };
        let permute =
            |v: &[[f32; 2]]| -> Vec<[f32; 2]> { (0..v.len()).map(|i| v[perm(i)]).collect() };
        let mut uv_sets = Vec::with_capacity(uv_names.len());
        for (i, name) in uv_names.iter().enumerate() {
            let src = if i == 0 {
                c.uv.first()
            } else {
                c.uv.iter().find(|(n, _)| n == name)
            };
            let src = match src {
                Some(s) => s,
                None => {
                    if !c.uv.is_empty() {
                        codes.push(format!("UV_MAP_MISSING:{name}"));
                    }
                    match c.uv.first() {
                        Some(s) => s,
                        None => continue,
                    }
                }
            };
            uv_sets.push(crate::film::UvSet {
                name: src.0.clone(),
                uv: Arc::new(permute(&src.1)),
            });
        }
        let k = obj.map_or([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], |o| o.k);
        let local_tangents = c.tangents.as_ref().map(|t| {
            (0..t.len())
                .map(|i| {
                    let a = t[perm(i)];
                    let v = V3::new(f64::from(a[0]), f64::from(a[1]), f64::from(a[2]));
                    // Cycles: object_dir_transform (the full matrix; here K, the rotation is
                    // applied per frame), then normalise; the sign flips for mirrored objects.
                    let kv = V3::new(
                        k[0][0] * v.x + k[0][1] * v.y + k[0][2] * v.z,
                        k[1][1] * v.y + k[1][2] * v.z,
                        k[2][2] * v.z,
                    )
                    .normalize_or_zero();
                    let w = if mirrored { -a[3] } else { a[3] };
                    [kv.x as f32, kv.y as f32, kv.z as f32, w]
                })
                .collect::<Vec<_>>()
        });
        let colors = c.colors.as_ref().map(|col| {
            if mirrored {
                Arc::new((0..col.len()).map(|i| col[perm(i)]).collect())
            } else {
                Arc::clone(col)
            }
        });
        let mut out = Self {
            uv_sets,
            local_tangents,
            colors,
            rest: Arc::new(crate::film::MeshSurface {
                uv_sets: Vec::new(),
                tangents: None,
                colors: None,
            }),
        };
        out.rest = out.world(rest);
        (out, codes)
    }

    /// World-space copy at `pose`.
    pub fn world(&self, pose: &crate::math::Pose) -> Arc<crate::film::MeshSurface> {
        Arc::new(crate::film::MeshSurface {
            uv_sets: self.uv_sets.clone(),
            tangents: self.local_tangents.as_ref().map(|t| {
                Arc::new(
                    t.iter()
                        .map(|a| {
                            let r = pose.rotation
                                * V3::new(f64::from(a[0]), f64::from(a[1]), f64::from(a[2]));
                            [r.x as f32, r.y as f32, r.z as f32, a[3]]
                        })
                        .collect(),
                )
            }),
            colors: self.colors.as_ref().map(Arc::clone),
        })
    }

    /// The rest-pose copy (shared by every frame that leaves the object there).
    pub fn rest(&self) -> Arc<crate::film::MeshSurface> {
        Arc::clone(&self.rest)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mixed_layout_splits_flat_faces_only() {
        let tris = [[0, 1, 2], [0, 2, 3]];
        let l = ShadeLayout::new(4, &tris, Some(&[true, false]), true);
        assert_eq!(l.kind, ShadeKind::Mixed);
        assert_eq!(l.tris[0], [0, 1, 2]);
        assert_eq!(l.tris[1], [4, 5, 6]);
        let p = [
            V3::new(0.0, 0.0, 0.0),
            V3::new(1.0, 0.0, 0.0),
            V3::new(1.0, 1.0, 0.0),
            V3::new(0.0, 1.0, 0.0),
        ];
        let q = l.expand(&p);
        assert_eq!(q.len(), 7);
        let n = l.normals(&q).expect("mixed meshes carry normals");
        assert!((n[5][2] - 1.0).abs() < 1e-6);
        let flat = ShadeLayout::new(4, &tris, Some(&[false, false]), true);
        assert!(flat.normals(&p).is_none());
        assert_ne!(l.topology_key, flat.topology_key);
    }
}
