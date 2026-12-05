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
