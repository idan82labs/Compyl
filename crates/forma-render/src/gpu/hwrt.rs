//! Hardware ray-query path (feature `hw-rt`): driver-built BLAS/TLAS over the packed
//! triangles. Only compiled with `hw-rt`; only used when the adapter exposes ray queries.

use super::GpuContext;
use crate::scene::Prepared;
use wgpu::util::DeviceExt;

pub(crate) struct RtScene {
    _vertices: wgpu::Buffer,
    _blas: wgpu::Blas,
    pub(super) tlas: wgpu::Tlas,
}

impl GpuContext {
    /// Driver-built BLAS (one triangle list in BVH order, so `primitive_index` indexes
    /// `tris`) and a single-instance TLAS.
    pub(super) fn build_rt(&self, prep: &Prepared) -> Result<RtScene, String> {
        let mut verts: Vec<[f32; 3]> = Vec::with_capacity(prep.tris.len().max(1) * 3);
        for t in &prep.tris {
            for p in [t.v0, t.v0 + t.e1, t.v0 + t.e2] {
                verts.push(p.arr());
            }
        }
        if verts.is_empty() {
            verts.resize(3, [0.0; 3]); // degenerate placeholder; the shader skips traversal
        }
        let vb = self
            .device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("blas vertices"),
                contents: bytemuck::cast_slice(&verts),
                usage: wgpu::BufferUsages::BLAS_INPUT,
            });
        let size = wgpu::BlasTriangleGeometrySizeDescriptor {
            vertex_format: wgpu::VertexFormat::Float32x3,
            vertex_count: verts.len() as u32,
            index_format: None,
            index_count: None,
            flags: wgpu::AccelerationStructureGeometryFlags::OPAQUE,
        };
        let blas = self.device.create_blas(
            &wgpu::CreateBlasDescriptor {
                label: Some("forma-render blas"),
                flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE,
                update_mode: wgpu::AccelerationStructureUpdateMode::Build,
            },
            wgpu::BlasGeometrySizeDescriptors::Triangles {
                descriptors: vec![size.clone()],
            },
        );
        let mut tlas = self.device.create_tlas(&wgpu::CreateTlasDescriptor {
            label: Some("forma-render tlas"),
            max_instances: 1,
            flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE,
            update_mode: wgpu::AccelerationStructureUpdateMode::Build,
        });
        tlas[0] = Some(wgpu::TlasInstance::from_blas_untransformed(&blas));
        let mut enc = self.device.create_command_encoder(&Default::default());
        enc.build_acceleration_structures(
            std::iter::once(&wgpu::BlasBuildEntry {
                blas: &blas,
                geometry: wgpu::BlasGeometries::TriangleGeometries(vec![
                    wgpu::BlasTriangleGeometry {
                        size: &size,
                        vertex_buffer: &vb,
                        first_vertex: 0,
                        vertex_stride: 12,
                        index_buffer: None,
                        first_index: None,
                        transform_buffer: None,
                        transform_buffer_offset: None,
                    },
                ]),
            }),
            std::iter::once(&tlas),
        );
        self.queue.submit([enc.finish()]);
        self.wait()?;
        Ok(RtScene {
            _vertices: vb,
            _blas: blas,
            tlas,
        })
    }
}

/// Hardware acceleration structures of a two-level scene: one BLAS per unique mesh (BVH leaf
/// order, so `primitive_index` is the BLAS slot), static until the meshes change.
pub(crate) struct RtBlases {
    _verts: Vec<wgpu::Buffer>,
    pub(super) blas: Vec<Option<wgpu::Blas>>,
}

impl GpuContext {
    /// Build one driver BLAS per BLAS of `two` (empty meshes get none).
    pub(super) fn build_rt_blases(
        &self,
        two: &crate::accel::tlas::TwoLevel,
    ) -> Result<RtBlases, String> {
        let mut verts_bufs = Vec::new();
        let mut blases = Vec::new();
        let mut sizes = Vec::new();
        for b in &two.blas {
            if b.tris.is_empty() {
                blases.push(None);
                sizes.push(None);
                verts_bufs.push(None);
                continue;
            }
            let mut v: Vec<[f32; 3]> = Vec::with_capacity(b.tris.len() * 3);
            for t in &b.tris {
                for p in [t.v0, t.v0 + t.e1, t.v0 + t.e2] {
                    v.push(p.arr());
                }
            }
            let vb = self
                .device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("blas vertices (two-level)"),
                    contents: bytemuck::cast_slice(&v),
                    usage: wgpu::BufferUsages::BLAS_INPUT,
                });
            let size = wgpu::BlasTriangleGeometrySizeDescriptor {
                vertex_format: wgpu::VertexFormat::Float32x3,
                vertex_count: v.len() as u32,
                index_format: None,
                index_count: None,
                flags: wgpu::AccelerationStructureGeometryFlags::OPAQUE,
            };
            let blas = self.device.create_blas(
                &wgpu::CreateBlasDescriptor {
                    label: Some("forma-render blas (mesh)"),
                    flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE,
                    update_mode: wgpu::AccelerationStructureUpdateMode::Build,
                },
                wgpu::BlasGeometrySizeDescriptors::Triangles {
                    descriptors: vec![size.clone()],
                },
            );
            blases.push(Some(blas));
            sizes.push(Some(size));
            verts_bufs.push(Some(vb));
        }
        let geos: Vec<(usize, Vec<wgpu::BlasTriangleGeometry<'_>>)> = (0..blases.len())
            .filter_map(|k| {
                let (Some(size), Some(vb)) = (sizes[k].as_ref(), verts_bufs[k].as_ref()) else {
                    return None;
                };
                Some((
                    k,
                    vec![wgpu::BlasTriangleGeometry {
                        size,
                        vertex_buffer: vb,
                        first_vertex: 0,
                        vertex_stride: 12,
                        index_buffer: None,
                        first_index: None,
                        transform_buffer: None,
                        transform_buffer_offset: None,
                    }],
                ))
            })
            .collect();
        let entries: Vec<wgpu::BlasBuildEntry<'_>> = geos
            .into_iter()
            .filter_map(|(k, g)| {
                blases[k].as_ref().map(|blas| wgpu::BlasBuildEntry {
                    blas,
                    geometry: wgpu::BlasGeometries::TriangleGeometries(g),
                })
            })
            .collect();
        let mut enc = self.device.create_command_encoder(&Default::default());
        enc.build_acceleration_structures(entries.iter(), std::iter::empty());
        self.queue.submit([enc.finish()]);
        self.wait()?;
        Ok(RtBlases {
            _verts: verts_bufs.into_iter().flatten().collect(),
            blas: blases,
        })
    }

    /// TLAS over the visible instances (TLAS leaf order), each with its forward transform and
    /// its slot as custom data. Rebuilt whenever transforms change (no refit on any backend).
    pub(super) fn build_rt_tlas(
        &self,
        two: &crate::accel::tlas::TwoLevel,
        b: &RtBlases,
    ) -> Result<wgpu::Tlas, String> {
        let n = two.insts.len();
        if n >= 1 << 24 {
            return Err(format!(
                "FALLBACK: {n} instances exceed the 2^24 custom-data range of hardware instances"
            ));
        }
        let mut tlas = self.device.create_tlas(&wgpu::CreateTlasDescriptor {
            label: Some("forma-render tlas (instances)"),
            max_instances: n.max(1) as u32,
            flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE,
            update_mode: wgpu::AccelerationStructureUpdateMode::Build,
        });
        for (slot, r) in two.insts.iter().enumerate() {
            let Some(blas) = b.blas.get(r.blas as usize).and_then(Option::as_ref) else {
                continue;
            };
            let f = two.fwd[r.id as usize].m;
            let xf = [
                f[0][0], f[0][1], f[0][2], f[0][3], f[1][0], f[1][1], f[1][2], f[1][3], f[2][0],
                f[2][1], f[2][2], f[2][3],
            ];
            tlas[slot] = Some(wgpu::TlasInstance::new(
                blas,
                xf,
                slot as u32,
                0xff,
                0,
                wgpu::AccelerationStructureInstanceFlags::empty(),
            ));
        }
        let mut enc = self.device.create_command_encoder(&Default::default());
        enc.build_acceleration_structures(std::iter::empty(), std::iter::once(&tlas));
        self.queue.submit([enc.finish()]);
        self.wait()?;
        Ok(tlas)
    }
}
