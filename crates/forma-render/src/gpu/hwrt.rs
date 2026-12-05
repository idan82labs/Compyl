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
