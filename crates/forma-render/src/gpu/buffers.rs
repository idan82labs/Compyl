//! Scene buffers on the device: packing into the WGSL layout, size checks against the
//! storage-binding limit, upload / in-place update, the accumulation buffer and readback.

use super::{mb, GpuContext, Scope};
use crate::scene::pack::{Params, TriRec};
use crate::scene::Prepared;
use wgpu::util::DeviceExt;

#[cfg(feature = "hw-rt")]
use super::hwrt::RtScene;

/// Bytes per pixel of the accumulation buffer (4 × vec4f).
const ACCUM_BYTES_PER_PIXEL: u64 = 64;

/// Scene buffers resident on the device, keyed by `(Prepared::id, Prepared::generation)`.
pub(crate) struct GpuScene {
    pub(crate) key: (u64, u64),
    pub(crate) sizes: [u64; 4],
    pub(crate) nodes: wgpu::Buffer,
    pub(crate) tris: wgpu::Buffer,
    pub(crate) table: wgpu::Buffer,
    pub(crate) accum: wgpu::Buffer,
    pub(crate) readback: wgpu::Buffer,
    pub(crate) params: wgpu::Buffer,
    pub(crate) bind_group: wgpu::BindGroup,
    #[cfg(feature = "hw-rt")]
    pub(crate) _rt: Option<RtScene>,
}

/// The material, light and emissive-triangle tables concatenated (offsets in `Params`),
/// padded to one element when empty (wgpu rejects empty bindings).
fn table_bytes(prep: &Prepared) -> Vec<u8> {
    let mut b = Vec::new();
    b.extend_from_slice(bytemuck::cast_slice(&prep.mats));
    b.extend_from_slice(bytemuck::cast_slice(&prep.lights));
    b.extend_from_slice(bytemuck::cast_slice(&prep.ltris));
    if b.is_empty() {
        b.resize(16, 0);
    }
    b
}

fn tri_bytes(prep: &Prepared) -> Vec<u8> {
    if prep.tris.is_empty() {
        bytemuck::bytes_of(&TriRec::default()).to_vec()
    } else {
        bytemuck::cast_slice(&prep.tris).to_vec()
    }
}

impl GpuContext {
    /// Check every buffer the scene needs against the storage-binding limit.
    fn check_sizes(&self, sizes: &[u64; 4]) -> Result<(), String> {
        let names = [
            "BVH nodes",
            "triangles",
            "material/light table",
            "accumulation buffer",
        ];
        for (n, &s) in names.iter().zip(sizes) {
            if s > self.max_binding {
                return Err(format!(
                    "FALLBACK: {n} need {:.1} MB, above the GPU storage-binding limit of {:.1} MB",
                    mb(s),
                    mb(self.max_binding)
                ));
            }
        }
        Ok(())
    }

    fn storage(&self, label: &str, data: &[u8]) -> wgpu::Buffer {
        self.device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(label),
                contents: data,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            })
    }

    /// Make the device copy of `prep` current: reuse, overwrite in place, or recreate.
    pub(super) fn sync<'a>(
        &self,
        slot: &'a mut Option<GpuScene>,
        prep: &Prepared,
    ) -> Result<&'a GpuScene, String> {
        let key = (prep.id, prep.generation);
        let pixels = u64::from(prep.width) * u64::from(prep.height);
        let table_len = std::mem::size_of_val(prep.mats.as_slice())
            + std::mem::size_of_val(prep.lights.as_slice())
            + std::mem::size_of_val(prep.ltris.as_slice());
        let sizes = [
            std::mem::size_of_val(prep.nodes.as_slice()) as u64,
            (std::mem::size_of::<TriRec>() * prep.tris.len().max(1)) as u64,
            table_len.max(16) as u64,
            pixels * ACCUM_BYTES_PER_PIXEL,
        ];
        self.check_sizes(&sizes)?;
        if slot.as_ref().is_some_and(|s| s.key == key) {
            return slot.as_ref().ok_or_else(|| "GPU cache".to_string());
        }
        let nodes = bytemuck::cast_slice::<_, u8>(&prep.nodes);
        let tris = tri_bytes(prep);
        let table = table_bytes(prep);
        let scope = Scope::push(&self.device);
        let reuse = slot
            .as_ref()
            .is_some_and(|s| s.sizes == sizes && !self.ray_query);
        if reuse {
            if let Some(s) = slot.as_mut() {
                self.queue.write_buffer(&s.nodes, 0, nodes);
                self.queue.write_buffer(&s.tris, 0, &tris);
                self.queue.write_buffer(&s.table, 0, &table);
                s.key = key;
            }
        } else {
            *slot = None;
            let nodes_b = self.storage("bvh nodes", nodes);
            let tris_b = self.storage("triangles", &tris);
            let table_b = self.storage("table", &table);
            let accum = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("accum"),
                size: sizes[3],
                usage: wgpu::BufferUsages::STORAGE
                    | wgpu::BufferUsages::COPY_SRC
                    | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            let readback = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("readback"),
                size: sizes[3],
                usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            let params = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("params"),
                size: std::mem::size_of::<Params>() as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            #[cfg(feature = "hw-rt")]
            let rt = if self.ray_query {
                Some(self.build_rt(prep)?)
            } else {
                None
            };
            #[cfg_attr(
                not(feature = "hw-rt"),
                expect(unused_mut, reason = "the TLAS entry is added for ray queries only")
            )]
            let mut entries = vec![
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: nodes_b.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: tris_b.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: table_b.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: accum.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: params.as_entire_binding(),
                },
            ];
            #[cfg(feature = "hw-rt")]
            if let Some(r) = &rt {
                entries.push(wgpu::BindGroupEntry {
                    binding: 5,
                    resource: r.tlas.as_binding(),
                });
            }
            if self.ray_query {
                // The ray-query kernel never reads BVH nodes, so its automatic layout has no
                // binding 0 (T-G3 failed on every adapter with ray queries).
                entries.retain(|e| e.binding != 0);
            }
            let bind_group = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("forma-render scene"),
                layout: &self.pipeline.get_bind_group_layout(0),
                entries: &entries,
            });
            *slot = Some(GpuScene {
                key,
                sizes,
                nodes: nodes_b,
                tris: tris_b,
                table: table_b,
                accum,
                readback,
                params,
                bind_group,
                #[cfg(feature = "hw-rt")]
                _rt: rt,
            });
        }
        scope.pop().map_err(|e| format!("upload: {e}"))?;
        slot.as_ref().ok_or_else(|| "upload failed".to_string())
    }

    pub(super) fn read_accum(&self, s: &GpuScene) -> Result<Vec<f32>, String> {
        let mut enc = self.device.create_command_encoder(&Default::default());
        enc.copy_buffer_to_buffer(&s.accum, 0, &s.readback, 0, s.sizes[3]);
        self.queue.submit([enc.finish()]);
        let slice = s.readback.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        self.wait()?;
        rx.recv()
            .map_err(|_| "readback callback dropped".to_string())?
            .map_err(|e| format!("readback map: {e}"))?;
        let out = {
            let data = slice
                .get_mapped_range()
                .map_err(|e| format!("readback range: {e}"))?;
            data.chunks_exact(4)
                .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
                .collect()
        };
        s.readback.unmap();
        Ok(out)
    }

    pub(super) fn clear_accum(&self, s: &GpuScene) {
        let mut enc = self.device.create_command_encoder(&Default::default());
        enc.clear_buffer(&s.accum, 0, None);
        self.queue.submit([enc.finish()]);
    }
}
