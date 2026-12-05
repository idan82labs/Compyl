//! The dispatch loop: one compute dispatch per sample (time-budgeted batches), readback into
//! the CPU accumulator layout, and the test entry points.

use super::buffers::GpuScene;
use super::{panic_text, GpuContext, Scope};
use crate::integrator::cpu::PixAcc;
use crate::math::v3;
use crate::scene::pack::Params;
use crate::scene::Prepared;
use std::time::Instant;

impl GpuContext {
    fn dispatch(
        &self,
        s: &GpuScene,
        pipeline: &wgpu::ComputePipeline,
        bg: &wgpu::BindGroup,
        p: &Params,
    ) {
        self.queue.write_buffer(&s.params, 0, bytemuck::bytes_of(p));
        let mut enc = self.device.create_command_encoder(&Default::default());
        {
            let mut cp = enc.begin_compute_pass(&Default::default());
            cp.set_pipeline(pipeline);
            cp.set_bind_group(0, bg, &[]);
            cp.dispatch_workgroups(p.w.div_ceil(8), p.h.div_ceil(8), 1);
        }
        self.queue.submit([enc.finish()]);
    }

    /// Render `spp` samples (fewer if `deadline` passes). Returns accumulators, samples taken
    /// and rays traced.
    pub fn render(
        &self,
        prep: &Prepared,
        params: &Params,
        spp: u32,
        deadline: Option<Instant>,
    ) -> Result<(Vec<PixAcc>, u32, u64), String> {
        match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            self.render_inner(prep, params, spp, deadline)
        })) {
            Ok(r) => r,
            Err(p) => Err(format!("wgpu panicked: {}", panic_text(p.as_ref()))),
        }
    }

    fn render_inner(
        &self,
        prep: &Prepared,
        params: &Params,
        spp: u32,
        deadline: Option<Instant>,
    ) -> Result<(Vec<PixAcc>, u32, u64), String> {
        if prep.inst.is_some() {
            return self.render_two_level(prep, params, spp, deadline);
        }
        self.take_errors()?;
        let mut slot = self
            .cache
            .lock()
            .map_err(|_| "GPU cache poisoned".to_string())?;
        let s = self.sync(&mut slot, prep)?;
        let scope = Scope::push(&self.device);
        self.clear_accum(s);
        let mut p = *params;
        let mut done = 0u32;
        let mut step = 1u32;
        while done < spp {
            let t = Instant::now();
            let s1 = match deadline {
                Some(_) => (done + step).min(spp),
                None => spp,
            };
            for si in done..s1 {
                p.sample_index = si;
                self.dispatch(s, &self.pipeline, &s.bind_group, &p);
            }
            self.wait()?;
            let dt = t.elapsed().as_secs_f64() / f64::from(s1 - done);
            done = s1;
            let Some(deadline) = deadline else { break };
            let now = Instant::now();
            if now >= deadline {
                break;
            }
            let left = (deadline - now).as_secs_f64();
            let fit = (left / dt.max(1e-9)).floor() as u32;
            if fit == 0 {
                break;
            }
            step = ((0.25 * left / dt.max(1e-9)) as u32).clamp(1, fit);
        }
        let raw = self.read_accum(s)?;
        scope.pop().map_err(|e| format!("render: {e}"))?;
        self.take_errors()?;
        let mut rays = 0f64;
        let acc = raw
            .chunks_exact(16)
            .map(|c| {
                rays += f64::from(c[12]);
                PixAcc {
                    color: v3(c[0], c[1], c[2]),
                    lum2: c[3],
                    albedo: v3(c[4], c[5], c[6]),
                    depth: c[7],
                    normal: v3(c[8], c[9], c[10]),
                    id: c[11].to_bits(),
                    rays: c[12],
                }
            })
            .collect();
        Ok((acc, done, rays as u64))
    }

    /// Run a test entry point of the kernel (`debug_camera`, `debug_rng`) over a `w × h` grid
    /// and return the four `vec4f` written per pixel. For tests; not part of rendering.
    #[doc(hidden)]
    pub fn debug_dispatch(
        &self,
        prep: &Prepared,
        entry: &str,
        params: &Params,
    ) -> Result<Vec<[f32; 4]>, String> {
        let mut slot = self
            .cache
            .lock()
            .map_err(|_| "GPU cache poisoned".to_string())?;
        let s = self.sync(&mut slot, prep)?;
        let scope = Scope::push(&self.device);
        let pipe = self
            .device
            .create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(entry),
                layout: None,
                module: &self.module,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                cache: None,
            });
        let bg = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some(entry),
            layout: &pipe.get_bind_group_layout(0),
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: s.accum.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: s.params.as_entire_binding(),
                },
            ],
        });
        self.clear_accum(s);
        self.dispatch(s, &pipe, &bg, params);
        self.wait()?;
        let raw = self.read_accum(s)?;
        scope.pop().map_err(|e| format!("{entry}: {e}"))?;
        Ok(raw
            .chunks_exact(4)
            .map(|c| [c[0], c[1], c[2], c[3]])
            .collect())
    }
}

// ------------------------------------------------------------------------------ two-level

use crate::accel::kernels::{self as tk, CHUNKS};
use crate::scene::pack::{TriRec, NONE};
use wgpu::util::DeviceExt;

/// Device state of the two-level path: the kernel, BLAS-level buffers (kept while the meshes
/// are unchanged) and instance-level buffers (rewritten when transforms change).
pub(crate) struct TlState {
    layout: wgpu::BindGroupLayout,
    pipeline: wgpu::ComputePipeline,
    blas_key: (u64, u64),
    nodes: wgpu::Buffer,
    chunks: Vec<wgpu::Buffer>,
    normals: wgpu::Buffer,
    /// Per BLAS: node offset, triangle offset in its chunk, chunk, normal offset (f32).
    blas_info: Vec<[u32; 4]>,
    #[cfg(feature = "hw-rt")]
    rt_blas: Option<super::hwrt::RtBlases>,
    key: (u64, u64),
    accum: wgpu::Buffer,
    readback: wgpu::Buffer,
    params: wgpu::Buffer,
    accum_bytes: u64,
    bind_group: Option<wgpu::BindGroup>,
    /// Instance-level buffers kept alive for the bind group.
    _inst_bufs: Vec<wgpu::Buffer>,
    #[cfg(feature = "hw-rt")]
    _tlas: Option<wgpu::Tlas>,
}

/// Pad to a whole number of 64-byte records (the largest element type bound), at least one:
/// wgpu rejects empty bindings and bindings smaller than one element.
fn pad16(mut b: Vec<u8>) -> Vec<u8> {
    let n = b.len().div_ceil(64).max(1) * 64;
    b.resize(n, 0);
    b
}

impl GpuContext {
    fn tl_storage(&self, label: &str, data: &[u8]) -> wgpu::Buffer {
        self.device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(label),
                contents: data,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            })
    }

    fn tl_layout(&self) -> wgpu::BindGroupLayout {
        let ro = |binding: u32| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Storage { read_only: true },
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        };
        let mut e = vec![ro(0), ro(1), ro(2)];
        e.push(wgpu::BindGroupLayoutEntry {
            binding: 3,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Storage { read_only: false },
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        });
        e.push(wgpu::BindGroupLayoutEntry {
            binding: 4,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        });
        if self.ray_query {
            e.push(wgpu::BindGroupLayoutEntry {
                binding: 5,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::AccelerationStructure {
                    vertex_return: false,
                },
                count: None,
            });
        }
        for b in 6..=17 {
            e.push(ro(b));
        }
        self.device
            .create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("two-level"),
                entries: &e,
            })
    }

    /// Make the device copy of a two-level scene current.
    fn tl_sync(&self, slot: &mut Option<TlState>, prep: &Prepared) -> Result<(), String> {
        let st = prep
            .inst
            .as_deref()
            .ok_or_else(|| "two-level path without instances".to_string())?;
        let need = 16;
        let have = self.device.limits().max_storage_buffers_per_shader_stage;
        if have < need {
            return Err(format!(
                "FALLBACK: the two-level kernel needs {need} storage buffers per stage, the adapter allows {have}"
            ));
        }
        let scope = Scope::push(&self.device);
        let r = self.tl_sync_inner(slot, prep, st);
        let popped = scope.pop();
        r?;
        popped.map_err(|e| format!("two-level upload: {e}"))
    }

    fn tl_sync_inner(
        &self,
        slot: &mut Option<TlState>,
        prep: &Prepared,
        st: &crate::scene::instances::InstState,
    ) -> Result<(), String> {
        let two = &st.two;
        if slot.is_none() {
            let layout = self.tl_layout();
            let module = self
                .device
                .create_shader_module(wgpu::ShaderModuleDescriptor {
                    label: Some("forma-render two-level kernel"),
                    source: wgpu::ShaderSource::Wgsl(tk::source(self.ray_query).into()),
                });
            let pl = self
                .device
                .create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                    label: Some("two-level"),
                    bind_group_layouts: &[Some(&layout)],
                    immediate_size: 0,
                });
            let pipeline = self
                .device
                .create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                    label: Some("forma-render two-level path tracer"),
                    layout: Some(&pl),
                    module: &module,
                    entry_point: Some("main"),
                    compilation_options: Default::default(),
                    cache: None,
                });
            let dummy = |l: &str| self.tl_storage(l, &[0u8; 64]);
            *slot = Some(TlState {
                layout,
                pipeline,
                blas_key: (0, 0),
                nodes: dummy("nodes"),
                chunks: (0..CHUNKS).map(|_| dummy("tris chunk")).collect(),
                normals: dummy("normals"),
                blas_info: Vec::new(),
                #[cfg(feature = "hw-rt")]
                rt_blas: None,
                key: (0, 0),
                accum: dummy("accum"),
                readback: self.device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("readback"),
                    size: 64,
                    usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                }),
                params: self.device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("params"),
                    size: std::mem::size_of::<Params>() as u64,
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                }),
                accum_bytes: 64,
                bind_group: None,
                _inst_bufs: Vec::new(),
                #[cfg(feature = "hw-rt")]
                _tlas: None,
            });
        }
        let s = slot.as_mut().ok_or("two-level state")?;
        let max = self.max_binding;
        let too_big = |what: &str, b: u64| -> Result<(), String> {
            if b > max {
                Err(format!(
                    "FALLBACK: {what} need {:.1} MB, above the GPU storage-binding limit of {:.1} MB",
                    super::mb(b),
                    super::mb(max)
                ))
            } else {
                Ok(())
            }
        };
        let blas_key = (prep.id, st.blas_generation);
        let mut rebind = false;
        if s.blas_key != blas_key {
            // Bottom level: nodes and normals concatenated; triangles packed into ≤ CHUNKS
            // bindings, one BLAS never split.
            let mut nodes = Vec::new();
            let mut normals: Vec<f32> = Vec::new();
            let mut chunk_data: Vec<Vec<TriRec>> = vec![Vec::new()];
            let mut info = Vec::with_capacity(two.blas.len());
            let tri_bytes = std::mem::size_of::<TriRec>() as u64;
            for b in &two.blas {
                let need = b.tris.len() as u64 * tri_bytes;
                too_big("one BLAS's triangles", need)?;
                let cur = chunk_data.len() - 1;
                if (chunk_data[cur].len() as u64) * tri_bytes + need > max {
                    if chunk_data.len() == CHUNKS {
                        return Err(format!(
                            "FALLBACK: triangles exceed {CHUNKS} storage bindings of {:.1} MB",
                            super::mb(max)
                        ));
                    }
                    chunk_data.push(Vec::new());
                }
                let c = chunk_data.len() - 1;
                let nrm = if b.normals.is_empty() {
                    NONE
                } else {
                    normals.len() as u32
                };
                info.push([
                    nodes.len() as u32,
                    chunk_data[c].len() as u32,
                    c as u32,
                    nrm,
                ]);
                nodes.extend_from_slice(&b.nodes);
                chunk_data[c].extend_from_slice(&b.tris);
                for (n, e) in b.normals.iter().zip(&b.enc) {
                    normals.extend_from_slice(&[n.x, n.y, n.z, f32::from_bits(*e)]);
                }
            }
            too_big("BLAS nodes", std::mem::size_of_val(nodes.as_slice()) as u64)?;
            too_big("vertex normals", 4 * normals.len() as u64)?;
            s.nodes = self.tl_storage("blas nodes", &pad16(bytemuck::cast_slice(&nodes).to_vec()));
            s.normals = self.tl_storage(
                "blas normals",
                &pad16(bytemuck::cast_slice(&normals).to_vec()),
            );
            s.chunks = (0..CHUNKS)
                .map(|k| {
                    let d = chunk_data
                        .get(k)
                        .map_or_else(Vec::new, |c| bytemuck::cast_slice(c).to_vec());
                    self.tl_storage("blas triangles", &pad16(d))
                })
                .collect();
            s.blas_info = info;
            #[cfg(feature = "hw-rt")]
            {
                s.rt_blas = if self.ray_query {
                    Some(self.build_rt_blases(two)?)
                } else {
                    None
                };
            }
            s.blas_key = blas_key;
            rebind = true;
        }
        let key = (prep.id, prep.generation);
        if s.key != key || rebind {
            // Instance level and tables.
            let pixels = u64::from(prep.width) * u64::from(prep.height);
            let accum_bytes = pixels * 64;
            too_big("accumulation buffer", accum_bytes)?;
            if accum_bytes != s.accum_bytes {
                s.accum = self.device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("accum"),
                    size: accum_bytes,
                    usage: wgpu::BufferUsages::STORAGE
                        | wgpu::BufferUsages::COPY_SRC
                        | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                });
                s.readback = self.device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("readback"),
                    size: accum_bytes,
                    usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                });
                s.accum_bytes = accum_bytes;
            }
            let n_ids = two.fwd.len();
            let blas_off = 8u32;
            let cold_off = blas_off + 4 * s.blas_info.len() as u32;
            let fwd_off = cold_off + 4 * n_ids as u32;
            let bind_off = fwd_off + 12 * n_ids as u32;
            let lmap_off = bind_off + two.bindings.len() as u32;
            let mut meta: Vec<u32> = vec![blas_off, cold_off, fwd_off, bind_off, lmap_off, 0, 0, 0];
            for b in &s.blas_info {
                meta.extend_from_slice(b);
            }
            for c in &two.cold {
                meta.extend_from_slice(&[c.obj, c.binding, c.light_map, 0]);
            }
            for f in &two.fwd {
                for r in &f.m {
                    meta.extend(r.iter().map(|x| x.to_bits()));
                }
            }
            meta.extend_from_slice(&two.bindings);
            meta.extend_from_slice(&two.light_map);
            too_big("instance metadata", 4 * meta.len() as u64)?;
            too_big(
                "instances",
                std::mem::size_of_val(two.insts.as_slice()) as u64,
            )?;
            let mut table = Vec::new();
            table.extend_from_slice(bytemuck::cast_slice(&prep.mats));
            table.extend_from_slice(bytemuck::cast_slice(&prep.lights));
            table.extend_from_slice(bytemuck::cast_slice(&prep.ltris));
            let tlas_b = self.tl_storage(
                "tlas nodes",
                &pad16(bytemuck::cast_slice(&two.tlas).to_vec()),
            );
            let insts_b = self.tl_storage(
                "instances",
                &pad16(bytemuck::cast_slice(&two.insts).to_vec()),
            );
            let meta_b = self.tl_storage(
                "instance metadata",
                &pad16(bytemuck::cast_slice(&meta).to_vec()),
            );
            let lrecs_b = self.tl_storage(
                "light records",
                &pad16(bytemuck::cast_slice(&two.light_recs).to_vec()),
            );
            let table_b = self.tl_storage("table", &pad16(table));
            #[cfg(feature = "hw-rt")]
            let tlas_rt = match (&s.rt_blas, self.ray_query) {
                (Some(b), true) => Some(self.build_rt_tlas(two, b)?),
                _ => None,
            };
            let bufs = |k: u32| -> wgpu::BindingResource<'_> {
                match k {
                    0 => s.nodes.as_entire_binding(),
                    1 => s.chunks[0].as_entire_binding(),
                    2 => table_b.as_entire_binding(),
                    3 => s.accum.as_entire_binding(),
                    4 => s.params.as_entire_binding(),
                    6 => tlas_b.as_entire_binding(),
                    7 => insts_b.as_entire_binding(),
                    8 => meta_b.as_entire_binding(),
                    9 => s.normals.as_entire_binding(),
                    10 => lrecs_b.as_entire_binding(),
                    c => s.chunks[(c - 10) as usize].as_entire_binding(),
                }
            };
            #[cfg_attr(
                not(feature = "hw-rt"),
                expect(unused_mut, reason = "AS entry for ray queries only")
            )]
            let mut entries: Vec<wgpu::BindGroupEntry<'_>> = [0u32, 1, 2, 3, 4]
                .into_iter()
                .chain(6..=17)
                .map(|b| wgpu::BindGroupEntry {
                    binding: b,
                    resource: bufs(b),
                })
                .collect();
            #[cfg(feature = "hw-rt")]
            if let Some(t) = &tlas_rt {
                entries.push(wgpu::BindGroupEntry {
                    binding: 5,
                    resource: t.as_binding(),
                });
            }
            let bg = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("two-level scene"),
                layout: &s.layout,
                entries: &entries,
            });
            s.bind_group = Some(bg);
            s._inst_bufs = vec![tlas_b, insts_b, meta_b, lrecs_b, table_b];
            #[cfg(feature = "hw-rt")]
            {
                s._tlas = tlas_rt;
            }
            s.key = key;
        }
        Ok(())
    }

    /// Render a two-level scene (software TLAS/BLAS traversal, or hardware ray queries).
    pub(super) fn render_two_level(
        &self,
        prep: &Prepared,
        params: &Params,
        spp: u32,
        deadline: Option<Instant>,
    ) -> Result<(Vec<PixAcc>, u32, u64), String> {
        self.take_errors()?;
        let mut slot = self
            .tl
            .lock()
            .map_err(|_| "two-level cache poisoned".to_string())?;
        self.tl_sync(&mut slot, prep)?;
        let s = slot.as_ref().ok_or("two-level state")?;
        let bg = s.bind_group.as_ref().ok_or("two-level bind group")?;
        let scope = Scope::push(&self.device);
        let mut enc = self.device.create_command_encoder(&Default::default());
        enc.clear_buffer(&s.accum, 0, None);
        self.queue.submit([enc.finish()]);
        let mut p = *params;
        p.n_tris = u32::from(
            prep.inst
                .as_deref()
                .is_some_and(|st| !st.two.insts.is_empty()),
        );
        let mut done = 0u32;
        let mut step = 1u32;
        while done < spp {
            let t = Instant::now();
            let s1 = match deadline {
                Some(_) => (done + step).min(spp),
                None => spp,
            };
            for si in done..s1 {
                p.sample_index = si;
                self.queue
                    .write_buffer(&s.params, 0, bytemuck::bytes_of(&p));
                let mut enc = self.device.create_command_encoder(&Default::default());
                {
                    let mut cp = enc.begin_compute_pass(&Default::default());
                    cp.set_pipeline(&s.pipeline);
                    cp.set_bind_group(0, bg, &[]);
                    cp.dispatch_workgroups(p.w.div_ceil(8), p.h.div_ceil(8), 1);
                }
                self.queue.submit([enc.finish()]);
            }
            self.wait()?;
            let dt = t.elapsed().as_secs_f64() / f64::from(s1 - done);
            done = s1;
            let Some(deadline) = deadline else { break };
            let now = Instant::now();
            if now >= deadline {
                break;
            }
            let left = (deadline - now).as_secs_f64();
            let fit = (left / dt.max(1e-9)).floor() as u32;
            if fit == 0 {
                break;
            }
            step = ((0.25 * left / dt.max(1e-9)) as u32).clamp(1, fit);
        }
        // Readback.
        let mut enc = self.device.create_command_encoder(&Default::default());
        enc.copy_buffer_to_buffer(&s.accum, 0, &s.readback, 0, s.accum_bytes);
        self.queue.submit([enc.finish()]);
        let sl = s.readback.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        sl.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        self.wait()?;
        rx.recv()
            .map_err(|_| "readback callback dropped".to_string())?
            .map_err(|e| format!("readback map: {e}"))?;
        let raw: Vec<f32> = {
            let data = sl
                .get_mapped_range()
                .map_err(|e| format!("readback range: {e}"))?;
            data.chunks_exact(4)
                .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
                .collect()
        };
        s.readback.unmap();
        scope.pop().map_err(|e| format!("two-level render: {e}"))?;
        self.take_errors()?;
        let mut rays = 0f64;
        let acc = raw
            .chunks_exact(16)
            .map(|c| {
                rays += f64::from(c[12]);
                PixAcc {
                    color: v3(c[0], c[1], c[2]),
                    lum2: c[3],
                    albedo: v3(c[4], c[5], c[6]),
                    depth: c[7],
                    normal: v3(c[8], c[9], c[10]),
                    id: c[11].to_bits(),
                    rays: c[12],
                }
            })
            .collect();
        Ok((acc, done, rays as u64))
    }
}
