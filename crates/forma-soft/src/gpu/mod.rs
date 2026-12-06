//! GPU path (feature `gpu`): the small-step XPBD substep as WGSL compute kernels through
//! wgpu (Metal, Vulkan, DX12, GL from one source), mirroring the f32 CPU shadow
//! (`SoftWorld<f32>`) kernel by kernel. Scope of this slice: membranes, hinges, distance
//! limits, a sphere and a ground plane with Coulomb friction, gravity — the sphere-drape
//! benchmark. Self-collision, ropes' direct solve, coupling and wind stay on the CPU.
//!
//! Nothing panics on a missing GPU: every failure comes back as `Err(String)`.

use crate::model::Model;
use crate::real::V3;
use crate::world::Params;

/// One adapter as the solver sees it.
#[derive(Clone, Debug)]
pub struct AdapterInfo {
    pub name: String,
    pub backend: String,
    pub device_type: String,
    pub software: bool,
}

/// Analytic obstacles the GPU kernel supports.
#[derive(Clone, Copy, Debug)]
pub struct GpuObstacles {
    /// Sphere centre and radius (radius ≤ 0: none) and its (μs, μk).
    pub sphere: Option<([f32; 3], f32, f32, f32)>,
    /// Ground plane height and its (μs, μk).
    pub plane: Option<(f32, f32, f32)>,
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Sim {
    h: [f32; 4],
    g: [f32; 4],
    sphere: [f32; 4],
    mu: [f32; 4],
    plane: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Range {
    start: u32,
    count: u32,
    stride: u32,
    pad: u32,
}

const WG: u32 = 64;
const MAX_GROUPS: u32 = 65_535;

struct Pass {
    pipeline: usize,
    bind: wgpu::BindGroup,
    groups: (u32, u32),
}

/// The GPU solver.
pub struct GpuSoft {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pub info: AdapterInfo,
    pipelines: Vec<wgpu::ComputePipeline>,
    x: wgpu::Buffer,
    readback: wgpu::Buffer,
    sim: wgpu::Buffer,
    substep: Vec<Pass>,
    n: usize,
    substeps: usize,
    sim_data: Sim,
    /// Keep the range buffers alive.
    _ranges: Vec<wgpu::Buffer>,
    _bufs: Vec<wgpu::Buffer>,
}

fn adapters(allow_software: bool) -> Vec<wgpu::Adapter> {
    let mut d = wgpu::InstanceDescriptor::new_without_display_handle();
    d.backends = wgpu::Backends::PRIMARY | wgpu::Backends::GL;
    let inst = wgpu::Instance::new(d);
    let mut ads: Vec<wgpu::Adapter> =
        pollster::block_on(inst.enumerate_adapters(wgpu::Backends::PRIMARY | wgpu::Backends::GL))
            .into_iter()
            .filter(|a| {
                let i = a.get_info();
                (allow_software || i.device_type != wgpu::DeviceType::Cpu)
                    && a.get_downlevel_capabilities()
                        .flags
                        .contains(wgpu::DownlevelFlags::COMPUTE_SHADERS)
                    && a.limits().max_storage_buffers_per_shader_stage >= 12
            })
            .collect();
    ads.sort_by_key(|a| {
        let i = a.get_info();
        let t = match i.device_type {
            wgpu::DeviceType::DiscreteGpu => 0,
            wgpu::DeviceType::IntegratedGpu => 1,
            wgpu::DeviceType::VirtualGpu => 2,
            wgpu::DeviceType::Other => 3,
            wgpu::DeviceType::Cpu => 4,
        };
        (t, u8::from(i.backend == wgpu::Backend::Gl))
    });
    ads
}

fn groups(count: u32) -> (u32, u32) {
    let g = count.div_ceil(WG).max(1);
    if g <= MAX_GROUPS {
        (g, 1)
    } else {
        (MAX_GROUPS, g.div_ceil(MAX_GROUPS))
    }
}

impl GpuSoft {
    /// Build the GPU solver for `model` (f32) with the solver `params`.
    pub fn new(
        model: &Model<f32>,
        params: &Params,
        obstacles: GpuObstacles,
        allow_software: bool,
    ) -> Result<GpuSoft, String> {
        match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            GpuSoft::create(model, params, obstacles, allow_software)
        })) {
            Ok(r) => r,
            Err(_) => Err("wgpu panicked during setup".into()),
        }
    }

    fn create(
        model: &Model<f32>,
        params: &Params,
        obstacles: GpuObstacles,
        allow_software: bool,
    ) -> Result<GpuSoft, String> {
        use wgpu::util::DeviceExt;
        if params.iterations != 1 || !params.frozen_gradients || params.self_collision {
            return Err(
                "GPU slice supports 1 iteration, frozen directions, no self-collision".into(),
            );
        }
        let ad = adapters(allow_software)
            .into_iter()
            .next()
            .ok_or("no compute-capable adapter")?;
        let ai = ad.get_info();
        let info = AdapterInfo {
            name: ai.name.clone(),
            backend: format!("{:?}", ai.backend),
            device_type: format!("{:?}", ai.device_type),
            software: ai.device_type == wgpu::DeviceType::Cpu,
        };
        let mut limits = wgpu::Limits::downlevel_defaults().using_resolution(ad.limits());
        limits.max_storage_buffers_per_shader_stage =
            ad.limits().max_storage_buffers_per_shader_stage;
        limits.max_storage_buffer_binding_size = ad.limits().max_storage_buffer_binding_size;
        let (device, queue) = pollster::block_on(ad.request_device(&wgpu::DeviceDescriptor {
            label: Some("forma-soft"),
            required_limits: limits,
            ..Default::default()
        }))
        .map_err(|e| format!("device: {e}"))?;
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("forma-soft kernels"),
            source: wgpu::ShaderSource::Wgsl(include_str!("soft.wgsl").into()),
        });
        let n = model.n();
        let f3 = |v: &[V3<f32>]| -> Vec<f32> { v.iter().flat_map(|p| [p.x, p.y, p.z]).collect() };
        let x0 = f3(&model.positions());
        let mut mem_u = Vec::new();
        let mut mem_f = Vec::new();
        for c in &model.membranes.items {
            mem_u.extend_from_slice(&[c.v[0], c.v[1], c.v[2], 0]);
            for row in &c.c {
                mem_f.extend_from_slice(row);
            }
            mem_f.extend_from_slice(&c.alpha);
            mem_f.push(c.beta);
        }
        let mut hin_u = Vec::new();
        let mut hin_f = Vec::new();
        for h in &model.hinges.items {
            hin_u.extend_from_slice(&h.v);
            hin_f.extend_from_slice(&h.k);
            hin_f.extend_from_slice(&[h.alpha, h.beta]);
        }
        let mut dis_u = Vec::new();
        let mut dis_f = Vec::new();
        for d in &model.dists.items {
            dis_u.extend_from_slice(&[d.v[0], d.v[1], u32::from(d.unilateral), 0]);
            dis_f.extend_from_slice(&[d.rest, d.alpha, d.beta, 0.0]);
        }
        let pmat: Vec<f32> = model
            .contact
            .iter()
            .flat_map(|c| [c.radius, c.mu_s, c.mu_k])
            .collect();
        let st = wgpu::BufferUsages::STORAGE;
        let mk = |label: &str, data: &[u8], usage: wgpu::BufferUsages| {
            // zero-length bindings are invalid: pad
            let pad = [0u8; 16];
            device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(label),
                contents: if data.is_empty() { &pad } else { data },
                usage,
            })
        };
        let x = mk(
            "x",
            bytemuck::cast_slice(&x0),
            st | wgpu::BufferUsages::COPY_SRC | wgpu::BufferUsages::COPY_DST,
        );
        let xp = mk("xp", bytemuck::cast_slice(&x0), st);
        let v = mk("v", bytemuck::cast_slice(&vec![0f32; 3 * n]), st);
        let w = mk("w", bytemuck::cast_slice(&model.inv_mass), st);
        let b_mem_u = mk("mem_u", bytemuck::cast_slice(&mem_u), st);
        let b_mem_f = mk("mem_f", bytemuck::cast_slice(&mem_f), st);
        let b_hin_u = mk("hin_u", bytemuck::cast_slice(&hin_u), st);
        let b_hin_f = mk("hin_f", bytemuck::cast_slice(&hin_f), st);
        let b_dis_u = mk("dis_u", bytemuck::cast_slice(&dis_u), st);
        let b_dis_f = mk("dis_f", bytemuck::cast_slice(&dis_f), st);
        let b_pmat = mk("pmat", bytemuck::cast_slice(&pmat), st);
        let g = params.gravity;
        let mut sim_data = Sim {
            h: [0.0; 4],
            g: [g[0] as f32, g[1] as f32, g[2] as f32, 0.0],
            sphere: [0.0, 0.0, 0.0, -1.0],
            mu: [0.0; 4],
            plane: [0.0, -1.0, 0.0, 0.0],
        };
        if let Some((c, r, ms, mk2)) = obstacles.sphere {
            sim_data.sphere = [c[0], c[1], c[2], r];
            sim_data.mu[0] = ms;
            sim_data.mu[1] = mk2;
        }
        if let Some((z, ms, mk2)) = obstacles.plane {
            sim_data.plane = [z, 1.0, 0.0, 0.0];
            sim_data.mu[2] = ms;
            sim_data.mu[3] = mk2;
        }
        let sim = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("sim"),
            contents: bytemuck::bytes_of(&sim_data),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let readback = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("readback"),
            size: (12 * n.max(1)) as u64,
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        // explicit layout shared by every entry point
        let entry = |b: u32, kind: wgpu::BufferBindingType| wgpu::BindGroupLayoutEntry {
            binding: b,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer {
                ty: kind,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        };
        let rw = wgpu::BufferBindingType::Storage { read_only: false };
        let ro = wgpu::BufferBindingType::Storage { read_only: true };
        let un = wgpu::BufferBindingType::Uniform;
        let kinds = [rw, rw, rw, ro, ro, ro, ro, ro, ro, ro, un, ro, un];
        let entries: Vec<_> = kinds
            .iter()
            .enumerate()
            .map(|(i, k)| entry(i as u32, *k))
            .collect();
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("forma-soft"),
            entries: &entries,
        });
        let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("forma-soft"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });
        let names = [
            "predict",
            "membrane",
            "hinge",
            "dist",
            "dist_unilateral",
            "obstacles",
            "velocity",
        ];
        let pipelines: Vec<wgpu::ComputePipeline> = names
            .iter()
            .map(|e| {
                device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                    label: Some(e),
                    layout: Some(&pl),
                    module: &module,
                    entry_point: Some(e),
                    compilation_options: Default::default(),
                    cache: None,
                })
            })
            .collect();
        let bufs = [
            &x, &xp, &v, &w, &b_mem_u, &b_mem_f, &b_hin_u, &b_hin_f, &b_dis_u, &b_dis_f, &sim,
            &b_pmat,
        ];
        let mut ranges = Vec::new();
        let mut make_pass = |pipeline: usize, start: usize, count: usize| -> Pass {
            let gr = groups(count as u32);
            let r = Range {
                start: start as u32,
                count: count as u32,
                stride: gr.0 * WG,
                pad: 0,
            };
            let rb = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("range"),
                contents: bytemuck::bytes_of(&r),
                usage: wgpu::BufferUsages::UNIFORM,
            });
            let mut e: Vec<wgpu::BindGroupEntry> = bufs
                .iter()
                .enumerate()
                .map(|(i, b)| wgpu::BindGroupEntry {
                    binding: i as u32,
                    resource: b.as_entire_binding(),
                })
                .collect();
            e.push(wgpu::BindGroupEntry {
                binding: 12,
                resource: rb.as_entire_binding(),
            });
            let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: None,
                layout: &bgl,
                entries: &e,
            });
            ranges.push(rb);
            Pass {
                pipeline,
                bind,
                groups: gr,
            }
        };
        // the substep, in the CPU order: predict, membranes, hinges, distances, obstacles,
        // the unilateral limit passes, obstacles again, velocities
        let mut substep = vec![make_pass(0, 0, n)];
        for r in &model.membranes.colors {
            substep.push(make_pass(1, r.start, r.len()));
        }
        for r in &model.hinges.colors {
            substep.push(make_pass(2, r.start, r.len()));
        }
        for r in &model.dists.colors {
            substep.push(make_pass(3, r.start, r.len()));
        }
        substep.push(make_pass(5, 0, n));
        for _ in 0..params.limit_passes {
            for r in &model.dists.colors {
                substep.push(make_pass(4, r.start, r.len()));
            }
        }
        if params.limit_passes > 0 {
            // obstacles have the last word, as on the CPU
            substep.push(make_pass(5, 0, n));
        }
        substep.push(make_pass(6, 0, n));
        Ok(GpuSoft {
            device,
            queue,
            info,
            pipelines,
            readback,
            sim,
            substep,
            n,
            substeps: params.substeps.max(1),
            sim_data,
            _ranges: ranges,
            _bufs: vec![
                xp, v, w, b_mem_u, b_mem_f, b_hin_u, b_hin_f, b_dis_u, b_dis_f, b_pmat,
            ],
            x,
        })
    }

    /// Advance one frame of length `dt` (all substeps in one submission).
    pub fn step(&mut self, dt: f64) -> Result<(), String> {
        let h = dt / self.substeps as f64;
        // computed in f32 exactly as the CPU shadow does (`R::ONE / h`, `R::ONE / (h * h)`)
        let h32 = h as f32;
        self.sim_data.h = [h32, 1.0f32 / h32, 1.0f32 / (h32 * h32), self.n as f32];
        self.queue
            .write_buffer(&self.sim, 0, bytemuck::bytes_of(&self.sim_data));
        let mut enc = self.device.create_command_encoder(&Default::default());
        {
            let mut cp = enc.begin_compute_pass(&Default::default());
            for _ in 0..self.substeps {
                for p in &self.substep {
                    cp.set_pipeline(&self.pipelines[p.pipeline]);
                    cp.set_bind_group(0, &p.bind, &[]);
                    cp.dispatch_workgroups(p.groups.0, p.groups.1, 1);
                }
            }
        }
        self.queue.submit([enc.finish()]);
        Ok(())
    }

    /// Wait for the device and read the positions back.
    pub fn positions(&self) -> Result<Vec<V3<f32>>, String> {
        let mut enc = self.device.create_command_encoder(&Default::default());
        enc.copy_buffer_to_buffer(&self.x, 0, &self.readback, 0, (12 * self.n) as u64);
        self.queue.submit([enc.finish()]);
        let slice = self.readback.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        self.device
            .poll(wgpu::PollType::wait_indefinitely())
            .map_err(|e| format!("poll: {e}"))?;
        rx.recv()
            .map_err(|_| "readback dropped".to_string())?
            .map_err(|e| format!("map: {e}"))?;
        let out = {
            let data = slice
                .get_mapped_range()
                .map_err(|e| format!("range: {e}"))?;
            let f: &[f32] = bytemuck::cast_slice(&data);
            f.chunks_exact(3)
                .map(|c| V3::new(c[0], c[1], c[2]))
                .collect()
        };
        self.readback.unmap();
        Ok(out)
    }
}
