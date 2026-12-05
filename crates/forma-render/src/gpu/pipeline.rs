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
