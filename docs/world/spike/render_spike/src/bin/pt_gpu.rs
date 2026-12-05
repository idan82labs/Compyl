//! GPU spike: enumerate adapters, then run the WGSL path tracer with either software BVH
//! traversal (any compute-capable adapter) or hardware ray queries (if exposed).
//!   pt_gpu list
//!   pt_gpu render <vulkan|gl> <sw|rq> <cornell|character> <w> <h> <spp> <seed> <out_stem>
use render_spike::{io, scene, scenes, v3::V3};
use std::time::Instant;

fn backends(name: &str) -> wgpu::Backends {
    match name {
        "vulkan" => wgpu::Backends::VULKAN,
        "gl" => wgpu::Backends::GL,
        _ => wgpu::Backends::all(),
    }
}

fn instance(b: wgpu::Backends) -> wgpu::Instance {
    let mut d = wgpu::InstanceDescriptor::new_without_display_handle();
    d.backends = b;
    wgpu::Instance::new(d)
}

fn as_bytes<T: Copy>(v: &[T]) -> &[u8] {
    // SAFETY: plain-old-data #[repr(C)] structs of f32/u32 only.
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, std::mem::size_of_val(v)) }
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    match a.get(1).map(|s| s.as_str()) {
        Some("list") => {
            for bname in ["vulkan", "gl"] {
                let inst = instance(backends(bname));
                let ads = pollster::block_on(inst.enumerate_adapters(backends(bname)));
                if ads.is_empty() {
                    println!("[{bname}] no adapters");
                }
                for ad in ads {
                    let i = ad.get_info();
                    let f = ad.features();
                    let dl = ad.get_downlevel_capabilities();
                    println!(
                        "[{bname}] name='{}' type={:?} driver='{}' driver_info='{}' backend={:?} compute={} ray_query={} rt_pipelines={} max_storage_buffer_binding={}MB",
                        i.name, i.device_type, i.driver, i.driver_info, i.backend,
                        dl.flags.contains(wgpu::DownlevelFlags::COMPUTE_SHADERS),
                        f.contains(wgpu::Features::EXPERIMENTAL_RAY_QUERY),
                        f.contains(wgpu::Features::EXPERIMENTAL_RAY_TRACING_PIPELINES),
                        ad.limits().max_storage_buffer_binding_size / (1 << 20)
                    );
                }
            }
        }
        Some("render") => render(&a),
        _ => eprintln!("usage: see source"),
    }
}

fn render(a: &[String]) {
    let (bname, mode, sname) = (a[2].as_str(), a[3].as_str(), a[4].as_str());
    let (w, h, spp, seed): (u32, u32, u32, u32) = (a[5].parse().unwrap(), a[6].parse().unwrap(), a[7].parse().unwrap(), a[8].parse().unwrap());
    let stem = &a[9];
    let rq = mode == "rq";
    let s = match sname {
        "cornell" => scenes::cornell(),
        _ => scenes::character(4).0,
    };
    let acc = scene::build_accel(&s);
    let t0 = Instant::now();
    let inst = instance(backends(bname));
    let ad = pollster::block_on(inst.enumerate_adapters(backends(bname))).into_iter().next().expect("no adapter");
    let info = ad.get_info();
    let mut feats = wgpu::Features::empty();
    if rq {
        assert!(ad.features().contains(wgpu::Features::EXPERIMENTAL_RAY_QUERY), "adapter lacks EXPERIMENTAL_RAY_QUERY");
        feats |= wgpu::Features::EXPERIMENTAL_RAY_QUERY;
    }
    let mut limits = wgpu::Limits::downlevel_defaults().using_resolution(ad.limits());
    limits.max_storage_buffer_binding_size = ad.limits().max_storage_buffer_binding_size;
    limits.max_buffer_size = ad.limits().max_buffer_size;
    limits.max_storage_buffers_per_shader_stage = ad.limits().max_storage_buffers_per_shader_stage;
    limits.max_compute_workgroup_storage_size = ad.limits().max_compute_workgroup_storage_size;
    if rq {
        limits = limits.using_minimum_supported_acceleration_structure_values();
        limits.max_acceleration_structures_per_shader_stage = ad.limits().max_acceleration_structures_per_shader_stage.max(1);
        limits.max_buffers_and_acceleration_structures_per_shader_stage = ad.limits().max_buffers_and_acceleration_structures_per_shader_stage;
    }
    let (dev, queue) = pollster::block_on(ad.request_device(&wgpu::DeviceDescriptor {
        label: None,
        required_features: feats,
        required_limits: limits,
        // SAFETY: experimental ray-query features are opted into knowingly for this spike.
        experimental_features: if rq { unsafe { wgpu::ExperimentalFeatures::enabled() } } else { wgpu::ExperimentalFeatures::disabled() },
        ..Default::default()
    }))
    .expect("device");
    let t_dev = t0.elapsed().as_secs_f64();
    use wgpu::util::DeviceExt;
    let mk = |data: &[u8], usage: wgpu::BufferUsages| dev.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: None, contents: data, usage });
    let storage = wgpu::BufferUsages::STORAGE;
    let nodes_b = mk(as_bytes(&acc.nodes), storage);
    let tris_b = mk(as_bytes(&acc.tris), storage);
    let mut lights = acc.lights.clone();
    if lights.is_empty() {
        lights.push(Default::default());
    }
    let lights_b = mk(as_bytes(&lights), storage);
    let mats: Vec<[f32; 8]> = s
        .mats
        .iter()
        .map(|m| match *m {
            scene::Mat::Diffuse { albedo } => [f32::from_bits(0), 0.0, 0.0, 0.0, albedo.x, albedo.y, albedo.z, 1.0],
            scene::Mat::Glossy { tint, roughness } => [f32::from_bits(1), roughness, 0.0, 0.0, tint.x, tint.y, tint.z, 1.0],
            scene::Mat::Emit { radiance } => [f32::from_bits(2), 0.0, 0.0, 0.0, radiance.x, radiance.y, radiance.z, 1.0],
        })
        .collect();
    let mats_b = mk(as_bytes(&mats), storage);
    let accum_b = dev.create_buffer(&wgpu::BufferDescriptor { label: None, size: (w * h * 16) as u64, usage: storage | wgpu::BufferUsages::COPY_SRC, mapped_at_creation: false });
    let read_b = dev.create_buffer(&wgpu::BufferDescriptor { label: None, size: (w * h * 16) as u64, usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
    // Params (must match struct Params in pt_common.wgsl)
    let c = &s.camera;
    let pl = c.plane(w, h);
    let (p_tri, p_sun, p_env) = (if acc.lights.is_empty() { 0.0 } else { 1.0 }, if s.sun.is_some() { 1.0 } else { 0.0 }, if s.env.max_c() > 0.0 { 1.0 } else { 0.0 });
    let (sun_dir, sun_cos, sun_l, sun_om) = match s.sun {
        Some(sun) => {
            let sc = (0.5 * sun.angle).cos();
            let om = 2.0 * std::f32::consts::PI * (1.0 - sc);
            (sun.dir, sc, sun.irradiance / om, om)
        }
        None => (V3::ZERO, 1.0, V3::ZERO, 1.0),
    };
    let v4 = |v: V3, w: f32| [v.x, v.y, v.z, w];
    let mut params: Vec<f32> = vec![];
    let hdr = [w, h, 0, seed, 16, acc.lights.len() as u32, 0, 0];
    params.extend(hdr.iter().map(|x| f32::from_bits(*x)));
    for q in [v4(c.pos, 0.0), v4(c.right, 0.0), v4(c.up, 0.0), v4(c.fwd, 0.0), [pl.0, pl.1, pl.2, 0.0], v4(s.env, p_env), v4(sun_dir, sun_cos), v4(sun_l, sun_om), [p_tri, p_sun, p_env, 0.0]] {
        params.extend_from_slice(&q);
    }
    let params_b = dev.create_buffer(&wgpu::BufferDescriptor { label: None, size: (params.len() * 4) as u64, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });

    // Shader
    let common = include_str!("../../shaders/pt_common.wgsl");
    let src = if rq { format!("enable wgpu_ray_query;\n{common}\n{}", include_str!("../../shaders/bvh_rq.wgsl")) } else { format!("{common}\n{}", include_str!("../../shaders/bvh_sw.wgsl")) };
    let t1 = Instant::now();
    let module = dev.create_shader_module(wgpu::ShaderModuleDescriptor { label: None, source: wgpu::ShaderSource::Wgsl(src.into()) });
    let pipe = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor { label: None, layout: None, module: &module, entry_point: Some("main"), compilation_options: Default::default(), cache: None });
    let t_compile = t1.elapsed().as_secs_f64();

    // Acceleration structures (hardware path)
    let mut t_as = 0.0;
    let tlas_holder;
    let mut entries = vec![
        wgpu::BindGroupEntry { binding: 0, resource: nodes_b.as_entire_binding() },
        wgpu::BindGroupEntry { binding: 1, resource: tris_b.as_entire_binding() },
        wgpu::BindGroupEntry { binding: 2, resource: lights_b.as_entire_binding() },
        wgpu::BindGroupEntry { binding: 3, resource: mats_b.as_entire_binding() },
        wgpu::BindGroupEntry { binding: 4, resource: params_b.as_entire_binding() },
        wgpu::BindGroupEntry { binding: 5, resource: accum_b.as_entire_binding() },
    ];
    let _vb;
    let _blas;
    if rq {
        let ta = Instant::now();
        let mut verts: Vec<[f32; 3]> = Vec::with_capacity(acc.tris.len() * 3);
        for t in &acc.tris {
            for p in [t.v0, t.v0 + t.e1, t.v0 + t.e2] {
                verts.push([p.x, p.y, p.z]);
            }
        }
        let vb = mk(as_bytes(&verts), wgpu::BufferUsages::BLAS_INPUT);
        let size = wgpu::BlasTriangleGeometrySizeDescriptor {
            vertex_format: wgpu::VertexFormat::Float32x3,
            vertex_count: verts.len() as u32,
            index_format: None,
            index_count: None,
            flags: wgpu::AccelerationStructureGeometryFlags::OPAQUE,
        };
        let blas = dev.create_blas(
            &wgpu::CreateBlasDescriptor { label: None, flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE, update_mode: wgpu::AccelerationStructureUpdateMode::Build },
            wgpu::BlasGeometrySizeDescriptors::Triangles { descriptors: vec![size.clone()] },
        );
        let mut tlas = dev.create_tlas(&wgpu::CreateTlasDescriptor { label: None, max_instances: 1, flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE, update_mode: wgpu::AccelerationStructureUpdateMode::Build });
        tlas[0] = Some(wgpu::TlasInstance::from_blas_untransformed(&blas));
        let mut enc = dev.create_command_encoder(&Default::default());
        enc.build_acceleration_structures(
            std::iter::once(&wgpu::BlasBuildEntry {
                blas: &blas,
                geometry: wgpu::BlasGeometries::TriangleGeometries(vec![wgpu::BlasTriangleGeometry {
                    size: &size,
                    vertex_buffer: &vb,
                    first_vertex: 0,
                    vertex_stride: 12,
                    index_buffer: None,
                    first_index: None,
                    transform_buffer: None,
                    transform_buffer_offset: None,
                }]),
            }),
            std::iter::once(&tlas),
        );
        queue.submit([enc.finish()]);
        dev.poll(wgpu::PollType::wait_indefinitely()).unwrap();
        t_as = ta.elapsed().as_secs_f64();
        _vb = vb;
        _blas = blas;
        tlas_holder = Some(tlas);
    } else {
        tlas_holder = None;
    }
    if let Some(t) = &tlas_holder {
        entries.push(wgpu::BindGroupEntry { binding: 6, resource: t.as_binding() });
    }
    let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor { label: None, layout: &pipe.get_bind_group_layout(0), entries: &entries });

    let t2 = Instant::now();
    let mut first_sample_s = 0.0;
    for si in 0..spp {
        let mut p = params.clone();
        p[2] = f32::from_bits(si);
        queue.write_buffer(&params_b, 0, as_bytes(&p));
        let mut enc = dev.create_command_encoder(&Default::default());
        {
            let mut cp = enc.begin_compute_pass(&Default::default());
            cp.set_pipeline(&pipe);
            cp.set_bind_group(0, &bg, &[]);
            cp.dispatch_workgroups(w.div_ceil(8), h.div_ceil(8), 1);
        }
        queue.submit([enc.finish()]);
        if si == 0 {
            dev.poll(wgpu::PollType::wait_indefinitely()).unwrap();
            first_sample_s = t2.elapsed().as_secs_f64();
        }
    }
    let mut enc = dev.create_command_encoder(&Default::default());
    enc.copy_buffer_to_buffer(&accum_b, 0, &read_b, 0, (w * h * 16) as u64);
    queue.submit([enc.finish()]);
    read_b.slice(..).map_async(wgpu::MapMode::Read, |r| r.expect("map"));
    dev.poll(wgpu::PollType::wait_indefinitely()).unwrap();
    let t_render = t2.elapsed().as_secs_f64();
    let data = read_b.slice(..).get_mapped_range().expect("mapped range");
    let f: &[f32] = unsafe { std::slice::from_raw_parts(data.as_ptr() as *const f32, (w * h * 4) as usize) };
    let px: Vec<V3> = f.chunks(4).map(|c| V3 { x: c[0] / c[3].max(1.0), y: c[1] / c[3].max(1.0), z: c[2] / c[3].max(1.0) }).collect();
    io::write_pfm(&format!("{stem}.pfm"), w, h, &px);
    io::write_png(&format!("{stem}.png"), w, h, &px, 1.0);
    println!(
        "{{\"backend\":\"{bname}\",\"mode\":\"{mode}\",\"adapter\":\"{}\",\"driver\":\"{}\",\"scene\":\"{sname}\",\"w\":{w},\"h\":{h},\"spp\":{spp},\"device_s\":{t_dev:.3},\"shader_compile_s\":{t_compile:.3},\"accel_build_s\":{t_as:.3},\"first_sample_s\":{first_sample_s:.3},\"render_s\":{t_render:.3}}}",
        info.name, info.driver_info
    );
}
