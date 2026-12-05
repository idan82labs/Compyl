//! Validate the WGSL kernels with naga and emit SPIR-V / MSL / HLSL / GLSL to prove the
//! backends can translate them (driver-side compilation is NOT exercised here).
use std::time::Instant;

fn main() {
    let common = include_str!("../../shaders/pt_common.wgsl");
    let sw = include_str!("../../shaders/bvh_sw.wgsl");
    let rq = include_str!("../../shaders/bvh_rq.wgsl");
    for (name, src, caps) in [
        ("software_bvh", format!("{common}\n{sw}"), naga::valid::Capabilities::default()),
        ("ray_query", format!("enable wgpu_ray_query;\n{common}\n{rq}"), naga::valid::Capabilities::all()),
    ] {
        let t = Instant::now();
        let module = match naga::front::wgsl::parse_str(&src) {
            Ok(m) => m,
            Err(e) => {
                println!("{name}: PARSE ERROR\n{}", e.emit_to_string(&src));
                continue;
            }
        };
        let info = match naga::valid::Validator::new(naga::valid::ValidationFlags::all(), caps).validate(&module) {
            Ok(i) => i,
            Err(e) => {
                println!("{name}: VALIDATION ERROR\n{}", e.emit_to_string(&src));
                continue;
            }
        };
        let t_front = t.elapsed().as_secs_f64() * 1e3;
        let mut out = vec![];
        let spv_opts = naga::back::spv::Options { lang_version: (1, 4), ..Default::default() };
        let t = Instant::now();
        match naga::back::spv::write_vec(&module, &info, &spv_opts, None) {
            Ok(w) => out.push(format!("spirv OK {} words ({:.1} ms)", w.len(), t.elapsed().as_secs_f64() * 1e3)),
            Err(e) => out.push(format!("spirv ERR {e}")),
        }
        let t = Instant::now();
        let msl_opts = naga::back::msl::Options { lang_version: (2, 4), ..Default::default() };
        let pl = naga::back::msl::PipelineOptions::default();
        match naga::back::msl::write_string(&module, &info, &msl_opts, &pl) {
            Ok((s, _)) => out.push(format!("msl OK {} bytes ({:.1} ms)", s.len(), t.elapsed().as_secs_f64() * 1e3)),
            Err(e) => out.push(format!("msl ERR {e}")),
        }
        let t = Instant::now();
        let mut hlsl = String::new();
        let hopts = naga::back::hlsl::Options { shader_model: naga::back::hlsl::ShaderModel::V6_5, ..Default::default() };
        let pipeline_opts = naga::back::hlsl::PipelineOptions::default();
        let mut w = naga::back::hlsl::Writer::new(&mut hlsl, &hopts, &pipeline_opts);
        match w.write(&module, &info, None) {
            Ok(_) => out.push(format!("hlsl(SM6.5) OK {} bytes ({:.1} ms)", hlsl.len(), t.elapsed().as_secs_f64() * 1e3)),
            Err(e) => out.push(format!("hlsl ERR {e}")),
        }
        if name == "ray_query" {
            out.push("glsl skipped (GL backend has no ray queries; naga 31 panics with unreachable!() instead of an error)".into());
            println!("{name}: wgsl parse+validate OK ({t_front:.1} ms); {}", out.join("; "));
            continue;
        }
        let t = Instant::now();
        let mut glsl = String::new();
        let gopts = naga::back::glsl::Options { version: naga::back::glsl::Version::Embedded { version: 310, is_webgl: false }, ..Default::default() };
        let po = naga::back::glsl::PipelineOptions { shader_stage: naga::ShaderStage::Compute, entry_point: "main".into(), multiview: None };
        match naga::back::glsl::Writer::new(&mut glsl, &module, &info, &gopts, &po, naga::proc::BoundsCheckPolicies::default()).and_then(|mut w| w.write()) {
            Ok(_) => out.push(format!("glsl(ES310) OK {} bytes ({:.1} ms)", glsl.len(), t.elapsed().as_secs_f64() * 1e3)),
            Err(e) => out.push(format!("glsl ERR {e}")),
        }
        println!("{name}: wgsl parse+validate OK ({t_front:.1} ms); {}", out.join("; "));
    }
}
