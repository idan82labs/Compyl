//! T-G4: both kernels parse and validate with naga and translate to SPIR-V, MSL, HLSL SM 6.5,
//! and (software kernel) GLSL ES 3.10. This proves wgpu can hand them to every backend; real
//! driver compilation on Vulkan / Metal / DX12 is NOT exercised without those drivers.

use forma_render::kernels;

fn check(name: &str, ray_query: bool) {
    let src = kernels::source(ray_query);
    let module = naga::front::wgsl::parse_str(&src)
        .unwrap_or_else(|e| panic!("{name}: parse error\n{}", e.emit_to_string(&src)));
    let caps = if ray_query {
        naga::valid::Capabilities::all()
    } else {
        naga::valid::Capabilities::default()
    };
    let info = naga::valid::Validator::new(naga::valid::ValidationFlags::all(), caps)
        .validate(&module)
        .unwrap_or_else(|e| panic!("{name}: validation error\n{}", e.emit_to_string(&src)));
    let entries: Vec<&str> = module
        .entry_points
        .iter()
        .map(|e| e.name.as_str())
        .collect();
    assert!(entries.contains(&"main"));

    let spv = naga::back::spv::Options {
        lang_version: (1, 4),
        ..Default::default()
    };
    let words = naga::back::spv::write_vec(&module, &info, &spv, None).expect("SPIR-V");

    let msl = naga::back::msl::Options {
        lang_version: (2, 4),
        ..Default::default()
    };
    let (msl_src, _) = naga::back::msl::write_string(
        &module,
        &info,
        &msl,
        &naga::back::msl::PipelineOptions::default(),
    )
    .expect("MSL");

    let mut hlsl = String::new();
    let hopts = naga::back::hlsl::Options {
        shader_model: naga::back::hlsl::ShaderModel::V6_5,
        ..Default::default()
    };
    let hpo = naga::back::hlsl::PipelineOptions::default();
    naga::back::hlsl::Writer::new(&mut hlsl, &hopts, &hpo)
        .write(&module, &info, None)
        .expect("HLSL SM6.5");

    let mut glsl_len = None;
    if !ray_query {
        // GL has no ray queries; only the software kernel targets GLSL ES.
        let mut glsl = String::new();
        let gopts = naga::back::glsl::Options {
            version: naga::back::glsl::Version::Embedded {
                version: 310,
                is_webgl: false,
            },
            ..Default::default()
        };
        let po = naga::back::glsl::PipelineOptions {
            shader_stage: naga::ShaderStage::Compute,
            entry_point: "main".into(),
            multiview: None,
        };
        naga::back::glsl::Writer::new(
            &mut glsl,
            &module,
            &info,
            &gopts,
            &po,
            naga::proc::BoundsCheckPolicies::default(),
        )
        .and_then(|mut w| w.write())
        .expect("GLSL ES 3.10");
        glsl_len = Some(glsl.len());
    }
    println!(
        "T-G4 {name}: entry points {entries:?}; SPIR-V {} words, MSL {} B, HLSL SM6.5 {} B, GLSL ES310 {:?} B",
        words.len(),
        msl_src.len(),
        hlsl.len(),
        glsl_len
    );
}

#[test]
fn t_g4_software_kernel_translates_everywhere() {
    check("software BVH", false);
}

#[test]
fn t_g4_ray_query_kernel_translates() {
    check("ray query", true);
}
