//! The two-level kernels (software TLAS/BLAS traversal and hardware ray query) parse, validate
//! and translate to SPIR-V, MSL and HLSL SM 6.5, and (software kernel) GLSL ES 3.10, like the
//! flat kernels in `tests/naga.rs`. Real driver compilation needs the drivers.

use forma_render::accel::kernels;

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
    naga::back::hlsl::Writer::new(
        &mut hlsl,
        &hopts,
        &naga::back::hlsl::PipelineOptions::default(),
    )
    .write(&module, &info, None)
    .expect("HLSL SM6.5");
    let mut glsl_len = None;
    if !ray_query {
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
        "{name}: SPIR-V {} words, MSL {} B, HLSL SM6.5 {} B, GLSL ES310 {:?} B",
        words.len(),
        msl_src.len(),
        hlsl.len(),
        glsl_len
    );
}

#[test]
fn two_level_software_kernel_translates_everywhere() {
    check("two-level software", false);
}

#[test]
fn two_level_ray_query_kernel_translates() {
    check("two-level ray query", true);
}

/// The WGSL `T_ERR_K` literal is the CPU's `f32` constant bit for bit (the triangle tests must
/// accept and reject alike on every backend).
#[test]
fn t_err_constant_matches_cpu() {
    let src = forma_render::accel::kernels::source(false);
    let line = src
        .lines()
        .find(|l| l.starts_with("const T_ERR_K"))
        .expect("T_ERR_K in WGSL");
    let lit = line
        .split('=')
        .nth(1)
        .unwrap()
        .split(';')
        .next()
        .unwrap()
        .trim();
    let v: f32 = lit.parse().expect("literal");
    assert_eq!(v.to_bits(), forma_render::accel::trace::T_ERR_K.to_bits());
}
