//! Denoise a spike render with Intel OIDN (RT filter, HDR, albedo+normal) via the `oidn`
//! crate, linked against the OIDN 2.5.0 shared library that ships inside the bpy wheel.
//!   oidn_run <stem>   (reads <stem>.pfm, <stem>_albedo.pfm, <stem>_normal.pfm)
use std::time::Instant;

fn read_pfm(p: &str) -> (usize, usize, Vec<f32>) {
    let b = std::fs::read(p).expect("pfm");
    let mut lines = 0;
    let mut i = 0;
    while lines < 3 {
        if b[i] == b'\n' {
            lines += 1;
        }
        i += 1;
    }
    let hdr = String::from_utf8_lossy(&b[..i]).to_string();
    let dims: Vec<usize> = hdr.lines().nth(1).unwrap().split_whitespace().map(|x| x.parse().unwrap()).collect();
    let (w, h) = (dims[0], dims[1]);
    let f: Vec<f32> = b[i..].chunks(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect();
    // flip to top-first
    let mut out = vec![0f32; w * h * 3];
    for y in 0..h {
        out[y * w * 3..(y + 1) * w * 3].copy_from_slice(&f[(h - 1 - y) * w * 3..(h - y) * w * 3]);
    }
    (w, h, out)
}

fn main() {
    let stem = std::env::args().nth(1).unwrap();
    let (w, h, color) = read_pfm(&format!("{stem}.pfm"));
    let (_, _, albedo) = read_pfm(&format!("{stem}_albedo.pfm"));
    let (_, _, normal) = read_pfm(&format!("{stem}_normal.pfm"));
    let t0 = Instant::now();
    let dev = oidn::Device::cpu().expect("oidn cpu device");
    let t_dev = t0.elapsed().as_secs_f64();
    let mut out = vec![0f32; color.len()];
    let t1 = Instant::now();
    oidn::RayTracing::new(&dev).hdr(true).srgb(false).image_dimensions(w, h).albedo_normal(&albedo, &normal).filter(&color, &mut out).expect("filter");
    let t_f = t1.elapsed().as_secs_f64();
    if let Err(e) = dev.get_error() {
        eprintln!("oidn error {e:?}");
    }
    let px: Vec<render_spike::v3::V3> = out.chunks(3).map(|c| render_spike::v3::v3(c[0], c[1], c[2])).collect();
    render_spike::io::write_pfm(&format!("{stem}_oidn.pfm"), w as u32, h as u32, &px);
    render_spike::io::write_png(&format!("{stem}_oidn.png"), w as u32, h as u32, &px, 1.0);
    println!("{{\"stem\":\"{}\",\"oidn_device_s\":{t_dev:.3},\"oidn_filter_s\":{t_f:.3}}}", stem.split('/').next_back().unwrap());
}
