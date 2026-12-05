//! Scene-linear frames → display pixels exactly as Blender would save them, PNG I/O, and the
//! labelled contact sheet (the same layout and 5×7 font as the bridge's `exposure.py`).
//!
//! Blender's "Standard" view (no look, gamma 1, no curves, sRGB display) is exposure, clamp
//! and the sRGB encoding, applied here. Every other view (AgX, Filmic, looks, curves) goes
//! through Blender's own colour management (`studio.display`), so nothing is approximated;
//! the only difference left is Blender's 8-bit dither noise.

use std::path::Path;

use forma_render::output::tonemap::srgb_oetf;
use forma_world::bridge::worker::Worker;
use serde_json::json;

use crate::scene::{err, io_err, world_err, View, R};

/// An 8-bit RGB image, row 0 at the top.
#[derive(Clone, Debug)]
pub struct Rgb8 {
    pub width: u32,
    pub height: u32,
    pub px: Vec<[u8; 3]>,
}

impl Rgb8 {
    pub fn new(width: u32, height: u32, fill: [u8; 3]) -> Self {
        Rgb8 {
            width,
            height,
            px: vec![fill; (width * height) as usize],
        }
    }
}

/// Blender's "Standard" view: `2^exposure`, clamp, sRGB OETF, 8 bits.
pub fn standard(color: &[[f32; 3]], w: u32, h: u32, exposure: f64) -> Rgb8 {
    let k = 2f32.powf(exposure as f32);
    Rgb8 {
        width: w,
        height: h,
        px: color
            .iter()
            .map(|c| c.map(|v| (srgb_oetf(v * k) * 255.0 + 0.5) as u8))
            .collect(),
    }
}

pub fn write_png(path: &Path, img: &Rgb8) -> R<()> {
    if let Some(p) = path.parent() {
        std::fs::create_dir_all(p).map_err(|e| io_err("mkdir", e))?;
    }
    let f = std::fs::File::create(path).map_err(|e| io_err(&path.to_string_lossy(), e))?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(f), img.width, img.height);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    let mut wr = enc.write_header().map_err(|e| io_err("png", e))?;
    let flat: Vec<u8> = img.px.iter().flat_map(|p| p.iter().copied()).collect();
    wr.write_image_data(&flat).map_err(|e| io_err("png", e))?;
    Ok(())
}

/// Reads an 8- or 16-bit RGB(A)/grey PNG as 8-bit RGB.
pub fn read_png(path: &Path) -> R<Rgb8> {
    let f = std::fs::File::open(path).map_err(|e| io_err(&path.to_string_lossy(), e))?;
    let mut dec = png::Decoder::new(std::io::BufReader::new(f));
    dec.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut rd = dec.read_info().map_err(|e| io_err("png", e))?;
    let mut buf = vec![0u8; rd.output_buffer_size().unwrap_or(0)];
    let info = rd.next_frame(&mut buf).map_err(|e| io_err("png", e))?;
    let ch = match info.color_type {
        png::ColorType::Rgb => 3,
        png::ColorType::Rgba => 4,
        png::ColorType::Grayscale => 1,
        png::ColorType::GrayscaleAlpha => 2,
        png::ColorType::Indexed => return Err(err("IO", "indexed PNG after expand")),
    };
    let n = (info.width * info.height) as usize;
    let px = (0..n)
        .map(|i| {
            let p = &buf[i * ch..i * ch + ch];
            if ch < 3 {
                [p[0]; 3]
            } else {
                [p[0], p[1], p[2]]
            }
        })
        .collect();
    Ok(Rgb8 {
        width: info.width,
        height: info.height,
        px,
    })
}

/// One frame to convert: `(linear color, width, height, png path, exr path)`.
pub type DisplayItem<'a> = (&'a [[f32; 3]], u32, u32, &'a Path, &'a Path);

/// Converts linear frames to display PNGs with the scene's view. `items` are
/// `(color, w, h, png path, exr path)`; EXR paths are only written for non-Standard views
/// (Blender converts them). Returns the display images.
pub fn to_display(
    w: Option<&mut Worker>,
    job_dir: &Path,
    view: &View,
    exposure: f64,
    items: &[DisplayItem<'_>],
) -> R<Vec<Rgb8>> {
    if view.standard() {
        let mut out = Vec::with_capacity(items.len());
        for (c, wd, ht, png, _) in items {
            let img = standard(c, *wd, *ht, exposure);
            write_png(png, &img)?;
            out.push(img);
        }
        return Ok(out);
    }
    let Some(w) = w else {
        return Err(err(
            "NO_BLENDER",
            format!(
                "the {} view needs Blender's colour management",
                view.view_transform()
            ),
        ));
    };
    let mut pairs = Vec::with_capacity(items.len());
    for (c, wd, ht, png, exr) in items {
        if let Some(p) = exr.parent() {
            std::fs::create_dir_all(p).map_err(|e| io_err("mkdir", e))?;
        }
        forma_render::output::exr::write_exr(exr, *wd, *ht, c)
            .map_err(|e| io_err("write exr", e))?;
        let rel = |p: &Path| -> String {
            p.strip_prefix(job_dir)
                .unwrap_or(p)
                .to_string_lossy()
                .to_string()
        };
        pairs.push(json!([rel(exr), rel(png)]));
    }
    w.call("studio.display", json!({"items": pairs}))
        .map_err(|e| world_err(e.into()))?;
    let mut out = Vec::with_capacity(items.len());
    for (_, _, _, png, exr) in items {
        out.push(read_png(png)?);
        let _ = std::fs::remove_file(exr);
    }
    Ok(out)
}

// ------------------------------------------------------------------------- contact sheet

const FONT: [(char, &str); 46] = [
    ('0', "01110 10001 10011 10101 11001 10001 01110"),
    ('1', "00100 01100 00100 00100 00100 00100 01110"),
    ('2', "01110 10001 00001 00010 00100 01000 11111"),
    ('3', "11110 00001 00001 01110 00001 00001 11110"),
    ('4', "00010 00110 01010 10010 11111 00010 00010"),
    ('5', "11111 10000 11110 00001 00001 10001 01110"),
    ('6', "00110 01000 10000 11110 10001 10001 01110"),
    ('7', "11111 00001 00010 00100 01000 01000 01000"),
    ('8', "01110 10001 10001 01110 10001 10001 01110"),
    ('9', "01110 10001 10001 01111 00001 00010 01100"),
    ('A', "01110 10001 10001 11111 10001 10001 10001"),
    ('B', "11110 10001 10001 11110 10001 10001 11110"),
    ('C', "01110 10001 10000 10000 10000 10001 01110"),
    ('D', "11110 10001 10001 10001 10001 10001 11110"),
    ('E', "11111 10000 10000 11110 10000 10000 11111"),
    ('F', "11111 10000 10000 11110 10000 10000 10000"),
    ('G', "01110 10001 10000 10111 10001 10001 01111"),
    ('H', "10001 10001 10001 11111 10001 10001 10001"),
    ('I', "01110 00100 00100 00100 00100 00100 01110"),
    ('K', "10001 10010 10100 11000 10100 10010 10001"),
    ('L', "10000 10000 10000 10000 10000 10000 11111"),
    ('M', "10001 11011 10101 10101 10001 10001 10001"),
    ('N', "10001 11001 10101 10011 10001 10001 10001"),
    ('O', "01110 10001 10001 10001 10001 10001 01110"),
    ('P', "11110 10001 10001 11110 10000 10000 10000"),
    ('R', "11110 10001 10001 11110 10100 10010 10001"),
    ('S', "01111 10000 10000 01110 00001 00001 11110"),
    ('T', "11111 00100 00100 00100 00100 00100 00100"),
    ('U', "10001 10001 10001 10001 10001 10001 01110"),
    ('V', "10001 10001 10001 10001 10001 01010 00100"),
    ('W', "10001 10001 10001 10101 10101 10101 01010"),
    ('X', "10001 10001 01010 00100 01010 10001 10001"),
    ('Y', "10001 10001 01010 00100 00100 00100 00100"),
    ('Z', "11111 00001 00010 00100 01000 10000 11111"),
    ('+', "00000 00100 00100 11111 00100 00100 00000"),
    ('-', "00000 00000 00000 11111 00000 00000 00000"),
    ('.', "00000 00000 00000 00000 00000 01100 01100"),
    ('%', "11001 11010 00010 00100 01000 01011 10011"),
    (':', "00000 01100 01100 00000 01100 01100 00000"),
    ('/', "00001 00010 00010 00100 01000 01000 10000"),
    ('=', "00000 00000 11111 00000 11111 00000 00000"),
    (' ', "00000 00000 00000 00000 00000 00000 00000"),
    ('_', "00000 00000 00000 00000 00000 00000 11111"),
    ('J', "00111 00010 00010 00010 00010 10010 01100"),
    ('Q', "01110 10001 10001 10001 10101 10010 01101"),
    ('|', "00100 00100 00100 00100 00100 00100 00100"),
];

fn glyph(c: char) -> &'static str {
    FONT.iter()
        .find(|(k, _)| *k == c)
        .map_or(FONT[41].1, |(_, g)| g)
}

/// Draws upper-case `text` at `(x, y)` (top-left), `scale` pixels per font pixel.
pub fn draw_text(img: &mut Rgb8, text: &str, mut x: u32, y: u32, scale: u32, color: [u8; 3]) {
    for ch in text.to_uppercase().chars() {
        for (r, row) in glyph(ch).split(' ').enumerate() {
            for (c, bit) in row.chars().enumerate() {
                if bit != '1' {
                    continue;
                }
                for dy in 0..scale {
                    for dx in 0..scale {
                        let px = x + c as u32 * scale + dx;
                        let py = y + r as u32 * scale + dy;
                        if px < img.width && py < img.height {
                            img.px[(py * img.width + px) as usize] = color;
                        }
                    }
                }
            }
        }
        x += 6 * scale;
    }
}

/// The contact sheet: up to 4 columns, a 20-pixel label bar above each tile.
pub fn contact_sheet(tiles: &[Rgb8], labels: &[String]) -> Option<Rgb8> {
    let first = tiles.first()?;
    let n = tiles.len() as u32;
    let cols = n.min(4);
    let rows = n.div_ceil(cols);
    let (tw, th, gap, bar) = (first.width, first.height, 4u32, 20u32);
    let wd = cols * tw + (cols + 1) * gap;
    let ht = rows * (th + bar) + (rows + 1) * gap;
    let mut sheet = Rgb8::new(wd, ht, [20, 20, 20]);
    for (i, (t, lab)) in tiles.iter().zip(labels).enumerate() {
        let (r, c) = (i as u32 / cols, i as u32 % cols);
        let x = gap + c * (tw + gap);
        let y = gap + r * (th + bar + gap);
        let maxc = ((tw.saturating_sub(4)) / 12).max(1) as usize;
        let lab: String = lab.chars().take(maxc).collect();
        draw_text(&mut sheet, &lab, x + 2, y + 3, 2, [255, 255, 255]);
        for ty in 0..th.min(t.height) {
            for tx in 0..tw.min(t.width) {
                sheet.px[((y + bar + ty) * wd + x + tx) as usize] =
                    t.px[(ty * t.width + tx) as usize];
            }
        }
    }
    Some(sheet)
}

/// Object-ID pass as colours: the subject bright, everything else in muted hues.
pub fn id_image(ids: &[u32], w: u32, h: u32, subject: &[u32]) -> Rgb8 {
    let px = ids
        .iter()
        .map(|&id| {
            if id == 0 {
                [0, 0, 0]
            } else if subject.contains(&id) {
                [255, 200, 40]
            } else {
                let k = id.wrapping_mul(2_654_435_761);
                [
                    60 + (k & 0x5f) as u8,
                    60 + ((k >> 8) & 0x5f) as u8,
                    60 + ((k >> 16) & 0x5f) as u8,
                ]
            }
        })
        .collect();
    Rgb8 {
        width: w,
        height: h,
        px,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_view_matches_srgb() {
        let img = standard(&[[0.0, 0.18, 1.0]], 1, 1, 0.0);
        assert_eq!(img.px[0], [0, 118, 255]);
        let img = standard(&[[0.09, 0.09, 0.09]], 1, 1, 1.0);
        assert_eq!(img.px[0], [118, 118, 118]);
    }

    #[test]
    fn sheet_layout() {
        let t = Rgb8::new(40, 30, [100, 0, 0]);
        let s = contact_sheet(
            &[t.clone(), t.clone(), t.clone(), t.clone(), t],
            &[
                "F1".into(),
                "F2".into(),
                "F3".into(),
                "F4".into(),
                "F5".into(),
            ],
        )
        .expect("sheet");
        assert_eq!((s.width, s.height), (4 * 40 + 5 * 4, 2 * 50 + 3 * 4));
    }
}
