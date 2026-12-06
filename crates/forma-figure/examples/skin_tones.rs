//! Skin colour from chromophores: the seven named tones at the median blood fraction —
//! linear albedo, CIELAB, ITA and the ITA category (Chardon et al. 1991; Del Bino & Bernerd
//! 2013: very light > 55°, light 41–55°, intermediate 28–41°, tan 10–28°, brown −30–10°,
//! dark < −30°), and the subsurface mean free path per channel.
//!
//! `cargo run --release -p forma-figure --example skin_tones`

use forma_figure::dermis::{self, Chromo, TONES};

fn category(ita: f64) -> &'static str {
    match ita {
        x if x > 55.0 => "very light",
        x if x > 41.0 => "light",
        x if x > 28.0 => "intermediate",
        x if x > 10.0 => "tan",
        x if x > -30.0 => "brown",
        _ => "dark",
    }
}

fn main() {
    println!("| tone | melanin | albedo R G B (linear) | L* | a* | b* | ITA ° | category | mean free path R G B mm |");
    println!("|---|---|---|---|---|---|---|---|---|");
    for (name, mel) in TONES {
        let (alb, mfp) = dermis::reflectance(Chromo {
            melanin: mel,
            blood: 0.007,
            saturation: 0.75,
        });
        let lab = dermis::lab(alb);
        let ita = dermis::ita(alb);
        println!(
            "| {name} | {mel:.3} | {:.3} {:.3} {:.3} | {:.1} | {:.1} | {:.1} | {ita:.1} | {} | {:.2} {:.2} {:.2} |",
            alb[0], alb[1], alb[2], lab[0], lab[1], lab[2], category(ita), mfp[0] * 1e3, mfp[1] * 1e3, mfp[2] * 1e3
        );
    }
}
