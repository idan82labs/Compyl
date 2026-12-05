//! Denoisers: built-in edge-aware à-trous (preview quality) and optional Intel OIDN.

pub mod atrous;
#[cfg(feature = "oidn")]
pub mod oidn;

use crate::renderer::{Denoise, RenderOutput, Tier};

/// Run the requested denoiser on `out.color` (keeping the noisy image in `color_noisy`).
/// Returns the denoiser actually used and an optional note (e.g. why OIDN was skipped).
pub fn apply(out: &mut RenderOutput, d: Denoise, tier: Tier) -> (&'static str, Option<String>) {
    let mut note = None;
    let choice = match d {
        Denoise::None => return ("none", None),
        Denoise::Atrous => "atrous",
        Denoise::Oidn => "oidn",
        Denoise::Auto => {
            if cfg!(feature = "oidn") {
                "oidn"
            } else if tier == Tier::Final {
                note = Some("denoise auto: OIDN not compiled in; final tier left noisy".into());
                return ("none", note);
            } else {
                "atrous"
            }
        }
    };
    if choice == "oidn" {
        #[cfg(feature = "oidn")]
        {
            match oidn::denoise(out) {
                Ok(c) => {
                    out.color_noisy = Some(std::mem::replace(&mut out.color, c));
                    return ("oidn", None);
                }
                Err(e) => {
                    note = Some(format!("oidn failed: {e}"));
                }
            }
        }
        #[cfg(not(feature = "oidn"))]
        {
            note = Some("oidn requested but not compiled in (feature `oidn`)".into());
        }
        if tier == Tier::Final && d == Denoise::Auto {
            return ("none", note);
        }
    }
    let c = atrous::atrous(out, 5);
    out.color_noisy = Some(std::mem::replace(&mut out.color, c));
    ("atrous", note)
}
