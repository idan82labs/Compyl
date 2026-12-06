//! A whole person: the solved body plus garments (clothed by default), hair, layered skin,
//! eyes, teeth and tongue — everything one statement asks for, built together.
//!
//! Nudity is an explicit opt-in: `wearing=none` gives no garments at all; leaving `wearing`
//! out gives the default outfit (underwear, socks, t-shirt, trousers, sneakers).

use crate::dermis::{self, Region, SkinSpec};
use crate::face::Expression;
use crate::features::{self, Part};
use crate::figure::{Figure, Prep};
use crate::garment::{self, Worn};
use crate::hair::{self, Hair, HairSpec};
use crate::spec::FigureSpec;
use crate::Result;

/// Everything a statement builds.
#[derive(Clone, Debug)]
pub struct Person {
    pub figure: Figure,
    pub worn: Vec<Worn>,
    pub hair_spec: HairSpec,
    pub hair: Hair,
    pub skin: SkinSpec,
    /// Iris colour name.
    pub iris: &'static str,
    /// Region of every body quad.
    pub regions: Vec<Region>,
    pub eyes: Part,
    pub mouth: Part,
    /// Body quads hidden under garments.
    pub hidden: Vec<bool>,
    /// Milliseconds: body build, garments, hair, the rest.
    pub timing: [f64; 4],
}

impl Person {
    pub fn make(prep: &Prep, spec: &FigureSpec) -> Result<Person> {
        let t0 = std::time::Instant::now();
        let figure = crate::build(prep, spec)?;
        let t1 = std::time::Instant::now();
        let worn = garment::dress(&figure, &spec.outfit())?;
        let t2 = std::time::Instant::now();
        let hair_spec = HairSpec::of(&figure)?;
        let hair = hair::generate(&figure, &hair_spec)?;
        let t3 = std::time::Instant::now();
        let skin = SkinSpec::of(&figure);
        let (iris, srgb) = features::iris(spec.eyes.as_deref(), skin.melanin, spec.seed)
            .ok_or_else(|| crate::FigError::Spec("eyes colour unknown".into()))?;
        let eyes = features::eyes(prep, &figure, srgb)?;
        let mouth = features::mouth(prep, &figure)?;
        let wet = features::wet_line(&figure, &eyes, 0.0025);
        let scalp = hair::scalp_quads(&figure, &hair_spec);
        let regions = dermis::regions(&figure, &wet, &scalp);
        let mut hidden = vec![false; figure.quads.len()];
        for w in &worn {
            for &q in &w.drape.hides {
                hidden[q as usize] = true;
            }
        }
        let t4 = std::time::Instant::now();
        let ms = |a: std::time::Instant, b: std::time::Instant| (b - a).as_secs_f64() * 1e3;
        Ok(Person {
            figure,
            worn,
            hair_spec,
            hair,
            skin,
            iris,
            regions,
            eyes,
            mouth,
            hidden,
            timing: [ms(t0, t1), ms(t1, t2), ms(t2, t3), ms(t3, t4)],
        })
    }

    /// Skin materials, one per region (scalp tinted by the hair).
    pub fn skin_looks(&self) -> Vec<features::Look> {
        self.skin.looks_with_hair(self.hair_spec.srgb())
    }

    /// Expressions available as poses (all of them).
    pub fn expressions(&self) -> [Expression; 6] {
        Expression::ALL
    }
}
