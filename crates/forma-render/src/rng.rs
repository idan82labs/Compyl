//! PCG-hash sampler. The identical integer arithmetic is in `shaders/pt_common.wgsl`, so the
//! CPU and GPU integrators consume the same random sequence per (pixel, sample, dimension).
//! Owen-scrambled Sobol / blue noise is a v1.1 item (R8 §5.4).

/// One round of the PCG hash (Jarzynski & Olano 2020).
#[inline(always)]
pub fn pcg_hash(v: u32) -> u32 {
    let state = v.wrapping_mul(747_796_405).wrapping_add(2_891_336_453);
    let word = ((state >> ((state >> 28).wrapping_add(4))) ^ state).wrapping_mul(277_803_737);
    (word >> 22) ^ word
}

/// Per-path random stream.
pub struct Rng(pub u32);

impl Rng {
    /// Stream for one pixel and sample index under a frame seed.
    #[inline(always)]
    pub fn new(pixel: u32, sample: u32, seed: u32) -> Rng {
        Rng(pcg_hash(
            pixel ^ pcg_hash(sample.wrapping_add(pcg_hash(seed))),
        ))
    }
    #[inline(always)]
    pub fn next_u32(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(747_796_405).wrapping_add(2_891_336_453);
        let s = self.0;
        let word = ((s >> ((s >> 28).wrapping_add(4))) ^ s).wrapping_mul(277_803_737);
        (word >> 22) ^ word
    }
    /// Uniform in `[0, 1)` from the top 24 bits.
    #[inline(always)]
    pub fn f(&mut self) -> f32 {
        (self.next_u32() >> 8) as f32 * (1.0 / 16_777_216.0)
    }
}
