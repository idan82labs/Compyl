//! PCG-hash based sampler. Identical integer arithmetic exists in the WGSL kernel, so the CPU
//! and GPU backends consume the same random sequence per (pixel, sample, dimension).
//! A production renderer would replace this with Owen-scrambled Sobol / blue-noise (see report).
#[inline(always)]
pub fn pcg_hash(v: u32) -> u32 {
    let state = v.wrapping_mul(747796405).wrapping_add(2891336453);
    let word = ((state >> ((state >> 28).wrapping_add(4))) ^ state).wrapping_mul(277803737);
    (word >> 22) ^ word
}
pub struct Rng(pub u32);
impl Rng {
    #[inline(always)]
    pub fn new(pixel: u32, sample: u32, seed: u32) -> Rng {
        Rng(pcg_hash(pixel ^ pcg_hash(sample.wrapping_add(pcg_hash(seed)))))
    }
    #[inline(always)]
    pub fn next_u32(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(747796405).wrapping_add(2891336453);
        let s = self.0;
        let word = ((s >> ((s >> 28).wrapping_add(4))) ^ s).wrapping_mul(277803737);
        (word >> 22) ^ word
    }
    /// Uniform in [0,1): top 24 bits.
    #[inline(always)]
    pub fn f(&mut self) -> f32 {
        (self.next_u32() >> 8) as f32 * (1.0 / 16777216.0)
    }
}
