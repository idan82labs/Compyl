//! Stable 64-bit content hashing (FNV-1a with a final avalanche). Stable across runs,
//! platforms and compiler versions, unlike `std`'s hasher; used for node content hashes,
//! geometry identity (instancing) and replay checks.

/// Incremental hasher. Feed values with the typed methods; [`Hasher64::finish`] mixes.
#[derive(Clone, Copy, Debug)]
pub struct Hasher64(u64);

impl Default for Hasher64 {
    fn default() -> Self {
        Self::new()
    }
}

impl Hasher64 {
    pub const fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
    pub fn bytes(&mut self, b: &[u8]) -> &mut Self {
        for &x in b {
            self.0 ^= u64::from(x);
            self.0 = self.0.wrapping_mul(0x0000_0100_0000_01b3);
        }
        self
    }
    pub fn u64(&mut self, x: u64) -> &mut Self {
        self.bytes(&x.to_le_bytes())
    }
    pub fn str(&mut self, s: &str) -> &mut Self {
        self.u64(s.len() as u64).bytes(s.as_bytes())
    }
    /// A length quantised to 1 µm (so float noise below that does not change identity).
    pub fn len_q(&mut self, x: f64) -> &mut Self {
        self.u64(quant(x, 1e-6) as u64)
    }
    /// A float quantised to `q`.
    pub fn f_q(&mut self, x: f64, q: f64) -> &mut Self {
        self.u64(quant(x, q) as u64)
    }
    pub fn finish(&self) -> u64 {
        mix(self.0)
    }
}

/// Round `x / q` to an integer (NaN → `i64::MIN`).
pub fn quant(x: f64, q: f64) -> i64 {
    if x.is_finite() {
        (x / q).round() as i64
    } else {
        i64::MIN
    }
}

/// Final avalanche (splitmix64 finaliser).
pub fn mix(mut z: u64) -> u64 {
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

/// Order-dependent combination of two hashes.
pub fn combine(a: u64, b: u64) -> u64 {
    mix(a ^ b
        .wrapping_add(0x9e37_79b9_7f4a_7c15)
        .wrapping_add(a << 6)
        .wrapping_add(a >> 2))
}

/// Short hex form for replies (`a3f9c2d1`).
pub fn short(h: u64) -> String {
    format!("{:08x}", h >> 32)
}
