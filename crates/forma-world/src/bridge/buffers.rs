//! Checked access to the `.bin` buffers named by a manifest: plain file names inside one
//! directory, size and sha256 verified, every array reference bounds- and dtype-checked,
//! every float finite.

use std::collections::BTreeMap;
use std::path::Path;

use super::schema::{BufRef, BufferEntry};
use super::sha256::sha256_hex;
use crate::{Result, WorldError};

/// Largest buffer accepted (2 GiB), matching the worker.
pub const MAX_BUFFER_BYTES: u64 = 2 * 1024 * 1024 * 1024;

fn bad(msg: impl Into<String>) -> WorldError {
    WorldError::Invalid(msg.into())
}

/// `true` for names usable as a file inside the buffer directory.
pub fn plain_name(name: &str) -> bool {
    !name.is_empty()
        && name != "."
        && name != ".."
        && !name.contains('/')
        && !name.contains('\\')
        && !name.contains('\0')
}

pub struct Buffers {
    data: BTreeMap<String, Vec<u8>>,
}

impl Buffers {
    /// Load and verify every listed buffer from `dir`.
    pub fn load(dir: &Path, entries: &[BufferEntry]) -> Result<Self> {
        let mut data = BTreeMap::new();
        for e in entries {
            if !plain_name(&e.name) {
                return Err(bad(format!(
                    "buffer name {:?} is not a plain file name",
                    e.name
                )));
            }
            let path = dir.join(&e.name);
            let meta = std::fs::symlink_metadata(&path)?;
            if !meta.is_file() {
                return Err(bad(format!("buffer {:?} is not a regular file", e.name)));
            }
            if meta.len() != e.bytes || meta.len() > MAX_BUFFER_BYTES {
                return Err(bad(format!(
                    "buffer {:?}: size {} does not match the manifest ({})",
                    e.name,
                    meta.len(),
                    e.bytes
                )));
            }
            let bytes = std::fs::read(&path)?;
            if sha256_hex(&bytes) != e.sha256 {
                return Err(bad(format!("buffer {:?}: sha256 mismatch", e.name)));
            }
            data.insert(e.name.clone(), bytes);
        }
        Ok(Self { data })
    }

    fn slice(&self, r: &BufRef, what: &str, tail: &[u64]) -> Result<(&[u8], usize, usize)> {
        let data = self
            .data
            .get(&r.buf)
            .ok_or_else(|| bad(format!("{what}: unknown buffer {:?}", r.buf)))?;
        let size = match r.dtype.as_str() {
            "<f8" => 8,
            "<f4" | "<i4" | "<u4" => 4,
            "<i2" | "<u2" => 2,
            other => return Err(bad(format!("{what}: unsupported dtype {other:?}"))),
        };
        if r.shape.is_empty() {
            return Err(bad(format!("{what}: empty shape")));
        }
        if r.shape.len() != tail.len() + 1 || r.shape[1..] != *tail {
            return Err(bad(format!(
                "{what}: shape {:?} does not match [*, {tail:?}]",
                r.shape
            )));
        }
        let n = r
            .shape
            .iter()
            .try_fold(1u64, |a, &d| a.checked_mul(d))
            .ok_or_else(|| bad(format!("{what}: shape overflows")))?;
        let bytes = n
            .checked_mul(size as u64)
            .and_then(|b| b.checked_add(r.offset))
            .ok_or_else(|| bad(format!("{what}: reference overflows")))?;
        if bytes > data.len() as u64 {
            return Err(bad(format!("{what}: reference out of bounds")));
        }
        let off = usize::try_from(r.offset).map_err(|_| bad(format!("{what}: bad offset")))?;
        let n = usize::try_from(n).map_err(|_| bad(format!("{what}: too large")))?;
        Ok((&data[off..off + n * size], n, size))
    }

    /// Floats (`<f8` or `<f4`) as f64, checked finite. `tail` is the shape after dim 0.
    pub fn floats(&self, r: &BufRef, what: &str, tail: &[u64]) -> Result<Vec<f64>> {
        let (s, n, size) = self.slice(r, what, tail)?;
        let mut out = Vec::with_capacity(n);
        for c in s.chunks_exact(size) {
            let v = match r.dtype.as_str() {
                "<f8" => f64::from_le_bytes([c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]]),
                "<f4" => f64::from(f32::from_le_bytes([c[0], c[1], c[2], c[3]])),
                other => return Err(bad(format!("{what}: expected floats, got {other:?}"))),
            };
            if !v.is_finite() {
                return Err(bad(format!("{what}: non-finite value")));
            }
            out.push(v);
        }
        Ok(out)
    }

    /// Integers (`<i4`, `<u4`, `<i2`, `<u2`) as i64.
    pub fn ints(&self, r: &BufRef, what: &str, tail: &[u64]) -> Result<Vec<i64>> {
        let (s, n, size) = self.slice(r, what, tail)?;
        let mut out = Vec::with_capacity(n);
        for c in s.chunks_exact(size) {
            out.push(match r.dtype.as_str() {
                "<i4" => i64::from(i32::from_le_bytes([c[0], c[1], c[2], c[3]])),
                "<u4" => i64::from(u32::from_le_bytes([c[0], c[1], c[2], c[3]])),
                "<i2" => i64::from(i16::from_le_bytes([c[0], c[1]])),
                "<u2" => i64::from(u16::from_le_bytes([c[0], c[1]])),
                other => return Err(bad(format!("{what}: expected integers, got {other:?}"))),
            });
        }
        Ok(out)
    }

    /// Leading dimension of a reference.
    pub fn len0(r: &BufRef) -> usize {
        r.shape.first().map_or(0, |&d| d as usize)
    }
}

/// Builder for one little-endian buffer with 8-byte aligned arrays.
#[derive(Default)]
pub struct BufWriter {
    pub name: String,
    pub bytes: Vec<u8>,
}

impl BufWriter {
    pub fn new(name: &str) -> Self {
        Self {
            name: name.to_string(),
            bytes: Vec::new(),
        }
    }

    fn align(&mut self) -> u64 {
        while !self.bytes.len().is_multiple_of(8) {
            self.bytes.push(0);
        }
        self.bytes.len() as u64
    }

    pub fn f64s(&mut self, v: &[f64], shape: Vec<u64>) -> BufRef {
        let offset = self.align();
        for x in v {
            self.bytes.extend_from_slice(&x.to_le_bytes());
        }
        BufRef {
            buf: self.name.clone(),
            offset,
            dtype: "<f8".into(),
            shape,
        }
    }

    pub fn i32s(&mut self, v: &[i32], shape: Vec<u64>) -> BufRef {
        let offset = self.align();
        for x in v {
            self.bytes.extend_from_slice(&x.to_le_bytes());
        }
        BufRef {
            buf: self.name.clone(),
            offset,
            dtype: "<i4".into(),
            shape,
        }
    }
}
