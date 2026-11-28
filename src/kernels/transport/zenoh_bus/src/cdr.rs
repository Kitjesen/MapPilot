//! Zero-dependency OMG XCDR1 Little-Endian wire codec for LingTu Zenoh messages.
//!
//! Encapsulation header: `[0x00, 0x01, 0x00, 0x00]` (CDR_LE).
//! Alignment offsets are measured relative to payload start (byte 4),
//! matching ROS 2 `rmw_zenoh` and Foxglove Studio CDR framing.

use std::fmt;

pub const CDR_LE_HEADER: [u8; 4] = [0x00, 0x01, 0x00, 0x00];

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CdrError(pub String);

impl fmt::Display for CdrError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for CdrError {}

pub type CdrResult<T> = Result<T, CdrError>;

pub trait CdrEncode {
    fn encode_cdr_into(&self, w: &mut CdrWriter);

    fn encode_cdr(&self) -> Vec<u8> {
        let mut w = CdrWriter::with_capacity(256);
        self.encode_cdr_into(&mut w);
        w.finish()
    }
}

pub trait CdrDecode: Sized {
    fn decode_cdr_from(r: &mut CdrReader<'_>) -> CdrResult<Self>;

    fn decode_cdr(bytes: &[u8]) -> CdrResult<Self> {
        let mut r = CdrReader::new(bytes)?;
        Self::decode_cdr_from(&mut r)
    }
}

pub struct CdrWriter {
    buf: Vec<u8>,
}

impl CdrWriter {
    pub fn with_capacity(cap: usize) -> Self {
        let mut buf = Vec::with_capacity(cap.max(4));
        buf.extend_from_slice(&CDR_LE_HEADER);
        Self { buf }
    }

    #[inline]
    pub fn align(&mut self, n: usize) {
        let payload = self.buf.len() - 4;
        let rem = payload % n;
        if rem != 0 {
            self.buf.resize(self.buf.len() + (n - rem), 0);
        }
    }

    #[inline]
    pub fn write_bool(&mut self, v: bool) {
        self.buf.push(u8::from(v));
    }

    #[inline]
    pub fn write_u8(&mut self, v: u8) {
        self.buf.push(v);
    }

    #[inline]
    pub fn write_i32(&mut self, v: i32) {
        self.align(4);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    pub fn write_u32(&mut self, v: u32) {
        self.align(4);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    pub fn write_i64(&mut self, v: i64) {
        self.align(8);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    pub fn write_u64(&mut self, v: u64) {
        self.align(8);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    pub fn write_f32(&mut self, v: f32) {
        self.align(4);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    #[inline]
    pub fn write_f64(&mut self, v: f64) {
        self.align(8);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    pub fn write_str(&mut self, s: &str) {
        let bytes = s.as_bytes();
        self.write_u32((bytes.len() + 1) as u32);
        self.buf.extend_from_slice(bytes);
        self.buf.push(0);
    }

    pub fn write_bytes(&mut self, data: &[u8]) {
        self.write_u32(data.len() as u32);
        self.buf.extend_from_slice(data);
    }

    pub fn write_f32_slice(&mut self, data: &[f32]) {
        self.write_u32(data.len() as u32);
        if !data.is_empty() {
            self.align(4);
            self.buf.reserve(data.len() * 4);
            for &v in data {
                self.buf.extend_from_slice(&v.to_le_bytes());
            }
        }
    }

    pub fn write_f64_slice(&mut self, data: &[f64]) {
        self.write_u32(data.len() as u32);
        if !data.is_empty() {
            self.align(8);
            self.buf.reserve(data.len() * 8);
            for &v in data {
                self.buf.extend_from_slice(&v.to_le_bytes());
            }
        }
    }

    pub fn write_u32_slice(&mut self, data: &[u32]) {
        self.write_u32(data.len() as u32);
        if !data.is_empty() {
            self.align(4);
            self.buf.reserve(data.len() * 4);
            for &v in data {
                self.buf.extend_from_slice(&v.to_le_bytes());
            }
        }
    }

    pub fn finish(self) -> Vec<u8> {
        self.buf
    }
}

pub struct CdrReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> CdrReader<'a> {
    pub fn new(data: &'a [u8]) -> CdrResult<Self> {
        if data.len() < 4 {
            return Err(CdrError("cdr buffer shorter than 4-byte header".into()));
        }
        if data[0] != 0x00 || data[1] != 0x01 {
            return Err(CdrError(
                "unsupported cdr encapsulation (expected CDR_LE 0x0001)".into(),
            ));
        }
        Ok(Self { data, pos: 4 })
    }

    #[inline]
    pub fn remaining(&self) -> usize {
        self.data.len() - self.pos
    }

    #[inline]
    pub fn align(&mut self, n: usize) -> CdrResult<()> {
        let payload = self.pos - 4;
        let rem = payload % n;
        if rem != 0 {
            let pad = n - rem;
            if pad > self.remaining() {
                return Err(CdrError("cdr buffer truncated during alignment".into()));
            }
            self.pos += pad;
        }
        Ok(())
    }

    fn take(&mut self, n: usize) -> CdrResult<&'a [u8]> {
        if n > self.remaining() {
            return Err(CdrError("cdr buffer truncated".into()));
        }
        let slice = &self.data[self.pos..self.pos + n];
        self.pos += n;
        Ok(slice)
    }

    pub fn read_bool(&mut self) -> CdrResult<bool> {
        Ok(self.read_u8()? != 0)
    }

    pub fn read_u8(&mut self) -> CdrResult<u8> {
        Ok(self.take(1)?[0])
    }

    pub fn read_i32(&mut self) -> CdrResult<i32> {
        self.align(4)?;
        Ok(i32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    pub fn read_u32(&mut self) -> CdrResult<u32> {
        self.align(4)?;
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    pub fn read_i64(&mut self) -> CdrResult<i64> {
        self.align(8)?;
        Ok(i64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    pub fn read_u64(&mut self) -> CdrResult<u64> {
        self.align(8)?;
        Ok(u64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    pub fn read_f32(&mut self) -> CdrResult<f32> {
        self.align(4)?;
        Ok(f32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    pub fn read_f64(&mut self) -> CdrResult<f64> {
        self.align(8)?;
        Ok(f64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    pub fn read_string(&mut self) -> CdrResult<String> {
        let len = self.read_u32()? as usize;
        if len == 0 {
            return Ok(String::new());
        }
        let raw = self.take(len)?;
        let body = if raw.last() == Some(&0) {
            &raw[..len - 1]
        } else {
            raw
        };
        std::str::from_utf8(body)
            .map(|s| s.to_owned())
            .map_err(|e| CdrError(format!("invalid utf-8 in cdr string: {e}")))
    }

    pub fn read_bytes(&mut self, max_len: usize) -> CdrResult<Vec<u8>> {
        let count = self.read_u32()? as usize;
        if max_len > 0 && count > max_len {
            return Err(CdrError("cdr byte sequence exceeds IDL max bound".into()));
        }
        Ok(self.take(count)?.to_vec())
    }

    pub fn read_f32_vec(&mut self, max_len: usize) -> CdrResult<Vec<f32>> {
        let count = self.read_u32()? as usize;
        if max_len > 0 && count > max_len {
            return Err(CdrError("cdr f32 sequence exceeds IDL max bound".into()));
        }
        if count == 0 {
            return Ok(Vec::new());
        }
        self.align(4)?;
        let bytes = count
            .checked_mul(4)
            .ok_or_else(|| CdrError("cdr f32 length overflow".into()))?;
        let raw = self.take(bytes)?;
        let mut out = Vec::with_capacity(count);
        for chunk in raw.chunks_exact(4) {
            out.push(f32::from_le_bytes(chunk.try_into().unwrap()));
        }
        Ok(out)
    }

    pub fn read_f64_vec(&mut self, max_len: usize) -> CdrResult<Vec<f64>> {
        let count = self.read_u32()? as usize;
        if max_len > 0 && count > max_len {
            return Err(CdrError("cdr f64 sequence exceeds IDL max bound".into()));
        }
        if count == 0 {
            return Ok(Vec::new());
        }
        self.align(8)?;
        let bytes = count
            .checked_mul(8)
            .ok_or_else(|| CdrError("cdr f64 length overflow".into()))?;
        let raw = self.take(bytes)?;
        let mut out = Vec::with_capacity(count);
        for chunk in raw.chunks_exact(8) {
            out.push(f64::from_le_bytes(chunk.try_into().unwrap()));
        }
        Ok(out)
    }

    pub fn read_u32_vec(&mut self, max_len: usize) -> CdrResult<Vec<u32>> {
        let count = self.read_u32()? as usize;
        if max_len > 0 && count > max_len {
            return Err(CdrError("cdr u32 sequence exceeds IDL max bound".into()));
        }
        if count == 0 {
            return Ok(Vec::new());
        }
        self.align(4)?;
        let bytes = count
            .checked_mul(4)
            .ok_or_else(|| CdrError("cdr u32 length overflow".into()))?;
        let raw = self.take(bytes)?;
        let mut out = Vec::with_capacity(count);
        for chunk in raw.chunks_exact(4) {
            out.push(u32::from_le_bytes(chunk.try_into().unwrap()));
        }
        Ok(out)
    }
}
