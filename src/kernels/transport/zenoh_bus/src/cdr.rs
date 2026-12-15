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
    fn encode_cdr_into(&self, w: &mut CdrWriter<'_>);

    /// Optional O(1) exact encoded wire byte length including the 4-byte CDR header.
    #[inline]
    fn cdr_size_exact(&self) -> Option<usize> {
        None
    }

    fn encoded_cdr_len(&self) -> usize {
        if let Some(exact) = self.cdr_size_exact() {
            return exact;
        }
        let mut w = CdrWriter::new_counter();
        self.encode_cdr_into(&mut w);
        w.len()
    }

    fn encode_cdr_into_slice(&self, dst: &mut [u8]) -> usize {
        let mut w = CdrWriter::from_slice(dst);
        self.encode_cdr_into(&mut w);
        w.len()
    }

    fn encode_cdr(&self) -> Vec<u8> {
        let mut w = CdrWriter::with_capacity(self.encoded_cdr_len());
        self.encode_cdr_into(&mut w);
        w.finish()
    }
}

/// Zero-overhead payload size accumulator matching OMG XCDR1 alignment rules.
#[derive(Clone, Copy, Default)]
pub struct CdrSize(usize);

impl CdrSize {
    #[inline(always)]
    pub const fn new() -> Self {
        Self(0)
    }

    #[inline(always)]
    pub const fn finish(self) -> usize {
        CDR_LE_HEADER.len() + self.0
    }

    #[inline(always)]
    pub fn align(&mut self, n: usize) {
        debug_assert!(n.is_power_of_two());
        self.0 = (self.0 + (n - 1)) & !(n - 1);
    }

    #[inline(always)]
    pub fn add_prim(&mut self, align: usize, size: usize) {
        self.align(align);
        self.0 += size;
    }

    #[inline(always)]
    pub fn add_str(&mut self, s: &str) {
        self.align(4);
        self.0 += 4 + s.len() + 1;
    }

    #[inline(always)]
    pub fn add_bytes(&mut self, data: &[u8]) {
        self.align(4);
        self.0 += 4 + data.len();
    }

    #[inline(always)]
    pub fn add_f32_slice(&mut self, data: &[f32]) {
        self.align(4);
        self.0 += 4 + data.len() * 4;
    }

    #[inline(always)]
    pub fn add_u32_slice(&mut self, data: &[u32]) {
        self.align(4);
        self.0 += 4 + data.len() * 4;
    }

    #[inline(always)]
    pub fn add_f64_slice(&mut self, data: &[f64]) {
        self.align(4);
        self.0 += 4;
        if !data.is_empty() {
            self.align(8);
            self.0 += data.len() * 8;
        }
    }

    #[inline(always)]
    pub fn add_livox_points(&mut self, n: usize) {
        self.align(4);
        self.0 += 4;
        if n > 0 {
            // Each LivoxPoint is 19B + 1B alignment pad before the next u32,
            // except the final point has no trailing pad byte.
            self.0 += n * 20 - 1;
        }
    }

    #[inline(always)]
    pub fn add_points(&mut self, n: usize) {
        self.align(4);
        self.0 += 4;
        if n > 0 {
            self.align(8);
            self.0 += n * 24;
        }
    }

    #[inline(always)]
    pub fn add_hit_bounds(&mut self, n: usize) {
        self.align(4);
        self.0 += 4;
        if n > 0 {
            // Item 0 ends 8-byte aligned; every subsequent item takes 4B + 4B pad + 48B = 56B.
            self.0 += 4;
            self.align(8);
            self.0 += 48 + (n - 1) * 56;
        }
    }
}

pub trait CdrDecode: Sized {
    fn decode_cdr_from(r: &mut CdrReader<'_>) -> CdrResult<Self>;

    fn decode_cdr(bytes: &[u8]) -> CdrResult<Self> {
        let mut r = CdrReader::new(bytes)?;
        Self::decode_cdr_from(&mut r)
    }
}

enum WriterTarget<'a> {
    Vec(Vec<u8>),
    Slice { buf: &'a mut [u8], pos: usize },
    Count(usize),
}

pub struct CdrWriter<'a> {
    target: WriterTarget<'a>,
}

impl CdrWriter<'static> {
    pub fn with_capacity(cap: usize) -> Self {
        let mut buf = Vec::with_capacity(cap.max(4));
        buf.extend_from_slice(&CDR_LE_HEADER);
        Self {
            target: WriterTarget::Vec(buf),
        }
    }

    pub fn new_counter() -> Self {
        Self {
            target: WriterTarget::Count(CDR_LE_HEADER.len()),
        }
    }
}

impl<'a> CdrWriter<'a> {
    pub fn from_slice(buf: &'a mut [u8]) -> Self {
        assert!(
            buf.len() >= CDR_LE_HEADER.len(),
            "cdr slice writer requires at least 4 bytes"
        );
        buf[..CDR_LE_HEADER.len()].copy_from_slice(&CDR_LE_HEADER);
        Self {
            target: WriterTarget::Slice {
                buf,
                pos: CDR_LE_HEADER.len(),
            },
        }
    }

    #[inline]
    pub fn len(&self) -> usize {
        match &self.target {
            WriterTarget::Vec(v) => v.len(),
            WriterTarget::Slice { pos, .. } => *pos,
            WriterTarget::Count(n) => *n,
        }
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    #[inline]
    fn write_slice(&mut self, bytes: &[u8]) {
        match &mut self.target {
            WriterTarget::Vec(v) => v.extend_from_slice(bytes),
            WriterTarget::Slice { buf, pos } => {
                let end = *pos + bytes.len();
                assert!(
                    end <= buf.len(),
                    "cdr slice writer overflow (needed {end}, cap {})",
                    buf.len()
                );
                buf[*pos..end].copy_from_slice(bytes);
                *pos = end;
            }
            WriterTarget::Count(n) => *n += bytes.len(),
        }
    }

    #[inline]
    fn write_zeros(&mut self, pad: usize) {
        if pad == 0 {
            return;
        }
        match &mut self.target {
            WriterTarget::Vec(v) => v.resize(v.len() + pad, 0),
            WriterTarget::Slice { buf, pos } => {
                let end = *pos + pad;
                assert!(
                    end <= buf.len(),
                    "cdr slice writer alignment overflow (needed {end}, cap {})",
                    buf.len()
                );
                buf[*pos..end].fill(0);
                *pos = end;
            }
            WriterTarget::Count(n) => *n += pad,
        }
    }

    #[allow(dead_code)]
    #[inline]
    fn reserve_vec(&mut self, extra: usize) {
        if let WriterTarget::Vec(v) = &mut self.target {
            v.reserve(extra);
        }
    }

    #[inline]
    pub fn align(&mut self, n: usize) {
        debug_assert!(n.is_power_of_two());
        let payload = self.len() - CDR_LE_HEADER.len();
        let rem = payload & (n - 1);
        if rem != 0 {
            self.write_zeros(n - rem);
        }
    }

    #[inline]
    pub fn write_bool(&mut self, v: bool) {
        self.write_u8(u8::from(v));
    }

    #[inline]
    pub fn write_u8(&mut self, v: u8) {
        match &mut self.target {
            WriterTarget::Vec(vec) => vec.push(v),
            WriterTarget::Slice { buf, pos } => {
                let end = *pos + 1;
                assert!(
                    end <= buf.len(),
                    "cdr slice writer overflow (needed {end}, cap {})",
                    buf.len()
                );
                buf[*pos] = v;
                *pos = end;
            }
            WriterTarget::Count(n) => *n += 1,
        }
    }

    #[inline]
    pub fn write_i32(&mut self, v: i32) {
        self.align(4);
        self.write_slice(&v.to_le_bytes());
    }

    #[inline]
    pub fn write_u32(&mut self, v: u32) {
        self.align(4);
        self.write_slice(&v.to_le_bytes());
    }

    #[inline]
    pub fn write_i64(&mut self, v: i64) {
        self.align(8);
        self.write_slice(&v.to_le_bytes());
    }

    #[inline]
    pub fn write_u64(&mut self, v: u64) {
        self.align(8);
        self.write_slice(&v.to_le_bytes());
    }

    #[inline]
    pub fn write_f32(&mut self, v: f32) {
        self.align(4);
        self.write_slice(&v.to_le_bytes());
    }

    #[inline]
    pub fn write_f64(&mut self, v: f64) {
        self.align(8);
        self.write_slice(&v.to_le_bytes());
    }

    pub fn write_str(&mut self, s: &str) {
        let bytes = s.as_bytes();
        self.write_u32((bytes.len() + 1) as u32);
        self.write_slice(bytes);
        self.write_u8(0);
    }

    pub fn write_bytes(&mut self, data: &[u8]) {
        self.write_u32(data.len() as u32);
        self.write_slice(data);
    }

    pub fn write_f32_slice(&mut self, data: &[f32]) {
        self.write_u32(data.len() as u32);
        if !data.is_empty() {
            self.align(4);
            #[cfg(target_endian = "little")]
            {
                // SAFETY: `f32` contains no padding bytes and LE target layout matches XCDR1 LE.
                let raw = unsafe {
                    std::slice::from_raw_parts(
                        data.as_ptr().cast::<u8>(),
                        std::mem::size_of_val(data),
                    )
                };
                self.write_slice(raw);
            }
            #[cfg(not(target_endian = "little"))]
            {
                self.reserve_vec(data.len() * 4);
                for &v in data {
                    self.write_slice(&v.to_le_bytes());
                }
            }
        }
    }

    pub fn write_f64_slice(&mut self, data: &[f64]) {
        self.write_u32(data.len() as u32);
        if !data.is_empty() {
            self.align(8);
            #[cfg(target_endian = "little")]
            {
                // SAFETY: `f64` contains no padding bytes and LE target layout matches XCDR1 LE.
                let raw = unsafe {
                    std::slice::from_raw_parts(
                        data.as_ptr().cast::<u8>(),
                        std::mem::size_of_val(data),
                    )
                };
                self.write_slice(raw);
            }
            #[cfg(not(target_endian = "little"))]
            {
                self.reserve_vec(data.len() * 8);
                for &v in data {
                    self.write_slice(&v.to_le_bytes());
                }
            }
        }
    }

    pub fn write_u32_slice(&mut self, data: &[u32]) {
        self.write_u32(data.len() as u32);
        if !data.is_empty() {
            self.align(4);
            #[cfg(target_endian = "little")]
            {
                // SAFETY: `u32` contains no padding bytes and LE target layout matches XCDR1 LE.
                let raw = unsafe {
                    std::slice::from_raw_parts(
                        data.as_ptr().cast::<u8>(),
                        std::mem::size_of_val(data),
                    )
                };
                self.write_slice(raw);
            }
            #[cfg(not(target_endian = "little"))]
            {
                self.reserve_vec(data.len() * 4);
                for &v in data {
                    self.write_slice(&v.to_le_bytes());
                }
            }
        }
    }

    #[inline]
    pub fn write_u8_array<const N: usize>(&mut self, data: &[u8; N]) {
        self.write_slice(data);
    }

    #[inline]
    pub fn write_f32_array<const N: usize>(&mut self, data: &[f32; N]) {
        if N == 0 {
            return;
        }
        self.align(4);
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `f32` contains no padding bytes and LE layout matches XCDR1 LE.
            let raw = unsafe {
                std::slice::from_raw_parts(data.as_ptr().cast::<u8>(), N * 4)
            };
            self.write_slice(raw);
        }
        #[cfg(not(target_endian = "little"))]
        {
            for &v in data {
                self.write_slice(&v.to_le_bytes());
            }
        }
    }

    #[inline]
    pub fn write_f64_array<const N: usize>(&mut self, data: &[f64; N]) {
        if N == 0 {
            return;
        }
        self.align(8);
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `f64` contains no padding bytes and LE layout matches XCDR1 LE.
            let raw = unsafe {
                std::slice::from_raw_parts(data.as_ptr().cast::<u8>(), N * 8)
            };
            self.write_slice(raw);
        }
        #[cfg(not(target_endian = "little"))]
        {
            for &v in data {
                self.write_slice(&v.to_le_bytes());
            }
        }
    }

    #[inline]
    pub fn write_u32_array<const N: usize>(&mut self, data: &[u32; N]) {
        if N == 0 {
            return;
        }
        self.align(4);
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `u32` contains no padding bytes and LE layout matches XCDR1 LE.
            let raw = unsafe {
                std::slice::from_raw_parts(data.as_ptr().cast::<u8>(), N * 4)
            };
            self.write_slice(raw);
        }
        #[cfg(not(target_endian = "little"))]
        {
            for &v in data {
                self.write_slice(&v.to_le_bytes());
            }
        }
    }

    #[inline]
    pub fn write_i32_array<const N: usize>(&mut self, data: &[i32; N]) {
        if N == 0 {
            return;
        }
        self.align(4);
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `i32` contains no padding bytes and LE layout matches XCDR1 LE.
            let raw = unsafe {
                std::slice::from_raw_parts(data.as_ptr().cast::<u8>(), N * 4)
            };
            self.write_slice(raw);
        }
        #[cfg(not(target_endian = "little"))]
        {
            for &v in data {
                self.write_slice(&v.to_le_bytes());
            }
        }
    }

    #[inline]
    pub fn write_i64_array<const N: usize>(&mut self, data: &[i64; N]) {
        if N == 0 {
            return;
        }
        self.align(8);
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `i64` contains no padding bytes and LE layout matches XCDR1 LE.
            let raw = unsafe {
                std::slice::from_raw_parts(data.as_ptr().cast::<u8>(), N * 8)
            };
            self.write_slice(raw);
        }
        #[cfg(not(target_endian = "little"))]
        {
            for &v in data {
                self.write_slice(&v.to_le_bytes());
            }
        }
    }

    #[inline]
    pub fn write_u64_array<const N: usize>(&mut self, data: &[u64; N]) {
        if N == 0 {
            return;
        }
        self.align(8);
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `u64` contains no padding bytes and LE layout matches XCDR1 LE.
            let raw = unsafe {
                std::slice::from_raw_parts(data.as_ptr().cast::<u8>(), N * 8)
            };
            self.write_slice(raw);
        }
        #[cfg(not(target_endian = "little"))]
        {
            for &v in data {
                self.write_slice(&v.to_le_bytes());
            }
        }
    }

    pub fn write_livox_points(&mut self, pts: &[crate::generated::messages::LivoxPoint]) {
        self.write_u32(pts.len() as u32);
        if pts.is_empty() {
            return;
        }
        let total = pts.len() * 20 - 1;
        match &mut self.target {
            WriterTarget::Count(n) => *n += total,
            WriterTarget::Vec(v) => {
                let start = v.len();
                v.resize(start + total, 0);
                pack_livox_points(pts, &mut v[start..start + total]);
            }
            WriterTarget::Slice { buf, pos } => {
                let end = *pos + total;
                assert!(
                    end <= buf.len(),
                    "cdr slice writer overflow (needed {end}, cap {})",
                    buf.len()
                );
                pack_livox_points(pts, &mut buf[*pos..end]);
                *pos = end;
            }
        }
    }

    pub fn write_points(&mut self, pts: &[crate::generated::messages::Point]) {
        self.write_u32(pts.len() as u32);
        if pts.is_empty() {
            return;
        }
        self.align(8);
        let total = pts.len() * 24;
        match &mut self.target {
            WriterTarget::Count(n) => *n += total,
            WriterTarget::Vec(v) => {
                let start = v.len();
                v.resize(start + total, 0);
                pack_points(pts, &mut v[start..start + total]);
            }
            WriterTarget::Slice { buf, pos } => {
                let end = *pos + total;
                assert!(
                    end <= buf.len(),
                    "cdr slice writer overflow (needed {end}, cap {})",
                    buf.len()
                );
                pack_points(pts, &mut buf[*pos..end]);
                *pos = end;
            }
        }
    }

    pub fn write_hit_bounds(&mut self, bounds: &[crate::generated::messages::MapCollisionHitBounds]) {
        self.write_u32(bounds.len() as u32);
        if bounds.is_empty() {
            return;
        }
        let b0 = &bounds[0];
        self.write_u32(b0.cell_index);
        self.align(8);
        let mut first = [0u8; 48];
        pack_point(&b0.minimum, &mut first[0..24]);
        pack_point(&b0.maximum, &mut first[24..48]);
        self.write_slice(&first);
        let rest = &bounds[1..];
        if rest.is_empty() {
            return;
        }
        let total = rest.len() * 56;
        match &mut self.target {
            WriterTarget::Count(n) => *n += total,
            WriterTarget::Vec(v) => {
                let start = v.len();
                v.resize(start + total, 0);
                pack_hit_bounds(rest, &mut v[start..start + total]);
            }
            WriterTarget::Slice { buf, pos } => {
                let end = *pos + total;
                assert!(
                    end <= buf.len(),
                    "cdr slice writer overflow (needed {end}, cap {})",
                    buf.len()
                );
                pack_hit_bounds(rest, &mut buf[*pos..end]);
                *pos = end;
            }
        }
    }

    pub fn finish(self) -> Vec<u8> {
        match self.target {
            WriterTarget::Vec(v) => v,
            WriterTarget::Slice { buf, pos } => buf[..pos].to_vec(),
            WriterTarget::Count(_) => Vec::new(),
        }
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
        debug_assert!(n.is_power_of_two());
        let payload = self.pos - 4;
        let rem = payload & (n - 1);
        if rem != 0 {
            let pad = n - rem;
            if pad > self.remaining() {
                return Err(CdrError("cdr buffer truncated during alignment".into()));
            }
            self.pos += pad;
        }
        Ok(())
    }

    #[inline(always)]
    fn take(&mut self, n: usize) -> CdrResult<&'a [u8]> {
        if n > self.remaining() {
            return Err(CdrError("cdr buffer truncated".into()));
        }
        let slice = &self.data[self.pos..self.pos + n];
        self.pos += n;
        Ok(slice)
    }

    #[inline(always)]
    pub fn read_bool(&mut self) -> CdrResult<bool> {
        Ok(self.read_u8()? != 0)
    }

    #[inline(always)]
    pub fn read_u8(&mut self) -> CdrResult<u8> {
        Ok(self.take(1)?[0])
    }

    #[inline(always)]
    pub fn read_i32(&mut self) -> CdrResult<i32> {
        self.align(4)?;
        Ok(i32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    #[inline(always)]
    pub fn read_u32(&mut self) -> CdrResult<u32> {
        self.align(4)?;
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    #[inline(always)]
    pub fn read_i64(&mut self) -> CdrResult<i64> {
        self.align(8)?;
        Ok(i64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    #[inline(always)]
    pub fn read_u64(&mut self) -> CdrResult<u64> {
        self.align(8)?;
        Ok(u64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    #[inline(always)]
    pub fn read_f32(&mut self) -> CdrResult<f32> {
        self.align(4)?;
        Ok(f32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    #[inline(always)]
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
        let mut out = Vec::<f32>::with_capacity(count);
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `count * 4 == bytes` validated by `take(bytes)`, non-overlapping with `out`,
            // and all `bytes` are written before `set_len(count)`.
            unsafe {
                std::ptr::copy_nonoverlapping(raw.as_ptr(), out.as_mut_ptr().cast::<u8>(), bytes);
                out.set_len(count);
            }
        }
        #[cfg(not(target_endian = "little"))]
        {
            for chunk in raw.chunks_exact(4) {
                out.push(f32::from_le_bytes(chunk.try_into().unwrap()));
            }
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
        let mut out = Vec::<f64>::with_capacity(count);
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `count * 8 == bytes` validated by `take(bytes)`, non-overlapping with `out`,
            // and all `bytes` are written before `set_len(count)`.
            unsafe {
                std::ptr::copy_nonoverlapping(raw.as_ptr(), out.as_mut_ptr().cast::<u8>(), bytes);
                out.set_len(count);
            }
        }
        #[cfg(not(target_endian = "little"))]
        {
            for chunk in raw.chunks_exact(8) {
                out.push(f64::from_le_bytes(chunk.try_into().unwrap()));
            }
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
        let mut out = Vec::<u32>::with_capacity(count);
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `count * 4 == bytes` validated by `take(bytes)`, non-overlapping with `out`,
            // and all `bytes` are written before `set_len(count)`.
            unsafe {
                std::ptr::copy_nonoverlapping(raw.as_ptr(), out.as_mut_ptr().cast::<u8>(), bytes);
                out.set_len(count);
            }
        }
        #[cfg(not(target_endian = "little"))]
        {
            for chunk in raw.chunks_exact(4) {
                out.push(u32::from_le_bytes(chunk.try_into().unwrap()));
            }
        }
        Ok(out)
    }

    #[inline]
    pub fn read_u8_array<const N: usize>(&mut self) -> CdrResult<[u8; N]> {
        let raw = self.take(N)?;
        let mut out = [0u8; N];
        out.copy_from_slice(raw);
        Ok(out)
    }

    #[inline]
    pub fn read_f32_array<const N: usize>(&mut self) -> CdrResult<[f32; N]> {
        let mut out = [0.0f32; N];
        if N == 0 {
            return Ok(out);
        }
        self.align(4)?;
        let raw = self.take(N * 4)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 4`, non-overlapping with `out`.
            unsafe {
                std::ptr::copy_nonoverlapping(raw.as_ptr(), out.as_mut_ptr().cast::<u8>(), N * 4);
            }
        }
        #[cfg(not(target_endian = "little"))]
        {
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(4)) {
                *dst = f32::from_le_bytes(chunk.try_into().unwrap());
            }
        }
        Ok(out)
    }

    #[inline]
    pub fn read_f64_array<const N: usize>(&mut self) -> CdrResult<[f64; N]> {
        let mut out = [0.0f64; N];
        if N == 0 {
            return Ok(out);
        }
        self.align(8)?;
        let raw = self.take(N * 8)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 8`, non-overlapping with `out`.
            unsafe {
                std::ptr::copy_nonoverlapping(raw.as_ptr(), out.as_mut_ptr().cast::<u8>(), N * 8);
            }
        }
        #[cfg(not(target_endian = "little"))]
        {
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(8)) {
                *dst = f64::from_le_bytes(chunk.try_into().unwrap());
            }
        }
        Ok(out)
    }

    #[inline]
    pub fn read_u32_array<const N: usize>(&mut self) -> CdrResult<[u32; N]> {
        let mut out = [0u32; N];
        if N == 0 {
            return Ok(out);
        }
        self.align(4)?;
        let raw = self.take(N * 4)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 4`, non-overlapping with `out`.
            unsafe {
                std::ptr::copy_nonoverlapping(raw.as_ptr(), out.as_mut_ptr().cast::<u8>(), N * 4);
            }
        }
        #[cfg(not(target_endian = "little"))]
        {
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(4)) {
                *dst = u32::from_le_bytes(chunk.try_into().unwrap());
            }
        }
        Ok(out)
    }

    #[inline]
    pub fn read_i32_array<const N: usize>(&mut self) -> CdrResult<[i32; N]> {
        let mut out = [0i32; N];
        if N == 0 {
            return Ok(out);
        }
        self.align(4)?;
        let raw = self.take(N * 4)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 4`, non-overlapping with `out`.
            unsafe {
                std::ptr::copy_nonoverlapping(raw.as_ptr(), out.as_mut_ptr().cast::<u8>(), N * 4);
            }
        }
        #[cfg(not(target_endian = "little"))]
        {
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(4)) {
                *dst = i32::from_le_bytes(chunk.try_into().unwrap());
            }
        }
        Ok(out)
    }

    #[inline]
    pub fn read_i64_array<const N: usize>(&mut self) -> CdrResult<[i64; N]> {
        let mut out = [0i64; N];
        if N == 0 {
            return Ok(out);
        }
        self.align(8)?;
        let raw = self.take(N * 8)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 8`, non-overlapping with `out`.
            unsafe {
                std::ptr::copy_nonoverlapping(raw.as_ptr(), out.as_mut_ptr().cast::<u8>(), N * 8);
            }
        }
        #[cfg(not(target_endian = "little"))]
        {
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(8)) {
                *dst = i64::from_le_bytes(chunk.try_into().unwrap());
            }
        }
        Ok(out)
    }

    #[inline]
    pub fn read_u64_array<const N: usize>(&mut self) -> CdrResult<[u64; N]> {
        let mut out = [0u64; N];
        if N == 0 {
            return Ok(out);
        }
        self.align(8)?;
        let raw = self.take(N * 8)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 8`, non-overlapping with `out`.
            unsafe {
                std::ptr::copy_nonoverlapping(raw.as_ptr(), out.as_mut_ptr().cast::<u8>(), N * 8);
            }
        }
        #[cfg(not(target_endian = "little"))]
        {
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(8)) {
                *dst = u64::from_le_bytes(chunk.try_into().unwrap());
            }
        }
        Ok(out)
    }

    pub fn read_livox_points(
        &mut self,
        max_len: usize,
    ) -> CdrResult<Vec<crate::generated::messages::LivoxPoint>> {
        let count = self.read_u32()? as usize;
        if max_len > 0 && count > max_len {
            return Err(CdrError("cdr struct sequence exceeds bounds".into()));
        }
        if count == 0 {
            return Ok(Vec::new());
        }
        let total = count
            .checked_mul(20)
            .and_then(|v| v.checked_sub(1))
            .ok_or_else(|| CdrError("cdr livox point sequence overflow".into()))?;
        let raw = self.take(total)?;
        let mut out = Vec::with_capacity(count);
        let head = &raw[..(count - 1) * 20];
        for chunk in head.chunks_exact(20) {
            out.push(crate::generated::messages::LivoxPoint {
                offset_time: u32::from_le_bytes(chunk[0..4].try_into().unwrap()),
                x: f32::from_le_bytes(chunk[4..8].try_into().unwrap()),
                y: f32::from_le_bytes(chunk[8..12].try_into().unwrap()),
                z: f32::from_le_bytes(chunk[12..16].try_into().unwrap()),
                reflectivity: chunk[16],
                tag: chunk[17],
                line: chunk[18],
            });
        }
        let tail = &raw[(count - 1) * 20..];
        out.push(crate::generated::messages::LivoxPoint {
            offset_time: u32::from_le_bytes(tail[0..4].try_into().unwrap()),
            x: f32::from_le_bytes(tail[4..8].try_into().unwrap()),
            y: f32::from_le_bytes(tail[8..12].try_into().unwrap()),
            z: f32::from_le_bytes(tail[12..16].try_into().unwrap()),
            reflectivity: tail[16],
            tag: tail[17],
            line: tail[18],
        });
        Ok(out)
    }

    pub fn read_points(&mut self, max_len: usize) -> CdrResult<Vec<crate::generated::messages::Point>> {
        let count = self.read_u32()? as usize;
        if max_len > 0 && count > max_len {
            return Err(CdrError("cdr struct sequence exceeds bounds".into()));
        }
        if count == 0 {
            return Ok(Vec::new());
        }
        self.align(8)?;
        let total = count
            .checked_mul(24)
            .ok_or_else(|| CdrError("cdr point sequence overflow".into()))?;
        let raw = self.take(total)?;
        let mut out = Vec::with_capacity(count);
        for chunk in raw.chunks_exact(24) {
            out.push(crate::generated::messages::Point {
                x: f64::from_le_bytes(chunk[0..8].try_into().unwrap()),
                y: f64::from_le_bytes(chunk[8..16].try_into().unwrap()),
                z: f64::from_le_bytes(chunk[16..24].try_into().unwrap()),
            });
        }
        Ok(out)
    }

    pub fn read_hit_bounds(
        &mut self,
        max_len: usize,
    ) -> CdrResult<Vec<crate::generated::messages::MapCollisionHitBounds>> {
        let count = self.read_u32()? as usize;
        if max_len > 0 && count > max_len {
            return Err(CdrError("cdr struct sequence exceeds bounds".into()));
        }
        if count == 0 {
            return Ok(Vec::new());
        }
        let cell0 = self.read_u32()?;
        self.align(8)?;
        let b0 = self.take(48)?;
        let rest = count - 1;
        let rest_bytes = rest
            .checked_mul(56)
            .ok_or_else(|| CdrError("cdr hit_bounds sequence overflow".into()))?;
        let raw = self.take(rest_bytes)?;
        let mut out = Vec::with_capacity(count);
        out.push(crate::generated::messages::MapCollisionHitBounds {
            cell_index: cell0,
            minimum: unpack_point(&b0[0..24]),
            maximum: unpack_point(&b0[24..48]),
        });
        for chunk in raw.chunks_exact(56) {
            out.push(crate::generated::messages::MapCollisionHitBounds {
                cell_index: u32::from_le_bytes(chunk[0..4].try_into().unwrap()),
                minimum: unpack_point(&chunk[8..32]),
                maximum: unpack_point(&chunk[32..56]),
            });
        }
        Ok(out)
    }
}

#[inline(always)]
fn pack_point(p: &crate::generated::messages::Point, dst: &mut [u8]) {
    dst[0..8].copy_from_slice(&p.x.to_le_bytes());
    dst[8..16].copy_from_slice(&p.y.to_le_bytes());
    dst[16..24].copy_from_slice(&p.z.to_le_bytes());
}

#[inline(always)]
fn unpack_point(src: &[u8]) -> crate::generated::messages::Point {
    crate::generated::messages::Point {
        x: f64::from_le_bytes(src[0..8].try_into().unwrap()),
        y: f64::from_le_bytes(src[8..16].try_into().unwrap()),
        z: f64::from_le_bytes(src[16..24].try_into().unwrap()),
    }
}

fn pack_livox_points(pts: &[crate::generated::messages::LivoxPoint], dst: &mut [u8]) {
    let last_idx = pts.len() - 1;
    for (p, chunk) in pts[..last_idx].iter().zip(dst.chunks_exact_mut(20)) {
        chunk[0..4].copy_from_slice(&p.offset_time.to_le_bytes());
        chunk[4..8].copy_from_slice(&p.x.to_le_bytes());
        chunk[8..12].copy_from_slice(&p.y.to_le_bytes());
        chunk[12..16].copy_from_slice(&p.z.to_le_bytes());
        chunk[16] = p.reflectivity;
        chunk[17] = p.tag;
        chunk[18] = p.line;
        chunk[19] = 0;
    }
    let last = &pts[last_idx];
    let tail = &mut dst[last_idx * 20..];
    tail[0..4].copy_from_slice(&last.offset_time.to_le_bytes());
    tail[4..8].copy_from_slice(&last.x.to_le_bytes());
    tail[8..12].copy_from_slice(&last.y.to_le_bytes());
    tail[12..16].copy_from_slice(&last.z.to_le_bytes());
    tail[16] = last.reflectivity;
    tail[17] = last.tag;
    tail[18] = last.line;
}

fn pack_points(pts: &[crate::generated::messages::Point], dst: &mut [u8]) {
    for (p, chunk) in pts.iter().zip(dst.chunks_exact_mut(24)) {
        pack_point(p, chunk);
    }
}

fn pack_hit_bounds(bounds: &[crate::generated::messages::MapCollisionHitBounds], dst: &mut [u8]) {
    for (b, chunk) in bounds.iter().zip(dst.chunks_exact_mut(56)) {
        chunk[0..4].copy_from_slice(&b.cell_index.to_le_bytes());
        chunk[4..8].fill(0);
        pack_point(&b.minimum, &mut chunk[8..32]);
        pack_point(&b.maximum, &mut chunk[32..56]);
    }
}

#[cfg(test)]
mod bench_lane2 {
    use std::hint::black_box;
    use std::time::Instant;

    use crate::cdr::{CdrDecode, CdrEncode};
    use crate::generated::messages::{
        ExternalCommand, ExternalJointCommand, Header, Imu, LivoxFrame, LivoxPoint,
        MapCollisionHitBounds, MapCollisionLayer, PlanResult, Point, PointCloud2, PointField, Time,
    };

    #[test]
    #[ignore]
    fn bench_lane2_zenoh() {
        // 1. LivoxFrame 20k points: encoded_cdr_len + encode_cdr_into_slice
        let livox = LivoxFrame {
            header: Header {
                stamp: Time { sec: 100, nanosec: 12345 },
                frame_id: "livox_frame".to_owned(),
            },
            timebase: 1_700_000_000_000_000_000,
            point_num: 20_000,
            lidar_id: 9,
            rsvd: [0, 0, 0],
            points: (0..20_000u32)
                .map(|i| LivoxPoint {
                    offset_time: i * 5000,
                    x: (i % 100) as f32 * 0.1,
                    y: (i / 100) as f32 * 0.1,
                    z: 0.5,
                    reflectivity: (i & 0xff) as u8,
                    tag: 0,
                    line: (i & 3) as u8,
                })
                .collect(),
        };
        let mut buf = vec![0u8; livox.encoded_cdr_len() + 64];
        let t_l = Instant::now();
        for _ in 0..100 {
            let len = livox.encoded_cdr_len();
            let wrote = livox.encode_cdr_into_slice(&mut buf[..len]);
            black_box(wrote);
        }
        let livox_us = t_l.elapsed().as_secs_f64() * 1e6 / 100.0;

        // 2. PointCloud2 320KB payload
        let pc2 = PointCloud2 {
            header: Header {
                stamp: Time { sec: 100, nanosec: 0 },
                frame_id: "map".to_owned(),
            },
            height: 1,
            width: 20_000,
            fields: vec![
                PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
                PointField { name: "intensity".into(), offset: 12, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 16,
            row_step: 320_000,
            data: vec![0x5Au8; 320_000],
            is_dense: true,
        };
        let mut pbuf = vec![0u8; pc2.encoded_cdr_len() + 64];
        let t_p = Instant::now();
        for _ in 0..200 {
            let len = pc2.encoded_cdr_len();
            let wrote = pc2.encode_cdr_into_slice(&mut pbuf[..len]);
            black_box(wrote);
        }
        let pc2_us = t_p.elapsed().as_secs_f64() * 1e6 / 200.0;

        // 3. MapCollisionLayer 3x64KB bitmaps + 2000 hit_bounds
        let mcl = MapCollisionLayer {
            header: Header {
                stamp: Time { sec: 10, nanosec: 20 },
                frame_id: "map".to_owned(),
            },
            reset_epoch: 1,
            observation_sequence: 42,
            generation: 99,
            live: true,
            resolution: 0.2,
            size_x: 128,
            size_y: 128,
            size_z: 32,
            aabb_min: Point { x: -10.0, y: -10.0, z: -1.0 },
            aabb_max: Point { x: 10.0, y: 10.0, z: 5.0 },
            complete: true,
            inflated_occupied_bits: vec![0xAA; 65_536],
            measured_occupied_bits: vec![0x55; 65_536],
            known_free_bits: vec![0xFF; 65_536],
            hit_bounds: (0..2_000u32)
                .map(|i| MapCollisionHitBounds {
                    cell_index: i,
                    minimum: Point { x: 0.0, y: 0.0, z: 0.0 },
                    maximum: Point { x: 0.2, y: 0.2, z: 0.2 },
                })
                .collect(),
        };
        let mut mbuf = vec![0u8; mcl.encoded_cdr_len() + 64];
        let t_m = Instant::now();
        for _ in 0..100 {
            let len = mcl.encoded_cdr_len();
            let wrote = mcl.encode_cdr_into_slice(&mut mbuf[..len]);
            black_box(wrote);
        }
        let mcl_us = t_m.elapsed().as_secs_f64() * 1e6 / 100.0;

        // 4. PlanResult 2000 waypoints
        let plan = PlanResult {
            header: Header { stamp: Time { sec: 1, nanosec: 2 }, frame_id: "map".into() },
            request_id: "req-0001".into(),
            feasible: true,
            start_valid: true,
            reason: "ok".into(),
            elapsed_ms: 1.25,
            planner: "octoplanner3d".into(),
            start: Point { x: 0.0, y: 0.0, z: 0.0 },
            goal: Point { x: 50.0, y: 20.0, z: 3.0 },
            path: (0..2_000)
                .map(|i| Point { x: i as f64 * 0.1, y: 0.0, z: 0.0 })
                .collect(),
        };
        let mut plbuf = vec![0u8; plan.encoded_cdr_len() + 64];
        let t_pl = Instant::now();
        for _ in 0..200 {
            let len = plan.encoded_cdr_len();
            let wrote = plan.encode_cdr_into_slice(&mut plbuf[..len]);
            black_box(wrote);
        }
        let plan_us = t_pl.elapsed().as_secs_f64() * 1e6 / 200.0;

        // 5. ExternalCommand ([ExternalJointCommand; 16]) + Imu (3x [f64; 9]) round-trip
        let mut ext = ExternalCommand {
            host_boot_id: "host-01".into(),
            session_id: "sess-01".into(),
            frame_sequence: 100,
            source_boottime_ns: 123456789,
            input_window: 10,
            heartbeat: true,
            joints: Default::default(),
        };
        for j in 0..16 {
            ext.joints[j] = ExternalJointCommand { q: j as f64 * 0.1, dq: 0.01, kp: 20.0, kd: 0.5, tau: 0.0 };
        }
        let ext_wire = ext.encode_cdr();
        let t_ext = Instant::now();
        for _ in 0..10_000 {
            let dec = ExternalCommand::decode_cdr(&ext_wire).unwrap();
            black_box(dec.joints[0].q);
        }
        let ext_dec_ns = t_ext.elapsed().as_secs_f64() * 1e9 / 10_000.0;

        let imu = Imu {
            header: Header { stamp: Time { sec: 5, nanosec: 100 }, frame_id: "imu".into() },
            ..Default::default()
        };
        let imu_wire = imu.encode_cdr();
        let t_imu = Instant::now();
        for _ in 0..20_000 {
            let dec = Imu::decode_cdr(&imu_wire).unwrap();
            black_box(dec.orientation_covariance[0]);
        }
        let imu_dec_ns = t_imu.elapsed().as_secs_f64() * 1e9 / 20_000.0;

        println!(
            "[LANE2_BENCH zenoh_bus] livox_20k={livox_us:.1}us | pc2_320k={pc2_us:.1}us | mcl={mcl_us:.1}us | plan_2k={plan_us:.1}us | ext_dec={ext_dec_ns:.0}ns | imu_dec={imu_dec_ns:.0}ns"
        );
    }

    // Verify cdr_size_exact matches CdrWriter::new_counter and encode/decode round-trips
    // across all alignment phases and sequence lengths.
    #[test]
    fn cdr_size_exact_and_bulk_parity() {
        use crate::cdr::CdrWriter;

        let check_msg = |msg: &dyn CdrEncode| {
            let mut counter = CdrWriter::new_counter();
            msg.encode_cdr_into(&mut counter);
            assert_eq!(msg.cdr_size_exact(), Some(counter.len()));
            assert_eq!(msg.encoded_cdr_len(), counter.len());
            let mut slice_buf = vec![0xCCu8; counter.len()];
            let wrote = msg.encode_cdr_into_slice(&mut slice_buf);
            assert_eq!(wrote, counter.len());
            assert_eq!(slice_buf, msg.encode_cdr());
        };

        for pad_len in 0..16usize {
            let fid = "a".repeat(pad_len);
            for &n in &[0usize, 1, 2, 3, 10] {
                let lf = LivoxFrame {
                    header: Header { stamp: Time { sec: 7, nanosec: 9 }, frame_id: fid.clone() },
                    timebase: 123_456_789,
                    point_num: n as u32,
                    lidar_id: 3,
                    rsvd: [1, 2, 3],
                    points: (0..n as u32)
                        .map(|i| LivoxPoint {
                            offset_time: i * 100 + 7,
                            x: i as f32 + 0.25,
                            y: -(i as f32),
                            z: 0.5,
                            reflectivity: (i * 13) as u8,
                            tag: (i & 7) as u8,
                            line: (i & 3) as u8,
                        })
                        .collect(),
                };
                check_msg(&lf);
                assert_eq!(LivoxFrame::decode_cdr(&lf.encode_cdr()).unwrap(), lf);

                let mcl = MapCollisionLayer {
                    header: Header { stamp: Time { sec: 1, nanosec: 2 }, frame_id: fid.clone() },
                    reset_epoch: 1,
                    observation_sequence: 2,
                    generation: 3,
                    live: true,
                    resolution: 0.2,
                    size_x: 4,
                    size_y: 5,
                    size_z: 6,
                    aabb_min: Point { x: -1.0, y: -2.0, z: -3.0 },
                    aabb_max: Point { x: 4.0, y: 5.0, z: 6.0 },
                    complete: true,
                    inflated_occupied_bits: vec![0xAA; pad_len],
                    measured_occupied_bits: vec![0x55; pad_len + 1],
                    known_free_bits: vec![0xFF; pad_len + 2],
                    hit_bounds: (0..n as u32)
                        .map(|i| MapCollisionHitBounds {
                            cell_index: i + 10,
                            minimum: Point { x: i as f64, y: -1.0, z: 0.5 },
                            maximum: Point { x: i as f64 + 0.2, y: 1.0, z: 2.5 },
                        })
                        .collect(),
                };
                check_msg(&mcl);
                assert_eq!(MapCollisionLayer::decode_cdr(&mcl.encode_cdr()).unwrap(), mcl);

                let plan = PlanResult {
                    header: Header { stamp: Time { sec: 3, nanosec: 4 }, frame_id: fid.clone() },
                    request_id: fid.clone(),
                    feasible: true,
                    start_valid: false,
                    reason: "ok".into(),
                    elapsed_ms: 1.5,
                    planner: "mls".into(),
                    start: Point { x: 1.0, y: 2.0, z: 3.0 },
                    goal: Point { x: 4.0, y: 5.0, z: 6.0 },
                    path: (0..n)
                        .map(|i| Point { x: i as f64, y: i as f64 * 0.5, z: 1.0 })
                        .collect(),
                };
                check_msg(&plan);
                assert_eq!(PlanResult::decode_cdr(&plan.encode_cdr()).unwrap(), plan);

                let pc2 = PointCloud2 {
                    header: Header { stamp: Time { sec: 5, nanosec: 6 }, frame_id: fid.clone() },
                    height: 1,
                    width: n as u32,
                    fields: vec![PointField { name: fid.clone(), offset: 0, datatype: 7, count: 1 }],
                    is_bigendian: false,
                    point_step: 4,
                    row_step: (n * 4) as u32,
                    data: vec![0x33; n * 4 + (pad_len & 3)],
                    is_dense: true,
                };
                check_msg(&pc2);
                assert_eq!(PointCloud2::decode_cdr(&pc2.encode_cdr()).unwrap(), pc2);
            }

            let mut ext = ExternalCommand {
                host_boot_id: fid.clone(),
                session_id: "s".repeat((pad_len + 3) % 11),
                frame_sequence: 77,
                source_boottime_ns: 99,
                input_window: 5,
                heartbeat: (pad_len & 1) == 0,
                joints: Default::default(),
            };
            for j in 0..16 {
                ext.joints[j] = ExternalJointCommand {
                    q: j as f64,
                    dq: 0.1,
                    kp: 2.0,
                    kd: 0.3,
                    tau: -0.4,
                };
            }
            check_msg(&ext);
            assert_eq!(ExternalCommand::decode_cdr(&ext.encode_cdr()).unwrap(), ext);

            let imu = Imu {
                header: Header { stamp: Time { sec: 9, nanosec: 10 }, frame_id: fid.clone() },
                orientation_covariance: [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0],
                angular_velocity_covariance: [9.0; 9],
                linear_acceleration_covariance: [-1.0; 9],
                ..Default::default()
            };
            check_msg(&imu);
            assert_eq!(Imu::decode_cdr(&imu.encode_cdr()).unwrap(), imu);
        }
    }
}
