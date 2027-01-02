//! Zero-dependency OMG XCDR1 Little-Endian wire codec for LingTu Zenoh messages.
//!
//! Encapsulation header: `[0x00, 0x01, 0x00, 0x00]` (CDR_LE).
//! Alignment offsets are measured relative to payload start (byte 4),
//! matching ROS 2 `rmw_zenoh` and Foxglove Studio CDR framing.

use std::fmt;
use std::mem::{offset_of, size_of};

pub const CDR_LE_HEADER: [u8; 4] = [0x00, 0x01, 0x00, 0x00];

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CdrError(pub String);

#[cold]
#[inline(never)]
fn err_truncated(aligned: usize, len: usize) -> CdrError {
    if aligned > len {
        CdrError("cdr buffer truncated during alignment".to_owned())
    } else {
        CdrError("cdr buffer truncated".to_owned())
    }
}

#[cold]
#[inline(never)]
fn cdr_err(msg: &'static str) -> CdrError {
    CdrError(msg.to_owned())
}

#[cold]
#[inline(never)]
fn slice_overflow(needed: usize, cap: usize) -> ! {
    panic!("cdr slice writer overflow (needed {needed}, cap {cap})");
}

#[cold]
#[inline(never)]
fn slice_align_overflow(needed: usize, cap: usize) -> ! {
    panic!("cdr slice writer alignment overflow (needed {needed}, cap {cap})");
}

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
                if end > buf.len() {
                    slice_overflow(end, buf.len());
                }
                // SAFETY: `end <= buf.len()` and `bytes` cannot alias `buf` (`&mut` vs `&`).
                unsafe {
                    std::ptr::copy_nonoverlapping(bytes.as_ptr(), buf.as_mut_ptr().add(*pos), bytes.len());
                }
                *pos = end;
            }
            WriterTarget::Count(n) => *n += bytes.len(),
        }
    }

    /// Reserve `len` output bytes and invoke `fill` on the exact destination slice
    /// (no-op for `Count` writers).
    #[inline]
    pub fn write_with_len<F: FnOnce(&mut [u8])>(&mut self, len: usize, fill: F) {
        if len == 0 {
            return;
        }
        match &mut self.target {
            WriterTarget::Count(n) => *n += len,
            WriterTarget::Vec(v) => {
                let start = v.len();
                v.resize(start + len, 0);
                fill(&mut v[start..start + len]);
            }
            WriterTarget::Slice { buf, pos } => {
                let end = *pos + len;
                if end > buf.len() {
                    slice_overflow(end, buf.len());
                }
                fill(&mut buf[*pos..end]);
                *pos = end;
            }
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
                if end > buf.len() {
                    slice_align_overflow(end, buf.len());
                }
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
                if end > buf.len() {
                    slice_overflow(end, buf.len());
                }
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
                v.reserve(total);
                // SAFETY: `v` has capacity >= `start + total`, and `pack_livox_points_ptr`
                // initializes every byte in `[start..start + total)`.
                unsafe {
                    pack_livox_points_ptr(pts, v.as_mut_ptr().add(start));
                    v.set_len(start + total);
                }
            }
            WriterTarget::Slice { buf, pos } => {
                let end = *pos + total;
                if end > buf.len() {
                    slice_overflow(end, buf.len());
                }
                // SAFETY: `end <= buf.len()` ensures `total` writable bytes at `buf.add(*pos)`.
                unsafe {
                    pack_livox_points_ptr(pts, buf.as_mut_ptr().add(*pos));
                }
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
                v.reserve(total);
                // SAFETY: `v` has capacity >= `start + total`, and `pack_points_ptr`
                // initializes every byte in `[start..start + total)`.
                unsafe {
                    pack_points_ptr(pts, v.as_mut_ptr().add(start));
                    v.set_len(start + total);
                }
            }
            WriterTarget::Slice { buf, pos } => {
                let end = *pos + total;
                if end > buf.len() {
                    slice_overflow(end, buf.len());
                }
                // SAFETY: `end <= buf.len()` ensures `total` writable bytes at `buf.add(*pos)`.
                unsafe {
                    pack_points_ptr(pts, buf.as_mut_ptr().add(*pos));
                }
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
                v.reserve(total);
                // SAFETY: `v` has capacity >= `start + total`, and `pack_hit_bounds_ptr`
                // initializes every byte in `[start..start + total)`.
                unsafe {
                    pack_hit_bounds_ptr(rest, v.as_mut_ptr().add(start));
                    v.set_len(start + total);
                }
            }
            WriterTarget::Slice { buf, pos } => {
                let end = *pos + total;
                if end > buf.len() {
                    slice_overflow(end, buf.len());
                }
                // SAFETY: `end <= buf.len()` ensures `total` writable bytes at `buf.add(*pos)`.
                unsafe {
                    pack_hit_bounds_ptr(rest, buf.as_mut_ptr().add(*pos));
                }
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
            return Err(cdr_err("cdr buffer shorter than 4-byte header"));
        }
        if data[0] != 0x00 || data[1] != 0x01 {
            return Err(cdr_err(
                "unsupported cdr encapsulation (expected CDR_LE 0x0001)",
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
        let aligned = 4 + (((self.pos - 4) + (n - 1)) & !(n - 1));
        if aligned > self.data.len() {
            return Err(cdr_err("cdr buffer truncated during alignment"));
        }
        self.pos = aligned;
        Ok(())
    }

    #[inline(always)]
    fn take(&mut self, n: usize) -> CdrResult<&'a [u8]> {
        if n > self.remaining() {
            return Err(cdr_err("cdr buffer truncated"));
        }
        let slice = &self.data[self.pos..self.pos + n];
        self.pos += n;
        Ok(slice)
    }

    #[inline(always)]
    fn read_aligned_bytes<const N: usize>(&mut self) -> CdrResult<[u8; N]> {
        debug_assert!(N.is_power_of_two() && self.pos >= 4);
        let aligned = 4 + (((self.pos - 4) + (N - 1)) & !(N - 1));
        let end = aligned + N;
        if end > self.data.len() {
            return Err(err_truncated(aligned, self.data.len()));
        }
        // SAFETY: `aligned <= end <= self.data.len()` and `end - aligned == N`.
        let out = unsafe {
            std::ptr::read_unaligned(self.data.as_ptr().add(aligned).cast::<[u8; N]>())
        };
        self.pos = end;
        Ok(out)
    }

    #[inline(always)]
    fn take_aligned(&mut self, align: usize, n: usize) -> CdrResult<&'a [u8]> {
        debug_assert!(align.is_power_of_two() && self.pos >= 4);
        let aligned = 4 + (((self.pos - 4) + (align - 1)) & !(align - 1));
        let end = aligned + n;
        if end > self.data.len() {
            return Err(err_truncated(aligned, self.data.len()));
        }
        self.pos = end;
        // SAFETY: `aligned <= end <= self.data.len()`.
        Ok(unsafe { self.data.get_unchecked(aligned..end) })
    }

    #[inline(always)]
    pub fn read_bool(&mut self) -> CdrResult<bool> {
        Ok(self.read_u8()? != 0)
    }

    #[inline(always)]
    pub fn read_u8(&mut self) -> CdrResult<u8> {
        let pos = self.pos;
        if pos >= self.data.len() {
            return Err(cdr_err("cdr buffer truncated"));
        }
        self.pos = pos + 1;
        Ok(self.data[pos])
    }

    #[inline(always)]
    pub fn read_i32(&mut self) -> CdrResult<i32> {
        Ok(i32::from_le_bytes(self.read_aligned_bytes::<4>()?))
    }

    #[inline(always)]
    pub fn read_u32(&mut self) -> CdrResult<u32> {
        Ok(u32::from_le_bytes(self.read_aligned_bytes::<4>()?))
    }

    #[inline(always)]
    pub fn read_i64(&mut self) -> CdrResult<i64> {
        Ok(i64::from_le_bytes(self.read_aligned_bytes::<8>()?))
    }

    #[inline(always)]
    pub fn read_u64(&mut self) -> CdrResult<u64> {
        Ok(u64::from_le_bytes(self.read_aligned_bytes::<8>()?))
    }

    #[inline(always)]
    pub fn read_f32(&mut self) -> CdrResult<f32> {
        Ok(f32::from_le_bytes(self.read_aligned_bytes::<4>()?))
    }

    #[inline(always)]
    pub fn read_f64(&mut self) -> CdrResult<f64> {
        Ok(f64::from_le_bytes(self.read_aligned_bytes::<8>()?))
    }

    #[inline]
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

    #[inline(always)]
    pub fn read_u8_array<const N: usize>(&mut self) -> CdrResult<[u8; N]> {
        let raw = self.take(N)?;
        // SAFETY: `raw.len() == N`.
        Ok(unsafe { std::ptr::read_unaligned(raw.as_ptr().cast::<[u8; N]>()) })
    }

    #[inline(always)]
    pub fn read_f32_array<const N: usize>(&mut self) -> CdrResult<[f32; N]> {
        if N == 0 {
            return Ok([0.0f32; N]);
        }
        let raw = self.take_aligned(4, N * 4)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 4` and LE layout matches XCDR1 LE.
            Ok(unsafe { std::ptr::read_unaligned(raw.as_ptr().cast::<[f32; N]>()) })
        }
        #[cfg(not(target_endian = "little"))]
        {
            let mut out = [0.0f32; N];
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(4)) {
                *dst = f32::from_le_bytes(chunk.try_into().unwrap());
            }
            Ok(out)
        }
    }

    #[inline(always)]
    pub fn read_f64_array<const N: usize>(&mut self) -> CdrResult<[f64; N]> {
        if N == 0 {
            return Ok([0.0f64; N]);
        }
        let raw = self.take_aligned(8, N * 8)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 8` and LE layout matches XCDR1 LE.
            Ok(unsafe { std::ptr::read_unaligned(raw.as_ptr().cast::<[f64; N]>()) })
        }
        #[cfg(not(target_endian = "little"))]
        {
            let mut out = [0.0f64; N];
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(8)) {
                *dst = f64::from_le_bytes(chunk.try_into().unwrap());
            }
            Ok(out)
        }
    }

    #[inline(always)]
    pub fn read_u32_array<const N: usize>(&mut self) -> CdrResult<[u32; N]> {
        if N == 0 {
            return Ok([0u32; N]);
        }
        let raw = self.take_aligned(4, N * 4)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 4` and LE layout matches XCDR1 LE.
            Ok(unsafe { std::ptr::read_unaligned(raw.as_ptr().cast::<[u32; N]>()) })
        }
        #[cfg(not(target_endian = "little"))]
        {
            let mut out = [0u32; N];
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(4)) {
                *dst = u32::from_le_bytes(chunk.try_into().unwrap());
            }
            Ok(out)
        }
    }

    #[inline(always)]
    pub fn read_i32_array<const N: usize>(&mut self) -> CdrResult<[i32; N]> {
        if N == 0 {
            return Ok([0i32; N]);
        }
        let raw = self.take_aligned(4, N * 4)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 4` and LE layout matches XCDR1 LE.
            Ok(unsafe { std::ptr::read_unaligned(raw.as_ptr().cast::<[i32; N]>()) })
        }
        #[cfg(not(target_endian = "little"))]
        {
            let mut out = [0i32; N];
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(4)) {
                *dst = i32::from_le_bytes(chunk.try_into().unwrap());
            }
            Ok(out)
        }
    }

    #[inline(always)]
    pub fn read_i64_array<const N: usize>(&mut self) -> CdrResult<[i64; N]> {
        if N == 0 {
            return Ok([0i64; N]);
        }
        let raw = self.take_aligned(8, N * 8)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 8` and LE layout matches XCDR1 LE.
            Ok(unsafe { std::ptr::read_unaligned(raw.as_ptr().cast::<[i64; N]>()) })
        }
        #[cfg(not(target_endian = "little"))]
        {
            let mut out = [0i64; N];
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(8)) {
                *dst = i64::from_le_bytes(chunk.try_into().unwrap());
            }
            Ok(out)
        }
    }

    #[inline(always)]
    pub fn read_u64_array<const N: usize>(&mut self) -> CdrResult<[u64; N]> {
        if N == 0 {
            return Ok([0u64; N]);
        }
        let raw = self.take_aligned(8, N * 8)?;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: `raw.len() == N * 8` and LE layout matches XCDR1 LE.
            Ok(unsafe { std::ptr::read_unaligned(raw.as_ptr().cast::<[u64; N]>()) })
        }
        #[cfg(not(target_endian = "little"))]
        {
            let mut out = [0u64; N];
            for (dst, chunk) in out.iter_mut().zip(raw.chunks_exact(8)) {
                *dst = u64::from_le_bytes(chunk.try_into().unwrap());
            }
            Ok(out)
        }
    }

    pub fn read_livox_points(
        &mut self,
        max_len: usize,
    ) -> CdrResult<Vec<crate::generated::messages::LivoxPoint>> {
        let count = self.read_u32()? as usize;
        if max_len > 0 && count > max_len {
            return Err(cdr_err("cdr struct sequence exceeds bounds"));
        }
        if count == 0 {
            return Ok(Vec::new());
        }
        let total = count
            .checked_mul(20)
            .and_then(|v| v.checked_sub(1))
            .ok_or_else(|| cdr_err("cdr livox point sequence overflow"))?;
        let raw = self.take(total)?;
        let mut out = Vec::<crate::generated::messages::LivoxPoint>::with_capacity(count);
        let src = raw.as_ptr();
        let dst = out.as_mut_ptr();
        // SAFETY: `raw` holds `count * 20 - 1` bytes, so every `i < count` has at least 19 bytes
        // at `src.add(i * 20)`, and `out` has capacity >= `count`.
        unsafe {
            for i in 0..count {
                let p = src.add(i * 20);
                let offset_time = u32::from_le_bytes(std::ptr::read_unaligned(p.cast::<[u8; 4]>()));
                let x = f32::from_le_bytes(std::ptr::read_unaligned(p.add(4).cast::<[u8; 4]>()));
                let y = f32::from_le_bytes(std::ptr::read_unaligned(p.add(8).cast::<[u8; 4]>()));
                let z = f32::from_le_bytes(std::ptr::read_unaligned(p.add(12).cast::<[u8; 4]>()));
                dst.add(i).write(crate::generated::messages::LivoxPoint {
                    offset_time,
                    x,
                    y,
                    z,
                    reflectivity: *p.add(16),
                    tag: *p.add(17),
                    line: *p.add(18),
                });
            }
            out.set_len(count);
        }
        Ok(out)
    }

    pub fn read_points(&mut self, max_len: usize) -> CdrResult<Vec<crate::generated::messages::Point>> {
        let count = self.read_u32()? as usize;
        if max_len > 0 && count > max_len {
            return Err(cdr_err("cdr struct sequence exceeds bounds"));
        }
        if count == 0 {
            return Ok(Vec::new());
        }
        self.align(8)?;
        let total = count
            .checked_mul(24)
            .ok_or_else(|| cdr_err("cdr point sequence overflow"))?;
        let raw = self.take(total)?;
        let mut out = Vec::<crate::generated::messages::Point>::with_capacity(count);
        if POINT_IS_WIRE_LE {
            // SAFETY: `POINT_IS_WIRE_LE` proves `Point` is 24 bytes `(x, y, z)` with no padding
            // on a little-endian target; `raw.len() == count * 24 == total`.
            unsafe {
                std::ptr::copy_nonoverlapping(raw.as_ptr(), out.as_mut_ptr().cast::<u8>(), total);
                out.set_len(count);
            }
        } else {
            let dst = out.as_mut_ptr();
            // SAFETY: `out` has capacity >= `count` and every chunk has 24 bytes.
            unsafe {
                for (i, chunk) in raw.chunks_exact(24).enumerate() {
                    dst.add(i).write(unpack_point(chunk));
                }
                out.set_len(count);
            }
        }
        Ok(out)
    }

    pub fn read_hit_bounds(
        &mut self,
        max_len: usize,
    ) -> CdrResult<Vec<crate::generated::messages::MapCollisionHitBounds>> {
        let count = self.read_u32()? as usize;
        if max_len > 0 && count > max_len {
            return Err(cdr_err("cdr struct sequence exceeds bounds"));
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
            .ok_or_else(|| cdr_err("cdr hit_bounds sequence overflow"))?;
        let raw = self.take(rest_bytes)?;
        let mut out = Vec::<crate::generated::messages::MapCollisionHitBounds>::with_capacity(count);
        let dst = out.as_mut_ptr();
        // SAFETY: `out` has capacity >= `count`, `b0.len() == 48`, and `raw.len() == rest * 56`.
        unsafe {
            dst.write(crate::generated::messages::MapCollisionHitBounds {
                cell_index: cell0,
                minimum: unpack_point(&b0[0..24]),
                maximum: unpack_point(&b0[24..48]),
            });
            for (i, chunk) in raw.chunks_exact(56).enumerate() {
                dst.add(i + 1).write(crate::generated::messages::MapCollisionHitBounds {
                    cell_index: u32::from_le_bytes(chunk[0..4].try_into().unwrap()),
                    minimum: unpack_point(&chunk[8..32]),
                    maximum: unpack_point(&chunk[32..56]),
                });
            }
            out.set_len(count);
        }
        Ok(out)
    }
}

const POINT_IS_WIRE_LE: bool = cfg!(target_endian = "little")
    && size_of::<crate::generated::messages::Point>() == 24
    && offset_of!(crate::generated::messages::Point, x) == 0
    && offset_of!(crate::generated::messages::Point, y) == 8
    && offset_of!(crate::generated::messages::Point, z) == 16;

const LIVOX_HEAD_IS_WIRE_LE: bool = cfg!(target_endian = "little")
    && offset_of!(crate::generated::messages::LivoxPoint, offset_time) == 0
    && offset_of!(crate::generated::messages::LivoxPoint, x) == 4
    && offset_of!(crate::generated::messages::LivoxPoint, y) == 8
    && offset_of!(crate::generated::messages::LivoxPoint, z) == 12;

const HIT_BOUNDS_PAIR_IS_WIRE_LE: bool = POINT_IS_WIRE_LE
    && offset_of!(crate::generated::messages::MapCollisionHitBounds, minimum) + 24
        == offset_of!(crate::generated::messages::MapCollisionHitBounds, maximum);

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

/// # Safety
/// `dst` must point to at least `pts.len() * 20 - 1` writable bytes (for non-empty `pts`).
unsafe fn pack_livox_points_ptr(pts: &[crate::generated::messages::LivoxPoint], dst: *mut u8) {
    let last_idx = pts.len() - 1;
    let mut d = dst;
    if LIVOX_HEAD_IS_WIRE_LE {
        let head = &pts[..last_idx];
        let mut chunks = head.chunks_exact(4);
        for c in &mut chunks {
            for (k, p) in c.iter().enumerate() {
                let dp = d.add(k * 20);
                // SAFETY: `LIVOX_HEAD_IS_WIRE_LE` guarantees bytes 0..16 of `LivoxPoint` are the
                // initialized LE fields `(offset_time, x, y, z)` with no padding bytes.
                std::ptr::copy_nonoverlapping(std::ptr::from_ref(p).cast::<u8>(), dp, 16);
                let tail4 = (p.reflectivity as u32)
                    | ((p.tag as u32) << 8)
                    | ((p.line as u32) << 16);
                std::ptr::write_unaligned(dp.add(16).cast::<u32>(), tail4.to_le());
            }
            d = d.add(80);
        }
        for p in chunks.remainder() {
            std::ptr::copy_nonoverlapping(std::ptr::from_ref(p).cast::<u8>(), d, 16);
            let tail4 = (p.reflectivity as u32)
                | ((p.tag as u32) << 8)
                | ((p.line as u32) << 16);
            std::ptr::write_unaligned(d.add(16).cast::<u32>(), tail4.to_le());
            d = d.add(20);
        }
        let last = &pts[last_idx];
        std::ptr::copy_nonoverlapping(std::ptr::from_ref(last).cast::<u8>(), d, 16);
        *d.add(16) = last.reflectivity;
        *d.add(17) = last.tag;
        *d.add(18) = last.line;
    } else {
        for p in &pts[..last_idx] {
            let w0 = (p.offset_time as u64) | ((p.x.to_bits() as u64) << 32);
            let w1 = (p.y.to_bits() as u64) | ((p.z.to_bits() as u64) << 32);
            let w2 = (p.reflectivity as u32)
                | ((p.tag as u32) << 8)
                | ((p.line as u32) << 16);
            std::ptr::write_unaligned(d.cast::<u64>(), w0.to_le());
            std::ptr::write_unaligned(d.add(8).cast::<u64>(), w1.to_le());
            std::ptr::write_unaligned(d.add(16).cast::<u32>(), w2.to_le());
            d = d.add(20);
        }
        let last = &pts[last_idx];
        let w0 = (last.offset_time as u64) | ((last.x.to_bits() as u64) << 32);
        let w1 = (last.y.to_bits() as u64) | ((last.z.to_bits() as u64) << 32);
        std::ptr::write_unaligned(d.cast::<u64>(), w0.to_le());
        std::ptr::write_unaligned(d.add(8).cast::<u64>(), w1.to_le());
        *d.add(16) = last.reflectivity;
        *d.add(17) = last.tag;
        *d.add(18) = last.line;
    }
}

/// # Safety
/// `dst` must point to at least `pts.len() * 24` writable bytes.
unsafe fn pack_points_ptr(pts: &[crate::generated::messages::Point], dst: *mut u8) {
    if POINT_IS_WIRE_LE {
        std::ptr::copy_nonoverlapping(pts.as_ptr().cast::<u8>(), dst, pts.len() * 24);
    } else {
        let mut d = dst;
        for p in pts {
            std::ptr::write_unaligned(d.cast::<u64>(), p.x.to_bits().to_le());
            std::ptr::write_unaligned(d.add(8).cast::<u64>(), p.y.to_bits().to_le());
            std::ptr::write_unaligned(d.add(16).cast::<u64>(), p.z.to_bits().to_le());
            d = d.add(24);
        }
    }
}

/// # Safety
/// `dst` must point to at least `bounds.len() * 56` writable bytes.
unsafe fn pack_hit_bounds_ptr(
    bounds: &[crate::generated::messages::MapCollisionHitBounds],
    dst: *mut u8,
) {
    let mut d = dst;
    if HIT_BOUNDS_PAIR_IS_WIRE_LE {
        for b in bounds {
            // Write `cell_index` (bytes 0..4) and 4-byte alignment zero pad (bytes 4..8) in one store.
            std::ptr::write_unaligned(d.cast::<u64>(), (b.cell_index as u64).to_le());
            std::ptr::copy_nonoverlapping(std::ptr::from_ref(&b.minimum).cast::<u8>(), d.add(8), 48);
            d = d.add(56);
        }
    } else {
        for b in bounds {
            std::ptr::write_unaligned(d.cast::<u64>(), (b.cell_index as u64).to_le());
            std::ptr::write_unaligned(d.add(8).cast::<u64>(), b.minimum.x.to_bits().to_le());
            std::ptr::write_unaligned(d.add(16).cast::<u64>(), b.minimum.y.to_bits().to_le());
            std::ptr::write_unaligned(d.add(24).cast::<u64>(), b.minimum.z.to_bits().to_le());
            std::ptr::write_unaligned(d.add(32).cast::<u64>(), b.maximum.x.to_bits().to_le());
            std::ptr::write_unaligned(d.add(40).cast::<u64>(), b.maximum.y.to_bits().to_le());
            std::ptr::write_unaligned(d.add(48).cast::<u64>(), b.maximum.z.to_bits().to_le());
            d = d.add(56);
        }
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
            planner: "toponav3d".into(),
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
