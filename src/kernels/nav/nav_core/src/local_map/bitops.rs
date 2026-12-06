//! Fast integer division, multiplicative physical-cell hashing, and 64-bit bitset helpers.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

// Zero-dependency multiplicative hash for u32 physical voxel indices.
// Mixes both low bits (bucket) and top 7 bits (SwissTable h2 tag).
#[derive(Default)]
pub(super) struct FxHasher {
    hash: u64,
}

impl Hasher for FxHasher {
    #[inline(always)]
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.hash = (self.hash.rotate_left(5) ^ (b as u64)).wrapping_mul(0x517cc1b727220a95);
        }
    }

    #[inline(always)]
    fn write_u32(&mut self, i: u32) {
        self.hash = (self.hash.rotate_left(5) ^ (i as u64)).wrapping_mul(0x517cc1b727220a95);
    }

    #[inline(always)]
    fn write_i32(&mut self, i: i32) {
        self.hash = (self.hash.rotate_left(5) ^ (i as u32 as u64)).wrapping_mul(0x517cc1b727220a95);
    }

    #[inline(always)]
    fn finish(&self) -> u64 {
        self.hash ^ (self.hash >> 32)
    }
}

pub(super) type FxHashMap<K, V> = HashMap<K, V, BuildHasherDefault<FxHasher>>;

#[derive(Clone, Copy, Debug)]
pub(super) struct FastDiv {
    mult: u64,
    shift: u32,
}

impl FastDiv {
    #[inline]
    pub(super) fn new(d: usize) -> Self {
        let d64 = d.max(1) as u64;
        let s = d64.next_power_of_two().trailing_zeros();
        let shift = 32 + s;
        let mult = (1u128 << shift).div_ceil(d64 as u128) as u64;
        Self { mult, shift }
    }

    #[inline(always)]
    pub(super) fn div(&self, n: usize) -> usize {
        (((n as u64 as u128) * (self.mult as u128)) >> self.shift) as usize
    }
}

#[inline(always)]
pub(super) fn wrap_add(a: usize, b: usize, n: usize) -> usize {
    let s = a + b;
    if s >= n {
        s - n
    } else {
        s
    }
}

#[inline(always)]
pub(super) fn unwrap_sub(p: usize, r: usize, n: usize) -> usize {
    if p >= r {
        p - r
    } else {
        p + n - r
    }
}

#[inline(always)]
pub(super) fn test_bit(words: &[u64], idx: usize) -> bool {
    (words[idx >> 6] & (1u64 << (idx & 63))) != 0
}

#[inline(always)]
pub(super) fn set_bit(words: &mut [u64], idx: usize) {
    words[idx >> 6] |= 1u64 << (idx & 63);
}

#[inline(always)]
pub(super) fn clear_bit(words: &mut [u64], idx: usize) {
    words[idx >> 6] &= !(1u64 << (idx & 63));
}

#[inline(always)]
pub(super) fn set_byte_bit_range(out: &mut [u8], start: usize, len: usize) {
    if len == 0 {
        return;
    }
    let end = start + len;
    let first_byte = start >> 3;
    let last_byte = (end - 1) >> 3;
    let start_mask = 0xFFu8 << (start & 7);
    let end_off = end & 7;
    let end_mask = if end_off == 0 {
        0xFFu8
    } else {
        (1u8 << end_off) - 1
    };
    if first_byte == last_byte {
        out[first_byte] |= start_mask & end_mask;
        return;
    }
    out[first_byte] |= start_mask;
    if first_byte + 1 < last_byte {
        out[first_byte + 1..last_byte].fill(0xFF);
    }
    out[last_byte] |= end_mask;
}

#[inline(always)]
pub(super) fn for_each_set_bit(words: &[u64], start: usize, len: usize, mut f: impl FnMut(usize)) {
    if len == 0 {
        return;
    }
    let end = start + len;
    let mut wi = start >> 6;
    let last_wi = (end - 1) >> 6;
    let start_mask = u64::MAX << (start & 63);
    let end_off = end & 63;
    let end_mask = if end_off == 0 {
        u64::MAX
    } else {
        (1u64 << end_off) - 1
    };

    let mut w = words[wi] & start_mask;
    if wi == last_wi {
        w &= end_mask;
        while w != 0 {
            f((wi << 6) + w.trailing_zeros() as usize);
            w &= w - 1;
        }
        return;
    }
    while w != 0 {
        f((wi << 6) + w.trailing_zeros() as usize);
        w &= w - 1;
    }
    wi += 1;
    while wi < last_wi {
        let mut w = words[wi];
        while w != 0 {
            f((wi << 6) + w.trailing_zeros() as usize);
            w &= w - 1;
        }
        wi += 1;
    }
    let mut w = words[last_wi] & end_mask;
    while w != 0 {
        f((last_wi << 6) + w.trailing_zeros() as usize);
        w &= w - 1;
    }
}

#[inline(always)]
pub(super) fn clear_bit_range(words: &mut [u64], start: usize, len: usize) -> usize {
    if len == 0 {
        return 0;
    }
    let end = start + len;
    let mut wi = start >> 6;
    let last_wi = (end - 1) >> 6;
    let start_mask = u64::MAX << (start & 63);
    let end_off = end & 63;
    let end_mask = if end_off == 0 {
        u64::MAX
    } else {
        (1u64 << end_off) - 1
    };

    if wi == last_wi {
        let mask = start_mask & end_mask;
        let removed = (words[wi] & mask).count_ones() as usize;
        words[wi] &= !mask;
        return removed;
    }
    let mut removed = (words[wi] & start_mask).count_ones() as usize;
    words[wi] &= !start_mask;
    wi += 1;
    while wi < last_wi {
        let w = words[wi];
        if w != 0 {
            removed += w.count_ones() as usize;
            words[wi] = 0;
        }
        wi += 1;
    }
    removed += (words[last_wi] & end_mask).count_ones() as usize;
    words[last_wi] &= !end_mask;
    removed
}

#[inline(always)]
pub(super) fn any_bit_in_range(words: &[u64], start: usize, len: usize) -> bool {
    if len == 0 {
        return false;
    }
    let end = start + len;
    let mut wi = start >> 6;
    let last_wi = (end - 1) >> 6;
    let start_mask = u64::MAX << (start & 63);
    let end_off = end & 63;
    let end_mask = if end_off == 0 {
        u64::MAX
    } else {
        (1u64 << end_off) - 1
    };
    if wi == last_wi {
        return (words[wi] & start_mask & end_mask) != 0;
    }
    if (words[wi] & start_mask) != 0 {
        return true;
    }
    wi += 1;
    while wi < last_wi {
        if words[wi] != 0 {
            return true;
        }
        wi += 1;
    }
    (words[last_wi] & end_mask) != 0
}

#[inline(always)]
pub(super) fn read_u64_bits(words: &[u64], bit_pos: usize, n: usize) -> u64 {
    let wi = bit_pos >> 6;
    let bo = bit_pos & 63;
    let mut val = words[wi] >> bo;
    if bo + n > 64 {
        val |= words[wi + 1] << (64 - bo);
    }
    if n < 64 {
        val & ((1u64 << n) - 1)
    } else {
        val
    }
}

#[inline(always)]
pub(super) fn read_u64_at_bit(words: &[u64], bit_pos: usize) -> u64 {
    let wi = bit_pos >> 6;
    let bo = bit_pos & 63;
    let lo = words[wi] >> bo;
    if bo == 0 || wi + 1 >= words.len() {
        lo
    } else {
        lo | (words[wi + 1] << (64 - bo))
    }
}

#[inline(always)]
pub(super) fn or_u64_at_bit(words: &mut [u64], bit_pos: usize, val: u64) {
    let wi = bit_pos >> 6;
    let bo = bit_pos & 63;
    words[wi] |= val << bo;
    if bo != 0 && wi + 1 < words.len() {
        words[wi + 1] |= val >> (64 - bo);
    }
}

#[inline(always)]
pub(super) fn copy_bytes_from_u64(src: &[u64], src_byte: usize, dst: &mut [u8]) {
    let len = dst.len();
    if len == 0 {
        return;
    }
    let mut sb = src_byte;
    let mut db = 0usize;
    let rem_align = sb & 7;
    if rem_align != 0 {
        let take = (8 - rem_align).min(len);
        let bytes = src[sb >> 3].to_le_bytes();
        dst[..take].copy_from_slice(&bytes[rem_align..rem_align + take]);
        sb += take;
        db += take;
    }
    let words = (len - db) >> 3;
    if words > 0 {
        let wi = sb >> 3;
        for (d, &w) in dst[db..db + words * 8]
            .chunks_exact_mut(8)
            .zip(&src[wi..wi + words])
        {
            d.copy_from_slice(&w.to_le_bytes());
        }
        db += words * 8;
        sb += words * 8;
    }
    if db < len {
        let bytes = src[sb >> 3].to_le_bytes();
        dst[db..len].copy_from_slice(&bytes[..len - db]);
    }
}

#[inline]
pub(super) fn overwrite_plane_from_rows(
    dst: &mut [u64],
    plane_bit: usize,
    sx: usize,
    sy: usize,
    out_slice: &[u64],
    row_words: usize,
    all_dirty: bool,
) {
    let plane = sx * sy;
    if (plane_bit & 63) == 0 && (plane & 63) == 0 {
        let mut wi = plane_bit >> 6;
        let mut acc = 0u64;
        let mut bits = 0u32;
        for ly in 0..sy {
            let src_row = &out_slice[ly * row_words..(ly + 1) * row_words];
            let mut rem = sx;
            for &val in src_row {
                let take = rem.min(64) as u32;
                let v = if take == 64 {
                    val
                } else {
                    val & ((1u64 << take) - 1)
                };
                if bits == 0 {
                    if take == 64 {
                        dst[wi] = v;
                        wi += 1;
                    } else {
                        acc = v;
                        bits = take;
                    }
                } else {
                    acc |= v << bits;
                    if bits + take >= 64 {
                        dst[wi] = acc;
                        wi += 1;
                        let overflow = bits + take - 64;
                        acc = if overflow == 0 {
                            0
                        } else {
                            v >> (64 - bits)
                        };
                        bits = overflow;
                    } else {
                        bits += take;
                    }
                }
                rem -= take as usize;
            }
        }
        debug_assert_eq!(bits, 0);
        return;
    }

    if !all_dirty {
        clear_bit_range(dst, plane_bit, plane);
    }
    for ly in 0..sy {
        let src_row = &out_slice[ly * row_words..(ly + 1) * row_words];
        let mut db = plane_bit + ly * sx;
        let mut rem = sx;
        for &val in src_row {
            let take = rem.min(64);
            if val != 0 {
                let wi = db >> 6;
                let bo = db & 63;
                dst[wi] |= val << bo;
                if bo != 0 && bo + take > 64 {
                    dst[wi + 1] |= val >> (64 - bo);
                }
            }
            db += take;
            rem -= take;
        }
    }
}

#[inline(always)]
pub(super) fn copy_bit_span(src: &[u64], src_bit: usize, dst: &mut [u8], dst_bit: usize, count: usize) {
    let mut s = src_bit;
    let mut d = dst_bit;
    let mut rem = count;
    while rem > 0 {
        let sw = s >> 6;
        let sb = s & 63;
        let take = (64 - sb).min(rem);
        let mask = if take == 64 {
            u64::MAX
        } else {
            (1u64 << take) - 1
        };
        let mut chunk = (src[sw] >> sb) & mask;
        if chunk != 0 {
            let byte_idx = d >> 3;
            let bit_off = d & 7;
            if bit_off == 0 && byte_idx + 8 <= dst.len() {
                let bytes = chunk.to_le_bytes();
                let nbytes = (take + 7) >> 3;
                for i in 0..nbytes {
                    dst[byte_idx + i] |= bytes[i];
                }
            } else {
                let mut db = d;
                let mut bits = take;
                while bits > 0 && chunk != 0 {
                    let bi = db >> 3;
                    let bo = db & 7;
                    let b_take = (8 - bo).min(bits);
                    let b_mask = ((1u16 << b_take) - 1) as u8;
                    let val = (chunk as u8) & b_mask;
                    if val != 0 {
                        dst[bi] |= val << bo;
                    }
                    chunk >>= b_take;
                    db += b_take;
                    bits -= b_take;
                }
            }
        }
        s += take;
        d += take;
        rem -= take;
    }
}
