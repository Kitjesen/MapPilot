//! Bitset helpers, row unpacking/packing, and slice eviction.

use super::*;

#[derive(Clone, Copy, Debug)]
pub(super) struct FastDivU32 {
    d: u32,
    mul: u64,
}

impl FastDivU32 {
    #[inline(always)]
    pub(super) fn new(d: usize) -> Self {
        let d32 = d.max(1) as u32;
        let mul = if d32 <= 1 {
            0
        } else {
            (((u64::MAX as u128) / (d32 as u128)) + 1) as u64
        };
        Self { d: d32, mul }
    }

    // Exact floor(n / d) for all n < 2^32 and d >= 1 via single 64x64->128 high multiply.
    #[inline(always)]
    pub(super) fn div(self, n: usize) -> usize {
        if self.d <= 1 {
            n
        } else {
            (((n as u128) * (self.mul as u128)) >> 64) as usize
        }
    }
}

#[inline(always)]
pub(super) fn fast_floor_i32(x: f64) -> i32 {
    let i = x as i32;
    i.saturating_sub(i32::from(x < (i as f64)))
}

#[inline(always)]
pub(super) fn cell_floor(x: f64, res: f64) -> i32 {
    fast_floor_i32(x / res)
}

#[inline(always)]
pub(super) fn wrap_add(a: usize, b: usize, n: usize) -> usize {
    let s = a + b;
    if s >= n { s - n } else { s }
}

#[inline(always)]
pub(super) fn unwrap_sub(p: usize, r: usize, n: usize) -> usize {
    if p >= r { p - r } else { p + n - r }
}

#[inline(always)]
pub(super) fn apply_miss_word_free(lo: &mut [i8], mut w_free: u64) -> u64 {
    let mut sat_set = 0u64;
    if w_free == u64::MAX && lo.len() >= 64 {
        for (i, cell) in lo[..64].iter_mut().enumerate() {
            let next = cell.saturating_add(L_MISS).max(L_MIN);
            *cell = next;
            if next == L_MIN {
                sat_set |= 1u64 << i;
            }
        }
        return sat_set;
    }
    while w_free != 0 {
        let tz = w_free.trailing_zeros() as usize;
        w_free &= w_free - 1;
        let next = lo[tz].saturating_add(L_MISS).max(L_MIN);
        lo[tz] = next;
        if next == L_MIN {
            sat_set |= 1u64 << tz;
        }
    }
    sat_set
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
pub(super) fn for_each_dirty_z_word_range(
    z_dirty: &[u64],
    sz: usize,
    plane: usize,
    n_words: usize,
    mut f: impl FnMut(usize, usize, usize),
) {
    let mut prev_end = 0usize;
    for pz in 0..sz {
        if !test_bit(z_dirty, pz) {
            continue;
        }
        let wi0 = ((pz * plane) >> 6).max(prev_end);
        let wi1 = (((pz + 1) * plane + 63) >> 6).min(n_words);
        prev_end = wi1;
        f(pz, wi0, wi1);
    }
}

#[inline(always)]
pub(super) fn mark_word_z_flags(
    flags: &mut [bool],
    base: usize,
    pz: usize,
    plane: usize,
    sz: usize,
) {
    if base < pz * plane && pz > 0 {
        flags[pz - 1] = true;
    }
    flags[pz] = true;
    if base + 64 > (pz + 1) * plane && pz + 1 < sz {
        flags[pz + 1] = true;
    }
}

#[inline]
pub(super) fn active_bit_span(words: &[u64], limit: usize) -> Option<(usize, usize)> {
    let mut lo = usize::MAX;
    let mut hi = 0usize;
    for (wi, &w) in words.iter().enumerate() {
        if w != 0 {
            let first = (wi << 6) + w.trailing_zeros() as usize;
            let last = (wi << 6) + (63 - w.leading_zeros() as usize);
            if first < limit {
                lo = lo.min(first);
                hi = hi.max(last.min(limit - 1));
            }
        }
    }
    (lo != usize::MAX).then_some((lo, hi + 1))
}

#[inline(always)]
pub(super) fn for_each_bit_word(start: usize, len: usize, mut f: impl FnMut(usize, u64)) {
    if len == 0 {
        return;
    }
    let end = start + len;
    let first_wi = start >> 6;
    let last_wi = (end - 1) >> 6;
    let start_mask = u64::MAX << (start & 63);
    let end_off = end & 63;
    let end_mask = if end_off == 0 { u64::MAX } else { (1u64 << end_off) - 1 };
    for wi in first_wi..=last_wi {
        let mut mask = u64::MAX;
        if wi == first_wi {
            mask &= start_mask;
        }
        if wi == last_wi {
            mask &= end_mask;
        }
        f(wi, mask);
    }
}

#[inline(always)]
pub(super) fn clear_bit_range(a: &mut [u64], start: usize, len: usize) {
    for_each_bit_word(start, len, |wi, mask| a[wi] &= !mask);
}

#[inline(always)]
pub(super) fn clear_bit_range_pair(
    a: &mut [u64],
    b: &mut [u64],
    start: usize,
    len: usize,
) -> usize {
    let mut cleared = 0usize;
    for_each_bit_word(start, len, |wi, mask| {
        let aw = a[wi] & mask;
        if aw != 0 {
            cleared += aw.count_ones() as usize;
            a[wi] &= !mask;
        }
        b[wi] &= !mask;
    });
    cleared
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
    let end_mask = if end_off == 0 { 0xFFu8 } else { (1u8 << end_off) - 1 };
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
pub(super) fn shrd64(lo: u64, hi: u64, sh: u32) -> u64 {
    (((lo as u128) | ((hi as u128) << 64)) >> sh) as u64
}

// Callers guarantee `words` has at least 1 trailing sentinel word beyond `(bit_pos >> 6)`.
#[inline(always)]
pub(super) fn read_u64_shrd(words: &[u64], bit_pos: usize) -> u64 {
    let wi = bit_pos >> 6;
    shrd64(words[wi], words[wi + 1], (bit_pos & 63) as u32)
}

// Unpack one physical X-row from ring-wrapped `bits` into logical `out[..row_words]`.
#[inline(always)]
pub(super) fn unpack_phys_row_words(
    bits: &[u64],
    p_row: usize,
    sx: usize,
    rx: usize,
    row_words: usize,
    tail_mask: u64,
    out: &mut [u64],
) -> bool {
    let mut any = 0u64;
    if rx == 0 {
        for (wk, dst) in out.iter_mut().enumerate().take(row_words) {
            let mut val = read_u64_shrd(bits, p_row + (wk << 6));
            if wk + 1 == row_words {
                val &= tail_mask;
            }
            *dst = val;
            any |= val;
        }
        return any != 0;
    }
    let first_x = sx - rx;
    for (wk, dst) in out.iter_mut().enumerate().take(row_words) {
        let b = wk << 6;
        let valid_bits = (sx - b).min(64);
        let mut val = if b + valid_bits <= first_x {
            read_u64_shrd(bits, p_row + rx + b)
        } else if b >= first_x {
            read_u64_shrd(bits, p_row + (b - first_x))
        } else {
            let n1 = first_x - b;
            let mask1 = (1u64 << n1) - 1;
            (read_u64_shrd(bits, p_row + rx + b) & mask1)
                | (read_u64_shrd(bits, p_row) << n1)
        };
        if wk + 1 == row_words {
            val &= tail_mask;
        }
        *dst = val;
        any |= val;
    }
    any != 0
}

#[allow(clippy::too_many_arguments)]
pub(super) fn unpack_phys_slice_to_rows(
    bits: &[u64],
    p_plane: usize,
    sx: usize,
    sy: usize,
    rx: usize,
    ry: usize,
    row_words: usize,
    tail_mask: u64,
    dst_rows: &mut [u64],
) {
    let y_split = sy - ry;
    for ly in 0..y_split {
        let off = ly * row_words;
        let _ = unpack_phys_row_words(
            bits, p_plane + (ry + ly) * sx, sx, rx, row_words, tail_mask,
            &mut dst_rows[off..off + row_words],
        );
    }
    for py in 0..ry {
        let off = (y_split + py) * row_words;
        let _ = unpack_phys_row_words(
            bits, p_plane + py * sx, sx, rx, row_words, tail_mask,
            &mut dst_rows[off..off + row_words],
        );
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
pub(super) fn push_rows_to_stream(
    rows: &[u64],
    sx: usize,
    num_rows: usize,
    row_words: usize,
    acc: &mut u64,
    acc_bits: &mut u32,
    out: &mut [u8],
    out_byte: &mut usize,
) {
    let full_w = sx >> 6;
    let tail_bits = (sx & 63) as u32;
    if (sx & 7) == 0 && *acc_bits == 0 {
        let tail_bytes = (tail_bits >> 3) as usize;
        let mut ob = *out_byte;
        for row_idx in 0..num_rows {
            let r = row_idx * row_words;
            for k in 0..full_w {
                out[ob..ob + 8].copy_from_slice(&rows[r + k].to_le_bytes());
                ob += 8;
            }
            if tail_bytes > 0 {
                let bytes = rows[r + full_w].to_le_bytes();
                out[ob..ob + tail_bytes].copy_from_slice(&bytes[..tail_bytes]);
                ob += tail_bytes;
            }
        }
        *out_byte = ob;
        return;
    }
    for row_idx in 0..num_rows {
        let r = row_idx * row_words;
        for k in 0..full_w {
            let chunk = rows[r + k];
            let ab = *acc_bits;
            out[*out_byte..*out_byte + 8].copy_from_slice(&(*acc | (chunk << ab)).to_le_bytes());
            *out_byte += 8;
            *acc = if ab == 0 { 0 } else { chunk >> (64 - ab) };
        }
        if tail_bits > 0 {
            let chunk = rows[r + full_w];
            let ab = *acc_bits;
            let combined = *acc | (chunk << ab);
            let total = ab + tail_bits;
            if total >= 64 {
                out[*out_byte..*out_byte + 8].copy_from_slice(&combined.to_le_bytes());
                *out_byte += 8;
                *acc = if ab == 0 { 0 } else { chunk >> (64 - ab) };
                *acc_bits = total - 64;
            } else {
                *acc = combined;
                *acc_bits = total;
            }
        }
    }
}

#[inline(always)]
pub(super) fn finish_rows_stream(acc: u64, out: &mut [u8], out_byte: usize) {
    if out_byte < out.len() {
        let bytes = acc.to_le_bytes();
        let rem = out.len() - out_byte;
        out[out_byte..].copy_from_slice(&bytes[..rem]);
    }
}

pub(super) fn pack_all_rows_to_bytes(
    rows: &[u64],
    sx: usize,
    sy: usize,
    sz: usize,
    row_words: usize,
    out: &mut [u8],
) {
    let (mut acc, mut acc_bits, mut out_byte) = (0u64, 0u32, 0usize);
    push_rows_to_stream(rows, sx, sz * sy, row_words, &mut acc, &mut acc_bits, out, &mut out_byte);
    finish_rows_stream(acc, out, out_byte);
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
pub(super) fn evict_word_range<F: FnMut(u32)>(
    lo: &mut [i8],
    occ: &mut [u64],
    kf: &mut [u64],
    sat: &mut [u64],
    rel_start: usize,
    run_len: usize,
    z_base: usize,
    has_occ: bool,
    has_kf: bool,
    clear_deferred_lo: bool,
    occ_dec: &mut u32,
    kf_dec: &mut usize,
    mut on_occ_evict: F,
) {
    let mut had_any = false;
    if has_occ {
        for_each_bit_word(rel_start, run_len, |wi, mask| {
            let mut w = occ[wi] & mask;
            if w != 0 {
                had_any = true;
                occ[wi] &= !w;
                *occ_dec += w.count_ones();
                let word_base = z_base + (wi << 6);
                while w != 0 {
                    let p = (word_base + w.trailing_zeros() as usize) as u32;
                    w &= w - 1;
                    on_occ_evict(p);
                }
            }
        });
    }
    if has_kf {
        for_each_bit_word(rel_start, run_len, |wi, mask| {
            let kf_w = kf[wi] & mask;
            if kf_w != 0 {
                had_any = true;
                *kf_dec += kf_w.count_ones() as usize;
                kf[wi] &= !mask;
                sat[wi] &= !mask;
            }
        });
    }
    if had_any || clear_deferred_lo {
        lo[rel_start..rel_start + run_len].fill(0);
    }
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub(super) fn evict_slice_range(
    lo_slice: &mut [i8],
    occ_slice: &mut [u64],
    kf_slice: &mut [u64],
    sat_slice: &mut [u64],
    rel_start: usize,
    run_len: usize,
    z_base: usize,
    has_occ: bool,
    has_kf: bool,
    clear_deferred_lo: bool,
    evicted_shards: &mut [Vec<u32>; HIT_BOUNDS_SHARDS],
    occ_dec: &mut u32,
    kf_dec: &mut usize,
) {
    evict_word_range(
        lo_slice, occ_slice, kf_slice, sat_slice, rel_start, run_len, z_base, has_occ, has_kf,
        clear_deferred_lo, occ_dec, kf_dec,
        |p| evicted_shards[hit_bounds_shard(p)].push(p),
    );
}
