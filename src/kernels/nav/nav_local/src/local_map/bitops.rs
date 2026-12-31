//! Bitset helpers, SWAR 2D morphological dilation, row packing, and slice eviction.

use super::*;

#[derive(Clone, Copy, Debug)]
pub(super) struct DilateStep {
    pub(super) src: usize,
    pub(super) dst: usize,
    d: u32,
}

// Build minimal boundary-exact symmetric shift-OR chain covering every span half-width.
// Invariant: each step uses `1 <= d <= min(src_radius + 1, 63)` so boundary-clipped bits
// at `0` and `sx - 1` never create interior gaps on subsequent inward shifts.
pub(super) fn build_dilate_plan(spans: &[InflationSpan]) -> (Vec<DilateStep>, Vec<(i32, usize)>, usize) {
    let mut needed: Vec<usize> = spans.iter().map(|s| s.x_max.max(0) as usize).collect();
    needed.sort_unstable();
    needed.dedup();

    let mut radii: Vec<usize> = vec![0];
    let mut plan: Vec<DilateStep> = Vec::new();
    for target in needed {
        while !radii.contains(&target) {
            if let Some(src) = radii
                .iter()
                .position(|&r| r < target && target - r <= (r + 1).min(63))
            {
                let dst = radii.len();
                plan.push(DilateStep {
                    src,
                    dst,
                    d: (target - radii[src]) as u32,
                });
                radii.push(target);
            } else {
                let src = radii.len() - 1;
                let step = (radii[src] + 1).min(63).min(target - radii[src]);
                let dst = radii.len();
                plan.push(DilateStep {
                    src,
                    dst,
                    d: step as u32,
                });
                radii.push(radii[src] + step);
            }
        }
    }
    let span_slots: Vec<(i32, usize)> = spans
        .iter()
        .map(|s| {
            let h = s.x_max.max(0) as usize;
            let slot = radii.iter().position(|&r| r == h).unwrap_or(0);
            (s.dy, slot)
        })
        .collect();
    (plan, span_slots, radii.len())
}

// Lazily-materialized logical measured/inflated caches guarded by an uncontended Mutex
// so `&self` pack/query methods stay backward-compatible while `update()` skips 2D SWAR

// Branchless SSE2-inline floor to i32 (bit-identical to x.floor() as i32 for all f64,
// avoiding slow external libm `floor` calls on targets without SSE4.1 `roundsd`).
#[inline(always)]
pub(super) fn fast_floor_i32(x: f64) -> i32 {
    let i = x as i32;
    i.saturating_sub(i32::from(x < (i as f64)))
}

// Unified world-to-grid-cell floor matching SCAN's GridAxis (`x / res`).
#[inline(always)]
pub(super) fn cell_floor(x: f64, res: f64) -> i32 {
    fast_floor_i32(x / res)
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
pub(super) fn apply_miss_word_free(lo: &mut [i8], mut w_free: u64) -> u64 {
    let mut sat_set = 0u64;
    if w_free == u64::MAX {
        for k in (0..64).step_by(8) {
            let mut byte = 0u8;
            for j in 0..8 {
                let next = lo[k + j].saturating_add(L_MISS).max(L_MIN);
                lo[k + j] = next;
                byte |= u8::from(next == L_MIN) << j;
            }
            sat_set |= (byte as u64) << k;
        }
    } else if w_free.count_ones() >= 24 {
        let orig = w_free;
        for k in (0..64).step_by(8) {
            let mut byte = 0u8;
            for j in 0..8 {
                let add = if ((orig >> (k + j)) & 1) != 0 { L_MISS } else { 0 };
                let next = lo[k + j].saturating_add(add).max(L_MIN);
                lo[k + j] = next;
                byte |= u8::from(next == L_MIN) << j;
            }
            sat_set |= (byte as u64) << k;
        }
        sat_set &= orig;
    } else {
        while w_free != 0 {
            let tz = w_free.trailing_zeros() as usize;
            w_free &= w_free - 1;
            let next = lo[tz].saturating_add(L_MISS).max(L_MIN);
            lo[tz] = next;
            if next == L_MIN {
                sat_set |= 1u64 << tz;
            }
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
    if lo == usize::MAX {
        None
    } else {
        Some((lo, hi + 1))
    }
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
pub(super) fn dilate_step_row<const RW: usize>(a: [u64; RW], d: u32, tail_mask: u64) -> [u64; RW] {
    let mut out = [0u64; RW];
    if RW == 1 {
        out[0] = (a[0] | (a[0] << d) | (a[0] >> d)) & tail_mask;
        return out;
    }
    let sh = 64 - d;
    out[0] = a[0] | (a[0] << d) | (a[0] >> d) | (a[1] << sh);
    let mut k = 1;
    while k + 1 < RW {
        out[k] = a[k] | (a[k] << d) | (a[k - 1] >> sh) | (a[k] >> d) | (a[k + 1] << sh);
        k += 1;
    }
    out[RW - 1] =
        (a[RW - 1] | (a[RW - 1] << d) | (a[RW - 2] >> sh) | (a[RW - 1] >> d)) & tail_mask;
    out
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
pub(super) fn dilate_rows_fixed<const RW: usize>(
    src: &[u64],
    dst: &mut [u64],
    sy: usize,
    y_lo: usize,
    y_hi: usize,
    tail_mask: u64,
    plan: &[DilateStep],
    span_slots: &[(i32, usize)],
) {
    let mut sbuf = [[0u64; RW]; 16];
    let sy_u = sy as u32;
    for ly in y_lo..=y_hi {
        let r = ly * RW;
        let mut row = [0u64; RW];
        let mut any = 0u64;
        for k in 0..RW {
            let v = src[r + k];
            row[k] = v;
            any |= v;
        }
        if any == 0 {
            continue;
        }
        sbuf[0] = row;
        for step in plan {
            sbuf[step.dst] = dilate_step_row::<RW>(sbuf[step.src], step.d, tail_mask);
        }
        let ly_i = ly as i32;
        for &(dy, slot) in span_slots {
            let ny = ly_i + dy;
            if (ny as u32) < sy_u {
                let base = (ny as usize) * RW;
                let b = sbuf[slot];
                for k in 0..RW {
                    dst[base + k] |= b[k];
                }
            }
        }
    }
}

// Bit-parallel SWAR 2D disk dilation on a logical row-aligned Z-slice (`sy * row_words`).
// Returns exact count of inflated bits set in `dst`.
#[allow(clippy::too_many_arguments)]
pub(super) fn dilate_plane_2d(
    src: &[u64],
    dst: &mut [u64],
    sy: usize,
    row_words: usize,
    tail_mask: u64,
    plan: &[DilateStep],
    span_slots: &[(i32, usize)],
    num_slots: usize,
    scratch: &mut Vec<u64>,
) -> usize {
    dst.fill(0);
    if row_words == 4 && num_slots <= 16 {
        dilate_rows_fixed::<4>(src, dst, sy, 0, sy - 1, tail_mask, plan, span_slots);
    } else if row_words == 1 && num_slots <= 16 {
        dilate_rows_fixed::<1>(src, dst, sy, 0, sy - 1, tail_mask, plan, span_slots);
    } else {
        let needed = num_slots * row_words;
        if scratch.len() < needed {
            scratch.resize(needed, 0);
        }
        let sbuf = &mut scratch[..needed];
        let sy_u = sy as u32;
        for ly in 0..sy {
            let r = ly * row_words;
            let src_row = &src[r..r + row_words];
            if src_row.iter().all(|&w| w == 0) {
                continue;
            }
            sbuf[..row_words].copy_from_slice(src_row);
            for step in plan {
                let s0 = step.src * row_words;
                let d0 = step.dst * row_words;
                let d = step.d;
                let sh = 64 - d;
                if row_words == 1 {
                    let a = sbuf[s0];
                    sbuf[d0] = (a | (a << d) | (a >> d)) & tail_mask;
                } else {
                    sbuf[d0] = sbuf[s0] | (sbuf[s0] << d) | (sbuf[s0] >> d) | (sbuf[s0 + 1] << sh);
                    for k in 1..row_words - 1 {
                        let a = sbuf[s0 + k];
                        sbuf[d0 + k] = a
                            | (a << d)
                            | (sbuf[s0 + k - 1] >> sh)
                            | (a >> d)
                            | (sbuf[s0 + k + 1] << sh);
                    }
                    let last = row_words - 1;
                    let a = sbuf[s0 + last];
                    sbuf[d0 + last] =
                        (a | (a << d) | (sbuf[s0 + last - 1] >> sh) | (a >> d)) & tail_mask;
                }
            }
            let ly_i = ly as i32;
            for &(dy, slot) in span_slots {
                let ny = ly_i + dy;
                if (ny as u32) < sy_u {
                    let s0 = slot * row_words;
                    let base = (ny as usize) * row_words;
                    for k in 0..row_words {
                        dst[base + k] |= sbuf[s0 + k];
                    }
                }
            }
        }
    }
    dst.iter().map(|w| w.count_ones() as usize).sum()
}

// Unpack one physical X-row from ring-wrapped `bits` into logical `out[..row_words]`.
// Returns true iff any bit in the unpacked logical row is set.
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
    if sx == 200 || sx == 220 || sx == 224 {
        let wi = p_row >> 6;
        let bo = (p_row & 63) as u32;
        let w = &bits[wi..wi + 4];
        let (w0, w1, w2, w3) = (w[0], w[1], w[2], w[3]);
        // sx=220 spans a 5th word when bit offset exceeds 36 (256 - 220).
        let w4 = if sx == 220 && bo > 36 { bits[wi + 4] } else { 0 };
        if (w0 | w1 | w2 | w3 | w4) == 0 {
            out[0] = 0;
            out[1] = 0;
            out[2] = 0;
            out[3] = 0;
            return false;
        }
        let k = rx >> 6;
        let sh = (rx & 63) as u32;
        let tail_bits = (sx & 63) as u32;
        let rem_shift = 64 - tail_bits;
        let t_mask = (1u64 << tail_bits) - 1;
        let r0 = shrd64(w0, w1, bo);
        let r1 = shrd64(w1, w2, bo);
        let r2 = shrd64(w2, w3, bo);
        let r3 = shrd64(w3, w4, bo) & t_mask;
        if (r0 | r1 | r2 | r3) == 0 {
            out[0] = 0;
            out[1] = 0;
            out[2] = 0;
            out[3] = 0;
            return false;
        }
        let dup = [
            r0,
            r1,
            r2,
            r3 | (r0 << tail_bits),
            (r0 >> rem_shift) | (r1 << tail_bits),
            (r1 >> rem_shift) | (r2 << tail_bits),
            (r2 >> rem_shift) | (r3 << tail_bits),
            0,
        ];
        out[0] = shrd64(dup[k], dup[k + 1], sh);
        out[1] = shrd64(dup[k + 1], dup[k + 2], sh);
        out[2] = shrd64(dup[k + 2], dup[k + 3], sh);
        out[3] = shrd64(dup[k + 3], dup[k + 4], sh) & t_mask;
        return true;
    }

    let first_x = sx - rx;
    let mut any = 0u64;
    for (wk, dst) in out.iter_mut().enumerate().take(row_words) {
        let b = wk << 6;
        let mut val = if b + 64 <= first_x {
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

// Unpack one physical Z-slice from ring-wrapped `bits` into logical row-aligned `u64` words.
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
            bits,
            p_plane + (ry + ly) * sx,
            sx,
            rx,
            row_words,
            tail_mask,
            &mut dst_rows[off..off + row_words],
        );
    }
    for py in 0..ry {
        let off = (y_split + py) * row_words;
        let _ = unpack_phys_row_words(
            bits,
            p_plane + py * sx,
            sx,
            rx,
            row_words,
            tail_mask,
            &mut dst_rows[off..off + row_words],
        );
    }
}

// Pack one logical row-aligned Z-slice into byte-packed `out_slice` (precondition: `(sx*sy)&7 == 0`).
pub(super) fn pack_rows_slice_to_bytes(
    rows: &[u64],
    sx: usize,
    sy: usize,
    row_words: usize,
    out_slice: &mut [u8],
) {
    if sx == 200 {
        for ly in 0..sy {
            let r = ly * 4;
            let o = ly * 25;
            out_slice[o..o + 8].copy_from_slice(&rows[r].to_le_bytes());
            out_slice[o + 8..o + 16].copy_from_slice(&rows[r + 1].to_le_bytes());
            out_slice[o + 16..o + 24].copy_from_slice(&rows[r + 2].to_le_bytes());
            out_slice[o + 24] = rows[r + 3] as u8;
        }
        return;
    }
    if sx == 220 && (sy & 1) == 0 {
        // Pair two 220-bit rows into 55 exact bytes (7 zero-branch LE stores).
        let pairs = sy >> 1;
        for p in 0..pairs {
            let ra = p * 8;
            let rb = ra + 4;
            let o = p * 55;
            let (a0, a1, a2, a3) = (rows[ra], rows[ra + 1], rows[ra + 2], rows[ra + 3]);
            let (b0, b1, b2, b3) = (rows[rb], rows[rb + 1], rows[rb + 2], rows[rb + 3]);
            out_slice[o..o + 8].copy_from_slice(&a0.to_le_bytes());
            out_slice[o + 8..o + 16].copy_from_slice(&a1.to_le_bytes());
            out_slice[o + 16..o + 24].copy_from_slice(&a2.to_le_bytes());
            out_slice[o + 24..o + 32].copy_from_slice(&(a3 | (b0 << 28)).to_le_bytes());
            out_slice[o + 32..o + 40].copy_from_slice(&((b0 >> 36) | (b1 << 28)).to_le_bytes());
            out_slice[o + 40..o + 48].copy_from_slice(&((b1 >> 36) | (b2 << 28)).to_le_bytes());
            let tail7 = ((b2 >> 36) | (b3 << 28)).to_le_bytes();
            out_slice[o + 48..o + 55].copy_from_slice(&tail7[..7]);
        }
        return;
    }
    if sx == 224 {
        for ly in 0..sy {
            let r = ly * 4;
            let o = ly * 28;
            out_slice[o..o + 8].copy_from_slice(&rows[r].to_le_bytes());
            out_slice[o + 8..o + 16].copy_from_slice(&rows[r + 1].to_le_bytes());
            out_slice[o + 16..o + 24].copy_from_slice(&rows[r + 2].to_le_bytes());
            out_slice[o + 24..o + 28].copy_from_slice(&(rows[r + 3] as u32).to_le_bytes());
        }
        return;
    }
    if (sx & 7) == 0 {
        let row_bytes = sx >> 3;
        let full_w = row_bytes >> 3;
        let rem_b = row_bytes & 7;
        for ly in 0..sy {
            let r = ly * row_words;
            let o = ly * row_bytes;
            for k in 0..full_w {
                out_slice[o + k * 8..o + k * 8 + 8].copy_from_slice(&rows[r + k].to_le_bytes());
            }
            if rem_b > 0 {
                let bytes = rows[r + full_w].to_le_bytes();
                out_slice[o + full_w * 8..o + row_bytes].copy_from_slice(&bytes[..rem_b]);
            }
        }
        return;
    }
    let (mut acc, mut acc_bits, mut out_byte) = (0u64, 0u32, 0usize);
    push_rows_to_stream(rows, sx, sy, row_words, &mut acc, &mut acc_bits, out_slice, &mut out_byte);
    finish_rows_stream(acc, out_slice, out_byte);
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
    for row_idx in 0..num_rows {
        let r = row_idx * row_words;
        for k in 0..full_w {
            let chunk = rows[r + k];
            let ab = *acc_bits;
            let combined = *acc | (chunk << ab);
            out[*out_byte..*out_byte + 8].copy_from_slice(&combined.to_le_bytes());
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

// Stream all logical row-aligned slices into `out` when `(sx*sy) % 8 != 0`.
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

#[inline(always)]
pub(super) fn shrd64(lo: u64, hi: u64, sh: u32) -> u64 {
    let wide = (lo as u128) | ((hi as u128) << 64);
    (wide >> sh) as u64
}

// Branchless 64-bit funnel load (compiles to a single x86 `shrd` instruction).
// Callers guarantee `bits` has at least 1 trailing sentinel word beyond `(bit_pos >> 6)`.
#[inline(always)]
pub(super) fn read_u64_shrd(words: &[u64], bit_pos: usize) -> u64 {
    let wi = bit_pos >> 6;
    let bo = (bit_pos & 63) as u32;
    shrd64(words[wi], words[wi + 1], bo)
}

#[inline(always)]
pub(super) fn clear_bit_range(a: &mut [u64], rel_start: usize, run_len: usize) {
    if run_len == 0 {
        return;
    }
    let rel_end = rel_start + run_len;
    let first_wi = rel_start >> 6;
    let last_wi = (rel_end - 1) >> 6;
    let start_mask = u64::MAX << (rel_start & 63);
    let end_off = rel_end & 63;
    let end_mask = if end_off == 0 {
        u64::MAX
    } else {
        (1u64 << end_off) - 1
    };
    for wi in first_wi..=last_wi {
        let mut mask = u64::MAX;
        if wi == first_wi {
            mask &= start_mask;
        }
        if wi == last_wi {
            mask &= end_mask;
        }
        a[wi] &= !mask;
    }
}

#[inline(always)]
pub(super) fn clear_bit_range_pair(a: &mut [u64], b: &mut [u64], rel_start: usize, run_len: usize) -> usize {
    if run_len == 0 {
        return 0;
    }
    let rel_end = rel_start + run_len;
    let first_wi = rel_start >> 6;
    let last_wi = (rel_end - 1) >> 6;
    let start_mask = u64::MAX << (rel_start & 63);
    let end_off = rel_end & 63;
    let end_mask = if end_off == 0 {
        u64::MAX
    } else {
        (1u64 << end_off) - 1
    };
    let mut cleared = 0usize;
    for wi in first_wi..=last_wi {
        let mut mask = u64::MAX;
        if wi == first_wi {
            mask &= start_mask;
        }
        if wi == last_wi {
            mask &= end_mask;
        }
        let aw = a[wi] & mask;
        if aw != 0 {
            cleared += aw.count_ones() as usize;
            a[wi] &= !mask;
        }
        b[wi] &= !mask;
    }
    cleared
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
    if run_len == 0 {
        return;
    }
    let rel_end = rel_start + run_len;
    let first_wi = rel_start >> 6;
    let last_wi = (rel_end - 1) >> 6;
    let start_mask = u64::MAX << (rel_start & 63);
    let end_off = rel_end & 63;
    let end_mask = if end_off == 0 {
        u64::MAX
    } else {
        (1u64 << end_off) - 1
    };

    let mut had_any = false;
    if has_occ {
        for wi in first_wi..=last_wi {
            let mut mask = u64::MAX;
            if wi == first_wi {
                mask &= start_mask;
            }
            if wi == last_wi {
                mask &= end_mask;
            }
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
        }
    }
    if has_kf {
        for wi in first_wi..=last_wi {
            let mut mask = u64::MAX;
            if wi == first_wi {
                mask &= start_mask;
            }
            if wi == last_wi {
                mask &= end_mask;
            }
            let kf_w = kf[wi] & mask;
            if kf_w != 0 {
                had_any = true;
                *kf_dec += kf_w.count_ones() as usize;
                kf[wi] &= !mask;
                sat[wi] &= !mask;
            }
        }
    }
    // Invariant: log_odds[p] != 0 implies occupied_bits[p] || known_free_bits[p]
    // (or a deferred 1-hit cell when min_hits >= 2).
    if had_any || clear_deferred_lo {
        lo[rel_start..rel_end].fill(0);
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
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
        lo_slice,
        occ_slice,
        kf_slice,
        sat_slice,
        rel_start,
        run_len,
        z_base,
        has_occ,
        has_kf,
        clear_deferred_lo,
        occ_dec,
        kf_dec,
        |p| evicted_shards[hit_bounds_shard(p)].push(p),
    );
}
