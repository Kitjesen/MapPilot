//! 64x64x64 bit-packed voxel blocks, pool reuse, and bitwise 3x3x3 erosion.

use lingtu_map_io::common::{fast_map_with_capacity, FastHashMap};

use super::types::BLOCK_WORDS;

// ============================================================================
// Sparse 64^3 Bit-Grid & 3D Bitwise Erosion
// ============================================================================

#[inline(always)]
pub(super) fn pack_block_key(bx: u32, by: u32, bz: u32) -> u64 {
    ((bz as u64) << 42) | ((by as u64) << 21) | (bx as u64)
}

#[inline(always)]
pub(super) fn unpack_block_key(key: u64) -> (u32, u32, u32) {
    const MASK: u64 = (1u64 << 21) - 1;
    (
        (key & MASK) as u32,
        ((key >> 21) & MASK) as u32,
        ((key >> 42) & MASK) as u32,
    )
}

#[inline(always)]
pub(super) fn pack_voxel_key(kx: u32, ky: u32, kz: u32) -> u64 {
    ((kz as u64) << 42) | ((ky as u64) << 21) | (kx as u64)
}

#[inline(always)]
pub(super) fn unpack_voxel_key(code: u64) -> (u32, u32, u32) {
    const MASK: u64 = (1u64 << 21) - 1;
    (
        (code & MASK) as u32,
        ((code >> 21) & MASK) as u32,
        ((code >> 42) & MASK) as u32,
    )
}

/// 64x64x64 voxel bitset organized as 16x16x16 words of 4x4x4 linear bits:
/// `word_idx = (sz << 8) | (sy << 4) | sx`, `bit = (lz << 4) | (ly << 2) | lx`.
#[derive(Clone)]
pub(super) struct BitBlock {
    pub(super) words: Box<[u64; BLOCK_WORDS]>,
}

impl BitBlock {
    pub(super) fn new_zeroed() -> Self {
        Self {
            words: vec![0u64; BLOCK_WORDS].into_boxed_slice().try_into().unwrap(),
        }
    }

    #[inline(always)]
    pub(super) fn clear(&mut self) {
        self.words.fill(0);
    }

    #[inline(always)]
    pub(super) fn word_and_bit(kx: u32, ky: u32, kz: u32) -> (usize, u32) {
        let lx = kx & 63;
        let ly = ky & 63;
        let lz = kz & 63;
        let word = (((lz >> 2) << 8) | ((ly >> 2) << 4) | (lx >> 2)) as usize;
        let bit = ((lz & 3) << 4) | ((ly & 3) << 2) | (lx & 3);
        (word, bit)
    }

    #[inline(always)]
    pub(super) fn set(&mut self, kx: u32, ky: u32, kz: u32) {
        let (w, b) = Self::word_and_bit(kx, ky, kz);
        self.words[w] |= 1u64 << b;
    }

    #[inline(always)]
    pub(super) fn test(&self, kx: u32, ky: u32, kz: u32) -> bool {
        let (w, b) = Self::word_and_bit(kx, ky, kz);
        (self.words[w] & (1u64 << b)) != 0
    }

    pub(super) fn or_from(&mut self, other: &BitBlock) {
        for (dst, &src) in self.words.iter_mut().zip(other.words.iter()) {
            *dst |= src;
        }
    }
}

pub(super) struct BlockPool {
    free_list: Vec<BitBlock>,
}

impl BlockPool {
    pub(super) fn new() -> Self {
        Self {
            free_list: Vec::new(),
        }
    }

    pub(super) fn acquire(&mut self) -> BitBlock {
        if let Some(mut blk) = self.free_list.pop() {
            blk.clear();
            blk
        } else {
            BitBlock::new_zeroed()
        }
    }

    pub(super) fn recycle_map(&mut self, map: &mut FastHashMap<u64, BitBlock>) {
        for (_, blk) in map.drain() {
            if self.free_list.len() < 1024 {
                self.free_list.push(blk);
            }
        }
    }
}

/// Bitwise 1D erosion on a 4x4x4 linear bitboard along X, Y, and Z.
#[inline(always)]
fn erode_x(xm: u64, c: u64, xp: u64) -> u64 {
    const X_MIN: u64 = 0x1111_1111_1111_1111;
    const X_MAX: u64 = 0x8888_8888_8888_8888;
    let neg = ((c & !X_MAX) << 1) | ((xm & X_MAX) >> 3);
    let pos = ((c & !X_MIN) >> 1) | ((xp & X_MIN) << 3);
    c & neg & pos
}

#[inline(always)]
fn erode_y(ym: u64, c: u64, yp: u64) -> u64 {
    const Y_MIN: u64 = 0x000F_000F_000F_000F;
    const Y_MAX: u64 = 0xF000_F000_F000_F000;
    let neg = ((c & !Y_MAX) << 4) | ((ym & Y_MAX) >> 12);
    let pos = ((c & !Y_MIN) >> 4) | ((yp & Y_MIN) << 12);
    c & neg & pos
}

#[inline(always)]
fn erode_z(zm: u64, c: u64, zp: u64) -> u64 {
    let neg = (c << 16) | (zm >> 48);
    let pos = (c >> 16) | (zp << 48);
    c & neg & pos
}

#[cfg(test)]
#[inline(always)]
pub(super) fn erode_3x3x3_word(g: &[u64; 27]) -> u64 {
    // g is indexed by (dz+1)*9 + (dy+1)*3 + (dx+1)
    let mut ey = [0u64; 3];
    for dz in 0..3 {
        let base = dz * 9;
        let ex0 = erode_x(g[base], g[base + 1], g[base + 2]);
        let ex1 = erode_x(g[base + 3], g[base + 4], g[base + 5]);
        let ex2 = erode_x(g[base + 6], g[base + 7], g[base + 8]);
        ey[dz] = erode_y(ex0, ex1, ex2);
    }
    erode_z(ey[0], ey[1], ey[2])
}

/// Computes the separable X-then-Y eroded 16x16 word slice at `z_idx in -1..=16`.
fn erode_xy_slice(nb_blocks: &[Option<&BitBlock>; 27], z_idx: i32, out_ey: &mut [u64; 256]) {
    let (bz_off, lz) = if z_idx < 0 {
        (0usize, 15usize)
    } else if z_idx >= 16 {
        (2usize, 0usize)
    } else {
        (1usize, z_idx as usize)
    };
    let mut ex = [0u64; 18 * 16];
    let z_shift = lz << 8;
    for ey_idx in 0usize..18 {
        let (by_off, ly) = if ey_idx == 0 {
            (0usize, 15usize)
        } else if ey_idx == 17 {
            (2usize, 0usize)
        } else {
            (1usize, ey_idx - 1)
        };
        let nb_base = bz_off * 9 + by_off * 3;
        let Some(mid) = nb_blocks[nb_base + 1] else {
            continue;
        };
        let row_base = z_shift | (ly << 4);
        let mw = &mid.words[row_base..row_base + 16];
        let dst = &mut ex[ey_idx * 16..ey_idx * 16 + 16];
        let xm0 = nb_blocks[nb_base].map_or(0, |b| b.words[row_base | 15]);
        let xp15 = nb_blocks[nb_base + 2].map_or(0, |b| b.words[row_base]);
        dst[0] = erode_x(xm0, mw[0], mw[1]);
        for sx in 1..15 {
            dst[sx] = erode_x(mw[sx - 1], mw[sx], mw[sx + 1]);
        }
        dst[15] = erode_x(mw[14], mw[15], xp15);
    }
    for sy in 0usize..16 {
        let r0 = &ex[sy * 16..sy * 16 + 16];
        let r1 = &ex[(sy + 1) * 16..(sy + 1) * 16 + 16];
        let r2 = &ex[(sy + 2) * 16..(sy + 2) * 16 + 16];
        let out_row = &mut out_ey[sy * 16..sy * 16 + 16];
        for sx in 0..16 {
            out_row[sx] = erode_y(r0[sx], r1[sx], r2[sx]);
        }
    }
}

/// Erodes a single pass of `free_grids` by radius 1 into `out_grids`,
/// optionally masking out `hit_grids` (`apply_hits`).
/// Uses separable X -> Y -> Z 1D erosion over an L1-resident rolling 3-slice window.
pub(super) fn erode_pass_radius1(
    free_grids: &FastHashMap<u64, BitBlock>,
    hit_grids: Option<&FastHashMap<u64, BitBlock>>,
    out_grids: &mut FastHashMap<u64, BitBlock>,
    mut pool: Option<&mut BlockPool>,
) {
    for (&bkey, free_blk) in free_grids.iter() {
        let fw = &*free_blk.words;
        let mut z_mask = 0u16;
        for sz in 0usize..16 {
            let z_base = sz << 8;
            if fw[z_base..z_base + 256].iter().any(|&w| w != 0) {
                z_mask |= 1u16 << sz;
            }
        }
        if z_mask == 0 {
            continue;
        }

        let hit_blk = hit_grids.and_then(|h| h.get(&bkey));
        let (bx, by, bz) = unpack_block_key(bkey);

        // Pre-fetch the 27 neighbor BitBlocks once per 64^3 block.
        let mut nb_blocks: [Option<&BitBlock>; 27] = [None; 27];
        for dz in -1i32..=1 {
            let nbz = bz.wrapping_add(dz as u32);
            for dy in -1i32..=1 {
                let nby = by.wrapping_add(dy as u32);
                for dx in -1i32..=1 {
                    let idx = ((dz + 1) * 9 + (dy + 1) * 3 + (dx + 1)) as usize;
                    if dx == 0 && dy == 0 && dz == 0 {
                        nb_blocks[idx] = Some(free_blk);
                    } else {
                        let nbx = bx.wrapping_add(dx as u32);
                        nb_blocks[idx] = free_grids.get(&pack_block_key(nbx, nby, nbz));
                    }
                }
            }
        }

        let mut out_blk: Option<&mut BitBlock> = out_grids.get_mut(&bkey);
        let mut ey_ring = [[0u64; 256]; 3];
        let mut ey_z = [i32::MIN; 3];

        for sz in 0usize..16 {
            if (z_mask & (1u16 << sz)) == 0 {
                continue;
            }
            let sz_i = sz as i32;
            for zi in (sz_i - 1)..=(sz_i + 1) {
                let slot = (zi + 1) as usize % 3;
                if ey_z[slot] != zi {
                    erode_xy_slice(&nb_blocks, zi, &mut ey_ring[slot]);
                    ey_z[slot] = zi;
                }
            }
            let prev = &ey_ring[sz % 3];
            let cur = &ey_ring[(sz + 1) % 3];
            let next = &ey_ring[(sz + 2) % 3];
            let z_base = sz << 8;

            if let Some(hb) = hit_blk {
                let hw = &hb.words[z_base..z_base + 256];
                for i in 0..256 {
                    let c = cur[i];
                    if c == 0 {
                        continue;
                    }
                    let eroded = erode_z(prev[i], c, next[i]) & !hw[i];
                    if eroded != 0 {
                        if out_blk.is_none() {
                            let new_blk = match pool.as_deref_mut() {
                                Some(p) => p.acquire(),
                                None => BitBlock::new_zeroed(),
                            };
                            out_grids.insert(bkey, new_blk);
                            out_blk = out_grids.get_mut(&bkey);
                        }
                        if let Some(ref mut dst) = out_blk {
                            dst.words[z_base | i] |= eroded;
                        }
                    }
                }
            } else {
                for i in 0..256 {
                    let c = cur[i];
                    if c == 0 {
                        continue;
                    }
                    let eroded = erode_z(prev[i], c, next[i]);
                    if eroded != 0 {
                        if out_blk.is_none() {
                            let new_blk = match pool.as_deref_mut() {
                                Some(p) => p.acquire(),
                                None => BitBlock::new_zeroed(),
                            };
                            out_grids.insert(bkey, new_blk);
                            out_blk = out_grids.get_mut(&bkey);
                        }
                        if let Some(ref mut dst) = out_blk {
                            dst.words[z_base | i] |= eroded;
                        }
                    }
                }
            }
        }
    }
}

pub(super) fn accumulate_eroded_misses(
    inflate_unknown: u32,
    free_grids: &FastHashMap<u64, BitBlock>,
    hit_grids: &FastHashMap<u64, BitBlock>,
    seen_free: &mut FastHashMap<u64, BitBlock>,
    pool: &mut BlockPool,
) {
    match inflate_unknown {
        0 => {
            for (&bkey, free_blk) in free_grids.iter() {
                let hit_blk = hit_grids.get(&bkey);
                let mut out_blk = seen_free.get_mut(&bkey);
                for w in 0..BLOCK_WORDS {
                    let m = free_blk.words[w];
                    if m == 0 {
                        continue;
                    }
                    let res = match hit_blk {
                        Some(hb) => m & !hb.words[w],
                        None => m,
                    };
                    if res != 0 {
                        if out_blk.is_none() {
                            seen_free.insert(bkey, BitBlock::new_zeroed());
                            out_blk = seen_free.get_mut(&bkey);
                        }
                        if let Some(ref mut dst) = out_blk {
                            dst.words[w] |= res;
                        }
                    }
                }
            }
        }
        1 => {
            erode_pass_radius1(free_grids, Some(hit_grids), seen_free, None);
        }
        r => {
            // Iterating radius-1 box erosion `r` times equals Chebyshev radius-r erosion.
            let mut cur = fast_map_with_capacity::<u64, BitBlock>(free_grids.len());
            erode_pass_radius1(free_grids, None, &mut cur, Some(pool));
            for step in 1..r {
                if step + 1 == r {
                    erode_pass_radius1(&cur, Some(hit_grids), seen_free, None);
                } else {
                    let mut next = fast_map_with_capacity::<u64, BitBlock>(cur.len());
                    erode_pass_radius1(&cur, None, &mut next, Some(pool));
                    pool.recycle_map(&mut cur);
                    cur = next;
                }
            }
            pool.recycle_map(&mut cur);
        }
    }
}

pub(super) fn merge_block_maps(dst: &mut FastHashMap<u64, BitBlock>, src: FastHashMap<u64, BitBlock>) {
    for (bkey, blk) in src {
        if let Some(existing) = dst.get_mut(&bkey) {
            existing.or_from(&blk);
        } else {
            dst.insert(bkey, blk);
        }
    }
}
