//! Packed flat hash voxel sets, dense bit-grid pyramid levels, and symmetric 3x3x3 dilation.

use std::collections::HashSet;

use super::types::{MAX_DENSE_AXIS, MAX_DENSE_WORDS, PACK_BIAS, PACK_LIMIT, PACK_MASK21};

// ============================================================================
// Flat Open-Addressed Packed Voxel Set (Load Factor <= 0.5)
// ============================================================================

#[inline]
pub(super) fn pack_voxel_key(ix: i64, iy: i64, iz: i64) -> Option<u64> {
    let bx = ix.wrapping_add(PACK_BIAS);
    let by = iy.wrapping_add(PACK_BIAS);
    let bz = iz.wrapping_add(PACK_BIAS);
    if (bx | by | bz) >= 0 && bx < PACK_LIMIT && by < PACK_LIMIT && bz < PACK_LIMIT {
        Some((1u64 << 63) | ((bx as u64) << 42) | ((by as u64) << 21) | (bz as u64))
    } else {
        None
    }
}

#[inline]
pub(super) fn unpack_voxel_key(key: u64) -> [i64; 3] {
    let bx = ((key >> 42) & PACK_MASK21) as i64;
    let by = ((key >> 21) & PACK_MASK21) as i64;
    let bz = (key & PACK_MASK21) as i64;
    [bx - PACK_BIAS, by - PACK_BIAS, bz - PACK_BIAS]
}

#[inline]
pub(super) fn hash_packed(k: u64) -> usize {
    let mut h = k.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    h ^= h >> 30;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    (h ^ (h >> 31)) as usize
}

/// Cache-friendly open-addressed 3D integer voxel set using non-zero packed `u64` keys
/// (21 signed bits per axis) with a `HashSet` overflow fallback for extreme extents.
#[derive(Clone, Debug)]
pub(super) struct FlatVoxelSet {
    slots: Vec<u64>,
    mask: usize,
    len: usize,
    overflow: HashSet<[i64; 3]>,
}

impl FlatVoxelSet {
    pub(super) fn with_capacity(expected_items: usize) -> Self {
        let cap = expected_items
            .saturating_mul(2)
            .max(64)
            .next_power_of_two();
        Self {
            slots: vec![0u64; cap],
            mask: cap - 1,
            len: 0,
            overflow: HashSet::new(),
        }
    }

    #[inline]
    pub(super) fn len(&self) -> usize {
        self.len + self.overflow.len()
    }

    pub(super) fn grow(&mut self) {
        let new_cap = (self.slots.len() * 2).max(64);
        let new_mask = new_cap - 1;
        let mut new_slots = vec![0u64; new_cap];
        for &key in &self.slots {
            if key == 0 {
                continue;
            }
            let mut idx = hash_packed(key) & new_mask;
            while new_slots[idx] != 0 {
                idx = (idx + 1) & new_mask;
            }
            new_slots[idx] = key;
        }
        self.slots = new_slots;
        self.mask = new_mask;
    }

    #[inline]
    pub(super) fn insert(&mut self, ix: i64, iy: i64, iz: i64) -> bool {
        if let Some(key) = pack_voxel_key(ix, iy, iz) {
            if (self.len + 1) * 2 > self.slots.len() {
                self.grow();
            }
            let mut idx = hash_packed(key) & self.mask;
            loop {
                let cur = self.slots[idx];
                if cur == key {
                    return false;
                }
                if cur == 0 {
                    self.slots[idx] = key;
                    self.len += 1;
                    return true;
                }
                idx = (idx + 1) & self.mask;
            }
        } else {
            self.overflow.insert([ix, iy, iz])
        }
    }

    #[inline]
    pub(super) fn contains(&self, ix: i64, iy: i64, iz: i64) -> bool {
        if let Some(key) = pack_voxel_key(ix, iy, iz) {
            let mut idx = hash_packed(key) & self.mask;
            loop {
                let cur = self.slots[idx];
                if cur == key {
                    return true;
                }
                if cur == 0 {
                    return false;
                }
                idx = (idx + 1) & self.mask;
            }
        } else {
            !self.overflow.is_empty() && self.overflow.contains(&[ix, iy, iz])
        }
    }

    pub(super) fn for_each_coord<F: FnMut([i64; 3])>(&self, mut f: F) {
        for &key in &self.slots {
            if key != 0 {
                f(unpack_voxel_key(key));
            }
        }
        for &coord in &self.overflow {
            f(coord);
        }
    }
}

/// Word-aligned dense 3D bitset for fast L1/L2-resident occupancy checks and
/// separable bit-parallel `3x3x3` dilation.
#[derive(Clone, Debug)]
pub(super) struct DenseBitGrid {
    pub(super) min_x: i64,
    pub(super) min_y: i64,
    pub(super) min_z: i64,
    pub(super) sx: u64,
    pub(super) sy: u64,
    pub(super) sz: u64,
    pub(super) words_per_z: usize,
    pub(super) bits: Vec<u64>,
}

impl DenseBitGrid {
    pub(super) fn try_new(
        min_x: i64,
        max_x: i64,
        min_y: i64,
        max_y: i64,
        min_z: i64,
        max_z: i64,
    ) -> Option<Self> {
        if min_x > max_x || min_y > max_y || min_z > max_z {
            return None;
        }
        let sx = max_x.checked_sub(min_x)?.checked_add(1)?;
        let sy = max_y.checked_sub(min_y)?.checked_add(1)?;
        let sz = max_z.checked_sub(min_z)?.checked_add(1)?;
        if sx > MAX_DENSE_AXIS || sy > MAX_DENSE_AXIS || sz > MAX_DENSE_AXIS {
            return None;
        }
        let words_per_z = (sz as usize).div_ceil(64);
        let total_words = (sx as usize)
            .checked_mul(sy as usize)?
            .checked_mul(words_per_z)?;
        if total_words > MAX_DENSE_WORDS {
            return None;
        }
        Some(Self {
            min_x,
            min_y,
            min_z,
            sx: sx as u64,
            sy: sy as u64,
            sz: sz as u64,
            words_per_z,
            bits: vec![0u64; total_words],
        })
    }

    #[inline(always)]
    pub(super) fn insert(&mut self, ix: i64, iy: i64, iz: i64) {
        let rx = (ix - self.min_x) as u64;
        let ry = (iy - self.min_y) as u64;
        let rz = (iz - self.min_z) as u64;
        if rx < self.sx && ry < self.sy && rz < self.sz {
            let col = (rx * self.sy + ry) as usize;
            self.bits[col * self.words_per_z + (rz as usize >> 6)] |= 1u64 << (rz & 63);
        }
    }

    #[inline(always)]
    pub(super) fn contains(&self, ix: i64, iy: i64, iz: i64) -> bool {
        let rx = (ix - self.min_x) as u64;
        let ry = (iy - self.min_y) as u64;
        let rz = (iz - self.min_z) as u64;
        if rx >= self.sx || ry >= self.sy || rz >= self.sz {
            return false;
        }
        let col = (rx * self.sy + ry) as usize;
        let word = self.bits[col * self.words_per_z + (rz as usize >> 6)];
        ((word >> (rz & 63)) & 1) != 0
    }

    /// Separable bit-parallel symmetric `{-1, 0, +1}^3` dilation (9 bitwise ops per 64 Z-cells).
    pub(super) fn dilate_3x3x3(&self) -> Option<Self> {
        let out_sx = self.sx + 2;
        let out_sy = self.sy + 2;
        let out_sz = self.sz + 2;
        let out_wpz = (out_sz as usize).div_ceil(64);
        let total = (out_sx as usize)
            .checked_mul(out_sy as usize)?
            .checked_mul(out_wpz)?;
        if total > MAX_DENSE_WORDS {
            return None;
        }

        let in_sx = self.sx as usize;
        let in_sy = self.sy as usize;
        let in_wpz = self.words_per_z;
        let o_sy = out_sy as usize;
        let o_sx = out_sx as usize;

        // Pass 1 (Z): shift raw bit `rz` into `rz_out = rz + 1` and spread to `{rz, rz+1, rz+2}`.
        let mut z_dil = vec![0u64; in_sx * in_sy * out_wpz];
        for col in 0..(in_sx * in_sy) {
            let src_base = col * in_wpz;
            let dst_base = col * out_wpz;
            for wi in 0..in_wpz {
                let w = self.bits[src_base + wi];
                if w == 0 {
                    continue;
                }
                z_dil[dst_base + wi] |= w | (w << 1) | (w << 2);
                let carry = (w >> 63) | (w >> 62);
                if carry != 0 {
                    z_dil[dst_base + wi + 1] |= carry;
                }
            }
        }

        // Pass 2 (Y): spread each input `(x, y)` into `(x, y..=y+2)` in `zy_dil`.
        let mut zy_dil = vec![0u64; in_sx * o_sy * out_wpz];
        for x in 0..in_sx {
            let src_row = x * in_sy * out_wpz;
            let dst_row = x * o_sy * out_wpz;
            for y in 0..in_sy {
                let sb = src_row + y * out_wpz;
                for dy in 0..3 {
                    let db = dst_row + (y + dy) * out_wpz;
                    for wi in 0..out_wpz {
                        zy_dil[db + wi] |= z_dil[sb + wi];
                    }
                }
            }
        }

        // Pass 3 (X): spread each `zy_dil` row `x` into `out` rows `x..=x+2`.
        let mut out_bits = vec![0u64; o_sx * o_sy * out_wpz];
        let row_words = o_sy * out_wpz;
        for x in 0..in_sx {
            let sb = x * row_words;
            for dx in 0..3 {
                let db = (x + dx) * row_words;
                for k in 0..row_words {
                    out_bits[db + k] |= zy_dil[sb + k];
                }
            }
        }

        Some(Self {
            min_x: self.min_x - 1,
            min_y: self.min_y - 1,
            min_z: self.min_z - 1,
            sx: out_sx,
            sy: out_sy,
            sz: out_sz,
            words_per_z: out_wpz,
            bits: out_bits,
        })
    }

    pub(super) fn coarsen_div2(&self) -> Self {
        let next_min_x = self.min_x.div_euclid(2);
        let next_max_x = (self.min_x + self.sx as i64 - 1).div_euclid(2);
        let next_min_y = self.min_y.div_euclid(2);
        let next_max_y = (self.min_y + self.sy as i64 - 1).div_euclid(2);
        let next_min_z = self.min_z.div_euclid(2);
        let next_max_z = (self.min_z + self.sz as i64 - 1).div_euclid(2);
        let mut out = DenseBitGrid::try_new(
            next_min_x, next_max_x, next_min_y, next_max_y, next_min_z, next_max_z,
        )
        .expect("coarsened dense grid cannot exceed parent size");

        let in_sx = self.sx as usize;
        let in_sy = self.sy as usize;
        let wpz = self.words_per_z;
        for rx in 0..in_sx {
            let nx = (self.min_x + rx as i64).div_euclid(2);
            for ry in 0..in_sy {
                let ny = (self.min_y + ry as i64).div_euclid(2);
                let base = (rx * in_sy + ry) * wpz;
                for wi in 0..wpz {
                    let mut w = self.bits[base + wi];
                    if w == 0 {
                        continue;
                    }
                    let z_base = self.min_z + (wi as i64) * 64;
                    while w != 0 {
                        let bit = w.trailing_zeros() as i64;
                        w &= w - 1;
                        out.insert(nx, ny, (z_base + bit).div_euclid(2));
                    }
                }
            }
        }
        out
    }

    pub(super) fn to_sparse(&self) -> FlatVoxelSet {
        let mut set = FlatVoxelSet::with_capacity(1024);
        let in_sx = self.sx as usize;
        let in_sy = self.sy as usize;
        let wpz = self.words_per_z;
        for rx in 0..in_sx {
            let ix = self.min_x + rx as i64;
            for ry in 0..in_sy {
                let iy = self.min_y + ry as i64;
                let base = (rx * in_sy + ry) * wpz;
                for wi in 0..wpz {
                    let mut w = self.bits[base + wi];
                    let z_base = self.min_z + (wi as i64) * 64;
                    while w != 0 {
                        let bit = w.trailing_zeros() as i64;
                        w &= w - 1;
                        set.insert(ix, iy, z_base + bit);
                    }
                }
            }
        }
        set
    }
}

#[derive(Clone, Debug)]
pub(super) enum VoxelGrid {
    Dense(DenseBitGrid),
    Sparse(FlatVoxelSet),
}

impl VoxelGrid {
    #[inline(always)]
    pub(super) fn contains(&self, ix: i64, iy: i64, iz: i64) -> bool {
        match self {
            Self::Dense(d) => d.contains(ix, iy, iz),
            Self::Sparse(s) => s.contains(ix, iy, iz),
        }
    }

    pub(super) fn dilate_3x3x3(&self) -> Self {
        match self {
            Self::Dense(d) => match d.dilate_3x3x3() {
                Some(dil) => Self::Dense(dil),
                None => Self::Sparse(dilate_symmetric_3x3x3(&d.to_sparse())),
            },
            Self::Sparse(s) => Self::Sparse(dilate_symmetric_3x3x3(s)),
        }
    }

    pub(super) fn coarsen_div2(&self) -> Self {
        match self {
            Self::Dense(d) => Self::Dense(d.coarsen_div2()),
            Self::Sparse(s) => {
                let mut raw_next = FlatVoxelSet::with_capacity((s.len() / 2).max(64));
                s.for_each_coord(|[ix, iy, iz]| {
                    raw_next.insert(ix.div_euclid(2), iy.div_euclid(2), iz.div_euclid(2));
                });
                Self::Sparse(raw_next)
            }
        }
    }
}

/// Symmetric 1-cell (`{-1, 0, +1}^3`) dilation providing strict upper-bound admissibility
/// under combined cell-center translation and midpoint rotation discretization.
pub(super) fn dilate_symmetric_3x3x3(raw: &FlatVoxelSet) -> FlatVoxelSet {
    let mut out = FlatVoxelSet::with_capacity(raw.len().saturating_mul(4));
    raw.for_each_coord(|[x, y, z]| {
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    out.insert(x + dx, y + dy, z + dz);
                }
            }
        }
    });
    out
}
