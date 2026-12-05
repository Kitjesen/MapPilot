//! Fast zero-dependency integer hashing and flat 2D column grids for `mls_core`.

use std::collections::{HashMap, HashSet};
use std::hash::{BuildHasherDefault, Hasher};

use crate::SurfaceCell;

/// Non-cryptographic multiplicative hasher (FxHash) for internal integer keys.
#[derive(Default)]
pub(crate) struct FxHasher {
    hash: u64,
}

impl FxHasher {
    const K: u64 = 0x517cc1b727220a95;

    #[inline]
    fn add_word(&mut self, word: u64) {
        self.hash = (self.hash.rotate_left(5) ^ word).wrapping_mul(Self::K);
    }
}

impl Hasher for FxHasher {
    #[inline]
    fn write(&mut self, mut bytes: &[u8]) {
        while bytes.len() >= 8 {
            let word = u64::from_ne_bytes(bytes[..8].try_into().unwrap());
            self.add_word(word);
            bytes = &bytes[8..];
        }
        if bytes.len() >= 4 {
            let word = u32::from_ne_bytes(bytes[..4].try_into().unwrap());
            self.add_word(u64::from(word));
            bytes = &bytes[4..];
        }
        for &b in bytes {
            self.add_word(u64::from(b));
        }
    }

    #[inline]
    fn write_u32(&mut self, i: u32) {
        self.add_word(u64::from(i));
    }

    #[inline]
    fn write_i32(&mut self, i: i32) {
        self.add_word(i as u32 as u64);
    }

    #[inline]
    fn write_u64(&mut self, i: u64) {
        self.add_word(i);
    }

    #[inline]
    fn write_usize(&mut self, i: usize) {
        self.add_word(i as u64);
    }

    #[inline]
    fn finish(&self) -> u64 {
        // Avalanche high bits into low bucket-index bits so single-word packed
        // keys (e.g. `(ux << 42) | (uy << 21) | uz` on flat z-layers) do not
        // collide into a single hash bucket.
        let h = self.hash ^ (self.hash >> 27);
        h.wrapping_mul(0x94d049bb133111eb) ^ (h >> 31)
    }
}

pub(crate) type FxBuildHasher = BuildHasherDefault<FxHasher>;
pub(crate) type FastHashMap<K, V> = HashMap<K, V, FxBuildHasher>;
pub(crate) type FastHashSet<K> = HashSet<K, FxBuildHasher>;

#[inline]
pub(crate) fn fast_map_with_capacity<K, V>(cap: usize) -> FastHashMap<K, V> {
    HashMap::with_capacity_and_hasher(cap, FxBuildHasher::default())
}

#[inline]
pub(crate) fn fast_set_with_capacity<K>(cap: usize) -> FastHashSet<K> {
    HashSet::with_capacity_and_hasher(cap, FxBuildHasher::default())
}

const MAX_DENSE_GRID_AREA: i64 = 4_000_000;

/// Compact 2D `(x, y) -> &[T]` column index backed by a flat CSR array when
/// the map bounding box is bounded, with automatic `FastHashMap` fallback for
/// sparse/unbounded coordinate spans.
#[derive(Clone, Debug)]
pub(crate) enum ColumnGrid<T> {
    Empty,
    Dense {
        min_x: i32,
        min_y: i32,
        width: usize,
        height: usize,
        /// Start offset into `values` for each `(x, y)` cell (`u32::MAX` = empty).
        starts: Vec<u32>,
        /// Length of the column slice for each `(x, y)` cell.
        lens: Vec<u16>,
        values: Vec<T>,
    },
    Sparse(FastHashMap<(i32, i32), Vec<T>>),
}

impl<T: Copy> ColumnGrid<T> {
    /// Build from a slice of cells already sorted and deduplicated in `(x, y, z)` order.
    pub(crate) fn from_sorted_cells_mapped<F>(cells: &[SurfaceCell], mut map: F) -> Self
    where
        F: FnMut(usize, SurfaceCell) -> T,
    {
        if cells.is_empty() {
            return Self::Empty;
        }
        let mut min_x = i32::MAX;
        let mut max_x = i32::MIN;
        let mut min_y = i32::MAX;
        let mut max_y = i32::MIN;
        for c in cells {
            min_x = min_x.min(c.x);
            max_x = max_x.max(c.x);
            min_y = min_y.min(c.y);
            max_y = max_y.max(c.y);
        }
        let span_x = i64::from(max_x) - i64::from(min_x) + 1;
        let span_y = i64::from(max_y) - i64::from(min_y) + 1;
        let area = span_x.saturating_mul(span_y);
        if area > 0 && area <= MAX_DENSE_GRID_AREA && cells.len() < u32::MAX as usize {
            let width = span_x as usize;
            let height = span_y as usize;
            let grid_len = width * height;
            let mut starts = vec![u32::MAX; grid_len];
            let mut lens = vec![0u16; grid_len];
            let mut values = Vec::with_capacity(cells.len());
            let mut i = 0usize;
            while i < cells.len() {
                let cx = cells[i].x;
                let cy = cells[i].y;
                let start = values.len();
                let mut j = i;
                while j < cells.len() && cells[j].x == cx && cells[j].y == cy {
                    values.push(map(j, cells[j]));
                    j += 1;
                }
                let count = j - i;
                if count <= u16::MAX as usize {
                    let slot = (cy - min_y) as usize * width + (cx - min_x) as usize;
                    starts[slot] = start as u32;
                    lens[slot] = count as u16;
                    i = j;
                } else {
                    return Self::build_sparse_sorted(cells, map);
                }
            }
            return Self::Dense {
                min_x,
                min_y,
                width,
                height,
                starts,
                lens,
                values,
            };
        }
        Self::build_sparse_sorted(cells, map)
    }

    fn build_sparse_sorted<F>(cells: &[SurfaceCell], mut map: F) -> Self
    where
        F: FnMut(usize, SurfaceCell) -> T,
    {
        let mut columns = fast_map_with_capacity::<(i32, i32), Vec<T>>(cells.len() / 2 + 1);
        let mut i = 0usize;
        while i < cells.len() {
            let cx = cells[i].x;
            let cy = cells[i].y;
            let mut j = i;
            let mut col = Vec::new();
            while j < cells.len() && cells[j].x == cx && cells[j].y == cy {
                col.push(map(j, cells[j]));
                j += 1;
            }
            columns.insert((cx, cy), col);
            i = j;
        }
        Self::Sparse(columns)
    }

    #[inline]
    pub(crate) fn dense_bounds(&self) -> Option<(i32, i32, i32, i32)> {
        match self {
            Self::Empty => Some((0, -1, 0, -1)),
            Self::Dense {
                min_x,
                min_y,
                width,
                height,
                ..
            } => Some((
                *min_x,
                *min_x + *width as i32 - 1,
                *min_y,
                *min_y + *height as i32 - 1,
            )),
            Self::Sparse(_) => None,
        }
    }

    #[inline]
    pub(crate) fn get(&self, x: i32, y: i32) -> Option<&[T]> {
        match self {
            Self::Empty => None,
            Self::Dense {
                min_x,
                min_y,
                width,
                height,
                starts,
                lens,
                values,
            } => {
                let dx = x.wrapping_sub(*min_x) as u32 as usize;
                let dy = y.wrapping_sub(*min_y) as u32 as usize;
                if dx >= *width || dy >= *height {
                    return None;
                }
                let slot = dy * *width + dx;
                let len = lens[slot] as usize;
                if len == 0 {
                    return None;
                }
                let start = starts[slot] as usize;
                Some(&values[start..start + len])
            }
            Self::Sparse(map) => map.get(&(x, y)).map(Vec::as_slice),
        }
    }

    /// Replace a single `(x, y)` column inside a `Dense` or `Sparse` grid in-place.
    /// For `Dense` grids, appends to `values` only if the new slice is longer than the
    /// previous slot, returning `false` if `(x, y)` lies outside dense bounds.
    /// For `Sparse` grids (large maps exceeding `MAX_DENSE_GRID_AREA`), updates or
    /// removes the `(x, y)` entry directly in O(1).
    pub(crate) fn patch_column(&mut self, x: i32, y: i32, new_col: &[T]) -> bool {
        match self {
            Self::Empty => new_col.is_empty(),
            Self::Sparse(map) => {
                if new_col.is_empty() {
                    map.remove(&(x, y));
                } else {
                    map.insert((x, y), new_col.to_vec());
                }
                true
            }
            Self::Dense {
                min_x,
                min_y,
                width,
                height,
                starts,
                lens,
                values,
            } => {
                let dx = x.wrapping_sub(*min_x) as u32 as usize;
                let dy = y.wrapping_sub(*min_y) as u32 as usize;
                if dx >= *width || dy >= *height || new_col.len() > u16::MAX as usize {
                    return false;
                }
                let slot = dy * *width + dx;
                if new_col.is_empty() {
                    starts[slot] = u32::MAX;
                    lens[slot] = 0;
                    return true;
                }
                let old_len = lens[slot] as usize;
                if new_col.len() <= old_len && starts[slot] != u32::MAX {
                    let start = starts[slot] as usize;
                    values[start..start + new_col.len()].copy_from_slice(new_col);
                    lens[slot] = new_col.len() as u16;
                    return true;
                }
                if values.len().saturating_add(new_col.len()) >= u32::MAX as usize {
                    return false;
                }
                let new_start = values.len() as u32;
                values.extend_from_slice(new_col);
                starts[slot] = new_start;
                lens[slot] = new_col.len() as u16;
                true
            }
        }
    }

    #[inline]
    pub(crate) fn can_patch_xy_range(
        &self,
        min_x: i32,
        max_x: i32,
        min_y: i32,
        max_y: i32,
    ) -> bool {
        match self {
            Self::Empty => false,
            Self::Sparse(_) => true,
            Self::Dense {
                min_x: gx0,
                min_y: gy0,
                width,
                height,
                ..
            } => {
                let gx1 = *gx0 + *width as i32 - 1;
                let gy1 = *gy0 + *height as i32 - 1;
                min_x >= *gx0 && max_x <= gx1 && min_y >= *gy0 && max_y <= gy1
            }
        }
    }

    /// Compact dead slices in a `Dense` grid's `values` buffer when overhead
    /// exceeds 2x `expected_live` + 64K entries.
    pub(crate) fn maybe_compact_dense(&mut self, expected_live: usize) {
        let Self::Dense {
            starts,
            lens,
            values,
            ..
        } = self
        else {
            return;
        };
        if values.len() <= expected_live.saturating_mul(2).saturating_add(65_536) {
            return;
        }
        let mut new_values = Vec::with_capacity(expected_live.saturating_add(4096));
        for (start_ref, &len_u16) in starts.iter_mut().zip(lens.iter()) {
            let len = len_u16 as usize;
            if len == 0 || *start_ref == u32::MAX {
                *start_ref = u32::MAX;
                continue;
            }
            let old_start = *start_ref as usize;
            let new_start = new_values.len() as u32;
            new_values.extend_from_slice(&values[old_start..old_start + len]);
            *start_ref = new_start;
        }
        *values = new_values;
    }
}

impl ColumnGrid<i32> {
    pub(crate) fn from_sorted_z(cells: &[SurfaceCell]) -> Self {
        Self::from_sorted_cells_mapped(cells, |_, c| c.z)
    }

    /// Patch all `(x, y)` columns inside `[min_x..=max_x] x [min_y..=max_y]` from
    /// a strictly sorted `occupied` slice in O(changed_columns) time.
    pub(crate) fn patch_xy_range_from_sorted(
        &mut self,
        sorted: &[SurfaceCell],
        min_x: i32,
        max_x: i32,
        min_y: i32,
        max_y: i32,
    ) -> bool {
        if !self.can_patch_xy_range(min_x, max_x, min_y, max_y) {
            return false;
        }
        let local = crate::state::collect_xy_range(sorted, min_x, max_x, min_y, max_y);
        let mut cursor = 0usize;
        let mut col_buf = Vec::with_capacity(32);
        for x in min_x..=max_x {
            for y in min_y..=max_y {
                while cursor < local.len() && (local[cursor].x, local[cursor].y) < (x, y) {
                    cursor += 1;
                }
                col_buf.clear();
                while cursor < local.len() && local[cursor].x == x && local[cursor].y == y {
                    col_buf.push(local[cursor].z);
                    cursor += 1;
                }
                if !self.patch_column(x, y, &col_buf) {
                    return false;
                }
            }
        }
        self.maybe_compact_dense(sorted.len());
        true
    }

    #[inline]
    pub(crate) fn as_dense_z(&self) -> Option<DenseZCols<'_>> {
        match self {
            Self::Dense {
                min_x,
                min_y,
                width,
                height,
                starts,
                lens,
                values,
            } => Some(DenseZCols {
                min_x: *min_x,
                min_y: *min_y,
                width: *width,
                height: *height,
                starts,
                lens,
                values,
            }),
            _ => None,
        }
    }

    #[inline]
    pub(crate) fn contains_z(&self, x: i32, y: i32, z: i32) -> bool {
        let Some(levels) = self.get(x, y) else {
            return false;
        };
        if levels.len() <= 8 {
            levels.contains(&z)
        } else {
            levels.binary_search(&z).is_ok()
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct DenseZCols<'a> {
    pub(crate) min_x: i32,
    pub(crate) min_y: i32,
    pub(crate) width: usize,
    pub(crate) height: usize,
    pub(crate) starts: &'a [u32],
    pub(crate) lens: &'a [u16],
    pub(crate) values: &'a [i32],
}

impl<'a> DenseZCols<'a> {
    #[inline(always)]
    pub(crate) fn has_in_band(&self, x: i32, y: i32, z_excl_lo: i32, z_incl_hi: i32) -> bool {
        let dx = x.wrapping_sub(self.min_x) as u32 as usize;
        let dy = y.wrapping_sub(self.min_y) as u32 as usize;
        if dx >= self.width || dy >= self.height {
            return false;
        }
        let slot = dy * self.width + dx;
        let len = self.lens[slot] as usize;
        if len == 0 {
            return false;
        }
        let start = self.starts[slot] as usize;
        let zs = &self.values[start..start + len];
        if len <= 8 {
            zs.iter().any(|&oz| oz > z_excl_lo && oz <= z_incl_hi)
        } else {
            let pos = zs.partition_point(|&oz| oz <= z_excl_lo);
            pos < len && zs[pos] <= z_incl_hi
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct DenseCols<'a> {
    pub(crate) min_x: i32,
    pub(crate) min_y: i32,
    pub(crate) width: usize,
    pub(crate) height: usize,
    pub(crate) starts: &'a [u32],
    pub(crate) lens: &'a [u16],
    pub(crate) values: &'a [(i32, u32)],
}

impl<'a> DenseCols<'a> {
    #[inline(always)]
    pub(crate) fn has_within(&self, x: i32, y: i32, z: i32, step_cells: i32) -> bool {
        let dx = x.wrapping_sub(self.min_x) as u32 as usize;
        let dy = y.wrapping_sub(self.min_y) as u32 as usize;
        if dx >= self.width || dy >= self.height {
            return false;
        }
        let slot = dy * self.width + dx;
        let len = self.lens[slot] as usize;
        if len == 0 {
            return false;
        }
        let start = self.starts[slot] as usize;
        if len == 1 {
            return (self.values[start].0 - z).abs() <= step_cells;
        }
        let slice = &self.values[start..start + len];
        if len <= 8 {
            slice.iter().any(|&(tz, _)| (tz - z).abs() <= step_cells)
        } else {
            let lo = z - step_cells;
            let pos = slice.partition_point(|&(tz, _)| tz < lo);
            pos < len && slice[pos].0 <= z + step_cells
        }
    }

    #[inline(always)]
    pub(crate) fn get_levels(&self, x: i32, y: i32) -> Option<&'a [(i32, u32)]> {
        let dx = x.wrapping_sub(self.min_x) as u32 as usize;
        let dy = y.wrapping_sub(self.min_y) as u32 as usize;
        if dx >= self.width || dy >= self.height {
            return None;
        }
        let slot = dy * self.width + dx;
        let len = self.lens[slot] as usize;
        if len == 0 {
            return None;
        }
        let start = self.starts[slot] as usize;
        Some(&self.values[start..start + len])
    }
    #[inline]
    pub(crate) fn find_z_slot(&self, slot: usize, z: i32) -> Option<u32> {
        let len = self.lens[slot] as usize;
        if len == 0 {
            return None;
        }
        let start = self.starts[slot] as usize;
        if len == 1 {
            let (tz, idx) = self.values[start];
            return (tz == z).then_some(idx);
        }
        let slice = &self.values[start..start + len];
        if len <= 8 {
            slice.iter().find_map(|&(tz, idx)| (tz == z).then_some(idx))
        } else {
            slice
                .binary_search_by_key(&z, |&(tz, _)| tz)
                .ok()
                .map(|p| slice[p].1)
        }
    }

    #[inline]
    pub(crate) fn find_z(&self, x: i32, y: i32, z: i32) -> Option<u32> {
        let dx = x.wrapping_sub(self.min_x) as u32 as usize;
        let dy = y.wrapping_sub(self.min_y) as u32 as usize;
        if dx >= self.width || dy >= self.height {
            return None;
        }
        self.find_z_slot(dy * self.width + dx, z)
    }
}

impl ColumnGrid<(i32, u32)> {
    #[inline]
    pub(crate) fn as_dense(&self) -> Option<DenseCols<'_>> {
        match self {
            Self::Dense {
                min_x,
                min_y,
                width,
                height,
                starts,
                lens,
                values,
            } => Some(DenseCols {
                min_x: *min_x,
                min_y: *min_y,
                width: *width,
                height: *height,
                starts,
                lens,
                values,
            }),
            _ => None,
        }
    }

    pub(crate) fn from_sorted_indexed(cells: &[SurfaceCell]) -> Self {
        debug_assert!(cells.len() <= u32::MAX as usize);
        Self::from_sorted_cells_mapped(cells, |idx, c| (c.z, idx as u32))
    }

    #[inline]
    pub(crate) fn find_index(&self, cell: SurfaceCell) -> Option<usize> {
        let levels = self.get(cell.x, cell.y)?;
        if levels.len() <= 8 {
            levels
                .iter()
                .find_map(|&(z, idx)| (z == cell.z).then_some(idx as usize))
        } else {
            levels
                .binary_search_by_key(&cell.z, |&(z, _)| z)
                .ok()
                .map(|pos| levels[pos].1 as usize)
        }
    }
}
