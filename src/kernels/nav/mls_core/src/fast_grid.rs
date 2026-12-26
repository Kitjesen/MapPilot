//! Fast zero-dependency integer hashing and flat 2D column grids for `mls_core`.

use std::collections::{HashMap, HashSet};
use std::hash::{BuildHasherDefault, Hasher};

use crate::SurfaceCell;

/// Total-ordered `f32` wrapper for `std::collections::BinaryHeap` priority queues.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct OrderedF32(pub(crate) f32);

impl Eq for OrderedF32 {}

impl Ord for OrderedF32 {
    #[inline]
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

impl PartialOrd for OrderedF32 {
    #[inline]
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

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

const MAX_DENSE_GRID_AREA: i64 = 16_000_000;
const DENSE_ALWAYS_AREA: i64 = 262_144;

#[inline(always)]
fn pack_xy(x: i32, y: i32) -> u64 {
    ((x as u32 as u64) << 32) | (y as u32 as u64)
}

/// Compact 2D `(x, y) -> &[T]` column index backed by a flat CSR array when
/// the map bounding box is dense, with a flat CSR-backed `FastHashMap`
/// fallback for sparse/outlier coordinate spans (zero per-column `Vec` mallocs).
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
    Sparse {
        index: FastHashMap<u64, (u32, u16)>,
        values: Vec<T>,
    },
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
        let dense_ok = area > 0
            && area <= MAX_DENSE_GRID_AREA
            && (area <= DENSE_ALWAYS_AREA || area <= (cells.len() as i64).saturating_mul(32))
            && cells.len() < u32::MAX as usize;
        if dense_ok {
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
        let mut index = fast_map_with_capacity::<u64, (u32, u16)>(cells.len() / 2 + 1);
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
            let count = (j - i).min(u16::MAX as usize) as u16;
            index.insert(pack_xy(cx, cy), (start as u32, count));
            i = j;
        }
        Self::Sparse { index, values }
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
            Self::Sparse { index, values } => {
                let &(start, len) = index.get(&pack_xy(x, y))?;
                let start = start as usize;
                Some(&values[start..start + len as usize])
            }
        }
    }
}

impl ColumnGrid<i32> {
    pub(crate) fn from_sorted_z(cells: &[SurfaceCell]) -> Self {
        Self::from_sorted_cells_mapped(cells, |_, c| c.z)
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

#[cfg(test)]
mod tests {
    use super::*;

    // Sparse CSR fallback activates on outlier/low-density bounding boxes and handles
    // negative coordinates and multi-level columns identically to dense mode.
    #[test]
    fn sparse_csr_density_guard() {
        let mut cells = vec![
            SurfaceCell::new(-500, -400, -2),
            SurfaceCell::new(-500, -400, 5),
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(1500, 1500, 3),
        ];
        cells.sort_unstable();
        let grid = ColumnGrid::from_sorted_indexed(&cells);
        assert!(
            grid.as_dense().is_none(),
            "sparse outlier span (2001x1901 > 262k and > 32*4) must use flat CSR Sparse"
        );
        assert_eq!(grid.get(-500, -400), Some(&[(-2, 0), (5, 1)][..]));
        assert_eq!(grid.get(0, 0), Some(&[(0, 2)][..]));
        assert_eq!(grid.get(1500, 1500), Some(&[(3, 3)][..]));
        assert_eq!(grid.get(1, 1), None);
        assert_eq!(grid.find_index(SurfaceCell::new(-500, -400, 5)), Some(1));
    }
}
