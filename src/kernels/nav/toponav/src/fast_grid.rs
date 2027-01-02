//! Fast zero-dependency integer hashing and flat 2D column grids for `toponav`.

pub(crate) use lingtu_map_io::common::{
    fast_map_with_capacity, fast_set_with_capacity, FastHashMap, FastHashSet,
};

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

/// Order-preserving conversion from non-negative finite `f32` to `u32` radix key.
#[inline(always)]
pub(crate) fn f32_to_radix_key(v: f32) -> u32 {
    if v <= 0.0 {
        0
    } else {
        v.to_bits()
    }
}

/// 33-bucket monotone radix min-heap for Dijkstra (`O(1)` amortized push, exact key order,
/// zero binary-heap sift cache misses). Requires pushed keys `>=` last popped key.
pub(crate) struct RadixHeap {
    last: u32,
    len: usize,
    mask: u64,
    buckets: [Vec<(u32, u32)>; 33],
}

impl RadixHeap {
    pub(crate) fn new() -> Self {
        Self {
            last: 0,
            len: 0,
            mask: 0,
            buckets: std::array::from_fn(|_| Vec::new()),
        }
    }

    #[inline(always)]
    pub(crate) fn clear(&mut self) {
        let mut m = self.mask;
        while m != 0 {
            let b = m.trailing_zeros() as usize;
            m &= m - 1;
            self.buckets[b].clear();
        }
        self.last = 0;
        self.len = 0;
        self.mask = 0;
    }

    #[inline(always)]
    fn bucket_of(key: u32, last: u32) -> usize {
        debug_assert!(key >= last);
        (32 - (key ^ last).leading_zeros()) as usize
    }

    #[inline(always)]
    pub(crate) fn push(&mut self, key: u32, val: u32) {
        let b = Self::bucket_of(key, self.last);
        self.buckets[b].push((key, val));
        self.mask |= 1u64 << b;
        self.len += 1;
    }

    #[inline(always)]
    pub(crate) fn pop(&mut self) -> Option<(u32, u32)> {
        if self.len == 0 {
            return None;
        }
        let b = self.mask.trailing_zeros() as usize;
        if b > 0 {
            let mut min_k = u32::MAX;
            for &(k, _) in &self.buckets[b] {
                if k < min_k {
                    min_k = k;
                }
            }
            self.last = min_k;
            self.mask &= !(1u64 << b);
            let mut tmp = std::mem::take(&mut self.buckets[b]);
            for &(k, v) in &tmp {
                let nb = Self::bucket_of(k, min_k);
                self.buckets[nb].push((k, v));
                self.mask |= 1u64 << nb;
            }
            tmp.clear();
            self.buckets[b] = tmp;
        }
        let item = self.buckets[0].pop().unwrap();
        if self.buckets[0].is_empty() {
            self.mask &= !1u64;
        }
        self.len -= 1;
        Some(item)
    }
}

/// Worker budget for L2-bound parallel build stages: caps at physical-core count (8 on larger hosts)
/// so hyperthreads do not halve private L2 caches.
pub(crate) fn compute_workers() -> usize {
    let hw = std::thread::available_parallelism().map_or(1, |n| n.get()).max(1);
    match std::env::var("LINGTU_TOPO_THREADS")
        .ok()
        .and_then(|s| s.trim().parse::<usize>().ok())
    {
        Some(n) => n.clamp(1, hw),
        None if hw <= 4 => hw.clamp(1, 2),
        None => hw.min(8),
    }
}

/// Worker budget for large (`>= 32k`) read-mostly cache-latency-bound scans dispatched on
/// the persistent worker pool (`adj`, `allow_adj`, `close s3_ver`, `wall seeds`, `stair_ex`),
/// where SMT hides L2/L3 miss latency without OS thread-creation overhead.
pub(crate) fn compute_workers_smt() -> usize {
    let hw = std::thread::available_parallelism().map_or(1, |n| n.get()).max(1);
    match std::env::var("LINGTU_TOPO_THREADS")
        .ok()
        .and_then(|s| s.trim().parse::<usize>().ok())
    {
        Some(n) => n.clamp(1, hw),
        None if hw <= 4 => hw.clamp(1, 2),
        None => hw.min(16),
    }
}

#[derive(Clone, Copy)]
struct PoolJob {
    func: unsafe fn(*const (), usize, usize),
    ctx: *const (),
    workers: usize,
    remaining: *const std::sync::atomic::AtomicUsize,
    panicked: *const std::sync::atomic::AtomicBool,
}

// SAFETY: `PoolJob` pointers reference stack-owned state in `parallel_for_workers`,
// which waits until `remaining == 0` (Acquire) before releasing its stack frame.
unsafe impl Send for PoolJob {}

struct PoolJobState {
    gen: u64,
    job: Option<PoolJob>,
}

struct PoolShared {
    job_mu: std::sync::Mutex<PoolJobState>,
    job_cv: std::sync::Condvar,
    done_mu: std::sync::Mutex<()>,
    done_cv: std::sync::Condvar,
}

struct WorkPool {
    dispatch_mu: std::sync::Mutex<()>,
    shared: std::sync::Arc<PoolShared>,
    max_workers: usize,
}

std::thread_local! {
    static IN_WORK_POOL: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

struct PoolDepthGuard(bool);
impl Drop for PoolDepthGuard {
    fn drop(&mut self) {
        IN_WORK_POOL.with(|c| c.set(self.0));
    }
}

fn global_work_pool() -> &'static WorkPool {
    static POOL: std::sync::OnceLock<WorkPool> = std::sync::OnceLock::new();
    POOL.get_or_init(|| {
        let hw = std::thread::available_parallelism().map_or(1, |n| n.get()).max(1);
        let max_workers = hw.min(16).max(1);
        let shared = std::sync::Arc::new(PoolShared {
            job_mu: std::sync::Mutex::new(PoolJobState { gen: 0, job: None }),
            job_cv: std::sync::Condvar::new(),
            done_mu: std::sync::Mutex::new(()),
            done_cv: std::sync::Condvar::new(),
        });
        for tid in 1..max_workers {
            let s = std::sync::Arc::clone(&shared);
            let _ = std::thread::Builder::new()
                .name(format!("toponav-w{tid}"))
                .spawn(move || {
                    IN_WORK_POOL.with(|c| c.set(true));
                    let mut last_gen = 0u64;
                    loop {
                        let job = {
                            let mut guard = s.job_mu.lock().unwrap_or_else(|e| e.into_inner());
                            while guard.gen == last_gen {
                                guard = s.job_cv.wait(guard).unwrap_or_else(|e| e.into_inner());
                            }
                            last_gen = guard.gen;
                            guard.job
                        };
                        let Some(job) = job else {
                            continue;
                        };
                        if tid >= job.workers {
                            continue;
                        }
                        let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe {
                            (job.func)(job.ctx, tid, job.workers);
                        }));
                        if res.is_err() {
                            unsafe {
                                (*job.panicked).store(true, std::sync::atomic::Ordering::Release);
                            }
                        }
                        let prev = unsafe {
                            (*job.remaining).fetch_sub(1, std::sync::atomic::Ordering::AcqRel)
                        };
                        if prev == 1 {
                            let _g = s.done_mu.lock().unwrap_or_else(|e| e.into_inner());
                            s.done_cv.notify_one();
                        }
                    }
                });
        }
        WorkPool {
            dispatch_mu: std::sync::Mutex::new(()),
            shared,
            max_workers,
        }
    })
}

/// Run `f(worker_id, active_workers)` in parallel across a persistent scoped worker pool
/// (zero per-stage OS thread creation overhead). Nested calls run inline without deadlock.
pub(crate) fn parallel_for_workers<F: Fn(usize, usize) + Sync>(workers: usize, f: F) {
    if workers <= 1 || IN_WORK_POOL.with(|c| c.get()) {
        f(0, 1);
        return;
    }
    let pool = global_work_pool();
    let active = workers.min(pool.max_workers);
    if active <= 1 {
        f(0, 1);
        return;
    }
    let _dispatch = pool.dispatch_mu.lock().unwrap_or_else(|e| e.into_inner());
    let remaining = std::sync::atomic::AtomicUsize::new(active - 1);
    let panicked = std::sync::atomic::AtomicBool::new(false);

    unsafe fn trampoline<F: Fn(usize, usize) + Sync>(ctx: *const (), tid: usize, n: usize) {
        let f = unsafe { &*(ctx as *const F) };
        f(tid, n);
    }

    let job = PoolJob {
        func: trampoline::<F>,
        ctx: (&f as *const F) as *const (),
        workers: active,
        remaining: &remaining as *const _,
        panicked: &panicked as *const _,
    };
    {
        let mut guard = pool.shared.job_mu.lock().unwrap_or_else(|e| e.into_inner());
        guard.gen = guard.gen.wrapping_add(1);
        guard.job = Some(job);
        pool.shared.job_cv.notify_all();
    }

    let local_res = {
        let prev = IN_WORK_POOL.with(|c| c.replace(true));
        let _guard = PoolDepthGuard(prev);
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| f(0, active)))
    };

    for _ in 0..256 {
        if remaining.load(std::sync::atomic::Ordering::Acquire) == 0 {
            break;
        }
        std::hint::spin_loop();
    }
    if remaining.load(std::sync::atomic::Ordering::Acquire) != 0 {
        let mut g = pool.shared.done_mu.lock().unwrap_or_else(|e| e.into_inner());
        while remaining.load(std::sync::atomic::Ordering::Acquire) != 0 {
            g = pool.shared.done_cv.wait(g).unwrap_or_else(|e| e.into_inner());
        }
    }
    {
        let mut guard = pool.shared.job_mu.lock().unwrap_or_else(|e| e.into_inner());
        guard.job = None;
    }

    if let Err(payload) = local_res {
        std::panic::resume_unwind(payload);
    }
    if panicked.load(std::sync::atomic::Ordering::Acquire) {
        panic!("parallel worker panicked");
    }
}

/// Run `f(worker_id, active_workers) -> T` in parallel on the persistent pool and return
/// each worker's output ordered by `worker_id`.
pub(crate) fn parallel_map_workers<T: Send>(
    workers: usize,
    f: impl Fn(usize, usize) -> T + Sync,
) -> Vec<T> {
    if workers <= 1 || IN_WORK_POOL.with(|c| c.get()) {
        return vec![f(0, 1)];
    }
    let pool = global_work_pool();
    let active = workers.min(pool.max_workers);
    if active <= 1 {
        return vec![f(0, 1)];
    }
    let slots: Vec<std::sync::Mutex<Option<T>>> =
        (0..active).map(|_| std::sync::Mutex::new(None)).collect();
    let slots_ref = slots.as_slice();
    let f_ref = &f;
    parallel_for_workers(active, |tid, n| {
        let val = f_ref(tid, n);
        *slots_ref[tid].lock().unwrap_or_else(|e| e.into_inner()) = Some(val);
    });
    slots
        .into_iter()
        .map(|m| m.into_inner().unwrap_or_else(|e| e.into_inner()).expect("worker output missing"))
        .collect()
}

/// Fan out `workers` pool workers calling `f(worker_id, active_workers)` and concatenate results.
pub(crate) fn parallel_collect<T: Send>(
    workers: usize,
    f: impl Fn(usize, usize) -> Vec<T> + Sync,
) -> Vec<T> {
    if workers <= 1 || IN_WORK_POOL.with(|c| c.get()) {
        return f(0, 1);
    }
    let parts = parallel_map_workers(workers, f);
    let total: usize = parts.iter().map(Vec::len).sum();
    let mut merged = Vec::with_capacity(total);
    for mut part in parts {
        merged.append(&mut part);
    }
    merged
}

const MAX_DENSE_GRID_AREA: i64 = 16_000_000;
const DENSE_ALWAYS_AREA: i64 = 262_144;

#[inline(always)]
fn pack_xy(x: i32, y: i32) -> u64 {
    ((x as u32 as u64) << 32) | (y as u32 as u64)
}

/// Single-cache-line 8-byte slot for dense `(x, y)` column lookup.
/// For single-level columns (`len == 1`) whose `z` fits in `(i16::MIN + 1)..=i16::MAX`,
/// `inline_z` holds the Z coordinate directly so callers skip chasing into `values`.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub(crate) struct DenseSlot {
    pub(crate) start: u32,
    pub(crate) len: u16,
    pub(crate) inline_z: i16,
}

impl DenseSlot {
    pub(crate) const EMPTY: Self = Self {
        start: u32::MAX,
        len: 0,
        inline_z: i16::MIN,
    };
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
        slots: Vec<DenseSlot>,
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
            let mut slots = vec![DenseSlot::EMPTY; grid_len];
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
                    let inline_z = if count == 1
                        && cells[i].z > i32::from(i16::MIN)
                        && cells[i].z <= i32::from(i16::MAX)
                    {
                        cells[i].z as i16
                    } else {
                        i16::MIN
                    };
                    slots[slot] = DenseSlot {
                        start: start as u32,
                        len: count as u16,
                        inline_z,
                    };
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
                slots,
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

    #[inline(always)]
    pub(crate) fn dense_parts(&self) -> Option<(i32, i32, usize, usize, &[DenseSlot], &[T])> {
        match self {
            Self::Dense {
                min_x,
                min_y,
                width,
                height,
                slots,
                values,
            } => Some((*min_x, *min_y, *width, *height, slots.as_slice(), values.as_slice())),
            _ => None,
        }
    }

    #[inline(always)]
    pub(crate) fn get(&self, x: i32, y: i32) -> Option<&[T]> {
        match self {
            Self::Empty => None,
            Self::Dense {
                min_x,
                min_y,
                width,
                height,
                slots,
                values,
            } => {
                let dx = x.wrapping_sub(*min_x) as u32 as usize;
                let dy = y.wrapping_sub(*min_y) as u32 as usize;
                if dx >= *width || dy >= *height {
                    return None;
                }
                let s = slots[dy * *width + dx];
                let len = s.len as usize;
                if len == 0 {
                    return None;
                }
                let start = s.start as usize;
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
    pub(crate) fn contains_z(&self, x: i32, y: i32, z: i32) -> bool {
        if let Self::Dense { min_x, min_y, width, height, slots, values } = self {
            let dx = x.wrapping_sub(*min_x) as u32 as usize;
            let dy = y.wrapping_sub(*min_y) as u32 as usize;
            if dx >= *width || dy >= *height {
                return false;
            }
            let s = slots[dy * *width + dx];
            if s.len == 0 {
                return false;
            }
            if s.inline_z != i16::MIN {
                return i32::from(s.inline_z) == z;
            }
            let levels = &values[s.start as usize..s.start as usize + s.len as usize];
            return if levels.len() <= 8 {
                levels.contains(&z)
            } else {
                levels.binary_search(&z).is_ok()
            };
        }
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

impl ColumnGrid<(i32, u32)> {
    pub(crate) fn from_sorted_indexed(cells: &[SurfaceCell]) -> Self {
        debug_assert!(cells.len() <= u32::MAX as usize);
        Self::from_sorted_cells_mapped(cells, |idx, c| (c.z, idx as u32))
    }

    #[inline(always)]
    pub(crate) fn find_index(&self, cell: SurfaceCell) -> Option<usize> {
        if let Self::Dense { min_x, min_y, width, height, slots, values } = self {
            let dx = cell.x.wrapping_sub(*min_x) as u32 as usize;
            let dy = cell.y.wrapping_sub(*min_y) as u32 as usize;
            if dx >= *width || dy >= *height {
                return None;
            }
            let s = slots[dy * *width + dx];
            if s.len == 0 {
                return None;
            }
            if s.inline_z != i16::MIN {
                return (i32::from(s.inline_z) == cell.z).then_some(s.start as usize);
            }
            let levels = &values[s.start as usize..s.start as usize + s.len as usize];
            return if levels.len() <= 8 {
                levels
                    .iter()
                    .find_map(|&(z, idx)| (z == cell.z).then_some(idx as usize))
            } else {
                levels
                    .binary_search_by_key(&cell.z, |&(z, _)| z)
                    .ok()
                    .map(|pos| levels[pos].1 as usize)
            };
        }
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

    #[inline(always)]
    pub(crate) fn has_level_in_band(&self, x: i32, y: i32, z_lo: i32, z_hi: i32) -> bool {
        if let Self::Dense { min_x, min_y, width, height, slots, values } = self {
            let dx = x.wrapping_sub(*min_x) as u32 as usize;
            let dy = y.wrapping_sub(*min_y) as u32 as usize;
            if dx >= *width || dy >= *height {
                return false;
            }
            let s = slots[dy * *width + dx];
            if s.len == 0 {
                return false;
            }
            if s.inline_z != i16::MIN {
                let z = i32::from(s.inline_z);
                return z >= z_lo && z <= z_hi;
            }
            let levels = &values[s.start as usize..s.start as usize + s.len as usize];
            return if levels.len() <= 8 {
                levels.iter().any(|&(z, _)| z >= z_lo && z <= z_hi)
            } else {
                let pos = levels.partition_point(|&(z, _)| z < z_lo);
                pos < levels.len() && levels[pos].0 <= z_hi
            };
        }
        let Some(levels) = self.get(x, y) else {
            return false;
        };
        if levels.len() <= 8 {
            levels.iter().any(|&(z, _)| z >= z_lo && z <= z_hi)
        } else {
            let pos = levels.partition_point(|&(z, _)| z < z_lo);
            pos < levels.len() && levels[pos].0 <= z_hi
        }
    }

    /// Visit all `(z, cell_idx)` entries in `(x, y)` using inline-Z fast path on single-level
    /// dense columns (zero `values` pointer chase), stopping early when `f` returns `true`.
    #[inline(always)]
    pub(crate) fn any_entry(&self, x: i32, y: i32, mut f: impl FnMut(i32, u32) -> bool) -> bool {
        match self {
            Self::Empty => false,
            Self::Dense { min_x, min_y, width, height, slots, values } => {
                let dx = x.wrapping_sub(*min_x) as u32 as usize;
                let dy = y.wrapping_sub(*min_y) as u32 as usize;
                if dx >= *width || dy >= *height {
                    return false;
                }
                let s = slots[dy * *width + dx];
                if s.len == 0 {
                    return false;
                }
                if s.inline_z != i16::MIN {
                    return f(i32::from(s.inline_z), s.start);
                }
                let start = s.start as usize;
                for &(z, idx) in &values[start..start + s.len as usize] {
                    if f(z, idx) {
                        return true;
                    }
                }
                false
            }
            Self::Sparse { index, values } => {
                let Some(&(start, len)) = index.get(&pack_xy(x, y)) else {
                    return false;
                };
                let start = start as usize;
                for &(z, idx) in &values[start..start + len as usize] {
                    if f(z, idx) {
                        return true;
                    }
                }
                false
            }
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
            matches!(grid, ColumnGrid::Sparse { .. }),
            "sparse outlier span (2001x1901 > 262k and > 32*4) must use flat CSR Sparse"
        );
        assert_eq!(grid.get(-500, -400), Some(&[(-2, 0), (5, 1)][..]));
        assert_eq!(grid.get(0, 0), Some(&[(0, 2)][..]));
        assert_eq!(grid.get(1500, 1500), Some(&[(3, 3)][..]));
        assert_eq!(grid.get(1, 1), None);
        assert_eq!(grid.find_index(SurfaceCell::new(-500, -400, 5)), Some(1));
    }
}
